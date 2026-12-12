#!/usr/bin/env python3
"""ROS-independent motion-capture calibration math; never changes parameters."""
import math
import numpy as np


def rotation_rpy(degrees):
    r, p, y = np.radians(degrees)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])


def quaternion_rotation(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or not .95 <= norm <= 1.05:
        raise ValueError('无效四元数（非有限值或模长明显偏离 1）')
    x, y, z, w = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def body_poses(rows, xyz, rpy):
    """Rows: stamp, receive_time, world_xyz, quaternion_xyzw.

    R_BM and p_BM describe the marker frame expressed in base. Recover
    R_WB=R_WM R_BM.T and p_WB=p_WM-R_WB p_BM, including lever-arm motion.
    """
    r_bm = rotation_rpy(rpy)
    result = []
    for row in rows:
        r_wb = quaternion_rotation(row[5:9]) @ r_bm.T
        p_wb = row[2:5] - r_wb @ np.asarray(xyz)
        result.append([row[0], row[1], p_wb[0], p_wb[1], math.atan2(r_wb[1, 0], r_wb[0, 0])])
    return np.asarray(result)


def relative_pose(rows, times):
    xy = np.column_stack([np.interp(times, rows[:, 0], rows[:, j]) for j in (2, 3)])
    yaw = np.interp(times, rows[:, 0], np.unwrap(rows[:, 4]))
    c, s = math.cos(yaw[0]), math.sin(yaw[0])
    xy = (xy - xy[0]) @ np.array([[c, -s], [s, c]])
    return np.column_stack([xy, yaw-yaw[0]])


def quality(rows, name, max_gap):
    problems = []
    if len(rows) < 10:
        return [name+' 样本不足（至少 10 条）']
    if not np.isfinite(rows).all():
        return [name+' 包含非有限数值']
    dt = np.diff(rows[:, 0])
    if np.any(dt <= 0):
        problems.append(name+' 时间戳重复或倒退')
    if max(dt) > max_gap:
        problems.append('%s 时间戳最大间隔 %.3fs 超限 %.3fs' % (name, max(dt), max_gap))
    if np.any(np.diff(rows[:, 1]) < 0):
        problems.append(name+' 接收时间倒退')
    return problems


def execution_fit(times, command, ground_velocity, axis):
    """Diagnostic only: best signed lag and gain, not an automatic correction."""
    if len(command) < 20 or np.any(np.diff(command[:, 0]) < 0):
        return None
    candidates = []
    for lag in np.arange(-.2, 2.01, .05):
        indexes = np.searchsorted(command[:, 0], times-lag, side='right')-1
        good = indexes >= 0
        indexes = np.clip(indexes, 0, len(command)-1)
        u = command[indexes, axis+1]
        good &= (times-lag-command[indexes, 0] < .3) & (abs(u) > .025)
        good[:5] = False
        good[-5:] = False
        if sum(good) < 30 or np.std(u[good]) < .005:
            continue
        gain = float(np.dot(u[good], ground_velocity[good]) / np.dot(u[good], u[good]))
        rmse = float(np.sqrt(np.mean((gain*u[good]-ground_velocity[good])**2)))
        candidates.append((rmse, float(lag), gain))
    if not candidates:
        return None
    rmse, lag, gain = min(candidates)
    return {'lag_s': lag, 'ground_over_command_gain': gain, 'fit_rmse': rmse,
            'note': '录包接收时刻的粗拟合，含传输/执行动态，不用于自动设置控制系数'}


def steady_execution(times, command, velocity, axis):
    """Measure long constant commands, excluding 2s after changes/1s before."""
    if len(command) < 20 or np.any(np.diff(command[:, 0]) < 0):
        return None
    changes = np.r_[0, np.flatnonzero(np.max(abs(np.diff(command[:, 1:4], axis=0)), axis=1) > 1e-5)+1]
    ratios = []
    for i, index in enumerate(changes):
        stop = command[changes[i+1], 0] if i+1 < len(changes) else command[-1, 0]
        target = command[index, axis+1]
        if abs(target) < .025:
            continue
        mask = (times >= command[index, 0]+2.) & (times <= stop-1.)
        if sum(mask) < 20:
            continue
        # Large holes in command reception are not treated as a proven plateau.
        segment = command[(command[:, 0] >= command[index, 0]) & (command[:, 0] <= stop)]
        if np.max(np.diff(segment[:, 0])) > .3:
            continue
        ratios.extend((velocity[mask]/target).tolist())
    if len(ratios) < 20:
        return None
    gain = float(np.median(ratios))
    return {'sample_count': len(ratios), 'ground_over_command_gain': gain,
            'inverse_gain_diagnostic_only': float(1./gain) if gain > .05 else None,
            'note': '仅稳态执行诊断，已排除起始2秒/结束1秒；须多速度重复验证，不自动设置补偿'}


def analyze(data, config, kind, old_scales=None, window=None):
    """Input odom: t,rx,x,y,yaw,vx,vy,wz; imu: t,rx,qxyzw,wx,wy,wz.

    Pose streams are compared after initial SE(2) alignment, without fitting
    any spatial scale. Offset is applied only to mocap source timestamps.
    """
    problems, warnings = [], []
    result = {'valid_for_calibration': False, 'problems': problems, 'warnings': warnings,
              'kind': kind, 'proposals': {}, 'streams': {}}
    transformed = {}
    for key in ('mocap', 'odom', 'imu'):
        rows = np.array(data.get(key, []), dtype=float)
        if rows.ndim != 2 or not len(rows):
            problems.append(key+' 缺失')
            continue
        if key == 'mocap':
            rows[:, 0] += float(config.get('mocap_stamp_offset_s', 0.))
        if window:
            rows = rows[(rows[:, 0] >= window[0]) & (rows[:, 0] <= window[1])]
        limit = {'mocap': .15, 'odom': .25, 'imu': .4}[key]
        problems.extend(quality(rows, key, limit))
        if len(rows) > 1:
            result['streams'][key] = {'count': len(rows), 'duration_s': float(rows[-1, 0]-rows[0, 0]),
                                     'max_gap_s': float(np.max(np.diff(rows[:, 0]))),
                                     'receive_minus_stamp_p50_s': float(np.median(rows[:, 1]-rows[:, 0]))}
        transformed[key] = rows
    if problems:
        return result, None
    if not config.get('world_z_up_confirmed'):
        problems.append('尚未确认动捕世界坐标 Z 向上、米制及正转方向')
    if not config.get('extrinsics_confirmed'):
        problems.append('尚未确认刚体/IMU安装外参')
    if not config.get('time_alignment_confirmed'):
        problems.append('尚未确认采样时间/时延对齐，仅可预览')
    for key, stream in result['streams'].items():
        if abs(stream['receive_minus_stamp_p50_s']) > .5:
            problems.append(key+' 时间戳与录包接收时间相差超过 0.5s，请检查时钟/offset')
    try:
        mc = body_poses(transformed['mocap'], config['base_to_marker_xyz_m'], config['base_to_marker_rpy_deg'])
        im = transformed['imu']
        r_bi = rotation_rpy(config['base_to_imu_rpy_deg'])
        iq = np.array([math.atan2(r[1, 0], r[0, 0]) for r in
                       [quaternion_rotation(row[2:6]) @ r_bi.T for row in im]])
    except (ValueError, KeyError) as exc:
        problems.append(str(exc))
        return result, None
    od = transformed['odom']
    start = max(mc[0, 0], od[0, 0], im[0, 0])
    end = min(mc[-1, 0], od[-1, 0], im[-1, 0])
    if end-start < 3:
        problems.append('三个数据源共同覆盖时间不足 3 秒')
        return result, None
    # Do not silently compare only a short surviving sliver of a long trial.
    longest = max(rows[-1, 0]-rows[0, 0] for rows in transformed.values())
    if (end-start)/longest < .95:
        problems.append('数据源共同覆盖不足 95%，不输出标定系数')
    times = np.arange(start, end, .05)
    truth, wheel = relative_pose(mc, times), relative_pose(od, times)
    imu_yaw = np.interp(times, im[:, 0], np.unwrap(iq))
    imu_yaw -= imu_yaw[0]
    gyro = im[:, 6:9] @ r_bi.T
    gyro_z = np.interp(times, im[:, 0], gyro[:, 2])
    gyro_yaw = np.r_[0., np.cumsum(.5*(gyro_z[1:]+gyro_z[:-1])*np.diff(times))]
    # Differentiate a 0.25s moving average only on interior samples.
    smoothed = np.column_stack([np.convolve(truth[:, j], np.ones(5)/5., mode='same') for j in range(3)])
    derivative = np.gradient(smoothed, .05, axis=0)
    relative_yaw = truth[:, 2]
    c, s = np.cos(relative_yaw), np.sin(relative_yaw)
    velocity = np.column_stack([c*derivative[:, 0]+s*derivative[:, 1],
                                -s*derivative[:, 0]+c*derivative[:, 1], derivative[:, 2]])
    wheel_velocity = np.column_stack([np.interp(times, od[:, 0], od[:, j]) for j in (5, 6, 7)])
    valid = np.arange(len(times))
    interior = (valid >= 5) & (valid < len(times)-5)
    stationary = interior & (np.linalg.norm(velocity[:, :2], axis=1) < .01) & (abs(velocity[:, 2]) < .01)
    # Stable endpoints use averages of 0.5s stationary margins.
    n = min(10, len(times)//4)
    delta_mc = np.mean(truth[-n:], axis=0)-np.mean(truth[:n], axis=0)
    delta_od = np.mean(wheel[-n:], axis=0)-np.mean(wheel[:n], axis=0)
    result.update(duration_s=float(end-start),
                  mocap_delta={'x_m': float(delta_mc[0]), 'y_m': float(delta_mc[1]), 'yaw_deg': math.degrees(delta_mc[2])},
                  odom_delta={'x_m': float(delta_od[0]), 'y_m': float(delta_od[1]), 'yaw_deg': math.degrees(delta_od[2])},
                  position_error_rmse_m=float(np.sqrt(np.mean(np.sum((wheel[:, :2]-truth[:, :2])**2, axis=1)))),
                  odom_yaw_error_rmse_deg=float(np.degrees(np.sqrt(np.mean((wheel[:, 2]-truth[:, 2])**2)))),
                  imu_yaw_error_rmse_deg=float(np.degrees(np.sqrt(np.mean((imu_yaw-truth[:, 2])**2)))),
                  imu_gyro_integral_error_end_deg=float(np.degrees(gyro_yaw[-1]-truth[-1, 2])),
                  wheel_velocity_rmse={name: float(np.sqrt(np.mean((wheel_velocity[interior, j]-velocity[interior, j])**2)))
                                       for j, name in enumerate(('vx_m_s', 'vy_m_s', 'wz_rad_s'))})
    if sum(stationary) >= 20:
        result['imu_stationary'] = {'duration_s': float(sum(stationary)*.05),
                                    'body_gyro_z_bias_rad_s': float(np.mean(gyro_z[stationary])),
                                    'body_gyro_z_std_rad_s': float(np.std(gyro_z[stationary]))}
    command = np.asarray(data.get('command', []), dtype=float)
    if command.ndim == 2 and len(command):
        result['execution_diagnostics'] = {
            axis: {'transient_fit': execution_fit(times, command, velocity[:, j], j),
                   'steady': steady_execution(times, command, velocity[:, j], j)}
            for j, axis in enumerate(('vx', 'vy', 'wz'))}
    if kind != 'static':
        if (np.linalg.norm(truth[n-1, :2]-truth[0, :2]) > .01 or
                np.linalg.norm(truth[-1, :2]-truth[-n, :2]) > .01 or
                abs(truth[n-1, 2]-truth[0, 2]) > math.radians(1) or
                abs(truth[-1, 2]-truth[-n, 2]) > math.radians(1)):
            problems.append('动捕显示起止边界仍在运动')
        if (np.max(np.linalg.norm(wheel_velocity[:n, :2], axis=1)) > .02 or
                np.max(abs(wheel_velocity[:n, 2])) > .03 or
                np.max(np.linalg.norm(wheel_velocity[-n:, :2], axis=1)) > .02 or
                np.max(abs(wheel_velocity[-n:, 2])) > .03):
            problems.append('起止边界未停稳，不能计算位移比例')
    axis = 0 if kind.startswith('x_') else 1 if kind.startswith('y_') else 2 if kind.startswith('yaw_') else None
    if axis is not None:
        expected = -1 if kind.endswith('negative') else 1
        actual, measured = delta_mc[axis], delta_od[axis]
        minimum = .3 if axis < 2 else math.radians(60)
        if expected*actual < minimum or expected*measured <= 0:
            problems.append('动作幅度不足或方向与标签不符（平移至少 0.3m、旋转至少 60°）')
        if axis < 2:
            if np.max(abs(truth[:, 2])) > math.radians(5):
                problems.append('平移时航向变化超过 5°，不输出单轴比例')
            if abs(delta_mc[1-axis]) > max(.03, .1*abs(actual)):
                problems.append('平移交叉方向偏移过大，不输出单轴比例')
        else:
            if np.max(np.linalg.norm(truth[:, :2], axis=1)) > .15:
                problems.append('旋转时车体中心移动超过 0.15m，请检查外参/滑移')
        travel = np.sum(abs(np.diff(truth[:, axis])))
        if travel > 1.15*abs(actual)+(.05 if axis < 2 else math.radians(5)):
            problems.append('有明显往返运动，请拆成单方向实验')
        key = ('odom_x_scale' if axis == 0 else 'odom_y_scale' if axis == 1 else
               'odom_z_scale_positive' if expected > 0 else 'odom_z_scale_negative')
        old = (old_scales or {}).get(key)
        if old is None or not math.isfinite(float(old)) or float(old) <= 0:
            warnings.append('未找到有效的旧系数 '+key+'，不计算新系数')
        elif not problems:
            result['proposals'][key] = {'old': float(old), 'residual_ratio': float(actual/measured),
                                       'suggested': float(old*actual/measured),
                                       'note': '仅建议；需同速度/方向重复测量及独立验证，不自动应用'}
    result['valid_for_calibration'] = not problems
    if kind == 'static' and (np.max(np.linalg.norm(truth[:, :2], axis=1)) > .02 or
                             np.max(abs(truth[:, 2])) > math.radians(1)):
        problems.append('静止实验存在明显移动/姿态变化，请检查动捕质量或车辆是否停稳')
        result['valid_for_calibration'] = False
    aligned = np.column_stack([times, truth, wheel, imu_yaw, gyro_yaw, gyro_z, velocity, wheel_velocity])
    return result, aligned
