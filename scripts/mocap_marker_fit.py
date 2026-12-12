#!/usr/bin/env python3
"""Planar marker lever-arm fit from manually driven, near-fixed-center turns.

Arbitrary motion of one tracked rigid body cannot identify the base origin.
Translation commands are excluded; Z and mounting rotation remain fixed.
"""
import math
import numpy as np
from mocap_calibration_core import quaternion_rotation, rotation_rpy, quality


def rotation_segments(mocap, commands, label):
    """Select pure-turn command intervals using bag receive times on both sides."""
    mc, cmd = np.asarray(mocap, dtype=float), np.asarray(commands, dtype=float)
    if mc.ndim != 2 or cmd.ndim != 2 or len(mc) < 20 or len(cmd) < 10:
        return [], [label+': 缺少动捕/连续底盘指令']
    if not np.isfinite(cmd).all() or np.any(np.diff(cmd[:, 0]) < 0):
        return [], [label+': 指令时间倒退或非有限数值']
    if np.any(np.diff(mc[:, 1]) < 0):
        return [], [label+': 动捕接收时间倒退']
    intervals, start, sign = [], None, 0
    previous = None
    for row in cmd:
        mode = int(np.sign(row[3])) if max(abs(row[1]), abs(row[2])) <= 1e-4 and abs(row[3]) >= .05 else 0
        if start is not None and (mode != sign or row[0]-previous > .3):
            intervals.append((start, previous, sign))
            start = None
        if mode and start is None:
            start, sign = row[0], mode
        previous = row[0]
    if start is not None:
        intervals.append((start, previous, sign))
    segments, rejected = [], []
    for i, (lo, hi, direction) in enumerate(intervals, 1):
        # Keep away from the command onset/stop, including chassis transients.
        selected = mc[(mc[:, 1] >= lo+.75) & (mc[:, 1] <= hi-.25)]
        name = '%s/turn%d' % (label, i)
        if len(selected) < 30 or hi-lo < 4:
            rejected.append(name+': 旋转持续时间不足 4 秒')
            continue
        problems = quality(selected, name, .15)
        if problems:
            rejected.extend(problems)
            continue
        segments.append({'label': name, 'rows': selected, 'command_sign': direction})
    return segments, rejected


def _observations(segment, config):
    rows = segment['rows']
    r_bm = rotation_rpy(config['base_to_marker_rpy_deg'])
    rotations = np.array([quaternion_rotation(row[5:9]) @ r_bm.T for row in rows])
    yaw = np.unwrap(np.arctan2(rotations[:, 1, 0], rotations[:, 0, 0]))
    angle = float(yaw[-1]-yaw[0])
    if abs(angle) < math.radians(120):
        raise ValueError('有效转角不足 120°，建议每方向至少一圈')
    if segment['command_sign']*angle <= 0:
        raise ValueError('动捕旋转方向与指令不符，请核对轴向')
    if sum(abs(np.diff(yaw))) > 1.2*abs(angle)+math.radians(5):
        raise ValueError('同一旋转段存在明显反转/姿态噪声')
    # p_marker_xy = center_xy + R_WB_xy,xy * d_xy + R_WB_xy,z * fixed_z.
    observed = rows[:, 2:4]-rotations[:, :2, 2]*float(config['base_to_marker_xyz_m'][2])
    return {'label': segment['label'], 'R': rotations[:, :2, :2], 'p': observed,
            'angle_deg': math.degrees(angle), 'rows': rows}


def _solve(observations):
    n = sum(len(s['p']) for s in observations)
    a, b = np.zeros((2*n, 2*len(observations)+2)), np.empty(2*n)
    slices, offset = [], 0
    for j, s in enumerate(observations):
        count = len(s['p'])
        block = a[2*offset:2*(offset+count)]
        block[:, 2*j:2*j+2] = np.tile(np.eye(2), (count, 1))
        block[:, -2:] = s['R'].reshape(-1, 2)
        b[2*offset:2*(offset+count)] = s['p'].ravel()
        slices.append(slice(offset, offset+count))
        offset += count
    condition = float(np.linalg.cond(a))
    if not math.isfinite(condition) or condition > 100:
        raise ValueError('旋转激励不足/拟合矩阵病态，不能确定偏移')
    weights = np.ones(n)
    for _ in range(8):
        scale = np.repeat(np.sqrt(weights), 2)
        solution = np.linalg.lstsq(a*scale[:, None], b*scale, rcond=None)[0]
        residual = (b-a@solution).reshape(-1, 2)
        distances = np.linalg.norm(residual, axis=1)
        cutoff = max(.003, 2.5*float(np.median(distances))/1.177)
        weights = np.minimum(1., cutoff/np.maximum(distances, 1e-12))
    return solution[-2:], solution[:-2].reshape(-1, 2), residual, slices, condition


def fit_marker_offset(segments, config, skipped=None):
    """Return auditable candidate; never writes files or changes configuration."""
    problems, rejected, observations, individual = [], list(skipped or []), [], []
    result = {'valid_for_apply': False, 'problems': problems, 'rejected_segments': rejected,
              'accepted_segments': [], 'candidate_xyz_m': None, 'z_fitted': False,
              'mounting_rotation_fitted': False,
              'assumption': '分段近似原地旋转，车体参考点是旋转中心；任意行驶不能唯一确定偏移'}
    if not config.get('world_z_up_confirmed'):
        problems.append('尚未确认动捕米制、Z向上和旋转正方向')
    for segment in segments:
        try:
            obs = _observations(segment, config)
            d, _, res, _, _ = _solve([obs])
            distance = np.linalg.norm(res, axis=1)
            rms, p95 = float(np.sqrt(np.mean(distance**2))), float(np.percentile(distance, 95))
            if rms > .02 or p95 > .04:
                raise ValueError('原地旋转残差过大（RMS %.3fm / P95 %.3fm），请检查滑移/平移/跟踪' % (rms, p95))
            observations.append(obs)
            individual.append(d)
        except ValueError as exc:
            rejected.append(segment['label']+': '+str(exc))
    if not observations:
        problems.append('没有满足条件的原地旋转段')
        return result
    try:
        d, centers, residual, slices, condition = _solve(observations)
    except ValueError as exc:
        problems.append(str(exc))
        return result
    result['candidate_xyz_m'] = [float(d[0]), float(d[1]), float(config['base_to_marker_xyz_m'][2])]
    result['condition_number'] = condition
    result['rms_m'] = float(np.sqrt(np.mean(np.sum(residual**2, axis=1))))
    result['individual_offset_spread_max_m'] = float(max(np.linalg.norm(v-d) for v in individual))
    if np.linalg.norm(d) > 1.:
        problems.append('偏移超过 1m，请核对单位、刚体及安装旋转')
    if len(observations) < 2:
        problems.append('至少需要两段有效旋转，建议正反各一圈')
    if not (any(s['angle_deg'] > 0 for s in observations) and any(s['angle_deg'] < 0 for s in observations)):
        problems.append('需要正、反两个方向用于交叉检查')
    if result['individual_offset_spread_max_m'] > .02:
        problems.append('各段单独拟合的偏移相差过大，可能有滑移或刚体松动')
    cross_rms = []
    for j, obs in enumerate(observations):
        item = {'label': obs['label'], 'samples': len(obs['p']), 'angle_deg': obs['angle_deg'],
                'center_world_xy_m': centers[j].tolist(), 'individual_offset_xy_m': individual[j].tolist(),
                'joint_rms_m': float(np.sqrt(np.mean(np.sum(residual[slices[j]]**2, axis=1)))),
                'joint_p95_m': float(np.percentile(np.linalg.norm(residual[slices[j]], axis=1), 95))}
        if len(observations) > 1:
            other_d, _, _, _, _ = _solve([s for i, s in enumerate(observations) if i != j])
            corrected = obs['p']-np.einsum('nij,j->ni', obs['R'], other_d)
            value = float(np.sqrt(np.mean(np.sum((corrected-np.mean(corrected, axis=0))**2, axis=1))))
            item['cross_segment_rms_m'] = value
            cross_rms.append(value)
        result['accepted_segments'].append(item)
    if result['rms_m'] > .02 or (cross_rms and max(cross_rms) > .025):
        problems.append('联合拟合/跨段验证残差过大，不保存偏移')
    result['valid_for_apply'] = not problems
    return result
