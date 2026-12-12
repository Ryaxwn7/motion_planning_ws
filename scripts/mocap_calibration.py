#!/usr/bin/env python3
"""Reusable, read-only mocap/odometry/IMU trials. Never publishes velocities."""
from worm_address import address
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time

import numpy as np
from mocap_calibration_core import analyze

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = Path.home()/'.config/worm_mocap_calibration.json'
KINDS = [('static', '静止，建议预热后记录 120 秒'),
         ('x_positive', '前进 +x'), ('x_negative', '后退 -x'),
         ('y_positive', '左移 +y'), ('y_negative', '右移 -y'),
         ('yaw_positive', '逆时针 +yaw'), ('yaw_negative', '顺时针 -yaw'),
         ('mixed', '综合动作，仅评估、不计算单轴系数')]
SCALES = ['odom_x_scale', 'odom_y_scale', 'odom_z_scale_positive', 'odom_z_scale_negative']
COLUMNS = ['stamp_s', 'mocap_x_m', 'mocap_y_m', 'mocap_yaw_rad',
           'odom_x_m', 'odom_y_m', 'odom_yaw_rad', 'imu_yaw_rad', 'gyro_integral_rad',
           'gyro_z_rad_s', 'truth_vx', 'truth_vy', 'truth_wz', 'odom_vx', 'odom_vy', 'odom_wz']
RAW_COLUMNS = {
    'mocap': 'stamp_s,receive_s,x_m,y_m,z_m,qx,qy,qz,qw',
    'ekf': 'stamp_s,receive_s,x_m,y_m,z_m,qx,qy,qz,qw',
    'odom': 'stamp_s,receive_s,x_m,y_m,yaw_rad,vx_m_s,vy_m_s,wz_rad_s',
    'imu': 'stamp_s,receive_s,qx,qy,qz,qw,wx_rad_s,wy_rad_s,wz_rad_s',
    'onboard': 'stamp_s,receive_s,qx,qy,qz,qw,wx_rad_s,wy_rad_s,wz_rad_s',
    'command': 'receive_s,vx_m_s,vy_m_s,wz_rad_s',
    'planner': 'receive_s,vx_m_s,vy_m_s,wz_rad_s',
}


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)+'\n')


def load_config(path):
    config = json.loads((ROOT/'config/mocap_calibration.example.json').read_text())
    if path.exists():
        config.update(json.loads(path.read_text()))
    if config['robot_id'] not in range(1, 7):
        raise ValueError('robot_id 必须为 1～6')
    for key in ('world_z_up_confirmed', 'extrinsics_confirmed', 'time_alignment_confirmed'):
        if not isinstance(config[key], bool):
            raise ValueError(key+' 必须为 JSON 布尔值 true/false')
    for key in ('base_to_marker_xyz_m', 'base_to_marker_rpy_deg', 'base_to_imu_rpy_deg'):
        values = np.asarray(config[key], dtype=float)
        if values.shape != (3,) or not np.isfinite(values).all():
            raise ValueError(key+' 必须是三个有限数值')
    if not math.isfinite(float(config['mocap_stamp_offset_s'])):
        raise ValueError('mocap_stamp_offset_s 无效')
    return config


def pose_row(pose, stamp, receive):
    p, q = pose.position, pose.orientation
    return [stamp, receive, p.x, p.y, p.z, q.x, q.y, q.z, q.w]


def extract(bag_path, config, only=None):
    import rosbag
    ns = '/robot_%d' % config['robot_id']
    topics = {'mocap': config['mocap_topic'], 'odom': ns+'/odom', 'imu': ns+'/imu',
              'onboard': ns+'/imu_on_board', 'ekf': ns+'/robot_pose_ekf/odom_combined',
              'command': ns+'/cmd_vel', 'planner': ns+'/nav_cmd_vel'}
    lookup = {v: k for k, v in topics.items() if only is None or k in only}
    data = {k: [] for k in topics}
    frames = {k: set() for k in ('mocap', 'odom', 'imu')}
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, receive in bag.read_messages(topics=list(lookup)):
            key, rx = lookup[topic], receive.to_sec()
            if hasattr(msg, 'header'):
                stamp = msg.header.stamp.to_sec()
                if key in frames:
                    frames[key].add(msg.header.frame_id)
            if key in ('mocap', 'ekf'):
                pose = msg.pose if key == 'mocap' else msg.pose.pose
                data[key].append(pose_row(pose, stamp, rx))
            elif key == 'odom':
                from mocap_calibration_core import quaternion_rotation
                q = msg.pose.pose.orientation
                r = quaternion_rotation([q.x, q.y, q.z, q.w])
                p, v = msg.pose.pose.position, msg.twist.twist
                data[key].append([stamp, rx, p.x, p.y, math.atan2(r[1, 0], r[0, 0]),
                                  v.linear.x, v.linear.y, v.angular.z])
            elif key in ('imu', 'onboard'):
                q, w = msg.orientation, msg.angular_velocity
                data[key].append([stamp, rx, q.x, q.y, q.z, q.w, w.x, w.y, w.z])
            elif key in ('command', 'planner'):
                v = msg.motion if key == 'command' else msg
                data[key].append([rx, v.linear.x, v.linear.y, v.angular.z])
    return data, frames


def fit_offset_folders(folders, config, output):
    from mocap_marker_fit import rotation_segments, fit_marker_offset
    segments, rejected, sources = [], [], []
    for folder in dict.fromkeys(Path(p).resolve() for p in folders):
        meta = json.loads((folder/'trial.json').read_text())
        recorded = meta['config']
        if recorded['robot_id'] != config['robot_id'] or recorded['mocap_topic'] != config['mocap_topic']:
            raise ValueError('拟合数据与当前机器人/刚体话题不匹配：'+str(folder))
        if meta.get('status') != 'complete' or not (folder/'data.bag').exists():
            raise ValueError('实验未正常完成，不能用于安装偏移拟合：'+str(folder))
        data, frames = extract(folder/'data.bag', recorded, only=('mocap', 'command'))
        if len(frames['mocap']) != 1 or not next(iter(frames['mocap']), ''):
            raise ValueError('动捕坐标系为空或中途改变：'+str(folder))
        sources.append({'folder': str(folder), 'mocap_frame': next(iter(frames['mocap']))})
        selected, skipped = rotation_segments(data['mocap'], data['command'], folder.name)
        segments.extend(selected)
        rejected.extend(skipped)
    if len({s['mocap_frame'] for s in sources}) > 1:
        raise ValueError('多个实验的动捕世界坐标名不一致')
    result = fit_marker_offset(segments, config, rejected)
    result['sources'] = sources
    result['fit_config'] = {key: config[key] for key in
                            ('robot_id', 'mocap_topic', 'base_to_marker_xyz_m', 'base_to_marker_rpy_deg')}
    result['old_xyz_m'] = config['base_to_marker_xyz_m']
    result['applied'] = False
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder = output/('worm%d' % config['robot_id'])/('marker_fit_'+stamp)
    folder.mkdir(parents=True)
    write_json(folder/'marker_offset_fit.json', result)
    lines = ['# 刚体水平偏移拟合', '', '状态：'+('可保存候选' if result['valid_for_apply'] else '不允许保存'), '',
             '候选 xyz（米）：'+str(result['candidate_xyz_m']), '',
             '只拟合 x/y，Z 和安装旋转保持原值。需要分段近似原地旋转；不能从任意行驶唯一识别车体原点。', '',
             '仅使用动捕姿态和底盘指令选段，不依赖 IMU 角速度、轮式位姿或旧偏移。', '',
             '```json', json.dumps(result, indent=2, ensure_ascii=False), '```']
    (folder/'report.md').write_text('\n'.join(lines)+'\n')
    if result['candidate_xyz_m'] is not None:
        try:
            plot_marker_fit(folder, segments, result, config)
        except ImportError:
            print('未安装 matplotlib，保留 JSON/报告，不绘图。')
    print('\n偏移拟合报告：', folder/'report.md')
    print('候选 xyz（米）：', result['candidate_xyz_m'])
    print('有效旋转段：', len(result['accepted_segments']), '| 拒绝段：', len(result['rejected_segments']))
    if 'rms_m' in result:
        print('联合位置 RMS：%.2f mm；各段偏移最大差：%.2f mm' %
              (result['rms_m']*1000, result['individual_offset_spread_max_m']*1000))
    print('检查：', '通过，可保存' if result['valid_for_apply'] else '; '.join(result['problems']))
    return result, folder


def plot_marker_fit(folder, segments, result, config):
    from mocap_calibration_core import body_poses
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    lookup = {s['label']: s for s in segments}
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), constrained_layout=True)
    extent = .04
    for item in result['accepted_segments']:
        rows = lookup[item['label']]['rows']
        center = np.asarray(item['center_world_xy_m'])
        corrected = body_poses(rows, result['candidate_xyz_m'], config['base_to_marker_rpy_deg'])
        extent = max(extent, float(np.max(abs(corrected[:, 2:4]-center)))*1.05)
        name = item['label'][-28:]
        axes[0].plot(rows[:, 2]-center[0], rows[:, 3]-center[1], label=name)
        axes[1].plot(corrected[:, 2]-center[0], corrected[:, 3]-center[1], label=name)
    for axis, title in zip(axes, ('Marker around fitted center', 'Recovered base around fitted center')):
        axis.scatter([0], [0], marker='+', color='black')
        axis.set(xlabel='World dx [m]', ylabel='World dy [m]', title=title)
        axis.set_aspect('equal', adjustable='box')
        axis.legend(fontsize=7)
        axis.grid(alpha=.3)
    axes[1].set_xlim(-extent, extent)
    axes[1].set_ylim(-extent, extent)
    fig.savefig(folder/'marker_offset_fit.png', dpi=150)
    plt.close(fig)


def apply_marker_fit(path, config, result):
    if not result['valid_for_apply']:
        raise ValueError('拟合质量未通过，不保存偏移')
    original = path.read_bytes() if path.exists() else None
    current = load_config(path) if original is not None else dict(config)
    for key in ('robot_id', 'mocap_topic', 'base_to_marker_rpy_deg'):
        if current[key] != config[key]:
            raise ValueError('配置已改变，请重新加载再拟合：'+key)
    if current['base_to_marker_xyz_m'][2] != config['base_to_marker_xyz_m'][2]:
        raise ValueError('Z 已改变，请重新加载再拟合')
    current['base_to_marker_xyz_m'] = list(result['candidate_xyz_m'])
    current['marker_offset_source'] = {'method': 'segmented_rotation_fit', 'z_fitted': False,
                                       'rms_m': result['rms_m'], 'sources': result['sources']}
    path.parent.mkdir(parents=True, exist_ok=True)
    if original is not None:
        backup = path.with_name(path.name+'.before_marker_fit_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        backup.write_bytes(original)
        print('旧配置备份：', backup)
    staged = path.with_name(path.name+'.pending_marker_fit')
    write_json(staged, current)
    if (path.read_bytes() if path.exists() else None) != original:
        staged.unlink()
        raise ValueError('保存期间配置被其他程序修改，请重新拟合')
    os.replace(staged, path)
    print('已保存并加载新 x/y；Z、安装角、IMU 和底盘系数未改变。')
    return current


def report_trial(folder):
    metadata = json.loads((folder/'trial.json').read_text())
    config = metadata['config']
    if metadata['kind'] == 'marker_offset':
        raise ValueError('这是刚体偏移采集，请用菜单 6 或 --fit-marker-offset 拟合')
    bag = folder/'data.bag'
    if not bag.exists():
        raise ValueError('没有完整 data.bag；请先检查 rosbag.log，active 包须恢复后再分析')
    data, frames = extract(bag, config)
    # Keep source samples, including original IMU quaternions and timestamps,
    # so later algorithms can be compared on exactly the same experiment.
    for key, rows in data.items():
        if rows:
            np.savetxt(folder/(key+'_raw.csv'), rows, delimiter=',', fmt='%.17g',
                       header=RAW_COLUMNS[key], comments='')
    result, aligned = analyze(data, config, metadata['kind'], metadata.get('old_scales'), metadata.get('analysis_window'))
    if metadata.get('status') != 'complete':
        result['problems'].append('采集被中断或录包关闭异常')
    for key, names in frames.items():
        if len(names) != 1 or not next(iter(names), ''):
            result['problems'].append(key+' 坐标系为空或中途变化')
    if metadata.get('stop_problem'):
        result['problems'].append(metadata['stop_problem'])
    if metadata.get('parameters_changed'):
        result['problems'].append('采集期间里程计参数改变：'+str(metadata['parameters_changed']))
    if result['problems']:
        result['valid_for_calibration'] = False
        result['proposals'] = {}
    result['frames'] = {k: sorted(v) for k, v in frames.items()}
    write_json(folder/'summary.json', result)
    if aligned is not None:
        np.savetxt(folder/'aligned.csv', aligned, delimiter=',', header=','.join(COLUMNS), comments='')
        try:
            plot(folder, aligned)
        except ImportError:
            result['warnings'].append('未安装 matplotlib，已输出 CSV/JSON，跳过绘图')
            write_json(folder/'summary.json', result)
    lines = ['# worm%d 动捕试验：%s' % (config['robot_id'], metadata['kind']), '',
             '标签：'+metadata.get('label', ''), '',
             '状态：'+('数据检查通过' if result['valid_for_calibration'] else '不输出标定建议，请处理以下问题'), '']
    lines.extend('- '+v for v in result['problems']+result['warnings'])
    for key in ('mocap_delta', 'odom_delta', 'position_error_rmse_m', 'odom_yaw_error_rmse_deg',
                'imu_yaw_error_rmse_deg', 'imu_gyro_integral_error_end_deg', 'imu_stationary', 'proposals',
                'wheel_velocity_rmse', 'execution_diagnostics', 'streams'):
        if key in result:
            lines.extend(['', '**'+key+'**', '', '```json', json.dumps(result[key], indent=2, ensure_ascii=False), '```'])
    lines.extend(['', '原始参数见 parameters.yaml。角度均已展开，位姿只对齐起点和起始方向，未拟合缩放。',
                  '动捕速度为平滑后数值微分，仅用于诊断。位置/姿态误差是本试验相对起点误差，不是地图绝对误差。',
                  '仅使用轮式反馈和动捕给出比例建议；EKF/板载IMU保存在原始文件，未当真值。',
                  '报告不修改参数。静止估计的陀螺零偏不能替代动态/温度标定；不能直接据此修改 IMU 航向协方差。'])
    (folder/'report.md').write_text('\n'.join(lines)+'\n')
    print('\n报告：', folder/'report.md')
    print('检查：', '通过' if result['valid_for_calibration'] else '; '.join(result['problems']))
    print('系数建议：', result['proposals'] or '无；仅评估或数据条件不足')
    return result


def plot(folder, a):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, figsize=(10, 10), constrained_layout=True)
    axes[0].plot(a[:, 1], a[:, 2], label='Mocap base center')
    axes[0].plot(a[:, 4], a[:, 5], label='Wheel odometry')
    axes[0].axis('equal')
    # Prevent floating-point roundoff during an in-place turn from looking
    # like a large wandering trajectory through autoscaled 1e-16m axes.
    for dim, setter in (([1, 4], axes[0].set_xlim), ([2, 5], axes[0].set_ylim)):
        lo, hi = float(np.min(a[:, dim])), float(np.max(a[:, dim]))
        if hi-lo < .02:
            center = .5*(lo+hi)
            setter(center-.02, center+.02)
    axes[0].set(xlabel='Start-body x [m]', ylabel='Start-body y [m]')
    t = a[:, 0]-a[0, 0]
    for col, label in [(3, 'Mocap'), (6, 'Wheel'), (7, 'IMU yaw'), (8, 'Gyro integral')]:
        axes[1].plot(t, np.degrees(a[:, col]), label=label)
    axes[1].set(xlabel='Elapsed [s]', ylabel='Relative yaw [deg]')
    axes[2].plot(t[5:-5], a[5:-5, 12], label='Mocap wz')
    axes[2].plot(t, a[:, 15], label='Wheel wz')
    axes[2].plot(t, a[:, 9], label='IMU gyro z')
    axes[2].set(xlabel='Elapsed [s]', ylabel='Angular velocity [rad/s]')
    for axis in axes:
        axis.legend()
        axis.grid(alpha=.3)
    fig.savefig(folder/'comparison.png', dpi=150)
    plt.close(fig)


class Menu:
    def __init__(self, args):
        import rospy
        import rosgraph
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu
        self.rospy = rospy
        self.args = args
        self.config = load_config(args.config)
        if args.robot_id:
            self.config['robot_id'] = args.robot_id
        self.latest, self.lock = {}, threading.Lock()
        self.subscribers = []
        self.client = None
        self.last_folder = None
        self.pose_type, self.odom_type, self.imu_type = PoseStamped, Odometry, Imu
        robot_ip = args.robot_ip or address(self.config['robot_id'])
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect((robot_ip, 22))
            host = sock.getsockname()[0]
        finally:
            sock.close()
        os.environ.pop('ROS_HOSTNAME', None)
        os.environ['ROS_IP'] = args.host_ip or host
        os.environ['ROS_MASTER_URI'] = args.master or 'http://%s:11311/' % os.environ['ROS_IP']
        print('ROS master:', os.environ['ROS_MASTER_URI'], '| ROS_IP:', os.environ['ROS_IP'])
        if not rosgraph.is_master_online():
            raise ValueError('ROS master 未连接；先用基本菜单 1、14 启动硬件')
        rospy.init_node('worm_mocap_calibration', anonymous=True, disable_signals=True)
        self.subscribe()

    @property
    def ns(self):
        return '/robot_%d' % self.config['robot_id']

    def save(self):
        self.args.config.parent.mkdir(parents=True, exist_ok=True)
        write_json(self.args.config, self.config)
        print('配置：', self.args.config)

    def subscribe(self):
        for subscriber in self.subscribers:
            subscriber.unregister()
        self.subscribers = []
        with self.lock:
            self.latest.clear()
        streams = {'odom': (self.ns+'/odom', self.odom_type), 'imu': (self.ns+'/imu', self.imu_type)}
        if self.config['mocap_topic']:
            streams['mocap'] = (self.config['mocap_topic'], self.pose_type)
        for key, (topic, msg_type) in streams.items():
            self.subscribers.append(self.rospy.Subscriber(topic, msg_type, self.receive, callback_args=key,
                                                          queue_size=1, tcp_nodelay=True))

    def receive(self, message, key):
        with self.lock:
            self.latest[key] = (time.monotonic(), message)

    def configure(self):
        rid = input('机器人编号（回车保留 %d）：' % self.config['robot_id']).strip()
        if rid:
            if int(rid) not in range(1, 7):
                raise ValueError('编号必须为 1～6')
            if int(rid) != self.config['robot_id']:
                raise ValueError('切车请退出后加 --robot-id N 重启，确保 ROS 网络路由重新检查')
        server = input('动捕 VRPN 服务器 IP（回车保留 %s）：' % self.config['server']).strip()
        if server:
            self.config['server'] = server
        poses = [topic for topic, typ in self.rospy.get_published_topics() if typ == 'geometry_msgs/PoseStamped']
        for i, topic in enumerate(poses, 1):
            print('%d %s' % (i, topic))
        answer = input('动捕 PoseStamped 话题序号/完整名称（回车保留 %s）：' % self.config['mocap_topic']).strip()
        if answer:
            self.config['mocap_topic'] = poses[int(answer)-1] if answer.isdigit() and 1 <= int(answer) <= len(poses) else answer
        topic = self.config['mocap_topic']
        if not topic.startswith('/') or any(ch.isspace() for ch in topic):
            raise ValueError('话题须为 / 开头且不含空白的完整名称')
        print('外参定义：刚体原点在车体中的 xyz（米）；rpy 是刚体坐标系相对车体的姿态（度）。')
        print('IMU rpy 同理：IMU 坐标系相对车体。请核对现有 TF 和实物；不是 world→map。')
        for key, prompt in [('base_to_marker_xyz_m', '刚体 xyz，米'), ('base_to_marker_rpy_deg', '刚体 rpy，度'),
                            ('base_to_imu_rpy_deg', 'IMU rpy，度')]:
            answer = input('%s（当前 %s，回车保留）：' % (prompt, self.config[key])).strip()
            if answer:
                values = [float(v) for v in answer.replace(',', ' ').split()]
                if len(values) != 3 or not all(math.isfinite(v) for v in values):
                    raise ValueError('必须输入三个有限数值')
                self.config[key] = values
        answer = input('动捕时间修正秒数，加到 header.stamp（当前 %s，回车保留）：' % self.config['mocap_stamp_offset_s']).strip()
        if answer:
            value = float(answer)
            if not math.isfinite(value):
                raise ValueError('时间偏移须为有限数值')
            self.config['mocap_stamp_offset_s'] = value
        self.config['world_z_up_confirmed'] = input('已验证动捕米制、Z向上、逆时针yaw为正？输入 YES：') == 'YES'
        self.config['extrinsics_confirmed'] = input('刚体和 IMU 外参已经实测确认？输入 YES：') == 'YES'
        self.config['time_alignment_confirmed'] = input('已检查时钟/采样时延，当前时间修正适用？输入 YES（否则只预览）：') == 'YES'
        self.save()
        self.subscribe()

    def start_vrpn(self):
        import rosnode
        if '/vrpn_client_node' in rosnode.get_node_names():
            print('已有 VRPN 客户端，不重复启动。请选 0 选择其真实话题。')
            return
        if self.client and self.client.poll() is None:
            print('本菜单的 VRPN 客户端仍在运行')
            return
        server = input('VRPN 服务器 IP（回车用 %s）：' % self.config['server']).strip() or self.config['server']
        if not server:
            raise ValueError('需提供实际动捕服务器 IP')
        self.config['server'] = server
        self.save()
        self.args.output.mkdir(parents=True, exist_ok=True)
        log = self.args.output/'vrpn_client.log'
        with log.open('ab') as stream:
            self.client = subprocess.Popen(['roslaunch', str(ROOT/'integration/mocap/vrpn_calibration.launch'),
                                            'server:='+server], stdout=stream, stderr=subprocess.STDOUT,
                                           start_new_session=True)
        print('已启动仅发布姿态的 VRPN 客户端；不发布 TF。日志：', log)
        print('等待数秒后选 0，选择正确刚体话题。')

    def check(self, require_stopped=False, require_imu=True):
        if not self.config['mocap_topic']:
            raise ValueError('先选 0 配置实际动捕话题')
        if self.rospy.get_param('/use_sim_time', False):
            raise ValueError('当前 use_sim_time=true，请使用真实硬件时间')
        if self.rospy.get_param(self.ns+'/nav_twist_bridge/enabled', False):
            raise ValueError('自主速度仍开启；先在基本测试菜单选 3 切到键盘遥控')
        problems = []
        with self.lock:
            latest = dict(self.latest)
        for key in (('mocap', 'odom', 'imu') if require_imu else ('mocap', 'odom')):
            if key not in latest or time.monotonic()-latest[key][0] > .5:
                problems.append(key+' 未收到新鲜数据')
                continue
            message = latest[key][1]
            age = self.rospy.Time.now().to_sec()-message.header.stamp.to_sec()
            if key == 'mocap':
                age -= float(self.config['mocap_stamp_offset_s'])
            print('%s: frame=%s，当前消息年龄 %.3fs' % (key, message.header.frame_id, age))
            if abs(age) > .5:
                problems.append(key+' 时间戳偏差/延迟超过 0.5s')
        if require_stopped and 'odom' in latest:
            v = latest['odom'][1].twist.twist
            if math.hypot(v.linear.x, v.linear.y) > .015 or abs(v.angular.z) > .02:
                problems.append('车辆未停稳')
        if problems:
            raise ValueError('; '.join(problems))
        print('数据预检查通过。外参和时间确认状态：', {k: self.config[k] for k in
              ('world_z_up_confirmed', 'extrinsics_confirmed', 'time_alignment_confirmed')})

    def trial(self, kind=None):
        import rosgraph
        import yaml
        self.check(require_stopped=True, require_imu=kind != 'marker_offset')
        if kind is None:
            for i, (_, label) in enumerate(KINDS, 1):
                print('%d %s' % (i, label))
            choice = int(input('动作序号：'))
            if not 1 <= choice <= len(KINDS):
                raise ValueError('动作序号应为 1～8')
            kind = KINDS[choice-1][0]
        else:
            print('刚体偏移采集：低速原地逆时针至少一圈 → 停车1秒 → 顺时针至少一圈 → 停稳。')
            print('可以中间平移换位置；平移段自动排除。每段有效转角至少120°，不要一边平移一边转。')
            print('本功能不使用异常的 IMU gyro，不拟合 Z 或安装角。')
        label = input('速度档/次数/地面/电量等标签（例 0.10m_s trial01）：').strip()
        input('确认车辆停稳；按回车开始录包（不会自动运动）：')
        self.check(require_stopped=True, require_imu=kind != 'marker_offset')
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        folder = self.args.output/('worm%d' % self.config['robot_id'])/(stamp+'_'+kind)
        folder.mkdir(parents=True)
        params = self.rospy.get_param(self.ns, {})
        (folder/'parameters.yaml').write_text(yaml.safe_dump(params, allow_unicode=True))
        publishers = dict(rosgraph.Master(self.rospy.get_name()).getSystemState()[0]).get(self.ns+'/odom', [])
        old, scale_parameters = {}, {}
        for key in SCALES:
            matches = [(node.rstrip('/')+'/'+key, self.rospy.get_param(node.rstrip('/')+'/'+key)) for node in publishers
                       if self.rospy.has_param(node.rstrip('/')+'/'+key)]
            if len(matches) == 1:
                path, old[key] = matches[0]
                scale_parameters[path] = old[key]
        metadata = {'config': dict(self.config), 'kind': kind, 'label': label, 'old_scales': old,
                    'status': 'recording', 'odom_publishers': publishers,
                    'scale_parameters': scale_parameters,
                    'ros_master_uri': os.environ['ROS_MASTER_URI'], 'ros_ip': os.environ['ROS_IP']}
        write_json(folder/'trial.json', metadata)
        topics = [self.config['mocap_topic'], self.ns+'/odom', self.ns+'/imu', self.ns+'/imu_on_board',
                  self.ns+'/robot_pose_ekf/odom_combined', self.ns+'/cmd_vel', self.ns+'/nav_cmd_vel',
                  self.ns+'/imu_raw', self.ns+'/odometry/filtered', self.ns+'/odometry_ready',
                  '/diagnostics', '/tf', '/tf_static', '/rosout']
        recorder = None
        with (folder/'rosbag.log').open('wb') as log:
            try:
                recorder = subprocess.Popen(['rosbag', 'record', '--buffsize=128', '-O', str(folder/'data.bag')]+topics,
                                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                deadline = time.monotonic()+8
                while not (folder/'data.bag.active').exists():
                    if recorder.poll() is not None or time.monotonic() > deadline:
                        raise ValueError('rosbag 未成功启动，请查看 '+str(folder/'rosbag.log'))
                    time.sleep(.1)
                print('正在录制，先静止 3 秒…')
                time.sleep(3)
                self.check(require_stopped=True, require_imu=kind != 'marker_offset')
                start = self.rospy.Time.now().to_sec()
                print('现在可以去键盘窗口执行动作。'+('完成正反两段原地旋转。' if kind == 'marker_offset' else '静止实验保持不动 120 秒。'))
                input('完成动作并在键盘窗口停车、停稳后，回到此处按回车结束：')
                stop = self.rospy.Time.now().to_sec()
                try:
                    self.check(require_stopped=True, require_imu=kind != 'marker_offset')
                except ValueError as exc:
                    metadata['stop_problem'] = str(exc)
                print('继续静止 3 秒，保存终点…')
                time.sleep(3)
                self.check(require_stopped=True, require_imu=kind != 'marker_offset')
                end_params = self.rospy.get_param(self.ns, {})
                (folder/'parameters_end.yaml').write_text(yaml.safe_dump(end_params, allow_unicode=True))
                metadata['parameters_changed'] = [key for key, value in scale_parameters.items()
                                                  if self.rospy.get_param(key, None) != value]
                metadata['analysis_window'] = [start-1., stop+2.]
                metadata['status'] = 'complete'
            except BaseException:
                metadata['status'] = 'interrupted'
                raise
            finally:
                if recorder:
                    stop_process(recorder)
                    if recorder.returncode not in (0, 130, -signal.SIGINT):
                        metadata['status'] = 'recorder_error'
                write_json(folder/'trial.json', metadata)
                self.last_folder = folder
        if kind == 'marker_offset':
            self.fit_offsets([folder])
        else:
            report_trial(folder)

    def fit_offsets(self, folders=None):
        if folders is None:
            candidates = sorted((self.args.output/('worm%d' % self.config['robot_id'])).glob('*/trial.json'), reverse=True)[:30]
            for i, path in enumerate(candidates, 1):
                meta = json.loads(path.read_text())
                print('%d %s [%s]' % (i, path.parent.name, meta.get('status', '?')))
            answer = input('输入实验序号，多个用空格/逗号分隔；回车用最近采集：').strip()
            if not answer:
                if self.last_folder is None:
                    raise ValueError('请指定已有实验，或先选5采集')
                folders = [self.last_folder]
            else:
                indices = [int(v) for v in answer.replace(',', ' ').split()]
                if not indices or any(i < 1 or i > len(candidates) for i in indices):
                    raise ValueError('实验序号无效')
                folders = [candidates[i-1].parent for i in indices]
        result, report_folder = fit_offset_folders(folders, self.config, self.args.output)
        if result['valid_for_apply'] and input('输入 YES 保存拟合 x/y 到当前配置并立即生效，其他输入仅保留报告：') == 'YES':
            self.config = apply_marker_fit(self.args.config, self.config, result)
            result['applied'] = True
            write_json(report_folder/'marker_offset_fit.json', result)
            with (report_folder/'report.md').open('a') as stream:
                stream.write('\n已保存 x/y 到当前配置，旧配置已备份；当前菜单立即使用新偏移。\n')

    def run(self):
        try:
            while not self.rospy.is_shutdown():
                print('\n=== worm%d 动捕标定：%s ===' % (self.config['robot_id'], self.config['mocap_topic'] or '未选刚体'))
                print('0 配置/选择刚体  1 启动VRPN客户端  2 检查数据\n3 记录一次动作并分析  4 重新分析最近实验\n5 采集并拟合刚体偏移（手动正反转）  6 用已有实验拟合偏移  q 退出')
                key = input('请选择：').strip()
                if key == 'q':
                    break
                try:
                    if key == '0': self.configure()
                    elif key == '1': self.start_vrpn()
                    elif key == '2': self.check()
                    elif key == '3': self.trial()
                    elif key == '4' and self.last_folder:
                        meta = json.loads((self.last_folder/'trial.json').read_text())
                        if meta['kind'] == 'marker_offset': self.fit_offsets([self.last_folder])
                        else: report_trial(self.last_folder)
                    elif key == '5': self.trial('marker_offset')
                    elif key == '6': self.fit_offsets()
                    else: print('无效选项或尚无实验')
                except (ValueError, OSError, self.rospy.ROSException) as exc:
                    print('操作未完成：', exc)
        finally:
            if self.client:
                stop_process(self.client)
            print('已退出；本工具不控制运动，请在键盘窗口确认车辆停车。')


def stop_process(process):
    if process.poll() is not None:
        return
    for sig, timeout in ((signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG)
    parser.add_argument('--robot-id', type=int, choices=range(1, 7))
    parser.add_argument('--robot-ip', help='用于选择主机网卡路由，默认按车辆网卡配置选择')
    parser.add_argument('--host-ip')
    parser.add_argument('--master', help='默认使用当前主机到机器人网段的地址:11311')
    parser.add_argument('--output', type=Path, default=ROOT/'calibration_results/mocap')
    parser.add_argument('--analyze', type=Path, help='离线重新分析含 trial.json 和 data.bag 的实验目录，不连接 ROS master')
    parser.add_argument('--fit-marker-offset', type=Path, nargs='+', help='用已有实验目录离线拟合刚体水平偏移')
    parser.add_argument('--apply-fit', action='store_true', help='离线拟合通过后保存 x/y 到 --config，并备份原配置')
    parser.add_argument('--use-config', action='store_true', help='离线分析时显式采用 --config 的新外参/时间修正，保留采集参数')
    args = parser.parse_args()
    if args.analyze and args.fit_marker_offset:
        parser.error('--analyze 与 --fit-marker-offset 不能同时使用')
    if args.apply_fit and not args.fit_marker_offset:
        parser.error('--apply-fit 仅用于 --fit-marker-offset')
    if args.fit_marker_offset:
        config = load_config(args.config)
        result, folder = fit_offset_folders(args.fit_marker_offset, config, args.output)
        if args.apply_fit:
            config = apply_marker_fit(args.config, config, result)
            result['applied'] = True
            write_json(folder/'marker_offset_fit.json', result)
            with (folder/'report.md').open('a') as stream:
                stream.write('\n已按 --apply-fit 保存 x/y，旧配置已备份。其他已打开菜单需重新加载。\n')
    elif args.analyze:
        if args.use_config:
            path = args.analyze/'trial.json'
            metadata = json.loads(path.read_text())
            updated = load_config(args.config)
            if updated['robot_id'] != metadata['config']['robot_id'] or updated['mocap_topic'] != metadata['config']['mocap_topic']:
                raise ValueError('重新分析不能更换录包的机器人或刚体话题')
            backup = args.analyze/('trial_before_reanalysis_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
            backup.write_bytes(path.read_bytes())
            metadata['config'] = updated
            write_json(path, metadata)
        report_trial(args.analyze)
    else:
        Menu(args).run()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n测量中断，已尝试关闭录包；请在键盘窗口确认停车。')
    except (ValueError, OSError) as exc:
        raise SystemExit(str(exc))
