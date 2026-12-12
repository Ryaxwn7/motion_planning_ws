#!/usr/bin/env python3
"""Interactive single-vehicle mapping/localization/navigation workflow."""
from worm_address import address
import os
import json
import shlex
import sys
import socket
import errno
import xmlrpc.client
import subprocess
import time
import inspect
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import rosgraph
import rosnode
import rospy
import tf2_ros
import yaml
from nav_msgs.msg import OccupancyGrid
from worm_ssh import RobotSSH
from worm_menu_utils import parse_robot_ids, stop_launch_parents

ROOT = Path(__file__).resolve().parents[1]
ROBOT_IDS = range(1, 7)
RUNTIME = Path.home()/'.cache/worm_basic_test'
RUNTIME.mkdir(parents=True, exist_ok=True)


def quoted(args):
    return ' '.join(shlex.quote(str(a)) for a in args)


class ProbeTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 1.0
        return connection


def prune_exited_nodes(names):
    """Only unregister refused endpoints, never timeouts or merely slow nodes."""
    master = rosgraph.Master('/worm_basic_menu_cleanup')
    remaining = []
    for name in names:
        try:
            uri = master.lookupNode(name)
        except rosgraph.MasterError:
            continue
        try:
            xmlrpc.client.ServerProxy(uri, transport=ProbeTransport()).getPid('/worm_basic_menu_cleanup')
        except OSError as exc:
            if exc.errno != errno.ECONNREFUSED:
                remaining.append(name)
                continue
            # A newly registered process with the same name must be preserved.
            try:
                if master.lookupNode(name) == uri:
                    rosnode.cleanup_master_blacklist(master, [name])
                    print('已清理退出节点的残留注册：', name)
                else:
                    remaining.append(name)
            except rosgraph.MasterError:
                pass
        except Exception:
            remaining.append(name)
        else:
            remaining.append(name)
    return remaining


class Menu:
    def __init__(self):
        self.ssh = RobotSSH()
        self.rid = 1
        self.map_file = None
        self.ready = False
        self.tf_buffer = None
        self.tf_listener = None
        try:
            saved=json.loads((RUNTIME/'session.json').read_text())
            if saved.get('robot_id') in ROBOT_IDS: self.rid=saved['robot_id']
            if saved.get('map_file') and Path(saved['map_file']).is_file(): self.map_file=Path(saved['map_file'])
        except (ValueError,OSError): pass
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.connect((address(self.rid), 22))
        self.host_ip = sock.getsockname()[0]
        sock.close()
        os.environ.pop('ROS_HOSTNAME', None)
        os.environ.update(ROS_MASTER_URI='http://%s:11311'%self.host_ip, ROS_IP=self.host_ip)

    def save_session(self):
        (RUNTIME/'session.json').write_text(json.dumps({'robot_id':self.rid,'map_file':str(self.map_file) if self.map_file else None}))

    @property
    def ns(self): return '/robot_%d'%self.rid

    def nodes(self):
        if not rosgraph.is_master_online(): return []
        return rosnode.get_node_names()

    def ros(self):
        if not rosgraph.is_master_online(): raise ValueError('请先选择 1 启动 ROS master')
        if not self.ready:
            rospy.init_node('worm_basic_menu', anonymous=True, disable_signals=True)
            self.tf_buffer=tf2_ros.Buffer()
            self.tf_listener=tf2_ros.TransformListener(self.tf_buffer)
            self.ready=True

    def terminal(self, title, command):
        # No ROS or vehicle process starts in the menu process.
        env_setup=('source '+shlex.quote(str(ROOT/'src/ros_motion_planning/scripts/env.sh'))+
                   ' && unset ROS_HOSTNAME && export ROS_MASTER_URI='+shlex.quote(os.environ['ROS_MASTER_URI'])+
                   ' ROS_IP='+shlex.quote(self.host_ip))
        body=env_setup+' && '+command+'; result=$?; echo "进程退出，状态 $result；按回车关闭窗口"; read -r'
        subprocess.run(['gnome-terminal','--title='+title,'--','bash','-c',body],check=True)

    def remote(self, title, args, robot_id=None):
        self.ros()
        rid = self.rid if robot_id is None else robot_id
        prefix=('source ~/worm_final/devel/setup.bash && '
                'unset ROS_HOSTNAME && export ROS_MASTER_URI='+shlex.quote(os.environ['ROS_MASTER_URI'])+
                ' ROS_IP=%s && '%address(rid)+
                '~/worm_final/integration/network/prepare_ros_network.sh && ')
        launch = next((str(a) for a in args if str(a).endswith('.launch')), 'job')
        pidfile='/tmp/worm_basic_menu_robot_%d_%s.pid'%(rid,launch)
        prefix += 'echo $$ > '+shlex.quote(pidfile)+' && '
        command=quoted(self.ssh.command(rid)+[
                        'bash -lc '+shlex.quote(prefix+'exec '+quoted(args))])
        self.terminal(title,command)

    def profile(self, robot_id=None):
        rid = self.rid if robot_id is None else robot_id
        src=ROOT/('config/portable_robot.worm%d.conf'%rid)
        if not src.is_file(): raise ValueError('该车还没有主机配置：'+str(src))
        dst=RUNTIME/('robot%d.conf'%rid)
        text='source '+shlex.quote(str(src))+'\n'
        text+='ROS_MASTER_URI_VALUE='+shlex.quote(os.environ['ROS_MASTER_URI'])+'\n'
        text+='ROS_IP_VALUE='+shlex.quote(self.host_ip)+'\n'
        dst.write_text(text)
        return dst

    def ensure_stopped(self):
        active=prune_exited_nodes([n for n in self.nodes() if n.startswith(self.ns+'/')])
        if active: raise ValueError('所选车已有节点运行，请先选择 9 停止，再切换建图/定位模式：'+', '.join(active))

    def map_source(self):
        master=rosgraph.Master('/basic_map_inspect')
        return dict(master.getSystemState()[0]).get('/map',[])

    def select_map(self):
        files=sorted((ROOT/'maps').rglob('*.yaml')) if (ROOT/'maps').exists() else []
        for i,p in enumerate(files,1): print('%d. %s'%(i,p))
        answer=input('输入地图序号或 YAML 完整路径：').strip()
        path=files[int(answer)-1] if answer.isdigit() and 1<=int(answer)<=len(files) else Path(answer).expanduser()
        with path.open() as stream: data=yaml.safe_load(stream)
        image=path.parent/str(data['image'])
        if not image.is_file(): raise ValueError('地图图像不存在：'+str(image))
        self.map_file=path.resolve()
        self.save_session()
        print('已选择地图：',self.map_file)

    def ensure_map(self):
        subprocess.run([sys.executable, str(ROOT/'scripts/worm_tf_relay.py'), '--ensure'],
                       check=True, timeout=15)
        if self.map_file is None: self.select_map()
        publishers=self.map_source()
        if publishers and publishers != ['/basic_test_map_server']:
            raise ValueError('已有 /map 发布者，先停止其他地图服务/建图：'+str(publishers))
        if not publishers:
            self.terminal('共用地图服务',quoted(['rosrun','map_server','map_server',str(self.map_file),'__name:=basic_test_map_server']))
            for _ in range(30):
                if self.map_source(): break
                time.sleep(.1)
            else:
                raise ValueError('地图服务未就绪，请检查共用地图终端')

    def localization(self):
        self.ros(); self.ensure_stopped()
        self.ensure_map()
        self.remote('worm%d 定位'%self.rid,['roslaunch','turn_on_wheeltec_robot','worm_gather_bringup.launch',
                    'robot_name:='+self.ns.lstrip('/'),'run_amcl:=true'])
        print('在 RViz 用 2D Pose Estimate 标定该车初始位置和朝向，再低速移动检查扫描与地图重合。')

    def rviz(self):
        self.ros()
        cfg={'Visualization Manager':{'Class':'','Global Options':{'Fixed Frame':'map'},
             'Displays':[{'Class':'rviz/Map','Name':'Map','Enabled':True,'Topic':'/map'},
                         {'Class':'rviz/LaserScan','Name':'Scan','Enabled':True,'Topic':self.ns+'/scan','Size (m)':.03}],
             'Tools':[{'Class':'rviz/Interact'},{'Class':'rviz/MoveCamera'},
                      {'Class':'rviz/SetInitialPose','Topic':self.ns+'/initialpose'},
                      {'Class':'rviz/SetGoal','Topic':self.ns+'/move_base_simple/goal'}]}}
        path=RUNTIME/'basic.rviz';path.write_text(yaml.safe_dump(cfg))
        self.terminal('worm%d RViz'%self.rid,quoted(['rviz','-d',str(path)]))

    def check_localization(self, robot_id=None):
        # A separate node registers with the current master every time. This
        # avoids stale connections after driver or master restarts.
        env=os.environ.copy()
        env.pop('ROS_HOSTNAME',None)
        env.update(ROS_MASTER_URI='http://%s:11311'%self.host_ip,ROS_IP=self.host_ip)
        result=subprocess.run([sys.executable,str(ROOT/'scripts/check_robot_localization.py'),
                               '--robot-id',str(self.rid if robot_id is None else robot_id)],env=env,capture_output=True,text=True,timeout=18)
        if result.returncode:
            raise ValueError((result.stderr or result.stdout).strip() or '定位检查失败')
        print(result.stdout.strip())

    @staticmethod
    def select_robots(default_all=False):
        text = input('机器人编号（如 1 3 4 或 1,3,4，all=全部%s）：' %
                     ('，回车=全部' if default_all else '')).strip()
        return parse_robot_ids(text or ('all' if default_all else ''))

    @staticmethod
    def parallel(robot_ids, function):
        results = {}
        with ThreadPoolExecutor(max_workers=6) as pool:
            jobs = {pool.submit(function, rid): rid for rid in robot_ids}
            for job in as_completed(jobs):
                rid = jobs[job]
                try:
                    results[rid] = job.result()
                except Exception as exc:
                    print('worm%d 失败：%s' % (rid, exc))
        return results

    def wait_nodes(self, robot_ids, suffixes, timeout=35):
        pending = set(robot_ids)
        deadline = time.monotonic()+timeout
        while pending and time.monotonic() < deadline:
            nodes = set(self.nodes())
            pending = {rid for rid in pending if not all(
                '/robot_%d/%s' % (rid, suffix) in nodes for suffix in suffixes)}
            if pending:
                time.sleep(.3)
        for rid in sorted(pending):
            print('worm%d 等待节点超时：%s；查看对应终端日志' % (rid, ', '.join(suffixes)))
        return [rid for rid in robot_ids if rid not in pending]

    def batch_localization(self, robot_ids):
        self.ros()
        self.ensure_map()
        launched = []
        to_launch = []
        nodes = set(prune_exited_nodes(self.nodes()))
        for rid in robot_ids:
            ns = '/robot_%d' % rid
            if ns+'/amcl' in nodes and ns+'/wheeltec_robot' in nodes:
                print('worm%d 已有定位，复用当前进程' % rid)
                launched.append(rid)
                continue
            if any(n.startswith(ns+'/') for n in nodes):
                print('worm%d 已有部分硬件/其他流程，请先停止该车进程；跳过以避免重复占用串口' % rid)
                continue
            to_launch.append(rid)
        connected = self.parallel(to_launch, self.ssh.command)
        for rid in to_launch:
            if rid not in connected:
                continue
            try:
                self.remote('worm%d 定位' % rid,
                            ['roslaunch', 'turn_on_wheeltec_robot', 'worm_gather_bringup.launch',
                             'robot_name:=robot_%d' % rid, 'run_amcl:=true'], robot_id=rid)
                launched.append(rid)
            except Exception as exc:
                print('worm%d 定位启动失败：%s' % (rid, exc))
        ready = self.wait_nodes(launched, ['amcl', 'wheeltec_robot'])
        print('定位节点已启动：%s；请逐车在 RViz 设置初始位姿并确认扫描对齐。' % ready)
        return ready

    def batch_navigation(self, robot_ids):
        robot_ids = self.batch_localization(robot_ids)
        checked = self.parallel(robot_ids, self.check_localization)
        launched = []
        for rid in robot_ids:
            if rid not in checked:
                continue
            ns = '/robot_%d' % rid
            try:
                rospy.set_param(ns+'/nav_twist_bridge/enabled', False)
                if ns+'/nav_twist_bridge' not in self.nodes():
                    self.remote('worm%d 速度桥接' % rid,
                                ['roslaunch', 'wheeltec_robot_rc', 'nav_twist_bridge.launch',
                                 'robot_name:=robot_%d' % rid], robot_id=rid)
                launched.append(rid)
            except Exception as exc:
                print('worm%d 速度桥接启动失败：%s' % (rid, exc))
        pending = set(launched)
        deadline = time.monotonic()+35
        while pending and time.monotonic() < deadline:
            pubs, subs, _ = rosgraph.Master('/basic_batch_bridge_check').getSystemState()
            pending = {rid for rid in pending if not (
                '/robot_%d/nav_twist_bridge' % rid in dict(subs).get('/robot_%d/nav_cmd_vel' % rid, []) and
                '/robot_%d/nav_twist_bridge' % rid in dict(pubs).get('/robot_%d/cmd_vel' % rid, []))}
            if pending:
                time.sleep(.3)
        started = []
        for rid in launched:
            if rid in pending:
                print('worm%d 速度桥接未连通，跳过导航' % rid)
                continue
            try:
                if '/robot_%d/move_base' % rid not in self.nodes():
                    self.terminal('worm%d 主机导航' % rid,
                                  quoted([ROOT/'scripts/port_robot.sh', 'launch', self.profile(rid)]))
                started.append(rid)
            except Exception as exc:
                print('worm%d 导航启动失败：%s' % (rid, exc))
        ready = self.wait_nodes(started, ['move_base'])
        print('定位+导航已启动：%s；速度保持关闭，确认定位后用 18 批量开启。' % ready)

    def enable_navigation(self, robot_ids):
        self.ros()
        nodes = set(self.nodes())
        for rid in robot_ids:
            ns = '/robot_%d' % rid
            if any(n.startswith(ns+'/') and 'teleop' in n for n in nodes):
                raise ValueError('worm%d 仍有遥控窗口，请先关闭' % rid)
            if not {ns+'/move_base', ns+'/nav_twist_bridge'} <= nodes:
                raise ValueError('worm%d 未启动导航和速度桥接' % rid)
        checked = self.parallel(robot_ids, self.check_localization)
        if len(checked) != len(robot_ids):
            raise ValueError('部分车辆定位预检失败，本次未开启任何导航速度')
        if input('确认 %s 的扫描均对齐、车旁安全？输入 YES 同时开启速度：' % robot_ids) != 'YES':
            return
        enabled = []
        try:
            for rid in robot_ids:
                enabled.append(rid)
                rospy.set_param('/robot_%d/nav_twist_bridge/enabled' % rid, True)
        except Exception:
            for rid in enabled:
                try:
                    rospy.set_param('/robot_%d/nav_twist_bridge/enabled' % rid, False)
                except Exception:
                    pass
            raise
        print('已开启导航速度：', robot_ids)

    def remote_job(self, rid, code):
        setup = ('source ~/worm_final/devel/setup.bash && unset ROS_HOSTNAME && '
                 'export ROS_MASTER_URI=%s ROS_IP=%s && python -c %s' %
                 (shlex.quote(os.environ['ROS_MASTER_URI']), address(rid), shlex.quote(code)))
        return subprocess.run(self.ssh.command(rid, tty=False)+[
            'bash -lc '+shlex.quote(setup)], check=True, timeout=20)

    def stop_motion(self, robot_ids):
        self.ros()
        from actionlib_msgs.msg import GoalID
        from geometry_msgs.msg import Twist
        errors = []
        # Disable every bridge before any SSH wait; cancellation and zero
        # commands also cover running planners and direct keyboard publishers.
        for rid in robot_ids:
            try:
                rospy.set_param('/robot_%d/nav_twist_bridge/enabled' % rid, False)
            except Exception as exc:
                errors.append('worm%d 关闭速度失败：%s' % (rid, exc))
        nodes = self.nodes()
        stop_launch_parents(robot_ids, only_teleop=True)
        teleop = [n for n in nodes if any(n.startswith('/robot_%d/' % rid) for rid in robot_ids)
                  and 'teleop' in n]
        if teleop:
            killed, failed = rosnode.kill_nodes(teleop)
            if failed:
                errors.append('遥控节点未停止：%s' % failed)
        cancel = [rospy.Publisher('/robot_%d/move_base/cancel' % rid, GoalID, queue_size=1)
                  for rid in robot_ids]
        zero = [rospy.Publisher('/robot_%d/nav_cmd_vel' % rid, Twist, queue_size=1)
                for rid in robot_ids]
        try:
            for _ in range(8):
                for pub in cancel:
                    pub.publish(GoalID())
                for pub in zero:
                    pub.publish(Twist())
                time.sleep(.1)
        finally:
            for pub in cancel+zero:
                pub.unregister()
        # Try every selected robot, including drivers missing from this
        # master's registry. Missing registration is not proof of a stopped car.
        active = list(robot_ids)

        def send_zero(rid):
            # The vendor Command message is installed on the robot, not on
            # this Noetic host. Publish there using the real message type.
            code = inspect.getsource(stop_launch_parents)
            code += '\nstop_launch_parents(%r, only_teleop=True)\n' % [rid]
            code += '''import rospy,time
from wheeltec_robot_rc.msg import Command
rospy.init_node('basic_menu_stop',anonymous=True,disable_signals=True)
p=rospy.Publisher('/robot_%d/cmd_vel',Command,queue_size=1)
deadline=time.time()+3
while not p.get_num_connections() and time.time()<deadline: time.sleep(.05)
if not p.get_num_connections(): raise RuntimeError('chassis subscriber unavailable')
for i in range(10):
 p.publish(Command())
 time.sleep(.05)
''' % rid
            self.remote_job(rid, code)

        done = self.parallel(active, send_zero)
        errors.extend('worm%d 底盘零速度发送失败，请检查连接及车辆是否停稳' % rid
                      for rid in active if rid not in done)
        for error in errors:
            print(error)
        print('已关闭速度并发送取消/停车指令：%s；底盘零速度发送成功：%s' %
              (robot_ids, sorted(done)))
        return errors

    def stop_processes(self, robot_ids):
        self.stop_motion(robot_ids)
        active = list(robot_ids)
        # Stop launch parents on both host and robots before killing their
        # children, otherwise respawn can immediately reopen serial devices.
        stop_launch_parents(robot_ids)
        code = inspect.getsource(stop_launch_parents)
        stopped = self.parallel(active, lambda rid: self.remote_job(
            rid, code+'\nstop_launch_parents(%r)\n' % [rid]))
        parent_failures = [rid for rid in active if rid not in stopped]
        time.sleep(1)
        targets = [n for n in self.nodes() if any(
            n.startswith('/robot_%d/' % rid) or n == '/map_to_robot_%d_map_tf' % rid
            for rid in robot_ids)]
        targets = prune_exited_nodes(targets)
        if targets:
            killed, failed = rosnode.kill_nodes(targets)
            if failed:
                print('节点停止失败：', failed)
        time.sleep(1)
        remaining = prune_exited_nodes([n for n in self.nodes() if any(
            n.startswith('/robot_%d/' % rid) for rid in robot_ids)])
        if remaining:
            raise ValueError('仍有节点运行或不可达：'+', '.join(remaining))
        others = [n for n in self.nodes() if any(
            n.startswith('/robot_%d/' % rid) for rid in ROBOT_IDS if rid not in robot_ids)]
        if not others and '/basic_test_map_server' in self.nodes():
            rosnode.kill_nodes(['/basic_test_map_server'])
        if parent_failures:
            raise ValueError('已尝试清理节点，但未确认 worm%s 的远端启动进程已退出，请检查对应终端' % parent_failures)
        print('已停止所选机器人的 ROS 进程：', robot_ids)

    def action(self,key):
        if key=='0':
            value=int(input('机器人编号（1～6）：'))
            if value not in ROBOT_IDS: raise ValueError('机器人编号必须为 1～6')
            self.rid=value
            self.save_session()
        elif key=='1':
            subprocess.run([str(ROOT/'integration/network/prepare_ros_network.sh')],check=True)
            if not rosgraph.is_master_online(): self.terminal('ROS master','roscore')
            else: print('ROS master 已运行')
        elif key=='2':
            self.ros();self.ensure_stopped()
            if self.map_source(): raise ValueError('已有 /map 发布者，先停止地图服务或其他建图进程')
            self.remote('worm%d 建图'%self.rid,['roslaunch','turn_on_wheeltec_robot','multi_mapping.launch',
                'robot_name:='+self.ns.lstrip('/'),'robot_names:='+self.ns.lstrip('/'),'run_map_merge:=true'])
        elif key=='3':
            self.ros()
            if self.ns+'/wheeltec_robot' not in self.nodes(): raise ValueError('先启动建图或定位硬件')
            bridge=self.ns+'/nav_twist_bridge/enabled'
            if rospy.get_param(bridge,False): rospy.set_param(bridge,False)
            self.remote('worm%d 键盘遥控'%self.rid,['env','ROS_NAMESPACE='+self.ns,'roslaunch','wheeltec_robot_rc','keyboard_teleop.launch',
                       'target_robot:='+self.ns.lstrip('/')])
            print('键盘窗口保持焦点，按窗口提示操作；空格/k 停车。遥控结束请关闭该窗口后再开启导航速度。')
        elif key=='4': self.rviz()
        elif key=='5':
            self.ros();rospy.wait_for_message('/map',OccupancyGrid,timeout=5)
            name=input('地图名称（回车用时间命名）：').strip() or time.strftime('site_%Y%m%d_%H%M%S')
            if not name.replace('_','').replace('-','').isalnum(): raise ValueError('名称只允许字母数字下划线和短横线')
            dest=ROOT/'maps/worm'/name;dest.parent.mkdir(parents=True,exist_ok=True)
            if dest.with_suffix('.yaml').exists() or dest.with_suffix('.pgm').exists(): raise ValueError('地图已存在，请换名字')
            subprocess.run(['rosrun','map_server','map_saver','-f',str(dest),'map:=/map'],check=True,timeout=40)
            self.map_file=dest.with_suffix('.yaml');self.save_session();print('已保存：',self.map_file)
        elif key=='6': self.localization()
        elif key=='7':
            self.check_localization()
            if self.ns+'/move_base' in self.nodes(): raise ValueError('本车导航已运行')
            if self.ns+'/nav_twist_bridge' not in self.nodes():
                self.remote('worm%d 速度桥接'%self.rid,['roslaunch','wheeltec_robot_rc','nav_twist_bridge.launch',
                            'robot_name:='+self.ns.lstrip('/')])
            print('等待车端速度桥接连接…')
            deadline=time.time()+45
            while time.time()<deadline:
                pubs,subs,_=rosgraph.Master('/basic_bridge_check').getSystemState()
                if (self.ns+'/nav_twist_bridge' in dict(subs).get(self.ns+'/nav_cmd_vel',[]) and
                        self.ns+'/nav_twist_bridge' in dict(pubs).get(self.ns+'/cmd_vel',[])):
                    break
                time.sleep(.5)
            else:
                raise ValueError('车端速度桥接未连通，导航未启动；请检查新终端的登录和报错')
            self.terminal('worm%d 主机导航'%self.rid,quoted([ROOT/'scripts/port_robot.sh','launch',self.profile()]))
            print('速度桥接默认关闭。先查看代价地图、定位，再选 8；然后用 RViz 2D Nav Goal 发近距离目标。')
        elif key=='8':
            self.enable_navigation([self.rid])
        elif key=='9':
            self.ros()
            if input('停止 %s 的全部 ROS 节点？输入 YES：'%self.ns)!='YES':return
            self.stop_processes([self.rid])
        elif key=='10': self.select_map()
        elif key=='14':
            self.ros();self.ensure_stopped()
            self.remote('worm%d 仅启动硬件'%self.rid,
                        ['roslaunch','turn_on_wheeltec_robot','worm_gather_bringup.launch',
                         'robot_name:='+self.ns.lstrip('/'),'run_amcl:=false'])
            print('等待硬件启动完成后，选 11 检查接口，选 3 打开键盘，再选 13 标定。')
        elif key=='13':
            self.ros()
            self.terminal('worm%d 里程计旋转标定'%self.rid,quoted([ROOT/'scripts/calibrate_worm_odom.sh','--robot-id',self.rid]))
        elif key=='15':
            self.ros()
            self.terminal('worm%d 动捕标定'%self.rid,quoted([ROOT/'scripts/mocap_calibration.sh',
                          '--robot-id',self.rid,'--master',os.environ['ROS_MASTER_URI'],'--host-ip',self.host_ip]))
        elif key=='12':
            command = ('if ! rospack find amcl >/dev/null 2>&1; then '
                       'sudo apt-get install -y --no-install-recommends ros-melodic-amcl || exit 1; fi; '
                       'chmod +x ~/worm_final/src/turn_on_wheeltec_robot/scripts/pub_initial_pose.py; '
                       'rospack find amcl')
            self.remote('worm%d 定位依赖安装'%self.rid,['bash','-c',command])
        elif key=='11':
            self.ros();subprocess.run([str(ROOT/'scripts/port_robot.sh'),'test-hardware',str(self.profile())],check=True)
        elif key=='16':
            self.batch_localization(self.select_robots())
        elif key=='17':
            self.batch_navigation(self.select_robots())
        elif key=='18':
            self.enable_navigation(self.select_robots())
        elif key=='19':
            self.stop_motion(self.select_robots(default_all=True))
        elif key=='20':
            robot_ids = self.select_robots(default_all=True)
            if input('停止 %s 的全部 ROS 进程？输入 YES：' % robot_ids) == 'YES':
                self.stop_processes(robot_ids)
        else: print('无效选项')

    def run(self):
        while True:
            print('\n=== worm%d / %s | 主机 %s ==='%(self.rid,address(self.rid),self.host_ip))
            print('地图：',self.map_file or '尚未选择')
            print('0 选车    1 准备网络与 ROS master\n2 开始建图  3 键盘遥控  4 打开 RViz\n5 保存地图  9 停止本车（切换阶段前执行）\n10 选择已有地图  6 启动定位  7 启动导航\n8 开启导航速度  11 检查硬件接口\n12 安装本车定位依赖（首次使用）\n13 里程计旋转标定  14 仅启动硬件（标定用）\n15 动捕真值标定与误差分析\n16 批量启动定位  17 批量启动定位+导航\n18 批量开启导航速度\n19 停止所有/所选机器人运动\n20 停止所有/所选机器人进程\nq 退出菜单（实验进程仍在各终端中运行）')
            key=input('请选择：').strip()
            if key=='q':break
            try:self.action(key)
            except Exception as exc:print('操作未完成：',exc)

if __name__=='__main__':
    try:Menu().run()
    except KeyboardInterrupt: print('\n菜单已退出，请在实验终端 Ctrl+C 停止进程。')
