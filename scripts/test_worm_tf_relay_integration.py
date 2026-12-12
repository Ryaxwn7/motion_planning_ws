#!/usr/bin/env python3
"""Exercise the real relay on a private loopback master; never connects to vehicles."""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import time
import xmlrpc.client


def wait_until(predicate, timeout=8):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(.05)
    raise AssertionError('Timed out waiting for isolated ROS fixture')


def main():
    root = Path(__file__).resolve().parents[1]
    output = root/'analysis/worm_tf_relay_test'
    output.mkdir(parents=True, exist_ok=True)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    master = relay_pid = None
    with tempfile.TemporaryDirectory(prefix='worm-tf-test-') as directory:
        env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:%d'%port,
                   ROS_IP='127.0.0.1', ROS_HOME=directory)
        env.pop('ROS_HOSTNAME', None)
        os.environ.update(env)
        os.environ.pop('ROS_HOSTNAME', None)
        try:
            with (output/'master.log').open('w') as log:
                master = subprocess.Popen(['rosmaster', '--core', '-p', str(port)], env=env,
                                          stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            import rosgraph
            import rospy
            from geometry_msgs.msg import TransformStamped
            from tf2_msgs.msg import TFMessage
            wait_until(rosgraph.is_master_online)
            command = [sys.executable, str(root/'scripts/worm_tf_relay.py'), '--ensure']
            subprocess.run(command, env=env, check=True, timeout=15)
            control = rosgraph.Master('/relay_fixture')
            uri = control.lookupNode('/worm_tf_relay')
            relay_pid = xmlrpc.client.ServerProxy(uri).getPid('/relay_fixture')[2]
            subprocess.run(command, env=env, check=True, timeout=15)
            assert relay_pid == xmlrpc.client.ServerProxy(uri).getPid('/relay_fixture')[2]
            # Restart on the same URI while the old relay still owns its lock.
            master.terminate()
            master.wait(timeout=5)
            with (output/'master.log').open('a') as log:
                master = subprocess.Popen(['rosmaster', '--core', '-p', str(port)], env=env,
                                          stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            wait_until(rosgraph.is_master_online)
            subprocess.run(command, env=dict(env, ROS_HOSTNAME='stale.invalid'), check=True, timeout=15)
            uri = control.lookupNode('/worm_tf_relay')
            previous_pid = relay_pid
            relay_pid = xmlrpc.client.ServerProxy(uri).getPid('/relay_fixture')[2]
            assert relay_pid != previous_pid
            rospy.init_node('relay_fixture', disable_signals=True)
            dynamic, static, late = [], [], []
            subscribers = [rospy.Subscriber('/tf', TFMessage, dynamic.append, queue_size=100),
                           rospy.Subscriber('/tf_static', TFMessage, static.append, queue_size=100)]
            dyn_pubs, static_pubs = {}, {}
            for rid in [1, 3, 6]:
                dyn_pubs[rid] = rospy.Publisher('/robot_%d/tf'%rid, TFMessage, queue_size=1)
                static_pubs[rid] = rospy.Publisher('/robot_%d/tf_static'%rid, TFMessage, queue_size=1, latch=True)
            wait_until(lambda: all(p.get_num_connections() for p in list(dyn_pubs.values())+list(static_pubs.values())))
            def item(parent, child):
                transform = TransformStamped()
                transform.header.frame_id = parent
                transform.child_frame_id = child
                transform.transform.rotation.w = 1.
                return transform
            for rid in [1, 3, 6]:
                ns = 'robot_%d'%rid
                static_pubs[rid].publish(TFMessage(transforms=[item(ns+'/base', ns+'/laser'),
                                                              item(ns+'/base', ns+'/gyro_link')]))
                dyn_pubs[rid].publish(TFMessage(transforms=[item('map', ns+'/odom')]))
            wait_until(lambda: len(dynamic) >= 3 and any(len(m.transforms) == 6 for m in static))
            # A late subscriber must get all cars, not just the last static publisher.
            subscribers.append(rospy.Subscriber('/tf_static', TFMessage, late.append, queue_size=1))
            wait_until(lambda: late and len(late[-1].transforms) == 6)
            dyn_pubs[1].publish(TFMessage(transforms=[item('map', 'robot_3/forbidden')]))
            time.sleep(.3)
            assert not any(t.child_frame_id.endswith('/forbidden') for m in dynamic for t in m.transforms)
            # Relay output must never feed back into the local input topics.
            state = control.getSystemState()
            pubs = dict(state[0]); subs = dict(state[1])
            assert pubs['/tf'] == ['/worm_tf_relay']
            assert '/worm_tf_relay' not in subs.get('/tf', [])
            assert '/worm_tf_relay' not in subs.get('/tf_static', [])
            result = {'passed': True, 'master': env['ROS_MASTER_URI'], 'singleton_verified': True,
                      'dynamic_frames': sorted({t.child_frame_id for m in dynamic for t in m.transforms}),
                      'late_static_count': len(late[-1].transforms), 'cross_robot_frames_rejected': True,
                      'one_way_no_feedback': True, 'robot_connections': False}
            (output/'results.json').write_text(json.dumps(result, indent=2)+'\n')
            print(json.dumps(result, indent=2))
            rospy.signal_shutdown('isolated fixture complete')
        finally:
            if relay_pid:
                try:
                    os.kill(relay_pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
            if master:
                master.terminate()
                try:
                    master.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    master.kill()
                    master.wait()


if __name__ == '__main__':
    main()
