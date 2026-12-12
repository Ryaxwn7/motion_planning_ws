#!/usr/bin/env python3
"""Host-only, one-way relay from vehicle-local TF topics to the shared host tree."""
import argparse
import fcntl
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rosgraph
import rospy
from tf2_msgs.msg import TFMessage


def owned_transform(transform, namespace):
    child = transform.child_frame_id.lstrip('/')
    parent = transform.header.frame_id.lstrip('/')
    return child.startswith(namespace+'/') and (parent == 'map' or parent.startswith(namespace+'/'))


class Relay:
    def __init__(self):
        self.static = {}
        self.lock = threading.Lock()
        self.dynamic_pub = rospy.Publisher('/tf', TFMessage, queue_size=10, tcp_nodelay=True)
        self.static_pub = rospy.Publisher('/tf_static', TFMessage, queue_size=1, latch=True,
                                          tcp_nodelay=True)
        ids = rospy.get_param('~robot_ids', [1, 2, 3, 4, 5, 6])
        self.subs = []
        for rid in ids:
            ns = 'robot_%d'%int(rid)
            for suffix, callback in [('tf', self.dynamic_cb), ('tf_static', self.static_cb)]:
                self.subs.append(rospy.Subscriber('/'+ns+'/'+suffix, TFMessage, callback,
                                                 callback_args=ns, queue_size=1,
                                                 buff_size=1024*1024, tcp_nodelay=True))

    def dynamic_cb(self, message, namespace):
        transforms = [t for t in message.transforms if owned_transform(t, namespace)]
        if transforms:
            self.dynamic_pub.publish(TFMessage(transforms=transforms))

    def static_cb(self, message, namespace):
        # Every publisher has its own latch. Keep the union for late host listeners.
        with self.lock:
            for transform in message.transforms:
                if owned_transform(transform, namespace):
                    self.static[transform.child_frame_id.lstrip('/')] = transform
            if self.static:
                self.static_pub.publish(TFMessage(transforms=[self.static[k] for k in sorted(self.static)]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ensure', action='store_true', help='start singleton detached if needed')
    args, _ = parser.parse_known_args()
    if os.environ.get("ROS_IP"):
        os.environ.pop("ROS_HOSTNAME", None)
    uri = os.environ.get('ROS_MASTER_URI', 'http://localhost:11311')
    key = hashlib.sha256(uri.encode()).hexdigest()[:16]
    if args.ensure:
        if not rosgraph.is_master_online():
            parser.error('ROS master unavailable; start the master first')
        def ready():
            try:
                address = rosgraph.Master('/worm_tf_relay_check').lookupNode('/worm_tf_relay')
                import xmlrpc.client
                class Transport(xmlrpc.client.Transport):
                    def make_connection(self, host):
                        connection = super().make_connection(host)
                        connection.timeout = 2
                        return connection
                return xmlrpc.client.ServerProxy(address, transport=Transport()).getPid('/worm_tf_relay_check')[0] == 1
            except Exception:
                return False
        if ready():
            return
        log = Path('/tmp/worm_tf_relay_'+key+'.log')
        with log.open('ab') as output:
            proc = subprocess.Popen([sys.executable, str(Path(__file__).resolve())],
                                    stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        deadline = time.monotonic()+8
        while time.monotonic() < deadline:
            if ready():
                print('Worm host TF relay ready; log '+str(log))
                return
            time.sleep(.1)
        raise SystemExit('TF relay failed to start; inspect '+str(log))
    # Held for process lifetime; simultaneous menu/navigation starts cannot register duplicates.
    with open('/tmp/worm_tf_relay_'+key+'.lock', 'a') as lock:
        deadline = time.monotonic()+6
        while True:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                break
            except BlockingIOError:
                if time.monotonic() >= deadline:
                    print('Relay lock still held for '+uri, file=sys.stderr)
                    return
                time.sleep(.2)
        master = rosgraph.Master('/worm_tf_relay')
        master_pid = master.getPid()
        rospy.init_node('worm_tf_relay', disable_signals=False)
        relay = Relay()
        rospy.loginfo('Vehicle-local TF relay ready: local topics -> shared /tf and /tf_static')
        # A restarted master loses all registrations. Release the singleton
        # lock so --ensure can register fresh subscribers and publishers.
        while not rospy.is_shutdown():
            time.sleep(1)
            try:
                current_pid = master.getPid()
            except (OSError, rosgraph.MasterException):
                continue
            if current_pid != master_pid:
                rospy.signal_shutdown('ROS master restarted')
                break


if __name__ == '__main__':
    main()
