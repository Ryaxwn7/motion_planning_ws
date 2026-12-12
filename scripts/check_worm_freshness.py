#!/usr/bin/env python3
"""Read-only host-side scan and TF timing check. No motion topics or services."""
import argparse
import math
import os
import threading
import time

import rosgraph
import rospy
import tf2_ros
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-id', type=int, choices=range(1, 7), default=1)
    parser.add_argument('--duration', type=float, default=30.)
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('duration must be positive and finite')
    if os.environ.get('ROS_IP'):
        os.environ.pop('ROS_HOSTNAME', None)
    if not rosgraph.is_master_online():
        raise SystemExit('ROS master unreachable: '+rosgraph.get_master_uri())
    rospy.init_node('worm_freshness', anonymous=True)
    ns = 'robot_%d' % args.robot_id
    odom, base = ns+'/odom_combined', ns+'/base_footprint'
    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf)
    lock = threading.Lock()
    samples = {'scan': [], 'EKF': [], 'AMCL': []}
    sources = {key: set() for key in samples}
    edges = {(odom, base): 'EKF', ('map', odom): 'AMCL'}

    def record(key, stamp, msg):
        with lock:
            samples[key].append((time.monotonic(), (rospy.Time.now()-stamp).to_sec()))
            sources[key].add(msg._connection_header.get('callerid', '?'))

    def transforms(msg):
        for tr in msg.transforms:
            key = edges.get((tr.header.frame_id.strip('/'), tr.child_frame_id.strip('/')))
            if key:
                record(key, tr.header.stamp, msg)

    tf_sub = rospy.Subscriber('/tf', TFMessage, transforms, queue_size=100)
    scan_sub = rospy.Subscriber('/'+ns+'/scan', LaserScan, lambda m: record('scan', m.header.stamp, m),
                                queue_size=5)
    time.sleep(2)
    begin = time.monotonic()
    missing = stale = total = 0
    ages = []
    while not rospy.is_shutdown() and time.monotonic()-begin < args.duration:
        total += 1
        try:
            pose = buf.lookup_transform('map', base, rospy.Time(0))
            age = (rospy.Time.now()-pose.header.stamp).to_sec()
            ages.append(age)
            stale += age > .5
        except tf2_ros.TransformException:
            missing += 1
        time.sleep(.05)
    end = time.monotonic()
    print('AMCL stamps may be future-dated. Compare arrival gaps. Times in seconds.')
    with lock:
        for key, rows in samples.items():
            data = [(t, age) for t, age in rows if begin <= t <= end]
            if not data:
                print(key, 'NO DATA')
                continue
            stamps = [begin]+[t for t, _ in data]+[end]
            gaps = [b-a for a, b in zip(stamps, stamps[1:])]
            ages_at_rx = sorted(age for _, age in data)
            print('%s %.1f Hz max_gap=%.3f age_p50=%.3f age_max=%.3f publishers=%s' %
                  (key, len(data)/(end-begin), max(gaps), ages_at_rx[len(data)//2],
                   ages_at_rx[-1], sorted(sources[key])))
            if key == 'scan':
                print('scan arrival gaps >0.30s:', sum(g > .30 for g in gaps))
    print('map -> base samples=%d missing=%d stale(>0.50s)=%d max_age=%s' %
          (total, missing, stale, round(max(ages), 3) if ages else 'N/A'))


if __name__ == '__main__':
    main()
