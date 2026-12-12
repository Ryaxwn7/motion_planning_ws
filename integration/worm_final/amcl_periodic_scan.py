#!/usr/bin/env python
"""Feed AMCL fresh scans at a fixed rate and force stationary updates."""
import threading
import rospy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty


class PeriodicScan(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.sent = rospy.Time(0)
        rate = float(rospy.get_param('~rate', 2.0))
        self.max_age = float(rospy.get_param('~max_scan_age', .5))
        if rate <= 0 or self.max_age <= 0:
            raise ValueError('rate and max_scan_age must be positive')
        self.service = rospy.get_param('~update_service', 'request_nomotion_update')
        self.update = rospy.ServiceProxy(self.service, Empty, persistent=True)
        self.pub = rospy.Publisher('amcl_scan', LaserScan, queue_size=1)
        self.sub = rospy.Subscriber('scan', LaserScan, self.receive, queue_size=1,
                                    buff_size=4*1024*1024, tcp_nodelay=True)
        self.timer = rospy.Timer(rospy.Duration(1.0/rate), self.tick)

    def receive(self, scan):
        with self.lock:
            self.latest = scan

    def tick(self, event):
        with self.lock:
            scan = self.latest
        if scan is None or scan.header.stamp <= self.sent:
            return
        age = (rospy.Time.now()-scan.header.stamp).to_sec()
        if not 0 <= age <= self.max_age:
            rospy.logwarn_throttle(5, 'AMCL periodic update skipped: scan age %.3fs', age)
            return
        if not self.pub.get_num_connections():
            return
        try:
            self.update()
        except (rospy.ROSException, rospy.ServiceException) as exc:
            self.update.close()
            self.update = rospy.ServiceProxy(self.service, Empty, persistent=True)
            rospy.logwarn_throttle(5, 'AMCL periodic update unavailable: %s', exc)
            return
        # Service discovery/reconnect may block; never publish the pre-call scan.
        with self.lock:
            scan = self.latest
        if scan is None or scan.header.stamp <= self.sent:
            return
        age = (rospy.Time.now()-scan.header.stamp).to_sec()
        if not 0 <= age <= self.max_age:
            return
        self.pub.publish(scan)
        self.sent = scan.header.stamp


if __name__ == '__main__':
    rospy.init_node('amcl_periodic_scan')
    PeriodicScan()
    rospy.spin()
