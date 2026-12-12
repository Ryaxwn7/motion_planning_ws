#!/usr/bin/env python3
"""Freeze position-based groups and jointly choose separated gathering centers."""
import json
import threading
import math
import numpy as np
import rospy
import tf2_ros
import rosnode
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import UInt8, String
from formation_msgs.msg import ShapeTask
from formation_host.group_gather_core import partition, separated_centers


class Coordinator:
    def __init__(self):
        self.ids = rospy.get_param('~robot_ids', [1,2,3,4,5,6])
        if not self.ids or len(set(self.ids)) != len(self.ids): raise ValueError('Unique robot IDs required')
        self.prefix = rospy.get_param('~namespace_prefix', 'robot_')
        self.timeout = float(rospy.get_param('~pose_timeout', 1.0))
        self.tf = tf2_ros.Buffer(); self.listener = tf2_ros.TransformListener(self.tf)
        self.received = {}; self.map = None; self.lock = threading.Lock(); self.busy = False
        self.task_id = int(rospy.Time.now().to_nsec() % 4000000000)
        self.pub = rospy.Publisher('/shape_assembly/task', ShapeTask, queue_size=10)
        self.state = rospy.Publisher('~state', String, queue_size=1, latch=True)
        self.centers = {}
        self.subs = [rospy.Subscriber('/%s%d/odom' % (self.prefix,i), Odometry,
                    self.odom, i, queue_size=1, tcp_nodelay=True) for i in self.ids]
        self.subs += [rospy.Subscriber('/map', OccupancyGrid, self.map_cb, queue_size=1),
                      rospy.Subscriber('/group_gather/start', UInt8, self.start, queue_size=1)]
        self.report('idle')

    def report(self, status, **kwargs):
        self.state.publish(String(data=json.dumps(dict(status=status, **kwargs))))

    def odom(self, msg, rid):
        with self.lock: self.received[rid] = msg.header.stamp

    def map_cb(self, msg):
        with self.lock: self.map = msg

    def start(self, msg):
        if msg.data not in (1, 2): return
        with self.lock:
            if self.busy: return
            self.busy = True
        threading.Thread(target=self.run, args=(msg.data == 2,), daemon=True).start()

    def positions(self):
        now = rospy.Time.now(); result=[]
        for rid in self.ids:
            stamp=self.received.get(rid)
            if stamp is None or not 0 <= (now-stamp).to_sec() <= self.timeout:
                raise ValueError('Stale/missing odometry for robot %d' % rid)
            tf=self.tf.lookup_transform('map', '%s%d/base_footprint' % (self.prefix,rid), rospy.Time(0), rospy.Duration(.5))
            if tf.header.stamp.to_sec() and not 0 <= (now-tf.header.stamp).to_sec() <= self.timeout:
                raise ValueError('Stale map TF for robot %d' % rid)
            result.append((tf.transform.translation.x,tf.transform.translation.y))
        return result

    def run(self, execute):
        try:
            incompatible = {'/fm2_gather_node', '/c_plan_monitor', '/shape_task_supervisor'}
            if incompatible.intersection(rosnode.get_node_names()):
                raise ValueError('Stop legacy single-group host nodes before grouped gathering')
            self.report('planning')
            points=self.positions()
            with self.lock: m=self.map
            if m is None or m.header.frame_id.lstrip('/') != 'map': raise ValueError('Shared /map is required')
            q=m.info.origin.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            if abs(yaw)>1e-6: raise ValueError('Rotated map origin is not supported')
            sizes=rospy.get_param('~group_sizes',[3,3]); count=int(rospy.get_param('~group_count',2))
            groups=partition(points,rospy.get_param('~mode','fixed_sizes'),sizes,count)
            radius=float(rospy.get_param('~region_radius',.8))
            margin=float(rospy.get_param('~region_margin',.3))
            separation=float(rospy.get_param('~min_center_distance',2.0))
            if margin < 0 or separation < 2*radius+margin:
                raise ValueError('min_center_distance must cover 2*region_radius + region_margin')
            r=m.info.resolution; ox=m.info.origin.position.x; oy=m.info.origin.position.y
            starts=[(int(math.floor((x-ox)/r)),int(math.floor((y-oy)/r))) for x,y in points]
            centers=separated_centers(np.array(m.data).reshape(m.info.height,m.info.width),r,starts,groups,
                    float(rospy.get_param('~robot_radius',.25)),radius,separation,
                    float(rospy.get_param('~planning_speed',.2)),rospy.get_param('~mission','fastest'),
                    float(rospy.get_param('~planning_timeout',30.)))
            # Reject plans computed from positions that have changed substantially.
            latest=self.positions()
            if any(math.hypot(x-a,y-b)>.2 for (x,y),(a,b) in zip(points,latest)):
                raise ValueError('Robots moved during planning; trigger a new task')
            tasks=[]; self.task_id=(self.task_id+1)%4294967295
            for k,(group,(_,x,y)) in enumerate(zip(groups,centers)):
                task=ShapeTask(); task.header.frame_id='map'; task.header.stamp=rospy.Time.now()
                task.task_id=self.task_id; task.group_id=k+1
                task.robot_ids=[self.ids[i] for i in group]; task.agent_count=len(group)
                task.center.position.x=ox+(x+.5)*r; task.center.position.y=oy+(y+.5)*r; task.center.orientation.w=1.
                task.shape_type=rospy.get_param('~shape_type','rectangle'); task.shape_scale=float(rospy.get_param('~shape_scale',1.))
                task.shape_heading=0.; task.staging_radius=0.; task.source='group_gather'
                tasks.append(task)
            if not execute:
                self.report('preview',groups=[t.robot_ids for t in tasks],
                            centers=[[t.center.position.x,t.center.position.y] for t in tasks])
                return
            if self.pub.get_num_connections() < len(self.ids)*2:
                raise ValueError('Expected task bridge and shape controller for every robot before dispatch')
            for task in tasks:
                topic='/group_gather/group_%d/center' % task.group_id
                pub=self.centers.setdefault(topic,rospy.Publisher(topic,PoseStamped,queue_size=1,latch=True))
                pose=PoseStamped(header=task.header,pose=task.center); pub.publish(pose)
                self.pub.publish(task)
            self.report('dispatched', task_id=self.task_id,groups=[t.robot_ids for t in tasks],
                        centers=[[t.center.position.x,t.center.position.y] for t in tasks])
        except Exception as exc:
            rospy.logerr('Group gather: %s',exc); self.report('failed',reason=str(exc))
        finally:
            with self.lock: self.busy=False

if __name__ == '__main__':
    rospy.init_node('group_gather_coordinator'); Coordinator(); rospy.spin()
