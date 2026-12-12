#!/usr/bin/env python3
"""Read-only acceptance check for a worm planar EKF; never publishes motion."""
from worm_address import address
import argparse
import json
import os
import socket
import time
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-id',type=int,choices=range(1,7),default=1)
    parser.add_argument('--robot-ip')
    parser.add_argument('--master')
    parser.add_argument('--duration',type=float,default=8.)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        sock.connect((args.robot_ip or address(args.robot_id),22));host=sock.getsockname()[0]
    finally:sock.close()
    os.environ.pop('ROS_HOSTNAME',None);os.environ['ROS_IP']=host
    os.environ['ROS_MASTER_URI']=args.master or 'http://%s:11311'%host
    import rospy,rosgraph
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Bool
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from tf2_msgs.msg import TFMessage
    if not rosgraph.is_master_online():raise SystemExit('ROS master unreachable')
    rospy.init_node('worm_odometry_acceptance',anonymous=True,disable_signals=True)
    ns='/robot_%d'%args.robot_id
    rows={k:[] for k in ('raw','imu','filtered','compat','ready')};authorities=set()
    def receive(m,k):rows[k].append((time.monotonic(),m))
    def tf(m):
        for tr in m.transforms:
            if tr.child_frame_id.lstrip('/')==ns.lstrip('/')+'/base_footprint':
                authorities.add(m._connection_header.get('callerid','?'))
    subs=[rospy.Subscriber(ns+'/imu_raw',Imu,receive,callback_args='raw',queue_size=100),
          rospy.Subscriber(ns+'/imu',Imu,receive,callback_args='imu',queue_size=100),
          rospy.Subscriber(ns+'/odometry/filtered',Odometry,receive,callback_args='filtered',queue_size=100),
          rospy.Subscriber(ns+'/robot_pose_ekf/odom_combined',PoseWithCovarianceStamped,receive,callback_args='compat',queue_size=100),
          rospy.Subscriber(ns+'/odometry_ready',Bool,receive,callback_args='ready',queue_size=20),
          rospy.Subscriber('/tf',TFMessage,tf,queue_size=100)]
    deadline=time.monotonic()+max(3.,args.duration)
    while time.monotonic()<deadline and not rospy.is_shutdown():time.sleep(.1)
    problems=[];counts={k:len(v) for k,v in rows.items()}
    mode=rospy.get_param(ns+'/fusion_output/odometry_mode','wheel_imu')
    for key in rows:
        if mode=='wheel' and key in ('raw','imu'):continue
        if not rows[key] or time.monotonic()-rows[key][-1][0]>.5:problems.append(key+' missing/stale')
    if rows['ready'] and not rows['ready'][-1][1].data:problems.append('odometry_ready=false')
    if len(authorities)!=1:problems.append('expected exactly one odom->base TF authority')
    result={'odometry_mode':mode,'robot_id':args.robot_id,'valid':not problems,'problems':problems,'sample_counts':counts,
            'tf_authorities':sorted(authorities),'scales':{},'stationary_motion_assumed':False}
    for key in ('odom_x_scale','odom_y_scale','odom_z_scale_positive','odom_z_scale_negative'):
        result['scales'][key]=rospy.get_param(ns+'/wheeltec_robot/'+key,None)
    result['estimated_gyro_bias_xyz']=rospy.get_param(ns+'/witmotion_imu/estimated_gyro_bias_xyz',None)
    if rows['imu']:
        import numpy as np
        w=np.array([[m.angular_velocity.x,m.angular_velocity.y,m.angular_velocity.z] for _,m in rows['imu']])
        result['observed_gyro_mean_xyz']=np.mean(w,axis=0).tolist();result['observed_gyro_std_xyz']=np.std(w,axis=0).tolist()
    print(json.dumps(result,indent=2,ensure_ascii=False))
    if args.output:
        args.output.parent.mkdir(parents=True,exist_ok=True);args.output.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    raise SystemExit(0 if result['valid'] else 2)


if __name__=='__main__':main()
