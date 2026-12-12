#!/usr/bin/env python3
"""Fresh-process localization preflight; no motion publishers."""
import argparse
import time
import rospy
import rosnode
import tf2_ros
from nav_msgs.msg import OccupancyGrid


def check(robot_id):
    rospy.init_node('fresh_localization_preflight', anonymous=True, disable_signals=True)
    ns='robot_%d'%robot_id
    if '/'+ns+'/amcl' not in rosnode.get_node_names():
        raise ValueError('未启动本车 AMCL，请先选择 6')
    buffer=tf2_ros.Buffer(); listener=tf2_ros.TransformListener(buffer)
    try:
        grid=rospy.wait_for_message('/map',OccupancyGrid,timeout=5)
        if grid.header.frame_id.lstrip('/')!='map' or not grid.info.width or not grid.info.height:
            raise ValueError('地图坐标系或尺寸无效')
        deadline=time.monotonic()+7
        last_error='尚未收到 TF'
        while time.monotonic()<deadline and not rospy.is_shutdown():
            try:
                transform=buffer.lookup_transform('map',ns+'/base_footprint',rospy.Time(0),rospy.Duration(.3))
                age=(rospy.Time.now()-transform.header.stamp).to_sec()
                if 0<=age<1.:
                    print('地图和新订阅定位 TF 正常，延迟 %.2f 秒；仍需在 RViz 确认扫描对齐。'%age)
                    return
                last_error='新收到的定位 TF 过期或时间异常：%.2f 秒'%age
            except tf2_ros.TransformException as exc:
                last_error=str(exc)
            time.sleep(.1)
        raise ValueError(last_error)
    finally:
        listener.unregister()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot-id',type=int,choices=range(1,7),required=True)
    args=parser.parse_args()
    try:check(args.robot_id)
    except (ValueError,rospy.ROSException) as exc:raise SystemExit(str(exc))
