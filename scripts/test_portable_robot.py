#!/usr/bin/env python3
"""Read-only, live ROS interface check for a newly ported robot."""

import argparse
import sys
import time

import rospy
import rosnode
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("namespace", "scan", "odom", "velocity", "robot_ids", "map_frame", "odom_frame", "base_frame", "laser_frame", "cmd_vel", "twist_cmd"):
        parser.add_argument("--" + key.replace("_", "-"), required=True)
    parser.add_argument("--hardware-only", action="store_true")
    args = parser.parse_args()
    rospy.init_node("portable_robot_check", anonymous=True, disable_signals=True)
    failures = []

    def check(label, fn):
        try:
            fn()
            print("PASS", label)
        except Exception as exc:
            failures.append(label)
            print("FAIL", label, "-", exc)

    def message(topic, message_type):
        allowed = message_type if isinstance(message_type, tuple) else (message_type,)
        expected = {item._type for item in allowed}
        deadline = time.monotonic() + 6.0
        actual = None
        while time.monotonic() < deadline:
            actual = dict(rospy.get_published_topics()).get(topic)
            if actual in expected:
                break
            time.sleep(0.2)
        if actual not in expected:
            raise RuntimeError("topic type {} expected {}".format(actual, sorted(expected)))
        selected = next(item for item in allowed if item._type == actual)
        rospy.wait_for_message(topic, selected, timeout=5.0)

    required_topics = [(args.scan, LaserScan),
                                (args.odom, (Odometry, PoseWithCovarianceStamped)),
                                (args.velocity, Odometry)]
    if not args.hardware_only:
        required_topics.insert(0, ("/map", OccupancyGrid))
    for topic, message_type in required_topics:
        check("message " + topic, lambda topic=topic, message_type=message_type: message(topic, message_type))

    listener = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
    _tf_listener = tf2_ros.TransformListener(listener)

    def transform(target, source):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if listener.can_transform(target, source, rospy.Time(0), rospy.Duration(0.1)):
                return
        raise RuntimeError("TF unavailable: {} <- {}".format(target, source))

    frame_pairs = [(args.odom_frame, args.base_frame), (args.base_frame, args.laser_frame)]
    if not args.hardware_only:
        frame_pairs.insert(0, (args.map_frame, args.odom_frame))
    for target, source in frame_pairs:
        check("TF {} <- {}".format(target, source), lambda target=target, source=source: transform(target, source))

    ns = "/" + args.namespace
    nodes = set(rosnode.get_node_names())

    def contains(collection, item):
        if item not in collection:
            raise RuntimeError("missing")

    if not args.hardware_only:
        for node in (ns + "/move_base", ns + "/shape_assembly_swarm", ns + "/shape_task_bridge"):
            check("node " + node, lambda node=node: contains(nodes, node))

    if not args.hardware_only:
        topics = dict(rospy.get_published_topics())
        for topic in (ns + "/move_base/status", ns + "/shape_assembly/status"):
            check("published " + topic, lambda topic=topic: contains(topics, topic))

    expected_ids = [int(value) for value in args.robot_ids.split(",")]

    def host_ids():
        actual = rospy.get_param("/robot_ids")
        if actual != expected_ids:
            raise RuntimeError("host IDs {} differ from {}".format(actual, expected_ids))

    if not args.hardware_only:
        check("host /robot_ids", host_ids)

    import rosgraph
    master = rosgraph.Master(rospy.get_name())
    _, subscribers, _ = master.getSystemState()
    subscriber_map = dict(subscribers)
    subscribed_topics = [args.cmd_vel]
    if not args.hardware_only:
        subscribed_topics.extend((args.twist_cmd, "/shape_assembly/task"))
    for topic in set(subscribed_topics):
        check("subscriber " + topic, lambda topic=topic: contains(subscriber_map, topic))

    print("{} checks failed".format(len(failures)))
    return 1 if failures else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (rospy.ROSException, rospy.ROSInterruptException) as exc:
        print("ROS master unavailable:", exc, file=sys.stderr)
        sys.exit(1)
