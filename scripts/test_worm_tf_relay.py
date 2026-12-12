#!/usr/bin/env python3
"""Local ROS tests; no robot connection or real ROS master is required."""
import tempfile
from pathlib import Path
import threading
import unittest
from unittest.mock import Mock

from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
import roslaunch.config
from worm_tf_relay import Relay, owned_transform


def transform(parent, child):
    item = TransformStamped()
    item.header.frame_id = parent
    item.child_frame_id = child
    item.transform.rotation.w = 1.
    return item


class RelayTests(unittest.TestCase):
    def fixture(self):
        obj = Relay.__new__(Relay)
        obj.static = {}
        obj.lock = threading.Lock()
        obj.static_pub = Mock()
        obj.dynamic_pub = Mock()
        return obj

    def test_filters_other_cars_and_unrelated_frames(self):
        self.assertTrue(owned_transform(transform('map', 'robot_1/odom'), 'robot_1'))
        self.assertFalse(owned_transform(transform('robot_3/base', 'robot_1/laser'), 'robot_1'))
        self.assertFalse(owned_transform(transform('map', 'robot_10/odom'), 'robot_1'))
        obj = self.fixture()
        own = transform('robot_1/odom', 'robot_1/base')
        other = transform('map', 'robot_3/odom')
        obj.dynamic_cb(TFMessage(transforms=[own, other]), 'robot_1')
        self.assertEqual(obj.dynamic_pub.publish.call_args[0][0].transforms, [own])

    def test_static_latch_preserves_all_publishers_and_updates_one_child(self):
        obj = self.fixture()
        for rid in [1, 3, 6]:
            for child in ['laser', 'gyro_link']:
                item = transform('robot_%d/base'%rid, 'robot_%d/%s'%(rid, child))
                obj.static_cb(TFMessage(transforms=[item]), 'robot_%d'%rid)
        self.assertEqual(len(obj.static_pub.publish.call_args[0][0].transforms), 6)
        item = transform('robot_3/base', 'robot_3/laser')
        item.transform.translation.x = .06
        obj.static_cb(TFMessage(transforms=[item]), 'robot_3')
        self.assertEqual(len(obj.static), 6)
        self.assertEqual(obj.static['robot_3/laser'].transform.translation.x, .06)

    def test_launch_remapping_is_private_or_legacy_without_changing_frames(self):
        import xml.etree.ElementTree as ET
        source = Path(__file__).resolve().parents[1]/'integration/worm_final/worm_gather_bringup.launch'
        root = ET.parse(source).getroot()
        # Exercise the actual remap expressions without vendor hardware includes.
        for node in list(root):
            if node.tag != 'arg' and node.tag != 'group':
                root.remove(node)
        group = root.find('group')
        for child in list(group):
            if child.tag != 'remap':
                group.remove(child)
        ET.SubElement(group, 'node', {'pkg': 'rosout', 'type': 'rosout', 'name': 'dummy'})
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'fixture.launch'
            ET.ElementTree(root).write(str(path))
            for enabled in ['true', 'false']:
                config = roslaunch.config.load_config_default(
                    [(str(path), ['robot_name:=robot_6', 'isolate_robot_tf:='+enabled])],
                    None, verbose=False, assign_machines=False)
                remaps = dict(config.nodes[0].remap_args)
                prefix = '/robot_6' if enabled == 'true' else ''
                self.assertEqual(remaps['/tf'], prefix+'/tf')
                self.assertEqual(remaps['/tf_static'], prefix+'/tf_static')


if __name__ == '__main__':
    unittest.main()
