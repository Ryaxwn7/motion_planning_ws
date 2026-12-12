#!/usr/bin/env python3
"""Protect personalized transforms when migrating the legacy TF CLI."""
import unittest
import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock
import threading
import xml.etree.ElementTree as ET
from optimize_worm_communication import patch_static_tf, patch_scan, patch_tf_isolation


class Stamp(float):
    def __sub__(self, other):
        return SimpleNamespace(to_sec=lambda: float(self)-float(other))


class ScanFreshnessTests(unittest.TestCase):
    def fixture(self):
        path = Path(__file__).resolve().parents[1]/'integration/worm_final/amcl_periodic_scan.py'
        node = next(n for n in ast.parse(path.read_text()).body if isinstance(n, ast.ClassDef))
        ros = SimpleNamespace(Time=SimpleNamespace(now=lambda: Stamp(10.)),
                              ROSException=RuntimeError, ServiceException=ValueError,
                              logwarn_throttle=Mock())
        scope = {'rospy': ros}
        exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), 'exec'), scope)
        obj = scope['PeriodicScan'].__new__(scope['PeriodicScan'])
        obj.lock = threading.Lock()
        obj.latest = SimpleNamespace(header=SimpleNamespace(stamp=Stamp(9.9)))
        obj.sent = Stamp(0.)
        obj.max_age = .5
        obj.pub = Mock()
        obj.pub.get_num_connections.return_value = 1
        return obj

    def test_selects_latest_scan_after_slow_service(self):
        obj = self.fixture()
        fresh = SimpleNamespace(header=SimpleNamespace(stamp=Stamp(10.9)))
        def service():
            obj.latest = fresh
            obj.tick.__globals__['rospy'].Time.now = lambda: Stamp(11.)
        obj.update = service
        obj.tick(None)
        obj.pub.publish.assert_called_once_with(fresh)

    def test_rejects_scan_that_aged_during_service(self):
        obj = self.fixture()
        def service():
            obj.tick.__globals__['rospy'].Time.now = lambda: Stamp(11.)
        obj.update = service
        obj.tick(None)
        obj.pub.publish.assert_not_called()


class CommunicationPatchTests(unittest.TestCase):
    def test_tf_isolation_patch_preserves_individual_launch_options(self):
        text = '''<launch><arg name="robot_name" default="robot_3"/>
        <arg name="rplidar_mode" default="my_custom_lidar"/>
        <group ns="$(arg robot_name)"><node pkg="custom" type="imu" name="imu"/></group></launch>'''
        result = patch_tf_isolation(text)
        self.assertEqual(patch_tf_isolation(result), result)
        self.assertIn('my_custom_lidar', result)
        self.assertEqual(len(ET.fromstring(result).find('group').findall('remap')), 2)
        with self.assertRaises(ValueError):
            patch_tf_isolation(text.replace('<node ', '<remap from="/tf" to="/custom_tf"/><node '))

    def test_preserves_personalized_geometry_conditions_and_comments(self):
        for yaw in ['1.57', '0.00', '3.14']:
            args = '0.06 0 0.20 '+yaw+' 0 0 $(arg tf_prefix)base_footprint $(arg tf_prefix)laser'
            text = '<launch><!-- keep --><group if="$(arg enabled)"><node pkg="tf" type="static_transform_publisher" name="laser" args="'+args+' 100" /></group></launch>'
            output = patch_static_tf(text)
            node = next(ET.fromstring(output).iter('node'))
            self.assertEqual(node.get('args'), args)
            self.assertEqual(node.get('pkg'), 'tf2_ros')
            self.assertIn('<!-- keep -->', output)
            self.assertEqual(patch_static_tf(output), output)

    def test_unknown_arguments_rejected(self):
        with self.assertRaises(ValueError):
            patch_static_tf('<launch><node pkg="tf" type="static_transform_publisher" args="bad args" /></launch>')

    def test_queue_patch_is_precise_and_idempotent(self):
        source = 'scan_pub = nh.advertise<sensor_msgs::LaserScan>("scan", 1000);'
        result = patch_scan(source)
        self.assertIn('"scan", 2', result)
        self.assertEqual(patch_scan(result), result)
        with self.assertRaises(ValueError):
            patch_scan('unrecognized vendor driver')


if __name__ == '__main__':
    unittest.main()
