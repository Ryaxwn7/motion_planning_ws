#!/usr/bin/env python3
"""Offline safety/regression checks for the ROS velocity bridge."""
import copy
import importlib.util
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest import mock


class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0., y=0., z=0.)
        self.angular = types.SimpleNamespace(x=0., y=0., z=0.)


class Command:
    pass


class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.messages = []
        self.cached = False
        self.now = 10.
        self.ros = mock.Mock()
        self.ros.get_name.return_value = '/robot_1/nav_twist_bridge'
        self.ros.get_param.side_effect = lambda key, default: default
        self.ros.get_param_cached.side_effect = lambda key, *args: self.cached if key.endswith('/enabled') else False
        self.ros.Publisher.return_value.publish.side_effect = lambda m: self.messages.append(copy.deepcopy(m))
        modules = {'rospy': self.ros, 'geometry_msgs.msg': types.SimpleNamespace(Twist=Twist),
                   'std_msgs.msg': types.SimpleNamespace(Bool=object),
                   'wheeltec_robot_rc.msg': types.SimpleNamespace(Command=Command)}
        spec = importlib.util.spec_from_file_location(
            'bridge_under_test', Path(__file__).resolve().parents[1] / 'integration/worm_final/nav_twist_to_command.py')
        self.module = importlib.util.module_from_spec(spec)
        with mock.patch.dict(sys.modules, modules):
            spec.loader.exec_module(self.module)
        self.module.wall_clock = lambda: self.now
        self.bridge = self.module.NavTwistBridge()

    def enable(self):
        self.cached = True
        self.bridge.refresh_enabled(None)

    def send(self, x=.1, y=-.1, w=.3):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = x, y, w
        self.bridge.on_twist(msg)

    def test_planar_speed_cap_preserves_diagonal_direction(self):
        self.enable()
        self.bridge.max_speed = .1
        self.bridge.max_w = .25
        self.send(x=.06, y=.08, w=.5)
        m = self.messages[-1].motion
        self.assertAlmostEqual(m.linear.x, .06)
        self.assertAlmostEqual(m.linear.y, .08)
        self.assertAlmostEqual(m.angular.z, .25)
        self.send(x=.1, y=-.1, w=-.5)
        m = self.messages[-1].motion
        self.assertAlmostEqual((m.linear.x**2+m.linear.y**2)**.5, .1)
        self.assertAlmostEqual(m.linear.x, -m.linear.y)
        self.assertAlmostEqual(m.angular.z, -.25)

    def test_motion_and_watchdog_never_query_master(self):
        self.enable()
        self.ros.get_param.side_effect = AssertionError('synchronous RPC in motion path')
        self.ros.get_param_cached.side_effect = AssertionError('cache lookup in motion path')
        self.send()
        self.assertEqual(self.messages[-1].motion.angular.z, .3)
        self.now += .6
        self.bridge.on_timer(None)
        self.assertEqual(self.messages[-1].motion.angular.z, 0.)
        self.assertFalse(self.bridge.active)

    def test_stalled_cache_refresh_does_not_block_motion_or_watchdog(self):
        self.enable()
        entered, release = threading.Event(), threading.Event()
        def blocked(*args):
            entered.set()
            release.wait(2.)
            return True
        self.ros.get_param_cached.side_effect = blocked
        worker = threading.Thread(target=self.bridge.refresh_enabled, args=(None,))
        worker.start()
        try:
            self.assertTrue(entered.wait(1.))
            self.send()
            self.now += .6
            self.bridge.on_timer(None)
            self.assertFalse(self.bridge.active)
            self.assertEqual(self.messages[-1].motion.linear.x, 0.)
        finally:
            release.set()
            worker.join(1.)

    def test_disable_stops_and_rejects_subsequent_commands(self):
        self.send()
        self.assertEqual(len(self.messages), 0)
        self.enable()
        self.send()
        self.cached = False
        self.bridge.refresh_enabled(None)
        self.assertEqual(self.messages[-1].motion.linear.x, 0.)
        count = len(self.messages)
        self.send()
        self.assertEqual(len(self.messages), count)

    def test_required_fusion_health_blocks_and_times_out(self):
        self.enable()
        self.bridge.require_ready = True
        self.send()
        self.assertEqual(len(self.messages), 0)
        self.bridge.on_health(types.SimpleNamespace(data=True))
        self.send()
        self.assertTrue(self.bridge.active)
        self.now += .36
        self.bridge.on_timer(None)
        self.assertFalse(self.bridge.active)
        self.assertEqual(self.messages[-1].motion.linear.x, 0.)

    def test_health_requirement_arriving_after_start_is_latched(self):
        self.enable()
        self.send()
        self.assertTrue(self.bridge.active)
        self.ros.get_param_cached.side_effect = lambda key, *args: True
        self.bridge.refresh_enabled(None)
        self.assertTrue(self.bridge.require_ready)
        self.assertFalse(self.bridge.active)
        self.assertEqual(self.messages[-1].motion.linear.x, 0.)
        self.ros.get_param_cached.side_effect = lambda key, *args: key.endswith('/enabled')
        self.bridge.refresh_enabled(None)
        self.assertTrue(self.bridge.require_ready)
        self.bridge.on_health(types.SimpleNamespace(data=True))
        self.send()
        self.assertTrue(self.bridge.active)

    def test_limits_invalid_input_and_lift_fields(self):
        self.enable()
        self.send(2., -2., 3.)
        msg = self.messages[-1]
        self.assertEqual((msg.motion.linear.x, msg.motion.linear.y, msg.motion.angular.z), (.25, -.25, .7))
        self.assertEqual((msg.lift, msg.stretch, msg.combine), (0, 0, 0))
        self.send(float('nan'))
        self.assertEqual(self.messages[-1].motion.linear.x, 0.)
        self.assertFalse(self.bridge.active)

    def test_queue_configuration_and_cache_failure_disables(self):
        self.assertEqual(self.ros.Publisher.call_args.kwargs['queue_size'], 1)
        self.assertEqual(self.ros.Subscriber.call_args.kwargs['queue_size'], 1)
        self.assertTrue(self.ros.Subscriber.call_args.kwargs['tcp_nodelay'])
        self.enable()
        self.send()
        self.ros.get_param_cached.side_effect = RuntimeError('cache unavailable')
        self.bridge.refresh_enabled(None)
        self.assertFalse(self.bridge.enabled)
        self.assertFalse(self.bridge.active)
        self.assertEqual(self.messages[-1].motion.linear.x, 0.)


if __name__ == '__main__':
    unittest.main()
