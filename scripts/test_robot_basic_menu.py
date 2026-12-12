#!/usr/bin/env python3
"""Exercise fleet routing and stopping with ROS/SSH replaced by test doubles."""
import ast
import builtins
import inspect
import io
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor, as_completed
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from worm_menu_utils import parse_robot_ids, stop_launch_parents


def load_menu():
    # Load the real class without importing ROS or creating runtime files.
    path = Path(__file__).with_name('robot_basic_menu.py')
    tree = ast.parse(path.read_text())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Menu')
    scope = dict(ROBOT_IDS=range(1, 7), ROOT=path.resolve().parents[1],
                 rospy=Mock(), rosnode=Mock(), rosgraph=Mock(), time=Mock(),
                 ThreadPoolExecutor=ThreadPoolExecutor, as_completed=as_completed,
                 prune_exited_nodes=lambda names: names,
                 inspect=SimpleNamespace(getsource=lambda fn: inspect.getsource(stop_launch_parents)),
                 stop_launch_parents=Mock(), parse_robot_ids=parse_robot_ids,
                 quoted=lambda args: ' '.join(str(a) for a in args))
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), 'exec'), scope)
    menu = scope['Menu'].__new__(scope['Menu'])
    menu.rid = 6
    menu.ros = Mock()
    menu.ssh = Mock()
    return menu, scope


class FleetMenuTests(unittest.TestCase):
    def setUp(self):
        self.menu, self.scope = load_menu()

    def test_robot_list_parser(self):
        self.assertEqual(parse_robot_ids('1, 3，4 3'), [1, 3, 4])
        self.assertEqual(parse_robot_ids('all'), [1, 2, 3, 4, 5, 6])
        for text in ('', '0', '7', '1; reboot', '1-3', '1,foo'):
            with self.assertRaises(ValueError):
                parse_robot_ids(text)

    def test_localization_starts_all_before_waiting_and_preserves_selection(self):
        events = []
        self.menu.ensure_map = Mock()
        self.menu.nodes = Mock(return_value=['/robot_3/amcl', '/robot_3/wheeltec_robot'])
        self.menu.remote = Mock(side_effect=lambda title, args, robot_id: events.append(robot_id))
        def wait(ids, suffixes):
            self.assertEqual(events, [1, 4])
            return ids
        self.menu.wait_nodes = Mock(side_effect=wait)
        ready = self.menu.batch_localization([1, 3, 4])
        self.assertEqual(set(ready), {1, 3, 4})
        self.assertEqual(self.menu.rid, 6)
        for c in self.menu.remote.call_args_list:
            self.assertIn('robot_name:=robot_%d' % c.kwargs['robot_id'], c.args[1])

    def test_one_login_failure_does_not_prevent_other_launches(self):
        self.menu.ensure_map = Mock()
        self.menu.nodes = Mock(return_value=[])
        self.menu.remote = Mock()
        def connect(rid):
            if rid == 3:
                raise ValueError('offline')
        self.menu.ssh.command.side_effect = connect
        self.menu.wait_nodes = Mock(side_effect=lambda ids, suffixes: ids)
        self.assertEqual(self.menu.batch_localization([1, 3, 4]), [1, 4])
        self.assertEqual([c.kwargs['robot_id'] for c in self.menu.remote.call_args_list], [1, 4])

    def test_navigation_routes_each_robot_and_keeps_velocity_disabled(self):
        self.menu.batch_localization = Mock(return_value=[1, 4])
        self.menu.check_localization = Mock()
        self.menu.nodes = Mock(return_value=[])
        self.menu.remote = Mock()
        self.menu.terminal = Mock()
        self.menu.profile = Mock(side_effect=lambda rid: 'profile%d' % rid)
        self.menu.wait_nodes = Mock(side_effect=lambda ids, suffixes: ids)
        pubs = [('/robot_%d/cmd_vel' % rid, ['/robot_%d/nav_twist_bridge' % rid]) for rid in [1, 4]]
        subs = [('/robot_%d/nav_cmd_vel' % rid, ['/robot_%d/nav_twist_bridge' % rid]) for rid in [1, 4]]
        self.scope['rosgraph'].Master.return_value.getSystemState.return_value = pubs, subs, []
        self.scope['time'].monotonic.return_value = 0
        self.menu.batch_navigation([1, 4])
        self.assertEqual([c.kwargs['robot_id'] for c in self.menu.remote.call_args_list], [1, 4])
        self.assertEqual(self.menu.profile.call_args_list, [call(1), call(4)])
        self.assertTrue(all(c.args[1] is False for c in self.scope['rospy'].set_param.call_args_list))
        self.assertEqual(self.menu.terminal.call_count, 2)

    def enable_setup(self):
        self.menu.nodes = Mock(return_value=[
            '/robot_%d/%s' % (rid, node) for rid in [1, 4]
            for node in ['move_base', 'nav_twist_bridge']])
        self.menu.check_localization = Mock()

    def test_preflight_failure_does_not_enable_any_robot(self):
        self.enable_setup()
        def check(rid):
            if rid == 4:
                raise ValueError('stale TF')
        self.menu.check_localization.side_effect = check
        with self.assertRaises(ValueError):
            self.menu.enable_navigation([1, 4])
        self.scope['rospy'].set_param.assert_not_called()

    def test_partial_enable_failure_rolls_back_both_robots(self):
        self.enable_setup()
        def update(name, value):
            if name.startswith('/robot_4/') and value:
                raise OSError('master failure')
        self.scope['rospy'].set_param.side_effect = update
        with patch('builtins.input', return_value='YES'), self.assertRaises(OSError):
            self.menu.enable_navigation([1, 4])
        self.assertEqual(self.scope['rospy'].set_param.call_args_list[-2:], [
            call('/robot_1/nav_twist_bridge/enabled', False),
            call('/robot_4/nav_twist_bridge/enabled', False)])

    def test_stop_motion_disables_all_before_remote_zero_and_scopes_teleop(self):
        self.menu.nodes = Mock(return_value=[
            '/robot_1/wheeltec_robot', '/robot_4/wheeltec_robot',
            '/robot_1/teleop', '/robot_2/teleop'])
        self.scope['rosnode'].kill_nodes.return_value = (['/robot_1/teleop'], [])
        def remote(rid, code):
            self.assertEqual(self.scope['rospy'].set_param.call_count, 2)
            self.assertIn("'/robot_%d/cmd_vel'" % rid, code)
            compile(code, '<remote stop>', 'exec')
        self.menu.remote_job = Mock(side_effect=remote)
        modules = {'actionlib_msgs.msg': SimpleNamespace(GoalID=Mock()),
                   'geometry_msgs.msg': SimpleNamespace(Twist=Mock())}
        with patch.dict('sys.modules', modules):
            self.assertEqual(self.menu.stop_motion([1, 4]), [])
        self.scope['rosnode'].kill_nodes.assert_called_once_with(['/robot_1/teleop'])
        self.assertEqual(sorted(c.args[0] for c in self.menu.remote_job.call_args_list), [1, 4])
        self.scope['stop_launch_parents'].assert_called_once_with([1, 4], only_teleop=True)

    def test_process_cleanup_preserves_other_robot_and_shared_map(self):
        self.menu.stop_motion = Mock()
        before = ['/robot_1/amcl', '/robot_1/wheeltec_robot', '/robot_4/amcl', '/basic_test_map_server']
        after = ['/robot_4/amcl', '/basic_test_map_server']
        state = list(before)
        self.menu.nodes = Mock(side_effect=lambda: state[:])
        self.menu.remote_job = Mock()
        self.scope['inspect'] = SimpleNamespace(getsource=lambda fn: inspect.getsource(stop_launch_parents))
        def kill(names):
            for name in names:
                state.remove(name)
            return names, []
        self.scope['rosnode'].kill_nodes.side_effect = kill
        self.menu.stop_processes([1])
        self.assertEqual(state, after)
        code = self.menu.remote_job.call_args.args[1]
        compile(code, '<remote cleanup>', 'exec')
        self.assertTrue(code.endswith('stop_launch_parents([1])\n'))

    def test_new_menu_dispatch(self):
        for key, method in [('16', 'batch_localization'), ('17', 'batch_navigation'),
                            ('18', 'enable_navigation'), ('19', 'stop_motion'), ('20', 'stop_processes')]:
            self.menu.select_robots = Mock(return_value=[1, 3, 4])
            target = Mock()
            setattr(self.menu, method, target)
            with patch('builtins.input', return_value='YES'):
                self.menu.action(key)
            target.assert_called_once_with([1, 3, 4])

    def test_launch_parent_cleanup_matches_namespace_and_executable(self):
        processes = {
            '101': b'/usr/bin/python\0/opt/ros/bin/roslaunch\0bringup.launch\0robot_name:=robot_1\0',
            '102': b'/usr/bin/python\0/opt/ros/bin/roslaunch\0bringup.launch\0robot_name:=robot_10\0',
            '103': b'bash\0-c\0python fake roslaunch robot_1\0',
            '104': b'/usr/bin/python\0/opt/ros/bin/roslaunch\0keyboard_teleop.launch\0target_robot:=robot_1\0',
        }
        def read(path, mode):
            return io.BytesIO(processes[path.split('/')[2]])
        with patch('os.listdir', return_value=list(processes)), patch('builtins.open', side_effect=read), \
                patch('os.kill') as kill:
            self.assertEqual(stop_launch_parents([1]), [101, 104])
            self.assertEqual([c.args[0] for c in kill.call_args_list], [101, 104])
            kill.reset_mock()
            self.assertEqual(stop_launch_parents([1], only_teleop=True), [104])


if __name__ == '__main__':
    unittest.main()
