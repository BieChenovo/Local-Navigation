"""Offline only. No ROS node, network or SDK."""
import os
import queue
import sys
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import goal


def pose():
    return NS(header=None, pose=NS(position=NS(), orientation=NS()))


class GoalTerminalTest(unittest.TestCase):
    def setUp(self):
        self.output = StringIO()
        silence = redirect_stdout(self.output)
        silence.__enter__()
        self.addCleanup(silence.__exit__, None, None, None)
        msgs = patch.dict(sys.modules, {
            'geometry_msgs.msg': NS(PoseStamped=pose),
            'nav_msgs.msg': NS(Path=lambda: NS(header=NS(), poses=[]))})
        msgs.start()
        self.addCleanup(msgs.stop)
        client = self.client = goal.Terminal.__new__(goal.Terminal)
        client.states = queue.Queue()
        client.session = ('guard-uri', True, True)
        client.master = Mock()
        client.master.lookupNode.return_value = 'guard-uri'
        client.master.getParam.side_effect = {
            goal.GUARD+'/enable_motion': True,
            goal.GUARD+'/check_goal_height': True,
            '/scan_planner_node/fsm/navi_mode': 3}.__getitem__
        self.cmd = '/scan_navigation/cmd_vel'
        self.listeners = [(goal.GOAL, [goal.GUARD]), (goal.ROUTE, [goal.GUARD])]
        client.master.getSystemState.return_value = (
            [(self.cmd, ['/closed_loop_controller'])], self.listeners + [(self.cmd, [goal.GUARD])], [])
        client.ros = Mock()
        client.ros.is_shutdown.return_value = False
        client.ros.Time.now.side_effect = [1, 2, 3]
        client.status = Mock()
        client.status.get_num_connections.return_value = 1
        client.pubs = {goal.GOAL: Mock(), goal.ROUTE: Mock()}
        for pub in client.pubs.values():
            pub.get_num_connections.return_value = 1
            pub.publish.side_effect = lambda msg: self.status('planning', 'tracking', 'waiting')

    def status(self, *phases):
        for phase in phases:
            self.client.on_status(NS(data=phase, _connection_header={'callerid': goal.GUARD}))

    def test_blas_limit_is_set_before_importing_ros(self):
        # Simulate a shell which already requested a large BLAS worker pool.
        seen = []
        def probe_import(name, *args, **kwargs):
            seen.append((name, os.environ['OPENBLAS_NUM_THREADS']))
            raise ImportError('offline import probe')
        with patch.dict(os.environ, OPENBLAS_NUM_THREADS='8', OMP_NUM_THREADS='4'):
            with self.assertRaises(ImportError), patch('builtins.__import__', probe_import):
                goal.load_ros_bindings()
            self.assertEqual(seen, [('rosgraph', '1')])
            self.assertEqual(os.environ['OMP_NUM_THREADS'], '4')

    def test_input(self):
        self.assertEqual(goal.parse_points('（-2， +.1， 3e-1）；4 5 -0.4; (5,0,-.2)'),
                         [(-2., .1, .3), (4., 5., -.4), (5., 0., -.2)])
        self.assertEqual(len(goal.parse_points(';'.join(f'{i} 0 0' for i in range(64)))), 64)

    def test_reject_whole_line(self):
        for line in ('', '1 2', '0 0 0;', '1,2,,3', '1 2 3 4', '0 0 0; 0.1 0 10',
                     'NaN 1 2', '1 inf 2', '1 2 1e500', '1 2 3; foo',
                     ';'.join(f'{i} 0 0' for i in range(65))):
            with self.subTest(line=line), self.assertRaises(ValueError):
                goal.parse_points(line)

    def test_two_trials_select_topics_and_preserve_ground_z(self):
        self.status('waiting')
        self.client.wait_idle(initial=True)
        self.client.submit(goal.parse_points('5 0 -.4'))
        self.client.submit(goal.parse_points('1 0 -.4; 3 .4 -.3; 5 0 -.2'))
        a, b = self.client.pubs.values()
        a.publish.assert_called_once()
        b.publish.assert_called_once()
        single = a.publish.call_args[0][0]
        route = b.publish.call_args[0][0]
        self.assertEqual((single.header.stamp, route.header.stamp), (1, 2))
        self.assertEqual(single.pose.position.z, -.4)
        self.assertEqual([p.pose.position.z for p in route.poses], [-.4, -.3, -.2])
        for p in [single] + route.poses:
            self.assertEqual(p.header.frame_id, 'world')
            self.assertEqual(p.pose.orientation.w, 1.)

    def test_busy_or_restarted_guard(self):
        self.status('tracking')
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        with self.assertRaises(RuntimeError):
            self.client.wait_idle(initial=True)
        self.client.master.lookupNode.return_value = 'restarted'
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_not_called()

    def test_missing_guard_or_changed_mode(self):
        self.client.session = ('guard-uri', False, True)
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.session = ('guard-uri', True, True)
        self.listeners[0][1][:] = ['/foxglove_bridge']
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_not_called()

    def test_shadow_must_match_controller_and_guard(self):
        self.client.master.getParam.side_effect = {
            goal.GUARD+'/enable_motion': False,
            goal.GUARD+'/check_goal_height': True,
            '/scan_planner_node/fsm/navi_mode': 3}.__getitem__
        self.client.session = ('guard-uri', False, True)
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_not_called()
        shadow = '/scan_navigation/shadow_cmd_vel'
        self.client.master.getSystemState.return_value = (
            [(shadow, ['/closed_loop_controller'])], self.listeners + [(shadow, [goal.GUARD])], [])
        self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_called_once()

    def test_stop_or_loss_does_not_retry(self):
        pub = self.client.pubs[goal.GOAL]
        pub.publish.side_effect = lambda msg: self.status('tracking', 'stopped')
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        pub.publish.assert_called_once()

    def test_dry_run_no_client(self):
        with patch.object(sys, 'argv', ['goal.py', '--dry-run']), patch.object(goal, 'Terminal') as terminal, \
                patch('builtins.input', side_effect=['1 2', '1 2 3', '2 3 4;5 6 7', 'q']):
            goal.main()
        terminal.assert_not_called()
        self.assertIn(goal.GOAL, self.output.getvalue())
        self.assertIn(goal.ROUTE, self.output.getvalue())


if __name__ == '__main__':
    unittest.main()
