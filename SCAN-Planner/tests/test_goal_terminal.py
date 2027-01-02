"""Offline only. No ROS node, network or SDK."""
import json
import os
import queue
import sys
import threading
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


class Stamp(float):
    def to_sec(self):
        return float(self)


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
        client.session = ('executor-uri', True, True)
        client.master = Mock()
        client.master.lookupNode.return_value = 'executor-uri'
        client.master.getParam.side_effect = {
            goal.EXECUTOR+'/enable_motion': True,
            goal.EXECUTOR+'/check_goal_height': True,
            '/scan_planner_node/fsm/navi_mode': 3}.__getitem__
        self.cmd = '/scan_navigation/cmd_vel'
        self.listeners = [(goal.GOAL, [goal.EXECUTOR]), (goal.ROUTE, [goal.EXECUTOR])]
        client.master.getSystemState.return_value = (
            [(self.cmd, ['/closed_loop_controller'])], self.listeners + [(self.cmd, [goal.EXECUTOR])], [])
        client.ros = Mock()
        client.ros.is_shutdown.return_value = False
        client.ros.Time.now.side_effect = [Stamp(1), Stamp(2), Stamp(3)]
        client.goal_stamp = None
        client.result_received = threading.Event()
        client.feedback = Mock()
        client.feedback.get_num_connections.return_value = 1
        client.status = Mock()
        client.status.get_num_connections.return_value = 1
        client.pubs = {goal.GOAL: Mock(), goal.ROUTE: Mock()}
        for pub in client.pubs.values():
            pub.get_num_connections.return_value = 1
            pub.publish.side_effect = lambda msg: self.completed(msg.header.stamp)

    def feedback(self, event, stamp, caller=goal.EXECUTOR, **fields):
        payload = dict(event=event, goal_stamp=stamp, **fields)
        self.client.on_feedback(NS(data=json.dumps(payload), _connection_header={'callerid': caller}))

    def completed(self, stamp):
        self.status('planning','tracking','releasing')
        self.feedback('arrival',stamp,result='reached',xy_m=.08,z_m=.05,
                      check_goal_height=True,adjusted=False,release_confirmed=None)
        self.status('waiting')

    def status(self, *phases):
        for phase in phases:
            self.client.on_status(NS(data=phase, _connection_header={'callerid': goal.EXECUTOR}))

    def test_turn_client_reports_collision_and_can_then_send_xyz(self):
        self.client.master.getSystemState.return_value[1].append((goal.TURN+'/goal', [goal.EXECUTOR]))
        action = Mock()
        action.get_state.return_value = 4
        result = NS(success=False,preview_only=False,control_acquired=True,release_confirmed=True,
                    rotated_rad=.1,final_error_rad=.4,reason='turn blocked: collision at world yaw 45 deg')
        action.get_result.return_value = result
        action.get_goal_status_text.return_value = result.reason + '\n转向时延 [rotating] 图内位姿 120.0'

        def send(request, done_cb, feedback_cb):
            self.assertTrue(request.enable_motion)
            self.assertEqual(request.angle_rad, .5)
            self.status('turn_precheck','rotating')
            feedback_cb(NS(rotated_rad=.1,remaining_rad=.4,angular_velocity=.3))
            self.status('releasing','waiting')
            done_cb(4,result)
        action.send_goal.side_effect = send
        with patch.dict(sys.modules, {'actionlib': NS(SimpleActionClient=lambda *_:action),
                                      'actionlib_msgs.msg': NS(GoalStatus=NS(REJECTED=5)),
                                      'scan_planner.msg': NS(TurnAction=object,TurnGoal=NS)}):
            self.client.submit_turn(.5)
        self.assertIn('预计机身与障碍物重叠', self.output.getvalue())
        self.assertIn('world 航向 45°', self.output.getvalue())
        self.assertIn('恢复遥控',self.output.getvalue())
        self.assertIn('图内位姿 120.0',self.output.getvalue())
        self.client.pubs[goal.GOAL].publish.assert_not_called()
        self.client.submit([(1,0,-.4)])
        self.client.pubs[goal.GOAL].publish.assert_called_once()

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

    def test_busy_or_restarted_executor(self):
        self.status('tracking')
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        with self.assertRaises(RuntimeError):
            self.client.wait_idle(initial=True)
        self.client.master.lookupNode.return_value = 'restarted'
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_not_called()

    def test_missing_executor_or_changed_mode(self):
        self.client.session = ('executor-uri', False, True)
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.session = ('executor-uri', True, True)
        self.listeners[0][1][:] = ['/foxglove_bridge']
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_not_called()

    def test_shadow_must_match_controller_and_executor(self):
        self.client.master.getParam.side_effect = {
            goal.EXECUTOR+'/enable_motion': False,
            goal.EXECUTOR+'/check_goal_height': True,
            '/scan_planner_node/fsm/navi_mode': 3}.__getitem__
        self.client.session = ('executor-uri', False, True)
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_not_called()
        shadow = '/scan_navigation/shadow_cmd_vel'
        self.client.master.getSystemState.return_value = (
            [(shadow, ['/closed_loop_controller'])], self.listeners + [(shadow, [goal.EXECUTOR])], [])
        self.client.submit([(1, 0, 0)])
        self.client.pubs[goal.GOAL].publish.assert_called_once()

    def test_stop_or_loss_does_not_retry(self):
        pub = self.client.pubs[goal.GOAL]
        pub.publish.side_effect = lambda msg: self.status('tracking', 'stopped')
        with self.assertRaises(RuntimeError):
            self.client.submit([(1, 0, 0)])
        pub.publish.assert_called_once()

    def test_long_tracking_keeps_terminal_until_waiting(self):
        self.status('tracking','releasing','waiting')
        self.client.result_received.set()
        with patch.object(goal.time,'monotonic',side_effect=[0.,.1,181.,182.]):
            self.client.wait_idle()
        self.assertTrue(self.output.getvalue().strip().endswith('waiting'))

    def test_long_tracking_still_detects_disconnect(self):
        self.status('tracking')
        self.client.status.get_num_connections.return_value = 0
        with self.assertRaises(RuntimeError):
            self.client.wait_idle()

    def test_start_warning_and_terminal_miss_do_not_exit_or_resubmit(self):
        def missed(msg):
            stamp = msg.header.stamp
            self.status('planning','tracking')
            self.feedback('start_offset',stamp,traj_id=6,xy_m=.0696,z_m=.3468)
            self.status('releasing')
            self.feedback('arrival',stamp,result='not_reached',xy_m=.258,z_m=.363,
                          adjusted=False,check_goal_height=True,release_confirmed=True)
            self.status('waiting')
        pub = self.client.pubs[goal.GOAL]
        pub.publish.side_effect = missed
        self.client.submit([(1,0,-.4)])
        pub.publish.assert_called_once()
        text = self.output.getvalue()
        self.assertIn('轨迹 6 起点偏差超限，XY 0.070 m，Z 0.347 m', text)
        self.assertIn('未到达终点，XY 0.258 m，Z 0.363 m', text)
        self.assertIn('SDK 已确认停止并恢复遥控', text)
        self.assertTrue(text.strip().endswith('waiting'))
        self.client.submit([(1,0,-.4),(2,0,-.4)])
        self.assertIn('已到达终点', self.output.getvalue())
        self.assertEqual(self.output.getvalue().count('SDK 已确认'),1)

    def test_tracking_failure_uses_matching_goal_and_reports_release(self):
        self.client.goal_stamp = 3.
        self.feedback('tracking_failure',2.,kind='off_path',reason='old',release_confirmed=True)
        self.assertFalse(self.client.result_received.is_set())
        self.feedback('tracking_failure',3.,kind='off_path',reason='0.90 m',release_confirmed=True,
                      recoverable=True)
        self.assertTrue(self.client.result_received.is_set())
        self.assertIn('[WARN] 本次目标未完成，持续偏离轨迹', self.output.getvalue())
        self.assertIn('恢复遥控', self.output.getvalue())
        self.feedback('tracking_failure',3.,kind='no_progress',reason='12 s',release_confirmed=True,
                      recoverable=True)
        self.assertIn('[WARN] 本次目标未完成，长时间没有路径进展',self.output.getvalue())
        self.feedback('tracking_failure',3.,kind='no_progress',reason='12 s',release_confirmed=True,
                      recoverable=True,tracking={'progress_mode':'heading'})
        self.assertIn('[WARN] 本次目标未完成，对准航向',self.output.getvalue())
        self.feedback('tracking_failure',3.,kind='no_progress',reason='12 s',release_confirmed=False,
                      recoverable=False)
        self.assertIn('[ERROR] 本次导航中止，长时间没有路径进展',self.output.getvalue())
        self.feedback('tracking_failure',3.,kind='odom_jump',reason='1 m',release_confirmed=False)
        self.assertIn('[ERROR] 本次导航中止，定位跳变',self.output.getvalue())
        self.assertIn('请立即人工接管', self.output.getvalue())

    def test_stale_or_unknown_feedback_cannot_signal_idle(self):
        self.client.goal_stamp = 5.
        self.feedback('start_offset',4.,traj_id=5,xy_m=.35,z_m=.1)
        self.feedback('start_offset',5.,caller='/other',traj_id=5,xy_m=.35,z_m=.1)
        self.feedback('arrival',5.,result='reached')
        self.assertFalse(self.output.getvalue())
        self.assertTrue(self.client.states.empty())
        self.assertFalse(self.client.result_received.is_set())
        self.feedback('arrival',5.,result='not_reached',xy_m=.4,z_m=.2,
                      adjusted=False,check_goal_height=False,release_confirmed=False)
        self.assertIn('停止或恢复遥控未确认', self.output.getvalue())
        self.assertNotIn('SDK 已确认', self.output.getvalue())
        self.assertIn('Z 仅记录', self.output.getvalue())
        self.assertTrue(self.client.states.empty())

    def test_dry_run_no_client(self):
        with patch.object(sys, 'argv', ['goal.py', '--dry-run']), patch.object(goal, 'Terminal') as terminal, \
                patch('builtins.input', side_effect=['1 2', '1 2 3', '2 3 4;5 6 7', 'q']):
            goal.main()
        terminal.assert_not_called()
        self.assertIn(goal.GOAL, self.output.getvalue())
        self.assertIn(goal.ROUTE, self.output.getvalue())


if __name__ == '__main__':
    unittest.main()
