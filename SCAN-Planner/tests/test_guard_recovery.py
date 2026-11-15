#!/usr/bin/env python3
"""Run the real guard loop with in-memory ROS/SDK substitutes, never hardware."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parents[1] / 'src/planner/plan_manage/scripts/go2_nav_guard.py'
spec = importlib.util.spec_from_file_location('recovery_guard', SOURCE)
guard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard)


class Stamp:
    def __init__(self, value):
        self.value = value

    def to_sec(self):
        return self.value


def point(x=0., y=0., z=0.):
    return NS(x=x, y=y, z=z)


class Message:
    def __init__(self):
        self.header = NS(stamp=Stamp(0), frame_id='world')
        self.pose = NS(position=point(), orientation=NS(x=0., y=0., z=0., w=1.))
        self.poses = []


class Harness:
    def __init__(self, end=5., age=lambda t: .05, plans=True, motion=True, goal_wait_timeout=30.,
                 plan_delay=.02, remote_keys=0, params_override=None, cloud_age=None,
                 curve_points=None, sdk_position=lambda t: [0., 0., 0.], switch_delay=0.,
                 switch_result=0, move_delay=0., body_x=lambda t: 0., callback_lead=0., curve_duration=1.,
                 body_z=lambda t: 0.):
        self.now, self.end, self.age = 0., end, age
        self.plans, self.motion = plans, motion
        self.goal_wait_timeout = goal_wait_timeout
        self.plan_delay, self.remote_keys = plan_delay, remote_keys
        self.params_override, self.cloud_age = params_override or {}, cloud_age
        self.curve_points, self.sdk_position = curve_points, sdk_position
        self.switch_delay, self.switch_result = switch_delay, switch_result
        self.move_delay, self.body_x = move_delay, body_x
        self.body_z = body_z
        self.callback_lead, self.curve_duration = callback_lead, curve_duration
        self.controller_enabled = self.controller_has_curve = False
        self.controller_enable_stamp = None
        self.controller_lease_losses = 0
        self.delayed_move = False
        self.sdk_call_times = []
        self.events, self.subscribers, self.services = [], {}, {}
        self.outputs, self.logs, self.sdk_calls = {}, [], []
        self.sdk_cache = None
        self.traj_id = 0
        self.shutdown_reason = None

    def at(self, when, callback):
        self.events.append((when, callback))
        self.events.sort(key=lambda event: event[0])

    def emit(self, topic, msg, caller='/scan_planner_node'):
        msg._connection_header = {'callerid': caller}
        cb, args = self.subscribers[topic]
        cb(msg, *args)

    def goal(self, x=1., stamp_age=0., frame='world', z=0.):
        msg = Message()
        msg.header = NS(stamp=Stamp(1000+self.now-stamp_age), frame_id=frame)
        msg.pose.position.x = x
        msg.pose.position.z = z
        self.emit('/scan_navigation/goal', msg, '/test_goal')

    def confirm(self):
        return self.services['/scan_navigation/execute'](None)

    def curve(self):
        self.traj_id += 1
        header = NS(stamp=Stamp(1000+self.now), frame_id='world')
        self.emit('/scan_planner_node/global_list', NS(header=header, points=[point()]))
        points = self.curve_points if self.curve_points is not None else [point(x=x, z=.4*x) for x in (-1., 0., 1., 2.)]
        msg = NS(start_time=header.stamp, traj_id=self.traj_id, order=3,
                 pos_pts=points, knots=[k*self.curve_duration for k in range(-3, len(points)+1)])
        self.emit('/planning/bspline', msg)

    def tick(self, delay):
        self.now = round(self.now+delay, 6)
        age = self.age(self.now)
        if age is not None:
            header = NS(stamp=Stamp(1000+self.now-age), frame_id='world')
            odom = Message()
            odom.pose.position.x = self.body_x(self.now)
            odom.pose.position.z = self.body_z(self.now)
            odom.header, odom.pose = header, NS(pose=odom.pose)
            self.emit('/LIO/odom_vehicle', odom, '/lio')
            cloud_age = age if self.cloud_age is None else self.cloud_age(self.now)
            if cloud_age is not None:
                cloud_header = NS(stamp=Stamp(1000+self.now-cloud_age), frame_id='world')
                self.emit('/LIO/clouds_lidar', NS(header=cloud_header, width=10, height=1), '/lio')
        # Match the controller's independent 250ms enable lease. A lost lease
        # discards the curve; a later True alone cannot restore it.
        frozen, velocity = False, 0.
        if (not self.controller_enabled or self.controller_enable_stamp is None
                or self.now-self.controller_enable_stamp > .25):
            if self.controller_enabled:
                self.controller_has_curve = False
                self.controller_lease_losses += 1
            self.controller_enabled = False
            frozen = True
        elif self.controller_has_curve:
            velocity = .1
        self.emit('/scan_navigation/controller_frozen', NS(data=frozen), '/closed_loop_controller')
        self.emit('/scan_navigation/cmd_vel', NS(linear=point(x=velocity), angular=point()), '/closed_loop_controller')
        if self.sdk_cache:
            self.sdk_cache(NS(body_height=.4, imu_state=NS(rpy=[0., 0., 0.]), position=self.sdk_position(self.now)), 'state')
            self.sdk_cache((self.remote_keys, [0.]*5), 'remote')
        while self.events and self.events[0][0] <= self.now:
            _, callback = self.events.pop(0)
            callback()
        # Optional sub-cycle callback lead models ROS data received just before
        # the loop, instead of giving every event an identical fake timestamp.
        self.now += self.callback_lead

    def publisher(self, topic, *_args, **_kwargs):
        self.outputs[topic] = []
        def publish(message):
            self.outputs[topic].append((self.now, message))
            if topic == '/scan_navigation/tracking_enabled':
                if not message and self.controller_enabled:
                    self.controller_has_curve = False
                self.controller_enabled = bool(message)
                self.controller_enable_stamp = self.now
            elif topic == '/scan_navigation/accepted_bspline':
                self.controller_has_curve = True
            if topic == '/initial_path' and self.plans:
                self.at(self.now+self.plan_delay, self.curve)
        return NS(publish=publish, get_num_connections=lambda: 2)

    def subscriber(self, topic, _kind, cb, *args, **_kwargs):
        self.subscribers[topic] = cb, args
        return NS(get_num_connections=lambda: 1)

    def connect(self, cache):
        self.sdk_cache = cache
        def call(name, *args):
            self.sdk_calls.append((name, args))
            self.sdk_call_times.append((self.now, name, args))
            if name == 'SwitchJoystick' and args == (False,):
                if self.switch_delay:
                    self.tick(self.switch_delay)
                if isinstance(self.switch_result, Exception):
                    raise self.switch_result
                return self.switch_result
            if name == 'Move' and any(args) and self.move_delay and not self.delayed_move:
                self.delayed_move = True
                self.tick(self.move_delay)
            return 0
        return NS(Move=lambda *a: call('Move', *a), StopMove=lambda: call('StopMove'),
                  SwitchJoystick=lambda x: call('SwitchJoystick', x)), ()

    def run(self):
        modules = {}
        for package, types in {
            'geometry_msgs.msg': ['Twist', 'PoseStamped'], 'nav_msgs.msg': ['Odometry', 'Path'],
            'sensor_msgs.msg': ['PointCloud2'], 'scan_planner.msg': ['Bspline'],
            'std_msgs.msg': ['Bool'], 'std_srvs.srv': ['Trigger', 'TriggerResponse'],
            'visualization_msgs.msg': ['Marker'],
        }.items():
            modules[package.split('.')[0]] = ModuleType(package.split('.')[0])
            module = modules[package] = ModuleType(package)
            for name in types:
                setattr(module, name, Message)
        modules['std_srvs.srv'].TriggerResponse = lambda ok, msg: NS(success=ok, message=msg)
        ros = modules['rospy'] = ModuleType('rospy')
        params = {'/scan_planner_node/fsm/navi_mode': 3, '~enable_motion': self.motion,
                  '~goal_wait_timeout': self.goal_wait_timeout,
                  '/scan_planner_node/grid_map/body_height': .4,
                  '/scan_planner_node/fsm/planning_horizon': 3.5}
        params.update(self.params_override)
        ros.init_node = lambda *_a, **_k: None
        ros.get_param = lambda key, default=None: params.get(key, default)
        ros.get_name = lambda: '/go2_nav_guard'
        ros.Time = NS(now=lambda: Stamp(1000+self.now))
        ros.Publisher, ros.Subscriber = self.publisher, self.subscriber
        ros.Service = lambda topic, kind, cb: self.services.update({topic: cb})
        ros.is_shutdown = lambda: self.now >= self.end
        ros.signal_shutdown = lambda reason: setattr(self, 'shutdown_reason', reason)
        def log(fmt, *args):
            self.logs.append((self.now, fmt % args if args else fmt))
        ros.logwarn = ros.logerr = ros.loginfo = log
        ros.logwarn_throttle = lambda _period, fmt, *args: log(fmt, *args)
        with tempfile.TemporaryDirectory() as directory, \
                patch.dict(sys.modules, modules), patch.object(guard, 'PROJECT', Path(directory)), \
                patch.object(guard, 'connect_sport', self.connect), \
                patch.object(guard.time, 'monotonic', lambda: self.now), \
                patch.object(guard.time, 'sleep', self.tick), patch('signal.signal'):
            guard.main()
            self.trace = json.loads((Path(directory)/'runtime/logs/scan_navigation_tracking.json').read_text())
            last = Path(directory)/'runtime/logs/scan_navigation_last_rejection.json'
            self.rejection = json.loads(last.read_text()) if last.exists() else None
        return self


class RecoveryTests(unittest.TestCase):
    def test_flat_arrival_settles_after_curve_end_despite_z_variation(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=2., motion=motion, params_override={'~check_goal_height': False},
                            curve_points=[point(x=x) for x in (-1., 0., 1., 2.)],
                            body_x=lambda t: 0. if t < 1. else .96,
                            body_z=lambda t: -.04 if t < 1.1 else -.093)
                h.at(.1, lambda: h.goal(z=-.4))
                h.run()
                self.assertEqual(h.shutdown_reason, 'goal reached in XY (height check disabled)')
                self.assertFalse(h.trace['check_goal_height'])
                self.assertGreaterEqual(h.trace['last_goal_error']['settled_for_s'], .4)
                self.assertGreater(h.trace['last_goal_error']['z_m'], .08)
                self.assertTrue(all(not any(sample['cmd']) for sample in h.trace['samples']
                                    if sample['odom'][0] == .96))
                # XY arrival does not rewrite the XYZ reference goal or bypass spline validation.
                self.assertEqual(h.trace['goal']['target_body'], [1., 0., 0.])

    def test_default_xyz_arrival_still_rejects_height_error_at_expiry(self):
        h = Harness(end=2., curve_points=[point(x=x) for x in (-1., 0., 1., 2.)],
                    body_x=lambda t: 0. if t < 1. else .96,
                    body_z=lambda t: -.04 if t < 1.1 else -.093)
        h.at(.1, lambda: h.goal(z=-.4))
        h.run()
        self.assertIn('trajectory expired before XYZ arrival', h.shutdown_reason)
        self.assertTrue(h.trace['check_goal_height'])
        self.assertGreater(h.trace['last_goal_error']['z_m'], .08)
        self.assertFalse(h.trace['last_goal_error']['within_tolerance'])

    def test_flat_arrival_does_not_accept_a_distant_xy_goal(self):
        h = Harness(end=2., params_override={'~check_goal_height': False},
                    curve_points=[point(x=x) for x in (-1., 0., 1., 2.)])
        h.at(.1, lambda: h.goal(z=-.4))
        h.run()
        self.assertIn('trajectory expired before XY arrival', h.shutdown_reason)
        self.assertAlmostEqual(h.trace['last_goal_error']['xy_m'], 1.)

    def test_flat_arrival_keeps_xyz_spline_endpoint_validation(self):
        # The default synthetic spline ends at body Z=.4, but this goal requests Z=0.
        h = Harness(end=2., params_override={'~check_goal_height': False})
        h.at(.1, lambda: h.goal(z=-.4))
        h.run()
        self.assertIn('trajectory start or endpoint', h.shutdown_reason)
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
        self.assertFalse(h.sdk_calls)

    def test_height_check_requires_boolean(self):
        h = Harness(params_override={'~check_goal_height': 'false'})
        with self.assertRaisesRegex(ValueError, 'check_goal_height must be a boolean'):
            h.run()
        self.assertFalse(h.sdk_calls)

    def assert_waiting_without_motion(self, h):
        self.assertGreaterEqual(h.now, h.end)
        self.assertEqual(h.shutdown_reason, 'shutdown')
        self.assertFalse(h.sdk_calls)
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
        self.assertTrue(all(value is False for _, value in h.outputs['/scan_navigation/tracking_enabled']))

    def assert_auto_tracking(self, h, earliest=0.):
        accepted = h.outputs['/scan_navigation/accepted_bspline']
        self.assertEqual(len(accepted), 1)
        self.assertGreaterEqual(accepted[0][0], earliest)
        self.assertTrue(any(value for _, value in h.outputs['/scan_navigation/tracking_enabled']))
        self.assertTrue(all(not value for t, value in h.outputs['/scan_navigation/tracking_enabled']
                            if t < accepted[0][0]))
        self.assertTrue(any('Automatic tracking started' in msg for _, msg in h.logs))
        self.assertEqual(h.trace['execution_policy'], 'automatic_after_validation')
        if h.motion:
            self.assertIn(('SwitchJoystick', (False,)), h.sdk_calls)
            self.assertIn(('Move', (.1, 0., 0.)), h.sdk_calls)
        else:
            self.assertFalse(h.sdk_calls)

    def test_no_goal_and_legacy_execute_never_start_motion(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=32., motion=motion)
                answers = []
                h.at(.1, lambda: answers.append(h.confirm()))
                h.run()
                self.assert_waiting_without_motion(h)
                self.assertFalse(answers[0].success)
                self.assertIn('No execute confirmation is required', answers[0].message)
                self.assertFalse(h.outputs['/initial_path'])

    def test_fresh_goal_automatically_tracks_without_confirm(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=.8, motion=motion)
                h.at(.1, h.goal)
                h.run()
                self.assert_auto_tracking(h, .1)
                self.assertEqual(len(h.outputs['/initial_path']), 2 if motion else 1)
                self.assertIsNone(h.rejection)

    def test_same_goal_retry_and_legacy_execute_do_not_restart_tracking(self):
        h = Harness(end=.8)
        answers = []
        h.at(.1, h.goal)
        h.at(.3, h.goal)
        h.at(.4, lambda: answers.append(h.confirm().success))
        h.run()
        self.assert_auto_tracking(h)
        self.assertEqual(answers, [False])
        self.assertEqual(len(h.outputs['/initial_path']), 2)

    def test_22_second_old_input_rejects_goal_without_exiting_or_replaying(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(age=lambda t: 22. if t < 3. else .05, motion=motion, goal_wait_timeout=2.)
                h.at(.1, h.goal)
                h.run()
                self.assert_waiting_without_motion(h)
                self.assertIn('goal input wait timed out (2 s)', h.rejection['reason'])
                self.assertAlmostEqual(h.rejection['last_input_ages']['odometry'], 22.)
                self.assertFalse(h.outputs['/initial_path'])

    def test_recovery_requires_a_new_goal_after_request_expiry(self):
        h = Harness(end=3.8, age=lambda t: 22. if t < 3. else .05, goal_wait_timeout=2.)
        h.at(.1, h.goal)
        h.at(3.1, h.goal)
        h.run()
        self.assert_auto_tracking(h, 3.1)
        self.assertEqual(len(h.outputs['/initial_path']), 2)
        self.assertEqual(len(h.trace['rejected_goals']), 1)

    def test_fresh_goal_survives_internal_wait_longer_than_two_seconds(self):
        for motion in (False, True):
            for receipt_age in (0., 1.9):
                with self.subTest(motion=motion, receipt_age=receipt_age):
                    h = Harness(end=3.8, age=lambda t: 22. if t < 3. else .05, motion=motion)
                    h.at(.1, lambda: h.goal(stamp_age=receipt_age))
                    h.run()
                    self.assert_auto_tracking(h, 3.)
                    self.assertIsNone(h.rejection)
                    self.assertEqual(len(h.outputs['/initial_path']), 2 if motion else 1)
                    info = h.trace['goal_receipt']
                    self.assertAlmostEqual(info['age_at_receipt'], receipt_age)
                    self.assertGreater(info['wait_elapsed'], 2.)

    def test_default_wait_deadline_discards_goal_before_late_recovery(self):
        h = Harness(end=33., age=lambda t: 22. if t < 31. else .05)
        h.at(.1, h.goal)
        h.run()
        self.assert_waiting_without_motion(h)
        self.assertIn('goal input wait timed out (30 s)', h.rejection['reason'])
        self.assertGreaterEqual(h.rejection['goal_receipt']['wait_elapsed'], 30.)
        self.assertFalse(h.outputs['/initial_path'])

    def test_input_wait_is_independent_of_removed_confirmation_deadline(self):
        h = Harness(end=31.8, age=lambda t: 22. if t < 31. else .05, goal_wait_timeout=40.)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h, 31.)
        self.assertIsNone(h.rejection)

    def test_stale_localization_during_tracking_still_aborts_and_restores(self):
        h = Harness(age=lambda t: 22. if t >= .6 else .05)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('acquisition age', h.shutdown_reason)
        self.assertIn(('StopMove', ()), h.sdk_calls)
        self.assertIn(('SwitchJoystick', (True,)), h.sdk_calls)
        self.assertEqual(h.outputs['/scan_navigation/tracking_enabled'][-1][1], False)

    def test_invalid_header_is_rejected_at_receipt_while_localization_is_stale(self):
        for kwargs, expected in (({'stamp_age': 3.}, 'goal at receipt acquisition age'),
                                 ({'stamp_age': -.2}, 'goal at receipt acquisition age'),
                                 ({'frame': 'map'}, 'goal frame must be world')):
            with self.subTest(kwargs=kwargs):
                h = Harness(age=lambda t: 22. if t < 3. else .05)
                h.at(.1, lambda: h.goal(**kwargs))
                h.run()
                self.assert_waiting_without_motion(h)
                self.assertIn(expected, h.rejection['reason'])
                self.assertLess(h.rejection['stamp'], 1001.)
                self.assertFalse(h.outputs['/initial_path'])

    def test_missing_localization_never_kills_waiting_node(self):
        h = Harness(end=32., age=lambda t: None)
        h.at(.1, h.goal)
        h.run()
        self.assert_waiting_without_motion(h)
        self.assertIn('missing feedback', h.rejection['reason'])

    def test_planning_timeout_with_or_without_stale_data_is_recoverable(self):
        for stale in (False, True):
            with self.subTest(stale=stale):
                h = Harness(end=12., plans=False, age=lambda t: 22. if stale and t > .2 else .05)
                h.at(.1, h.goal)
                h.at(11., h.curve)
                h.run()
                self.assert_waiting_without_motion(h)
                self.assertIn('planning timed out', h.rejection['reason'])

    def test_planning_pauses_for_fresh_localization_before_tracking(self):
        h = Harness(end=1.8, plan_delay=.6, age=lambda t: 1.2 if .2 < t < .8 else .05)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h, .8)
        self.assertIsNone(h.rejection)

    def test_invalid_goal_is_rejected_and_fresh_resubmission_works(self):
        for kwargs in ({'x': 3.01}, {'frame': 'map'}, {'stamp_age': 3.}):
            with self.subTest(kwargs=kwargs):
                h = Harness(end=1.8)
                h.at(.1, lambda: h.goal(**kwargs))
                h.at(1., h.goal)
                h.run()
                self.assert_auto_tracking(h, 1.)
                self.assertEqual(len(h.outputs['/initial_path']), 2)
                self.assertEqual(len(h.trace['rejected_goals']), 1)

    def test_no_valid_matching_curve_means_no_motion(self):
        for invalid in ('endpoint', 'stamp'):
            with self.subTest(invalid=invalid):
                h = Harness(plans=False)
                h.at(.1, h.goal)
                def bad_curve():
                    h.curve()
                    if invalid == 'endpoint':
                        h.emit('/planning/bspline', NS(start_time=Stamp(1000+h.now), traj_id=2, order=3,
                               pos_pts=[point(x=x, z=3.) for x in (-1., 0., 1., 2.)], knots=list(range(-3, 5))))
                    else:
                        h.emit('/planning/bspline', NS(start_time=Stamp(999.), traj_id=2, order=3,
                               pos_pts=[point(x=x, z=.4*x) for x in (-1., 0., 1., 2.)], knots=list(range(-3, 5))))
                h.at(.2, bad_curve)
                h.run()
                self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
                self.assertFalse(h.sdk_calls)

    def test_stop_during_planning_prevents_automatic_tracking(self):
        h = Harness(plan_delay=.5)
        h.at(.1, h.goal)
        h.at(.2, lambda: h.services['/scan_navigation/stop'](None))
        h.run()
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
        self.assertFalse(h.sdk_calls)

    def test_remote_input_before_start_blocks_motion(self):
        h = Harness(end=3., goal_wait_timeout=2., remote_keys=1)
        h.at(.1, h.goal)
        h.run()
        self.assert_waiting_without_motion(h)
        self.assertIn('remote takeover', h.rejection['reason'])

    def test_slow_sdk_switch_never_exposes_an_enabled_tracker(self):
        for delay in (.312032506, .4):
            with self.subTest(delay=delay):
                h = Harness(end=2., switch_delay=delay, callback_lead=.000001, curve_duration=20.)
                h.at(.1, h.goal)
                h.run()
                self.assert_auto_tracking(h)
                self.assertEqual(h.shutdown_reason, 'shutdown')
                self.assertEqual(h.controller_lease_losses, 0)
                switch = next(c for c in h.trace['sdk_calls']
                              if c['method'] == 'SwitchJoystick' and c['args'] == [False])
                switch_done = switch['started'] + switch['duration_s']
                self.assertAlmostEqual(switch['duration_s'], delay, places=5)
                self.assertEqual(switch['phase'], 'acquiring_control')
                self.assertTrue(all(not value for t, value in h.outputs['/scan_navigation/tracking_enabled']
                                    if t <= switch_done))
                self.assertGreater(h.outputs['/initial_path'][1][0], switch_done)
                self.assertEqual(h.outputs['/scan_navigation/accepted_bspline'][0][1].traj_id, 2)
                self.assertLess(h.trace['max_enable_gap_s'], .25)

    def test_post_switch_reference_uses_new_pose(self):
        h = Harness(end=1.2, switch_delay=.312, body_x=lambda t: .08 if t >= .3 else 0.)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        paths = h.outputs['/initial_path']
        self.assertEqual(len(paths), 2)
        self.assertEqual(paths[0][1].poses[0].pose.position.x, 0.)
        self.assertEqual(paths[1][1].poses[0].pose.position.x, .08)
        self.assertEqual(h.trace['goal']['start_body'][0], .08)

    def assert_control_preparation_aborted(self, h):
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
        self.assertTrue(all(not value for _, value in h.outputs['/scan_navigation/tracking_enabled']))
        self.assertFalse(any(name == 'Move' and any(args) for name, args in h.sdk_calls))
        self.assertIn(('StopMove', ()), h.sdk_calls)
        self.assertIn(('SwitchJoystick', (True,)), h.sdk_calls)

    def test_sdk_switch_failure_or_exception_restores_without_enabling(self):
        for result in (7, RuntimeError('SDK switch transport failed')):
            with self.subTest(result=result):
                h = Harness(switch_delay=.312, switch_result=result)
                h.at(.1, h.goal)
                h.run()
                self.assert_control_preparation_aborted(h)
                self.assertIn('switch', h.shutdown_reason)

    def test_stop_during_sdk_switch_prevents_activation(self):
        h = Harness(switch_delay=.312)
        h.at(.1, h.goal)
        h.at(.2, lambda: h.services['/scan_navigation/stop'](None))
        h.run()
        self.assert_control_preparation_aborted(h)

    def test_remote_takeover_during_sdk_switch_prevents_activation(self):
        h = Harness(switch_delay=.312)
        h.at(.1, h.goal)
        h.at(.2, lambda: setattr(h, 'remote_keys', 1))
        h.run()
        self.assert_control_preparation_aborted(h)
        self.assertEqual(h.shutdown_reason, 'remote takeover')

    def test_new_goal_during_sdk_switch_prevents_activation(self):
        h = Harness(switch_delay=.312)
        h.at(.1, h.goal)
        h.at(.2, lambda: h.goal(x=.7))
        h.run()
        self.assert_control_preparation_aborted(h)
        self.assertIn('another goal received', h.shutdown_reason)

    def test_stale_localization_after_switch_is_not_used_to_start(self):
        h = Harness(switch_delay=.312, age=lambda t: 1.2 if t >= .2 else .05)
        h.at(.1, h.goal)
        h.run()
        self.assert_control_preparation_aborted(h)
        self.assertIn('odometry acquisition age', h.shutdown_reason)

    def test_post_switch_planning_timeout_restores_control(self):
        h = Harness(end=12., switch_delay=.312)
        h.at(.1, h.goal)
        h.at(.2, lambda: setattr(h, 'plans', False))
        h.run()
        self.assert_control_preparation_aborted(h)
        self.assertIn('planning timed out', h.shutdown_reason)
        self.assertEqual(len(h.outputs['/initial_path']), 2)

    def test_slow_move_send_ends_trial_without_reenabling_lost_curve(self):
        h = Harness(move_delay=.312)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('guard heartbeat gap', h.shutdown_reason)
        self.assertEqual(h.controller_lease_losses, 1)
        move = next(c for c in h.trace['sdk_calls'] if c['method'] == 'Move' and c['duration_s'] > .3)
        self.assertTrue(all(not value for t, value in h.outputs['/scan_navigation/tracking_enabled']
                            if t > move['started']))
        self.assertGreater(h.trace['max_enable_gap_s'], .25)
        self.assertIn(('StopMove', ()), h.sdk_calls)

    def test_scheduler_gap_cannot_be_hidden_by_an_independent_heartbeat(self):
        h = Harness()
        h.at(.1, h.goal)
        h.at(.5, lambda: h.tick(.3))
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('guard heartbeat gap', h.shutdown_reason)
        self.assertTrue(all(not value for t, value in h.outputs['/scan_navigation/tracking_enabled'] if t >= .8))

    def test_350ms_to_one_second_warns_but_does_not_block_or_interrupt_tracking(self):
        for motion in (False, True):
            for age in (.365, .369, .499, .5, .5052533149719238, .8, .999, 1.):
                with self.subTest(motion=motion, age=age):
                    h = Harness(end=.8, age=lambda t: age, motion=motion)
                    h.at(.1, h.goal)
                    h.run()
                    self.assert_auto_tracking(h)
                    self.assertEqual(h.shutdown_reason, 'shutdown')
                    self.assertTrue(any('Localization latency warning' in msg for _, msg in h.logs))
                    self.assertFalse(any('Goal processing paused' in msg for _, msg in h.logs))
                    self.assertEqual(h.trace['odom_max_age'], 1.)
                    self.assertEqual(h.trace['cloud_max_age'], 1.)
                    self.assertEqual(h.trace['odom_warn_age'], .35)

    def test_just_over_one_second_still_aborts_tracking(self):
        h = Harness(age=lambda t: 1.001 if t >= .6 else .05, cloud_age=lambda t: .05)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('odometry acquisition age', h.shutdown_reason)
        self.assertIn('outside [-0.1, 1.000]s', h.shutdown_reason)
        self.assertIn(('StopMove', ()), h.sdk_calls)

    def test_arrival_loss_stops_even_before_data_age_reaches_500ms(self):
        h = Harness(age=lambda t: .05 if t < .3 else None)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('missing fresh world-frame', h.shutdown_reason)
        self.assertLess(h.trace['last_input_ages']['odometry'], .5)
        self.assertGreater(h.trace['input_timing']['odometry_arrival_gap'], .4)

    def test_odometry_age_override_is_used(self):
        h = Harness(age=lambda t: .45 if t >= .6 else .05,
                    params_override={'~odom_max_age': .4})
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('outside [-0.1, 0.400]s', h.shutdown_reason)

    def test_invalid_age_thresholds_fail_before_sdk_connection(self):
        for params in ({'~odom_max_age': float('nan')}, {'~odom_warn_age': 0.},
                       {'~odom_warn_age': 1.1}, {'~odom_max_age': -.5}):
            with self.subTest(params=params):
                h = Harness(params_override=params)
                with self.assertRaisesRegex(ValueError, 'odometry age thresholds'):
                    h.run()
                self.assertIsNone(h.sdk_cache)

    def test_cloud_age_over_one_second_aborts_tracking(self):
        h = Harness(cloud_age=lambda t: 1.001 if t >= .6 else .05)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('lidar acquisition age', h.shutdown_reason)
        self.assertIn('outside [-0.1, 1.000]s', h.shutdown_reason)
        self.assertIn(('StopMove', ()), h.sdk_calls)

    def test_cloud_age_override_is_used_independently(self):
        h = Harness(cloud_age=lambda t: .505 if t >= .6 else .05,
                    params_override={'~cloud_max_age': .5})
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('lidar acquisition age', h.shutdown_reason)
        self.assertIn('outside [-0.1, 0.500]s', h.shutdown_reason)

    def test_invalid_cloud_age_fails_before_sdk_connection(self):
        for limit in (0., -.5, float('nan'), float('inf')):
            with self.subTest(limit=limit):
                h = Harness(params_override={'~cloud_max_age': limit})
                with self.assertRaisesRegex(ValueError, 'cloud_max_age must be finite and positive'):
                    h.run()
                self.assertIsNone(h.sdk_cache)

    def test_cloud_arrival_loss_stops_with_fresh_odometry(self):
        h = Harness(cloud_age=lambda t: .05 if t < .3 else None)
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('missing fresh world-frame', h.shutdown_reason)
        self.assertLess(h.trace['last_input_ages']['cloud'], 1.)
        self.assertGreater(h.trace['input_timing']['cloud_arrival_gap'], .7)
        self.assertLess(h.trace['input_timing']['odometry_arrival_gap'], .4)

    def test_three_meter_goal_tracks_without_old_displacement_cutoff(self):
        points = [point(x=x, z=.4*x/3) for x in (0.,0.,0.,1.,2.,3.,3.,3.)]
        h = Harness(end=.8, curve_points=points, sdk_position=lambda t: [2.3 if t > .5 else 0.,0.,0.])
        h.at(.1, lambda: h.goal(x=3.))
        h.run()
        self.assert_auto_tracking(h)
        self.assertEqual(h.shutdown_reason, 'shutdown')
        self.assertEqual(h.trace['range_limits'], dict(max_goal_xy=3., max_goal_distance=3.5,
                                                      max_trial_displacement=3.7))
        self.assertEqual(h.trace['goal']['target_body'], [3., 0., .4])

    def test_displacement_over_3_7m_still_aborts(self):
        h = Harness(sdk_position=lambda t: [3.71 if t > .5 else 0.,0.,0.])
        h.at(.1, h.goal)
        h.run()
        self.assert_auto_tracking(h)
        self.assertIn('trial time/distance limit', h.shutdown_reason)
        self.assertIn(('StopMove', ()), h.sdk_calls)

    def test_goal_distance_override_is_used(self):
        h = Harness(params_override={'~max_goal_xy': 2.})
        h.at(.1, lambda: h.goal(x=3.))
        h.run()
        self.assert_waiting_without_motion(h)
        self.assertIn('horizontal goal outside 0.15–2 m', h.rejection['reason'])

    def test_invalid_range_limits_fail_before_sdk_connection(self):
        for params in ({'~max_goal_xy': float('nan')}, {'~max_goal_xy': .1},
                       {'~max_goal_distance': 2.5}, {'~max_trial_displacement': 3.5}):
            with self.subTest(params=params):
                h = Harness(params_override=params)
                with self.assertRaisesRegex(ValueError, 'range limits must be finite'):
                    h.run()
                self.assertIsNone(h.sdk_cache)


if __name__ == '__main__':
    unittest.main()
