#!/usr/bin/env python3
"""Run the real executor loop with in-memory ROS/SDK substitutes, never hardware."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace as NS
import unittest
from unittest.mock import patch

SOURCE = Path(__file__).resolve().parents[1] / 'src/planner/plan_manage/scripts/go2_navigation_executor.py'
spec = importlib.util.spec_from_file_location('recovery_executor', SOURCE)
executor = importlib.util.module_from_spec(spec)
spec.loader.exec_module(executor)


class Stamp:
    def __init__(self, value):
        self.value = value

    def to_sec(self):
        return self.value


def point(x=0., y=0., z=0.):
    return NS(x=x, y=y, z=z)


def ramp(t, start, end, distance=1.):
    """Move continuously between fixture events rather than teleporting in one tick."""
    return distance * min(1., max(0., (t-start)/(end-start)))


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
        self.restore_result = 0
        self.stop_result = 0
        self.on_restore = None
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

    def waypoints(self, points, frame='world', stamp_age=0.):
        poses = [NS(header=NS(frame_id=frame), pose=NS(position=point(*xyz))) for xyz in points]
        self.emit('/scan_navigation/waypoints',
                  NS(header=NS(stamp=Stamp(1000+self.now-stamp_age), frame_id='world'), poses=poses), '/test_goal')

    def plan(self, msg, path=None, local=None, final=None, emergency=False, backtrack=None):
        path = path or self.outputs['/initial_path'][-1][1]
        target = path.poses[-1].pose.position
        end = final or point(target.x, target.y, target.z+.4)
        self.emit('/scan_navigation/plan',
                  NS(request_stamp=path.header.stamp, local_target=local or end, final_target=end,
                     requested_target=point(target.x, target.y, target.z+.4),
                     occupied_goal_adjusted=backtrack is not None, goal_backtrack_m=backtrack or 0.,
                     final_segment=local is None, emergency=emergency, spline=msg))

    def segment(self, start, end, terminal, duration=3., **kwargs):
        """A clamped-in-position cubic with explicit ends and increasing knots."""
        self.traj_id += 1
        points = [point(x=x) for x in (start, start, start, (start+end)/2, end, end, end)]
        msg = NS(start_time=Stamp(1000+self.now), traj_id=self.traj_id, order=3,
                 pos_pts=points, knots=[i*duration/4 for i in range(-3,8)])
        self.plan(msg, local=None if terminal else point(x=end), **kwargs)

    def curve(self, path=None):
        self.traj_id += 1
        header = NS(stamp=Stamp(1000+self.now), frame_id='world')
        points = self.curve_points if self.curve_points is not None else [point(x=x, z=.4*x) for x in (-1., 0., 1., 2.)]
        msg = NS(start_time=header.stamp, traj_id=self.traj_id, order=3,
                 pos_pts=points, knots=[k*self.curve_duration for k in range(-3, len(points)+1)])
        self.plan(msg, path)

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
                self.at(self.now+self.plan_delay, lambda: self.curve(message))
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
            if name == 'SwitchJoystick' and args == (True,):
                if self.on_restore:
                    self.on_restore()
                return self.restore_result
            if name == 'StopMove':
                return self.stop_result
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
            'sensor_msgs.msg': ['PointCloud2'], 'scan_planner.msg': ['Bspline', 'GuardedPlan'],
            'std_msgs.msg': ['Bool', 'String'], 'std_srvs.srv': ['Trigger', 'TriggerResponse'],
            'visualization_msgs.msg': ['Marker'],
        }.items():
            modules[package.split('.')[0]] = ModuleType(package.split('.')[0])
            module = modules[package] = ModuleType(package)
            for name in types:
                setattr(module, name, Message)
        if self.params_override.get('~enable_turn'):
            modules['actionlib'] = NS(ActionServer=self.action_server)
            msg = modules['scan_planner.msg']
            msg.TurnAction, msg.TurnClearance = object, object
            msg.TurnResult = msg.TurnFeedback = NS
        modules['std_srvs.srv'].TriggerResponse = lambda ok, msg: NS(success=ok, message=msg)
        ros = modules['rospy'] = ModuleType('rospy')
        params = {'/scan_planner_node/fsm/navi_mode': 3, '~enable_motion': self.motion,
                  '~goal_wait_timeout': self.goal_wait_timeout,
                  '/scan_planner_node/grid_map/body_height': .4,
                  '/scan_planner_node/fsm/planning_horizon': 3.5}
        params.update(self.params_override)
        ros.init_node = lambda name, **_k: setattr(self, 'node_name', '/' + name)
        ros.get_param = lambda key, default=None: params.get(key, default)
        ros.get_name = lambda: self.node_name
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
                patch.dict(sys.modules, modules), patch.object(executor, 'PROJECT', Path(directory)), \
                patch.object(executor, 'connect_sport', self.connect), \
                patch.object(executor.time, 'monotonic', lambda: self.now), \
                patch.object(executor.time, 'sleep', self.tick), patch('signal.signal'):
            executor.main()
            self.trials = [json.loads(f.read_text()) for f in sorted((Path(directory)/'runtime/logs/navigation_trials').glob('*.json'))]
            self.trace = json.loads((Path(directory)/'runtime/logs/scan_navigation_tracking.json').read_text())
            last = Path(directory)/'runtime/logs/scan_navigation_last_rejection.json'
            self.rejection = json.loads(last.read_text()) if last.exists() else None
        return self


class RecoveryTests(unittest.TestCase):
    def test_executor_scales_diagonal_commands_before_mock_sdk(self):
        h = Harness(end=.9)
        emit = h.emit

        def diagonal(topic, msg, caller='/scan_planner_node'):
            if topic == '/scan_navigation/cmd_vel' and msg.linear.x:
                msg.linear.x, msg.linear.y, msg.angular.z = .6, -.8, 1.2
            emit(topic, msg, caller)

        h.emit = diagonal
        h.at(.1, h.goal)
        h.run()
        moves = [args for method, args in h.sdk_calls if method == 'Move' and any(args)]
        self.assertTrue(moves)
        for x, y, yaw in moves:
            self.assertAlmostEqual(x, .45)
            self.assertAlmostEqual(y, -.60)
            self.assertAlmostEqual(yaw, 1.)
        self.assertEqual(h.trace['speed_limits'], {'max_vxy': .75, 'max_vyaw': 1.})

    def test_yaw_override_reaches_mock_sdk_and_log_at_effective_limit(self):
        for requested, expected in ((1.4, 1.), (.6, .6)):
            with self.subTest(requested=requested):
                h = Harness(end=.9, params_override={'~max_vyaw': requested})
                emit = h.emit

                def turn(topic, msg, caller='/scan_planner_node'):
                    if topic == '/scan_navigation/cmd_vel' and msg.linear.x:
                        msg.linear.x, msg.angular.z = 0., -1.5
                    emit(topic, msg, caller)

                h.emit = turn
                h.at(.1, h.goal)
                h.run()
                moves = [args for method, args in h.sdk_calls if method == 'Move' and any(args)]
                self.assertTrue(moves)
                self.assertEqual(set(moves), {(0., 0., -expected)})
                self.assertEqual(h.trace['speed_limits']['max_vyaw'], expected)

    def test_success_releases_then_waits_for_next_goal_in_same_process(self):
        for motion in (True, False):
            h = Harness(end=3., motion=motion, plans=False,
                        body_x=lambda t: ramp(t,.34,.75)+ramp(t,1.7,2.2))
            h.at(.1, lambda: h.goal(1., z=-.4))
            h.at(.2, lambda: h.segment(0., 1., True))
            if motion:
                h.at(.32, lambda: h.segment(0., 1., True))
            h.at(1.25, lambda: h.goal(2., z=-.4))
            h.at(1.45, lambda: h.segment(1., 2., True))
            if motion:
                h.at(1.65, lambda: h.segment(1., 2., True))
            h.run()
            self.assertEqual([r['reason'] for r in h.trials], ['goal reached in XYZ']*2)
            self.assertEqual([r['goal']['start_body'][0] for r in h.trials], [0., 1.])
            for trial in h.trials:
                self.assertFalse(trial['accepted_curves'][0]['start_error']['rolling'])
            self.assertEqual(h.sdk_calls.count(('SwitchJoystick', (True,))), 2 if motion else 0)
            self.assertEqual([v for t,v in h.outputs['/scan_navigation/status']].count('waiting'), 3)
            self.assertGreaterEqual(h.now, h.end)

    def test_nine_meter_goal_tracks_multiple_native_replans_from_one_path(self):
        for motion in (True, False):
            pos = lambda t: max(0., min(9., (t-.4)*.5))
            h = Harness(end=20., plans=False, motion=motion, body_x=pos,
                        sdk_position=lambda t:[pos(t),0.,0.])
            h.at(.1, lambda: h.goal(9., z=-.4))
            # getLocalTarget on x(t)=0.5*t, horizon=3.5 m, start positions 0..6 m.
            # Replay selected targets, not an assumption that all spans are exactly 3.5 m.
            targets = (3.675, 4.725, 5.6, 6.65, 7.7, 8.575, 9.)
            if motion:
                h.at(.2, lambda: h.segment(0., targets[0], False, duration=8.))
            for k, target in enumerate(targets):
                h.at(.4+2*k, lambda k=k, target=target: h.segment(k, target, k==6, duration=8.))
            h.run()
            self.assertEqual(h.trace['reason'], 'goal reached in XYZ')
            self.assertEqual(len(h.outputs['/initial_path']), 2 if motion else 1)
            self.assertEqual(len(h.outputs['/initial_path'][0][1].poses), 2)
            self.assertEqual([p['final_segment'] for p in h.trace['accepted_curves']], [False]*6+[True])
            self.assertEqual(len({p['request_stamp'] for p in h.trace['accepted_curves']}), 1)
            self.assertFalse(h.controller_lease_losses)
            self.assertEqual(h.sdk_calls.count(('SwitchJoystick', (False,))), int(motion))

    def test_single_far_goal_can_track_past_thirteen_meters(self):
        pos = lambda t: max(0., min(16., (t-.4)*.5))
        h = Harness(end=34., plans=False, body_x=pos, sdk_position=lambda t: [pos(t),0.,0.])
        h.at(.1, lambda: h.goal(16., z=-.4))
        h.at(.2, lambda: h.segment(0., 3.5, False, duration=8.))
        for x in range(0, 15, 2):
            h.at(.4+2*x, lambda x=x: h.segment(x, min(x+3.5,16.), x==14, duration=8.))
        h.run()
        self.assertEqual(h.trace['reason'], 'goal reached in XYZ')
        self.assertIsNone(h.trace['displacement_limit'])
        self.assertEqual(h.trace['goal']['intermediate_waypoints'], 0)
        self.assertEqual(len(h.trace['accepted_curves']), 8)
        self.assertEqual(len(h.outputs['/initial_path']), 2)
        for _, path in h.outputs['/initial_path']:
            self.assertEqual([p.pose.position.x for p in path.poses], [0., 16.])

    def test_rolling_mission_reaches_goal_after_more_than_sixty_seconds(self):
        h = Harness(end=66., plans=False, body_x=lambda t: ramp(t,.4,64.4,32.))
        h.at(.1, lambda: h.goal(32., z=-.4))
        h.at(.2, lambda: h.segment(0., 3.5, False))
        h.at(30., lambda: h.goal(32., z=-.4))
        for x in range(0, 32, 2):
            h.at(.4+2*x, lambda x=x: h.segment(x, min(x+3.5,32.), x==30, duration=8.))
        h.run()
        self.assertEqual(h.trace['arrival_result'],'reached')
        self.assertGreater(h.trace['samples'][-1]['time'],60.)
        self.assertEqual(len(h.trace['accepted_curves']), 16)
        self.assertEqual(len(h.outputs['/initial_path']), 2)
        self.assertFalse(any(h.trace['trace_dropped'].values()))

    def test_long_waypoint_route_keeps_all_supplied_points(self):
        h = Harness(end=.6, motion=False, plans=False)
        route = [(7.,0.,-.4), (7.,9.,.2), (1.,9.,.2)]
        h.at(.1, lambda: h.waypoints(route))
        h.at(.2, lambda: h.segment(0., 3.5, False))
        h.run()
        path = h.outputs['/initial_path'][0][1]
        self.assertEqual([executor.coordinates(p.pose.position) for p in path.poses],
                         [(0.,0.,-.4)] + route)
        self.assertGreater(h.trace['goal']['distance_m'], 22.)
        self.assertIsNone(h.trace['displacement_limit'])
        self.assertEqual(len(h.trace['accepted_curves']), 1)

    def test_route_preserves_ground_waypoints_and_checks_final_only_on_last_segment(self):
        h = Harness(end=1.2, plans=False, motion=False)
        route = [(2.,0.,-.4), (2.,2.,-.3), (0.,0.,-.4)]
        h.at(.1, lambda: h.waypoints(route))
        h.at(.2, lambda: h.segment(0., 2., False))
        h.run()
        self.assertEqual(h.trace['goal']['ground_endpoints'], [[0.,0.,-.4]]+[list(p) for p in route])
        self.assertEqual(len(h.outputs['/initial_path'][0][1].poses), 4)
        self.assertEqual(h.trace['goal']['intermediate_waypoints'], 2)
        self.assertFalse(h.trace['last_goal_error']['within_tolerance'])
        self.assertEqual(h.trace['reason'], 'shutdown')

    def test_new_goal_releases_control_and_ignores_old_curve(self):
        h = Harness(end=1.4, plans=False)
        h.at(.1, lambda: h.goal(1., z=-.4))
        h.at(.2, lambda: h.segment(0., 1., True))
        h.at(.3, lambda: h.segment(0., 1., True))
        h.at(.55, lambda: h.goal(2., z=-.4))
        h.at(.67, lambda: h.segment(0., 1., True, path=h.outputs['/initial_path'][1][1]))
        h.at(.75, lambda: h.segment(0., 2., True))
        h.at(.85, lambda: h.segment(0., 2., True))
        h.run()
        self.assertEqual([msg.traj_id for t,msg in h.outputs['/scan_navigation/accepted_bspline']], [2,5])
        self.assertEqual([args[0] for method,args in h.sdk_calls if method=='SwitchJoystick'],
                         [False,True,False,True])
        self.assertFalse(any(method=='Move' and any(args) for t,method,args in h.sdk_call_times if .55<=t<=.85))

    def test_bad_waypoints_do_not_take_control(self):
        for route,frame in [([], 'world'), ([(1,0,0)], 'map'), ([(float('nan'),0,0)],'world'),
                            ([(x,0,0) for x in range(1,66)],'world'), ([(1,0,0),(1,0,.2)],'world')]:
            h = Harness(end=.4)
            h.at(.1,lambda: h.waypoints(route, frame))
            h.run()
            self.assert_waiting_without_motion(h)
            self.assertIsNotNone(h.rejection)

    def test_occupied_goal_tracks_fallback_but_preserves_original_route(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=6., plans=False, motion=motion,
                            body_x=lambda t: ramp(t,.4,4.9,4.5))
                h.at(.1, lambda: h.waypoints([(2., 0., -.4), (5., 0., -.4)]))
                # Simulate a new map snapshot after control acquisition.
                if motion:
                    h.at(.2, lambda: h.segment(0., 2., False, final=point(4.7), backtrack=.30))
                h.at(.3, lambda: h.segment(0., 2., False, final=point(4.5), backtrack=.50))
                h.at(2.4, lambda: h.segment(2., 4.5, True, final=point(4.5), backtrack=.50))
                h.run()
                self.assertEqual(h.trace['reason'], 'occupied goal fallback reached in XYZ')
                self.assertEqual(h.trace['goal']['target_body'], [5., 0., 0.])
                self.assertEqual(h.trace['effective_target_body'], [4.5, 0., 0.])
                self.assertTrue(h.trace['occupied_goal_adjusted'])
                self.assertEqual(h.trace['goal_backtrack_m'], .5)
                self.assertEqual(h.trace['last_goal_error']['requested_xy_m'], .5)
                self.assertEqual(h.trace['last_goal_error']['xy_m'], 0.)
                self.assertEqual(h.trace['samples'][-1]['remaining'], 0.)
                self.assertEqual(len(h.trace['accepted_curves']), 2)
                self.assertIsNone(h.rejection)
                self.assertTrue(any('Occupied goal fallback' in s for _, s in h.logs))
                self.assertIn('waiting', [s for t,s in h.outputs['/scan_navigation/status'] if t > 1.])

    def test_excessive_occupied_goal_backtrack_rejected_before_takeover(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=.8, plans=False, motion=motion)
                h.at(.1, lambda: h.goal(1., z=-.4))
                # Euclidean displacement is within 0.50 m but the curved route isn't.
                h.at(.2, lambda: h.segment(0., .60, True, final=point(.60), backtrack=.5001))
                h.run()
                self.assert_waiting_without_motion(h)
                self.assertIn('backtrack exceeds', h.rejection['reason'])
                self.assertEqual(h.rejection['goal_backtrack_m'], .5001)

    def test_post_takeover_backtrack_rechecked_before_forwarding(self):
        h = Harness(end=1., plans=False)
        h.at(.1, lambda: h.goal(1., z=-.4))
        h.at(.2, lambda: h.segment(0., .69, True, final=point(.69), backtrack=.31))
        h.at(.3, lambda: h.segment(0., .49, True, final=point(.49), backtrack=.51))
        h.run()
        self.assertIn('backtrack exceeds', h.shutdown_reason)
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
        self.assertFalse(any(m == 'Move' and any(a) for m,a in h.sdk_calls))
        self.assertEqual(h.sdk_calls[-2:], [('StopMove', ()), ('SwitchJoystick', (True,))])

    def test_rolling_fallback_cannot_move_during_tracking(self):
        h = Harness(end=.8, plans=False, motion=False)
        h.at(.1, lambda: h.goal(4., z=-.4))
        h.at(.2, lambda: h.segment(0., 2., False, final=point(3.7), backtrack=.3))
        h.at(.3, lambda: h.segment(0., 2.1, False, final=point(3.6), backtrack=.4))
        h.run()
        self.assertIn('changed the effective goal', h.shutdown_reason)
        self.assertEqual(len(h.trace['accepted_curves']), 1)

    def test_fallback_still_requires_matching_terminal_spline(self):
        h = Harness(end=.8, plans=False, params_override={'~check_goal_height': False})
        h.at(.1, lambda: h.goal(1., z=-.4))
        h.at(.2, lambda: h.segment(0., 1., True, final=point(.69), backtrack=.31))
        h.run()
        self.assertIn('trajectory endpoint mismatch', h.shutdown_reason)
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
        self.assertFalse(h.sdk_calls)

    def test_unmarked_final_change_returns_to_waiting_without_replay(self):
        for motion in (False, True):
            for terminal in (False, True):
                with self.subTest(motion=motion, terminal=terminal):
                    h = Harness(end=1., plans=False, motion=motion)
                    # Reproduce the occupied endpoint from the Go2 trial in world coordinates.
                    route = [(3., -2., -.4)]
                    h.at(.1, lambda: h.waypoints(route))
                    h.at(.2, lambda: h.segment(0., 2., terminal, final=point(2.75, -1.82, -.00348)))
                    h.at(.3, lambda: h.segment(0., 2., False))  # Late plan for the rejected request.
                    h.at(.5, lambda: h.waypoints(route, stamp_age=.4))  # Same latched message.
                    h.run()
                    self.assert_waiting_without_motion(h)
                    self.assertEqual([v for t, v in h.outputs['/scan_navigation/status'] if t < h.end],
                                     ['waiting', 'planning', 'waiting'])
                    self.assertEqual(len(h.outputs['/initial_path']), 1)
                    self.assertEqual(h.rejection['reason'], 'planner changed the requested final goal')
                    self.assertEqual(h.rejection['requested_body'], [3., -2., 0.])
                    self.assertEqual(h.rejection['planner_final_body'], [2.75, -1.82, -.00348])
                    self.assertEqual(len(h.trace['rejected_goals']), 1)

    def test_first_terminal_target_mismatch_rejects_only_the_goal(self):
        h = Harness(end=1., plans=False)
        h.at(.1, lambda: h.goal(1., z=-.4))

        def mismatched_terminal():
            path = h.outputs['/initial_path'][0][1]
            h.emit('/scan_navigation/plan',
                   NS(request_stamp=path.header.stamp, final_target=point(1.), local_target=point(.7),
                      requested_target=point(1.), occupied_goal_adjusted=False, goal_backtrack_m=0.,
                      final_segment=True, emergency=False,
                      spline=NS(start_time=Stamp(1000+h.now), traj_id=1)))

        h.at(.2, mismatched_terminal)
        h.run()
        self.assert_waiting_without_motion(h)
        self.assertEqual(h.rejection['reason'], 'incorrect final segment target')
        self.assertEqual(h.rejection['planner_local_body'], [.7, 0., 0.])

    def test_fresh_goal_after_plan_rejection_ignores_old_reply(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=2., motion=motion, plans=False, body_x=lambda t: ramp(t,.75,1.4))
                h.at(.1, lambda: h.goal(1., z=-.4))
                h.at(.2, lambda: h.segment(0., .7, True, final=point(.7)))
                h.at(.4, lambda: h.goal(1., z=-.4))  # Same XYZ, fresh stamp.
                h.at(.5, lambda: h.segment(0., 1., True, path=h.outputs['/initial_path'][0][1]))
                h.at(.6, lambda: h.segment(0., 1., True))
                if motion:
                    h.at(.7, lambda: h.segment(0., 1., True))
                h.run()
                self.assertEqual(h.trace['reason'], 'goal reached in XYZ')
                self.assertEqual([s['traj_id'] for s in h.trace['accepted_curves']], [4 if motion else 3])
                self.assertEqual(len(h.trace['rejected_goals']), 1)
                self.assertFalse(any(t < .6 for t, _, _ in h.sdk_call_times))
                self.assertEqual(len(h.outputs['/initial_path']), 3 if motion else 2)

    def test_goal_mismatch_after_takeover_or_tracking_still_aborts(self):
        for motion, tracking in ((True, False), (True, True), (False, True)):
            with self.subTest(motion=motion, tracking=tracking):
                h = Harness(end=1., plans=False, motion=motion)
                h.at(.1, lambda: h.goal(1., z=-.4))
                h.at(.2, lambda: h.segment(0., 1., True))
                if motion and tracking:
                    h.at(.3, lambda: h.segment(0., 1., True))
                h.at(.5, lambda: h.segment(0., .7, True, final=point(.7)))
                h.at(.7, lambda: h.goal(2., z=-.4))
                h.run()
                self.assertEqual(h.shutdown_reason, 'planner changed the requested final goal')
                self.assertIsNone(h.rejection)
                self.assertEqual(len(h.trace['accepted_curves']), int(tracking))
                if motion:
                    self.assertEqual(h.sdk_calls[-2:], [('StopMove', ()), ('SwitchJoystick', (True,))])

    def test_invalid_replacement_before_takeover_discards_pending_plan(self):
        h = Harness(end=1., plans=False)
        h.at(.1, lambda: h.goal(1., z=-.4))
        h.at(.2, lambda: h.goal(.01, z=-.4))
        h.at(.3, lambda: h.segment(0., 1., True))
        h.run()
        self.assert_waiting_without_motion(h)
        self.assertIn('waypoint spacing', h.rejection['reason'])

    def test_emergency_before_takeover_still_ends_executor(self):
        h = Harness(end=1., plans=False)
        h.at(.1, lambda: h.goal(1., z=-.4))
        h.at(.2, lambda: h.segment(0., 1., True, emergency=True))
        h.run()
        self.assertEqual(h.shutdown_reason, 'planner emergency stop')
        self.assertIsNone(h.rejection)
        self.assertFalse(h.sdk_calls)

    def test_missing_successor_cannot_finish_or_coast(self):
        h = Harness(end=2., plans=False)
        h.at(.1, lambda: h.goal(9., z=-.4))
        h.at(.2, lambda: h.segment(0., 3.5, False))
        h.at(.3, lambda: h.segment(0., 3.5, False, duration=.4))
        h.run()
        self.assertIn('expired without a fresh successor', h.shutdown_reason)
        self.assertIn(('StopMove', ()), h.sdk_calls)

    def test_invalid_plan_or_emergency_never_reaches_tracker(self):
        for bad in [lambda: h.segment(0., 3.5, False, emergency=True),
                    lambda: h.segment(0., 3.5, False, final=point(8.)),
                    lambda: h.segment(0., .05, False), lambda: h.segment(.5, 3.5, False),
                    lambda: h.segment(0., 3.5, True)]:
            h = Harness(end=1., plans=False)
            h.at(.1, lambda: h.goal(9., z=-.4))
            h.at(.2, bad)
            h.run()
            self.assertFalse(h.sdk_calls)
            self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])

    def test_no_rearm_on_failed_remote_restoration(self):
        h = Harness(end=2., plans=False)
        h.restore_result = 77
        h.at(.1, lambda: h.goal(1., z=-.4))
        h.at(.2, lambda: h.segment(0., 1., True))
        h.at(.3, lambda: h.segment(0., 1., True))
        h.at(.55, lambda: h.goal(2., z=-.4))
        h.run()
        self.assertIn('unconfirmed',h.shutdown_reason)
        self.assertEqual(h.sdk_calls.count(('SwitchJoystick', (False,))),1)

    def test_stair_replan_logs_start_lag_without_ending_tracking(self):
        # Synthetic offsets from the stair trial, not a replay of the missing curve.
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=.8, plans=False, motion=motion,
                            body_z=lambda t: ramp(t,.32,.48,-.4106))
                h.at(.1, lambda: h.goal(9., z=-.4))
                h.at(.2, lambda: h.segment(0., 3.5, False))
                if motion:
                    h.at(.3, lambda: h.segment(0., 3.5, False))
                h.at(.5, lambda: h.segment(.3026, 5., False))
                h.run()
                self.assertEqual(h.node_name, '/go2_navigation_executor')
                self.assertEqual(len(h.outputs['/scan_navigation/accepted_bspline']), 2)
                first, second = h.trace['accepted_curves']
                self.assertFalse(first['start_error']['rolling'])
                self.assertTrue(second['start_error']['rolling'])
                self.assertTrue(second['start_error']['exceeds_tolerance'])
                self.assertAlmostEqual(second['start_error']['xy_m'], .3026)
                self.assertAlmostEqual(second['start_error']['z_m'], .4106)
                self.assertAlmostEqual(second['spline_stamp'] - second['odometry_stamp'], .05)
                self.assertEqual(sum('start offset:' in line for _, line in h.logs), 1)
                notices = [json.loads(v) for _, v in h.outputs['/scan_navigation/feedback']]
                self.assertEqual(len(notices), 1)
                self.assertEqual(notices[0]['event'], 'start_offset')
                self.assertAlmostEqual(notices[0]['goal_stamp'], 1000.1)
                self.assertEqual(notices[0]['traj_id'], second['traj_id'])
                self.assertAlmostEqual(notices[0]['xy_m'], .3026)
                self.assertAlmostEqual(notices[0]['z_m'], .4106)

    def test_first_curve_after_sdk_switch_is_not_rolling(self):
        h = Harness(end=.8, plans=False)
        h.at(.1, lambda: h.goal(9., z=-.4))
        h.at(.2, lambda: h.segment(0., 3.5, False))
        h.at(.3, lambda: h.segment(.31, 3.5, False))
        h.run()
        self.assertIn('trajectory start mismatch', h.shutdown_reason)
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])

    def test_rolling_replan_accepts_extended_control_point_and_matching_endpoint(self):
        h = Harness(end=.7, plans=False, motion=False)
        h.at(.1, lambda: h.goal(9., z=-.4))
        h.at(.2, lambda: h.segment(0., 4.5, False, duration=9.))

        def replan():
            # The cubic ends at 3.65 m but its last control point is at 4.25 m.
            msg = NS(start_time=Stamp(1000+h.now), traj_id=2, order=3,
                     pos_pts=[point(x=x) for x in (0., 0., 0., 1., 2., 3.05, 3.65, 4.25)],
                     knots=list(range(-3, 9)))
            h.plan(msg, local=point(3.65))

        h.at(.4, replan)
        h.run()
        self.assertEqual([c['local_target'] for c in h.trace['accepted_curves']],
                         [[4.5, 0., 0.], [3.65, 0., 0.]])
        self.assertEqual(len(h.outputs['/scan_navigation/accepted_bspline']), 2)
        self.assertFalse(h.sdk_calls)

    def test_rolling_segment_must_match_its_own_xyz_even_for_flat_arrival(self):
        h = Harness(end=.8, plans=False, motion=False, params_override={'~check_goal_height':False})
        h.at(.1, lambda: h.goal(9., z=-.4))
        def mismatched():
            h.segment(0.,3.5,False)
            # Same request, fresh curve, but the local target is on a different level.
            msg = NS(start_time=Stamp(1000+h.now),traj_id=2,order=3,
                     pos_pts=[point(x=x) for x in (0.,0.,0.,2.,3.5,3.5,3.5)],
                     knots=list(range(-3,8)))
            h.plan(msg,local=point(3.5,0.,.3))
        h.at(.2,mismatched)
        h.run()
        self.assertIn('trajectory endpoint mismatch',h.shutdown_reason)
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])

    def test_emergency_is_latched_even_if_new_spline_arrives_in_same_tick(self):
        h = Harness(end=1.,plans=False)
        h.at(.1, lambda: h.goal(9., z=-.4))
        h.at(.2, lambda: h.segment(0.,3.5,False))
        h.at(.3, lambda: h.segment(0.,3.5,False))
        h.at(.5, lambda: h.segment(0.,3.5,False,emergency=True))
        h.at(.5, lambda: h.segment(0.,3.5,False))
        h.run()
        self.assertEqual(h.shutdown_reason,'planner emergency stop')
        self.assertEqual(len(h.outputs['/scan_navigation/accepted_bspline']),1)
        self.assertIn(('SwitchJoystick',(True,)),h.sdk_calls)

    def test_latched_goal_does_not_restart_after_success(self):
        h = Harness(end=2.,plans=False,motion=False,body_x=lambda t: ramp(t,.24,.76)-ramp(t,1.2,1.7))
        h.at(.1,lambda:h.goal(1.,z=-.4))
        h.at(.2,lambda:h.segment(0.,1.,True))
        h.at(1.4,lambda:h.goal(1.,stamp_age=1.3,z=-.4))
        h.run()
        self.assertEqual(len(h.outputs['/initial_path']),1)
        self.assertEqual(h.trace['reason'],'goal reached in XYZ')

    def test_stop_when_waiting_after_first_success_never_starts_second(self):
        h = Harness(end=2.,plans=False,body_x=lambda t: ramp(t,.32,.85))
        h.at(.1,lambda:h.goal(1.,z=-.4))
        h.at(.2,lambda:h.segment(0.,1.,True))
        h.at(.3,lambda:h.segment(0.,1.,True))
        h.at(1.2,lambda:h.services['/scan_navigation/stop'](None))
        h.at(1.2,lambda:h.goal(2.,z=-.4))
        h.run()
        self.assertEqual(h.sdk_calls.count(('SwitchJoystick',(False,))),1)
        self.assertEqual(h.trace['reason'],'goal reached in XYZ')

    def test_arrival_settles_with_independent_xy_and_z_residuals(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=2., motion=motion,
                            curve_points=[point(x=x) for x in (-1., 0., 1., 2.)],
                            body_x=lambda t: ramp(t,.25,1.,.75),
                            body_z=lambda t: -.04 if t < 1. else -.22)
                h.at(.1, lambda: h.goal(z=-.4))
                h.run()
                self.assertEqual(h.trace['reason'], 'goal reached in XYZ')
                self.assertGreaterEqual(h.trace['last_goal_error']['settled_for_s'], .4)
                for key in ('arrival_check', 'trajectory_start_check'):
                    self.assertEqual(h.trace[key]['xy_tolerance_m'], .30)
                    self.assertEqual(h.trace[key]['z_tolerance_m'], .30)
                self.assertEqual(h.trace['plan_target_check'],
                                 dict(xy_tolerance_m=.15, z_tolerance_m=.08))

    def test_flat_arrival_settles_after_curve_end_despite_z_variation(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=2., motion=motion, params_override={'~check_goal_height': False},
                            curve_points=[point(x=x) for x in (-1., 0., 1., 2.)],
                            body_x=lambda t: ramp(t,.25,1.,.96),
                            body_z=lambda t: -.04 if t < 1.1 else -.31)
                h.at(.1, lambda: h.goal(z=-.4))
                h.run()
                self.assertEqual(h.trace['reason'], 'goal reached in XY (height check disabled)')
                self.assertGreaterEqual(h.now, h.end)
                self.assertFalse(h.trace['check_goal_height'])
                self.assertGreaterEqual(h.trace['last_goal_error']['settled_for_s'], .4)
                self.assertGreater(h.trace['last_goal_error']['z_m'], .30)
                self.assertIsNone(h.trace['arrival_check']['z_tolerance_m'])
                self.assertTrue(all(not any(sample['cmd']) for sample in h.trace['samples']
                                    if sample['odom'][0] == .96))
                # XY arrival does not rewrite the XYZ reference goal or bypass spline validation.
                self.assertEqual(h.trace['goal']['target_body'], [1., 0., 0.])

    def test_default_xyz_miss_reports_failure_and_returns_to_waiting(self):
        h = Harness(end=2., curve_points=[point(x=x) for x in (-1., 0., 1., 2.)],
                    body_x=lambda t: ramp(t,.25,1.,.742),
                    body_z=lambda t: -.04 if t < 1.1 else -.363)
        h.at(.1, lambda: h.goal(z=-.4))
        h.run()
        self.assertIn('trajectory expired before XYZ arrival', h.trace['reason'])
        self.assertEqual(h.trace['arrival_result'], 'not_reached')
        self.assertTrue(h.trace['release_confirmed'])
        self.assertEqual([v for t,v in h.outputs['/scan_navigation/status'] if t<h.end][-2:],
                         ['releasing','waiting'])
        notice = json.loads(h.outputs['/scan_navigation/feedback'][-1][1])
        self.assertEqual(notice['result'], 'not_reached')
        self.assertTrue(notice['release_confirmed'])
        self.assertAlmostEqual(notice['xy_m'], .258)
        self.assertAlmostEqual(notice['z_m'], .363)
        self.assertEqual(h.sdk_calls[-2:], [('StopMove', ()), ('SwitchJoystick', (True,))])
        self.assertTrue(h.trace['check_goal_height'])
        self.assertGreater(h.trace['last_goal_error']['z_m'], .30)
        self.assertFalse(h.trace['last_goal_error']['within_tolerance'])

    def test_flat_arrival_does_not_accept_a_distant_xy_goal(self):
        h = Harness(end=2., params_override={'~check_goal_height': False},
                    curve_points=[point(x=x) for x in (-1., 0., 1., 2.)])
        h.at(.1, lambda: h.goal(z=-.4))
        h.run()
        self.assertIn('trajectory expired before XY arrival', h.trace['reason'])
        self.assertEqual(h.trace['arrival_result'], 'not_reached')
        self.assertEqual([v for t,v in h.outputs['/scan_navigation/status'] if t<h.end].count('waiting'),2)
        self.assertAlmostEqual(h.trace['last_goal_error']['xy_m'], 1.)

    def test_missed_goal_discards_queued_requests_then_accepts_fresh_task(self):
        for motion in (False, True):
            with self.subTest(motion=motion):
                h = Harness(end=3., plans=False, motion=motion,
                            body_x=lambda t: ramp(t,1.65,2.5,2.))
                h.at(.1, lambda: h.goal(1., z=-.4))
                if motion:
                    h.at(.2, lambda: h.segment(0.,1.,True))
                h.at(.3, lambda: h.segment(0.,1.,True,duration=.5))
                # A different goal received during release must not move the robot.
                h.on_restore = lambda: h.goal(3., z=-.4) if h.now < 1. else None
                h.at(1., lambda: h.goal(1., stamp_age=.9, z=-.4))
                h.at(1.1, lambda: h.goal(3., stamp_age=.4, z=-.4))
                h.at(1.4, lambda: h.goal(2., z=-.4))
                if motion:
                    h.at(1.5, lambda: h.segment(0.,2.,True))
                h.at(1.6, lambda: h.segment(0.,2.,True))
                h.run()
                self.assertEqual([r['arrival_result'] for r in h.trials], ['not_reached','reached'])
                self.assertEqual([r['goal']['target_body'][0] for r in h.trials], [1.,2.])
                self.assertEqual([json.loads(v)['result'] for _,v in h.outputs['/scan_navigation/feedback']],
                                 ['not_reached','reached'])
                self.assertEqual(len(h.outputs['/initial_path']), 4 if motion else 2)
                self.assertFalse(any(.85 < t < 1.4 for t,_,_ in h.sdk_call_times))
                if not motion:
                    self.assertFalse(h.sdk_calls)
                    self.assertIsNone(h.trials[0]['release_confirmed'])

    def test_missed_goal_cannot_rearm_without_stop_and_restore_acknowledgements(self):
        for fault in ('stop_result', 'restore_result'):
            with self.subTest(fault=fault):
                h = Harness(end=2., plans=False)
                setattr(h, fault, 77)
                h.at(.1, lambda: h.goal(1., z=-.4))
                h.at(.2, lambda: h.segment(0.,1.,True))
                h.at(.3, lambda: h.segment(0.,1.,True,duration=.5))
                h.at(1.2, lambda: h.goal(2., z=-.4))
                h.run()
                self.assertIn('unconfirmed',h.shutdown_reason)
                self.assertFalse(h.trace['release_confirmed'])
                self.assertFalse(json.loads(h.outputs['/scan_navigation/feedback'][-1][1])['release_confirmed'])
                self.assertEqual([v for _,v in h.outputs['/scan_navigation/status']].count('waiting'),1)
                self.assertEqual(h.sdk_calls.count(('SwitchJoystick',(False,))),1)

    def test_flat_arrival_keeps_spline_start_height_check(self):
        h = Harness(end=2., params_override={'~check_goal_height': False},
                    curve_points=[point(x=x, z=.31*(1.-x)) for x in (-1., 0., 1., 2.)])
        h.at(.1, lambda: h.goal(z=-.4))
        h.run()
        self.assertIn('trajectory start mismatch', h.shutdown_reason)
        self.assertIn('Z=0.3100m', h.shutdown_reason)
        self.assertFalse(h.outputs['/scan_navigation/accepted_bspline'])
        self.assertFalse(h.sdk_calls)

    def test_flat_arrival_keeps_xyz_spline_endpoint_validation(self):
        # The default synthetic spline ends at body Z=.4, but this goal requests Z=0.
        h = Harness(end=2., params_override={'~check_goal_height': False})
        h.at(.1, lambda: h.goal(z=-.4))
        h.run()
        self.assertIn('trajectory endpoint mismatch', h.shutdown_reason)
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
        for kwargs in ({'x': .01}, {'frame': 'map'}, {'stamp_age': 3.}):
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
                        h.plan(NS(start_time=Stamp(1000+h.now), traj_id=2, order=3,
                               pos_pts=[point(x=x, z=3.) for x in (-1., 0., 1., 2.)], knots=list(range(-3, 5))))
                    else:
                        h.plan(NS(start_time=Stamp(999.), traj_id=2, order=3,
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
        self.assertEqual(h.trials[0]['reason'], 'superseded by a newer goal')
        self.assertEqual(h.outputs['/initial_path'][-1][1].poses[-1].pose.position.x, .7)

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
        self.assertIn('executor heartbeat gap', h.shutdown_reason)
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
        self.assertIn('executor heartbeat gap', h.shutdown_reason)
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
        self.assertEqual(h.trace['range_limits'], dict(max_goal_xy=0., max_goal_distance=0.,
                                                      max_trial_displacement=0.))
        self.assertEqual(h.trace['goal']['target_body'], [3., 0., .4])

    def test_detour_beyond_old_radius_then_back_to_requested_goal(self):
        # A single target 4.225 m away, SCAN routes to 7 m before returning.
        # Keep the test independent of the planner's own choice of detour.
        for motion in (True, False):
            pos = lambda t: ramp(t,.4,7.4,7.) - ramp(t,7.4,10.4,2.775)
            h = Harness(end=11., plans=False, motion=motion, body_x=pos,
                        sdk_position=lambda t: [pos(t), 0., 0.])
            h.at(.1, lambda: h.goal(4.225, z=-.4))
            if motion:
                h.at(.2, lambda: h.segment(0., 3.5, False, duration=4.))
            h.at(.4, lambda: h.segment(0., 3.5, False, duration=4.))
            h.at(3.4, lambda: h.segment(3., 6.5, False, duration=4.))
            h.at(6.4, lambda: h.segment(6., 7., False))
            h.at(7.4, lambda: h.segment(7., 4.225, True, duration=4.))
            h.run()
            self.assertEqual(h.trace['reason'], 'goal reached in XYZ')
            self.assertIsNone(h.trace['displacement_limit'])
            self.assertGreater(max(s['tracking']['radius_m'] for s in h.trace['samples']), 6.9)
            self.assertGreater(h.trace['last_tracking']['progress_m'], 9.)

    def test_explicit_displacement_override_is_used(self):
        h = Harness(params_override={'~max_trial_displacement': 2.},
                    sdk_position=lambda t: [2.01 if t > .5 else 0.,0.,0.])
        h.at(.1, h.goal)
        h.run()
        self.assertIn('mission displacement exceeds 2.000 m', h.shutdown_reason)
        self.assertIn(('StopMove', ()), h.sdk_calls)

    def test_off_path_releases_and_only_rearms_on_confirmed_stop(self):
        for restore in (0, 1):
            h = Harness(end=2., curve_duration=4., body_x=lambda t: -ramp(t,.3,1.2,.9))
            h.restore_result = restore
            h.on_restore = lambda: h.goal(3., z=-.4)
            h.at(.1, h.goal)
            h.run()
            self.assertEqual(h.trace['tracking_failure'], 'off_path')
            self.assertGreaterEqual(h.trace['last_tracking']['off_path_s'], .5)
            self.assertEqual(h.sdk_calls.count(('SwitchJoystick', (False,))), 1)
            self.assertIn(('StopMove', ()), h.sdk_calls)
            feedback = json.loads(h.outputs['/scan_navigation/feedback'][-1][1])
            self.assertEqual(feedback['kind'], 'off_path')
            self.assertEqual(feedback['release_confirmed'], not restore)
            self.assertEqual(feedback['recoverable'], not restore)
            states = [s for _,s in h.outputs['/scan_navigation/status']]
            self.assertEqual(states[states.index('releasing')+1], 'stopped' if restore else 'waiting')

    def test_rolling_replan_does_not_hide_sustained_error(self):
        h = Harness(end=1.8, plans=False, body_x=lambda t: -ramp(t,.3,1.2,.9))
        h.at(.1, lambda: h.goal(8., z=-.4))
        for t in (.2,.3,.8,1.,1.1,1.2,1.3):
            h.at(t, lambda: h.segment(0., 3., False))
        h.run()
        self.assertEqual(h.trace['tracking_failure'], 'off_path')
        self.assertGreater(len(h.trace['accepted_curves']), 3)

    def test_oscillation_does_not_count_as_progress_across_replans(self):
        import math
        h = Harness(end=14., plans=False, body_x=lambda t: .04*math.sin(t*5.))
        h.at(.1, lambda: h.goal(9., z=-.4))
        for t in (.2,.3,2.,4.,6.,8.,10.,12.):
            h.at(t, lambda: h.segment(0., 3.5, False))
        h.run()
        self.assertEqual(h.trace['tracking_failure'], 'no_progress')
        self.assertGreaterEqual(h.trace['last_tracking']['no_progress_s'], 12.)
        self.assertTrue(h.trace['release_confirmed'])
        self.assertTrue(json.loads(h.outputs['/scan_navigation/feedback'][-1][1])['recoverable'])

    def test_zero_or_stationary_four_seconds_then_normal_progress(self):
        for zero in (False, True):
            h = Harness(end=11., curve_duration=15., body_x=lambda t: ramp(t,8.,9.,1.),
                        body_z=lambda t: ramp(t,8.,9.,.4))
            emit = h.emit
            def output(topic, msg, caller='/scan_planner_node'):
                if topic == '/scan_navigation/cmd_vel' and zero and h.now < 8.:
                    msg.linear.x = 0.
                emit(topic, msg, caller)
            h.emit = output
            h.at(.1, h.goal)
            h.run()
            self.assertEqual(h.trace['arrival_result'], 'reached')
            self.assertGreater(max(s['tracking']['no_progress_s'] for s in h.trace['samples']),7.)

    def test_stuck_alignment_warns_releases_and_accepts_a_new_goal(self):
        h = Harness(end=16., curve_duration=3., body_x=lambda t: ramp(t,14.,15.,1.),
                    body_z=lambda t: ramp(t,14.,15.,.4))
        emit = h.emit
        def output(topic, msg, caller='/scan_planner_node'):
            if topic == '/scan_navigation/controller_frozen' and h.now < 13.:
                msg.data = True
            if topic == '/scan_navigation/cmd_vel' and h.now < 13.:
                msg.linear.x, msg.angular.z = 0., .3
            emit(topic, msg, caller)
        h.emit = output
        h.at(.1, h.goal)
        h.at(13.5, h.goal)
        h.run()
        self.assertEqual(len(h.trials),2)
        self.assertIn('no heading progress',h.trials[0]['reason'])
        self.assertEqual(h.trials[0]['tracking_failure'],'no_progress')
        self.assertTrue(h.trials[0]['release_confirmed'])
        self.assertEqual(h.trials[1]['arrival_result'],'reached')
        self.assertEqual(h.sdk_calls.count(('SwitchJoystick', (False,))),2)

    def test_world_box_rejects_waypoint_and_candidate_before_switch(self):
        for mode in ('waypoint', 'curve'):
            h = Harness(end=.9, params_override={'~trial_bounds_xy':'-1,2,-.1,.1'},
                        curve_points=[point(x=x, y=y) for x,y in zip((-1.,0.,1.,2.),(-5.,1.,1.,-5.))])
            if mode == 'curve':
                h.at(.1, lambda: h.goal(1., z=-.4))
            else:
                h.at(.1, lambda: h.waypoints([(1.,.2,-.4),(1.,0.,-.4)]))
            h.run()
            self.assert_waiting_without_motion(h)
            self.assertIn('outside trial_bounds_xy', h.rejection['reason'])

    def test_measured_world_boundary_stops_even_when_sdk_origin_differs(self):
        h = Harness(end=1., params_override={'~trial_bounds_xy':'-.2,2,-1,1'},
                    sdk_position=lambda t:[100.,-50.,.4], body_x=lambda t:-ramp(t,.3,.7,.3))
        h.at(.1, h.goal)
        h.run()
        self.assertEqual(h.trace['tracking_failure'], 'bounds')
        self.assertIn('measured body', h.shutdown_reason)
        self.assertIn(('StopMove', ()), h.sdk_calls)

    def test_lio_jump_cannot_trigger_arrival_or_automatic_rearm(self):
        h = Harness(body_x=lambda t: float(t >= .5))
        h.at(.1, h.goal)
        h.run()
        self.assertEqual(h.trace['tracking_failure'], 'odom_jump')
        self.assertEqual(h.trace['last_tracking']['step_m'], 1.)
        self.assertIsNone(h.trace['arrival_result'])
        self.assertTrue(h.trace['release_confirmed'])
        self.assertIn('odometry jump', h.shutdown_reason)
        self.assertFalse(any(method=='Move' and any(args) for t,method,args in h.sdk_call_times if t >= .5))

    def test_bad_monitor_configuration_fails_before_control(self):
        for key, val in [('trial_bounds_xy','0,1,2'), ('trial_bounds_xy','0,1,2,1'),
                         ('trial_bounds_xy','0,nan,1,2'), ('track_error_hold_s', 0.),
                         ('progress_min_m', -1.), ('progress_min_yaw_rad', 4.),
                         ('odom_jump_margin_m', float('inf'))]:
            h = Harness(params_override={'~'+key:val})
            with self.assertRaisesRegex(ValueError, key):
                h.run()
            self.assertIsNone(h.sdk_cache)

    def test_goal_distance_override_is_used(self):
        h = Harness(params_override={'~max_goal_xy': 2.})
        h.at(.1, lambda: h.goal(x=3.))
        h.run()
        self.assert_waiting_without_motion(h)
        self.assertIn('horizontal goal outside 0.15–2 m', h.rejection['reason'])

    def test_invalid_range_limits_fail_before_sdk_connection(self):
        for params in ({'~max_goal_xy': float('nan')}, {'~max_goal_xy': .1},
                       {'~max_goal_distance': -1.}, {'~max_trial_displacement': float('inf')},
                       {'~max_goal_xy': 3., '~max_goal_distance': 2.5},
                       {'~max_goal_distance': 3.5, '~max_trial_displacement': 3.5}):
            with self.subTest(params=params):
                h = Harness(params_override=params)
                with self.assertRaisesRegex(ValueError, 'range limits must be finite'):
                    h.run()
                self.assertIsNone(h.sdk_cache)


if __name__ == '__main__':
    unittest.main()
