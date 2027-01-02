#!/usr/bin/env python3
"""Pure executor checks; importing the executor never connects to or moves the robot."""
import importlib.util
from pathlib import Path
import math
from types import SimpleNamespace
from xml.etree import ElementTree
import unittest

spec=importlib.util.spec_from_file_location("executor",str(Path(__file__).resolve().parents[1]/"src/planner/plan_manage/scripts/go2_navigation_executor.py"))
executor=importlib.util.module_from_spec(spec);spec.loader.exec_module(executor)
from tracking_monitor import DEFAULTS, Track, TrackingMonitor, TrackingViolation, settings

class ExecutorTests(unittest.TestCase):
    def test_monitor_launch_defaults_match_runtime(self):
        root = Path(__file__).resolve().parents[1]
        launch = ElementTree.parse(root / 'tools/go2_navigation.launch')
        node = launch.find("node[@name='go2_navigation_executor']")
        for key, expected in dict(DEFAULTS, trial_bounds_xy='off').items():
            default = launch.find("arg[@name='%s']" % key).get('default')
            self.assertEqual(default if key == 'trial_bounds_xy' else float(default), expected)
            self.assertEqual(node.find("param[@name='%s']" % key).get('value'), '$(arg %s)' % key)

    def test_curved_detour_tracks_spline_not_goal_chord(self):
        # Leave the straight start-goal line by 2 m. Six knot samples per
        # span must track both curved corners without treating them as stalls.
        pts = [(0.,0.,0.)]*3 + [(0.,2.,0.), (2.,2.,0.), (4.,2.,0.)] + [(4.,0.,0.)]*3
        knots = list(range(-3,len(pts)+1))
        samples = executor.sample_spline(pts,knots,3,count=201)['samples']
        watch = self.monitor()
        watch.accept(.1,2,Track(pts,knots,3))
        for i,p in enumerate(samples):
            t = (i+1)*.1
            watch.observe(t,t,p,0.,p,False)
            self.assertLess(watch.latest['error_xy_m'],.015)
        self.assertGreater(watch.latest['progress_m'],6.)

    def test_bounds_check_real_curve_between_samples_not_control_points(self):
        # y(t)=1-(t-.25)^2. Its maximum occurs between the six subintervals.
        points = [(x, 1-(x-.25)**2+1/3, 0.) for x in (-1.,0.,1.,2.)]
        knots = list(range(-3,5))
        with self.assertRaisesRegex(TrackingViolation, 'planned body curve'):
            Track(points, knots, 3, (0.,1.,0.,.999))
        curve = Track(points, knots, 3, (0.,1.,0.,1.))
        self.assertAlmostEqual(curve.project((0.,1-.25**2,50.))[0], 0.)

    def monitor(self):
        watch = TrackingMonitor(settings(lambda _,d:d), (1.,1.), None, True)
        watch.accept(0., 1, Track([(x,0.,0.) for x in (-1.,0.,1.,2.)],list(range(-3,5)),3))
        return watch

    def test_projection_uses_acquisition_time_and_ignores_repeated_frames(self):
        watch = self.monitor()
        watch.observe(.1,0.,(0.,0.,0.),0.,(10.,0.,0.), False)
        watch.accept(.3, 2, Track([(x,1.,0.) for x in (-1.,0.,1.,2.)],list(range(-3,5)),3))
        watch.observe(.4,.2,(.2,0.,0.),0.,(10.,0.,0.),False)
        self.assertEqual(watch.latest['traj_id'],1)
        watch.observe(.5,.3,(.2,0.,0.),0.,(10.,0.,0.),False)
        self.assertEqual(watch.latest['traj_id'],2)
        watch.observe(.6,.3,(.2,0.,0.),0.,(10.,0.,0.),False)
        self.assertAlmostEqual(watch.latest['progress_m'],.2)
        self.assertEqual(watch.latest['off_path_s'],0.)
        watch.accept(.65, 3, Track([(x,0.,0.) for x in (-1.,0.,1.,2.)],list(range(-3,5)),3))
        watch.observe(.8,.7,(.2,0.,0.),0.,(10.,0.,0.),False)
        self.assertEqual(watch.latest['off_path_s'],0.)

    def test_rotation_pause_yaw_wrap_and_source_time_jump(self):
        watch = self.monitor()
        p = (0.,0.,0.)
        for i in range(80):
            watch.observe(i*.1,i*.1,p,3.13 if i%2 else -3.13,p,True)
        self.assertEqual(watch.latest['no_progress_s'],0.)
        with self.assertRaisesRegex(TrackingViolation,'odometry jump'):
            watch.observe(8.,8.,p,0.,p,False)
        for stamp in (.8, 1.):
            watch = self.monitor()
            watch.observe(1.,1.,p,0.,p,False)
            with self.assertRaisesRegex(TrackingViolation,'timestamp'):
                watch.observe(1.1,stamp,(.1,0.,0.),0.,p,False)

    def test_executor_name_matches_launch_and_planner_publisher_filter(self):
        root = Path(__file__).resolve().parents[1]
        node = ElementTree.parse(root / 'tools/go2_navigation.launch').find(
            "node[@name='go2_navigation_executor']")
        self.assertEqual(node.get('type'), Path(executor.__file__).name)
        fsm = (root / 'src/planner/plan_manage/src/scan_replan_fsm.cpp').read_text()
        self.assertIn('event.getPublisherName() == "/' + node.get('name') + '"', fsm)

    def test_rolling_offset_does_not_override_endpoint_or_finite_checks(self):
        spline = SimpleNamespace(order=3, knots=list(range(-3, 5)),
                                 pos_pts=[SimpleNamespace(x=x, y=0., z=0.) for x in (-1., 0., 1., 2.)])
        for body in ([.30, 0., 0.], [0., 0., -.30]):
            with self.subTest(body=body):
                _, offset = executor.validate_spline(spline, body, {'target_body': [1.,0.,0.]}, rolling=True)
                self.assertTrue(offset['exceeds_tolerance'])
                with self.assertRaisesRegex(ValueError, 'trajectory endpoint mismatch'):
                    executor.validate_spline(spline, body, {'target_body': [1.,0.,.09]}, rolling=True)
        with self.assertRaisesRegex(ValueError, 'finite'):
            executor.validate_spline(spline, [0.,0.,math.nan], {'target_body': [1.,0.,0.]}, rolling=True)

    def test_flat_arrival_ignores_z_but_not_xy_or_invalid_pose(self):
        # Recorded near-goal pose: XY passed, but the Z residual was 9.26 cm.
        body = [.967530, .484415, -.092591]
        target = [1., .5, 0.]
        self.assertTrue(executor.at_goal(body, target, check_height=False))
        self.assertTrue(executor.at_goal(body, target))
        self.assertTrue(executor.at_goal([1., .5, -.31], target, check_height=False))
        self.assertFalse(executor.at_goal([.69, .5, 0.], target, check_height=False))
        self.assertFalse(executor.at_goal([1., .5, math.nan], target, check_height=False))

    def test_arrival_uses_horizontal_norm_and_independent_height(self):
        target = [0., 0., 0.]
        self.assertTrue(executor.at_goal([.2, -.2, -.29], target))
        for body in ([.22, .22, 0.], [.30, 0., 0.], [0., 0., -.30]):
            self.assertFalse(executor.at_goal(body, target))

    def test_xyz_arrival_requires_the_requested_height(self):
        self.assertFalse(executor.at_goal([1., .5, 0.], [1., .5, 1.]))
        self.assertTrue(executor.at_goal([1., .5, .95], [1., .5, 1.]))

    def test_retry_identity_uses_frame_and_xyz(self):
        def goal(stamp, x=1., frame='world'):
            return SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id=frame),
                                   pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0., z=.2)))
        self.assertTrue(executor.same_goal(goal(1), goal(2)))
        self.assertFalse(executor.same_goal(goal(1), goal(2, x=1.1)))
        self.assertFalse(executor.same_goal(goal(1), goal(2, frame='map')))

    def test_goal_header_is_validated_against_receipt_clock(self):
        def received(stamp, frame='world'):
            msg = SimpleNamespace(header=SimpleNamespace(
                stamp=SimpleNamespace(to_sec=lambda: stamp), frame_id=frame))
            return executor.goal_receipt(msg, 200., 20.)
        for stamp in (198., 199.95, 200.):
            receipt = received(stamp)
            self.assertIsNone(receipt[2]['error'])
            self.assertEqual(receipt[1], 20.)
            self.assertEqual(receipt[2]['stamp'], stamp)
            self.assertEqual(receipt[2]['received_ros'], 200.)
        for stamp in (197.9, 201., 0., math.nan):
            self.assertIsNotNone(received(stamp)[2]['error'])
        self.assertIn('frame must be world', received(200., 'map')[2]['error'])

    def test_motion_default_and_tracker_isolation(self):
        launch = ElementTree.parse(Path(__file__).resolve().parents[1] / 'tools/go2_navigation.launch')
        self.assertEqual(launch.find("arg[@name='enable_motion']").get('default'), 'true')
        self.assertEqual(launch.find("arg[@name='check_goal_height']").get('default'), 'true')
        self.assertEqual(launch.find("node[@name='go2_navigation_executor']/param[@name='check_goal_height']").get('value'),
                         '$(arg check_goal_height)')
        self.assertEqual(launch.find("arg[@name='goal_wait_timeout']").get('default'), '30.0')
        for name, default in (('odom_max_age', '1.0'), ('cloud_max_age', '1.0'), ('odom_warn_age', '0.35'),
                              ('max_goal_xy', '0.0'), ('max_goal_distance', '0.0'),
                              ('max_trial_displacement', '0.0')):
            self.assertEqual(launch.find("arg[@name='%s']" % name).get('default'), default)
            self.assertEqual(launch.find("node[@name='go2_navigation_executor']/param[@name='%s']" % name).get('value'),
                             '$(arg %s)' % name)
        self.assertEqual(launch.find("include/arg[@name='navi_mode']").get('value'), '3')
        controller = launch.find("node[@name='closed_loop_controller']")
        self.assertEqual(controller.find("remap[@from='planning/bspline']").get('to'),
                         '/scan_navigation/accepted_bspline')
        self.assertEqual(controller.find("remap[@from='planning/go2_execution_frozen']").get('to'),
                         '/scan_navigation/controller_frozen')
        self.assertEqual(controller.find("param[@name='require_enable']").get('value'), 'true')
        self.assertEqual(launch.find("node[@name='go2_navigation_executor']").get('required'),
                         '$(arg enable_motion)')
        self.assertNotEqual(launch.find("node[@name='go2_navigation_executor']").get('respawn'), 'true')
        self.assertEqual(launch.find("node[@name='go2_navigation_executor']/param[@name='goal_wait_timeout']").get('value'),
                         '$(arg goal_wait_timeout)')

    def test_trial_keeps_horizontal_bound_and_checks_real_height(self):
        up = executor.trial_reference([0, 0, .4], [1.8, 0, .5], .4, 3.5)
        self.assertEqual(up['ground_endpoints'], [[0., 0., 0.], [1.8, 0., .5]])
        for z in (.71, 1.1):
            self.assertTrue(executor.at_goal([1.8, 0, z], up['target_body']))
        for z in (.59, 1.21):
            self.assertFalse(executor.at_goal([1.8, 0, z], up['target_body']))
        self.assertTrue(executor.at_goal([1.79, 0, .91], up['target_body']))
        down = executor.trial_reference([0, 0, .9], [1., 0, -.2], .4, 3.5)
        self.assertAlmostEqual(down['target_body'][2], .2)
        self.assertFalse(executor.at_goal([1., 0, .9], down['target_body']))
        for xy, horizon in ((0., 3.5), (.149, 3.5), (1., 0.), (1., math.nan)):
            with self.assertRaises(ValueError):
                executor.trial_reference([0, 0, .4], [xy, 0, .5], .4, horizon)

    def test_mission_distance_is_independent_of_planner_horizon(self):
        for x in (2.01, 3., 12., 12.01, 30., 100.):
            up = executor.trial_reference([10., -2., .4], [10.+x, -2., 1.7], .4, 3.5)
            self.assertAlmostEqual(up['target_body'][2], 2.1)
            self.assertAlmostEqual(up['distance_m'], math.hypot(x, 1.7))
            self.assertEqual(up['horizon_m'], 3.5)
        self.assertEqual(executor.trial_reference([0,0,.4], [9.,0,0], .4, 3.5)['distance_m'], 9.)

    def test_explicit_caps_still_apply_to_the_whole_route(self):
        with self.assertRaisesRegex(ValueError, 'Goal distance'):
            executor.trial_reference([0, 0, .4], [12., 0, 1.], .4, 3.5, max_goal_distance=12.)
        with self.assertRaisesRegex(ValueError, 'horizontal goal'):
            executor.trial_reference([0,0,0], [3.,0,0], .4, 3.5, max_goal_xy=2.)
        with self.assertRaisesRegex(ValueError, 'route exceeds 3D'):
            executor.trial_reference([0,0,.4], [1.,0,0], .4, 3.5, max_goal_distance=12., via=[(7.,0,0)])

    def test_nonfinite_length_is_rejected_without_fixed_caps(self):
        with self.assertRaises(ValueError):
            executor.trial_reference([0,0,.4], [0.,0,0], .4, 3.5, via=[(1e308,0,0)])

    def test_interior_control_points_must_be_finite_without_a_radius_cutoff(self):
        request = executor.trial_reference([0,0,0], [3.,0,0.6], .4, 3.5)
        points = [SimpleNamespace(x=x, y=0., z=x/3) for x in (0.,0.,0.,1.,2.,3.,3.,3.)]
        spline = SimpleNamespace(pos_pts=points, knots=list(range(-3,9)), order=3)
        self.assertEqual(executor.validate_spline(spline, [0,0,0], request)[0], 5.)
        spline.pos_pts[4].x = 4.35
        self.assertEqual(executor.validate_spline(spline, [0,0,0], request)[0], 5.)
        for x in (math.inf, -math.inf, math.nan):
            spline.pos_pts[4].x = x
            with self.subTest(x=x), self.assertRaisesRegex(ValueError, 'finite'):
                executor.validate_spline(spline, [0,0,0], request)

    def test_extended_end_control_point_must_still_match_curve_endpoint(self):
        request = executor.trial_reference([0,0,0], [3.975,0.,-.4], .4, 3.5)
        points = [SimpleNamespace(x=x, y=0., z=0.) for x in (0.,0.,0.,1.,2.,3.61,3.975,4.34)]
        spline = SimpleNamespace(pos_pts=points, knots=list(range(-3,9)), order=3)
        self.assertEqual(executor.validate_spline(spline, [0,0,0], request)[0], 5.)
        spline.pos_pts[-2].x += .3
        with self.assertRaisesRegex(ValueError, 'trajectory endpoint mismatch'):
            executor.validate_spline(spline, [0,0,0], request)

    def test_uniform_spline_must_match_current_body_and_xyz_goal(self):
        points = [SimpleNamespace(x=i, y=0., z=.5*i) for i in (-1., 0., 1., 2.)]
        spline = SimpleNamespace(pos_pts=points, knots=list(range(-3, 5)), order=3)
        request = executor.trial_reference([0,0,0], [1.,0.,.1], .4, 3.5)
        self.assertEqual(executor.validate_spline(spline, [0,0,0], request)[0], 1.)
        for body in ([.2, -.2, .29], [.07565, .06013, .22302]):
            self.assertEqual(executor.validate_spline(spline, body, request)[0], 1.)
        for body in ([.31, 0., 0.], [.22, .22, 0.], [0., 0., -.31]):
            with self.assertRaisesRegex(ValueError, 'trajectory start mismatch: XY=.*Z='):
                executor.validate_spline(spline, body, request)
        for target in ([1., 0., .59], [1.2, 0., .5]):
            with self.assertRaisesRegex(ValueError, 'trajectory endpoint mismatch: XY=.*Z='):
                executor.validate_spline(spline, [0,0,0], dict(request, target_body=target))
        spline.knots[1] = spline.knots[0]
        with self.assertRaisesRegex(ValueError, 'knots'):
            executor.validate_spline(spline, [0,0,0], request)

    def test_planner_target_tolerance_is_independent_of_body_drift(self):
        request = dict(target_body=[1., 0., 0.], horizon_m=3.5)
        for x, z in ((1.2, 0.), (1., .09)):
            bad = SimpleNamespace(x=x, y=0., z=z)
            good = SimpleNamespace(x=1., y=0., z=0.)
            for final, local in ((bad, good), (good, bad)):
                plan = SimpleNamespace(emergency=False, final_segment=True,
                                       requested_target=good, occupied_goal_adjusted=False, goal_backtrack_m=0.,
                                       final_target=final, local_target=local)
                with self.assertRaises(executor.GoalMismatch):
                    executor.validate_plan(plan, [0., 0., 0.], request)

    def test_occupied_goal_backtrack_uses_3d_path_distance_and_original_request(self):
        request = dict(target_body=[3., -2., 0.])
        raw = SimpleNamespace(x=3., y=-2., z=0.)
        final = SimpleNamespace(x=2.75, y=-1.82, z=-.00348)
        plan = SimpleNamespace(requested_target=raw, final_target=final, occupied_goal_adjusted=True,
                               goal_backtrack_m=.31)
        self.assertEqual(executor.plan_destination(plan, request), [2.75, -1.82, -.00348])
        # Even if the two endpoints are close, the discarded path may exceed the budget.
        for value in (.500001, 0., .1, -1., math.nan, math.inf):
            plan.goal_backtrack_m = value
            with self.assertRaises(executor.GoalMismatch):
                executor.plan_destination(plan, request)
        plan.goal_backtrack_m = .50
        plan.final_target = SimpleNamespace(x=2.7, y=-2., z=-.4)
        self.assertEqual(executor.plan_destination(plan, request), [2.7, -2., -.4])
        plan.final_target.z = -.41
        with self.assertRaises(executor.GoalMismatch):
            executor.plan_destination(plan, request)
        plan.final_target = final
        plan.occupied_goal_adjusted = False
        with self.assertRaises(executor.GoalMismatch):
            executor.plan_destination(plan, request)
        plan.occupied_goal_adjusted = True
        plan.requested_target = final
        with self.assertRaisesRegex(executor.GoalMismatch, 'reference'):
            executor.plan_destination(plan, request)

    def test_planning_and_tracking_speed_parameters(self):
        root = Path(__file__).resolve().parents[1]
        nav = ElementTree.parse(root/'tools/go2_navigation.launch')
        for name, expected in [('max_vel', .90), ('max_vxy', 1.00),
                               ('max_vyaw', 1.), ('heading_error_threshold', .35),
                               ('heading_resume_threshold', .26)]:
            self.assertEqual(float(nav.find(f"arg[@name='{name}']").get('default')), expected)
        for key in ('heading_error_threshold', 'heading_resume_threshold'):
            param = nav.find(f"node[@name='closed_loop_controller']/param[@name='{key}']")
            self.assertEqual(param.get('value'), f'$(arg {key})')
            self.assertEqual(param.get('type'), 'double')
        self.assertEqual(nav.find("include/arg[@name='max_vel']").get('value'), '$(arg max_vel)')
        for node in ('closed_loop_controller', 'go2_navigation_executor'):
            params = {p.get('name'): p.get('value') for p in nav.findall(f"node[@name='{node}']/param")}
            self.assertEqual(params['max_vxy'], '$(arg max_vxy)')
            self.assertEqual(params['max_vyaw'], '$(arg max_vyaw)')
            self.assertTrue({'max_vx', 'max_vy'}.isdisjoint(params))
        for path in ('tools/go2_hesai_mapping.launch', 'src/planner/plan_manage/launch/run.launch',
                     'src/planner/plan_manage/launch/advanced_param.xml'):
            cfg = ElementTree.parse(root/path)
            self.assertEqual(float(cfg.find("arg[@name='max_vel']").get('default')), .6)
        for param in ('manager/max_vel', 'optimization/max_vel'):
            self.assertEqual(cfg.find(f"node/param[@name='{param}']").get('value'), '$(arg max_vel)')
        for key in ('max_vyaw', 'heading_error_threshold', 'heading_resume_threshold'):
            param = cfg.find(f"param[@name='closed_loop_controller/{key}']")
            self.assertEqual(float(param.get('value')), float(nav.find(f"arg[@name='{key}']").get('default')))

    def test_xy_norm_and_independent_yaw_limit(self):
        caps = (.75, .8)
        for cmd in [(0,0,0), (.65,0,.2), (0,-.72,-.2), (.45,.60,0)]:
            self.assertEqual(executor.limited(cmd, caps), cmd)
        for degrees in range(0,360,5):
            x, y = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
            vx, vy, yaw = executor.limited((2*x, 2*y, -1.5), caps)
            self.assertAlmostEqual(vx, .75*x)
            self.assertAlmostEqual(vy, .75*y)
            self.assertEqual(yaw, -.8)
        self.assertEqual(executor.limited((0,0,1.4), caps), (0,0,.8))

    def test_navigation_speed_limit_allows_correction_and_scales_diagonals(self):
        root = Path(__file__).resolve().parents[1]
        nav = ElementTree.parse(root/'tools/go2_navigation.launch')
        caps = tuple(float(nav.find(f"arg[@name='{n}']").get('default')) for n in ('max_vxy', 'max_vyaw'))
        self.assertEqual(executor.limited((.95, 0., .1), caps), (.95, 0., .1))
        x, y, yaw = executor.limited((1.2, -1.6, 1.), caps)
        self.assertAlmostEqual(x, .6)
        self.assertAlmostEqual(y, -.8)
        self.assertEqual(yaw, 1.)

    def test_effective_yaw_limit_caps_overrides_and_preserves_lower_limits(self):
        for requested, effective in ((.6, .6), (1., 1.), (1.5, 1.)):
            self.assertEqual(executor.effective_speed_limits((1., requested)), (1., effective))
            for sign in (-1., 1.):
                self.assertEqual(executor.limited((0., 0., sign * 1.6), (1., requested)),
                                 (0., 0., sign * effective))
        for bad in (0., -.1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                executor.effective_speed_limits((1., bad))

    def test_invalid_speed_limits_or_command(self):
        for cmd,caps in [((math.nan,0,0),(.75,.8)),((0,0,0),(0,.8)),((0,0,0),(math.inf,.8)),
                         ((0,0,0),(.75,-.1)), ((0,0,0),(.5,.4,.8)), ((1.6e308,1.6e308,0),(.75,.8))]:
            with self.assertRaises(ValueError): executor.limited(cmd,caps)
    def test_deviation_is_from_curve_and_must_persist(self):
        watch = self.monitor()
        def observe(t, y):
            watch.observe(t,t,(0.,y,0.),0.,(0.,0.,0.),False)
        observe(0.,.75)
        observe(2.,.75)
        observe(2.1,.76)
        observe(2.5,.74)  # A temporary excursion does not trip the next window.
        observe(2.6,.76)
        observe(3.,.76)
        with self.assertRaises(TrackingViolation) as err:
            observe(3.1,.76)
        self.assertEqual(err.exception.kind,'off_path')
        self.assertTrue(err.exception.recoverable)

    def test_slow_horizontal_progress_up_stairs(self):
        watch = self.monitor()
        for i in range(601):  # 1 cm/s in XY, a step up every 10 s
            p = (i*.001,0.,(i//100)*.15)
            watch.observe(i*.1,i*.1,p,0.,p,False)
        self.assertAlmostEqual(watch.latest['progress_m'],.60)

    def test_heading_pause_tracks_real_yaw_and_preserves_xy_timer(self):
        watch = self.monitor()
        p = (0.,0.,0.)
        for i in range(51):
            watch.observe(i*.1,i*.1,p,0.,p,False)
        for i in range(1,161):
            yaw = math.atan2(math.sin(3.+i*.01),math.cos(3.+i*.01))
            watch.observe(5+i*.1,5+i*.1,p,0.,p,True,heading_yaw=yaw)
        self.assertAlmostEqual(watch.latest['no_progress_s'],5.)
        self.assertGreater(watch.latest['heading_progress_rad'],1.5)
        for i in range(1,21):
            watch.observe(21+i*.1,21+i*.1,p,0.,p,False)
        self.assertAlmostEqual(watch.latest['no_progress_s'],7.)

    def test_frozen_yaw_wrap_jitter_cannot_keep_task_alive(self):
        watch = self.monitor()
        p = (0.,0.,0.)
        with self.assertRaisesRegex(TrackingViolation, 'no heading progress') as err:
            for i in range(130):
                watch.observe(i*.1,i*.1,p,0.,p,True,heading_yaw=3.14 if i%2 else -3.14)
        self.assertTrue(err.exception.recoverable)
        self.assertEqual(watch.latest['heading_progress_rad'],0.)
        self.assertAlmostEqual(watch.latest['no_heading_progress_s'],12.)

    def test_jump_limits_use_source_dt_and_norm(self):
        for point, yaw, jump in [((.54,0.,0.),.54,False), ((.40,0.,.40),0.,True),
                                 ((0.,0.,0.),.56,True)]:
            w = self.monitor()
            w.observe(1.,1.,(0.,0.,0.),0.,point,False)
            if jump:
                with self.assertRaises(TrackingViolation) as err:
                    w.observe(1.5,1.1,point,yaw,point,False)
                self.assertEqual(err.exception.kind,'odom_jump')
                self.assertFalse(err.exception.recoverable)
            else:
                w.observe(1.5,1.1,point,yaw,point,False)

    def test_trace_tail_records_dropped_count(self):
        tail = executor.TraceTail(3)
        for i in range(8):
            tail.append(i)
        self.assertEqual(list(tail),[5,6,7])
        self.assertEqual(tail.dropped,5)

    def test_recent_arrival_does_not_hide_old_measurement(self):
        self.assertIsNone(executor.feedback_error(20,[('odometry',20,.4)],0,[0]*5,.3,[0]*3))
        self.assertIn('acquisition age',executor.measurement_error(200,[('odometry',80,.35)]))
        self.assertIsNone(executor.measurement_error(200,[('odometry',199.95,.35),('lidar',199.9,.5)]))
        self.assertIn('acquisition age',executor.measurement_error(200,[('odometry',201,.35)]))
        self.assertIn('invalid',executor.measurement_error(200,[('odometry',0,.35)]))
    def test_feedback_loss_and_remote_takeover(self):
        self.assertEqual(executor.feedback_error(1,[('odom',0,.4)],0,[0]*5,.3,[0]*3),'odom stale')
        self.assertEqual(executor.feedback_error(1,[('odom',1,.4)],1,[0]*5,.3,[0]*3),'remote takeover')
        self.assertEqual(executor.feedback_error(1,[('odom',1,.4)],0,[.2]*5,.3,[0]*3),'remote takeover')
        self.assertIn('low SDK body height',executor.feedback_error(1,[('odom',1,.4)],0,[0]*5,.1,[0]*3))
        self.assertIsNone(executor.feedback_error(1,[('odom',1,.4)],0,[0]*5,.3,[0]*3))

    def test_stair_pitch_and_independent_roll(self):
        for pitch in (-31.44, -24.53, -18.57, 20.77, 30.19):
            for roll in (.3, -.3):
                self.assertIsNone(executor.feedback_error(1,[],0,[0]*5,.2,[roll,math.radians(pitch),0]))
            for roll in (.301, -.301):
                self.assertIn('roll limit',executor.feedback_error(1,[],0,[0]*5,.3,[roll,math.radians(pitch),0]))

    def test_bad_sdk_posture_is_diagnosed(self):
        for rpy in ([0,math.nan,0], [math.inf,0,0], [0,0,-math.inf], [0,0]):
            self.assertIn('invalid SDK',executor.feedback_error(1,[],0,[0]*5,.3,rpy))
        self.assertIn('invalid SDK',executor.feedback_error(1,[],0,[0]*5,math.nan,[0]*3))
        from types import SimpleNamespace
        state = SimpleNamespace(body_height=.21, imu_state=SimpleNamespace(rpy=[.31,math.nan,0]))
        self.assertEqual(executor.sdk_posture(state, 123.0),
                         dict(stamp=123.0,body_height_m=.21,rpy_rad=[.31,None,0.]))

if __name__=='__main__':unittest.main()
