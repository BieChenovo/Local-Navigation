#!/usr/bin/env python3
"""Pure guard checks; importing the guard never connects to or moves the robot."""
import importlib.util
from pathlib import Path
import math
from types import SimpleNamespace
from xml.etree import ElementTree
import unittest

spec=importlib.util.spec_from_file_location("guard",str(Path(__file__).resolve().parents[1]/"src/planner/plan_manage/scripts/go2_nav_guard.py"))
guard=importlib.util.module_from_spec(spec);spec.loader.exec_module(guard)

def sample(t,cmd=(0.,0.,1.),x=0.,yaw=0.):
    return dict(time=t,cmd=list(cmd),odom=[x,0,0],sdk_position=[x,0,0],odom_yaw=yaw,sdk_yaw=yaw)

class GuardTests(unittest.TestCase):
    def test_flat_arrival_ignores_z_but_not_xy_or_invalid_pose(self):
        # Recorded near-goal pose: XY passed, but the Z residual was 9.26 cm.
        body = [.967530, .484415, -.092591]
        target = [1., .5, 0.]
        self.assertTrue(guard.at_goal(body, target, check_height=False))
        self.assertFalse(guard.at_goal(body, target))
        self.assertFalse(guard.at_goal([.7, .5, 0.], target, check_height=False))
        self.assertFalse(guard.at_goal([1., .5, math.nan], target, check_height=False))

    def test_xyz_arrival_requires_the_requested_height(self):
        self.assertFalse(guard.at_goal([1., .5, 0.], [1., .5, 1.]))
        self.assertTrue(guard.at_goal([1., .5, .95], [1., .5, 1.]))

    def test_retry_identity_uses_frame_and_xyz(self):
        def goal(stamp, x=1., frame='world'):
            return SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id=frame),
                                   pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0., z=.2)))
        self.assertTrue(guard.same_goal(goal(1), goal(2)))
        self.assertFalse(guard.same_goal(goal(1), goal(2, x=1.1)))
        self.assertFalse(guard.same_goal(goal(1), goal(2, frame='map')))

    def test_goal_header_is_validated_against_receipt_clock(self):
        def received(stamp, frame='world'):
            msg = SimpleNamespace(header=SimpleNamespace(
                stamp=SimpleNamespace(to_sec=lambda: stamp), frame_id=frame))
            return guard.goal_receipt(msg, 200., 20.)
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
        self.assertEqual(launch.find("node[@name='go2_nav_guard']/param[@name='check_goal_height']").get('value'),
                         '$(arg check_goal_height)')
        self.assertEqual(launch.find("arg[@name='goal_wait_timeout']").get('default'), '30.0')
        for name, default in (('odom_max_age', '1.0'), ('cloud_max_age', '1.0'), ('odom_warn_age', '0.35'),
                              ('max_goal_xy', '0.0'), ('max_goal_distance', '0.0'),
                              ('max_trial_displacement', '0.0')):
            self.assertEqual(launch.find("arg[@name='%s']" % name).get('default'), default)
            self.assertEqual(launch.find("node[@name='go2_nav_guard']/param[@name='%s']" % name).get('value'),
                             '$(arg %s)' % name)
        self.assertEqual(launch.find("include/arg[@name='navi_mode']").get('value'), '3')
        controller = launch.find("node[@name='closed_loop_controller']")
        self.assertEqual(controller.find("remap[@from='planning/bspline']").get('to'),
                         '/scan_navigation/accepted_bspline')
        self.assertEqual(controller.find("remap[@from='planning/go2_execution_frozen']").get('to'),
                         '/scan_navigation/controller_frozen')
        self.assertEqual(controller.find("param[@name='require_enable']").get('value'), 'true')
        self.assertEqual(launch.find("node[@name='go2_nav_guard']").get('required'),
                         '$(arg enable_motion)')
        self.assertNotEqual(launch.find("node[@name='go2_nav_guard']").get('respawn'), 'true')
        self.assertEqual(launch.find("node[@name='go2_nav_guard']/param[@name='goal_wait_timeout']").get('value'),
                         '$(arg goal_wait_timeout)')

    def test_trial_keeps_horizontal_bound_and_checks_real_height(self):
        up = guard.trial_reference([0, 0, .4], [1.8, 0, .5], .4, 3.5)
        self.assertEqual(up['ground_endpoints'], [[0., 0., 0.], [1.8, 0., .5]])
        for z in (.71, 1.1):
            self.assertFalse(guard.at_goal([1.8, 0, z], up['target_body']))
        self.assertTrue(guard.at_goal([1.79, 0, .91], up['target_body']))
        down = guard.trial_reference([0, 0, .9], [1., 0, -.2], .4, 3.5)
        self.assertAlmostEqual(down['target_body'][2], .2)
        self.assertFalse(guard.at_goal([1., 0, .9], down['target_body']))
        for xy, horizon in ((0., 3.5), (.149, 3.5), (1., 0.), (1., math.nan)):
            with self.assertRaises(ValueError):
                guard.trial_reference([0, 0, .4], [xy, 0, .5], .4, horizon)

    def test_mission_distance_is_independent_of_planner_horizon(self):
        for x in (2.01, 3., 12., 12.01, 30., 100.):
            up = guard.trial_reference([10., -2., .4], [10.+x, -2., 1.7], .4, 3.5)
            self.assertAlmostEqual(up['target_body'][2], 2.1)
            self.assertAlmostEqual(up['distance_m'], math.hypot(x, 1.7))
            self.assertEqual(up['horizon_m'], 3.5)
        self.assertEqual(guard.trial_reference([0,0,.4], [9.,0,0], .4, 3.5)['distance_m'], 9.)

    def test_explicit_caps_still_apply_to_the_whole_route(self):
        with self.assertRaisesRegex(ValueError, 'Goal distance'):
            guard.trial_reference([0, 0, .4], [12., 0, 1.], .4, 3.5, max_goal_distance=12.)
        with self.assertRaisesRegex(ValueError, 'horizontal goal'):
            guard.trial_reference([0,0,0], [3.,0,0], .4, 3.5, max_goal_xy=2.)
        with self.assertRaisesRegex(ValueError, 'route exceeds 3D'):
            guard.trial_reference([0,0,.4], [1.,0,0], .4, 3.5, max_goal_distance=12., via=[(7.,0,0)])

    def test_nonfinite_length_is_rejected_without_fixed_caps(self):
        with self.assertRaises(ValueError):
            guard.trial_reference([0,0,.4], [0.,0,0], .4, 3.5, via=[(1e308,0,0)])

    def test_three_meter_spline_can_pass_but_range_escape_cannot(self):
        request = guard.trial_reference([0,0,0], [3.,0,0.6], .4, 3.5)
        points = [SimpleNamespace(x=x, y=0., z=x/3) for x in (0.,0.,0.,1.,2.,3.,3.,3.)]
        spline = SimpleNamespace(pos_pts=points, knots=list(range(-3,9)), order=3)
        self.assertEqual(guard.validate_spline(spline, [0,0,0], request), 5.)
        with self.assertRaisesRegex(ValueError, 'trial area'):
            guard.validate_spline(spline, [0,0,0], request, max_radius=2.5)
        spline.pos_pts[4] = SimpleNamespace(x=4., y=0., z=0.)
        with self.assertRaisesRegex(ValueError, 'trial area'):
            guard.validate_spline(spline, [0,0,0], request)

    def test_uniform_spline_must_match_current_body_and_xyz_goal(self):
        points = [SimpleNamespace(x=i, y=0., z=.5*i) for i in (-1., 0., 1., 2.)]
        spline = SimpleNamespace(pos_pts=points, knots=list(range(-3, 5)), order=3)
        request = guard.trial_reference([0,0,0], [1.,0.,.1], .4, 3.5)
        self.assertEqual(guard.validate_spline(spline, [0,0,0], request), 1.)
        with self.assertRaisesRegex(ValueError, 'start or endpoint'):
            guard.validate_spline(spline, [.3,0,0], request)
        wrong_floor = dict(request, target_body=[1.,0.,.7])
        with self.assertRaisesRegex(ValueError, 'start or endpoint'):
            guard.validate_spline(spline, [0,0,0], wrong_floor)
        spline.knots[1] = spline.knots[0]
        with self.assertRaisesRegex(ValueError, 'knots'):
            guard.validate_spline(spline, [0,0,0], request)

    def test_all_three_speed_limits_and_finite_validation(self):
        self.assertEqual(guard.limited((2,-2,2),(.75,.35,1.)),(.75,-.35,1.))
        self.assertEqual(guard.limited((.1,0,-.2),(.75,.35,1.)),(.1,0,-.2))
        for cmd,caps in [((math.nan,0,0),(.75,.35,1)),((0,0,0),(0,.35,1)),((0,0,0),(math.inf,.35,1))]:
            with self.assertRaises(ValueError): guard.limited(cmd,caps)
    def test_stalled_turn_and_translation(self):
        self.assertIn('rotation stalled',guard.motion_error([sample(0),sample(4)]))
        self.assertIn('translation stalled',guard.motion_error([sample(0,(.3,0,0)),sample(4,(.3,0,0))]))
    def test_actual_movement_and_yaw_wrap(self):
        self.assertIsNone(guard.motion_error([sample(0,(.3,0,0)),sample(4,(.3,0,0),x=.1)]))
        self.assertIsNone(guard.motion_error([sample(0,yaw=3.13),sample(4,yaw=-3.1)]))
        self.assertIn('rotation stalled',guard.motion_error([sample(0,yaw=3.14),sample(4,yaw=-3.14)]))
    def test_short_window_idle_and_command_transition(self):
        self.assertIsNone(guard.motion_error([sample(0),sample(3.9)]))
        self.assertIsNone(guard.motion_error([sample(0,(0,0,0)),sample(4,(0,0,0))]))
        self.assertIsNone(guard.motion_error([sample(0,(.3,0,0)),sample(4,(0,0,1))]))
    def test_one_sensor_progress_avoids_false_stall(self):
        a,b=sample(0),sample(4);b['sdk_yaw']=.1
        self.assertIsNone(guard.motion_error([a,b]))
    def test_recent_arrival_does_not_hide_old_measurement(self):
        self.assertIsNone(guard.feedback_error(20,[('odometry',20,.4)],0,[0]*5,.3,[0]*3))
        self.assertIn('acquisition age',guard.measurement_error(200,[('odometry',80,.35)]))
        self.assertIsNone(guard.measurement_error(200,[('odometry',199.95,.35),('lidar',199.9,.5)]))
        self.assertIn('acquisition age',guard.measurement_error(200,[('odometry',201,.35)]))
        self.assertIn('invalid',guard.measurement_error(200,[('odometry',0,.35)]))
    def test_feedback_loss_and_remote_takeover(self):
        self.assertEqual(guard.feedback_error(1,[('odom',0,.4)],0,[0]*5,.3,[0]*3),'odom stale')
        self.assertEqual(guard.feedback_error(1,[('odom',1,.4)],1,[0]*5,.3,[0]*3),'remote takeover')
        self.assertEqual(guard.feedback_error(1,[('odom',1,.4)],0,[.2]*5,.3,[0]*3),'remote takeover')
        self.assertEqual(guard.feedback_error(1,[('odom',1,.4)],0,[0]*5,.1,[0]*3),'posture guard')
        self.assertIsNone(guard.feedback_error(1,[('odom',1,.4)],0,[0]*5,.3,[0]*3))

if __name__=='__main__':unittest.main()
