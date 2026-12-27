#!/usr/bin/env python3
"""Offline geometry and execution-isolation checks; no ROS imports or robot access."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_3d_goal
from check_3d_goal import check_age, check_graph, check_region, fresh_result, goal_reference, lidar_origin, sample_spline


class GoalTests(unittest.TestCase):
    def test_lidar_origin_normalizes_imu_quaternion(self):
        self.assertEqual(lidar_origin([1,2,3],[0,0,0,2],[.2,.1,.05]),[1.2,2.1,3.05])

    def test_lidar_origin_rotates_extrinsic_translation(self):
        p = lidar_origin([1,2,3],[0,0,math.sqrt(.5),math.sqrt(.5)],[.2,.1,.05])
        for a,b in zip(p,[.9,2.2,3.05]):self.assertAlmostEqual(a,b)
        self.assertEqual(lidar_origin([1,2,3],[0,0,0,1],[.2,.1,.05],False),[1.,2.,3.])

    def test_invalid_lidar_origin_refused(self):
        for q in ([0,0,0,0],[0,0,0,math.nan],[0,0,1]):
            with self.subTest(q=q), self.assertRaises(ValueError):lidar_origin([0,0,0],q,[.2,.1,.05])

    def test_publishing_needs_an_explicit_flag(self):
        with patch.object(check_3d_goal, 'live_check', side_effect=lambda args: args.publish) as run:
            with patch('sys.argv', ['check_3d_goal.py','--goal','1','0','0']):
                self.assertFalse(check_3d_goal.main())
            with patch('sys.argv', ['check_3d_goal.py','--goal','1','0','0','--publish']):
                self.assertTrue(check_3d_goal.main())
            self.assertEqual(run.call_count, 2)

    def test_negative_world_ground_and_single_height_offset(self):
        r = goal_reference([0, 0, -.05], [1.2, 0, .15], .4, 'ground', 3)
        self.assertEqual(r['ground_endpoints'][0], [0., 0., -.45])
        self.assertAlmostEqual(r['ground_endpoints'][1][2], .15)
        self.assertAlmostEqual(r['target_body'][2], .55)
        self.assertEqual(r['intermediate_waypoints'], 0)
        self.assertEqual(len(r['ground_endpoints']), 2)

    def test_body_goal_is_not_raised_twice(self):
        r = goal_reference([0,0,.4], [1,0,1.0], .4, 'body', 3)
        self.assertEqual(r['target_body'], [1.,0.,1.])
        self.assertAlmostEqual(r['ground_endpoints'][1][2], .6)

    def test_invalid_and_nonlocal_goals_rejected(self):
        for goal in ([math.nan,0,0], [math.inf,0,0], [0,0,0], [3.1,0,0]):
            with self.subTest(goal=goal), self.assertRaises(ValueError):
                goal_reference([0,0,.4], goal, .4, 'ground', 3)
        with self.assertRaises(ValueError): goal_reference([0,0,0], [1,0,0], -.4, 'body', 3)

    def graph(self):
        return [[], [['/initial_path',['/scan_planner_node']]], []]

    def test_existing_execution_path_blocks_planning_input(self):
        state = self.graph()
        check_graph(state)
        state[0].append(['/cmd_vel',['/some_node']])
        with self.assertRaises(ValueError): check_graph(state)
        for name in ('/go2_navigation_executor', '/go2_nav_guard'):
            state = self.graph()
            state[1].append(['/some_topic', [name]])
            with self.subTest(name=name), self.assertRaises(ValueError):
                check_graph(state)

    def test_unknown_spline_consumer_refused_but_recorders_allowed(self):
        state = self.graph()
        state[1].append(['/planning/bspline',['/record_123','/rostopic_123','/self']])
        check_graph(state, '/self')
        state[1][-1][1].append('/trajectory_executor')
        with self.assertRaises(ValueError): check_graph(state, '/self')

    def test_mode3_input_must_have_a_planner(self):
        with self.assertRaises(ValueError): check_graph([[],[],[]])

    def test_competing_goal_source_refused(self):
        state = self.graph()
        state[0].append(['/initial_path',['/self']])
        check_graph(state,'/self')
        state[0][0][1].append('/other_goal_source')
        with self.assertRaises(ValueError): check_graph(state,'/self')

    def test_map_bounds_and_sensor_range_are_both_required(self):
        request = goal_reference([0,0,.4],[2,0,.2],.4,'ground',3)
        check_region(request,[-5,-5,-2.5],[5,5,2.5],[.2,0,.6],5)
        with self.assertRaisesRegex(ValueError,'sliding map'):
            check_region(request,[-5,-5,-2.5],[1,5,2.5],[.2,0,.6],5)
        with self.assertRaisesRegex(ValueError,'ray-update'):
            check_region(request,[-5,-5,-2.5],[5,5,2.5],[.2,0,.6],1)

    def test_old_or_future_measurements_refused(self):
        check_age(100,99.9,.1,'body')
        for stamp, arrival in ((98,.01), (101,.01), (0,.01), (99.9,2), (math.nan,.01)):
            with self.subTest(stamp=stamp, arrival=arrival), self.assertRaises(ValueError):
                check_age(100,stamp,arrival,'body')

    def test_old_reference_or_unrelated_trajectory_not_accepted(self):
        self.assertTrue(fresh_result(100,100.1,100.2))
        self.assertFalse(fresh_result(100,99,100.2))
        self.assertFalse(fresh_result(100,100.2,100.1))
        self.assertFalse(fresh_result(0,1,2))
        self.assertFalse(fresh_result(100,math.nan,101))

    def test_cubic_bezier_has_expected_curve_not_control_polygon(self):
        s = sample_spline([[0,0,0],[1,0,1],[2,0,1],[3,0,0]], [0,0,0,0,1,1,1,1], 3)
        self.assertEqual(s['start'], [0.,0.,0.])
        self.assertEqual(s['end'], [3.,0.,0.])
        self.assertAlmostEqual(s['z_range'][1], .75)
        self.assertEqual(s['samples'][50], [1.5,0.,.75])

    def test_scan_uniform_knots_evaluate_valid_time_domain(self):
        s = sample_spline([[0,0,0],[1,0,1],[2,0,2],[3,0,3]], [-3,-2,-1,0,1,2,3,4], 3)
        self.assertEqual(s['start'], [1.,0.,1.])
        self.assertEqual(s['end'], [2.,0.,2.])
        self.assertEqual(s['duration_s'], 1)

    def test_invalid_splines_refused(self):
        pts = [[0,0,0],[1,0,0],[2,0,0],[3,0,0]]
        for knots in ([0]*8, [0,0,0,0,1,1,1], [0,0,0,0,1,0,1,1], [0,0,0,0,math.inf,1,1,1]):
            with self.subTest(knots=knots), self.assertRaises(ValueError): sample_spline(pts, knots, 3)


if __name__ == '__main__':
    unittest.main()
