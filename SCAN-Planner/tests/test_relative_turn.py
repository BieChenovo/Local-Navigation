"""No ROS, DDS or robot. Simulate the SDK and feed the actual executor loop."""
import math
from types import SimpleNamespace as NS
import unittest
from test_executor_recovery import Harness, Stamp, point
from rotation_controller import (RelativeTurn, TurnFailure, check_sweep, wrap,
                                 CLEARANCE, TURN)
from goal import parse_turn


def mask(now, bins=None):
    cells = bytearray([1]*360)
    for index, state in (bins or {}).items():
        cells[index] = state
    return NS(state=bytes(cells), header=NS(frame_id='world', stamp=Stamp(now)),
              fusion_stamp=Stamp(now+.025), check_started_stamp=Stamp(now+.044),
              published_stamp=Stamp(now+.049),
              pose_stamp=Stamp(now), center=point(), CLEAR=1, UNKNOWN=0, BLOCKED=2, OUTSIDE=3)


class Handle:
    def __init__(self, stamp, degrees, motion):
        self.identity = NS(stamp=Stamp(stamp), id=str(stamp))
        self.goal = NS(angle_rad=math.radians(degrees), enable_motion=motion)
        self.feedback, self.outcome = [], None
    def get_goal(self): return self.goal
    def get_goal_id(self): return self.identity
    def set_accepted(self): self.outcome = 'active'
    def publish_feedback(self, msg): self.feedback.append(msg)
    def set_succeeded(self, result, reason): self.outcome, self.result, self.text = 'success', result, reason
    def set_rejected(self, result, reason): self.outcome, self.result = 'rejected', result
    def set_canceled(self, result, reason): self.outcome, self.result = 'cancelled', result
    def set_aborted(self, result, reason): self.outcome, self.result, self.text = 'aborted', result, reason


class TurnHarness(Harness):
    def __init__(self, degrees=90., **kwargs):
        kwargs.setdefault('params_override',{'~enable_turn':True})
        super().__init__(**kwargs)
        self.yaw = 0.
        self.world = 0.
        self.gain = 1.
        self.velocity = 0.
        self.obstacles = {}
        self.map_delay = .06
        self.pose_delay = None
        self.send_map = lambda t: True
        self.handles = []
        self.at(.10, lambda: self.submit(degrees))

    def action_server(self, name, action, goal, cancel, auto_start):
        assert name == TURN and not auto_start
        self.submit_cb, self.cancel_cb = goal, cancel
        return NS(start=lambda: None)

    def submit(self, degrees, age=0., mode=None):
        h = Handle(1000+self.now-age, degrees, self.motion if mode is None else mode)
        self.handles.append(h)
        self.submit_cb(h)

    def tick(self, delay):
        rate = 0.
        if self.sdk_calls and self.sdk_calls[-1][0] == 'Move':
            rate = self.sdk_calls[-1][1][-1] * self.gain
        self.yaw = wrap(self.yaw + rate*delay)
        self.world = wrap(self.world + rate*delay)
        self.rate = rate
        super().tick(delay)
        if self.send_map(self.now):
            msg = mask(1000+self.now-self.map_delay, self.obstacles)
            if self.pose_delay is not None:
                msg.pose_stamp = Stamp(1000+self.now-self.pose_delay)
            self.emit(CLEARANCE, msg)

    def emit(self, topic, msg, caller='/scan_planner_node'):
        if topic == '/LIO/odom_vehicle':
            msg.pose.pose.orientation.z = math.sin(self.world/2.)
            msg.pose.pose.orientation.w = math.cos(self.world/2.)
        super().emit(topic, msg, caller)

    def connect(self, cache):
        def rotated(msg, key):
            if key == 'state':
                msg.velocity = [self.velocity, 0., 0.]
                msg.imu_state = NS(rpy=[0.,0.,self.yaw], gyroscope=[0.,0.,self.rate])
            cache(msg, key)
        return super().connect(rotated)

    def moves(self):
        return [(t, a) for t, method, a in self.sdk_call_times if method=='Move' and any(a)]


class TurnTests(unittest.TestCase):
    def test_terminal(self):
        for token in ('turn -90', 'Turn +45', 'turn 360'):
            self.assertAlmostEqual(parse_turn(token), math.radians(float(token.split()[1])))
        for bad in ('turn 0', 'turn 3', 'turn 361', 'turn nan', 'turn 90; turn 90', 'face 90'):
            with self.assertRaises(ValueError):
                parse_turn(bad)

    def test_sweep_wraparound_and_endpoints(self):
        for start, angle, cell in [(355,20,3),(10,-20,352),(300,60,0),(0,-360,120),(0,90,0)]:
            with self.assertRaisesRegex(TurnFailure, 'collision'):
                check_sweep((mask(12,{cell:2}),12),12,12,[0.]*3,
                            math.radians(start),math.radians(angle))
        check_sweep((mask(12,{45:2}),12),12,12,[0.]*3,0.,-math.pi/2)

    def test_signed_turns_and_wraparound_sdk_world_offset(self):
        for angle in (90., -90., -180., 360., -360.):
            with self.subTest(angle=angle):
                h=TurnHarness(angle,end=11.)
                h.yaw=math.radians(175.)
                h.run()
                job=h.handles[0]
                self.assertEqual(job.outcome,'success',h.logs[-12:])
                self.assertTrue(job.result.success and job.result.release_confirmed)
                self.assertLessEqual(abs(job.result.final_error_rad),math.radians(3.))
                self.assertGreater(len(job.feedback),2)
                self.assertTrue(h.moves())
                self.assertTrue(all(x==y==0. and w*angle>0 and abs(w)<=1.
                                    for _,(x,y,w) in h.moves()))
                self.assertFalse(any(v for _,v in h.outputs['/scan_navigation/tracking_enabled']))
                self.assertEqual(h.outputs['/initial_path'],[])
                self.assertIn('waiting',[v for _,v in h.outputs['/scan_navigation/status']][2:])

    def test_map_rejection_before_sdk_takeover(self):
        for cell, reason in [(2,'collision'),(0,'unobserved'),(3,'outside')]:
            h=TurnHarness(end=1.)
            h.obstacles[45]=cell
            h.run()
            self.assertIn(reason,h.handles[0].result.reason)
            self.assertEqual(h.sdk_calls,[])
            self.assertEqual(h.handles[0].outcome, 'aborted')

    def test_map_expiry_uses_fused_stamp(self):
        h=TurnHarness(end=1.)
        h.at(.45,lambda:setattr(h,'map_delay',.5))
        h.run()
        self.assertIn('stale',h.handles[0].result.reason)
        self.assertTrue(h.handles[0].result.release_confirmed)
        self.assertTrue(h.moves())
        self.assertLess(h.moves()[-1][0],.45)
        self.assertIn('图内点云 500.0',h.handles[0].text)

    def test_precheck_waits_for_new_map_or_pose_without_acquiring(self):
        for issue in ('missing', 'cloud', 'pose', 'lio'):
            with self.subTest(issue=issue):
                h=TurnHarness(15.,end=3.)
                if issue == 'missing':
                    h.send_map=lambda t:t>=.4
                elif issue == 'lio':
                    h.age=lambda t:.4 if t<.4 else .05
                else:
                    delay='pose_delay' if issue=='pose' else 'map_delay'
                    setattr(h,delay,.45)
                    h.at(.4,lambda:setattr(h,delay,.06))
                h.run()
                self.assertTrue(h.handles[0].result.success,h.logs[-8:])
                self.assertGreaterEqual(h.sdk_call_times[0][0],.4)
                self.assertGreater(h.moves()[0][0],.4)
                checks=h.trials[0]['goal']['turn_checks']
                self.assertIn('waiting_for',checks[0])
                self.assertEqual(checks[-1]['phase'],'rotating')

    def test_precheck_timeout_is_bounded_by_original_request(self):
        h=TurnHarness(end=2.7)
        h.pose_delay=.46
        h.at(2.2,lambda:setattr(h,'pose_delay',.06))
        h.run()
        job=h.handles[0]
        self.assertEqual(job.outcome,'aborted')
        self.assertIn('expired before precheck',job.result.reason)
        self.assertIn('图内位姿 460.0',job.text)
        self.assertEqual(h.sdk_calls,[])
        checks=h.trials[0]['goal']['turn_checks']
        self.assertAlmostEqual(checks[-1]['checked']-job.identity.stamp.to_sec(),2.,places=2)

    def test_post_switch_wait_does_not_move_without_fresh_map(self):
        for recover in (True,False):
            h=TurnHarness(15.,end=3.)
            h.at(.12,lambda:setattr(h,'map_delay',.46))
            if recover:
                h.at(.36,lambda:setattr(h,'map_delay',.06))
            h.run()
            job=h.handles[0]
            self.assertTrue(job.result.control_acquired and job.result.release_confirmed)
            if recover:
                self.assertTrue(job.result.success)
                self.assertGreater(h.moves()[0][0],.36)
            else:
                self.assertIn('post-switch',job.result.reason)
                self.assertFalse(h.moves())
                self.assertLessEqual(h.sdk_call_times[-1][0],.64)

    def test_frame_expires_between_anchor_and_first_command(self):
        # At 120 ms the map is 340 ms old. At 140 ms it is 360 ms old.
        # The next map is checked at 160 ms and may reveal a new obstacle.
        for blocked in (False,True):
            h=TurnHarness(90.,end=5.)
            h.send_map=lambda t:t!=.14
            h.at(.12,lambda:setattr(h,'map_delay',.34))
            h.at(.16,lambda:setattr(h,'map_delay',.06))
            if blocked:
                h.at(.16,lambda:h.obstacles.update({45:2}))
            h.run()
            check=next(r for r in h.trials[0]['goal']['turn_checks'] if r['checked']==1000.14)
            self.assertIn('stale',check['waiting_for'])
            self.assertTrue(h.handles[0].result.release_confirmed)
            if blocked:
                self.assertFalse(h.moves())
                self.assertIn('collision',h.handles[0].result.reason)
            else:
                self.assertTrue(h.handles[0].result.success)
                self.assertGreater(h.moves()[0][0],.16)

    def test_post_switch_cancel_while_waiting_releases(self):
        h=TurnHarness(end=1.)
        h.send_map=lambda t:t<=.1
        h.at(.24,lambda:h.cancel_cb(h.handles[0]))
        h.run()
        self.assertEqual(h.handles[0].outcome,'cancelled')
        self.assertTrue(h.handles[0].result.release_confirmed)
        self.assertFalse(h.moves())
        self.assertEqual(h.sdk_call_times[-1][0],.24)

    def test_precheck_cancellation_and_takeover_are_immediate(self):
        for event in ('cancel','remote','walking','obstacle'):
            h=TurnHarness(end=1.)
            h.send_map=lambda t:t>=.22
            if event=='cancel':
                h.at(.2,lambda:h.cancel_cb(h.handles[0]))
            elif event=='remote':
                h.at(.2,lambda:setattr(h,'remote_keys',1))
            elif event=='walking':
                h.at(.2,lambda:setattr(h,'velocity',.4))
            else:
                h.obstacles[45]=2
            h.run()
            self.assertFalse(h.sdk_calls)
            self.assertEqual(h.handles[0].outcome,'cancelled' if event=='cancel' else 'aborted')
            self.assertLessEqual(h.outputs['/scan_navigation/status'][2][0],.22)

    def test_invalid_time_is_not_retried(self):
        for delay in (-.15,math.nan,math.inf):
            h=TurnHarness(end=.7)
            h.pose_delay=delay
            h.run()
            self.assertEqual(h.handles[0].result.reason,'invalid map or body timestamp')
            self.assertEqual(h.sdk_calls,[])
            self.assertEqual(len(h.trials[0]['goal']['turn_checks']),1)

    def test_shadow_reports_timing_of_actual_map_not_latest_lio(self):
        h=TurnHarness(motion=False,end=1.)
        h.send_map=lambda t:t>=.2 and round(t*100)%10==0
        h.map_delay=.4
        h.at(.4,lambda:setattr(h,'map_delay',.06))
        h.run()
        job=h.handles[0]
        self.assertTrue(job.result.preview_only)
        self.assertFalse(h.sdk_calls)
        row=h.trials[0]['goal']['turn_checks'][-1]
        self.assertAlmostEqual(row['map_hz'],10.)
        self.assertAlmostEqual(row['checked']-row['received'],0.)
        self.assertAlmostEqual(row['received']-row['published'],.011)
        self.assertIn('图内点云 60.0',job.text)
        self.assertIn('LIO 位姿 50.0',job.text)
        self.assertIn('等待检查 19.0',job.text)
        self.assertIn('检查到发布 5.0',job.text)

    def test_rotation_rejects_stale_pose_on_first_bad_tick(self):
        h=TurnHarness(end=1.2)
        h.at(.42,lambda:setattr(h,'pose_delay',.36))
        h.at(.44,lambda:setattr(h,'pose_delay',.06))
        h.run()
        job=h.handles[0]
        self.assertTrue(job.result.release_confirmed)
        self.assertIn('图内点云 60.0',job.text)
        self.assertIn('图内位姿 360.0',job.text)
        self.assertEqual(h.moves()[-1][0],.4)
        self.assertEqual(h.sdk_call_times[-1][0],.42)

    def test_recheck_before_first_move(self):
        h=TurnHarness(end=.8)
        h.at(.12,lambda:h.obstacles.update({67:2}))
        h.run()
        job=h.handles[0]
        self.assertIn('collision',job.result.reason)
        self.assertTrue(job.result.release_confirmed)
        self.assertEqual(h.moves(),[])

    def test_no_takeover_while_already_walking(self):
        h=TurnHarness(end=.5)
        h.velocity=.4
        h.run()
        self.assertEqual(h.sdk_calls,[])
        self.assertIn('stationary',h.handles[0].result.reason)

    def test_new_xyz_is_accepted_after_release(self):
        h=TurnHarness(degrees=15.,end=3.)
        h.at(2.,h.goal)
        h.run()
        self.assertTrue(h.handles[0].result.success)
        self.assertTrue(h.outputs['/initial_path'])
        self.assertTrue(any(v for _,v in h.outputs['/scan_navigation/tracking_enabled']))

    def test_previous_goal_cannot_replay(self):
        h=TurnHarness(end=.9,motion=False)
        h.at(.3,lambda:h.submit(90,age=.20))
        h.run()
        self.assertEqual(h.handles[-1].outcome,'rejected')
        self.assertEqual(h.sdk_calls,[])

    def test_acceleration_limit_and_lower_manual_cap(self):
        h=TurnHarness(end=1.,params_override={'~enable_turn':True,'~max_vyaw':.4})
        h.run()
        prev=0.
        for _,(_,_,v) in h.moves():
            self.assertLessEqual(v,.4)
            self.assertLessEqual(abs(v-prev),.04001)
            prev=v
        self.assertAlmostEqual(prev,.4)

    def test_shadow_only_previews(self):
        h=TurnHarness(end=.6,motion=False).run()
        self.assertTrue(h.handles[0].result.preview_only)
        self.assertFalse(h.handles[0].result.success)
        self.assertEqual(h.sdk_calls,[])

    def test_mid_turn_collision_releases_and_accepts_fresh_goal(self):
        h=TurnHarness(end=4.)
        h.at(.48,lambda:h.obstacles.update({60:2}))
        h.at(.7,h.obstacles.clear)
        h.at(.82,lambda:h.submit(-30.))
        h.run()
        first,second=h.handles
        self.assertEqual(first.outcome,'aborted')
        self.assertIn('collision',first.result.reason)
        self.assertTrue(first.result.release_confirmed)
        self.assertTrue(second.result.success)
        self.assertFalse(any(.48 <= t <= .82 for t,_ in h.moves()))
        self.assertEqual(sum(k=='StopMove' for k,a in h.sdk_calls),2)

    def test_no_resumption_on_unconfirmed_release(self):
        h=TurnHarness(end=1.)
        h.restore_result=1
        h.at(.46,lambda:h.obstacles.update({45:2}))
        h.run()
        self.assertFalse(h.handles[0].result.release_confirmed)
        self.assertIn('unconfirmed',h.shutdown_reason)
        self.assertEqual(h.outputs['/scan_navigation/status'][-1][1],'stopped')

    def test_busy_cancel_and_discard_xyz(self):
        h=TurnHarness(end=1.)
        h.at(.30,h.goal)
        h.at(.32,lambda:h.submit(-90))
        h.at(.42,lambda:h.cancel_cb(h.handles[0]))
        h.run()
        self.assertEqual(h.outputs['/initial_path'],[])
        self.assertEqual(h.handles[1].outcome,'rejected')
        self.assertEqual(h.handles[0].outcome,'cancelled')
        self.assertTrue(h.handles[0].result.release_confirmed)
        self.assertFalse(any(t>=.42 for t,_ in h.moves()))

    def test_reject_turn_during_xyz(self):
        h=TurnHarness(end=.6)
        h.at(.04,h.goal)
        h.run()
        self.assertEqual(h.handles[0].outcome,'rejected')
        self.assertIn('busy',h.handles[0].result.reason)

    def test_stale_mode_duplicate_and_limits(self):
        h=TurnHarness(0.,end=.8)
        h.at(.3,lambda:h.submit(90,mode=False))
        h.at(.4,lambda:h.submit(90,age=3.))
        h.at(.5,lambda:h.submit(900))
        h.run()
        self.assertEqual([j.outcome for j in h.handles],['rejected']*4)
        self.assertFalse(h.sdk_calls)

    def test_failure_paths(self):
        for gain,reason in [(0.,'stalled'),(-1.,'direction')]:
            h=TurnHarness(end=3.)
            h.gain=gain
            h.run()
            self.assertIn(reason,h.handles[0].result.reason)
            self.assertTrue(h.handles[0].result.release_confirmed)
        for what in ('remote','drift','pause'):
            h=TurnHarness(end=1.)
            if what=='remote':
                h.at(.4,lambda:setattr(h,'remote_keys',1))
            elif what=='drift':
                h.sdk_position=lambda t:[0. if t<.4 else .15,0.,0.]
            else:
                h.move_delay=.23
            h.run()
            self.assertEqual(h.handles[0].outcome,'aborted')
            self.assertTrue(h.handles[0].result.release_confirmed)
            self.assertFalse(any(t>.4 for t,_ in h.moves()))

    def test_no_completion_without_fresh_imu(self):
        turn=RelativeTurn(.10,1.)
        turn.start(0.,0.,0.,[0.]*3,[0.]*3,0.)
        for i in range(1,7):
            turn.step(i*.02,.02,.075,0.,[0.]*3,[0.]*3)
            self.assertFalse(turn.done)
        with self.assertRaises(TurnFailure):
            turn.step(.18,.02,.075,0.,[0.]*3,[0.]*3)
