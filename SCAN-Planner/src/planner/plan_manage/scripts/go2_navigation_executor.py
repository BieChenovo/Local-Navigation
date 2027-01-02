#!/usr/bin/env python3
"""Supervise successive world-frame routes and SCAN's rolling local plans."""
import json
import math
import sys
import threading
import time
from pathlib import Path
from collections import deque

PROJECT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(PROJECT / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from rotation_controller import (CLEARANCE, MAX_MAP_AGE, MAX_STATE_AGE, RATE_TOLERANCE,
                                 POST_SWITCH_TIMEOUT, PRECHECK_TIMEOUT, RelativeTurn,
                                 TurnFailure, TurnMapPending, TurnServer, check_sweep,
                                 timing_summary, turn_timing, world_yaw, wrap)
from scan_goal_geometry import distance, goal_reference, reference_path, sample_spline, xyz
from tracking_monitor import Track, TrackingMonitor, TrackingViolation, inside, settings

# Localization error applies to the measured body, not to SCAN's own targets.
BODY_XY_M, BODY_Z_M = .30, .30
PLAN_XY_M, PLAN_Z_M = .15, .08
MAX_GOAL_BACKTRACK_M = .50
MAX_VYAW_RAD_S = 1.0  # Matches kMaxVYawLimit in closed_loop_controller.cpp.


def feedback_error(now, stamps, keys, axes, height, rpy):
    for name, stamp, limit in stamps:
        if stamp is None or now-stamp > limit: return name+' stale'
    if keys or any(not math.isfinite(v) or abs(v)>.12 for v in axes): return 'remote takeover'
    if len(rpy) != 3 or not all(math.isfinite(v) for v in (height, *rpy)):
        return 'invalid SDK body height or orientation'
    if height < .2:
        return f'low SDK body height: {height:.4f} m < 0.200 m'
    # Pitch follows the stair slope. Keep the independent lateral tilt check.
    if abs(rpy[0]) > .3:
        return f'roll limit: {rpy[0]:.4f} rad (absolute limit 0.300 rad)'
    return None


def sdk_posture(state, stamp):
    """Retain the SDK feedback used for the decision, including an aborted tick."""
    def finite(value):
        return float(value) if math.isfinite(value) else None
    return dict(stamp=stamp, body_height_m=finite(state.body_height),
                rpy_rad=[finite(a) for a in state.imu_state.rpy])


def measurement_error(now_ros, stamps):
    """Arrival freshness alone cannot detect queued, obsolete localization."""
    for name, stamp, limit in stamps:
        if not math.isfinite(stamp) or stamp<=0:
            return name+' invalid acquisition timestamp'
        age=now_ros-stamp
        if not math.isfinite(age) or age < -.1 or age > limit:
            return name+' acquisition age %.3fs outside [-0.1, %.3f]s'%(age,limit)
    return None


def effective_speed_limits(limits):
    if len(limits) != 2 or not all(math.isfinite(b) and b > 0 for b in limits):
        raise ValueError('invalid speed limits')
    return limits[0], min(limits[1], MAX_VYAW_RAD_S)


def limited(v, limits):
    """Limit body-frame translation without changing direction. Yaw is independent."""
    if len(v) != 3 or not all(math.isfinite(x) for x in v):
        raise ValueError('invalid command')
    vx, vy, yaw = v
    max_vxy, max_vyaw = effective_speed_limits(limits)
    speed = math.hypot(vx, vy)
    if not math.isfinite(speed):
        raise ValueError('invalid horizontal speed')
    scale = max_vxy / speed if speed > max_vxy else 1.
    return vx * scale, vy * scale, max(-max_vyaw, min(max_vyaw, yaw))


class TraceTail(deque):
    """Bound memory during long tracking sessions without writing on the control loop."""
    def __init__(self, limit):
        super().__init__(maxlen=limit)
        self.dropped = 0

    def append(self, item):
        if len(self) == self.maxlen:
            self.dropped += 1
        super().append(item)


def coordinates(point):
    return (point.x, point.y, point.z)


def goal_points(msg):
    if hasattr(msg, 'pose'):
        return (tuple(xyz(coordinates(msg.pose.position))),)
    if not 1 <= len(msg.poses) <= 64:
        raise ValueError('waypoints must contain 1 to 64 ground points')
    if any(p.header.frame_id not in ('', 'world') for p in msg.poses):
        raise ValueError('waypoint frame must be world')
    return tuple(tuple(xyz(coordinates(p.pose.position))) for p in msg.poses)


def same_goal(first, second):
    return first.header.frame_id == second.header.frame_id and goal_points(first) == goal_points(second)


def goal_receipt(msg, received_ros, received_mono):
    """Validate transport freshness once, before any wait for localization."""
    stamp = msg.header.stamp.to_sec()
    error = ('goal frame must be world (received %r)' % msg.header.frame_id
             if msg.header.frame_id != 'world' else
             measurement_error(received_ros, [('goal at receipt', stamp, 2.)]))
    return (msg, received_mono,
            dict(frame=msg.header.frame_id, stamp=stamp, received_ros=received_ros,
                 age_at_receipt=received_ros-stamp, error=error))


def validate_range_limits(max_goal_xy, max_goal_distance, max_trial_displacement=0.):
    """Zero means no fixed cap. Explicit caps retain their ordering."""
    caps = (max_goal_xy, max_goal_distance, max_trial_displacement)
    if (any(not math.isfinite(v) or (v != 0 and v < .15) for v in caps)
            or (max_goal_xy and max_goal_distance and max_goal_xy > max_goal_distance)
            or (max_trial_displacement and max(max_goal_xy, max_goal_distance) >= max_trial_displacement)):
        raise ValueError('range limits must be finite, zero (off) or >= 0.15 m; '
                         'enabled caps must satisfy goal_xy <= goal_3d < trial_displacement')


def trial_reference(body, ground, height, horizon, max_goal_xy=0., max_goal_distance=0., via=()):
    """Build one ground route. Only SCAN selects targets inside its horizon."""
    if not math.isfinite(horizon) or horizon <= 0:
        raise ValueError('invalid planning horizon')
    validate_range_limits(max_goal_xy, max_goal_distance)
    start = xyz(body)
    endpoints = []
    length = horizontal = 0.
    for target in (*via, ground):
        target = xyz(target)
        step = math.hypot(target[0]-start[0], target[1]-start[1])
        horizontal += step
        if step < .15:
            raise ValueError('horizontal waypoint spacing must be at least 0.15 m')
        if max_goal_xy and horizontal > max_goal_xy:
            raise ValueError('horizontal goal outside 0.15–%.3g m route bounds' % max_goal_xy)
        leg = goal_reference(start, target, height, 'ground', max_goal_distance or None)
        length += leg['distance_m']
        if not math.isfinite(length):
            raise ValueError('nonfinite route length')
        if max_goal_distance and length > max_goal_distance:
            raise ValueError('route exceeds 3D length limit')
        if not endpoints:
            endpoints.append(leg['ground_endpoints'][0])
        endpoints.append(target)
        start = leg['target_body']
    return dict(leg, start_body=xyz(body), ground_endpoints=endpoints, distance_m=length,
                intermediate_waypoints=len(via), horizon_m=horizon)


def route_reference(body, msg, height, horizon, limits, bounds=None):
    points = goal_points(msg)
    if not all(inside(bounds, p) for p in (body, *points)):
        raise ValueError('body or waypoint outside trial_bounds_xy')
    return trial_reference(body, points[-1], height, horizon, limits['max_goal_xy'],
                           limits['max_goal_distance'], via=points[:-1])


def position_error(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1]), abs(a[2]-b[2])


def within_position(a, b, xy_limit, z_limit):
    if not all(math.isfinite(v) for v in (*a, *b)):
        return False
    xy, z = position_error(a, b)
    return xy < xy_limit and (z_limit is None or z < z_limit)


def at_goal(body, target, check_height=True):
    return within_position(body, target, BODY_XY_M, BODY_Z_M if check_height else None)


def validate_spline(msg, body, request, *, local_target=None, rolling=False):
    """Return duration and measured start offset. Only a running route may roll forward."""
    points = [coordinates(p) for p in msg.pos_pts]
    if any(a >= b for a, b in zip(msg.knots, msg.knots[1:])):
        raise ValueError('tracker requires strictly increasing SCAN knots')
    # Evaluate the actual curve endpoints; uniform spline control points can extend past them.
    curve = sample_spline(points, msg.knots, msg.order, count=2)
    expected = request['target_body'] if local_target is None else local_target
    # SCAN can replan from its previous reference while the body lags behind.
    # A new route and the first plan after SDK takeover still start at the body.
    body = xyz(body)
    xy, z = position_error(curve['start'], body)
    if not (math.isfinite(xy) and math.isfinite(z)):
        raise ValueError('nonfinite trajectory start error')
    exceeded = xy >= BODY_XY_M or z >= BODY_Z_M
    if exceeded and not rolling:
        raise ValueError(f'trajectory start mismatch: XY={xy:.4f}m (limit <{BODY_XY_M:.3f}m), '
                         f'Z={z:.4f}m (limit <{BODY_Z_M:.3f}m)')
    if not within_position(curve['end'], expected, PLAN_XY_M, PLAN_Z_M):
        end_xy, end_z = position_error(curve['end'], expected)
        raise ValueError(f'trajectory endpoint mismatch: XY={end_xy:.4f}m (limit <{PLAN_XY_M:.3f}m), '
                         f'Z={end_z:.4f}m (limit <{PLAN_Z_M:.3f}m)')
    return curve['duration_s'], dict(rolling=rolling, body=body, spline=curve['start'],
                                     xy_m=xy, z_m=z, exceeds_tolerance=exceeded)


class GoalMismatch(ValueError):
    """SCAN proposed a different destination. Only recoverable before takeover."""


def plan_destination(plan, request):
    """Only the global occupancy search may substitute the requested endpoint."""
    requested = request['target_body']
    original = xyz(coordinates(plan.requested_target))
    final = xyz(coordinates(plan.final_target))
    backtrack = plan.goal_backtrack_m
    if distance(original, requested) > 1e-6:
        raise GoalMismatch('planner reference does not match this request')
    if not math.isfinite(backtrack) or backtrack < 0.:
        raise GoalMismatch('invalid goal backtrack distance')
    if not plan.occupied_goal_adjusted:
        if backtrack != 0. or not within_position(final, requested, PLAN_XY_M, PLAN_Z_M):
            raise GoalMismatch('planner changed the requested final goal')
        return requested

    # A curved path can backtrack much farther than the endpoint displacement.
    # Check both independently of arrival tolerances and check_goal_height.
    offset = distance(final, requested)
    if max(backtrack, offset) > MAX_GOAL_BACKTRACK_M + 1e-9:
        raise GoalMismatch(f'occupied goal backtrack exceeds {MAX_GOAL_BACKTRACK_M:.3f}m '
                           f'(path={backtrack:.6f}m, offset={offset:.6f}m)')
    if backtrack == 0. or offset > backtrack + 1e-6:
        raise GoalMismatch('inconsistent occupied goal backtrack distance')
    return final


def validate_plan(plan, body, request, *, rolling=False):
    """Verify SCAN's synchronized local and final body targets independently."""
    if plan.emergency:
        raise ValueError('planner emergency stop')
    target = plan_destination(plan, request)
    local = xyz(coordinates(plan.local_target))
    if plan.final_segment and not within_position(local, target, PLAN_XY_M, PLAN_Z_M):
        raise GoalMismatch('incorrect final segment target')
    if not plan.final_segment and distance(local, body) < .1:
        raise ValueError('degenerate rolling target')
    # SCAN can shift the rolling target along the reference to avoid occupancy.
    duration, start_error = validate_spline(plan.spline, body, request, rolling=rolling,
                                            local_target=target if plan.final_segment else local)
    return duration, target, start_error


def connect_sport(cache):
    import struct
    import fcntl
    sys.path.insert(0, '/home/unitree/unitree_sdk2_python')
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.go2.sport.sport_client import SportClient
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_, LowState_

    lock = open('/tmp/scan_go2_motion.lock', 'w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    ChannelFactoryInitialize(0, 'eth10')
    def low(msg):
        buf = bytes(msg.wireless_remote)
        cache((struct.unpack_from('<H', buf, 2)[0], struct.unpack_from('<5f', buf, 4)), 'remote')
    sport = ChannelSubscriber('rt/sportmodestate', SportModeState_)
    sport.Init(lambda msg: cache(msg, 'state'), 10)
    remote = ChannelSubscriber('rt/lowstate', LowState_)
    remote.Init(low, 10)
    client = SportClient()
    client.SetTimeout(.4)
    client.Init()
    return client, (lock, sport, remote)


def main():
    import signal
    import rospy
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from sensor_msgs.msg import PointCloud2
    from scan_planner.msg import Bspline, GuardedPlan
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger, TriggerResponse

    rospy.init_node('go2_navigation_executor', disable_signals=True)
    if rospy.get_param('/scan_planner_node/fsm/navi_mode', None) != 3:
        raise RuntimeError('Go2 navigation requires SCAN navi_mode=3')
    enable_motion = rospy.get_param('~enable_motion', False)
    if type(enable_motion) is not bool:
        raise ValueError('enable_motion must be a boolean')
    check_goal_height = rospy.get_param('~check_goal_height', True)
    if type(check_goal_height) is not bool:
        raise ValueError('check_goal_height must be a boolean')
    arrival_axes = 'XYZ' if check_goal_height else 'XY'
    if enable_motion and rospy.get_param('/use_sim_time', False):
        raise ValueError('SDK execution requires a live clock')
    goal_wait_timeout = float(rospy.get_param('~goal_wait_timeout', 30.))
    if not math.isfinite(goal_wait_timeout) or goal_wait_timeout <= 0:
        raise ValueError('goal_wait_timeout must be finite and positive')
    odom_max_age = float(rospy.get_param('~odom_max_age', 1.))
    cloud_max_age = float(rospy.get_param('~cloud_max_age', 1.))
    odom_warn_age = float(rospy.get_param('~odom_warn_age', .35))
    if (not math.isfinite(odom_max_age) or not math.isfinite(odom_warn_age)
            or not 0 < odom_warn_age <= odom_max_age):
        raise ValueError('odometry age thresholds must be finite and 0 < warn <= max')
    if not math.isfinite(cloud_max_age) or cloud_max_age <= 0:
        raise ValueError('cloud_max_age must be finite and positive')
    range_limits = {key: float(rospy.get_param('~'+key, 0.)) for key in
                    ('max_goal_xy', 'max_goal_distance', 'max_trial_displacement')}
    validate_range_limits(**range_limits)
    monitor_params = settings(rospy.get_param)
    bounds = monitor_params['trial_bounds_xy']
    requested_yaw_limit = float(rospy.get_param('~max_vyaw', MAX_VYAW_RAD_S))
    limits = effective_speed_limits((float(rospy.get_param('~max_vxy', .75)), requested_yaw_limit))
    if requested_yaw_limit > limits[1]:
        rospy.logwarn('Capping max_vyaw from %.3f to %.3f rad/s.', requested_yaw_limit, limits[1])
    height = float(rospy.get_param('/scan_planner_node/grid_map/body_height'))
    horizon = float(rospy.get_param('/scan_planner_node/fsm/planning_horizon'))
    if not math.isfinite(horizon) or horizon <= 0:
        raise ValueError('invalid planning horizon')
    if not math.isfinite(height) or height <= 0:
        raise ValueError('invalid body height')
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    data = {}
    data_lock = threading.Lock()
    clearance_arrivals = deque(maxlen=64)
    producers = dict(plan='/scan_planner_node', cmd='/closed_loop_controller',
                     frozen='/closed_loop_controller')
    newest_goal_stamp = 0.
    last_path_stamp = None

    def cache(msg, key):
        nonlocal newest_goal_stamp
        if key in producers and msg._connection_header.get('callerid') != producers[key]:
            data['unexpected_input'] = key
            return
        received_mono = time.monotonic()
        if key == 'clearance':
            received_ros = rospy.Time.now().to_sec()
        if key == 'goal':
            value = goal_receipt(msg, rospy.Time.now().to_sec(), received_mono)
            info = value[2]
            if not info['error']:
                try:
                    goal_points(msg)
                except ValueError as exc:
                    info['error'] = str(exc)
            rospy.loginfo('Goal received: frame=%s, stamp=%.6f, age=%.3fs; header check: %s',
                          info['frame'], info['stamp'], info['age_at_receipt'], info['error'] or 'valid')
        else:
            value = (msg, received_mono)
        with data_lock:
            if key == 'goal' and 'turn' in data:
                rospy.logwarn('XYZ request discarded: relative turn active')
                return
            if key == 'goal' and not info['error']:
                if info['stamp'] <= newest_goal_stamp:
                    return  # Retransmitted/latched requests cannot restart a finished task.
                newest_goal_stamp = info['stamp']
            if key == 'plan':
                if msg.request_stamp != data.get('active_stamp'):
                    return
                if msg.emergency:
                    data['emergency'] = True
            if key == 'clearance':
                previous = data.get('clearance')
                if not previous or msg.header.stamp.to_sec() != previous[0].header.stamp.to_sec():
                    clearance_arrivals.append(received_mono)
                data['clearance_received'] = received_ros
            data[key] = value

    def stop_cb(_):
        stop.set()
        return TriggerResponse(True, 'Ending trial')
    def execute_cb(_):
        # Compatibility response only: this service cannot queue or restart motion.
        return TriggerResponse(False, 'Automatic execution is enabled; submit one fresh goal. '
                               'No execute confirmation is required.')
    rospy.Service('/scan_navigation/stop', Trigger, stop_cb)
    rospy.Service('/scan_navigation/execute', Trigger, execute_cb)
    inputs = [('/LIO/odom_vehicle', Odometry, 'odom'), ('/LIO/clouds_lidar', PointCloud2, 'cloud'),
              ('/scan_navigation/goal', PoseStamped, 'goal'), ('/scan_navigation/plan', GuardedPlan, 'plan'),
              ('/scan_navigation/cmd_vel', Twist, 'cmd'),
              ('/scan_navigation/controller_frozen', Bool, 'frozen')]
    subs = {key: rospy.Subscriber(topic, kind, cache, key, queue_size=10 if key == 'plan' else 1, buff_size=4000000)
            for topic, kind, key in inputs}
    subs['waypoints'] = rospy.Subscriber('/scan_navigation/waypoints', RosPath, cache, 'goal', queue_size=1)
    status_pub = rospy.Publisher('/scan_navigation/status', String, queue_size=20, latch=True)
    feedback_pub = rospy.Publisher('/scan_navigation/feedback', String, queue_size=20, latch=False)

    def feedback(event, goal_stamp, **fields):
        # Diagnostic messages carry the original goal stamp, even after SDK takeover.
        # Never let a failed terminal notification change the motion state.
        try:
            feedback_pub.publish(json.dumps(dict(event=event, goal_stamp=goal_stamp, **fields),
                                            allow_nan=False))
        except Exception as exc:
            rospy.logwarn('Could not publish navigation feedback: %s', exc)

    def observe_path(msg):
        if msg._connection_header.get('callerid') != rospy.get_name():
            data['competing_path'] = True
    subs['path'] = rospy.Subscriber('/initial_path', RosPath, observe_path, queue_size=1)
    path_pub = rospy.Publisher('/initial_path', RosPath, queue_size=1)
    accepted_pub = rospy.Publisher('/scan_navigation/accepted_bspline', Bspline, queue_size=1)
    freeze_pub = rospy.Publisher('/planning/go2_execution_frozen', Bool, queue_size=1)
    enable_pub = rospy.Publisher('/scan_navigation/tracking_enabled', Bool, queue_size=1, latch=True)

    turns = None
    if rospy.get_param('~enable_turn', False) is True:
        from scan_planner.msg import TurnClearance
        turn_gains = (float(rospy.get_param('~turn_kp', 1.5)),
                      float(rospy.get_param('~turn_acceleration', 2.)))
        if not all(math.isfinite(x) and x > 0 for x in turn_gains):
            raise ValueError('invalid turn gains')
        producers['clearance'] = '/scan_planner_node'
        subs['clearance'] = rospy.Subscriber(CLEARANCE, TurnClearance, cache, 'clearance', queue_size=1)
        turns = TurnServer(rospy, enable_motion, data, data_lock, stop)

    client = None
    if enable_motion:
        client, sdk_handles = connect_sport(cache)
    required = ('odom', 'cloud', 'remote', 'state') if enable_motion else ('odom', 'cloud')

    fresh_goal_required = False

    def run_trial():
        nonlocal last_path_stamp, newest_goal_stamp, fresh_goal_required
        boot = time.monotonic()
        goal_msg = request = request_receipt = None
        sent = stamp = forwarded = expires = begin = settled = None
        last_id = -1
        samples = TraceTail(15000)
        accepted_curves = TraceTail(2048)
        rejected_goals = deque(maxlen=32)
        input_ages = {}
        input_timing = {}
        last_sdk_posture = None
        last_goal_error = None
        effective_target = None
        goal_backtrack_m = 0.
        last_wait_error = None
        owns_control = False
        phase = 'waiting'
        reason = 'shutdown'
        resume = False
        arrival_result = None
        released = None
        final_segment = False
        displacement_limit = range_limits['max_trial_displacement'] or None
        monitor = TrackingMonitor(monitor_params, limits, displacement_limit, enable_motion)
        tracking_failure = None
        replacement = None
        previous_tick = boot
        last_enable_sent = None
        max_enable_gap = 0.
        sdk_calls = TraceTail(15000)
        turn_job = turn = None
        turn_complete = preview = False
        switched_at = last_progress = ready_sample = None

        def call_sport(method, *args):
            """Time SDK calls; only startup/cleanup may wait for an RPC reply."""
            started = time.monotonic()
            record = dict(method=method, args=list(args), phase=phase, started=started)
            try:
                result = getattr(client, method)(*args)
                record['result'] = result
                return result
            except Exception as exc:
                record['error'] = str(exc)
                raise
            finally:
                record['duration_s'] = time.monotonic()-started
                sdk_calls.append(record)
                if method != 'Move' or record['duration_s'] > .1 or record.get('error') or record.get('result'):
                    rospy.logwarn('SDK %s took %.3fs; result=%s', method, record['duration_s'],
                                  record.get('error', record.get('result')))

        def keep_tracker_enabled():
            """Only the live, validated loop renews permission; never revive a lost lease."""
            nonlocal last_enable_sent, max_enable_gap
            sent_now = time.monotonic()
            if last_enable_sent is not None:
                gap = sent_now-last_enable_sent
                max_enable_gap = max(max_enable_gap, gap)
                if gap > .25:
                    raise ValueError('executor heartbeat gap %.3fs exceeds controller 0.250s; trajectory must be restarted' % gap)
            enable_pub.publish(True)
            last_enable_sent = sent_now

        def reject_pending(cause, received, plan=None):
            """Discard only an unexecuted request, keeping the required node alive."""
            nonlocal phase, goal_msg, request, request_receipt, sent, stamp
            if owns_control or phase not in ('waiting', 'planning'):
                raise RuntimeError('cannot recover an executing request as a pending goal')
            rejected = dict(reason=cause, phase=phase, stamp=rospy.Time.now().to_sec(),
                            goal=coordinates(received[0].pose.position) if received and hasattr(received[0], 'pose') else None,
                            goal_receipt=dict(received[2], wait_elapsed=time.monotonic()-received[1]) if received else None,
                            odom_max_age=odom_max_age, odom_warn_age=odom_warn_age,
                            cloud_max_age=cloud_max_age,
                            range_limits=range_limits,
                            last_input_ages=dict(input_ages), input_timing=dict(input_timing))
            if plan is not None:
                rejected.update(requested_body=request['target_body'],
                                planner_final_body=coordinates(plan.final_target),
                                planner_local_body=coordinates(plan.local_target),
                                occupied_goal_adjusted=plan.occupied_goal_adjusted,
                                goal_backtrack_m=plan.goal_backtrack_m,
                                final_segment=plan.final_segment, request_stamp=stamp)
                rospy.logwarn('Rejected plan, world body XYZ: requested=%s, planner final=%s, local=%s',
                              rejected['requested_body'], rejected['planner_final_body'],
                              rejected['planner_local_body'])
            rejected_goals.append(rejected)
            with data_lock:
                # Preserve a newer goal received concurrently with this rejection.
                if data.get('goal') is received:
                    data.pop('goal', None)
                data.pop('active_stamp', None)
                data.pop('plan', None)
                data.pop('cmd', None)
            phase = 'waiting'
            status_pub.publish(phase)
            goal_msg = request = request_receipt = sent = stamp = None
            log_dir = PROJECT / 'runtime' / 'logs'
            log_dir.mkdir(parents=True, exist_ok=True)
            (log_dir / 'scan_navigation_last_rejection.json').write_text(json.dumps(rejected))
            rospy.logwarn('Goal rejected: %s. Executor remains waiting; submit a fresh goal to retry.', cause)

        def expire_pending(now, received):
            cause = None
            if phase == 'waiting' and received and now-received[1] > goal_wait_timeout:
                cause = 'goal input wait timed out (%.3g s)' % goal_wait_timeout
            elif phase == 'planning' and now-sent > 10.:
                cause = 'planning timed out (10 s)'
            if cause:
                if owns_control:
                    raise ValueError(cause + ('; '+last_wait_error if last_wait_error else ''))
                reject_pending(cause + ('; '+last_wait_error if last_wait_error else ''), received)
                return True
            return False

        rospy.logwarn('Mode 3: %s; automatic execution after goal and trajectory checks; '
                      'waiting for a world-frame ground goal or waypoints (no execute confirmation).',
                      'user-enabled SDK' if enable_motion else 'shadow (no SDK)')
        rospy.loginfo('Command limits: XY norm %.3f m/s, yaw %.3f rad/s.', *limits)
        rospy.loginfo('Odometry age thresholds: warn=%.3fs, max=%.3fs; arrival timeout remains 0.400s.',
                      odom_warn_age, odom_max_age)
        rospy.loginfo('LIO cloud age threshold: max=%.3fs; arrival timeout remains 0.700s.', cloud_max_age)
        rospy.loginfo('Arrival check: %s, XY <%.3fm, Z %s, stable hold=0.400s. '
                      'Trajectory start: XY <%.3fm, Z <%.3fm. Plan targets: XY <%.3fm, Z <%.3fm.',
                      arrival_axes, BODY_XY_M, f'<{BODY_Z_M:.3f}m' if check_goal_height else 'disabled',
                      BODY_XY_M, BODY_Z_M, PLAN_XY_M, PLAN_Z_M)
        rospy.loginfo('Fixed caps (0=off): route XY=%.3fm, route 3D=%.3fm, trial displacement=%.3fm; '
                      'planning horizon=%.3fm.', range_limits['max_goal_xy'], range_limits['max_goal_distance'],
                      range_limits['max_trial_displacement'], horizon)
        rospy.loginfo('Tracking checks: %s', monitor_params)
        try:
            if fresh_goal_required:
                # Discard requests queued during cleanup. A failed task may only
                # be followed by a newly stamped goal submitted after release.
                with data_lock:
                    data.pop('goal', None)
                    newest_goal_stamp = max(newest_goal_stamp, rospy.Time.now().to_sec())
                    fresh_goal_required = False
            with data_lock:
                data['turn_idle'] = True
            status_pub.publish('waiting')
            while not stop.is_set() and not rospy.is_shutdown():
                time.sleep(.02)
                if stop.is_set() or rospy.is_shutdown():
                    break
                now = time.monotonic()
                if phase != 'tracking':
                    enable_pub.publish(False)
                elif last_enable_sent is not None and now-last_enable_sent > .25:
                    # A slow SDK send or scheduler stall must not silently re-enable a
                    # controller which has already discarded its trajectory.
                    max_enable_gap = max(max_enable_gap, now-last_enable_sent)
                    raise ValueError('executor heartbeat gap %.3fs exceeds controller 0.250s; trajectory must be restarted'
                                     % (now-last_enable_sent))
                if phase == 'waiting' and turns:
                    pending = data.get('turn')
                    if pending and pending.ready:
                        turn_job = pending
                        turn = RelativeTurn(pending.angle, limits[1], *turn_gains)
                        request = dict(kind='relative_turn', angle_rad=pending.angle,
                                       action_id=pending.id, stamp=pending.stamp)
                        phase = 'turn_precheck'
                        status_pub.publish(phase)
                if data.get('emergency'):
                    raise ValueError('planner emergency stop')
                if data.get('competing_path'):
                    raise ValueError('another source published /initial_path')
                if 'unexpected_input' in data:
                    raise ValueError('unexpected publisher for '+data['unexpected_input'])
                # Hold the FSM reference clock while planning. During execution keep its
                # existing yaw freeze in step with the closed-loop tracker.
                frozen = data.get('frozen')
                yaw_hold = frozen and now-frozen[1] <= .25 and frozen[0].data
                freeze_pub.publish(phase != 'tracking' or bool(yaw_hold))
                if phase == 'tracking' and yaw_hold:
                    expires += max(0., now-previous_tick)
                previous_tick = now
                if turn_job and turn_job.cancel.is_set():
                    raise TurnFailure('turn cancelled')
                received = data.get('goal')
                if received and received[2]['error']:
                    if owns_control or phase == 'tracking':
                        raise ValueError(received[2]['error'])
                    reject_pending(received[2]['error'], received)
                    continue
                if expire_pending(now, received):
                    continue
                if not all(k in data for k in required):
                    if turn_job:
                        raise TurnFailure('missing feedback for turn')
                    if owns_control or phase == 'tracking':
                        raise ValueError('missing feedback')
                    last_wait_error = 'missing feedback: '+', '.join(k for k in required if k not in data)
                    rospy.logwarn_throttle(2., 'Goal processing paused; %s', last_wait_error)
                    continue
                odom, ot = data['odom']
                cloud, ct = data['cloud']
                ros_now = rospy.Time.now().to_sec()
                input_ages = dict(odometry=ros_now-odom.header.stamp.to_sec(),
                                  cloud=ros_now-cloud.header.stamp.to_sec())
                input_timing = dict(ros_now=ros_now, odometry_stamp=odom.header.stamp.to_sec(),
                                    cloud_stamp=cloud.header.stamp.to_sec(),
                                    odometry_arrival_gap=now-ot, cloud_arrival_gap=now-ct)
                err = measurement_error(ros_now, [('odometry', odom.header.stamp.to_sec(), odom_max_age),
                                                  ('lidar', cloud.header.stamp.to_sec(), cloud_max_age)])
                if now-ot > .4 or now-ct > .7 or odom.header.frame_id != 'world' or cloud.header.frame_id != 'world' or not cloud.width*cloud.height:
                    err = 'missing fresh world-frame localization or cloud'
                body = coordinates(odom.pose.pose.position)
                q = odom.pose.pose.orientation
                if not all(math.isfinite(v) for v in (*body, q.x, q.y, q.z, q.w)):
                    err = 'nonfinite odometry'
                if enable_motion:
                    state, st = data['state']
                    last_sdk_posture = sdk_posture(state, ros_now)
                    (keys, axes), rt = data['remote']
                    err = err or feedback_error(now, [('sport', st, .25), ('remote', rt, .25)],
                                                keys, axes, state.body_height, state.imu_state.rpy)
                    if not all(math.isfinite(v) for v in state.position):
                        err = 'nonfinite SDK position'
                last_wait_error = err
                if err and not turn_job:
                    if owns_control or phase == 'tracking':
                        raise ValueError(err)
                    rospy.logwarn_throttle(2., 'Goal processing paused; waiting for fresh localization: %s', err)
                    continue
                if not err and input_ages['odometry'] > odom_warn_age:
                    rospy.logwarn_throttle(2., 'Localization latency warning: odometry age %.3fs exceeds '
                                          'warning %.3fs but is within max %.3fs; this warning does not pause tracking.',
                                          input_ages['odometry'], odom_warn_age, odom_max_age)
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                if phase == 'tracking':
                    aligning = enable_motion and yaw_hold and settled is None
                    monitor.observe(now, input_timing['odometry_stamp'], body, yaw,
                                    state.position if enable_motion else body,
                                    paused=bool(yaw_hold) or settled is not None,
                                    heading_yaw=state.imu_state.rpy[2] if aligning else None)
                    keep_tracker_enabled()
                if turn_job:
                    # Pair the frame and its receipt times even if a callback arrives mid-check.
                    with data_lock:
                        snapshot = data.get('clearance')
                        received_ros = data.get('clearance_received')
                        arrivals = tuple(clearance_arrivals)
                    tick = time.monotonic()
                    stamp_now = rospy.Time.now().to_sec()
                    check = turn_timing(phase, snapshot, received_ros, arrivals, tick, stamp_now, input_timing)
                    turn_job.checks.append(check)
                    if err:
                        raise TurnFailure(err)

                    # Never consume a tracker Twist or unfreeze SCAN during a turn.
                    measured = world_yaw(q)
                    if enable_motion:
                        sdk_yaw = state.imu_state.rpy[2]
                        rate = state.imu_state.gyroscope[2]
                        if not math.isfinite(rate) or not 0 <= tick-st <= MAX_STATE_AGE:
                            raise TurnFailure('invalid or stale SDK IMU')
                        if phase in ('turn_precheck', 'turn_ready'):
                            if abs(rate) > RATE_TOLERANCE or not math.hypot(*state.velocity[:2]) <= .05:
                                raise TurnFailure('not stationary before turn')

                    stale_lio = stamp_now - min(input_timing['odometry_stamp'],
                                                input_timing['cloud_stamp']) > MAX_MAP_AGE
                    if phase in ('turn_precheck', 'turn_ready'):
                        # Retry from the top of the loop. Cancel, remote takeover, SDK
                        # feedback and stationary checks remain live on every tick.
                        if phase == 'turn_precheck':
                            if tick >= turn_job.deadline or not 0 <= stamp_now-turn_job.stamp < PRECHECK_TIMEOUT:
                                raise TurnFailure('turn expired before precheck')
                        else:
                            if tick-switched_at >= POST_SWITCH_TIMEOUT:
                                raise TurnFailure('no fresh post-switch feedback')
                            if min(st, rt, ot) <= switched_at or not snapshot or snapshot[1] <= switched_at:
                                ready_sample = None
                                check['waiting_for'] = 'post-switch feedback'
                                continue
                        try:
                            check_sweep(snapshot, tick, stamp_now, body, measured, turn.sweep_angle())
                            if stale_lio:
                                raise TurnMapPending('stale LIO or cloud for turn')
                        except TurnMapPending as pending:
                            ready_sample = None
                            check['waiting_for'] = str(pending)
                            rospy.logwarn_throttle(1., 'Stationary turn check waiting: %s', pending)
                            continue
                        if not enable_motion:
                            reason = 'sweep clear (preview only, no SDK)'
                            resume = preview = True
                            break
                    if phase == 'turn_precheck':
                        if turn_job.cancel.is_set() or stop.is_set() or rospy.is_shutdown():
                            raise TurnFailure('turn cancelled before control')
                        phase = 'acquiring_control'
                        status_pub.publish(phase)
                        owns_control = True  # release even if the RPC outcome is ambiguous
                        if call_sport('SwitchJoystick', False) != 0:
                            raise TurnFailure('SDK control switch failed')
                        switched_at = time.monotonic()
                        phase = 'turn_ready'
                        status_pub.publish(phase)
                        continue
                    if phase == 'turn_ready':
                        # Recheck the map on the actual first-command tick. A frame
                        # can expire between the yaw anchor and this control tick.
                        if ready_sample is None:
                            ready_sample = (tick, st, sdk_yaw, tuple(state.position), tuple(body), measured)
                            continue
                        turn.start(*ready_sample)
                        phase = 'rotating'
                        status_pub.publish(phase)
                    if stale_lio:
                        raise TurnFailure('stale LIO or cloud for turn')
                    omega = turn.step(tick, st, sdk_yaw, rate, state.position, body)
                    # SDK yaw is relative. Anchor it at the original world heading.
                    # Also include the arc between the delayed LIO and current estimate.
                    heading = turn.heading + turn.rotated
                    gap = wrap(heading - measured)
                    if abs(gap) > .20 + max(0., input_ages['odometry'])*limits[1]:
                        raise TurnFailure('SDK and LIO heading disagreement')
                    check_sweep(snapshot, tick, stamp_now, body, measured, gap)
                    check_sweep(snapshot, tick, stamp_now, body, heading, turn.sweep_angle())
                    samples.append(dict(stamp=stamp_now, sdk_yaw=sdk_yaw, odom_yaw=measured,
                                        rotated_rad=turn.rotated, remaining_rad=turn.remaining,
                                        gyro_z=rate, cmd=[0., 0., omega]))
                    if turn_job.cancel.is_set() or stop.is_set() or rospy.is_shutdown():
                        raise TurnFailure('turn cancelled')
                    if turn.done:
                        reason = 'relative turn reached'
                        turn_complete = resume = True
                        break
                    if call_sport('Move', 0., 0., omega) != 0:
                        raise TurnFailure('SDK turn command failed')
                    if last_progress is None or tick-last_progress >= .2:
                        turn_job.handle.publish_feedback(turns.feedback(
                            rotated_rad=turn.rotated, remaining_rad=turn.remaining,
                            angular_velocity=omega))
                        last_progress = tick
                    continue
                new_goal = phase == 'waiting' and received is not None
                if received and goal_msg is not None and received[0] != goal_msg:
                    if not same_goal(received[0], goal_msg):
                        # Preemption never splices a new task onto an enabled tracker.
                        # Recheck again after the release, against the updated body pose.
                        try:
                            route_reference(body, received[0], height, horizon, range_limits, bounds)
                        except ValueError as exc:
                            if owns_control or phase != 'planning':
                                raise
                            reject_pending(str(exc), received)
                            continue
                        replacement = received
                        reason = 'superseded by a newer goal'
                        resume = True
                        break
                    goal_msg = received[0]  # Same-XYZ retries cannot restart a task.
                if new_goal or phase == 'replanning_after_control':
                    if new_goal:
                        goal_msg = received[0]
                        # The immutable receipt stores validation at callback time.
                        # Internal waiting must not age an already accepted goal out.
                        request_receipt = dict(received[2], wait_elapsed=now-received[1])
                    try:
                        request = route_reference(body, goal_msg, height, horizon, range_limits, bounds)
                    except ValueError as exc:
                        if owns_control:
                            raise
                        reject_pending(str(exc), received)
                        continue
                    if (path_pub.get_num_connections() < 2 or not subs['plan'].get_num_connections()
                            or not freeze_pub.get_num_connections()):
                        raise ValueError('planner path/reference connection missing')
                    path = reference_path(request, rospy.Time.now())
                    stamp = path.header.stamp.to_sec()
                    if last_path_stamp is not None and stamp <= last_path_stamp:
                        raise ValueError('nonincreasing reference clock')
                    last_path_stamp = stamp
                    sent = time.monotonic()
                    with data_lock:
                        data.pop('plan', None)
                        data['active_stamp'] = path.header.stamp
                    phase = 'planning'
                    status_pub.publish(phase)
                    path_pub.publish(path)
                    continue
                if phase == 'waiting':
                    continue

                candidate = data.get('plan')
                if candidate and candidate[1] >= sent:
                    plan = candidate[0]
                    spline = plan.spline
                    start_stamp = spline.start_time.to_sec()
                    if spline.traj_id != last_id:
                        if (not stamp <= start_stamp or not -.1 <= ros_now-start_stamp <= .5
                                or spline.traj_id <= last_id):
                            raise ValueError('obsolete or reordered trajectory')
                        try:
                            duration, destination, start_error = validate_plan(
                                plan, body, request, rolling=(phase == 'tracking' and last_id >= 0))
                            if not inside(bounds, body):
                                raise TrackingViolation('bounds', 'measured body outside trial_bounds_xy')
                            if not inside(bounds, destination):
                                raise TrackingViolation('bounds', 'effective destination outside trial_bounds_xy')
                            curve = Track([coordinates(p) for p in spline.pos_pts],
                                          spline.knots, spline.order, bounds)
                        except (GoalMismatch, TrackingViolation) as exc:
                            # Both first plans and post-takeover replans use 'planning'.
                            # Never rearm after takeover or during shadow tracking.
                            if owns_control or phase != 'planning':
                                raise
                            reject_pending(str(exc), received, plan)
                            continue
                        if stop.is_set() or rospy.is_shutdown():
                            break
                        if phase == 'planning' and enable_motion and not owns_control:
                            # SwitchJoystick waits for a reply; do it while the tracker
                            # is disabled, BEFORE forwarding any executable trajectory.
                            phase = 'acquiring_control'
                            status_pub.publish(phase)
                            enable_pub.publish(False)
                            owns_control = True  # restore even on an ambiguous RPC result
                            rospy.logwarn('Preparing SDK control with tracker disabled; will replan from fresh localization.')
                            if call_sport('SwitchJoystick', False):
                                raise ValueError('SDK control switch failed')
                            if stop.is_set() or rospy.is_shutdown():
                                break
                            if call_sport('Move', 0., 0., 0.):
                                raise ValueError('SDK hold failed')
                            # Do not use the pre-RPC body pose, feedback, command or
                            # curve. The next loop checks all fresh inputs and builds
                            # a new reference from the current body pose.
                            with data_lock:
                                data.pop('active_stamp', None)
                                data.pop('plan', None)
                                data.pop('cmd', None)
                            phase = 'replanning_after_control'
                            continue
                        # Pin the effective endpoint only on the plan actually
                        # forwarded, never on the preview before SDK takeover.
                        if effective_target is None:
                            effective_target = destination
                            goal_backtrack_m = plan.goal_backtrack_m
                            if plan.occupied_goal_adjusted:
                                rospy.logwarn('Occupied goal fallback: requested=%s, effective=%s, '
                                              'backtrack=%.4fm (max %.3fm).',
                                              request['target_body'], effective_target,
                                              goal_backtrack_m, MAX_GOAL_BACKTRACK_M)
                        elif (distance(destination, effective_target) > 1e-6
                              or abs(plan.goal_backtrack_m - goal_backtrack_m) > 1e-6):
                            raise GoalMismatch('planner changed the effective goal during tracking')
                        last_id = spline.traj_id
                        if not accepted_pub.get_num_connections() or not subs['frozen'].get_num_connections():
                            raise ValueError('trajectory tracker disconnected')
                        expires = now + duration
                        if final_segment and not plan.final_segment:
                            raise ValueError('planner regressed from final segment')
                        final_segment = plan.final_segment
                        local_target = coordinates(plan.local_target)
                        if start_error['exceeds_tolerance']:
                            rospy.logwarn('Rolling trajectory %s start offset: XY=%.4fm, Z=%.4fm (warning only)',
                                          last_id, start_error['xy_m'], start_error['z_m'])
                            feedback('start_offset', request_receipt['stamp'], traj_id=last_id,
                                     xy_m=start_error['xy_m'], z_m=start_error['z_m'])
                        rospy.loginfo('SCAN trajectory %s, local=%s, final=%s, terminal=%s',
                                      last_id, local_target, effective_target, final_segment)
                        delivery_stamp = rospy.Time.now().to_sec()
                        monitor.accept(delivery_stamp, last_id, curve)
                        if phase == 'planning':
                            phase = 'tracking'
                            status_pub.publish(phase)
                            # One clock and origin per task, shared by all rolling plans.
                            begin = now
                            monitor.observe(now, input_timing['odometry_stamp'], body, yaw,
                                            state.position if enable_motion else body, paused=True)
                            keep_tracker_enabled()
                            rospy.logwarn('Automatic tracking started: body goal %s, traj %s, motion=%s.',
                                          effective_target, last_id, enable_motion)
                        forwarded = time.monotonic()
                        accepted_pub.publish(spline)
                        accepted_curves.append(dict(traj_id=last_id, stamp=ros_now, order=spline.order,
                                                    delivery_stamp=delivery_stamp,
                                                    start_error=start_error, spline_stamp=start_stamp,
                                                    odometry_stamp=input_timing['odometry_stamp'],
                                                    request_stamp=stamp, local_target=local_target,
                                                    final_segment=final_segment,
                                                    knots=list(spline.knots),
                                                    points=[coordinates(p) for p in spline.pos_pts]))
                if phase != 'tracking':
                    continue
                if not frozen or now-frozen[1] > .25:
                    raise ValueError('tracker feedback stale')

                target = effective_target
                within_goal = final_segment and at_goal(body, target, check_height=check_goal_height)
                requested_xy, requested_z = position_error(body, request['target_body'])
                last_goal_error = dict(stamp=ros_now, body=list(body), target_body=list(target),
                                       requested_xy_m=requested_xy, requested_z_m=requested_z,
                                       xy_m=math.hypot(target[0]-body[0], target[1]-body[1]),
                                       z_m=abs(target[2]-body[2]), within_tolerance=within_goal)
                if within_goal:
                    settled = now if settled is None else settled
                    last_goal_error['settled_for_s'] = now-settled
                    if now-settled >= .4:
                        destination_label = 'occupied goal fallback' if goal_backtrack_m else 'goal'
                        axes = 'XYZ' if check_goal_height else 'XY (height check disabled)'
                        reason = f'{destination_label} reached in {axes}'
                        arrival_result = 'reached'
                        resume = True
                        break
                else:
                    settled = None
                    last_goal_error['settled_for_s'] = 0.
                    if now > expires:
                        if not final_segment:
                            raise ValueError('rolling trajectory expired without a fresh successor')
                        # Final arrival miss ends this task. A missing rolling
                        # successor, invalid plan or system fault still aborts.
                        reason = ('trajectory expired before %s arrival: XY error %.3fm, Z error %.3fm '
                                  '(height check=%s)' % (arrival_axes, last_goal_error['xy_m'],
                                                        last_goal_error['z_m'], check_goal_height))
                        arrival_result = 'not_reached'
                        resume = True
                        break
                command = data.get('cmd')
                if not command or command[1] < forwarded:
                    if now-forwarded > .25:
                        raise ValueError('no fresh tracking command')
                    # If already controlling, do not leave a previous command applied.
                    if owns_control and call_sport('Move', 0., 0., 0.):
                        raise ValueError('SDK hold failed')
                    continue
                cmd, cmd_time = command
                if now-cmd_time > .25:
                    raise ValueError('controller command stale')
                v = limited((cmd.linear.x, cmd.linear.y, cmd.angular.z), limits)
                if within_goal:
                    v = (0., 0., 0.)
                sample = dict(time=now-begin, stamp=ros_now, odom=body, odom_yaw=yaw, cmd=v,
                              traj_id=last_id, yaw_hold=bool(yaw_hold),
                              tracking=dict(monitor.latest),
                              odometry_age=ros_now-odom.header.stamp.to_sec(),
                              cloud_age=ros_now-cloud.header.stamp.to_sec(),
                              remaining=distance(body, target))
                if enable_motion:
                    sample.update(sdk_position=list(state.position), sdk_yaw=state.imu_state.rpy[2],
                                  sdk_roll=last_sdk_posture['rpy_rad'][0],
                                  sdk_pitch=last_sdk_posture['rpy_rad'][1],
                                  sdk_body_height_m=last_sdk_posture['body_height_m'])
                samples.append(sample)
                if stop.is_set() or rospy.is_shutdown():
                    break
                if enable_motion:
                    if not owns_control:
                        raise ValueError('SDK control was not prepared before tracking')
                    if stop.is_set() or data.get('emergency') or call_sport('Move', *v):
                        raise ValueError('stopped or SDK send failed')
        except TrackingViolation as exc:
            tracking_failure = exc.kind
            reason = str(exc)
            # Re-arm only after the existing cleanup confirms release. A new
            # request must arrive after this failure, never during cleanup.
            resume = exc.recoverable
            if resume:
                rospy.logwarn('Ending current goal: %s', reason)
            else:
                rospy.logerr('Tracking aborted: %s', reason)
        except TurnFailure as exc:
            resume = True  # release failure below overrides this
            reason = str(exc)
            rospy.logwarn('Relative turn ended: %s', reason)
        except Exception as exc:
            resume = False
            reason = str(exc)
            rospy.logerr('Trial ended: %s', reason)
        finally:
            with data_lock:
                data['turn_idle'] = False
            if not rospy.is_shutdown():
                try:
                    enable_pub.publish(False)
                    status_pub.publish('releasing')
                except Exception as exc:
                    resume = False
                    rospy.logerr('Tracker disable failed: %s', exc)
            with data_lock:
                data.pop('active_stamp', None)
                data.pop('plan', None)
                data.pop('cmd', None)
            if owns_control:
                released = False
                for _ in range(3):
                    try:
                        call_sport('Move', 0., 0., 0.)
                    except Exception as exc:
                        rospy.logerr('Zero velocity error %s', exc)
                    try:
                        stopped = call_sport('StopMove') == 0
                        rospy.logwarn('StopMove acknowledged: %s', stopped)
                    except Exception as exc:
                        stopped = False
                        rospy.logerr('Stop error %s', exc)
                    try:
                        restored = call_sport('SwitchJoystick', True) == 0
                        rospy.logwarn('Remote restore acknowledged: %s', restored)
                        if stopped and restored:
                            released = True
                            break
                    except Exception as exc:
                        rospy.logerr('Remote restore error %s', exc)
                    time.sleep(.05)
                if not released:
                    resume = False
                    reason += ' / SDK stop or remote restore unconfirmed'
            if turn_job:
                if turn_job.cancel.is_set() or stop.is_set() or rospy.is_shutdown():
                    turn_complete = preview = False
                    reason = 'turn cancelled / ' + reason
                with data_lock:
                    data.pop('turn', None)
                    # Do not replay a delayed XYZ request after a turn.
                    newest_goal_stamp = max(newest_goal_stamp, rospy.Time.now().to_sec())
                    turns.last_stamp = max(turns.last_stamp, newest_goal_stamp)
                turns.finish(turn_job, turn, reason, owns_control, released,
                             bool(turn_complete and released and resume), preview and resume)
                request.update(rotated_rad=turn.rotated, remaining_rad=turn.remaining,
                               preview_only=preview, control_acquired=owns_control,
                               turn_checks=list(turn_job.checks))
                if turn_job.checks:
                    rospy.loginfo('%s', timing_summary(turn_job.checks[-1]))
            if not rospy.is_shutdown():
                freeze_pub.publish(True)
            if tracking_failure and not rospy.is_shutdown():
                feedback('tracking_failure', request_receipt['stamp'], kind=tracking_failure,
                         reason=reason, release_confirmed=released, tracking=monitor.latest,
                         recoverable=resume and not stop.is_set())
            if arrival_result and not rospy.is_shutdown():
                feedback('arrival', request_receipt['stamp'], result=arrival_result, traj_id=last_id,
                         xy_m=last_goal_error['xy_m'], z_m=last_goal_error['z_m'],
                         check_goal_height=check_goal_height, adjusted=bool(goal_backtrack_m),
                         release_confirmed=released)
            log_dir = PROJECT / 'runtime' / 'logs'
            trace_dir = log_dir / 'navigation_trials'
            trace_dir.mkdir(parents=True, exist_ok=True)
            payload = json.dumps(dict(reason=reason, goal=request, enable_motion=enable_motion,
                                      arrival_result=arrival_result, release_confirmed=released,
                                      effective_target_body=effective_target,
                                      occupied_goal_adjusted=bool(goal_backtrack_m),
                                      goal_backtrack_m=goal_backtrack_m,
                                      max_goal_backtrack_m=MAX_GOAL_BACKTRACK_M,
                                      execution_policy='automatic_after_validation',
                                      check_goal_height=check_goal_height,
                                      arrival_check=dict(axes=arrival_axes, xy_tolerance_m=BODY_XY_M,
                                                         z_tolerance_m=BODY_Z_M if check_goal_height else None,
                                                         hold_s=.4),
                                      trajectory_start_check=dict(xy_tolerance_m=BODY_XY_M, z_tolerance_m=BODY_Z_M,
                                                                  initial_action='reject', rolling_action='warn_only'),
                                      plan_target_check=dict(xy_tolerance_m=PLAN_XY_M, z_tolerance_m=PLAN_Z_M),
                                      last_goal_error=last_goal_error,
                                      last_sdk_posture=last_sdk_posture,
                                      odom_max_age=odom_max_age, odom_warn_age=odom_warn_age,
                                      cloud_max_age=cloud_max_age,
                                      range_limits=range_limits, displacement_limit=displacement_limit,
                                      tracking_checks=monitor_params, tracking_failure=tracking_failure,
                                      last_tracking=dict(monitor.latest),
                                      goal_receipt=request_receipt, goal_wait_timeout=goal_wait_timeout,
                                      speed_limits=dict(max_vxy=limits[0], max_vyaw=limits[1]),
                                      last_input_ages=input_ages,
                                      input_timing=input_timing, rejected_goals=list(rejected_goals),
                                      max_enable_gap_s=max_enable_gap, sdk_calls=list(sdk_calls),
                                      trace_dropped=dict(samples=samples.dropped, sdk_calls=sdk_calls.dropped,
                                                         accepted_curves=accepted_curves.dropped),
                                      accepted_curves=list(accepted_curves), samples=list(samples)))
            if request or rejected_goals or not (log_dir / 'scan_navigation_tracking.json').exists():
                (trace_dir / ('trial_'+str(time.time_ns())+'.json')).write_text(payload)
                (log_dir / 'scan_navigation_tracking.json').write_text(payload)
            rospy.logwarn('TRIAL ENDED: %s', reason)
        if resume and not stop.is_set() and not rospy.is_shutdown():
            if turn_job:
                return None
            if arrival_result == 'not_reached' or tracking_failure:
                fresh_goal_required = True
            with data_lock:
                current = data.get('goal')
                if current and current is not replacement and (current[2]['error'] or same_goal(current[0], goal_msg)):
                    data.pop('goal', None)
            return None
        return reason

    reason = 'shutdown'
    while not stop.is_set() and not rospy.is_shutdown():
        result = run_trial()
        if result is not None:
            reason = result
            break
    if not rospy.is_shutdown():
        status_pub.publish('stopped')
    rospy.signal_shutdown(reason)


if __name__ == '__main__':
    main()
