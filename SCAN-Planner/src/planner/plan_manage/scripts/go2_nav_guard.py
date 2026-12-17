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
from scan_goal_geometry import distance, goal_reference, reference_path, sample_spline, xyz


def feedback_error(now, stamps, keys, axes, height, rpy):
    for name, stamp, limit in stamps:
        if stamp is None or now-stamp > limit: return name+' stale'
    if keys or any(not math.isfinite(v) or abs(v)>.12 for v in axes): return 'remote takeover'
    if not all(math.isfinite(v) for v in [height]+list(rpy)) or height<.2 or max(abs(v) for v in rpy[:2])>.3: return 'posture guard'
    return None
def measurement_error(now_ros, stamps):
    """Arrival freshness alone cannot detect queued, obsolete localization."""
    for name, stamp, limit in stamps:
        if not math.isfinite(stamp) or stamp<=0:
            return name+' invalid acquisition timestamp'
        age=now_ros-stamp
        if not math.isfinite(age) or age < -.1 or age > limit:
            return name+' acquisition age %.3fs outside [-0.1, %.3f]s'%(age,limit)
    return None

def limited(v, limits):
    if len(v)!=3 or not all(math.isfinite(x) for x in v): raise ValueError('invalid command')
    if len(limits)!=3 or not all(math.isfinite(b) and b>0 for b in limits): raise ValueError('invalid speed limits')
    return tuple(max(-b,min(b,x)) for x,b in zip(v,limits))

def motion_error(history, window=4.0):
    if len(history)<2 or history[-1]['time']-history[0]['time']<window:
        return None
    first=history[0]
    translation_requested=all(math.hypot(*p['cmd'][:2])>.05 for p in history)
    turn_requested=all(abs(p['cmd'][2])>.15 for p in history)
    if translation_requested:
        progress=max(math.hypot(p[key][0]-first[key][0],p[key][1]-first[key][1])
                     for p in history for key in ('odom','sdk_position'))
        if progress<.015:
            return 'translation stalled: command present but <1.5cm motion in 4s'
    if turn_requested:
        progress=max(abs(math.atan2(math.sin(p[key]-first[key]),math.cos(p[key]-first[key])))
                     for p in history for key in ('odom_yaw','sdk_yaw'))
        if progress<.02:
            return 'rotation stalled: command present but <0.02rad motion in 4s'
    return None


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


def route_reference(body, msg, height, horizon, limits):
    points = goal_points(msg)
    return trial_reference(body, points[-1], height, horizon, limits['max_goal_xy'],
                           limits['max_goal_distance'], via=points[:-1])


def at_goal(body, target, check_height=True):
    if not all(math.isfinite(v) for v in (*body, *target)):
        return False
    return (math.hypot(target[0]-body[0], target[1]-body[1]) < .15
            and (not check_height or abs(target[2]-body[2]) < .08))


def validate_spline(msg, body, request, max_radius=3.5, local_target=None):
    # A rolling horizon moves with the measured body, never with an old command.
    points = [coordinates(p) for p in msg.pos_pts]
    if any(distance(p, body) > max_radius for p in points):
        raise ValueError('trajectory leaves local trial area')
    if any(a >= b for a, b in zip(msg.knots, msg.knots[1:])):
        raise ValueError('tracker requires strictly increasing SCAN knots')
    # Evaluate the actual curve endpoints; uniform spline control points can extend past them.
    curve = sample_spline(points, msg.knots, msg.order, count=2)
    expected = request['target_body'] if local_target is None else local_target
    if distance(curve['start'], body) > .15 or not at_goal(curve['end'], expected):
        raise ValueError('trajectory start or endpoint does not match this local goal')
    return curve['duration_s']


def validate_plan(plan, body, request):
    """Verify SCAN's synchronized local and final body targets independently."""
    if plan.emergency:
        raise ValueError('planner emergency stop')
    final = xyz(coordinates(plan.final_target))
    local = xyz(coordinates(plan.local_target))
    if not at_goal(final, request['target_body']):
        raise ValueError('planner changed the requested final goal')
    if plan.final_segment and not at_goal(local, request['target_body']):
        raise ValueError('incorrect final segment target')
    if not plan.final_segment and distance(local, body) < .1:
        raise ValueError('degenerate rolling target')
    # getLocalTarget samples the reference discretely. Allow a bounded overshoot
    # and the end control points of a non-clamped cubic beyond the local goal.
    horizon = request['horizon_m']
    if distance(local, body) > horizon + .5:
        raise ValueError('local target outside SCAN horizon margin')
    return validate_spline(plan.spline, body, request, horizon + .7,
                           request['target_body'] if plan.final_segment else local)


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

    rospy.init_node('go2_nav_guard', disable_signals=True)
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
    limits = tuple(float(rospy.get_param('~'+key, default)) for key, default in
                   (('max_vx', .5), ('max_vy', .4), ('max_vyaw', .8)))
    limited((0., 0., 0.), limits)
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
            if key == 'goal' and not info['error']:
                if info['stamp'] <= newest_goal_stamp:
                    return  # Retransmitted/latched requests cannot restart a finished task.
                newest_goal_stamp = info['stamp']
            if key == 'plan':
                if msg.request_stamp != data.get('active_stamp'):
                    return
                if msg.emergency:
                    data['emergency'] = True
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
    status_pub = rospy.Publisher('/scan_navigation/status', String, queue_size=1, latch=True)
    def observe_path(msg):
        if msg._connection_header.get('callerid') != rospy.get_name():
            data['competing_path'] = True
    subs['path'] = rospy.Subscriber('/initial_path', RosPath, observe_path, queue_size=1)
    path_pub = rospy.Publisher('/initial_path', RosPath, queue_size=1)
    accepted_pub = rospy.Publisher('/scan_navigation/accepted_bspline', Bspline, queue_size=1)
    freeze_pub = rospy.Publisher('/planning/go2_execution_frozen', Bool, queue_size=1)
    enable_pub = rospy.Publisher('/scan_navigation/tracking_enabled', Bool, queue_size=1, latch=True)

    client = None
    if enable_motion:
        client, sdk_handles = connect_sport(cache)
    required = ('odom', 'cloud', 'remote', 'state') if enable_motion else ('odom', 'cloud')

    def run_trial():
        nonlocal last_path_stamp
        boot = time.monotonic()
        goal_msg = request = request_receipt = None
        sent = stamp = forwarded = expires = begin = settled = idle = None
        origin = None
        last_id = -1
        history = deque()
        samples = []
        accepted_curves = []
        rejected_goals = deque(maxlen=32)
        input_ages = {}
        input_timing = {}
        last_goal_error = None
        last_wait_error = None
        owns_control = False
        phase = 'waiting'
        reason = 'shutdown'
        resume = False
        final_segment = False
        displacement_limit = None
        replacement = None
        previous_tick = boot
        last_enable_sent = None
        max_enable_gap = 0.
        sdk_calls = []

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
                    raise ValueError('guard heartbeat gap %.3fs exceeds controller 0.250s; trajectory must be restarted' % gap)
            enable_pub.publish(True)
            last_enable_sent = sent_now

        def reject_pending(cause, received):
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
            rejected_goals.append(rejected)
            with data_lock:
                # Preserve a newer goal received concurrently with this rejection.
                if data.get('goal') is received:
                    data.pop('goal', None)
                data.pop('active_stamp', None)
                data.pop('plan', None)
            phase = 'waiting'
            status_pub.publish(phase)
            goal_msg = request = request_receipt = sent = stamp = None
            log_dir = PROJECT / 'runtime' / 'logs'
            log_dir.mkdir(parents=True, exist_ok=True)
            (log_dir / 'scan_navigation_last_rejection.json').write_text(json.dumps(rejected))
            rospy.logwarn('Goal rejected: %s. Guard remains waiting; submit a fresh goal to retry.', cause)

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
        rospy.loginfo('Odometry age thresholds: warn=%.3fs, max=%.3fs; arrival timeout remains 0.400s.',
                      odom_warn_age, odom_max_age)
        rospy.loginfo('LIO cloud age threshold: max=%.3fs; arrival timeout remains 0.700s.', cloud_max_age)
        rospy.loginfo('Arrival check: %s; XY tolerance=0.150m, Z check=%s, stable hold=0.400s. '
                      'Planning and spline endpoint validation remain XYZ.', arrival_axes, check_goal_height)
        rospy.loginfo('Fixed caps (0=off): route XY=%.3fm, route 3D=%.3fm, trial displacement=%.3fm; '
                      'planning horizon=%.3fm.', range_limits['max_goal_xy'], range_limits['max_goal_distance'],
                      range_limits['max_trial_displacement'], horizon)
        try:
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
                    raise ValueError('guard heartbeat gap %.3fs exceeds controller 0.250s; trajectory must be restarted'
                                     % (now-last_enable_sent))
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
                received = data.get('goal')
                if received and received[2]['error']:
                    if owns_control or phase == 'tracking':
                        raise ValueError(received[2]['error'])
                    reject_pending(received[2]['error'], received)
                    continue
                if expire_pending(now, received):
                    continue
                if not all(k in data for k in required):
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
                    (keys, axes), rt = data['remote']
                    err = err or feedback_error(now, [('sport', st, .25), ('remote', rt, .25)],
                                                keys, axes, state.body_height, state.imu_state.rpy)
                    if not all(math.isfinite(v) for v in state.position):
                        err = 'nonfinite SDK position'
                last_wait_error = err
                if err:
                    if owns_control or phase == 'tracking':
                        raise ValueError(err)
                    rospy.logwarn_throttle(2., 'Goal processing paused; waiting for fresh localization: %s', err)
                    continue
                if input_ages['odometry'] > odom_warn_age:
                    rospy.logwarn_throttle(2., 'Localization latency warning: odometry age %.3fs exceeds '
                                          'warning %.3fs but is within max %.3fs; this warning does not pause tracking.',
                                          input_ages['odometry'], odom_warn_age, odom_max_age)
                if phase == 'tracking':
                    keep_tracker_enabled()
                new_goal = phase == 'waiting' and received is not None
                if received and goal_msg is not None and received[0] != goal_msg:
                    if not same_goal(received[0], goal_msg):
                        # Preemption never splices a new task onto an enabled tracker.
                        # Recheck again after the release, against the updated body pose.
                        route_reference(body, received[0], height, horizon, range_limits)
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
                        request = route_reference(body, goal_msg, height, horizon, range_limits)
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
                        duration = validate_plan(plan, body, request)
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
                        last_id = spline.traj_id
                        if not accepted_pub.get_num_connections() or not subs['frozen'].get_num_connections():
                            raise ValueError('trajectory tracker disconnected')
                        expires = now + duration
                        if final_segment and not plan.final_segment:
                            raise ValueError('planner regressed from final segment')
                        final_segment = plan.final_segment
                        local_target = coordinates(plan.local_target)
                        rospy.loginfo('SCAN trajectory %s, local=%s, final=%s, terminal=%s',
                                      last_id, local_target, request['target_body'], final_segment)
                        if phase == 'planning':
                            phase = 'tracking'
                            status_pub.publish(phase)
                            # One clock and origin per task, shared by all rolling plans.
                            begin = now
                            displacement_limit = max(3.7, request['distance_m'] + 1.)
                            if range_limits['max_trial_displacement']:
                                displacement_limit = min(displacement_limit, range_limits['max_trial_displacement'])
                            origin = tuple(state.position) if enable_motion else body
                            keep_tracker_enabled()
                            rospy.logwarn('Automatic tracking started: body goal %s, traj %s, motion=%s.',
                                          request['target_body'], last_id, enable_motion)
                        forwarded = time.monotonic()
                        accepted_pub.publish(spline)
                        accepted_curves.append(dict(traj_id=last_id, stamp=ros_now, order=spline.order,
                                                    request_stamp=stamp, local_target=local_target,
                                                    final_segment=final_segment,
                                                    knots=list(spline.knots),
                                                    points=[coordinates(p) for p in spline.pos_pts]))
                if phase != 'tracking':
                    continue
                if not frozen or now-frozen[1] > .25:
                    raise ValueError('tracker feedback stale')

                if now-begin > 60:
                    raise ValueError('mission tracking timeout (60 s)')
                if distance(origin, state.position if enable_motion else body) > displacement_limit:
                    raise ValueError('mission displacement exceeds %.3f m' % displacement_limit)
                target = request['target_body']
                within_goal = final_segment and at_goal(body, target, check_height=check_goal_height)
                last_goal_error = dict(stamp=ros_now, body=list(body), target_body=list(target),
                                       xy_m=math.hypot(target[0]-body[0], target[1]-body[1]),
                                       z_m=abs(target[2]-body[2]), within_tolerance=within_goal)
                if within_goal:
                    settled = now if settled is None else settled
                    last_goal_error['settled_for_s'] = now-settled
                    if now-settled >= .4:
                        reason = ('goal reached in XYZ' if check_goal_height
                                  else 'goal reached in XY (height check disabled)')
                        resume = True
                        break
                else:
                    settled = None
                    last_goal_error['settled_for_s'] = 0.
                    if now > expires:
                        if not final_segment:
                            raise ValueError('rolling trajectory expired without a fresh successor')
                        raise ValueError('trajectory expired before %s arrival: XY error %.3fm, Z error %.3fm '
                                         '(height check=%s)' % (arrival_axes, last_goal_error['xy_m'],
                                                               last_goal_error['z_m'], check_goal_height))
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
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                sample = dict(time=now-begin, stamp=ros_now, odom=body, odom_yaw=yaw, cmd=v,
                              traj_id=last_id, yaw_hold=bool(yaw_hold),
                              odometry_age=ros_now-odom.header.stamp.to_sec(),
                              cloud_age=ros_now-cloud.header.stamp.to_sec(),
                              remaining=distance(body, request['target_body']))
                if enable_motion:
                    sample.update(sdk_position=list(state.position), sdk_yaw=state.imu_state.rpy[2])
                    history.append(sample)
                    while len(history)>1 and sample['time']-history[1]['time']>=4.:
                        history.popleft()
                    stalled = motion_error(history)
                    if stalled:
                        raise ValueError(stalled)
                samples.append(sample)
                if stop.is_set() or rospy.is_shutdown():
                    break
                if enable_motion:
                    if not owns_control:
                        raise ValueError('SDK control was not prepared before tracking')
                    if stop.is_set() or data.get('emergency') or call_sport('Move', *v):
                        raise ValueError('stopped or SDK send failed')
                if max(abs(x) for x in v) < .001 and not within_goal:
                    idle = now if idle is None else idle
                    if now-idle > 1.:
                        raise ValueError('controller stopped before XYZ arrival')
                else:
                    idle = None
        except Exception as exc:
            reason = str(exc)
            rospy.logerr('Trial ended: %s', reason)
        finally:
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
            if not rospy.is_shutdown():
                freeze_pub.publish(True)
            log_dir = PROJECT / 'runtime' / 'logs'
            trace_dir = log_dir / 'navigation_trials'
            trace_dir.mkdir(parents=True, exist_ok=True)
            payload = json.dumps(dict(reason=reason, goal=request, enable_motion=enable_motion,
                                      execution_policy='automatic_after_validation',
                                      check_goal_height=check_goal_height,
                                      arrival_check=dict(axes=arrival_axes, xy_tolerance_m=.15,
                                                         z_tolerance_m=.08 if check_goal_height else None,
                                                         hold_s=.4),
                                      last_goal_error=last_goal_error,
                                      odom_max_age=odom_max_age, odom_warn_age=odom_warn_age,
                                      cloud_max_age=cloud_max_age,
                                      range_limits=range_limits, displacement_limit=displacement_limit,
                                      goal_receipt=request_receipt, goal_wait_timeout=goal_wait_timeout,
                                      speed_limits=limits, last_input_ages=input_ages,
                                      input_timing=input_timing, rejected_goals=list(rejected_goals),
                                      max_enable_gap_s=max_enable_gap, sdk_calls=sdk_calls,
                                      accepted_curves=accepted_curves, samples=samples))
            if request or rejected_goals or not (log_dir / 'scan_navigation_tracking.json').exists():
                (trace_dir / ('trial_'+str(time.time_ns())+'.json')).write_text(payload)
                (log_dir / 'scan_navigation_tracking.json').write_text(payload)
            rospy.logwarn('TRIAL ENDED: %s', reason)
        if resume and not stop.is_set() and not rospy.is_shutdown():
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
