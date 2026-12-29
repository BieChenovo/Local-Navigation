"""Signed relative-turn control and admission. Only the executor calls the SDK."""
import math
import threading
import time
from collections import deque

TURN = '/scan_navigation/turn'
CLEARANCE = TURN + '_clearance'
MAX_MAP_AGE = .35
PRECHECK_TIMEOUT = 2.
POST_SWITCH_TIMEOUT = .5
MAX_STATE_AGE = .15
TOLERANCE = math.radians(3)
SETTLE_TIME = .30
RATE_TOLERANCE = .06
MAX_DRIFT = .10


class TurnFailure(ValueError):
    """End this action, then wait for a fresh request after confirmed release."""


class TurnMapPending(TurnFailure):
    """Only a stationary precheck may wait for the next observation."""


def turn_timing(phase, snapshot, receipt_ros, arrivals, now, ros_now, inputs):
    """Record the exact frame being checked. Never substitute publication time for capture."""
    recent = [t for t in arrivals if 0 <= now-t <= 2.]
    span = recent[-1]-recent[0] if recent else 0.
    row = dict(phase=phase, checked=ros_now, limit_s=MAX_MAP_AGE,
               odom_stamp=inputs['odometry_stamp'], cloud_stamp=inputs['cloud_stamp'],
               map_hz=(len(recent)-1)/span if span > 0 else None)
    if snapshot:
        msg, receipt = snapshot
        row.update(fused_cloud_stamp=msg.header.stamp.to_sec(), pose_stamp=msg.pose_stamp.to_sec(),
                   fusion_finished=msg.fusion_stamp.to_sec(), check_started=msg.check_started_stamp.to_sec(),
                   published=msg.published_stamp.to_sec(), received=receipt_ros,
                   receipt_age=now-receipt)
    return {k: None if isinstance(v, float) and not math.isfinite(v) else v for k, v in row.items()}


def timing_summary(row):
    """Human-readable action status. Preserve the stable action result reason."""
    def ms(value, age=False):
        if value is None:
            return '—'
        warning = '（超时）' if age and value > MAX_MAP_AGE else ''
        return f'{value*1000:.1f}{warning}'

    def elapsed(end, start):
        if not row.get(end) or not row.get(start):
            return '—'
        return ms(row[end] - row[start], age=end == 'checked')

    hz = row['map_hz']
    rate = '样本不足' if hz is None else f'{hz:.1f} Hz'
    return (f"转向时延 [{row['phase']}] 数据年龄（ms，上限 {MAX_MAP_AGE*1000:.0f}）"
            f" LIO 位姿 {elapsed('checked','odom_stamp')}，点云 {elapsed('checked','cloud_stamp')}，"
            f"图内点云 {elapsed('checked','fused_cloud_stamp')}，图内位姿 {elapsed('checked','pose_stamp')}，"
            f"收到图后 {ms(row.get('receipt_age'), age=True)}，近 2 s 帧间估计 {rate}。"
            f"\n分段（ms）采集到融合完成 {elapsed('fusion_finished','fused_cloud_stamp')}，"
            f"等待检查 {elapsed('check_started','fusion_finished')}，"
            f"检查到发布 {elapsed('published','check_started')}，传输到回调 {elapsed('received','published')}。")


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def validate_angle(angle):
    if not math.isfinite(angle) or not TOLERANCE < abs(angle) <= math.tau:
        raise TurnFailure('relative angle must exceed 3 degrees and be at most 360 degrees')


def world_yaw(q):
    if abs(math.hypot(q.w, q.x, q.y, q.z) - 1.) > .01:
        raise TurnFailure('invalid world orientation')
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
    if not math.isfinite(yaw):
        raise TurnFailure('invalid world yaw')
    return yaw


def check_sweep(snapshot, now, ros_now, body, start, angle):
    """Check every world-degree bin on the signed arc, including both endpoints."""
    if snapshot is None:
        raise TurnMapPending('missing SCAN turn map')
    msg, receipt = snapshot
    if (msg.header.frame_id != 'world' or len(msg.state) != 360 or
            not math.isfinite(now-receipt) or now < receipt):
        raise TurnFailure('invalid SCAN turn map')
    stamps = (msg.header.stamp.to_sec(), msg.pose_stamp.to_sec())
    if any(not math.isfinite(ros_now-stamp) or stamp <= 0 or ros_now-stamp < -.1 for stamp in stamps):
        raise TurnFailure('invalid map or body timestamp')
    if now-receipt > MAX_MAP_AGE:
        raise TurnMapPending('stale SCAN turn map receipt')
    if any(ros_now-stamp > MAX_MAP_AGE for stamp in stamps):
        raise TurnMapPending('stale map or body pose')
    if not math.dist(body, (msg.center.x, msg.center.y, msg.center.z)) <= .06:
        raise TurnFailure('map centre differs from body position')
    direction = 1 if angle >= 0 else -1
    first = math.floor(direction * math.degrees(start))
    last = math.ceil(direction * math.degrees(start + angle))
    uncertainty = None
    for i in range(first, last + 1):
        heading = (direction * i) % 360
        state = msg.state[heading]
        if state != msg.CLEAR:
            reason = {msg.UNKNOWN: 'unobserved area', msg.BLOCKED: 'collision',
                      msg.OUTSIDE: 'outside map'}.get(state, 'invalid map bin')
            message = 'turn blocked: %s at world yaw %d deg' % (reason, heading)
            if state == msg.BLOCKED:
                raise TurnFailure(message)
            uncertainty = uncertainty or message
    if uncertainty:
        raise TurnFailure(uncertainty)


class RelativeTurn:
    """Integrate successive SDK yaw samples, never command an automatic reversal."""
    def __init__(self, angle, limit, kp=1.5, acceleration=2.):
        validate_angle(angle)
        if not all(math.isfinite(x) and x > 0 for x in (limit, kp, acceleration)):
            raise ValueError('invalid turn limits')
        self.angle, self.limit = angle, min(limit, 1.)
        self.kp, self.acceleration = kp, acceleration
        self.rotated = self.command = 0.
        self.started = self.settled = None
        self.done = False

    def sweep_angle(self):
        # Include the settling band past the requested heading without
        # changing the requested command or reversing after a small overshoot.
        return self.remaining + math.copysign(TOLERANCE, self.angle)

    @property
    def remaining(self):
        return self.angle - self.rotated

    def start(self, now, stamp, yaw, position, body, heading):
        self.started = self.last_tick = self.progress_time = now
        self.last_stamp, self.yaw = stamp, yaw
        self.position, self.body, self.heading = tuple(position), tuple(body), heading
        self.progress = 0.

    def step(self, now, stamp, yaw, rate, position, body):
        dt = now - self.last_tick
        if not 0 < dt <= .20 or not 0 <= now - stamp <= MAX_STATE_AGE:
            raise TurnFailure('SDK feedback or turn loop stale')
        if now - self.started > 6. + 2.*abs(self.angle)/self.limit:
            raise TurnFailure('turn timeout')
        if not all(math.isfinite(x) for x in (yaw, rate, *position, *body)):
            raise TurnFailure('invalid turn feedback')
        if (math.dist(self.position[:2], position[:2]) > MAX_DRIFT or
                math.dist(self.body[:2], body[:2]) > MAX_DRIFT):
            raise TurnFailure('unexpected XY displacement during turn')
        elapsed = stamp - self.last_stamp
        delta = wrap(yaw - self.yaw)
        if elapsed < 0 or elapsed > MAX_STATE_AGE or abs(delta) > .05 + 2.5*elapsed:
            raise TurnFailure('discontinuous SDK yaw')
        self.rotated += delta
        self.last_stamp, self.yaw, self.last_tick = stamp, yaw, now
        sign = 1 if self.angle > 0 else -1
        if sign * self.rotated < -TOLERANCE:
            raise TurnFailure('wrong turn direction')
        if sign * self.remaining < -TOLERANCE:
            raise TurnFailure('turn overshoot')
        if abs(self.remaining) <= TOLERANCE:
            self.command = 0.
            if abs(rate) > RATE_TOLERANCE:
                self.settled = None
            elif self.settled is None:
                self.settled = stamp
            self.done = self.settled is not None and stamp - self.settled >= SETTLE_TIME
        else:
            self.settled = None
            if sign * (self.rotated - self.progress) >= .02:
                self.progress_time, self.progress = now, self.rotated
            elif now - self.progress_time > 2.:
                raise TurnFailure('rotation stalled')
            speed = min(self.limit, self.kp*abs(self.remaining),
                        math.sqrt(2*self.acceleration*abs(self.remaining)))
            change = self.acceleration*dt
            self.command += max(-change, min(change, sign*speed - self.command))
        return self.command


class TurnServer:
    """Action callbacks only reserve/cancel a task. The main loop owns all motion."""
    def __init__(self, ros, motion, data, lock, stop):
        import actionlib
        from scan_planner.msg import TurnAction, TurnFeedback, TurnResult
        self.ros, self.motion, self.data, self.lock, self.stop = ros, motion, data, lock, stop
        self.result, self.feedback = TurnResult, TurnFeedback
        self.last_stamp = ros.Time.now().to_sec()
        self.server = actionlib.ActionServer(TURN, TurnAction, self.goal, self.cancel,
                                             auto_start=False)
        self.server.start()

    def goal(self, handle):
        goal, identity = handle.get_goal(), handle.get_goal_id()
        stamp = identity.stamp.to_sec()
        try:
            validate_angle(goal.angle_rad)
            if goal.enable_motion != self.motion:
                raise TurnFailure('motion mode mismatch')
            received = time.monotonic()
            age = self.ros.Time.now().to_sec() - stamp
            if not identity.id or not 0 <= age <= PRECHECK_TIMEOUT:
                raise TurnFailure('expired or invalid turn request')
            with self.lock:
                if stamp <= self.last_stamp:
                    raise TurnFailure('duplicate or stale turn request')
                self.last_stamp = stamp
                if (not self.data.get('turn_idle') or self.stop.is_set() or
                        'goal' in self.data or 'turn' in self.data):
                    raise TurnFailure('executor busy')
                # Do not call actionlib while holding the executor cache lock.
                job = TurnJob(handle, identity.id, stamp, goal.angle_rad, received + PRECHECK_TIMEOUT - age)
                self.data['turn'] = job
                self.data['turn_idle'] = False
        except TurnFailure as exc:
            handle.set_rejected(self.result(reason=str(exc)), str(exc))
            return
        handle.set_accepted()
        job.ready = True

    def cancel(self, handle):
        identity = handle.get_goal_id().id
        with self.lock:
            job = self.data.get('turn')
            if job and job.id == identity:
                job.cancel.set()

    def finish(self, job, controller, reason, acquired, released, success, preview):
        result = self.result(success=success, preview_only=preview,
                             control_acquired=acquired, release_confirmed=bool(released),
                             rotated_rad=controller.rotated, final_error_rad=controller.remaining,
                             reason=reason)
        text = reason
        if job.checks:
            text += '\n' + timing_summary(job.checks[-1])
        if success or preview:
            job.handle.set_succeeded(result, text)
        elif job.cancel.is_set() and (not acquired or released):
            job.handle.set_canceled(result, text)
        else:
            job.handle.set_aborted(result, text)


class TurnJob:
    def __init__(self, handle, identity, stamp, angle, deadline):
        self.handle, self.id, self.stamp, self.angle = handle, identity, stamp, angle
        self.deadline = deadline
        self.checks = deque(maxlen=1024)
        self.ready = False
        self.cancel = threading.Event()
