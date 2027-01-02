"""Task-scoped XYZ supervision. No ROS, SDK or motion output."""
import math
from collections import deque

from scan_goal_geometry import sample_spline


DEFAULTS = dict(track_error_xy_m=.75, track_error_hold_s=.50,
                progress_min_m=.10, progress_timeout_s=12., progress_min_yaw_rad=.05,
                odom_jump_margin_m=.35, odom_jump_margin_rad=.35)


def settings(get_param):
    params = {key: float(get_param('~'+key, default)) for key, default in DEFAULTS.items()}
    for key, value in params.items():
        if not math.isfinite(value) or value <= 0:
            raise ValueError(key + ' must be finite and positive')
    if params['progress_min_yaw_rad'] > math.pi:
        raise ValueError('progress_min_yaw_rad must not exceed pi')
    bounds = get_param('~trial_bounds_xy', 'off')
    if bounds == 'off':
        params['trial_bounds_xy'] = None
    else:
        try:
            xmin, xmax, ymin, ymax = limits = tuple(map(float, bounds.split(',')))
            if not all(map(math.isfinite, limits)) or not (xmin < xmax and ymin < ymax):
                raise ValueError
        except (AttributeError, ValueError):
            raise ValueError('trial_bounds_xy requires off or xmin,xmax,ymin,ymax in world metres')
        params['trial_bounds_xy'] = limits
    return params


class TrackingViolation(ValueError):
    """Only persistent tracking misses may rearm after acknowledged release."""
    def __init__(self, kind, message):
        super().__init__(message)
        self.kind = kind
        self.recoverable = kind in ('off_path', 'no_progress')


def inside(bounds, point):
    return bounds is None or (bounds[0] <= point[0] <= bounds[1]
                              and bounds[2] <= point[1] <= bounds[3])


def _extrema(f0, f1, f2, f3):
    # A cubic knot span evaluated at 0, 1/3, 2/3 and 1. Solve in units of 1/3.
    a = (f3-3*f2+3*f1-f0)/6
    b = (f2-2*f1+f0)/2-3*a
    c = f1-f0-a-b
    if abs(a) < 1e-12:
        roots = [-c/(2*b)] if abs(b) > 1e-12 else []
    else:
        d = b*b-3*a*c
        roots = [] if d < 0 else [(-b+sign*math.sqrt(d))/(3*a) for sign in (-1,1)]
    for t in roots:
        if 0 < t < 3:
            yield ((a*t+b)*t+c)*t+f0


class Track:
    """XY arc and nearest segment on the actual spline, not its control polygon."""
    def __init__(self, points, knots, order, bounds=None):
        # Six subintervals per span also supply the four samples for extrema.
        samples = sample_spline(points, knots, order, per_span=6)['samples']
        if bounds:
            for i in range(0, len(samples)-1, 6):
                for axis in (0, 1):
                    lo, hi = bounds[2*axis:2*axis+2]
                    v = [samples[i+j][axis] for j in (0, 2, 4, 6)]
                    if not all(lo-1e-9 <= x <= hi+1e-9 for x in (*v, *_extrema(*v))):
                        raise TrackingViolation('bounds', 'planned body curve outside trial_bounds_xy')
        self.segments = []
        s = 0.
        for a, b in zip(samples, samples[1:]):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length = math.hypot(dx, dy)
            if length > 1e-9:
                self.segments.append((a, dx/length, dy/length, length, s))
                s += length
        if not self.segments:
            raise TrackingViolation('invalid_curve', 'no horizontal tracking direction')

    def project(self, position):
        best, arc = math.inf, 0.
        x, y = position[:2]
        for a, ux, uy, length, start in self.segments:
            dx, dy = x-a[0], y-a[1]
            along = max(0., min(length, dx*ux + dy*uy))
            err2 = (dx-along*ux)**2 + (dy-along*uy)**2
            if err2 < best:
                best, arc = err2, start+along
        return math.sqrt(best), arc


class TrackingMonitor:
    def __init__(self, params, speed_limits, radius, motion):
        self.params = params
        self.speed, self.yaw_rate = speed_limits
        self.radius, self.motion = radius, motion
        self.origin = self.previous = self.off_since = None
        self.curves = deque()
        self.progress = self.mark = self.stalled_s = 0.
        self.heading_anchor = None
        self.heading_mark = self.heading_stalled_s = 0.
        self.latest = {}

    def accept(self, forwarded_ros, traj_id, curve):
        # Use the plan that was active when the odometry was acquired. Keep
        # earlier curves only until the delayed localization has caught up.
        self.curves.append((forwarded_ros, traj_id, curve))

    def observe(self, now, stamp, body, yaw, position, paused, *, heading_yaw=None):
        # 'body' is always world LIO. 'position' is SDK in live mode for
        # the independent optional start radius. Never mix their coordinates.
        if self.origin is None:
            self.origin = tuple(position)
        radius = math.dist(self.origin, position)
        self.latest.update(odom_stamp=stamp, body=body, radius_m=radius)
        if self.radius and radius > self.radius:
            raise TrackingViolation('radius', 'mission displacement exceeds %.3f m' % self.radius)
        if not inside(self.params['trial_bounds_xy'], body):
            raise TrackingViolation('bounds', 'measured body outside trial_bounds_xy')

        if self.previous:
            old_stamp, old_body, old_yaw, old_now = self.previous
            dt = stamp-old_stamp
            step = math.dist(body, old_body)
            angle = abs(math.atan2(math.sin(yaw-old_yaw), math.cos(yaw-old_yaw)))
            if dt < 0 or (dt == 0 and (step > 1e-6 or angle > 1e-6)):
                raise TrackingViolation('odom_jump', 'inconsistent odometry timestamp')
            if dt == 0:
                return
            # Account for irregular source intervals, not the 50 Hz executor loop.
            self.latest.update(step_m=step, step_rad=angle, dt_s=dt)
            if (step > self.params['odom_jump_margin_m'] + 2*self.speed*dt or
                    angle > self.params['odom_jump_margin_rad'] + 2*self.yaw_rate*dt):
                raise TrackingViolation('odom_jump', 'odometry jump %.3f m, %.3f rad in %.3f s'
                                        % (step, angle, dt))

        while len(self.curves) > 1 and self.curves[1][0] <= stamp:
            self.curves.popleft()
        _, traj_id, curve = self.curves[0]
        error, arc = curve.project(body)
        if error > self.params['track_error_xy_m']:
            if self.off_since is None:
                self.off_since = stamp
        else:
            self.off_since = None
        off_s = 0. if self.off_since is None else stamp-self.off_since

        if self.previous and heading_yaw is not None:
            # During XYZ heading alignment the path clock is frozen. Count
            # actual SDK yaw excursion, never a command or accumulated jitter.
            # Keep the high-water mark across hold toggles until XY advances.
            if self.heading_anchor is None:
                self.heading_anchor = heading_yaw
            delta = heading_yaw-self.heading_anchor
            excursion = abs(math.atan2(math.sin(delta), math.cos(delta)))
            self.heading_stalled_s += max(0., now-old_now)
            if excursion >= self.heading_mark+self.params['progress_min_yaw_rad']:
                self.heading_mark = excursion
                self.heading_stalled_s = 0.
        elif self.previous and not paused:
            # Project both observations on the same curve, even across a replan.
            # Switching reference, reversing or oscillating cannot renew the timer
            # on its own. Bound arc jumps at self-intersections by actual motion.
            _, prev_arc = curve.project(old_body)
            chord = math.dist(body[:2], old_body[:2])
            self.progress += min(chord, max(-chord, arc-prev_arc))
            self.stalled_s += max(0., now-old_now)
            if self.progress >= self.mark+self.params['progress_min_m']:
                self.mark = self.progress
                self.stalled_s = 0.
                self.heading_anchor = None
                self.heading_mark = self.heading_stalled_s = 0.
        self.previous = (stamp, tuple(body), yaw, now)
        self.latest.update(traj_id=traj_id, error_xy_m=error, off_path_s=off_s,
                           progress_mode='heading' if heading_yaw is not None else ('paused' if paused else 'path'),
                           progress_m=self.progress, no_progress_s=self.stalled_s,
                           heading_progress_rad=self.heading_mark,
                           no_heading_progress_s=self.heading_stalled_s)
        if off_s >= self.params['track_error_hold_s']:
            raise TrackingViolation('off_path', 'off path %.3f m for %.3f s' % (error, off_s))
        # A stationary shadow run intentionally does not follow the commands.
        if self.motion and self.stalled_s >= self.params['progress_timeout_s']:
            raise TrackingViolation('no_progress', 'no path progress for %.3f s' % self.stalled_s)
        if self.motion and self.heading_stalled_s >= self.params['progress_timeout_s']:
            raise TrackingViolation('no_progress', 'no heading progress for %.3f s' % self.heading_stalled_s)
