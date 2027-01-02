"""Shared geometry for the mode-3 local goal interface (world frame, metres)."""
import bisect
import math


def xyz(value):
    if len(value) != 3 or not all(math.isfinite(float(v)) for v in value):
        raise ValueError('Expected three finite coordinates')
    return [float(v) for v in value]


def distance(a, b):
    return math.sqrt(sum((x-y)**2 for x, y in zip(a, b)))


def goal_reference(start_body, goal, body_height, height_reference, max_distance):
    """Use None for rolling navigation. Static checks pass an explicit local radius."""
    start, goal = xyz(start_body), xyz(goal)
    if not math.isfinite(body_height) or body_height <= 0:
        raise ValueError('Invalid planner body_height')
    if max_distance is not None and (not math.isfinite(max_distance) or max_distance <= 0):
        raise ValueError('Invalid local trial range')
    if height_reference not in ('ground', 'body'):
        raise ValueError('Goal height must be ground or body')
    target_body = list(goal)
    if height_reference == 'ground':
        target_body[2] += body_height
    length = math.dist(start, target_body)
    # SCAN uses Eigen's squared norm when interpolating the reference.
    if not math.isfinite(length * length) or length < .15:
        raise ValueError('Goal distance must be at least 0.15m with a finite squared norm')
    if max_distance is not None and length > max_distance:
        raise ValueError('Goal distance %.3fm outside local trial [0.15, %.3f]m' % (length, max_distance))
    # pathCallback adds body_height to BOTH endpoints. Convert exactly once.
    ground = [start[:], target_body[:]]
    for p in ground:
        p[2] -= body_height
    return {'frame': 'world', 'start_body': start, 'target_body': target_body,
            'ground_endpoints': ground, 'body_height': body_height,
            'goal_height_reference': height_reference, 'distance_m': length,
            'intermediate_waypoints': 0}


def fresh_result(sent_stamp, reference_stamp, spline_stamp):
    return (all(math.isfinite(v) for v in (sent_stamp, reference_stamp, spline_stamp))
            and sent_stamp > 0 and sent_stamp <= reference_stamp <= spline_stamp)


def sample_spline(points, knots, degree, count=101, *, per_span=None):
    points, knots = [xyz(p) for p in points], [float(t) for t in knots]
    if degree != 3 or len(points) < 4 or len(knots) != len(points) + degree + 1:
        raise ValueError('Invalid cubic B-spline dimensions')
    if not all(math.isfinite(t) for t in knots) or any(a > b for a, b in zip(knots, knots[1:])):
        raise ValueError('Invalid B-spline knots')
    low, high = knots[degree], knots[len(points)]
    if high <= low or count < 2:
        raise ValueError('Invalid B-spline duration or sample count')
    if per_span is None:
        times = (low + (high-low)*step/(count-1) for step in range(count))
    else:
        # Cover short knot spans too. The executor caches this once per plan.
        if per_span < 1:
            raise ValueError('Invalid samples per span')
        times = [knots[i] + (knots[i+1]-knots[i])*j/per_span
                 for i in range(degree, len(points)) for j in range(per_span)] + [high]
    result = []
    for t in times:
        k = min(len(points)-1, max(degree, bisect.bisect_right(knots, t)-1))
        d = [p[:] for p in points[k-degree:k+1]]
        for r in range(1, degree+1):
            for j in range(degree, r-1, -1):
                i = k-degree+j
                denom = knots[i+degree-r+1] - knots[i]
                alpha = (t-knots[i])/denom if denom else 0.0
                d[j] = [(1-alpha)*a + alpha*b for a, b in zip(d[j-1], d[j])]
        result.append(xyz(d[degree]))
    return {'duration_s': high-low, 'samples': result,
            'start': result[0], 'end': result[-1],
            'z_range': [min(p[2] for p in result), max(p[2] for p in result)]}


def reference_path(request, stamp):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    message = Path()
    message.header.frame_id = request['frame']
    message.header.stamp = stamp
    for point in request['ground_endpoints']:
        pose = PoseStamped()
        pose.header = message.header
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = point
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    return message
