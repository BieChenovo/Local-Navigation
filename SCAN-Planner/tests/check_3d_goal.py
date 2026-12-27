#!/usr/bin/env python3
"""Inspect or submit ONE world-frame 3D goal to the isolated planning-only master.

The current mode-3 API requires a Path. Its two endpoints are generated from
fresh LIO and the goal; no intermediate route or stair geometry is supplied.
This program never starts drivers/controllers or uses the Unitree SDK.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
import xmlrpc.client

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / "tools"))
from scan_goal_geometry import distance, fresh_result, goal_reference, reference_path, sample_spline, xyz

MASTER = 'http://127.0.0.1:11334'


def check_graph(state, own_name=''):
    pubs, subs, _ = state
    nodes = {n for _, names in pubs + subs for n in names}
    forbidden = ('closed_loop_controller', 'open_loop_controller',
                 'go2_navigation_executor', 'go2_nav_guard', 'cmdvel_relay')
    bad = [n for n in nodes if any(k in n.lower() for k in forbidden)]
    velocity = [(t, ns) for t, ns in pubs if t.endswith('/cmd_vel') and ns]
    if bad or velocity:
        raise ValueError('Planning master has execution nodes or velocity publishers: %r' % (bad + velocity))
    other_goals = [n for t, names in pubs if t == '/initial_path' for n in names if n != own_name]
    if other_goals:
        raise ValueError('Another source is publishing planning goals: ' + repr(other_goals))
    readers = []
    for topic, names in subs:
        if topic == '/planning/bspline':
            readers.extend(n for n in names if n != own_name)
    allowed = ('/record_', '/rostopic_', '/foxglove_bridge')
    unexpected = [n for n in readers if not n.startswith(allowed)]
    if unexpected:
        raise ValueError('Review unexpected B-spline subscribers before planning: ' + repr(unexpected))
    if not any(t == '/initial_path' and '/scan_planner_node' in ns for t, ns in subs):
        raise ValueError('SCAN is not listening for mode-3 planning input')
    return {'velocity_publishers': velocity, 'bspline_readers': readers}


def check_age(now, acquisition, arrival_age, label):
    values = (now, acquisition, arrival_age)
    if not all(math.isfinite(v) for v in values) or acquisition <= 0:
        raise ValueError(label + ': invalid timestamp')
    if not -.1 <= now - acquisition <= .5 or not 0 <= arrival_age <= .8:
        raise ValueError(label + ': stale or future-dated input')


def check_region(request, low, high, sensor, ray_limit):
    low, high, sensor = xyz(low), xyz(high), xyz(sensor)
    if any(a >= b for a,b in zip(low,high)) or not math.isfinite(ray_limit) or ray_limit <= 0:
        raise ValueError('Invalid map bounds or ray limit')
    for point in (request['start_body'], request['target_body']):
        if any(not a < x < b for a,x,b in zip(low,point,high)):
            raise ValueError('Endpoint outside current sliding map')
        if distance(point,sensor) > ray_limit:
            raise ValueError('Endpoint outside current ray-update distance')


def lidar_origin(imu_position, imu_orientation_xyzw, translation, need_extrinsic=True):
    position, offset = xyz(imu_position), xyz(translation)
    q = [float(v) for v in imu_orientation_xyzw]
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError('Invalid IMU orientation')
    norm = math.sqrt(sum(v*v for v in q))
    if norm < 1e-6:
        raise ValueError('Invalid IMU quaternion norm')
    if not need_extrinsic:
        return position
    x,y,z,w = [v/norm for v in q]
    rotated = [(1-2*(y*y+z*z))*offset[0] + 2*(x*y-z*w)*offset[1] + 2*(x*z+y*w)*offset[2],
               2*(x*y+z*w)*offset[0] + (1-2*(x*x+z*z))*offset[1] + 2*(y*z-x*w)*offset[2],
               2*(x*z-y*w)*offset[0] + 2*(y*z+x*w)*offset[1] + (1-2*(x*x+y*y))*offset[2]]
    return [a+b for a,b in zip(position,rotated)]


def verify_device():
    root = PROJECT.parent
    if PROJECT != Path('/home/unitree/yichenwang/SCAN-Planner') or PROJECT.resolve() != PROJECT:
        raise RuntimeError('Run live checks inside the Go2 personal SCAN project')
    cfg = json.loads((root/'workspace/config/workspace.json').read_text())
    if cfg['device'] != 'Go2-EDU_1' or Path('/etc/machine-id').read_text().strip() != cfg['machine_id']:
        raise RuntimeError('Device identity mismatch')
    for name in ('/home/unitree/AGENTS.md', '/home/unitree/go2-lab/docs/DEVICE_GUIDE.md'):
        if hashlib.sha256(Path(name).read_bytes()).hexdigest() != cfg['remote_rules_sha256'][name]:
            raise RuntimeError('Read changed device rules before proceeding: ' + name)
    (root/'AGENTS.md').read_text()
    return cfg


class TimeoutTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        c = super().make_connection(host)
        c.timeout = 4
        return c


def rpc(master, method, *args):
    code, message, value = getattr(master, method)('/yichenwang_goal_check', *args)
    if code != 1:
        raise RuntimeError(message)
    return value


def live_check(args):
    cfg = verify_device()
    if os.environ.get('ROS_DISTRO') != 'noetic':
        raise RuntimeError('Source tools/go2_mapping_env.bash in a ROS1 Noetic terminal')
    if os.environ.get('ROS_MASTER_URI', '').rstrip('/') != MASTER:
        raise RuntimeError('Set ROS_MASTER_URI=' + MASTER)
    if os.environ.get('ROS_HOSTNAME') != '127.0.0.1' or os.environ.get('ROS_IP'):
        raise RuntimeError('Set ROS_HOSTNAME=127.0.0.1 and unset ROS_IP')
    master = xmlrpc.client.ServerProxy(MASTER, transport=TimeoutTransport())
    # Check master BEFORE init_node; an offline robot must not cause an endless registration wait.
    rpc(master, 'getPid')
    if rpc(master, 'getParam', '/scan_planner_node/fsm/navi_mode') != 3:
        raise RuntimeError('Start the existing planning-only navi_mode=3 entry')
    check_graph(rpc(master, 'getSystemState'))
    import rospy
    from nav_msgs.msg import Odometry, Path as RosPath
    from sensor_msgs.msg import PointCloud2
    from visualization_msgs.msg import Marker
    from scan_planner.msg import Bspline
    rospy.init_node('yichenwang_goal_check', anonymous=True)
    latest, arrival = {}, {}
    def cache(msg, key):
        latest[key] = msg
        arrival[key] = time.monotonic()
    subs = [rospy.Subscriber(t, typ, cache, key, queue_size=1, buff_size=12000000)
            for t, typ, key in [('/LIO/odom_vehicle', Odometry, 'body'),
                                ('/LIO/clouds_lidar', PointCloud2, 'cloud'),
                                ('/grid_map/sliding_map_bbox', Marker, 'bounds'),
                                # The extrinsic debug topic is only emitted by the depth path.
                                # Match the LiDAR map's origin using its real IMU pose input.
                                ('/LIO/odom_imu', Odometry, 'sensor'),
                                ('/planning/bspline', Bspline, 'spline')]]
    reference_sub = rospy.Subscriber('/scan_planner_node/global_list', Marker, cache,
                                     'reference_ack', queue_size=1)
    subs.extend([reference_sub, rospy.Subscriber('/scan_planner_node/goal_point', Marker, cache,
                                               'goal_marker', queue_size=1)])
    def input_snapshot():
        for key in ('body', 'cloud', 'bounds', 'sensor'):
            if key not in latest:
                raise ValueError('Missing input: ' + key)
        body, cloud, bounds, sensor = (latest[k] for k in ('body', 'cloud', 'bounds', 'sensor'))
        now = rospy.Time.now().to_sec()
        for key, msg in (('body', body), ('cloud', cloud), ('bounds', bounds), ('sensor', sensor)):
            if msg.header.frame_id != 'world':
                raise ValueError('Expected world frame for ' + key)
            check_age(now, msg.header.stamp.to_sec(), time.monotonic()-arrival[key], key)
        if not cloud.width * cloud.height or len(bounds.points) < 8:
            raise ValueError('Empty cloud or invalid map bounds')
        p = body.pose.pose.position
        height = float(rpc(master, 'getParam', '/scan_planner_node/grid_map/body_height'))
        horizon = float(rpc(master, 'getParam', '/scan_planner_node/fsm/planning_horizon'))
        if not math.isfinite(horizon) or horizon <= 0:
            raise ValueError('Invalid planning horizon')
        request = goal_reference([p.x, p.y, p.z], args.goal, height, args.height_reference, min(3.0, horizon))
        low = [min(getattr(p, axis) for p in bounds.points) for axis in ('x', 'y', 'z')]
        high = [max(getattr(p, axis) for p in bounds.points) for axis in ('x', 'y', 'z')]
        sp = sensor.pose.pose.position
        sq = sensor.pose.pose.orientation
        origin = lidar_origin([sp.x,sp.y,sp.z], [sq.x,sq.y,sq.z,sq.w],
                              rpc(master, 'getParam', '/scan_planner_node/grid_map/lidar_extrinsic_translation'),
                              rpc(master, 'getParam', '/scan_planner_node/grid_map/need_extrinsic'))
        check_region(request, low, high, origin,
                     float(rpc(master, 'getParam', '/scan_planner_node/grid_map/max_ray_length')))
        return request, {'min': low, 'max': high, 'lidar_origin_world': origin}
    try:
        deadline = time.monotonic() + 10
        while not all(k in latest for k in ('body', 'cloud', 'bounds', 'sensor')):
            if rospy.is_shutdown() or time.monotonic() > deadline:
                raise RuntimeError('Timed out waiting for running LIO/map inputs')
            time.sleep(.05)
        request, bounds = input_snapshot()
        state = check_graph(rpc(master, 'getSystemState'), rospy.get_name())
        report = {'device': cfg['device'], 'machine_id': cfg['machine_id'], 'request': request,
                  'map_bounds_world': bounds, 'graph_check': state, 'published': False,
                  'checked_at_ros_time': rospy.Time.now().to_sec(),
                  'source_sha256': {name:hashlib.sha256((PROJECT/name).read_bytes()).hexdigest()
                                    for name in ('tests/check_3d_goal.py','tools/scan_goal_geometry.py','tools/go2_hesai_mapping.launch',
                                                 'src/planner/plan_manage/src/scan_replan_fsm.cpp')},
                  'result': 'input_checked_only', 'robot_motion_tested': False,
                  'limitations': ['Two endpoints initialize SCAN mode-3; this is not a global stair-finding planner.',
                                  'Map bounds and cloud presence do not prove observation coverage or traversability.',
                                  'Unknown space, body clearance and foothold support still require validation.',
                                  'Only the first fresh spline is recorded; static-robot replanning is not route execution.']}
        if args.publish:
            publisher = rospy.Publisher('/initial_path', RosPath, queue_size=1, latch=False)
            deadline = time.monotonic() + 5
            while publisher.get_num_connections() < 1 or reference_sub.get_num_connections() < 1:
                if time.monotonic() > deadline:
                    raise RuntimeError('Planner input/reference visualization connection missing')
                time.sleep(.05)
            # Recheck after subscription setup, immediately before sending planning input.
            report['graph_check'] = check_graph(rpc(master, 'getSystemState'), rospy.get_name())
            request, bounds = input_snapshot()
            report['request'], report['map_bounds_world'] = request, bounds
            message = reference_path(request, rospy.Time.now())
            latest.pop('spline', None)
            latest.pop('reference_ack', None)
            latest.pop('goal_marker', None)
            sent = time.monotonic()
            publisher.publish(message)
            report['published'] = True
            report['request_ros_stamp'] = message.header.stamp.to_sec()
            report['result'] = 'no_fresh_trajectory'
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline and not rospy.is_shutdown():
                msg = latest.get('spline')
                ack = latest.get('reference_ack')
                if (msg is not None and ack is not None and ack.points
                        and ack.header.frame_id == 'world'
                        and arrival['spline'] >= sent and arrival['reference_ack'] >= sent
                        and fresh_result(message.header.stamp.to_sec(), ack.header.stamp.to_sec(), msg.start_time.to_sec())):
                    summary = sample_spline([[p.x,p.y,p.z] for p in msg.pos_pts], msg.knots, msg.order)
                    summary['traj_id'] = msg.traj_id
                    summary['control_points'] = len(msg.pos_pts)
                    summary['start_distance_to_current_body_m'] = distance(summary['start'],request['start_body'])
                    summary['end_distance_to_requested_body_goal_m'] = distance(summary['end'],request['target_body'])
                    summary['sampled_height_change_m'] = summary['end'][2]-summary['start'][2]
                    report['reference_ack_stamp'] = ack.header.stamp.to_sec()
                    goal_marker = latest.get('goal_marker')
                    if goal_marker is not None and goal_marker.id == 1 and goal_marker.header.stamp >= ack.header.stamp:
                        p = goal_marker.pose.position
                        report['planner_effective_goal'] = xyz([p.x,p.y,p.z])
                        report['goal_adjustment_m'] = distance(report['planner_effective_goal'],request['target_body'])
                    report['trajectory'] = summary
                    report['result'] = 'trajectory_received_not_traversability_verified'
                    break
                time.sleep(.05)
        result = PROJECT/'validation/goal3d-result.json'
        result.parent.mkdir(parents=True, exist_ok=True)
        result.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k != 'trajectory'}, ensure_ascii=False, indent=2))
        if 'trajectory' in report:
            print(json.dumps({k:v for k,v in report['trajectory'].items() if k != 'samples'}, indent=2))
        print('Report:', result)
        return 2 if report['result'] == 'no_fresh_trajectory' else 0
    finally:
        for sub in subs:
            sub.unregister()
        rospy.signal_shutdown('planning input check complete')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal', nargs=3, type=float, required=True, metavar=('X','Y','Z'), help='One world-frame target')
    parser.add_argument('--height-reference', choices=('ground','body'), default='ground', help='ground: target tread/platform height; body: target body-centre height')
    parser.add_argument('--publish', action='store_true', help='Send planning input; default only checks inputs')
    args = parser.parse_args()
    xyz(args.goal)
    return live_check(args)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, RuntimeError, OSError, xmlrpc.client.Error) as exc:
        raise SystemExit(str(exc))
