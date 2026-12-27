#!/usr/bin/env python3
"""Synthetic 3D planning check on a loopback ROS master; no SDK or hardware."""
import json
import math
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

root = Path(__file__).resolve().parents[1]
logs_dir = root / "runtime" / "logs"
logs_dir.mkdir(parents=True, exist_ok=True)
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11333'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ.pop('ROS_IP', None)
import rospy
import rosnode
import rosgraph
from nav_msgs.msg import Odometry, Path as RosPath
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
from scan_planner.msg import Bspline

processes = []
logs = []
splines = []
map_counts = []
def start(args, name):
    f = (logs_dir/name).open('w')
    logs.append(f)
    p = subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(p)
    return p

def publish_scene():
    stamp = rospy.Time.now()
    body = Odometry()
    body.header = Header(stamp=stamp, frame_id='world')
    body.child_frame_id = 'body'
    body.pose.pose.orientation.w = 1.0
    body.pose.pose.position.z = 0.4
    body_pub.publish(body)
    sensor = Odometry()
    sensor.header = Header(stamp=stamp, frame_id='world')
    sensor.pose.pose.orientation.w = 1.0
    sensor.pose.pose.position.z = 0.6
    sensor_pub.publish(sensor)
    # A rising surface under the route; body clearance is 0.4 m.
    points = []
    for ix in range(-10, 36):
        x = ix * 0.1
        ground = max(0.0, min(0.8, (x - 0.5) * 0.4))
        for iy in range(-15, 16):
            points.append((x, iy * 0.1, ground))
    cloud_pub.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id='world'), points))

try:
    s = socket.socket()
    s.bind(('127.0.0.1', 11333))
    s.close()
    start(['roscore', '-p', '11333'], '3d-master.log')
    time.sleep(2)
    launch = start(['roslaunch', str(root/'tests/planner_only_3d.launch'), 'need_extrinsic:=false'], '3d-planner.log')
    rospy.init_node('yichenwang_3d_validation', anonymous=True)
    body_pub = rospy.Publisher('/LIO/odom_vehicle', Odometry, queue_size=2)
    sensor_pub = rospy.Publisher('/LIO/odom_imu', Odometry, queue_size=2)
    cloud_pub = rospy.Publisher('/LIO/clouds_lidar', PointCloud2, queue_size=2)
    route_pub = rospy.Publisher('/initial_path', RosPath, queue_size=1, latch=True)
    subs = [rospy.Subscriber('/planning/bspline', Bspline, lambda m: splines.append(m), queue_size=10),
            rospy.Subscriber('/grid_map/occupancy', PointCloud2, lambda m: map_counts.append(m.width*m.height), queue_size=1)]
    deadline = time.monotonic() + 25
    while cloud_pub.get_num_connections() == 0 and time.monotonic() < deadline:
        assert launch.poll() is None, 'Planner launch exited'
        time.sleep(0.1)
    assert cloud_pub.get_num_connections() > 0, 'Planner did not subscribe'
    for _ in range(40):
        publish_scene()
        time.sleep(0.1)
    route = RosPath()
    route.header = Header(stamp=rospy.Time.now(), frame_id='world')
    for x,z in [(0.,0.),(.5,0.),(1.0,.2),(1.5,.4),(2.0,.6),(2.5,.8)]:
        pose = PoseStamped()
        pose.header = route.header
        pose.pose.position.x = x
        pose.pose.position.z = z
        pose.pose.orientation.w = 1.0
        route.poses.append(pose)
    route_pub.publish(route)
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
        publish_scene()
        if any(max(p.z for p in m.pos_pts)-min(p.z for p in m.pos_pts) > 0.25 for m in splines if m.pos_pts):
            break
        assert launch.poll() is None, 'Planner stopped while planning'
        time.sleep(0.1)
    nodes = rosnode.get_node_names()
    assert not any('guard' in n or 'go2_navigation_executor' in n or 'controller' in n for n in nodes), nodes
    pubs, _, _ = rosgraph.Master(rospy.get_name()).getSystemState()
    forbidden = [(topic, names) for topic,names in pubs if topic in ['/cmd_vel', '/scan_navigation/cmd_vel'] and names]
    assert not forbidden, 'Unexpected velocity publisher: '+repr(forbidden)
    max_vel = rospy.get_param('/scan_planner_node/manager/max_vel')
    assert math.isclose(max_vel, .6), max_vel
    summary = []
    for m in splines:
        pts = m.pos_pts
        if not pts:
            continue
        assert all(math.isfinite(v) for p in pts for v in (p.x,p.y,p.z))
        # The velocity spline is a convex combination of derivative controls.
        xy_bound = max(m.order * math.hypot(b.x-a.x, b.y-a.y)
                       / (m.knots[i+m.order+1] - m.knots[i+1])
                       for i, (a,b) in enumerate(zip(pts, pts[1:])))
        assert xy_bound <= max_vel + 1e-6, (m.traj_id, xy_bound, max_vel)
        summary.append({'traj_id':m.traj_id,'control_points':len(pts),'x_range':[min(p.x for p in pts),max(p.x for p in pts)],
                        'xy_speed_bound_mps': xy_bound,
                        'z_range':[min(p.z for p in pts),max(p.z for p in pts)]})
    report = {'input':'Synthetic rising 3D surface and ground route z=0..0.8m, body_height=0.4m',
              'navi_mode':rospy.get_param('/scan_planner_node/fsm/navi_mode'), 'splines':summary,
              'maximum_occupancy_points':max(map_counts,default=0),'nodes':nodes,
              'velocity_publishers':forbidden,'hardware_and_motion':'Not tested; no SDK or physical sensors started'}
    (root/'validation/3d-planning-result.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2),flush=True)
    assert max(map_counts,default=0)>0, '3D occupancy empty'
    assert any(s['z_range'][1]-s['z_range'][0] > 0.25 for s in summary), 'No rising 3D trajectory generated'
    print('PASS 3D reference-path planning, populated 3D map, no velocity output', flush=True)
finally:
    for p in reversed(processes):
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGTERM)
                p.wait(timeout=5)
    for f in logs:
        f.close()
