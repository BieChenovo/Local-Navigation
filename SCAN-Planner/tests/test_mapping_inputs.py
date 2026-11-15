#!/usr/bin/env python3
"""Headless regression on a private ROS master; no hardware or motion controller."""
import os, socket, subprocess, time, signal
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11331'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ.pop('ROS_IP', None)
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
root = Path(__file__).resolve().parents[1]
processes = []
logs = []
points = []
def cloud_cb(msg):
    global points
    points = list(point_cloud2.read_points(msg, field_names=('x','y','z'), skip_nans=True))
def contains(x):
    return any(abs(p[0]-x)<0.08 and abs(p[1])<0.08 and abs(p[2]-0.1)<0.08 for p in points)
def send(x, stale=False):
    stamp = rospy.Time.now()
    odom = Odometry()
    odom.header = Header(stamp=stamp, frame_id='world')
    odom.pose.pose.position.x=0.4
    odom.pose.pose.orientation.w=1.0
    pose_pub.publish(odom)
    body_pub.publish(odom)
    header=Header(stamp=stamp-rospy.Duration(1.0) if stale else stamp, frame_id='world')
    cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, [(x,0,0.1)]))
def start(args, name):
    f=open(str(root/'runtime/logs'/(name+'.log')),'w'); logs.append(f)
    p=subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(p)
try:
    s=socket.socket(); s.bind(('127.0.0.1',11331)); s.close()
    start(['roscore','-p','11331'],'scan_test_master')
    time.sleep(2)
    start(['roslaunch', str(root/'src/planner/plan_manage/launch/run.launch'),
           'is_real_world:=true', 'sensor_type:=lidar', 'navi_mode:=1',
           'controller_mode:=none', 'cloud_is_world:=true'], 'scan_test_launch')
    rospy.init_node('mapping_regression', anonymous=True)
    cloud_pub=rospy.Publisher('/LIO/clouds_lidar',PointCloud2,queue_size=20)
    pose_pub=rospy.Publisher('/LIO/odom_imu',Odometry,queue_size=20)
    body_pub=rospy.Publisher('/LIO/odom_vehicle',Odometry,queue_size=20)
    sub=rospy.Subscriber('/grid_map/occupancy',PointCloud2,cloud_cb,queue_size=1)
    deadline=time.monotonic()+30
    while cloud_pub.get_num_connections()==0 and time.monotonic()<deadline:
        time.sleep(0.2)
    assert cloud_pub.get_num_connections()>0, 'Planner did not subscribe'
    assert rospy.get_param('/scan_planner_node/grid_map/cloud_is_world') is True
    import rosnode
    assert not any('controller' in n for n in rosnode.get_node_names()), 'Unexpected controller'
    for _ in range(100): send(1.0); time.sleep(0.08)
    time.sleep(0.3)
    print('occupancy sample',len(points),points[:8],flush=True)
    assert contains(1.0), 'World point not present at x=1.0'
    assert not contains(1.4), 'World point transformed twice'
    print('PASS world-coordinate projection',flush=True)
    for _ in range(100): send(2.0,stale=True); time.sleep(0.08)
    time.sleep(0.3)
    assert not contains(2.0), 'Stale cloud fused with current pose'
    print('PASS unmatched timestamp rejection',flush=True)
    for _ in range(100): send(2.0); time.sleep(0.08)
    time.sleep(0.3)
    assert contains(2.0), 'Matched cloud did not resume updates'
    print('PASS matched timestamp recovery',flush=True)
    for _ in range(300): send(2.0); time.sleep(0.08)
    time.sleep(0.3)
    assert contains(2.0), 'Map failed after >256 observations'
    assert processes[-1].poll() is None, 'Launch exited unexpectedly'
    print('PASS sustained mapping and controller isolation',flush=True)
finally:
    for p in reversed(processes):
        if p.poll() is None:
            os.killpg(p.pid,signal.SIGINT)
            try: p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGTERM); p.wait(timeout=5)
    for f in logs: f.close()
