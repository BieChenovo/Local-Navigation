#!/usr/bin/env python3
"""Private master, synthetic inputs only. Add --turn-clearance to check mode 3."""
import os, socket, subprocess, time, signal, sys
from statistics import median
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
check_turn = '--turn-clearance' in sys.argv
turn_maps = []
sent_stamps = set()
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
    sent_stamps.add(header.stamp.to_nsec())
    cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, [(x,0,0.1)]))

def check_turn_maps():
    count = len(turn_maps)
    assert count > 1, 'Expected turn maps after valid LiDAR updates'
    time.sleep(.25)
    assert len(turn_maps) == count, 'Idle timer republished a map without a new cloud'
    stamps = [m.header.stamp.to_nsec() for m in turn_maps]
    assert len(set(stamps)) == count, 'Duplicate turn map for the same cloud'
    assert set(stamps) <= sent_stamps, 'Turn map lost the original acquisition time'
    assert all(m.header.stamp <= m.fusion_stamp <= m.check_started_stamp <= m.published_stamp
               and len(m.state) == 360 and m.header.frame_id == 'world' for m in turn_maps)
    delays = [(m.check_started_stamp-m.fusion_stamp).to_sec()*1000 for m in turn_maps]
    print(f'PASS {count} turn maps, fusion to check median {median(delays):.3f} ms, '
          f'max {max(delays):.3f} ms', flush=True)

def start(args, name):
    f=open(str(root/'runtime/logs'/(name+'.log')),'w'); logs.append(f)
    p=subprocess.Popen(args, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(p)
try:
    s=socket.socket(); s.bind(('127.0.0.1',11331)); s.close()
    start(['roscore','-p','11331'],'scan_test_master')
    time.sleep(2)
    start(['roslaunch', str(root/'src/planner/plan_manage/launch/run.launch'),
           'is_real_world:=true', 'sensor_type:=lidar', 'navi_mode:=3' if check_turn else 'navi_mode:=1',
           'controller_mode:=none', 'cloud_is_world:=true'], 'scan_test_launch')
    rospy.init_node('mapping_regression', anonymous=True)
    cloud_pub=rospy.Publisher('/LIO/clouds_lidar',PointCloud2,queue_size=20)
    pose_pub=rospy.Publisher('/LIO/odom_imu',Odometry,queue_size=20)
    body_pub=rospy.Publisher('/LIO/odom_vehicle',Odometry,queue_size=20)
    sub=rospy.Subscriber('/grid_map/occupancy',PointCloud2,cloud_cb,queue_size=1)
    if check_turn:
        from scan_planner.msg import TurnClearance
        turn_sub = rospy.Subscriber('/scan_navigation/turn_clearance', TurnClearance,
                                    turn_maps.append, queue_size=20)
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
    if check_turn:
        check_turn_maps()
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
