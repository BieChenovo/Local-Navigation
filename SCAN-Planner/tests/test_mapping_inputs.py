#!/usr/bin/env python3
"""Private master and synthetic inputs. Modes: --turn-clearance or --turn-latency."""
import math, os, socket, subprocess, time, signal, sys
from statistics import median
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11331'
os.environ['ROS_HOSTNAME'] = '127.0.0.1'
os.environ.pop('ROS_IP', None)
from pathlib import Path
import rospy
import rosgraph
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2
from std_msgs.msg import Header
root = Path(__file__).resolve().parents[1]
processes = []
logs = []
points = []
check_latency = '--turn-latency' in sys.argv
check_turn = '--turn-clearance' in sys.argv or check_latency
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

def check_preview_load():
    """Check the Go2 preview with no clients, both grids visible, then disconnected."""
    assert rospy.get_param('/scan_planner_node/grid_map/display_cloud_hz') == 2.0
    start([sys.executable, str(root/'src/planner/plan_manage/scripts/foxglove_preview.py')],
          'scan_test_preview')
    grids = ('occupancy', 'occupancy_inflate')
    preview_counts = {k: 0 for k in grids}
    samples = []
    def preview_cb(msg, kind):
        if msg.width and msg.header.frame_id == 'world':
            preview_counts[kind] += 1
    def turn_cb(msg):
        samples.append((min(msg.header.stamp, msg.pose_stamp), rospy.Time.now()))
    timing = rospy.Subscriber('/scan_navigation/turn_clearance', TurnClearance, turn_cb,
                              queue_size=20, tcp_nodelay=True)
    odom = Odometry()
    odom.header.frame_id = 'world'
    odom.pose.pose.orientation.w = 1.0
    xyz = []
    for ring in range(16):
        for i in range(1500):
            a = math.tau*i/1500
            r = 3 + .75*math.cos(3*a) + .2*math.sin(11*a)
            xyz.append((r*math.cos(a), r*math.sin(a), r*math.tan((ring-7.5)*.035)))
    pc = point_cloud2.create_cloud_xyz32(Header(frame_id='world'), xyz)
    for phase in ('idle', 'viewing', 'disconnected'):
        if phase == 'viewing':
            viewers = [rospy.Subscriber('/foxglove/'+k, PointCloud2, preview_cb,
                                        callback_args=k, queue_size=1, buff_size=16000000)
                       for k in grids]
        elif phase == 'disconnected':
            for viewer in viewers:
                viewer.unregister()
        begin = time.monotonic()
        for i in range(85):
            time.sleep(max(0, begin + .1*i - time.monotonic()))
            if i == 22:
                samples.clear()
            stamp = rospy.Time.now() - rospy.Duration(.060)
            odom.header.stamp = pc.header.stamp = stamp
            body_pub.publish(odom)
            pose_pub.publish(odom)
            cloud_pub.publish(pc)
        current = samples[:]
        assert processes[-1].poll() is None and timing.get_num_connections()
        assert len(current) >= 55, (phase, len(current))
        _, subscriptions, _ = rosgraph.Master(rospy.get_name()).getSystemState()
        seen = {topic for topic, names in subscriptions if '/foxglove_preview' in names}
        expected = {'/grid_map/'+k for k in grids} if phase == 'viewing' else set()
        assert seen == expected, (phase, seen)
        if phase == 'viewing':
            assert min(preview_counts.values()) >= 3, preview_counts
        # A map must stay fresh until its successor arrives, not just at publication.
        peaks = [(b[1]-a[0]).to_sec()*1000 for a, b in zip(current, current[1:])]
        print(f'{phase}: {len(current)} maps, age before next map median '
              f'{median(peaks):.1f} ms, max {max(peaks):.1f} ms', flush=True)
        assert max(peaks) <= 350, (phase, max(peaks))

try:
    s=socket.socket(); s.bind(('127.0.0.1',11331)); s.close()
    start(['roscore','-p','11331'],'scan_test_master')
    time.sleep(2)
    assert processes[0].poll() is None, 'Private master failed to start'
    args = [str(root/'src/planner/plan_manage/launch/run.launch'), 'is_real_world:=true',
            'sensor_type:=lidar', 'navi_mode:=3' if check_turn else 'navi_mode:=1',
            'controller_mode:=none', 'cloud_is_world:=true', 'visualization:=false']
    if check_latency:
        args = [str(root/'tools/go2_hesai_mapping.launch'), 'navi_mode:=3', 'start_inputs:=false',
                'visualization:=false', 'foxglove:=false', 'rviz:=false']
    nodes = subprocess.check_output(['roslaunch', '--nodes'] + args, text=True).split()
    assert nodes == ['/scan_planner_node'], nodes
    start(['roslaunch'] + args, 'scan_test_launch')
    rospy.init_node('mapping_regression', anonymous=True)
    cloud_pub=rospy.Publisher('/LIO/clouds_lidar',PointCloud2,queue_size=20)
    pose_pub=rospy.Publisher('/LIO/odom_imu',Odometry,queue_size=20)
    body_pub=rospy.Publisher('/LIO/odom_vehicle',Odometry,queue_size=20)
    if not check_latency:
        sub=rospy.Subscriber('/grid_map/occupancy',PointCloud2,cloud_cb,queue_size=1)
    if check_turn:
        from scan_planner.msg import TurnClearance
    if check_turn and not check_latency:
        turn_sub = rospy.Subscriber('/scan_navigation/turn_clearance', TurnClearance,
                                    turn_maps.append, queue_size=20)
    deadline=time.monotonic()+30
    while cloud_pub.get_num_connections()==0 and time.monotonic()<deadline:
        time.sleep(0.2)
    assert cloud_pub.get_num_connections()>0, 'Planner did not subscribe'
    assert rospy.get_param('/scan_planner_node/grid_map/cloud_is_world') is True
    import rosnode
    assert not any('controller' in n for n in rosnode.get_node_names()), 'Unexpected controller'
    if check_latency:
        check_preview_load()
        sys.exit(0)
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
