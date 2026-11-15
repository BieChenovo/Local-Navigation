#!/usr/bin/env python3
"""Bounded hardware mapping smoke test, with no velocity controller."""
import os, socket, subprocess, time, signal, json, math
os.environ['ROS_MASTER_URI']='http://127.0.0.1:11332'
os.environ['ROS_HOSTNAME']='127.0.0.1'
os.environ.pop('ROS_IP',None)
import rospy, rosnode
from sensor_msgs.msg import Imu,PointCloud2
from nav_msgs.msg import Odometry
from pathlib import Path
root=Path(__file__).resolve().parents[1]
procs=[];logs=[];stats={};positions=[];subs=[]
def start(args,name):
 f=open(str(root/'runtime/logs'/(name+'.log')),'w');logs.append(f)
 procs.append(subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT,start_new_session=True))
def callback(msg,topic):
 now=time.monotonic()
 d=stats.setdefault(topic,{'count':0,'first':now,'last':now})
 d['count']+=1;d['last']=now;d['frame']=msg.header.frame_id
 d['age_s']=(rospy.Time.now()-msg.header.stamp).to_sec()
 if isinstance(msg,PointCloud2):d['points']=msg.width*msg.height;d['max_points']=max(d.get('max_points',0),d['points'])
 if isinstance(msg,Odometry):
  p=msg.pose.pose.position
  positions.append([p.x,p.y,p.z]);d['position']=[p.x,p.y,p.z]
try:
 s=socket.socket();s.bind(('127.0.0.1',11332));s.close()
 start(['roscore','-p','11332'],'scan_real_master');time.sleep(2)
 start(['roslaunch',str(root/'tools/go2_hesai_mapping.launch')],'scan_real_mapping')
 rospy.init_node('scan_real_smoke',anonymous=True)
 for topic,kind in [('/go2/imu',Imu),('/lidar_points',PointCloud2),('/LIO/odom_imu',Odometry),('/LIO/odom_vehicle',Odometry),('/LIO/clouds_lidar',PointCloud2),('/grid_map/occupancy',PointCloud2)]:
  subs.append(rospy.Subscriber(topic,kind,callback,callback_args=topic,queue_size=1))
 for i in range(12):
  time.sleep(5)
  if i%3==2:print('progress', {k:v['count'] for k,v in stats.items()},flush=True)
  if procs[-1].poll() is not None:break
 nodes=rosnode.get_node_names()
 assert not any('controller' in n for n in nodes), 'Unexpected velocity controller'
 report={}
 for k,v in stats.items():
  d=dict(v);d['hz']=(d['count']-1)/max(.001,d['last']-d['first']);d.pop('first');d.pop('last');report[k]=d
 report['no_velocity_controller']=True
 if positions:
  report['position_span_m']=[max(p[i] for p in positions)-min(p[i] for p in positions) for i in range(3)]
 (root/'validation/hardware-mapping.json').write_text(json.dumps(report,indent=2))
 print(json.dumps(report,indent=2),flush=True)
 assert stats.get('/LIO/odom_imu',{}).get('count',0)>10, 'LIO did not produce sufficient odometry'
 assert stats.get('/grid_map/occupancy',{}).get('max_points',0)>0, 'Occupancy map empty'
 assert stats.get('/LIO/odom_vehicle',{}).get('count',0)>10, 'Body pose missing'
 print('PASS hardware sensor -> LIO -> SCAN mapping smoke test',flush=True)
finally:
 for p in reversed(procs):
  if p.poll() is None:
   os.killpg(p.pid,signal.SIGINT)
   try:p.wait(timeout=12)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=8)
 for f in logs:f.close()
