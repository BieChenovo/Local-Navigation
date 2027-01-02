#!/usr/bin/env python3
"""Bounded-bandwidth visualization copies; never feeds the planner."""
import threading
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField

class Preview:
 def __init__(self, source, target):
  self.source=source
  self.sub=None
  self.generation=0
  self.latest=None
  self.lock=threading.Lock()
  self.pub=rospy.Publisher(target,PointCloud2,queue_size=1)
  self.timer=rospy.Timer(rospy.Duration(1.0),self.tick)
 def receive(self,msg,generation):
  with self.lock:
   if generation==self.generation:
    self.latest=msg
 def tick(self,event):
  # A standing subscription makes SCAN build a full grid even with no viewer.
  # Only this timer changes subscriptions. Never unregister under the callback lock.
  if not self.pub.get_num_connections():
   if self.sub is not None:
    with self.lock:
     self.generation+=1
     self.latest=None
    self.sub.unregister()
    self.sub=None
   return
  if self.sub is None:
   self.sub=rospy.Subscriber(self.source,PointCloud2,self.receive,
                             callback_args=self.generation,queue_size=1,buff_size=16000000)
   return
  with self.lock:
   msg=self.latest
   self.latest=None
  if msg is None:return
  try:
   fields={f.name:f for f in msg.fields}
   if any(fields[k].datatype!=PointField.FLOAT32 for k in ('x','y','z')):raise ValueError('Expected float32 xyz')
   endian='>' if msg.is_bigendian else '<'
   dt=np.dtype({'names':['x','y','z'],'formats':[endian+'f4']*3,'offsets':[fields[k].offset for k in ('x','y','z')],'itemsize':msg.point_step})
   raw=np.ndarray((msg.height,msg.width),dtype=dt,buffer=msg.data,strides=(msg.row_step,msg.point_step))
   xyz=np.stack([raw[k].reshape(-1) for k in ('x','y','z')],axis=1)
   xyz=xyz[np.isfinite(xyz).all(axis=1)]
   if len(xyz):
    _,ix=np.unique(np.floor(xyz/0.1).astype(np.int64),axis=0,return_index=True)
    xyz=xyz[ix]
    if len(xyz)>8000:xyz=xyz[np.linspace(0,len(xyz)-1,8000,dtype=np.int64)]
   out=PointCloud2()
   out.header=msg.header
   out.height=1
   out.width=len(xyz)
   out.fields=[PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,k in enumerate(('x','y','z'))]
   out.is_bigendian=False
   out.point_step=12
   out.row_step=12*out.width
   out.is_dense=True
   out.data=np.asarray(xyz,dtype='<f4').tobytes()
   self.pub.publish(out)
  except Exception as e:rospy.logerr_throttle(5,'Foxglove preview: %s',e)

rospy.init_node('foxglove_preview')
items=[Preview('/LIO/clouds_lidar','/foxglove/cloud'),Preview('/LIO/ikdtree','/foxglove/ikdtree'),Preview('/grid_map/occupancy','/foxglove/occupancy'),Preview('/grid_map/occupancy_inflate','/foxglove/occupancy_inflate')]
rospy.spin()
