#!/usr/bin/env python3
"""Apply the LiDAR_IMU_Init time convention: t_corrected = t_imu - lag."""
import copy
import rospy
from sensor_msgs.msg import Imu
rospy.init_node('align_go2_imu')
lag = float(rospy.get_param('~time_lag_imu_to_lidar', 0.0))
pub = rospy.Publisher('/go2/imu_lio', Imu, queue_size=1000)
def callback(msg):
    aligned = copy.copy(msg)
    aligned.header = copy.copy(msg.header)
    aligned.header.stamp = msg.header.stamp - rospy.Duration.from_sec(lag)
    pub.publish(aligned)
sub = rospy.Subscriber('/go2/imu', Imu, callback, queue_size=1000, tcp_nodelay=True)
rospy.loginfo('IMU alignment: corrected stamp = input stamp - %.6f s', lag)
rospy.spin()
