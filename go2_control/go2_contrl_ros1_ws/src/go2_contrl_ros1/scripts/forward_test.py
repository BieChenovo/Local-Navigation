#!/usr/bin/env python3
# 直走测试：以 vx 前进 duration 秒，然后发 1 秒零速停下。
# 用法： forward_test.py [vx m/s] [duration s]     默认 0.2 m/s、3 s（约走 0.6 m）
# 任何时候 Ctrl+C：脚本立刻改发零速；即使脚本被杀，relay 节点的看门狗也会在 cmd_timeout 后 StopMove。
import sys
import rospy
from geometry_msgs.msg import Twist


def main():
    vx = float(sys.argv[1]) if len(sys.argv) > 1 else 0.2
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 3.0

    # disable_signals: 自己接管 Ctrl+C，保证退出前能发出零速
    rospy.init_node("go2_forward_test", disable_signals=True)
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    rate = rospy.Rate(20)

    # 必须等 relay 节点连上，否则前几条消息会丢
    t0 = rospy.Time.now()
    while pub.get_num_connections() == 0:
        if (rospy.Time.now() - t0).to_sec() > 3.0:
            rospy.logerr("没有节点订阅 /cmd_vel —— 请先 roslaunch go2_contrl_ros1 cmdvel_relay.launch")
            rospy.signal_shutdown("no subscriber")
            return
        rate.sleep()

    fwd = Twist()
    fwd.linear.x = vx
    stop = Twist()

    rospy.loginfo("前进 vx=%.2f m/s, 持续 %.1f s ...  (Ctrl+C 立即停)", vx, duration)
    try:
        t0 = rospy.Time.now()
        while (rospy.Time.now() - t0).to_sec() < duration:
            pub.publish(fwd)
            rate.sleep()
    except KeyboardInterrupt:
        rospy.logwarn("Ctrl+C -> 立即停止")
    finally:
        for _ in range(20):
            pub.publish(stop)
            rate.sleep()
        rospy.loginfo("已发送零速, 结束")
        rospy.signal_shutdown("done")


if __name__ == "__main__":
    main()
