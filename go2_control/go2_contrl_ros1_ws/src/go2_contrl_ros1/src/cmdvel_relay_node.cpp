#include <algorithm>
#include <array>
#include <cstdint>

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_srvs/Trigger.h>

#include <string>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

// ROS1 版：订阅 /cmd_vel，经 unitree_sdk2 的 SportClient 周期下发给 Go2
// network_interface 显式选择机器人内网网卡。
// 前提：机器人处于可被 SDK 控制的模式（开发者模式），且已经站立
class CmdVelRelay
{
public:
  CmdVelRelay(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  {
    pnh.param<double>("max_vx", max_vx_, 0.6);
    pnh.param<double>("max_vy", max_vy_, 0.4);
    pnh.param<double>("max_vyaw", max_vyaw_, 0.8);
    pnh.param<double>("cmd_timeout", cmd_timeout_, 0.5);
    pnh.param<double>("pub_rate", pub_rate_, 100.0);

    sport_.SetTimeout(10.0f);
    sport_.Init();

    sub_ = nh.subscribe("cmd_vel", 1, &CmdVelRelay::cmdVelCb, this);
    timer_ = nh.createTimer(ros::Duration(1.0 / pub_rate_), &CmdVelRelay::loop, this);

    srv_stand_ = pnh.advertiseService("balance_stand", &CmdVelRelay::standCb, this);
    srv_damp_ = pnh.advertiseService("damp", &CmdVelRelay::dampCb, this);
  }

private:
  void cmdVelCb(const geometry_msgs::Twist::ConstPtr& msg)
  {
    cmd_ = { msg->linear.x, msg->linear.y, msg->angular.z };
    last_cmd_time_ = ros::Time::now();
  }

  // 单线程 spinner：回调与定时器串行执行，cmd_ 无需加锁
  void loop(const ros::TimerEvent&)
  {
    if ((ros::Time::now() - last_cmd_time_).toSec() > cmd_timeout_)
    {
      // 看门狗：导航挂了/指令断流，立即停
      if (!stopped_)
      {
        sport_.StopMove();
        stopped_ = true;
      }
      return;
    }
    stopped_ = false;

    const double vx = std::clamp(cmd_[0], -max_vx_, max_vx_);
    const double vy = std::clamp(cmd_[1], -max_vy_, max_vy_);
    const double vyaw = std::clamp(cmd_[2], -max_vyaw_, max_vyaw_);
    // 返回值是排查测试的关键信号：0=机器人接受了指令；非0=被拒/超时
    const int32_t ret = sport_.Move(vx, vy, vyaw);
    if (ret != 0)
      ROS_WARN_THROTTLE(1.0, "SportClient::Move ret=%d: 检查开发者模式/固件/DDS链路",
                        static_cast<int>(ret));
  }

  bool standCb(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res)
  {
    res.success = (sport_.BalanceStand() == 0);
    return true;
  }

  bool dampCb(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res)
  {
    res.success = (sport_.Damp() == 0);
    return true;
  }

  unitree::robot::go2::SportClient sport_;
  ros::Subscriber sub_;
  ros::Timer timer_;
  ros::ServiceServer srv_stand_, srv_damp_;

  std::array<double, 3> cmd_{ 0.0, 0.0, 0.0 };
  ros::Time last_cmd_time_{ 0.0 };
  bool stopped_ = false;

  double max_vx_{ 0.6 }, max_vy_{ 0.4 }, max_vyaw_{ 0.8 };
  double cmd_timeout_{ 0.5 }, pub_rate_{ 100.0 };
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "go2_contrl");
  ros::NodeHandle nh, pnh("~");
  // SportClient creates DDS channels inside its constructor:
  // ChannelFactory must be initialized BEFORE it, same as the imu driver does
  // (binds DDS to the robot LAN NIC).
  std::string network_interface = "eth10";
  pnh.param<std::string>("network_interface", network_interface, network_interface);
  unitree::robot::ChannelFactory::Instance()->Init(0, network_interface);

  CmdVelRelay relay(nh, pnh);
  ros::spin();  // 进程退出不等同于确认机器人停止；需单独执行现场停机流程。
  return 0;
}
