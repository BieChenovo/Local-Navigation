#include <algorithm>
#include <array>
#include <chrono>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>

// ROS2 版（Foxy）：与 ROS1 版逻辑完全一致
// network_interface 显式选择机器人内网网卡；先初始化通道，再构造 SportClient。
// 前提：机器人处于可被 SDK 控制的模式（开发者模式），且已经站立
class CmdVelRelay : public rclcpp::Node
{
public:
  CmdVelRelay() : Node("go2_contrl")
  {
    max_vx_ = declare_parameter<double>("max_vx", 0.6);
    max_vy_ = declare_parameter<double>("max_vy", 0.4);
    max_vyaw_ = declare_parameter<double>("max_vyaw", 0.8);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.5);
    const double rate = declare_parameter<double>("pub_rate", 100.0);
    const auto interface = declare_parameter<std::string>("network_interface", "eth10");

    unitree::robot::ChannelFactory::Instance()->Init(0, interface);
    sport_ = std::make_unique<unitree::robot::go2::SportClient>();
    sport_->SetTimeout(10.0f);
    sport_->Init();

    sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(10),
        [this](geometry_msgs::msg::Twist::SharedPtr msg) {
          cmd_ = { msg->linear.x, msg->linear.y, msg->angular.z };
          last_rx_ = now();
        });

    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(1.0 / rate)),
        [this]() { loop(); });

    srv_stand_ = create_service<std_srvs::srv::Trigger>(
        "~/balance_stand",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          res->success = (sport_->BalanceStand() == 0);
        });

    srv_damp_ = create_service<std_srvs::srv::Trigger>(
        "~/damp",
        [this](const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
          res->success = (sport_->Damp() == 0);
        });

    last_rx_ = now();
  }

private:
  // 单线程 spin：回调与定时器串行执行，cmd_ 无需加锁
  void loop()
  {
    if ((now() - last_rx_).seconds() > cmd_timeout_)
    {
      // 看门狗：导航挂了/指令断流，立即停
      if (!stopped_)
      {
        sport_->StopMove();
        stopped_ = true;
      }
      return;
    }
    stopped_ = false;

    sport_->Move(std::clamp(cmd_[0], -max_vx_, max_vx_),
                std::clamp(cmd_[1], -max_vy_, max_vy_),
                std::clamp(cmd_[2], -max_vyaw_, max_vyaw_));
  }

  std::unique_ptr<unitree::robot::go2::SportClient> sport_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_stand_, srv_damp_;

  std::array<double, 3> cmd_{ 0.0, 0.0, 0.0 };
  rclcpp::Time last_rx_;
  bool stopped_ = false;

  double max_vx_{ 0.6 }, max_vy_{ 0.4 }, max_vyaw_{ 0.8 }, cmd_timeout_{ 0.5 };
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelRelay>());
  rclcpp::shutdown();
  return 0;
}
