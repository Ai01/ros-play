// 电机控制节点（C++）
// 订阅上层避障指令 /cmd_vel_raw，做以下处理后发布 /cmd_vel 给仿真底盘：
//   1) 限幅：限制最大线/角速度
//   2) 平滑：按最大加速度做斜坡逼近，避免速度突变
//   3) 看门狗：超过 cmd_timeout 未收到新指令则安全停车

#include <algorithm>
#include <cmath>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class MotorControllerNode : public rclcpp::Node
{
public:
  MotorControllerNode()
  : Node("motor_controller_node"),
    target_linear_(0.0), target_angular_(0.0),
    current_linear_(0.0), current_angular_(0.0),
    last_cmd_time_(std::chrono::steady_clock::now())
  {
    // ---------------- 参数 ----------------
    declare_parameter<double>("max_linear", 0.3);      // 最大线速度 m/s
    declare_parameter<double>("max_angular", 1.0);     // 最大角速度 rad/s
    declare_parameter<double>("linear_accel", 0.6);    // 线加速度限制 m/s^2
    declare_parameter<double>("angular_accel", 2.0);   // 角加速度限制 rad/s^2
    declare_parameter<double>("cmd_timeout", 0.5);     // 指令超时 s
    declare_parameter<double>("control_rate", 20.0);   // 控制频率 Hz

    max_linear_ = get_parameter("max_linear").as_double();
    max_angular_ = get_parameter("max_angular").as_double();
    linear_accel_ = get_parameter("linear_accel").as_double();
    angular_accel_ = get_parameter("angular_accel").as_double();
    cmd_timeout_ = get_parameter("cmd_timeout").as_double();
    const double rate = get_parameter("control_rate").as_double();

    // ---------------- 订阅 / 发布 ----------------
    sub_cmd_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_raw", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        target_linear_ = std::clamp(msg->linear.x, -max_linear_, max_linear_);
        target_angular_ = std::clamp(msg->angular.z, -max_angular_, max_angular_);
        last_cmd_time_ = std::chrono::steady_clock::now();
      });

    pub_cmd_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);

    // 定时控制循环
    dt_ = 1.0 / rate;
    timer_ = create_wall_timer(
      std::chrono::duration<double>(dt_),
      [this]() { controlLoop(); });

    RCLCPP_INFO(get_logger(), "motor_controller_node 已启动 (rate=%.1f Hz)", rate);
  }

private:
  void controlLoop()
  {
    // 看门狗：指令超时则目标速度归零
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_cmd_time_).count();
    const bool timed_out = age > cmd_timeout_;

    // 斜坡逼近目标（带加速度限制）
    current_linear_ = ramp(current_linear_, timed_out ? 0.0 : target_linear_,
                           linear_accel_ * dt_);
    current_angular_ = ramp(current_angular_, timed_out ? 0.0 : target_angular_,
                            angular_accel_ * dt_);

    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = current_linear_;
    msg.angular.z = current_angular_;
    pub_cmd_->publish(msg);
  }

  // 朝 target 以最大步长 max_step 逼近
  static double ramp(double current, double target, double max_step)
  {
    const double diff = target - current;
    if (std::abs(diff) <= max_step) {
      return target;
    }
    return current + std::copysign(max_step, diff);
  }

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_;
  rclcpp::TimerBase::SharedPtr timer_;

  double max_linear_;
  double max_angular_;
  double linear_accel_;
  double angular_accel_;
  double cmd_timeout_;
  double dt_;

  double target_linear_;
  double target_angular_;
  double current_linear_;
  double current_angular_;
  std::chrono::steady_clock::time_point last_cmd_time_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MotorControllerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
