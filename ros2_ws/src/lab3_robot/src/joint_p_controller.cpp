#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

class JointPController : public rclcpp::Node {
 public:
  JointPController() : rclcpp::Node("joint_p_controller") {
    kp_ = declare_parameter<double>("kp", 5.0);
    dt_ = declare_parameter<double>("dt", 0.05);
    acceleration_ = declare_parameter<double>("amax", 0.5);
    target_ = declare_parameter<double>("target", 0.05);
    const auto actuation = declare_parameter<double>("actuation_delay", 0.1);
    const auto feedback = declare_parameter<double>("feedback_delay", 0.05);
    compensate_ = declare_parameter<bool>("compensate", true);
    act_steps_ = static_cast<int>(std::lround(actuation / dt_));
    fb_steps_ = static_cast<int>(std::lround(feedback / dt_));
    if (dt_ <= 0 || acceleration_ <= 0 || actuation < 0 || feedback < 0 ||
        std::abs(act_steps_ * dt_ - actuation) > 1e-8 ||
        std::abs(fb_steps_ * dt_ - feedback) > 1e-8) {
      throw std::runtime_error("Invalid dt/amax/delay: delays must be multiples of dt");
    }
    delay_ = actuation + feedback;
    states_.emplace_back(0.0, 0.0);
    pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this] { step(); });
  }
 private:
  void step() {
    const int k = static_cast<int>(states_.size()) - 1;
    const auto observed = states_[std::max(0, k - fb_steps_)];
    const double predicted_x = observed.first + (compensate_ ? observed.second * delay_ : 0.0);
    const double u_cmd = kp_ * (target_ - predicted_x); // target angular speed
    commands_.push_back(u_cmd);
    const double u_applied = k >= act_steps_ ? commands_[k - act_steps_] : 0.0;
    auto const [x, v] = states_.back();
    const double dv = std::clamp(u_applied - v, -acceleration_ * dt_, acceleration_ * dt_);
    const double next_v = v + dv;
    const double next_x = x + next_v * dt_;
    states_.emplace_back(next_x, next_v);
    sensor_msgs::msg::JointState message;
    message.header.stamp = now();
    message.name = {"joint1"};
    message.position = {next_x};
    message.velocity = {next_v};
    pub_->publish(message);
    if (k % 20 == 0) RCLCPP_INFO(get_logger(), "t=%.2f x=%.6f v=%.6f", k*dt_, next_x, next_v);
  }
  double kp_, dt_, acceleration_, target_, delay_;
  bool compensate_;
  int act_steps_, fb_steps_;
  std::vector<std::pair<double,double>> states_;
  std::vector<double> commands_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<JointPController>());
  rclcpp::shutdown();
  return 0;
}
