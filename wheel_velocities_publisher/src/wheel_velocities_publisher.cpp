#include <chrono>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

using namespace std::chrono_literals;

class WheelVelocitiesPublisher : public rclcpp::Node {
public:
  WheelVelocitiesPublisher() : Node("wheel_velocities_publisher") {
    publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>("/wheel_speed", 10);
    timer_ = create_wall_timer(100ms, std::bind(&WheelVelocitiesPublisher::timer_callback, this));
    RCLCPP_INFO(get_logger(), "Initialized wheel velocities publisher node");
  }

private:
  void timer_callback() {
    if (index_ >= motion_names_.size()) {
      timer_->cancel();
      rclcpp::shutdown();
      return;
    }
    if (ticks_ == 0) {
      RCLCPP_INFO(get_logger(), "%s", motion_names_[index_].c_str());
    }
    std_msgs::msg::Float32MultiArray msg;
    msg.data = motion_speeds_[index_];
    publisher_->publish(msg);
    ticks_++;
    if (ticks_ >= ticks_per_motion_) {
      ticks_ = 0;
      index_++;
    }
  }

  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  const float s_ = 2.0f;
    const std::vector<std::string> motion_names_ = {
      "Move forward", "Move backward", "Move left",
      "Move right", "Turn clockwise", "Turn counter-clockwise", "Stop"};
  const std::vector<std::vector<float>> motion_speeds_ = {
      {s_, s_, s_, s_},
      {-s_, -s_, -s_, -s_},
      {-s_, s_, -s_, s_},
      {s_, -s_, s_, -s_},
      {s_, -s_, -s_, s_},
      {-s_, s_, s_, -s_},
      {0.0f, 0.0f, 0.0f, 0.0f}};
  const int ticks_per_motion_ = 30;
  size_t index_ = 0;
  int ticks_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WheelVelocitiesPublisher>());
  rclcpp::shutdown();
  return 0;
}