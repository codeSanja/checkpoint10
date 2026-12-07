#include <chrono>
#include <cmath>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class EightTrajectory : public rclcpp::Node {
public:
  EightTrajectory() : Node("eight_trajectory") {
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&EightTrajectory::odom_callback, this, std::placeholders::_1));
    wheel_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>("/wheel_speed", 10);
    control_timer_ = create_wall_timer(100ms, std::bind(&EightTrajectory::control_callback, this));
    RCLCPP_INFO(get_logger(), "Initialized eight trajectory node");
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    x_ = msg->pose.pose.position.x;
    y_ = msg->pose.pose.position.y;
    tf2::Quaternion q(msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
                      msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
    double roll, pitch;
    tf2::Matrix3x3(q).getRPY(roll, pitch, phi_);
    odom_received_ = true;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "x = %.3f, y = %.3f, phi = %.3f", x_, y_, phi_);
  }

  void control_callback() {
    if (!odom_received_) {
      return;
    }
    double wz, vx, vy;
    velocity2twist(0.0, 0.1, 0.0, wz, vx, vy);
    std_msgs::msg::Float32MultiArray msg;
    msg.data = twist2wheels(wz, vx, vy);
    wheel_publisher_->publish(msg);
  }

  void velocity2twist(double dphi, double dx, double dy, double &wz, double &vx, double &vy) {
    wz = dphi;
    vx = std::cos(phi_) * dx + std::sin(phi_) * dy;
    vy = -std::sin(phi_) * dx + std::cos(phi_) * dy;
  }

  std::vector<float> twist2wheels(double wz, double vx, double vy) {
    std::vector<float> u(4);
    u[0] = (-(l_ + w_) * wz + vx - vy) / r_;
    u[1] = ((l_ + w_) * wz + vx + vy) / r_;
    u[2] = ((l_ + w_) * wz + vx - vy) / r_;
    u[3] = (-(l_ + w_) * wz + vx + vy) / r_;
    return u;
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr wheel_publisher_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  double x_ = 0.0;
  double y_ = 0.0;
  double phi_ = 0.0;
  bool odom_received_ = false;

  const double r_ = 0.05;
  const double l_ = 0.085;
  const double w_ = 0.134845;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EightTrajectory>());
  rclcpp::shutdown();
  return 0;
}