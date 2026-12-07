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
    if (!targets_initialized_) {
      target_x_ = x_;
      target_y_ = y_;
      target_phi_ = phi_;
      targets_initialized_ = true;
    }
    if (waypoint_index_ >= waypoints_.size()) {
      if (stop_ticks_ == 0) {
        RCLCPP_INFO(get_logger(), "Figure eight finished");
      }
      publish_wheels(0.0, 0.0, 0.0);
      stop_ticks_++;
      if (stop_ticks_ >= 10) {
        control_timer_->cancel();
        rclcpp::shutdown();
      }
      return;
    }
    if (!segment_started_) {
      start_segment();
    }

    const double ex = target_x_ - x_;
    const double ey = target_y_ - y_;
    const double ephi = normalize(target_phi_ - phi_);

    if (std::hypot(ex, ey) < pos_tolerance_ && std::abs(ephi) < yaw_tolerance_) {
      RCLCPP_INFO(get_logger(), "Reached waypoint %zu: x = %.3f, y = %.3f, phi = %.3f",
                  waypoint_index_ + 1, x_, y_, phi_);
      waypoint_index_++;
      segment_started_ = false;
      return;
    }

    double dx = k_ * ex;
    double dy = k_ * ey;
    double dphi = k_ * ephi;
    const double speed = std::hypot(dx, dy);
    if (speed > max_speed_) {
      const double scale = max_speed_ / speed;
      dx *= scale;
      dy *= scale;
      dphi *= scale;
    }

    double wz, vx, vy;
    velocity2twist(dphi, dx, dy, wz, vx, vy);
    publish_wheels(wz, vx, vy);
  }

  void start_segment() {
    const std::vector<double> &w = waypoints_[waypoint_index_];
    target_phi_ = normalize(target_phi_ + w[0]);
    target_x_ = target_x_ + w[1];
    target_y_ = target_y_ + w[2];
    segment_started_ = true;
    RCLCPP_INFO(get_logger(), "Waypoint %zu: target x = %.3f, y = %.3f, phi = %.3f",
                waypoint_index_ + 1, target_x_, target_y_, target_phi_);
  }

  double normalize(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  void publish_wheels(double wz, double vx, double vy) {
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

  const std::vector<std::vector<double>> waypoints_ = {
      {0.0, 1.0, -1.0},
      {0.0, 1.0, 1.0},
      {0.0, 1.0, 1.0},
      {-1.5708, 1.0, -1.0},
      {-1.5708, -1.0, -1.0},
      {0.0, -1.0, 1.0},
      {0.0, -1.0, 1.0},
      {0.0, -1.0, -1.0}};
  size_t waypoint_index_ = 0;
  bool targets_initialized_ = false;
  bool segment_started_ = false;
  double target_x_ = 0.0;
  double target_y_ = 0.0;
  double target_phi_ = 0.0;

  const double k_ = 1.0;
  const double max_speed_ = 0.3;
  const double pos_tolerance_ = 0.05;
  const double yaw_tolerance_ = 0.05;
  int stop_ticks_ = 0;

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