#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "geometry_msgs/msg/twist.hpp"

class KinematicModel : public rclcpp::Node {
public:
  KinematicModel() : Node("kinematic_model") {
    subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
        "/wheel_speed", 10,
        std::bind(&KinematicModel::wheel_speed_callback, this, std::placeholders::_1));
    publisher_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    RCLCPP_INFO(get_logger(), "Initialized kinematic model node");
  }

private:
  void wheel_speed_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    if (msg->data.size() != 4) {
      RCLCPP_WARN(get_logger(), "Expected 4 wheel speeds, got %zu", msg->data.size());
      return;
    }
    const double u1 = msg->data[0];
    const double u2 = msg->data[1];
    const double u3 = msg->data[2];
    const double u4 = msg->data[3];

    geometry_msgs::msg::Twist twist;
    twist.linear.x = r_ / 4.0 * (u1 + u2 + u3 + u4);
    twist.linear.y = r_ / 4.0 * (-u1 + u2 - u3 + u4);
    twist.angular.z = r_ / (4.0 * (l_ + w_)) * (-u1 + u2 + u3 - u4);
    publisher_->publish(twist);
  }

  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;

  const double r_ = 0.05;
  const double l_ = 0.085;
  const double w_ = 0.134845;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KinematicModel>());
  rclcpp::shutdown();
  return 0;
}