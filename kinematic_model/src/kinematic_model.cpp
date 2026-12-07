#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

class KinematicModel : public rclcpp::Node {
public:
  KinematicModel() : Node("kinematic_model") {
    subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
        "/wheel_speed", 10,
        std::bind(&KinematicModel::wheel_speed_callback, this, std::placeholders::_1));
    RCLCPP_INFO(get_logger(), "Initialized kinematic model node");
  }

private:
  void wheel_speed_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
    if (msg->data.size() != 4) {
      RCLCPP_WARN(get_logger(), "Expected 4 wheel speeds, got %zu", msg->data.size());
      return;
    }
    RCLCPP_INFO(get_logger(), "u = [%.2f, %.2f, %.2f, %.2f]",
                msg->data[0], msg->data[1], msg->data[2], msg->data[3]);
  }

  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KinematicModel>());
  rclcpp::shutdown();
  return 0;
}