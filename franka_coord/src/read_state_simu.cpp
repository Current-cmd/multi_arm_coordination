// Simulated state reader: caches the latest joint_state_r{id} and serves it via read_state_r{id}.
#include <array>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "franka_coord/ros_utils.hpp"
#include "franka_coord_interfaces/srv/read_state.hpp"

using franka_coord_interfaces::srv::ReadState;

class ReadStateSimu : public rclcpp::Node
{
public:
  ReadStateSimu() : Node("read_state_simu")
  {
    robot_id_ = declare_parameter<int>("robot_id", 1);
    const auto id = std::to_string(robot_id_);
    srv_ = create_service<ReadState>(
        "read_state_r" + id,
        [this](const std::shared_ptr<ReadState::Request>, std::shared_ptr<ReadState::Response> res) {
          for (size_t i = 0; i < 7; ++i)
          {
            res->qinit[i] = q_[i];
            res->dqinit[i] = dq_[i];
          }
        });
    sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_state_r" + id, franka_coord::state_qos(),
        [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) {
          if (msg->position.size() < 7)
          {
            return;
          }
          for (size_t i = 0; i < 7; ++i)
          {
            q_[i] = msg->position[i];
            dq_[i] = msg->velocity.size() >= 7 ? msg->velocity[i] : 0.0;
          }
        });
    RCLCPP_INFO(get_logger(), "R%d state reader ready.", robot_id_);
  }

private:
  int robot_id_;
  std::array<double, 7> q_ = franka_coord::kHome;
  std::array<double, 7> dq_{};
  rclcpp::Service<ReadState>::SharedPtr srv_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // Single default (mutually exclusive) group: service and subscription never race.
  rclcpp::spin(std::make_shared<ReadStateSimu>());
  rclcpp::shutdown();
  return 0;
}
