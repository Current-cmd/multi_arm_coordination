// One-shot goal giver: sends robot `robot_id`'s goal (row `q_goal_num` of the goal table) to every
// pairwise coordinator give_goal_{i}_{j} that involves this robot, then exits (0 = all calls ok).
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "franka_coord/goal_table.hpp"
#include "franka_coord_interfaces/srv/give_goal.hpp"

using franka_coord_interfaces::srv::GiveGoal;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("give_goal");

  const int robot_id = node->declare_parameter<int>("robot_id", 1);
  const int robot_num = node->declare_parameter<int>("robot_num", 3);
  const double speed_factor = node->declare_parameter<double>("speed_factor", 0.05);
  const int q_goal_num = node->declare_parameter<int>("q_goal_num", 0);
  const double call_timeout = node->declare_parameter<double>("call_timeout", 20.0);
  const int call_attempts = node->declare_parameter<int>("call_attempts", 6);
  // With many processes, DDS may not yet have matched the server's reply channel to this freshly
  // started client when the service first appears; the reply would then be dropped. Give discovery
  // a moment, and retry (re-sending the same goal is idempotent in the pair coordinator).
  const double discovery_grace = node->declare_parameter<double>("discovery_grace", 1.0);
  const std::vector<double> goals = node->declare_parameter<std::vector<double>>("goals", franka_coord::kGoalTable);

  if (q_goal_num < 0 || static_cast<size_t>((q_goal_num + 1) * 7) > goals.size())
  {
    RCLCPP_ERROR(node->get_logger(), "q_goal_num %d out of range (table has %zu goals)", q_goal_num,
                 goals.size() / 7);
    rclcpp::shutdown();
    return 2;
  }

  auto req = std::make_shared<GiveGoal::Request>();
  req->robotid = static_cast<int8_t>(robot_id);
  req->speedfactor = speed_factor;
  for (size_t i = 0; i < 7; ++i)
  {
    req->qgoal[i] = goals[q_goal_num * 7 + i];
  }
  RCLCPP_INFO(node->get_logger(), "R%d goal #%d: [%.3f %.3f %.3f %.3f %.3f %.3f %.3f]", robot_id,
              q_goal_num, req->qgoal[0], req->qgoal[1], req->qgoal[2], req->qgoal[3], req->qgoal[4],
              req->qgoal[5], req->qgoal[6]);

  const auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(call_timeout));
  bool ok = true;
  for (int ir = 1; ir <= robot_num && rclcpp::ok(); ++ir)
  {
    if (ir == robot_id)
    {
      continue;
    }
    const int ir1 = std::min(ir, robot_id);
    const int ir2 = std::max(ir, robot_id);
    auto client = node->create_client<GiveGoal>("give_goal_" + std::to_string(ir1) + "_" + std::to_string(ir2));
    if (!client->wait_for_service(timeout))
    {
      RCLCPP_ERROR(node->get_logger(), "[COORD(R%d,R%d)] Failed to call R%d goal sending service (not available).",
                   ir1, ir2, robot_id);
      ok = false;
      continue;
    }
    rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(discovery_grace)));
    GiveGoal::Response::SharedPtr res;
    for (int attempt = 1; attempt <= call_attempts && rclcpp::ok() && !res; ++attempt)
    {
      auto fut = client->async_send_request(req);
      if (rclcpp::spin_until_future_complete(node, fut, timeout) == rclcpp::FutureReturnCode::SUCCESS)
      {
        res = fut.get();
      }
      else
      {
        client->remove_pending_request(fut);
        RCLCPP_WARN(node->get_logger(), "[COORD(R%d,R%d)] No reply to R%d goal (attempt %d/%d), retrying.", ir1,
                    ir2, robot_id, attempt, call_attempts);
      }
    }
    if (!res)
    {
      RCLCPP_ERROR(node->get_logger(), "[COORD(R%d,R%d)] Failed to call R%d goal sending service (timeout).",
                   ir1, ir2, robot_id);
      ok = false;
      continue;
    }
    RCLCPP_INFO(node->get_logger(), "[COORD(R%d,R%d)] R%d goal sent.", ir1, ir2, robot_id);
    if (!res->received)
    {
      RCLCPP_WARN(node->get_logger(), "[COORD(R%d,R%d)] Goal not accepted.", ir1, ir2);
    }
  }
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
