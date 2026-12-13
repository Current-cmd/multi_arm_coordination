// Looping goal giver: drives all robots through repeated rounds
//   goals -> home -> goals -> home -> ...
// or, with `route` (K stops x robot_num goal ids, stop-major), a longer turn per cycle:
//   stop 1 -> stop 2 -> ... -> stop K -> home -> stop 1 -> ...
// Each round sends every robot's target to every pairwise coordinator (give_goal_{i}_{j}), so the
// coordinators re-plan and re-coordinate from the robots' current states. The next round starts
// only after every robot has reached its target and held it for `hold_time` seconds.
// cycles = number of goals->home cycles (0 = forever).
#include <array>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "franka_coord/goal_table.hpp"
#include "franka_coord/ros_utils.hpp"
#include "franka_coord_interfaces/srv/give_goal.hpp"

using franka_coord_interfaces::srv::GiveGoal;
using namespace std::chrono_literals;

class GoalSequencer : public rclcpp::Node
{
public:
  GoalSequencer() : Node("goal_sequencer")
  {
    robot_num_ = declare_parameter<int>("robot_num", 3);
    goal_ids_ = declare_parameter<std::vector<int64_t>>("goal_ids", std::vector<int64_t>{6, 9, 10});
    home_id_ = declare_parameter<int>("home_goal", 0);
    speed_factor_ = declare_parameter<double>("speed_factor", 0.05);
    cycles_ = declare_parameter<int>("cycles", 0);
    hold_time_ = declare_parameter<double>("hold_time", 2.0);
    round_timeout_ = declare_parameter<double>("round_timeout", 180.0);
    call_timeout_ = declare_parameter<double>("call_timeout", 20.0);
    call_attempts_ = declare_parameter<int>("call_attempts", 6);
    table_ = declare_parameter<std::vector<double>>("goals", franka_coord::kGoalTable);
    auto route = declare_parameter<std::vector<int64_t>>("route", std::vector<int64_t>{-1});
    if (route.size() == 1 && route[0] < 0)
    {
      route.clear();  // [-1] = no route (launch cannot pass an empty list)
    }

    if (static_cast<int>(goal_ids_.size()) != robot_num_)
    {
      throw std::runtime_error("goal_ids must have robot_num entries");
    }
    // Stops of one turn (the turn always ends at home): the route if given, else just goal_ids.
    const auto& flat = route.empty() ? goal_ids_ : route;
    if (flat.size() % robot_num_ != 0)
    {
      throw std::runtime_error("route must have a multiple of robot_num entries");
    }
    for (size_t k = 0; k < flat.size(); k += robot_num_)
    {
      std::vector<int> stop;
      for (int i = 0; i < robot_num_; ++i)
      {
        checkGoal(static_cast<int>(flat[k + i]));
        stop.push_back(static_cast<int>(flat[k + i]));
      }
      stops_.push_back(stop);
    }
    stops_.push_back(std::vector<int>(robot_num_, home_id_));
    checkGoal(home_id_);

    q_.assign(robot_num_, std::nullopt);
    for (int i = 1; i <= robot_num_; ++i)
    {
      subs_.push_back(create_subscription<sensor_msgs::msg::JointState>(
          "joint_state_r" + std::to_string(i), franka_coord::state_qos(),
          [this, i](const sensor_msgs::msg::JointState::ConstSharedPtr msg) {
            if (msg->position.size() >= 7)
            {
              std::array<double, 7> q;
              std::copy(msg->position.begin(), msg->position.begin() + 7, q.begin());
              q_[i - 1] = q;
            }
          }));
      for (int j = i + 1; j <= robot_num_; ++j)
      {
        clients_[{i, j}] = create_client<GiveGoal>("give_goal_" + std::to_string(i) + "_" + std::to_string(j));
      }
    }
  }

  // Runs the rounds; returns the process exit code.
  int run()
  {
    if (!waitForServices())
    {
      return 1;
    }
    const int per_cycle = static_cast<int>(stops_.size());
    const int rounds = cycles_ > 0 ? per_cycle * cycles_ : -1;
    for (int r = 0; rclcpp::ok() && (rounds < 0 || r < rounds); ++r)
    {
      const int k = r % per_cycle;
      const std::vector<int>& targets = stops_[k];
      std::string what = "home";
      if (k + 1 < per_cycle)
      {
        what = per_cycle == 2 ? "goals" : "stop " + std::to_string(k + 1) + "/" + std::to_string(per_cycle - 1);
        what += " [";
        for (int i = 0; i < robot_num_; ++i)
        {
          what += (i ? "," : "") + std::to_string(targets[i]);
        }
        what += "]";
      }
      RCLCPP_INFO(get_logger(), "=== Round %d (cycle %d%s): moving to %s ===", r + 1, r / per_cycle + 1,
                  cycles_ > 0 ? ("/" + std::to_string(cycles_)).c_str() : "", what.c_str());
      if (!sendRound(targets))
      {
        return rclcpp::ok() ? 1 : 0;  // interrupted (Ctrl-C) is not a failure
      }
      if (!waitReached(targets))
      {
        if (!rclcpp::ok())
        {
          return 0;  // interrupted (Ctrl-C) while the robots were moving
        }
        RCLCPP_ERROR(get_logger(), "Round %d: robots did not reach their targets within %.0f s; stopping.", r + 1,
                     round_timeout_);
        return 1;
      }
      RCLCPP_INFO(get_logger(), "Round %d done: all %d robots at their targets.", r + 1, robot_num_);
    }
    RCLCPP_INFO(get_logger(), "Finished %d cycle(s).", cycles_);
    return 0;
  }

private:
  void checkGoal(int g) const
  {
    if (g < 0 || static_cast<size_t>((g + 1) * 7) > table_.size())
    {
      throw std::runtime_error("goal index " + std::to_string(g) + " out of range");
    }
  }

  std::array<double, 7> goal(int g) const
  {
    std::array<double, 7> q;
    for (size_t k = 0; k < 7; ++k)
    {
      q[k] = table_[g * 7 + k];
    }
    return q;
  }

  bool waitForServices()
  {
    for (auto& [pair, cli] : clients_)
    {
      while (rclcpp::ok() && !cli->wait_for_service(2s))
      {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for %s ...", cli->get_service_name());
      }
    }
    // Let DDS match the reply channels of these new clients before the first request.
    rclcpp::sleep_for(1s);
    return rclcpp::ok();
  }

  bool call(const rclcpp::Client<GiveGoal>::SharedPtr& cli, int robot, int g)
  {
    auto req = std::make_shared<GiveGoal::Request>();
    req->robotid = static_cast<int8_t>(robot);
    req->speedfactor = speed_factor_;
    req->qgoal = goal(g);
    const auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(call_timeout_));
    for (int attempt = 1; attempt <= call_attempts_ && rclcpp::ok(); ++attempt)
    {
      auto fut = cli->async_send_request(req);
      if (rclcpp::spin_until_future_complete(shared_from_this(), fut, timeout) == rclcpp::FutureReturnCode::SUCCESS)
      {
        return true;
      }
      cli->remove_pending_request(fut);
      RCLCPP_WARN(get_logger(), "No reply from %s for R%d (attempt %d/%d), retrying.", cli->get_service_name(), robot,
                  attempt, call_attempts_);
    }
    RCLCPP_ERROR(get_logger(), "Failed to call %s for R%d.", cli->get_service_name(), robot);
    return false;
  }

  bool sendRound(const std::vector<int>& targets)
  {
    for (auto& [pair, cli] : clients_)
    {
      // The second call completes the pair and triggers its coordination.
      if (!call(cli, pair.first, targets[pair.first - 1]) || !call(cli, pair.second, targets[pair.second - 1]))
      {
        return false;
      }
    }
    return true;
  }

  bool atTarget(int i, int g) const
  {
    if (!q_[i])
    {
      return false;
    }
    const auto qg = goal(g);
    for (size_t k = 0; k < 7; ++k)
    {
      if (std::abs((*q_[i])[k] - qg[k]) > 1e-3)
      {
        return false;
      }
    }
    return true;
  }

  bool waitReached(const std::vector<int>& targets)
  {
    const auto deadline = now() + rclcpp::Duration::from_seconds(round_timeout_);
    std::optional<rclcpp::Time> since;
    while (rclcpp::ok() && now() < deadline)
    {
      rclcpp::spin_some(shared_from_this());
      bool all = true;
      for (int i = 0; i < robot_num_; ++i)
      {
        all = all && atTarget(i, targets[i]);
      }
      if (all)
      {
        if (!since)
        {
          since = now();
        }
        if ((now() - *since).seconds() >= hold_time_)
        {
          return true;
        }
      }
      else
      {
        since.reset();
      }
      rclcpp::sleep_for(20ms);
    }
    return false;
  }

  int robot_num_;
  std::vector<int64_t> goal_ids_;
  int home_id_;
  double speed_factor_;
  int cycles_;
  double hold_time_;
  double round_timeout_;
  double call_timeout_;
  int call_attempts_;
  std::vector<double> table_;
  std::vector<std::vector<int>> stops_;  // targets per round of one turn; the last is home
  std::vector<std::optional<std::array<double, 7>>> q_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr> subs_;
  std::map<std::pair<int, int>, rclcpp::Client<GiveGoal>::SharedPtr> clients_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GoalSequencer>();
  const int code = node->run();  // the node is spun from inside run()
  rclcpp::shutdown();
  return code;
}
