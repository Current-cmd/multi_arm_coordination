// Pairwise online coordinator for robots (a, b) = pair_ir.
//
// Once both robots' goals arrive on give_goal_{a}_{b}: read both states, sample both trajectories,
// build the collision matrix (pair_core) and decide which robot goes first. The yielding robot
// gets a temporary goal: the last sample that is collision-free with every remaining sample of the
// prior robot. Both goals go to coord_online_all (initial_temp_goal). While the prior robot moves,
// its joint states advance its progress along its sampled path and the yielding robot's temporary
// goal is raised (update_temp_goal, fire-and-forget). Blocked pairs are reported with blocked=true.
#include <cmath>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "franka_coord/pair_core.hpp"
#include "franka_coord/ros_utils.hpp"
#include "franka_coord_interfaces/srv/give_goal.hpp"
#include "franka_coord_interfaces/srv/read_state.hpp"
#include "franka_coord_interfaces/srv/send_two_trajs.hpp"

using franka_coord_interfaces::srv::GiveGoal;
using franka_coord_interfaces::srv::ReadState;
using franka_coord_interfaces::srv::SendTwoTrajs;
namespace fc = franka_coord;

class CoordOnlineTwo : public rclcpp::Node
{
public:
  CoordOnlineTwo()
  : Node("coord_online_two", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    const auto pair = fc::param_or<std::vector<int64_t>>(*this, "pair_ir", {});
    if (pair.size() != 2)
    {
      throw std::runtime_error("parameter pair_ir must be [a, b]");
    }
    ra_ = static_cast<int>(pair[0]);
    rb_ = static_cast<int>(pair[1]);
    robot_distance_ = fc::param_or<double>(*this, "robot_distance", 0.67);
    sample_size_max_ = static_cast<int>(fc::param_or<int64_t>(*this, "sample_size_max", 100));
    service_timeout_ = fc::param_or<double>(*this, "service_timeout", 10.0);
    collision_margin_ = fc::param_or<double>(*this, "collision_margin", 0.03);
    log_dir_ = fc::open_log_dir(*this, fc::param_or<std::string>(*this, "log_dir", ""));
  }

  // Needs shared_from_this(), so it runs after construction.
  bool init()
  {
    loader_ = std::make_unique<robot_model_loader::RobotModelLoader>(shared_from_this(), "robot_description", false);
    model_ = loader_->getModel();
    if (!model_ || !model_->hasJointModelGroup("panda_arm"))
    {
      RCLCPP_FATAL(get_logger(), "Could not load the Panda robot model (robot_description / panda_arm).");
      return false;
    }
    checker_ = std::make_unique<fc::geom::MeshCollisionChecker>(model_, collision_margin_);

    cb_clients_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    cli_state_a_ = create_client<ReadState>("read_state_r" + std::to_string(ra_), rclcpp::ServicesQoS(), cb_clients_);
    cli_state_b_ = create_client<ReadState>("read_state_r" + std::to_string(rb_), rclcpp::ServicesQoS(), cb_clients_);
    cli_coord_ = create_client<SendTwoTrajs>("initial_temp_goal", rclcpp::ServicesQoS(), cb_clients_);
    cli_update_ = create_client<SendTwoTrajs>("update_temp_goal", rclcpp::ServicesQoS(), cb_clients_);
    // Joint-state subscriptions share the default group with give_goal: pair state is never
    // touched concurrently. R_a's progress raises R_b's temp goal and vice versa.
    sub_a_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_state_r" + std::to_string(ra_), fc::state_qos(),
        [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) { onPriorState(*msg, true); });
    sub_b_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_state_r" + std::to_string(rb_), fc::state_qos(),
        [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) { onPriorState(*msg, false); });
    prune_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      cli_update_->prune_requests_older_than(std::chrono::system_clock::now() - std::chrono::seconds(10));
    });
    // Created last: give_goal_nr can only reach a fully initialised node.
    srv_goal_ = create_service<GiveGoal>(
        "give_goal_" + std::to_string(ra_) + "_" + std::to_string(rb_),
        [this](const std::shared_ptr<GiveGoal::Request> req, std::shared_ptr<GiveGoal::Response> res) {
          onGoal(*req);
          res->received = true;
        });
    RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] Waiting for goals.", ra_, rb_);
    return true;
  }

private:
  struct RobotSlot
  {
    int id = 0;  // 0 until this robot's goal arrived
    bool changed = false;
    double speed = 0.0;
    std::array<double, 7> q_init = fc::kHome;
    std::array<double, 7> q_goal = fc::kHome;
    std::array<double, 7> dq_init{};
  };

  static void storeGoal(RobotSlot& s, const GiveGoal::Request& req)
  {
    s.id = req.robotid;
    bool change = std::abs(s.speed - req.speedfactor) > 0.0;
    for (size_t i = 0; i < 7; ++i)
    {
      change = change || std::abs(s.q_goal[i] - req.qgoal[i]) > 0.0;
    }
    s.changed = s.changed || change;
    if (change)
    {
      s.speed = req.speedfactor;
      for (size_t i = 0; i < 7; ++i)
      {
        s.q_goal[i] = req.qgoal[i];
      }
    }
  }

  bool readState(const rclcpp::Client<ReadState>::SharedPtr& cli, RobotSlot& s)
  {
    auto req = std::make_shared<ReadState::Request>();
    req->robotid = static_cast<int8_t>(s.id);
    auto res = fc::call_sync<ReadState>(*this, cli, req, std::chrono::duration<double>(service_timeout_));
    if (!res)
    {
      RCLCPP_ERROR(get_logger(), "Failed to call read R%d state service", s.id);
      return false;
    }
    for (size_t i = 0; i < 7; ++i)
    {
      s.q_init[i] = res->qinit[i];
      s.dq_init[i] = res->dqinit[i];
    }
    return true;
  }

  void resetRequest()
  {
    r1_.changed = r2_.changed = false;
    r1_.id = r2_.id = 0;
  }

  void onGoal(const GiveGoal::Request& req)
  {
    RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] R%d goal got.", ra_, rb_, req.robotid);
    if (req.robotid == ra_)
    {
      storeGoal(r1_, req);
    }
    if (req.robotid == rb_)
    {
      storeGoal(r2_, req);
    }
    if (!(r1_.id && r2_.id && (r1_.changed || r2_.changed)))
    {
      return;
    }
    RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] New goals got.", ra_, rb_);

    // Step 1 - read initial states
    if (!readState(cli_state_a_, r1_) || !readState(cli_state_b_, r2_))
    {
      resetRequest();
      return;
    }

    // Step 2 - collision check
    RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] Calculating coordinated trajetories...", ra_, rb_);
    const fc::pair::RobotQuery q1{r1_.speed, r1_.q_init, r1_.q_goal, r1_.dq_init, fc::geom::basePosition(ra_, robot_distance_)};
    const fc::pair::RobotQuery q2{r2_.speed, r2_.q_init, r2_.q_goal, r2_.dq_init, fc::geom::basePosition(rb_, robot_distance_)};
    const auto t0 = std::chrono::steady_clock::now();
    const auto pa = fc::pair::analyzePair(*checker_, q1, q2, sample_size_max_);
    RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] mesh collision matrix computed in %.2f s", ra_, rb_,
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    writeCollisionMatrix(pa);

    auto req_out = std::make_shared<SendTwoTrajs::Request>();
    req_out->robotid1 = static_cast<int8_t>(ra_);
    req_out->robotid2 = static_cast<int8_t>(rb_);
    req_out->speedfactor1 = r1_.speed;
    req_out->speedfactor2 = r2_.speed;
    for (size_t i = 0; i < 7; ++i)
    {
      req_out->qgoal1[i] = pa.r1.q.back()[i];
      req_out->qgoal2[i] = pa.r2.q.back()[i];
    }

    new_motion_1_ = new_motion_2_ = false;
    bool prior1 = pa.prior1, prior2 = pa.prior2;
    if (!prior1 && !prior2)
    {
      RCLCPP_ERROR(get_logger(), "[COORD(R%d,R%d)] Deadlock. Cannot coordinate two trajectories (pair blocked).",
                   ra_, rb_);
      req_out->blocked = true;
    }
    else
    {
      // Slow factors only serve as the tie-break when both robots could go first.
      const double margin = std::ceil(3.0 / pa.sample_time);
      double slow1 = 1.0, slow2 = 1.0;
      if (prior1)
      {
        const auto ex = fc::pair::maxExceed(pa.b1);
        if (ex.exceed >= 0)
        {
          slow2 = (ex.i_self + margin) / std::max(1, ex.i_other);
        }
      }
      if (prior2)
      {
        const auto ex = fc::pair::maxExceed(pa.b2);
        if (ex.exceed >= 0)
        {
          slow1 = (ex.i_self + margin) / std::max(1, ex.i_other);
        }
      }
      if (prior1 && prior2)
      {
        if (slow1 < slow2)
        {
          prior1 = false;  // R1 yields less: let R2 go first
        }
        else
        {
          prior2 = false;
        }
      }
      prior1_ = prior1;
      prior2_ = prior2;
      pa_ = pa;
      r1_init_ = r1_.q_init;
      r2_init_ = r2_.q_init;
      qi_current_1_ = qi_current_2_ = 0;
      qi_goal_1_ = pa.r1.n - 1;
      qi_goal_2_ = pa.r2.n - 1;
      if (prior1)
      {
        qi_goal_2_ = fc::pair::tempGoalIndex(pa.b1, 0, pa.r2.n);
      }
      if (prior2)
      {
        qi_goal_1_ = fc::pair::tempGoalIndex(pa.b2, 0, pa.r1.n);
      }
      RCLCPP_INFO(get_logger(),
                  "[COORD(R%d,R%d)] Collision-free trajectories exist. prior=(%d,%d) temp goals=(%d/%d, %d/%d) "
                  "diag collisions=%d",
                  ra_, rb_, prior1, prior2, qi_goal_1_, pa.r1.n - 1, qi_goal_2_, pa.r2.n - 1, pa.num_collision_diag);
      fillTempGoals(*req_out);
      req_out->qigoal1 = 1.0;
      req_out->qigoal2 = 1.0;
    }

    // Step 3 - report to the central coordinator
    if (fc::call_sync<SendTwoTrajs>(*this, cli_coord_, req_out, std::chrono::duration<double>(service_timeout_)))
    {
      RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] Initial goals sent.", ra_, rb_);
      if (!req_out->blocked)
      {
        // Only start online updates once the central coordinator has the initial goals.
        new_motion_1_ = req_out->qigoalt1 < 1.0;
        new_motion_2_ = req_out->qigoalt2 < 1.0;
      }
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "[COORD(R%d,R%d)] Failed to call service: send initial goals.", ra_, rb_);
    }
    resetRequest();
  }

  void fillTempGoals(SendTwoTrajs::Request& r) const
  {
    r.qigoalt1 = qi_goal_1_ / static_cast<double>(std::max(1, pa_.r1.n - 1));
    r.qigoalt2 = qi_goal_2_ / static_cast<double>(std::max(1, pa_.r2.n - 1));
    for (size_t i = 0; i < 7; ++i)
    {
      r.qgoalt1[i] = pa_.r1.q[qi_goal_1_][i];
      r.qgoalt2[i] = pa_.r2.q[qi_goal_2_][i];
    }
  }

  // Joint state of robot a (prior_is_a) or b. If that robot has priority and the other one is
  // waiting, advance the prior robot's progress index and raise the other's temporary goal.
  void onPriorState(const sensor_msgs::msg::JointState& msg, bool prior_is_a)
  {
    const bool active = prior_is_a ? (prior1_ && new_motion_2_) : (prior2_ && new_motion_1_);
    if (!active || msg.position.size() < 7)
    {
      return;
    }
    const auto& traj = prior_is_a ? pa_.r1 : pa_.r2;
    const auto& q0 = prior_is_a ? r1_init_ : r2_init_;
    int& qi_cur = prior_is_a ? qi_current_1_ : qi_current_2_;
    // A sample counts as passed when every joint has travelled at least as far from the start.
    auto passed = [&](int k) {
      for (size_t i = 0; i < 7; ++i)
      {
        if (std::abs(traj.q[k][i] - q0[i]) - std::abs(msg.position[i] - q0[i]) > 1e-5)
        {
          return false;
        }
      }
      return true;
    };
    const int before = qi_cur;
    while (qi_cur < traj.n - 1 && passed(qi_cur))
    {
      ++qi_cur;
    }
    if (qi_cur != before)
    {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "[COORD(R%d,R%d)] R%d move to %d", ra_, rb_,
                           prior_is_a ? ra_ : rb_, qi_cur);
    }

    const auto& bp = prior_is_a ? pa_.b1 : pa_.b2;
    const int n_other = prior_is_a ? pa_.r2.n : pa_.r1.n;
    int& qi_goal_other = prior_is_a ? qi_goal_2_ : qi_goal_1_;
    const int qi_goal_t = fc::pair::tempGoalIndex(bp, qi_cur, n_other);
    if (qi_goal_t <= qi_goal_other)
    {
      return;
    }
    qi_goal_other = qi_goal_t;
    if (qi_goal_other == n_other - 1)
    {
      (prior_is_a ? new_motion_2_ : new_motion_1_) = false;
    }
    auto req = std::make_shared<SendTwoTrajs::Request>();
    req->robotid1 = static_cast<int8_t>(ra_);
    req->robotid2 = static_cast<int8_t>(rb_);
    fillTempGoals(*req);
    if (fc::send_async<SendTwoTrajs>(*this, cli_update_, req))
    {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "[COORD(R%d,R%d)] R%d temp goal updated.", ra_, rb_,
                           prior_is_a ? rb_ : ra_);
    }
  }

  void writeCollisionMatrix(const fc::pair::PairAnalysis& pa)
  {
    if (log_dir_.empty())
    {
      return;
    }
    std::ofstream f(log_dir_ / ("CM_" + std::to_string(ra_) + "_" + std::to_string(rb_) + ".txt"));
    for (int i = 0; i < pa.cm.rows(); ++i)
    {
      for (int j = 0; j < pa.cm.cols(); ++j)
      {
        f << pa.cm(i, j) << " ";
      }
      f << "\n";
    }
  }

  int ra_ = 0, rb_ = 0;
  double robot_distance_ = 0.67;
  int sample_size_max_ = 100;
  double service_timeout_ = 10.0;
  std::filesystem::path log_dir_;
  RobotSlot r1_, r2_;

  // Online state of the last coordinated motion.
  fc::pair::PairAnalysis pa_;
  bool prior1_ = false, prior2_ = false;
  bool new_motion_1_ = false, new_motion_2_ = false;
  std::array<double, 7> r1_init_{}, r2_init_{};
  int qi_current_1_ = 0, qi_current_2_ = 0;
  int qi_goal_1_ = 0, qi_goal_2_ = 0;

  std::unique_ptr<robot_model_loader::RobotModelLoader> loader_;
  moveit::core::RobotModelPtr model_;
  std::unique_ptr<fc::geom::MeshCollisionChecker> checker_;
  double collision_margin_ = 0.03;

  rclcpp::CallbackGroup::SharedPtr cb_clients_;
  rclcpp::Client<ReadState>::SharedPtr cli_state_a_, cli_state_b_;
  rclcpp::Client<SendTwoTrajs>::SharedPtr cli_coord_, cli_update_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_a_, sub_b_;
  rclcpp::TimerBase::SharedPtr prune_timer_;
  rclcpp::Service<GiveGoal>::SharedPtr srv_goal_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CoordOnlineTwo>();
  if (!node->init())
  {
    rclcpp::shutdown();
    return 1;
  }
  // Service in the default (mutually exclusive) group, clients in a reentrant group: blocking
  // call_sync inside the service callback is answered on another executor thread.
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
