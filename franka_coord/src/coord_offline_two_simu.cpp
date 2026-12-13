// Pairwise offline coordinator for robots (a, b) = pair_ir.
//
// Once both robots' goals arrive on give_goal_{a}_{b}: read both states, sample both time-optimal
// trajectories, build the collision matrix (pair_core), decide priority and the delay of the
// yielding robot, and report to coord_offline_all via initial_trajectories. A pair whose robots
// block each other (neither may go first) is reported with blocked=true.
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "franka_coord/pair_core.hpp"
#include "franka_coord/ros_utils.hpp"
#include "franka_coord_interfaces/srv/give_goal.hpp"
#include "franka_coord_interfaces/srv/read_state.hpp"
#include "franka_coord_interfaces/srv/send_two_trajs.hpp"

using franka_coord_interfaces::srv::GiveGoal;
using franka_coord_interfaces::srv::ReadState;
using franka_coord_interfaces::srv::SendTwoTrajs;
namespace fc = franka_coord;

class CoordOfflineTwo : public rclcpp::Node
{
public:
  CoordOfflineTwo()
  : Node("coord_offline_two", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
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
    mode_ = static_cast<int>(fc::param_or<int64_t>(*this, "offline_replanning_mode", 1));
    service_timeout_ = fc::param_or<double>(*this, "service_timeout", 10.0);
    collision_margin_ = fc::param_or<double>(*this, "collision_margin", 0.03);
    log_dir_ = fc::open_log_dir(*this, fc::param_or<std::string>(*this, "log_dir", ""));
    if (mode_ == 2)
    {
      RCLCPP_WARN(get_logger(), "offline_replanning_mode=2 (slow-down) is not implemented in the source; "
                                "it behaves exactly like delay mode.");
    }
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
    cli_coord_ = create_client<SendTwoTrajs>("initial_trajectories", rclcpp::ServicesQoS(), cb_clients_);
    // Created last: give_goal_nr can only reach a fully initialised node.
    srv_goal_ = create_service<GiveGoal>(
        "give_goal_" + std::to_string(ra_) + "_" + std::to_string(rb_),
        [this](const std::shared_ptr<GiveGoal::Request> req, std::shared_ptr<GiveGoal::Response> res) {
          onGoal(*req);
          res->received = true;
        });
    RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] Delay. Waiting for goals.", ra_, rb_);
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

    bool prior1 = pa.prior1, prior2 = pa.prior2;
    if (!prior1 && !prior2)
    {
      RCLCPP_ERROR(get_logger(), "[COORD(R%d,R%d)] Blocking. Cannot coordinate two trajectories (pair blocked).",
                   ra_, rb_);
      req_out->blocked = true;
    }
    else
    {
      // Delay of the yielding robot: for every colliding row i of the prior robot, the yielding
      // robot must still be below that row's lower collision boundary -> delay > max(i - lb(i)).
      const double margin = 0.2 * sample_size_max_;
      double delay1 = 0.0, delay2 = 0.0, slow1 = 1.0, slow2 = 1.0;
      if (prior1)
      {
        const auto ex = fc::pair::maxExceed(pa.b1);
        if (ex.exceed >= 0)
        {
          delay2 = (ex.exceed + margin) * pa.sample_time;
          slow2 = (ex.i_self + margin) / std::max(1, ex.i_other);
        }
      }
      if (prior2)
      {
        const auto ex = fc::pair::maxExceed(pa.b2);
        if (ex.exceed >= 0)
        {
          delay1 = (ex.exceed + margin) * pa.sample_time;
          slow1 = (ex.i_self + margin) / std::max(1, ex.i_other);
        }
      }
      // Both may go first and one has to wait: keep the cheaper option only.
      if (prior1 && prior2 && (delay1 > 0.0 || delay2 > 0.0))
      {
        if (delay2 <= delay1)
        {
          delay1 = 0.0;
          slow1 = 1.0;
          prior2 = false;
        }
        else
        {
          delay2 = 0.0;
          slow2 = 1.0;
          prior1 = false;
        }
      }
      RCLCPP_INFO(get_logger(),
                  "[COORD(R%d,R%d)] Collision-free trajectories exist. prior=(%d,%d) delay=(%.2f, %.2f) s "
                  "slow=(%.2f, %.2f) diag collisions=%d samples=(%d,%d)",
                  ra_, rb_, prior1, prior2, delay1, delay2, slow1, slow2, pa.num_collision_diag, pa.r1.n, pa.r2.n);
      req_out->prior1 = prior1;
      req_out->prior2 = prior2;
      req_out->delayfactor1 = delay1;
      req_out->delayfactor2 = delay2;
      req_out->slowfactor1 = slow1;
      req_out->slowfactor2 = slow2;
    }

    // Step 3 - report to the central coordinator
    if (fc::call_sync<SendTwoTrajs>(*this, cli_coord_, req_out, std::chrono::duration<double>(service_timeout_)))
    {
      RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] Initial goals sent.", ra_, rb_);
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "[COORD(R%d,R%d)] Failed to call service: send initial goals.", ra_, rb_);
    }
    resetRequest();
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
  int mode_ = 1;
  double service_timeout_ = 10.0;
  std::filesystem::path log_dir_;
  RobotSlot r1_, r2_;

  std::unique_ptr<robot_model_loader::RobotModelLoader> loader_;
  moveit::core::RobotModelPtr model_;
  std::unique_ptr<fc::geom::MeshCollisionChecker> checker_;
  double collision_margin_ = 0.03;

  rclcpp::CallbackGroup::SharedPtr cb_clients_;
  rclcpp::Client<ReadState>::SharedPtr cli_state_a_, cli_state_b_;
  rclcpp::Client<SendTwoTrajs>::SharedPtr cli_coord_;
  rclcpp::Service<GiveGoal>::SharedPtr srv_goal_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CoordOfflineTwo>();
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
