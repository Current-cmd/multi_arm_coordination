// Central online coordinator.
//
// initial_temp_goal: collects one report per pair (final goals + per-pair temporary goals with
//   their normalised progress qi in [0,1]); each robot starts towards the most conservative
//   (smallest qi) temporary goal. One TrajPara per robot is published (transient local).
// update_temp_goal: a pair raises one of its temporary goals; whenever the most conservative
//   temporary goal of a robot rises, it is forwarded to control_online via temp_goal_r{i}
//   (fire-and-forget).
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>

#include "franka_coord/ros_utils.hpp"
#include "franka_coord_interfaces/msg/traj_para.hpp"
#include "franka_coord_interfaces/srv/send_traj_para.hpp"
#include "franka_coord_interfaces/srv/send_two_trajs.hpp"

using franka_coord_interfaces::msg::TrajPara;
using franka_coord_interfaces::srv::SendTrajPara;
using franka_coord_interfaces::srv::SendTwoTrajs;

class CoordOnlineAll : public rclcpp::Node
{
public:
  CoordOnlineAll() : Node("coord_online_all")
  {
    robot_num_ = declare_parameter<int>("robot_num", 3);
    start_delay_ = declare_parameter<double>("start_delay", 3.0);
    pair_timeout_ = declare_parameter<double>("pair_timeout", 30.0);
    const int n = robot_num_;
    speed_factors_.assign(n, 0.0);  // ROS 1 used resize(1, n): heap overflow
    q_goal_t_.setZero(n, 7 * n);
    qi_goal_t_.setOnes(n, n);
    last_sent_qi_.assign(n, 0.0);
    cb_clients_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    for (int i = 1; i <= n; ++i)
    {
      const auto id = std::to_string(i);
      pubs_.push_back(create_publisher<TrajPara>("traj_parameter_r" + id, franka_coord::traj_qos()));
      temp_goal_clients_.push_back(
          create_client<SendTrajPara>("temp_goal_r" + id, rclcpp::ServicesQoS(), cb_clients_));
    }
    resetInitial();
    srv_init_ = create_service<SendTwoTrajs>(
        "initial_temp_goal",
        [this](const std::shared_ptr<SendTwoTrajs::Request> req, std::shared_ptr<SendTwoTrajs::Response> res) {
          onInitial(*req);
          res->received = true;
        });
    srv_update_ = create_service<SendTwoTrajs>(
        "update_temp_goal",
        [this](const std::shared_ptr<SendTwoTrajs::Request> req, std::shared_ptr<SendTwoTrajs::Response> res) {
          onUpdate(*req);
          res->received = true;
        });
    prune_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
      for (auto& c : temp_goal_clients_)
      {
        c->prune_requests_older_than(std::chrono::system_clock::now() - std::chrono::seconds(10));
      }
    });
    RCLCPP_INFO(get_logger(), "Waiting for initial goals from sub-coordinators. robot num = %d", n);
  }

private:
  void resetInitial()
  {
    got_.setZero(robot_num_, robot_num_);
    blocked_.clear();
    if (timeout_timer_)
    {
      timeout_timer_->cancel();
      timeout_timer_.reset();
    }
  }

  void setGoal(int row, int col, const std::array<double, 7>& q)
  {
    for (int j = 0; j < 7; ++j)
    {
      q_goal_t_(row, col * 7 + j) = q[j];
    }
  }

  void onInitial(const SendTwoTrajs::Request& req)
  {
    const int r1 = req.robotid1, r2 = req.robotid2;
    const int i1 = r1 - 1, i2 = r2 - 1;
    if (i1 < 0 || i2 < 0 || i1 >= robot_num_ || i2 >= robot_num_)
    {
      RCLCPP_ERROR(get_logger(), "Pair (R%d,R%d) out of range for robot_num=%d", r1, r2, robot_num_);
      return;
    }
    RCLCPP_INFO(get_logger(), "[COORD(R%d,R%d)] Initial goals got.", r1, r2);
    if (!timeout_timer_)
    {
      timeout_timer_ = create_wall_timer(std::chrono::duration<double>(pair_timeout_), [this] { onTimeout(); });
    }
    if (req.blocked)
    {
      blocked_.insert({r1, r2});
    }
    else
    {
      speed_factors_[i1] = req.speedfactor1;
      speed_factors_[i2] = req.speedfactor2;
      setGoal(i1, i1, req.qgoal1);
      setGoal(i1, i2, req.qgoalt1);
      setGoal(i2, i1, req.qgoalt2);
      setGoal(i2, i2, req.qgoal2);
      qi_goal_t_(i1, i1) = req.qigoal1;
      qi_goal_t_(i1, i2) = req.qigoalt1;
      qi_goal_t_(i2, i1) = req.qigoalt2;
      qi_goal_t_(i2, i2) = req.qigoal2;
    }
    got_(i1, i1) = got_(i1, i2) = got_(i2, i1) = got_(i2, i2) = 1;
    if (got_.minCoeff() == 0)
    {
      return;
    }
    RCLCPP_INFO(get_logger(), "Got initial goals from all sub-coordinators.");
    if (!blocked_.empty())
    {
      std::ostringstream os;
      for (const auto& p : blocked_)
      {
        os << " (R" << p.first << ",R" << p.second << ")";
      }
      RCLCPP_ERROR(get_logger(), "Coordination failed: blocked pair(s)%s (Deadlock). No trajectories published.",
                   os.str().c_str());
      resetInitial();
      return;
    }
    RCLCPP_INFO_STREAM(get_logger(), "qi_goal_t:\n" << qi_goal_t_);

    const rclcpp::Time start = now() + rclcpp::Duration::from_seconds(start_delay_);
    for (int i = 0; i < robot_num_; ++i)
    {
      int argmin = 0;
      const double qi = qi_goal_t_.row(i).minCoeff(&argmin);
      last_sent_qi_[i] = qi;
      TrajPara para;
      para.robotid = static_cast<int8_t>(i + 1);
      para.speedfactor = speed_factors_[i];
      para.slowfactor = 1.0;
      for (int j = 0; j < 7; ++j)
      {
        para.qgoalt[j] = q_goal_t_(i, argmin * 7 + j);
        para.qgoal[j] = q_goal_t_(i, i * 7 + j);
      }
      para.starttime = start;
      pubs_[i]->publish(para);
      RCLCPP_INFO(get_logger(), "R%d initial goals published (temp goal %.3f).", i + 1, qi);
    }
    resetInitial();
  }

  // Store a pair's (possibly) raised temp goal for robot index r w.r.t. robot index other, then
  // forward the robot's most conservative temp goal if it rose since it was last sent.
  void raise(int r, int other, double qi, const std::array<double, 7>& q)
  {
    if (qi > qi_goal_t_(r, other))
    {
      qi_goal_t_(r, other) = qi;
      setGoal(r, other, q);
    }
    int argmin = 0;
    const double qmin = qi_goal_t_.row(r).minCoeff(&argmin);
    if (qmin <= last_sent_qi_[r] + 1e-9)
    {
      return;
    }
    last_sent_qi_[r] = qmin;
    auto req = std::make_shared<SendTrajPara::Request>();
    req->robotid = static_cast<int8_t>(r + 1);
    for (int j = 0; j < 7; ++j)
    {
      req->qgoal[j] = q_goal_t_(r, argmin * 7 + j);
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "R%d temp goal updated: %f", r + 1, qmin);
    if (franka_coord::send_async<SendTrajPara>(*this, temp_goal_clients_[r], req))
    {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "R%d temp goal sent.", r + 1);
    }
  }

  void onUpdate(const SendTwoTrajs::Request& req)
  {
    const int i1 = req.robotid1 - 1, i2 = req.robotid2 - 1;
    if (i1 < 0 || i2 < 0 || i1 >= robot_num_ || i2 >= robot_num_)
    {
      return;
    }
    raise(i1, i2, req.qigoalt1, req.qgoalt1);
    raise(i2, i1, req.qigoalt2, req.qgoalt2);
  }

  void onTimeout()
  {
    std::ostringstream os;
    for (int a = 0; a < robot_num_; ++a)
    {
      for (int b = a + 1; b < robot_num_; ++b)
      {
        if (got_(a, b) == 0)
        {
          os << " (R" << a + 1 << ",R" << b + 1 << ")";
        }
      }
    }
    RCLCPP_ERROR(get_logger(), "pair_timeout: no report after %.0f s from pair(s)%s. Resetting.", pair_timeout_,
                 os.str().c_str());
    resetInitial();
  }

  int robot_num_;
  double start_delay_;
  double pair_timeout_;
  std::vector<double> speed_factors_;
  Eigen::MatrixXd q_goal_t_;   // row r, block c: robot r's temp goal w.r.t. robot c (c == r: final goal)
  Eigen::MatrixXd qi_goal_t_;  // normalised progress of those temp goals (1 = final)
  std::vector<double> last_sent_qi_;
  Eigen::MatrixXi got_;
  std::set<std::pair<int, int>> blocked_;
  rclcpp::CallbackGroup::SharedPtr cb_clients_;
  std::vector<rclcpp::Publisher<TrajPara>::SharedPtr> pubs_;
  std::vector<rclcpp::Client<SendTrajPara>::SharedPtr> temp_goal_clients_;
  rclcpp::Service<SendTwoTrajs>::SharedPtr srv_init_, srv_update_;
  rclcpp::TimerBase::SharedPtr prune_timer_, timeout_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CoordOnlineAll>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
