// Central offline coordinator.
//
// Collects one SendTwoTrajs report per robot pair (priority bits + delays), derives an overall
// priority order, composes the delays along that order and publishes one TrajPara per robot on
// traj_parameter_r{i} (transient local, published once) with start time now + start_delay + delay.
// Blocked pairs, priority deadlocks and pairs that never report are logged as ERRORs.
#include <algorithm>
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
#include "franka_coord_interfaces/srv/send_two_trajs.hpp"

using franka_coord_interfaces::msg::TrajPara;
using franka_coord_interfaces::srv::SendTwoTrajs;

class CoordOfflineAll : public rclcpp::Node
{
public:
  CoordOfflineAll() : Node("coord_offline_all")
  {
    robot_num_ = declare_parameter<int>("robot_num", 3);
    start_delay_ = declare_parameter<double>("start_delay", 3.0);
    pair_timeout_ = declare_parameter<double>("pair_timeout", 30.0);
    const int n = robot_num_;
    speed_factors_.assign(n, 0.0);  // ROS 1 used resize(1, n): heap overflow
    q_goal_.setZero(n, 7);
    for (int i = 1; i <= n; ++i)
    {
      pubs_.push_back(create_publisher<TrajPara>("traj_parameter_r" + std::to_string(i), franka_coord::traj_qos()));
    }
    reset();
    srv_ = create_service<SendTwoTrajs>(
        "initial_trajectories",
        [this](const std::shared_ptr<SendTwoTrajs::Request> req, std::shared_ptr<SendTwoTrajs::Response> res) {
          onPair(*req);
          res->received = true;
        });
    RCLCPP_INFO(get_logger(), "Waiting for delay factors from sub-coordinators. robot num = %d", n);
  }

private:
  void reset()
  {
    const int n = robot_num_;
    got_.setZero(n, n);
    priority_.setZero(n, n);
    delay_matrix_.setZero(n, n);
    blocked_.clear();
    if (timeout_timer_)
    {
      timeout_timer_->cancel();
      timeout_timer_.reset();
    }
  }

  void onPair(const SendTwoTrajs::Request& req)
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
      for (int j = 0; j < 7; ++j)
      {
        q_goal_(i1, j) = req.qgoal1[j];
        q_goal_(i2, j) = req.qgoal2[j];
      }
      priority_(i1, i1) = 1;
      priority_(i1, i2) = req.prior1;
      priority_(i2, i1) = req.prior2;
      priority_(i2, i2) = 1;
      delay_matrix_(i1, i2) = req.delayfactor1;  // row = delayed robot
      delay_matrix_(i2, i1) = req.delayfactor2;
    }
    got_(i1, i1) = got_(i1, i2) = got_(i2, i1) = got_(i2, i2) = 1;
    if (got_.minCoeff() == 0)
    {
      return;
    }
    RCLCPP_INFO(get_logger(), "Got delay factors from all sub-coordinators.");
    if (!blocked_.empty())
    {
      std::ostringstream os;
      for (const auto& p : blocked_)
      {
        os << " (R" << p.first << ",R" << p.second << ")";
      }
      RCLCPP_ERROR(get_logger(), "Coordination failed: blocked pair(s)%s. No trajectories published.", os.str().c_str());
      reset();
      return;
    }
    coordinate();
    reset();
  }

  void coordinate()
  {
    const int n = robot_num_;
    RCLCPP_DEBUG_STREAM(get_logger(), "priority:\n" << priority_ << "\ndelay time:\n" << delay_matrix_);

    // Overall priority: repeatedly take the set of unordered robots that have priority over
    // every other unordered robot.
    Eigen::VectorXi order = Eigen::VectorXi::Zero(n);
    int ordered = 0;
    int order_index = 1;
    while (ordered < n)
    {
      std::vector<int> top;
      for (int a = 0; a < n; ++a)
      {
        if (order(a) != 0)
        {
          continue;
        }
        bool is_top = true;
        for (int b = 0; b < n; ++b)
        {
          if (order(b) == 0 && priority_(a, b) == 0)
          {
            is_top = false;
          }
        }
        if (is_top)
        {
          top.push_back(a);
        }
      }
      if (top.empty())
      {
        RCLCPP_ERROR(get_logger(), "Deadlock: no consistent priority order. No trajectories published.");
        return;
      }
      for (int a : top)
      {
        order(a) = order_index;
      }
      ordered += static_cast<int>(top.size());
      order_index = ordered + 1;
    }

    // Delay composition along the order: Cd_a = max_b (Cd_a_b + Cd_b).
    Eigen::VectorXd delay = Eigen::VectorXd::Zero(n);
    for (int ip = 1; ip <= order.maxCoeff(); ++ip)
    {
      for (int a = 0; a < n; ++a)
      {
        if (order(a) != ip)
        {
          continue;
        }
        double d = 0.0;
        for (int b = 0; b < n; ++b)
        {
          d = std::max(d, delay_matrix_(a, b) + delay(b));
        }
        delay(a) = d;
      }
    }

    std::ostringstream os_p, os_d;
    for (int i = 0; i < n; ++i)
    {
      os_p << order(i) << (i + 1 < n ? ", " : "");
      os_d << delay(i) << (i + 1 < n ? " " : "");
    }
    RCLCPP_INFO(get_logger(), "overall priority: %s", os_p.str().c_str());
    RCLCPP_INFO(get_logger(), "overall delay time: %s", os_d.str().c_str());

    const rclcpp::Time base = now();
    for (int i = 0; i < n; ++i)
    {
      TrajPara para;
      para.robotid = static_cast<int8_t>(i + 1);
      para.speedfactor = speed_factors_[i];
      para.slowfactor = 1.0;  // slow-down mode is not implemented in the source (behaves as delay)
      for (int j = 0; j < 7; ++j)
      {
        para.qgoal[j] = q_goal_(i, j);
        para.qgoalt[j] = q_goal_(i, j);
      }
      para.starttime = base + rclcpp::Duration::from_seconds(start_delay_ + delay(i));
      pubs_[i]->publish(para);
      RCLCPP_INFO(get_logger(), "R%d initial goals published (start +%.2f s).", i + 1, start_delay_ + delay(i));
    }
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
    reset();
  }

  int robot_num_;
  double start_delay_;
  double pair_timeout_;
  std::vector<double> speed_factors_;
  Eigen::Matrix<double, Eigen::Dynamic, 7> q_goal_;
  Eigen::MatrixXi got_;
  Eigen::MatrixXi priority_;
  Eigen::MatrixXd delay_matrix_;
  std::set<std::pair<int, int>> blocked_;
  std::vector<rclcpp::Publisher<TrajPara>::SharedPtr> pubs_;
  rclcpp::Service<SendTwoTrajs>::SharedPtr srv_;
  rclcpp::TimerBase::SharedPtr timeout_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // No outgoing calls: a single-threaded executor suffices.
  rclcpp::spin(std::make_shared<CoordOfflineAll>());
  rclcpp::shutdown();
  return 0;
}
