// Simulated online controller for one robot.
//
// Receives a TrajPara on traj_parameter_r{id} (start time, final goal qgoal, temporary goal
// qgoalt) and moves towards the temporary goal with MotionGeneration::generateMotionOnline, which
// replans from the current state on every tick. Temporary goals are raised by the coordinator via
// the temp_goal_r{id} service. The robot is done once it reaches the final goal. Playback is real
// time (elapsed-time steps on a wall timer); joint_state_r{id} is published on every tick.
#include <array>
#include <cmath>
#include <fstream>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "franka_coord/motion_generation.hpp"
#include "franka_coord/ros_utils.hpp"
#include "franka_coord_interfaces/msg/traj_para.hpp"
#include "franka_coord_interfaces/srv/send_traj_para.hpp"

using franka_coord_interfaces::msg::TrajPara;
using franka_coord_interfaces::srv::SendTrajPara;

class ControlOnline : public rclcpp::Node
{
public:
  ControlOnline()
  : Node("control_online"), mg_(0.05, franka_coord::kHome, franka_coord::kHome, std::array<double, 7>{})
  {
    robot_id_ = declare_parameter<int>("robot_id", 1);
    const double rate = declare_parameter<double>("publish_rate", 100.0);
    sample_time_ = declare_parameter<double>("sample_time", 0.01);  // logging only
    log_dir_ = franka_coord::open_log_dir(*this, declare_parameter<std::string>("log_dir", ""));

    const auto id = std::to_string(robot_id_);
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_state_r" + id, franka_coord::state_qos());
    traj_sub_ = create_subscription<TrajPara>("traj_parameter_r" + id, franka_coord::traj_qos(),
                                              [this](const TrajPara::ConstSharedPtr msg) { onTraj(*msg); });
    // Same (default, mutually exclusive) group as the timer: temp-goal updates never race a step.
    temp_goal_srv_ = create_service<SendTrajPara>(
        "temp_goal_r" + id,
        [this](const std::shared_ptr<SendTrajPara::Request> req, std::shared_ptr<SendTrajPara::Response> res) {
          std::array<double, 7> q_t;
          for (size_t i = 0; i < 7; ++i)
          {
            q_t[i] = req->qgoal[i];
          }
          mg_.ReInitialize(speed_factor_, q_t, slow_factor_);
          temp_goal_ = q_t;
          res->received = true;
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500, "R%d temporary goal changed.", req->robotid);
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { onTick(); });
    RCLCPP_INFO(get_logger(), "Waiting for traj to move R%d (real-time playback, %.0f Hz)", robot_id_, rate);
  }

private:
  enum class State { IDLE, WAITING, MOVING };

  void onTraj(const TrajPara& msg)
  {
    bool change = std::abs(msg.speedfactor - speed_factor_) > 0.0;
    for (size_t i = 0; i < 7; ++i)
    {
      change = change || std::abs(goal_[i] - msg.qgoal[i]) > 0.0;
    }
    if (!change)
    {
      return;
    }
    if (state_ != State::IDLE)
    {
      pending_ = msg;  // finish the current motion first (ROS 1 behaviour); latest wins
      return;
    }
    accept(msg);
  }

  void accept(const TrajPara& msg)
  {
    RCLCPP_INFO(get_logger(), "Got new traj: R%d", msg.robotid);
    speed_factor_ = msg.speedfactor;
    for (size_t i = 0; i < 7; ++i)
    {
      goal_[i] = msg.qgoal[i];
      temp_goal_[i] = msg.qgoalt[i];
    }
    start_ = rclcpp::Time(msg.starttime, RCL_ROS_TIME);
    mg_.ReInitialize(speed_factor_, temp_goal_, slow_factor_);
    state_ = State::WAITING;
    RCLCPP_INFO(get_logger(), "R%d starts in %.2f s", robot_id_, (start_ - now()).seconds());
  }

  void onTick()
  {
    const rclcpp::Time t_now = now();
    if (state_ == State::WAITING && t_now >= start_)
    {
      state_ = State::MOVING;
      t_prev_ = 0.0;
      openLogs();
      RCLCPP_INFO(get_logger(), "R%d Start.", robot_id_);
    }
    if (state_ == State::MOVING)
    {
      step(t_now);
    }
    publishState();
  }

  void step(const rclcpp::Time& t_now)
  {
    const double t = (t_now - start_).seconds();
    const double dt = t - t_prev_;
    // Skip near-zero steps (back-to-back timer callbacks): the online profile uses the finite-
    // difference velocity dq = dq_step / dt as its initial condition, and a tiny dt inflates it.
    if (dt < 0.002)
    {
      return;
    }
    t_prev_ = t;
    const bool finished = mg_.generateMotionOnline(dt);
    q_ = mg_.q_current;
    dq_ = mg_.dq_current;
    logSample();
    if (!finished)
    {
      parked_ = false;
      return;
    }
    bool reached = true;
    for (size_t i = 0; i < 7; ++i)
    {
      reached = reached && std::abs(q_[i] - goal_[i]) <= 1e-5;
    }
    if (!reached)
    {
      // Parked at a temporary goal: keep ticking (holding the pose) until temp_goal raises it.
      if (!parked_)
      {
        RCLCPP_INFO(get_logger(), "R%d Stop (waiting at temporary goal).", robot_id_);
        parked_ = true;
      }
      return;
    }
    parked_ = false;
    RCLCPP_INFO(get_logger(), "R%d Goal reached.", robot_id_);
    dq_.fill(0.0);
    mg_.dq_current.fill(0.0);
    closeLogs();
    state_ = State::IDLE;
    if (pending_)
    {
      auto msg = *pending_;
      pending_.reset();
      accept(msg);
    }
  }

  void publishState()
  {
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    js.name.assign(franka_coord::kJointNames.begin(), franka_coord::kJointNames.end());
    js.position.assign(q_.begin(), q_.end());
    if (state_ == State::MOVING)
    {
      js.velocity.assign(dq_.begin(), dq_.end());
    }
    else
    {
      js.velocity.assign(7, 0.0);
    }
    state_pub_->publish(js);
  }

  void openLogs()
  {
    if (log_dir_.empty())
    {
      return;
    }
    const auto id = std::to_string(robot_id_);
    log_q_.open(log_dir_ / ("dataq" + id + ".txt"));
    log_dq_.open(log_dir_ / ("datadq" + id + ".txt"));
  }
  void logSample()
  {
    if (!log_q_.is_open())
    {
      return;
    }
    for (size_t i = 0; i < 7; ++i)
    {
      log_q_ << q_[i] << " ";
      log_dq_ << dq_[i] << " ";
    }
    log_q_ << "\n";
    log_dq_ << "\n";
  }
  void closeLogs()
  {
    log_q_.close();
    log_dq_.close();
  }

  int robot_id_;
  double sample_time_;
  std::filesystem::path log_dir_;
  MotionGeneration mg_;
  State state_ = State::IDLE;
  std::array<double, 7> q_ = franka_coord::kHome;
  std::array<double, 7> dq_{};
  std::array<double, 7> goal_{};
  std::array<double, 7> temp_goal_{};
  double speed_factor_ = 0.0;
  double slow_factor_ = 1.0;
  bool parked_ = false;
  rclcpp::Time start_{0, 0, RCL_ROS_TIME};
  double t_prev_ = 0.0;
  std::optional<TrajPara> pending_;
  std::ofstream log_q_, log_dq_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::Subscription<TrajPara>::SharedPtr traj_sub_;
  rclcpp::Service<SendTrajPara>::SharedPtr temp_goal_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // Timer, subscription and service share the default mutually exclusive group: no locking needed.
  rclcpp::spin(std::make_shared<ControlOnline>());
  rclcpp::shutdown();
  return 0;
}
