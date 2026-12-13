// RViz visualisation of the simulated coordination.
//
// - static TF world -> r{i}/panda_link0 at (0, -robot_distance*(i-1), 0)
// - /r{i}/joint_states (named + stamped) for one robot_state_publisher per robot
// - /coord_viz/min_distance: min over robot pairs of the real collision-mesh clearance (the same
//   geometry the coordinators check)
// - /coord_viz/markers: closest-points line + clearance (red below the collision margin),
//   end-effector trails, goal / temporary-goal spheres and per-robot status text
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "franka_coord/coord_geometry.hpp"
#include "franka_coord/mesh_collision.hpp"
#include "franka_coord/ros_utils.hpp"
#include "franka_coord_interfaces/msg/traj_para.hpp"

using franka_coord_interfaces::msg::TrajPara;
using visualization_msgs::msg::Marker;
namespace fc = franka_coord;
namespace geom = franka_coord::geom;

namespace
{
geometry_msgs::msg::Point toPoint(const geom::Vec3& v)
{
  geometry_msgs::msg::Point p;
  p.x = v.x();
  p.y = v.y();
  p.z = v.z();
  return p;
}

std_msgs::msg::ColorRGBA rgba(double r, double g, double b, double a)
{
  std_msgs::msg::ColorRGBA c;
  c.r = r;
  c.g = g;
  c.b = b;
  c.a = a;
  return c;
}

const std::array<std_msgs::msg::ColorRGBA, 6> kRobotColors{rgba(0.2, 0.5, 1.0, 1), rgba(1.0, 0.6, 0.1, 1),
                                                          rgba(0.7, 0.3, 0.9, 1), rgba(0.1, 0.8, 0.8, 1),
                                                          rgba(0.9, 0.9, 0.2, 1), rgba(0.9, 0.4, 0.6, 1)};
}  // namespace

class SimVisualizer : public rclcpp::Node
{
public:
  SimVisualizer() : Node("sim_visualizer")
  {
    robot_num_ = declare_parameter<int>("robot_num", 3);
    robot_distance_ = declare_parameter<double>("robot_distance", 0.67);
    mode_ = declare_parameter<std::string>("mode", "offline");
    const auto home = declare_parameter<std::vector<double>>(
        "home_pose", std::vector<double>(fc::kHome.begin(), fc::kHome.end()));
    finger_ = declare_parameter<double>("finger_position", 0.035);
    publish_rate_ = declare_parameter<double>("publish_rate", 50.0);
    marker_rate_ = declare_parameter<double>("marker_rate", 10.0);
    trail_length_ = declare_parameter<int>("trail_length", 200);
    margin_ = declare_parameter<double>("collision_margin", 0.03);
    if (home.size() == 7)
    {
      std::copy(home.begin(), home.end(), home_.begin());
    }
  }

  bool init()
  {
    loader_ = std::make_unique<robot_model_loader::RobotModelLoader>(shared_from_this(), "robot_description", false);
    model_ = loader_->getModel();
    if (!model_ || !model_->hasJointModelGroup("panda_arm"))
    {
      RCLCPP_FATAL(get_logger(), "Could not load the Panda robot model (robot_description / panda_arm).");
      return false;
    }
    jmg_ = model_->getJointModelGroup("panda_arm");
    checker_ = std::make_unique<geom::MeshCollisionChecker>(model_, margin_);

    robots_.resize(robot_num_);
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    for (int i = 0; i < robot_num_; ++i)
    {
      auto& r = robots_[i];
      r.id = i + 1;
      r.base = geom::basePosition(r.id, robot_distance_);
      r.q = home_;
      r.state = std::make_shared<moveit::core::RobotState>(model_);
      r.state->setToDefaultValues();  // SRDF floating virtual joint, otherwise NaN transforms
      const auto id = std::to_string(r.id);
      r.js_sub = create_subscription<sensor_msgs::msg::JointState>(
          "joint_state_r" + id, rclcpp::QoS(10).reliable(),
          [this, i](const sensor_msgs::msg::JointState::ConstSharedPtr msg) { onJointState(i, *msg); });
      r.traj_sub = create_subscription<TrajPara>(
          "traj_parameter_r" + id, fc::traj_qos(), [this, i](const TrajPara::ConstSharedPtr msg) {
            robots_[i].traj = *msg;
          });
      r.js_pub = create_publisher<sensor_msgs::msg::JointState>("r" + id + "/joint_states", rclcpp::QoS(10));

      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = now();
      tf.header.frame_id = "world";
      tf.child_frame_id = "r" + id + "/panda_link0";
      tf.transform.translation.x = r.base.x();
      tf.transform.translation.y = r.base.y();
      tf.transform.translation.z = r.base.z();
      tf.transform.rotation.w = 1.0;
      tfs.push_back(tf);
    }
    static_tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    static_tf_->sendTransform(tfs);

    dist_pub_ = create_publisher<std_msgs::msg::Float64>("coord_viz/min_distance", rclcpp::QoS(10));
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("coord_viz/markers", rclcpp::QoS(10));
    state_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / publish_rate_), [this] { onStateTick(); });
    marker_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / marker_rate_), [this] { onMarkerTick(); });
    RCLCPP_INFO(get_logger(), "Visualising %d robots (%s mode).", robot_num_, mode_.c_str());
    return true;
  }

private:
  struct Robot
  {
    int id = 0;
    geom::Vec3 base;
    std::array<double, 7> q{};
    bool got_state = false;
    std::optional<TrajPara> traj;
    moveit::core::RobotStatePtr state;
    geom::ArmPoints pts;
    std::deque<geom::Vec3> trail;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub;
    rclcpp::Subscription<TrajPara>::SharedPtr traj_sub;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr js_pub;
  };

  void onJointState(int i, const sensor_msgs::msg::JointState& msg)
  {
    auto& r = robots_[i];
    if (msg.name.size() == msg.position.size() && !msg.name.empty())
    {
      for (size_t k = 0; k < msg.name.size(); ++k)
      {
        for (size_t j = 0; j < 7; ++j)
        {
          if (msg.name[k] == fc::kJointNames[j])
          {
            r.q[j] = msg.position[k];
          }
        }
      }
    }
    else if (msg.position.size() >= 7)
    {
      std::copy(msg.position.begin(), msg.position.begin() + 7, r.q.begin());
    }
    r.got_state = true;
  }

  void onStateTick()
  {
    const auto stamp = now();
    for (auto& r : robots_)
    {
      sensor_msgs::msg::JointState js;
      js.header.stamp = stamp;
      js.name.assign(fc::kJointNames.begin(), fc::kJointNames.end());
      js.name.push_back("panda_finger_joint1");
      js.position.assign(r.q.begin(), r.q.end());
      js.position.push_back(finger_);
      r.js_pub->publish(js);
      r.pts = geom::linkOrigins(*r.state, jmg_, r.q, r.base);
    }
    closest_ = std::nullopt;
    for (int a = 0; a < robot_num_; ++a)
    {
      for (int b = a + 1; b < robot_num_; ++b)
      {
        const auto d = checker_->distance(robots_[a].q, robots_[a].base, robots_[b].q, robots_[b].base);
        if (!closest_ || d.distance < closest_->d.distance)
        {
          closest_ = Closest{d, a, b};
        }
      }
    }
    if (closest_)
    {
      std_msgs::msg::Float64 m;
      m.data = closest_->d.distance;
      dist_pub_->publish(m);
    }
  }

  Marker baseMarker(const std::string& ns, int id, int type) const
  {
    Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now();
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    return m;
  }

  geom::Vec3 fkLink8(Robot& r, const std::array<double, 7>& q)
  {
    // Uses a scratch copy so the robot's current FK cache stays valid.
    moveit::core::RobotState scratch(*r.state);
    return geom::linkOrigins(scratch, jmg_, q, r.base)[7];
  }

  void onMarkerTick()
  {
    visualization_msgs::msg::MarkerArray arr;
    if (first_markers_)
    {
      Marker del;
      del.action = Marker::DELETEALL;
      arr.markers.push_back(del);
      first_markers_ = false;
    }
    const rclcpp::Time t_now = now();

    for (int ri = 0; ri < robot_num_; ++ri)
    {
      auto& r = robots_[ri];
      const auto& color = kRobotColors[ri % kRobotColors.size()];

      // End-effector trail.
      const geom::Vec3 ee = r.pts[7];
      if (r.trail.empty() || (r.trail.back() - ee).norm() > 0.005)
      {
        r.trail.push_back(ee);
        while (static_cast<int>(r.trail.size()) > trail_length_)
        {
          r.trail.pop_front();
        }
      }
      if (r.trail.size() >= 2)
      {
        Marker trail = baseMarker("trail", r.id, Marker::LINE_STRIP);
        trail.scale.x = 0.008;
        trail.color = color;
        for (const auto& p : r.trail)
        {
          trail.points.push_back(toPoint(p));
        }
        arr.markers.push_back(trail);
      }

      // Goal / temporary goal + status.
      std::string status = "R" + std::to_string(r.id) + " idle";
      if (r.traj)
      {
        std::array<double, 7> qg, qt;
        double max_err = 0.0, goal_gap = 0.0;
        for (size_t j = 0; j < 7; ++j)
        {
          qg[j] = r.traj->qgoal[j];
          qt[j] = r.traj->qgoalt[j];
          max_err = std::max(max_err, std::abs(r.q[j] - qg[j]));
          goal_gap = std::max(goal_gap, std::abs(qt[j] - qg[j]));
        }
        Marker goal = baseMarker("goal", r.id, Marker::SPHERE);
        goal.pose.position = toPoint(fkLink8(r, qg));
        goal.scale.x = goal.scale.y = goal.scale.z = 0.06;
        goal.color = color;
        arr.markers.push_back(goal);
        if (goal_gap > 1e-3)
        {
          Marker tg = baseMarker("temp_goal", r.id, Marker::SPHERE);
          tg.pose.position = toPoint(fkLink8(r, qt));
          tg.scale.x = tg.scale.y = tg.scale.z = 0.05;
          tg.color = rgba(1.0, 0.55, 0.0, 0.9);
          arr.markers.push_back(tg);
        }
        const double t_to_start = (rclcpp::Time(r.traj->starttime, RCL_ROS_TIME) - t_now).seconds();
        char buf[96];
        if (max_err < 1e-3)
        {
          std::snprintf(buf, sizeof(buf), "R%d at goal", r.id);
        }
        else if (t_to_start > 0)
        {
          std::snprintf(buf, sizeof(buf), "R%d starts in %.1fs", r.id, t_to_start);
        }
        else
        {
          std::snprintf(buf, sizeof(buf), "R%d moving", r.id);
        }
        status = buf;
      }
      Marker txt = baseMarker("status", r.id, Marker::TEXT_VIEW_FACING);
      txt.pose.position = toPoint(r.base + geom::Vec3(0, 0, 1.3));
      txt.scale.z = 0.07;
      txt.color = rgba(1, 1, 1, 1);
      txt.text = status;
      arr.markers.push_back(txt);
    }

    if (closest_)
    {
      const bool below = closest_->d.distance <= margin_;
      Marker line = baseMarker("closest", 0, Marker::LINE_LIST);
      line.scale.x = 0.01;
      line.color = below ? rgba(1, 0.1, 0.1, 1) : rgba(1, 1, 1, 0.9);
      line.points.push_back(toPoint(closest_->d.pa));
      line.points.push_back(toPoint(closest_->d.pb));
      arr.markers.push_back(line);

      char buf[96];
      std::snprintf(buf, sizeof(buf), "clearance %.3f m (R%d-R%d)", closest_->d.distance, closest_->a + 1,
                    closest_->b + 1);
      Marker dt = baseMarker("distance_text", 0, Marker::TEXT_VIEW_FACING);
      dt.pose.position = toPoint(0.5 * (closest_->d.pa + closest_->d.pb) + geom::Vec3(0, 0, 0.12));
      dt.scale.z = 0.06;
      dt.color = line.color;
      dt.text = buf;
      arr.markers.push_back(dt);

      std::snprintf(buf, sizeof(buf), "mode=%s   min clearance %.3f m", mode_.c_str(), closest_->d.distance);
      Marker hdr = baseMarker("header", 0, Marker::TEXT_VIEW_FACING);
      hdr.pose.position = toPoint(geom::Vec3(0.3, -robot_distance_ * (robot_num_ - 1) / 2.0, 1.55));
      hdr.scale.z = 0.08;
      hdr.color = rgba(1, 1, 1, 1);
      hdr.text = buf;
      arr.markers.push_back(hdr);
    }
    marker_pub_->publish(arr);
  }

  struct Closest
  {
    geom::MeshCollisionChecker::Distance d;
    int a;
    int b;
  };

  int robot_num_;
  double robot_distance_;
  std::string mode_;
  std::array<double, 7> home_ = fc::kHome;
  double finger_;
  double publish_rate_;
  double marker_rate_;
  int trail_length_;
  double margin_;
  bool first_markers_ = true;

  std::unique_ptr<robot_model_loader::RobotModelLoader> loader_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* jmg_ = nullptr;
  std::vector<Robot> robots_;
  std::optional<Closest> closest_;
  std::unique_ptr<geom::MeshCollisionChecker> checker_;

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr dist_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr state_timer_, marker_timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SimVisualizer>();
  if (!node->init())
  {
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);  // single-threaded: all callbacks serialised, no locking
  rclcpp::shutdown();
  return 0;
}
