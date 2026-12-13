// Exact arm-vs-arm collision checking on the Panda's real collision meshes (MoveIt + FCL).
//
// Robot A is MoveIt's "robot" (placed at the origin); robot B's link collision meshes are added to
// a collision world at B's forward-kinematics poses, shifted by the base offset (base_b - base_a).
// Two arms collide when their meshes come closer than `margin` (robot A's links are padded by it).
// This replaces the original algorithm's line model (link1..8 origins, 0.09 m radius, no gripper),
// which let the real arms touch.
#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/collision_detection/world.hpp>
#include <moveit/collision_detection_fcl/collision_env_fcl.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>

namespace franka_coord::geom
{
class MeshCollisionChecker
{
public:
  // margin: required clearance between collision meshes [m]; finger: finger joint position [m].
  MeshCollisionChecker(const moveit::core::RobotModelConstPtr& model, double margin, double finger = 0.035);

  // True if arm A (joints qa, base ba) and arm B (qb, bb) are closer than the margin.
  bool collide(const std::array<double, 7>& qa, const Eigen::Vector3d& ba, const std::array<double, 7>& qb,
               const Eigen::Vector3d& bb);

  struct Distance
  {
    double distance;     // mesh clearance [m]; <= 0 when the meshes intersect
    Eigen::Vector3d pa;  // nearest point on arm A (world frame)
    Eigen::Vector3d pb;  // nearest point on arm B (world frame)
    bool exact;          // false: bounding spheres were far apart and `distance` is their lower bound
  };
  // Clearance between the two arms. Pairs whose bounding spheres are farther apart than
  // `exact_below` skip the FCL query and return the (smaller, conservative) sphere bound.
  Distance distance(const std::array<double, 7>& qa, const Eigen::Vector3d& ba, const std::array<double, 7>& qb,
                    const Eigen::Vector3d& bb, double exact_below = 0.5);

  double margin() const { return margin_; }

private:
  struct LinkGeom
  {
    const moveit::core::LinkModel* link;
    std::vector<shapes::ShapeConstPtr> shapes;  // clones used for the world object
    EigenSTL::vector_Isometry3d origins;        // collision origin of each shape in the link frame
    Eigen::Vector3d sphere_center;              // bounding sphere of all shapes, in the link frame
    double sphere_radius;
  };

  void setState(moveit::core::RobotState& s, const std::array<double, 7>& q) const;
  // Lower bound on the mesh clearance from per-link bounding spheres (A and B already updated).
  double sphereBound(const Eigen::Vector3d& offset) const;
  void placeOther(const Eigen::Vector3d& offset);

  moveit::core::RobotModelConstPtr model_;
  const moveit::core::JointModelGroup* jmg_;
  double margin_;
  double finger_;
  std::vector<LinkGeom> links_;
  moveit::core::RobotStatePtr state_a_, state_b_;
  collision_detection::WorldPtr world_;
  std::unique_ptr<collision_detection::CollisionEnvFCL> env_padded_;  // collision checks (padding = margin)
  std::unique_ptr<collision_detection::CollisionEnvFCL> env_exact_;   // distance queries (no padding)
  static constexpr const char* kOther = "other_arm";
};

}  // namespace franka_coord::geom
