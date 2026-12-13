#include "franka_coord/mesh_collision.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

#include <geometric_shapes/shape_operations.h>

namespace franka_coord::geom
{
MeshCollisionChecker::MeshCollisionChecker(const moveit::core::RobotModelConstPtr& model, double margin,
                                           double finger)
: model_(model), margin_(margin), finger_(finger)
{
  jmg_ = model_->getJointModelGroup("panda_arm");
  if (!jmg_)
  {
    throw std::runtime_error("MeshCollisionChecker: robot model has no 'panda_arm' group");
  }

  std::vector<shapes::ShapeConstPtr> all_shapes;
  for (const auto* link : model_->getLinkModelsWithCollisionGeometry())
  {
    LinkGeom g;
    g.link = link;
    // Bounding sphere of the whole link: enclose every shape's own bounding sphere.
    std::vector<std::pair<Eigen::Vector3d, double>> spheres;
    for (size_t k = 0; k < link->getShapes().size(); ++k)
    {
      g.shapes.emplace_back(link->getShapes()[k]->clone());
      g.origins.push_back(link->getCollisionOriginTransforms()[k]);
      Eigen::Vector3d c;
      double r;
      shapes::computeShapeBoundingSphere(link->getShapes()[k].get(), c, r);
      spheres.emplace_back(link->getCollisionOriginTransforms()[k] * c, r);
      all_shapes.push_back(g.shapes.back());
    }
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    for (const auto& s : spheres)
    {
      center += s.first;
    }
    center /= static_cast<double>(std::max<size_t>(1, spheres.size()));
    double radius = 0.0;
    for (const auto& s : spheres)
    {
      radius = std::max(radius, (s.first - center).norm() + s.second);
    }
    g.sphere_center = center;
    g.sphere_radius = radius;
    links_.push_back(std::move(g));
  }

  state_a_ = std::make_shared<moveit::core::RobotState>(model_);
  state_b_ = std::make_shared<moveit::core::RobotState>(model_);
  state_a_->setToDefaultValues();  // SRDF virtual joint world->panda_link0 at identity
  state_b_->setToDefaultValues();

  world_ = std::make_shared<collision_detection::World>();
  EigenSTL::vector_Isometry3d poses;
  for (const auto& g : links_)
  {
    for (const auto& o : g.origins)
    {
      poses.push_back(o);
    }
  }
  world_->addToObject(kOther, all_shapes, poses);
  env_padded_ = std::make_unique<collision_detection::CollisionEnvFCL>(model_, world_, margin_, 1.0);
  env_exact_ = std::make_unique<collision_detection::CollisionEnvFCL>(model_, world_, 0.0, 1.0);
}

void MeshCollisionChecker::setState(moveit::core::RobotState& s, const std::array<double, 7>& q) const
{
  s.setJointGroupPositions(jmg_, std::vector<double>(q.begin(), q.end()));
  if (model_->hasJointModel("panda_finger_joint1"))
  {
    s.setVariablePosition("panda_finger_joint1", finger_);
  }
  s.update();
}

double MeshCollisionChecker::sphereBound(const Eigen::Vector3d& offset) const
{
  double best = std::numeric_limits<double>::infinity();
  for (const auto& ga : links_)
  {
    const Eigen::Vector3d ca = state_a_->getGlobalLinkTransform(ga.link) * ga.sphere_center;
    for (const auto& gb : links_)
    {
      const Eigen::Vector3d cb = state_b_->getGlobalLinkTransform(gb.link) * gb.sphere_center + offset;
      best = std::min(best, (ca - cb).norm() - ga.sphere_radius - gb.sphere_radius);
    }
  }
  return best;
}

void MeshCollisionChecker::placeOther(const Eigen::Vector3d& offset)
{
  EigenSTL::vector_Isometry3d poses;
  Eigen::Isometry3d shift = Eigen::Isometry3d::Identity();
  shift.translation() = offset;
  for (const auto& g : links_)
  {
    const Eigen::Isometry3d T = shift * state_b_->getGlobalLinkTransform(g.link);
    for (const auto& o : g.origins)
    {
      poses.push_back(T * o);
    }
  }
  world_->moveShapesInObject(kOther, poses);
}

bool MeshCollisionChecker::collide(const std::array<double, 7>& qa, const Eigen::Vector3d& ba,
                                   const std::array<double, 7>& qb, const Eigen::Vector3d& bb)
{
  const Eigen::Vector3d offset = bb - ba;
  setState(*state_a_, qa);
  setState(*state_b_, qb);
  if (sphereBound(offset) > margin_)
  {
    return false;  // every pair of link bounding spheres is farther apart than the margin
  }
  placeOther(offset);
  collision_detection::CollisionRequest req;
  collision_detection::CollisionResult res;
  env_padded_->checkRobotCollision(req, res, *state_a_);
  return res.collision;
}

MeshCollisionChecker::Distance MeshCollisionChecker::distance(const std::array<double, 7>& qa,
                                                              const Eigen::Vector3d& ba,
                                                              const std::array<double, 7>& qb,
                                                              const Eigen::Vector3d& bb, double exact_below)
{
  const Eigen::Vector3d offset = bb - ba;
  setState(*state_a_, qa);
  setState(*state_b_, qb);
  const double bound = sphereBound(offset);
  if (bound > exact_below)
  {
    return Distance{bound, ba, bb, false};
  }
  placeOther(offset);
  collision_detection::DistanceRequest req;
  req.type = collision_detection::DistanceRequestType::GLOBAL;
  req.enable_nearest_points = true;
  req.enable_signed_distance = true;
  collision_detection::DistanceResult res;
  env_exact_->distanceRobot(req, res, *state_a_);
  const auto& m = res.minimum_distance;
  // nearest_points are in A's frame (A at the origin): shift back to world coordinates.
  return Distance{m.distance, m.nearest_points[0] + ba, m.nearest_points[1] + ba, true};
}

}  // namespace franka_coord::geom
