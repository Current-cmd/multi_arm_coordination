// Small rclcpp helpers shared by the franka_coord nodes.
#pragma once

#include <array>
#include <chrono>
#include <filesystem>
#include <future>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace franka_coord
{
// Trajectory parameters are latched: a controller that starts late still gets its trajectory.
inline rclcpp::QoS traj_qos() { return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(); }
// Joint states: latest value only.
inline rclcpp::QoS state_qos() { return rclcpp::QoS(rclcpp::KeepLast(1)).reliable(); }

inline const std::array<std::string, 7> kJointNames{"panda_joint1", "panda_joint2", "panda_joint3",
                                                    "panda_joint4", "panda_joint5", "panda_joint6",
                                                    "panda_joint7"};
inline constexpr std::array<double, 7> kHome{0, 0, 0, -1.5, 0, 1.5, 0};

// Blocking call usable from inside a callback. REQUIREMENTS: the client lives in a callback group
// different from the calling callback's group (use a Reentrant client group) and the node is
// spun by a MultiThreadedExecutor with >= 2 threads. Returns nullptr on unavailability/timeout.
template <class SrvT>
typename SrvT::Response::SharedPtr call_sync(rclcpp::Node& node,
                                             const typename rclcpp::Client<SrvT>::SharedPtr& client,
                                             typename SrvT::Request::SharedPtr req,
                                             std::chrono::duration<double> timeout)
{
  const auto to = std::chrono::duration_cast<std::chrono::nanoseconds>(timeout);
  if (!client->wait_for_service(to))
  {
    RCLCPP_ERROR(node.get_logger(), "Service %s not available", client->get_service_name());
    return nullptr;
  }
  auto fut = client->async_send_request(req);
  if (fut.wait_for(to) != std::future_status::ready)
  {
    client->remove_pending_request(fut);
    RCLCPP_ERROR(node.get_logger(), "Service %s timed out", client->get_service_name());
    return nullptr;
  }
  return fut.get();
}

// Fire-and-forget call: never blocks. The callback form removes the pending entry when the
// response arrives; nodes using this also prune stale requests periodically.
template <class SrvT>
bool send_async(rclcpp::Node& node, const typename rclcpp::Client<SrvT>::SharedPtr& client,
                typename SrvT::Request::SharedPtr req)
{
  if (!client->service_is_ready())
  {
    RCLCPP_WARN(node.get_logger(), "Service %s not ready, request dropped", client->get_service_name());
    return false;
  }
  client->async_send_request(req, [](typename rclcpp::Client<SrvT>::SharedFuture) {});
  return true;
}

// Safe on nodes built with automatically_declare_parameters_from_overrides(true).
template <class T>
T param_or(rclcpp::Node& node, const std::string& name, const T& def)
{
  if (node.has_parameter(name))
  {
    return node.get_parameter(name).get_value<T>();
  }
  return node.declare_parameter<T>(name, def);
}

// Empty -> logging disabled (returns empty path). Otherwise creates the directory.
inline std::filesystem::path open_log_dir(rclcpp::Node& node, const std::string& log_dir)
{
  if (log_dir.empty())
  {
    return {};
  }
  std::error_code ec;
  std::filesystem::create_directories(log_dir, ec);
  if (ec)
  {
    RCLCPP_WARN(node.get_logger(), "Cannot create log_dir '%s': %s; logging disabled", log_dir.c_str(),
                ec.message().c_str());
    return {};
  }
  return std::filesystem::path(log_dir);
}

}  // namespace franka_coord
