#include "teb_local_planner/teb_local_planner_ros.h"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace teb_local_planner
{
double TebLocalPlannerROS::vehicleGoalSignedDistance(
  const geometry_msgs::msg::PoseStamped& pose) const
{
  if (!cfg_->obstacles.enable_vehicle_scan_grid || vehicle_scan_obstacles_.empty())
    return HUGE_VAL;
  if (!cfg_->robot_model) return std::numeric_limits<double>::quiet_NaN();
  double distance = HUGE_VAL;
  for (const auto& obstacle : vehicle_scan_obstacles_) {
    const double d = cfg_->robot_model->calculateDistance(PoseSE2(pose.pose), obstacle.get());
    if (!std::isfinite(d)) return std::numeric_limits<double>::quiet_NaN();
    distance = std::min(distance, d);
  }
  return distance;
}

bool TebLocalPlannerROS::vehicleGoalPoseFree(const geometry_msgs::msg::PoseStamped& pose) const
{
  const double distance = vehicleGoalSignedDistance(pose);
  return !std::isnan(distance) && distance > std::max(0.0, cfg_->trajectory.feas_contour_margin);
}

visualization_msgs::msg::MarkerArray TebLocalPlannerROS::buildVehicleGoalSearchMarkers() const
{
  visualization_msgs::msg::MarkerArray result;
  visualization_msgs::msg::Marker clear;
  clear.header.frame_id = vehicle_goal_search_debug_.frame_id;
  clear.header.stamp = clock_->now();
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  result.markers.push_back(clear);
  if (!cfg_->obstacles.enable_vehicle_scan_grid ||
      !cfg_->obstacles.publish_vehicle_goal_search_debug || clear.header.frame_id.empty()) return result;

  const auto marker = [&](int id, const std::string& ns, int type, float r, float g, float b) {
    visualization_msgs::msg::Marker m;
    m.header = clear.header;
    m.id = id; m.ns = ns; m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.color.r = r; m.color.g = g; m.color.b = b; m.color.a = 0.95;
    m.lifetime = rclcpp::Duration::from_seconds(1.0);
    return m;
  };
  const auto& dbg = vehicle_goal_search_debug_;
  auto original = marker(0, "original_goal", visualization_msgs::msg::Marker::SPHERE, 1.0, 0.65, 0.0);
  original.pose = dbg.original_pose; original.pose.position.z += 0.15;
  original.scale.x = original.scale.y = original.scale.z = 0.25;
  result.markers.push_back(original);
  if (dbg.success) {
    auto selected = marker(1, "selected_goal", visualization_msgs::msg::Marker::SPHERE, 0.0, 1.0, 0.25);
    selected.pose = dbg.selected_pose; selected.pose.position.z += 0.2;
    selected.scale.x = selected.scale.y = selected.scale.z = 0.3;
    result.markers.push_back(selected);
  }
  auto path = marker(2, "search_range", visualization_msgs::msg::Marker::LINE_STRIP, 0.2, 0.65, 1.0);
  path.scale.x = 0.04; path.points = dbg.search_path;
  if (path.points.size() >= 2) result.markers.push_back(path);
  auto vehicle = marker(3, "vehicle_rejected", visualization_msgs::msg::Marker::POINTS, 1.0, 0.1, 0.0);
  vehicle.scale.x = vehicle.scale.y = 0.13; vehicle.points = dbg.vehicle_rejected;
  if (!vehicle.points.empty()) result.markers.push_back(vehicle);
  auto costmap = marker(4, "costmap_rejected", visualization_msgs::msg::Marker::POINTS, 0.9, 0.0, 0.9);
  costmap.scale.x = costmap.scale.y = 0.11; costmap.points = dbg.costmap_rejected;
  if (!costmap.points.empty()) result.markers.push_back(costmap);
  auto text = marker(5, "decision", visualization_msgs::msg::Marker::TEXT_VIEW_FACING, 1.0, 1.0, 1.0);
  text.pose = dbg.success ? dbg.selected_pose : dbg.original_pose;
  text.pose.position.z += 0.8; text.scale.z = 0.22;
  std::ostringstream label;
  label << dbg.reason << " idx " << dbg.original_idx << " -> " << dbg.selected_idx
        << " limit=" << dbg.search_limit << "m d=" << dbg.selected_distance;
  text.text = label.str(); result.markers.push_back(text);
  return result;
}

void TebLocalPlannerROS::publishVehicleGoalSearchDebug()
{
  if (vehicle_goal_search_debug_pub_)
    vehicle_goal_search_debug_pub_->publish(buildVehicleGoalSearchMarkers());
  const auto& dbg = vehicle_goal_search_debug_;
  const double interval = cfg_->obstacles.vehicle_goal_search_debug_log_interval;
  if (!cfg_->obstacles.enable_vehicle_scan_grid || interval <= 0.0) return;
  const int64_t now = clock_->now().nanoseconds();
  if (last_vehicle_goal_search_log_ns_ >= 0 && now >= last_vehicle_goal_search_log_ns_ &&
      static_cast<double>(now - last_vehicle_goal_search_log_ns_) * 1e-9 < interval &&
      dbg.reason == last_vehicle_goal_search_log_reason_) return;
  last_vehicle_goal_search_log_ns_ = now;
  last_vehicle_goal_search_log_reason_ = dbg.reason;
  RCLCPP_INFO(logger_,
    "[VehicleGoalSearch] result=%s success=%d idx=%d->%d limit_idx=%d "
    "limit=%.3f raw_limit=%.3f margin=%.3f hulls=%zu rejected(map/vehicle)=%zu/%zu "
    "goal=(%.3f,%.3f) d_vehicle=%.4f",
    dbg.reason.c_str(), dbg.success ? 1 : 0, dbg.original_idx, dbg.selected_idx, dbg.limit_idx,
    dbg.search_limit, dbg.raw_limit, cfg_->trajectory.transform_global_plan_search_margin_m,
    vehicle_scan_obstacles_.size(), dbg.costmap_rejected.size(), dbg.vehicle_rejected.size(),
    dbg.selected_pose.position.x, dbg.selected_pose.position.y, dbg.selected_distance);
}
}
