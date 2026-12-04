/*********************************************************************
 * teb_edge_line_update.cpp
 * Split from teb_local_planner_ros.cpp. Behavior unchanged.
 *********************************************************************/
#include "teb_local_planner/teb_local_planner_ros.h"

#include <boost/algorithm/string.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <rclcpp/logging.hpp>
#include "rcl_interfaces/srv/set_parameters.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include <future>
#include <thread>
#include <system_error>
#include <chrono>
#include <functional>
#include <string>
#include <nav2_core/exceptions.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <nav_2d_utils/tf_help.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer_interface.h>
#include "dwb_core/exceptions.hpp"
#include "dwb_critics/obstacle_footprint.hpp"
#include "dwb_critics/line_iterator.hpp"
#include "nav2_util/robot_utils.hpp"
#include "teb_local_planner/misc.h"
#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstring>
#include <exception>
#include <iomanip>
#include <limits>
#include <sstream>

#include "teb_local_planner/detail/edge_mode_env.hpp"

using nav2_util::declare_parameter_if_not_declared;

namespace teb_local_planner
{
namespace
{
std::string formatEdgeLogMetric(double value, bool available, const char * unit)
{
  if (!available) {
    return "N/A";
  }
  std::ostringstream text;
  text << std::fixed << std::setprecision(2) << value << unit;
  return text.str();
}
}  // namespace

bool TebLocalPlannerROS::isVehicleInEdgeFollowingExitCorridor(
  const geometry_msgs::msg::PoseStamped& robot_pose,
  const Eigen::Vector2d& wall_w0,
  const Eigen::Vector2d& wall_w1,
  const geometry_msgs::msg::Pose& vehicle_pose)
{
  (void)robot_pose;
  (void)wall_w0;
  (void)wall_w1;

  if (vehicle_monitor_corridor_.valid) {
    return isPointInWallMonitorCorridor(
      Eigen::Vector2d(vehicle_pose.position.x, vehicle_pose.position.y),
      vehicle_monitor_corridor_);
  }

  const Eigen::Vector2d robot_position(
    robot_pose.pose.position.x, robot_pose.pose.position.y);
  EffWallFrame wall;
  if (!buildEffWallFrameFromSegment(wall_w0, wall_w1, robot_position, *cfg_, wall)) {
    return false;
  }

  const WallMonitorCorridor fallback = buildWallMonitorCorridor(
    wall,
    robot_position,
    tf2::getYaw(robot_pose.pose.orientation),
    {},
    cfg_->wall_line.vehicle_exit_corridor_rear_m,
    cfg_->wall_line.vehicle_exit_corridor_front_m,
    cfg_->wall_line.vehicle_exit_corridor_wall_inner_m,
    cfg_->wall_line.vehicle_exit_corridor_wall_robot_side_m,
    *cfg_);

  if (!fallback.valid) {
    return false;
  }

  return isPointInWallMonitorCorridor(
    Eigen::Vector2d(vehicle_pose.position.x, vehicle_pose.position.y),
    fallback);
}

void TebLocalPlannerROS::updateWallLineVec(
   const std::vector<nav_msgs::msg::Path>& wall_line, 
   nav_msgs::msg::Path& input_path,
   const double parallel_tolerance,
   const double distance_tolerance,
   const geometry_msgs::msg::PoseStamped& robot_pose)
 {
   
   std::lock_guard<std::mutex> l(update_wall_line_mutex_);
   if (input_path.poses.size() < 2)
   {
     if(wall_line_points_.size() > 0) wall_line_points_.clear();
     RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "Edge following: 路径点数太少(%zu)，退出贴边模式，清空贴边配置",
                 input_path.poses.size());
     switchParameterMode(false);
     return;
   }

   // 贴边时：车辆在「方向前后 × 墙法向内外」走廊内则退出（有墙段用走廊；否则退回圆形距离阈值）
   bool has_near_vehicles = false;
  std::size_t nearby_vehicle_count = 0;
   {
     std::lock_guard<std::mutex> veh_lock(global_vehicle_poses_mutex_);
    nearby_vehicle_count = global_vehicle_poses_.size();
     const bool have_wall_segment = (wall_line_points_.size() >= 2);
     Eigen::Vector2d w0, w1;
     if (have_wall_segment) {
       w0 = wall_line_points_[0];
       w1 = wall_line_points_[1];
     }
     for (const auto& vehicle : global_vehicle_poses_) {
       bool in_exit_region = false;
       if (have_wall_segment) {
         in_exit_region = isVehicleInEdgeFollowingExitCorridor(robot_pose, w0, w1, vehicle.pose);
       } else {
         in_exit_region = distance_points2d(robot_pose.pose.position, vehicle.pose.position) <
           cfg_->wall_line.close_vehicle_distance_threshold;
        RCLCPP_DEBUG_THROTTLE(
          logger_, *(clock_), 2000,
          "贴边检查: 无有效墙线，车辆距离机器人 %.2f m（阈值 %.2f m）",
          distance_points2d(robot_pose.pose.position, vehicle.pose.position),
          cfg_->wall_line.close_vehicle_distance_threshold);
       }
       if (in_exit_region) {
         if (have_wall_segment) {
          RCLCPP_WARN_THROTTLE(
            logger_, *(clock_), 2000,
            "贴边检查: 车辆进入退出走廊，退出贴边模式");
         } else {
          RCLCPP_WARN_THROTTLE(
            logger_, *(clock_), 2000,
            "贴边检查: 车辆距离机器人 %.2f m，小于阈值 %.2f m，退出贴边模式",
             distance_points2d(robot_pose.pose.position, vehicle.pose.position),
             cfg_->wall_line.close_vehicle_distance_threshold);
         }
         has_near_vehicles = true;
         break;
       }
     }
   }
   if (has_near_vehicles)
   {
    if(wall_line_points_.size() > 0) wall_line_points_.clear();
    RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "Edge following: 机器人附近有车辆，退出贴边模式，清空贴边配置");
    switchParameterMode(false);
    return;
   }

   // Check for protruding obstacles that prohibit entering edge-following mode
   if (hasProtrudingObstacleInMonitorCorridor(robot_pose))
   {
     RCLCPP_INFO_THROTTLE(logger_, *(clock_), 2000, "Edge following: 机器人附近有障碍物，退出贴边模式，清空贴边配置");
     if(wall_line_points_.size() > 0) wall_line_points_.clear();
     switchParameterMode(false);
     return;
   }

    // 提取机器人当前朝向（从四元数转换为偏航角）
    double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);
    // 提取输入路径的首尾点
    const auto& start_pose = input_path.poses.front().pose.position;
    const auto& end_pose = input_path.poses.back().pose.position;
    
    // 计算路径方向向量（从起点指向终点）
    const double dx_path = end_pose.x - start_pose.x;
    const double dy_path = end_pose.y - start_pose.y;
    const double path_length = std::hypot(dx_path, dy_path);
    if (path_length > cfg_->wall_line.min_path_line_length) {
      // 计算路径方向角度（相对于世界坐标系）
      const double path_yaw = std::atan2(dy_path, dx_path);
      
      // 计算机器人朝向与路径方向的夹角
      double angle_diff = path_yaw - robot_yaw;
      
      // 归一化角度到[-π, π]范围
      while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
      while (angle_diff < -M_PI) angle_diff += 2 * M_PI;
      
      // 检查夹角是否超出±45度范围
      if (std::fabs(angle_diff) > M_PI / 4) {
        if(wall_line_points_.size() > 0) wall_line_points_.clear();
        RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "Edge following: 机器人方向与路径方向夹角太大: %.2f，退出贴边模式，清空贴边配置",
                    angle_diff * 180.0 / M_PI);
        switchParameterMode(false);
        return;
      }
    } else {
      if(wall_line_points_.size() > 0) wall_line_points_.clear();
      RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "Edge following: 路径长度太短(%.2f)，退出贴边模式，清空贴边配置", path_length);
      switchParameterMode(false);
      return;
    }
    const double dir_input_x = dx_path / path_length;
    const double dir_input_y = dy_path / path_length;

    // 遍历所有墙线
    bool found_valid_wall = false;
    double min_distance = std::numeric_limits<double>::max();
    nav_msgs::msg::Path best_wall_path;
    geometry_msgs::msg::Point best_wall_start, best_wall_end;
    double best_robot_to_edge_distance = std::numeric_limits<double>::max();
    std::size_t length_valid_count = 0;
    std::size_t parallel_count = 0;
    double nearest_path_distance = -1.0;
    double nearest_robot_distance = -1.0;
    double nearest_angle_deg = -1.0;
    double nearest_wall_length = -1.0;
    for(const auto& wall_path : wall_line) 
    {
      if(wall_path.poses.size() < 2) continue; // 无效墙线
      
      // 提取墙线端点
      const auto& wall_start = wall_path.poses.front().pose.position;
      const auto& wall_end = wall_path.poses.back().pose.position;
      
      // 计算墙线方向向量
      const double dx_wall = wall_end.x - wall_start.x;
      const double dy_wall = wall_end.y - wall_start.y;
      const double wall_length = std::hypot(dx_wall, dy_wall);
      if(wall_length < min_wall_line_length_) continue; // 无效墙线
      ++length_valid_count;
      
      const double dir_wall_x = dx_wall / wall_length;
      const double dir_wall_y = dy_wall / wall_length;
      
      // 计算平行度（余弦值）
      const double dot_product = dir_input_x * dir_wall_x + dir_input_y * dir_wall_y;
      const double cos_theta = std::fabs(dot_product);
      const double parallel_threshold = std::cos(parallel_tolerance / 180 * M_PI);
      
      // 检查平行度是否满足要求
      if(cos_theta < parallel_threshold) continue;
      ++parallel_count;
      
      // 计算垂直距离
      const double A = dy_wall;
      const double B = -dx_wall;
      const double C = wall_end.x * wall_start.y - wall_start.x * wall_end.y;
      
      const double numerator = std::fabs(A * start_pose.x + B * start_pose.y + C);
      const double denominator = std::hypot(A, B);
      const double avg_distance = numerator / denominator;
      const double robot_to_edge_distance =
        std::fabs(A * robot_pose.pose.position.x + B * robot_pose.pose.position.y + C) / denominator;
      if (nearest_path_distance < 0.0 || avg_distance < nearest_path_distance) {
        nearest_path_distance = avg_distance;
        nearest_robot_distance = robot_to_edge_distance;
        nearest_angle_deg = std::acos(std::min(1.0, cos_theta)) * 180.0 / M_PI;
        nearest_wall_length = wall_length;
      }
      
      // 记录满足平行度且距离最小的墙线
      if (avg_distance <= distance_tolerance && avg_distance < min_distance) 
      {
        found_valid_wall = true;
        min_distance = avg_distance;
        best_robot_to_edge_distance = robot_to_edge_distance;
        best_wall_path = wall_path;
        best_wall_start = wall_start;
        best_wall_end = wall_end;
      }
    }

    // 5. 如果找到最佳匹配的墙线，更新配置
    if (found_valid_wall) 
    {
      const Eigen::Vector2d candidate_wall_start(best_wall_start.x, best_wall_start.y);
      const Eigen::Vector2d candidate_wall_end(best_wall_end.x, best_wall_end.y);
      const Eigen::Vector2d robot_pos(
        robot_pose.pose.position.x, robot_pose.pose.position.y);
      if (protrusionBlocksEdgeEntryForWallSegment(
          candidate_wall_start, candidate_wall_end, robot_pos))
      {
        return;
      }

      if(wall_line_points_.size() > 0) wall_line_points_.clear();
      wall_line_points_.emplace_back(Eigen::Vector2d(best_wall_start.x, best_wall_start.y));
      wall_line_points_.emplace_back(Eigen::Vector2d(best_wall_end.x, best_wall_end.y));
      updateScheduledWallDistWeights(best_robot_to_edge_distance);
      wall_line_update_time_ = clock_->now();
      std_msgs::msg::Float32 distance;
      distance.data = static_cast<float>(best_robot_to_edge_distance);
      edge_distance_publisher_->publish(distance);
      
      // Switch to edge-following mode parameters
      switchParameterMode(true);
      
      // 发布可视化标记
      visualization_msgs::msg::Marker marker_msg;
      marker_msg.ns = "teb_local_planner";
      marker_msg.id = 0;
      marker_msg.type = visualization_msgs::msg::Marker::LINE_LIST;
      marker_msg.action = visualization_msgs::msg::Marker::ADD;
      marker_msg.scale.x = 0.1;
      marker_msg.color.r = 1.0;
      marker_msg.color.g = 1.0;
      marker_msg.color.b = 0.0;
      marker_msg.color.a = 1.0;
      
      geometry_msgs::msg::Point start_point, end_point;
      start_point.x = best_wall_start.x;
      start_point.y = best_wall_start.y;
      start_point.z = 0.0;
      
      end_point.x = best_wall_end.x;
      end_point.y = best_wall_end.y;
      end_point.z = 0.0;
      
      marker_msg.points.push_back(start_point);
      marker_msg.points.push_back(end_point);
      
      marker_msg.header.stamp = clock_->now();
      marker_msg.header.frame_id = input_path.header.frame_id;
      
      wall_line_marker_publisher_->publish(marker_msg);
    }
    else 
    {
      // 6. 如果没有找到合适的墙线，检查是否需要清除现有配置
      if(wall_line_points_.size() > 0)
      {
        auto time_diff = clock_->now() - wall_line_update_time_;
        if (time_diff.seconds() > keep_wall_line_time_)
        {
          wall_line_points_.clear();
          // Switch back to normal mode parameters
          switchParameterMode(false);
        }
      }
    }
    const bool have_active_wall = wall_line_points_.size() >= 2;
    std::string active_segment = "N/A";
    if (have_active_wall) {
      std::ostringstream segment;
      segment << std::fixed << std::setprecision(2)
              << "(" << wall_line_points_[0].x() << "," << wall_line_points_[0].y() << ")-("
              << wall_line_points_[1].x() << "," << wall_line_points_[1].y() << ")";
      active_segment = segment.str();
    }
    const char * candidate_status = found_valid_wall ? "已选中" :
      (wall_line.empty() ? "无候选线" :
      (length_valid_count == 0 ? "无有效候选线" :
      (parallel_count == 0 ? "角度不符" : "距离超限")));
    const std::string wall_length_text = formatEdgeLogMetric(nearest_wall_length, parallel_count > 0, " m");
    const std::string angle_text = formatEdgeLogMetric(nearest_angle_deg, parallel_count > 0, "°");
    const std::string path_distance_text = formatEdgeLogMetric(nearest_path_distance, parallel_count > 0, " m");
    const std::string robot_distance_text = formatEdgeLogMetric(nearest_robot_distance, parallel_count > 0, " m");
    RCLCPP_INFO_THROTTLE(
      logger_, *(clock_), 2000,
      "[Edge following][wall] 状态=%s 车辆=%zu 路径长=%.2f m 候选=%zu 长度合格=%zu 平行合格=%zu "
      "最近候选长=%s 夹角=%s 路径起点距墙=%s 机器人距墙=%s "
      "选中=%d 贴边中=%d 当前线段=%s "
      "障碍距离=%.2f m 时间权重=%.2f 墙线权重=%.2f 侧隙Pull=%.2f",
      candidate_status, nearby_vehicle_count, path_length, wall_line.size(),
      length_valid_count, parallel_count, wall_length_text.c_str(), angle_text.c_str(),
      path_distance_text.c_str(), robot_distance_text.c_str(),
      found_valid_wall ? 1 : 0, is_edge_following_mode_ ? 1 : 0, active_segment.c_str(),
      cfg_->obstacles.min_obstacle_dist, cfg_->optim.weight_optimaltime,
      cfg_->optim.weight_wall_line_dist, cfg_->optim.weight_wall_side_pull);
 }
 
 void TebLocalPlannerROS::updateCurbLineVec(
   const nav_msgs::msg::Path curb_line, 
   nav_msgs::msg::Path& input_path,
   const double parallel_tolerance,
   const double distance_tolerance,
   const geometry_msgs::msg::PoseStamped& robot_pose)
 {
   
   std::lock_guard<std::mutex> l(update_curb_line_mutex_);

   // 如果输入路径长度小于2，则清空wall_line_points_并退出
   if (input_path.poses.size() < 2) {
     if(wall_line_points_.size() > 0) wall_line_points_.clear();
    RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "[updateCurbLineVec] Edge following: 路径点数太少(%zu)，退出贴边模式，清空贴边配置",
                input_path.poses.size());
    switchParameterMode(false);
    return;
   }

   // 贴边时：车辆在「方向前后 × 墙线法向内外」走廊内则退出（与 updateWallLineVec 逻辑一致）
   bool has_near_vehicles = false;
  std::size_t nearby_vehicle_count = 0;
   {
     std::lock_guard<std::mutex> veh_lock(global_vehicle_poses_mutex_);
    nearby_vehicle_count = global_vehicle_poses_.size();
     const bool have_wall_segment = (wall_line_points_.size() >= 2);
     Eigen::Vector2d w0, w1;
     if (have_wall_segment) {
       w0 = wall_line_points_[0];
       w1 = wall_line_points_[1];
     }
     for (const auto& vehicle : global_vehicle_poses_) {
       bool in_exit_region = false;
       if (have_wall_segment) {
         in_exit_region = isVehicleInEdgeFollowingExitCorridor(robot_pose, w0, w1, vehicle.pose);
       } else {
         in_exit_region = distance_points2d(robot_pose.pose.position, vehicle.pose.position) <
           cfg_->wall_line.close_vehicle_distance_threshold;
       }
       if (in_exit_region) {
         if (have_wall_segment) {
          RCLCPP_WARN_THROTTLE(
            logger_, *(clock_), 2000,
            "贴边检查: 车辆进入退出走廊，退出贴边模式");
         } else {
          RCLCPP_WARN_THROTTLE(
            logger_, *(clock_), 2000,
            "贴边检查: 车辆距离机器人 %.2f m，小于阈值 %.2f m，退出贴边模式",
             distance_points2d(robot_pose.pose.position, vehicle.pose.position),
             cfg_->wall_line.close_vehicle_distance_threshold);
         }
         has_near_vehicles = true;
         break;
       }
     }
   }
   if (has_near_vehicles)
   {
    if(wall_line_points_.size() > 0) wall_line_points_.clear();
    RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "[updateCurbLineVec] Edge following: 机器人附近有车辆，退出贴边模式，清空贴边配置");
    switchParameterMode(false);
    return;
   }

   // Check for protruding obstacles that prohibit entering edge-following mode
   if (hasProtrudingObstacleInMonitorCorridor(robot_pose))
   {
     RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "[updateCurbLineVec] Edge following: 机器人附近有障碍物，退出贴边模式，清空贴边配置");
     if(wall_line_points_.size() > 0) wall_line_points_.clear();
     switchParameterMode(false);
     return;
   }

    // 提取机器人当前朝向（从四元数转换为偏航角）
    double robot_yaw = tf2::getYaw(robot_pose.pose.orientation);
    
    // 提取输入路径的首尾点
    const auto& start_pose = input_path.poses.front().pose.position;
    const auto& end_pose = input_path.poses.back().pose.position;
    
    // 计算路径方向向量（从起点指向终点）
    const double dx_path = end_pose.x - start_pose.x;
    const double dy_path = end_pose.y - start_pose.y;
    const double path_length = std::hypot(dx_path, dy_path);
    // 如果路径长度小于min_wall_line_length_，则清空wall_line_points_并退出
    if (path_length > cfg_->wall_line.min_path_line_length) {
      // 计算路径方向角度（相对于世界坐标系）
      const double path_yaw = std::atan2(dy_path, dx_path);
      
      // 计算机器人朝向与路径方向的夹角
      double angle_diff = path_yaw - robot_yaw;
      
      // 归一化角度到[-π, π]范围
      while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
      while (angle_diff < -M_PI) angle_diff += 2 * M_PI;
      
      // 检查夹角是否超出±45度范围,如果超出则清空wall_line_points_并退出
      if (std::fabs(angle_diff) > M_PI / 4) {
        if(wall_line_points_.size() > 0) wall_line_points_.clear();
        RCLCPP_WARN_THROTTLE(logger_, *(clock_), 2000, "[updateCurbLineVec] Edge following: 机器人方向与路径方向夹角太大: %.2f，退出贴边模式，清空贴边配置",
                    angle_diff * 180.0 / M_PI);
        switchParameterMode(false);
        return;
      }
    } else {
      // 6. 如果没有找到合适的墙线，检查是否需要清除现有配置
      if(wall_line_points_.size() > 0) wall_line_points_.clear();
      switchParameterMode(false);
      return;
    }
   
   const double dir_input_x = dx_path / path_length;
   const double dir_input_y = dy_path / path_length;
 
   // 3. 遍历所有墙线
   bool found_valid_wall = false;
   double min_distance = std::numeric_limits<double>::max();
   nav_msgs::msg::Path best_wall_path;
   geometry_msgs::msg::Point best_wall_start, best_wall_end;
   double best_robot_to_edge_distance = std::numeric_limits<double>::max();
 double candidate_wall_length = -1.0;
 double candidate_angle_deg = -1.0;
 double candidate_path_distance = -1.0;
 double candidate_robot_distance = -1.0;
 bool candidate_parallel = false;
   if(curb_line.poses.size() > 1)
   {
     // 4. 提取墙线端点
     const auto& wall_start = curb_line.poses.front().pose.position;
     const auto& wall_end = curb_line.poses.back().pose.position;
     
     // 5. 计算墙线方向向量
     const double dx_wall = wall_end.x - wall_start.x;
     const double dy_wall = wall_end.y - wall_start.y;
     const double wall_length = std::hypot(dx_wall, dy_wall);
     candidate_wall_length = wall_length;
     if(wall_length > min_wall_line_length_)
     {
       const double dir_wall_x = dx_wall / wall_length;
       const double dir_wall_y = dy_wall / wall_length;
       
       // 计算平行度（余弦值）
       const double dot_product = dir_input_x * dir_wall_x + dir_input_y * dir_wall_y;
       const double cos_theta = std::fabs(dot_product);
       const double parallel_angle_deg = std::acos(std::min(1.0, cos_theta)) * 180.0 / M_PI;
       candidate_angle_deg = parallel_angle_deg;
       const double parallel_threshold = std::abs(std::cos(parallel_tolerance / 180 * M_PI));
       candidate_parallel = cos_theta > parallel_threshold;
       const double A = dy_wall;
       const double B = -dx_wall;
       const double C = wall_end.x * wall_start.y - wall_start.x * wall_end.y;
       const double denominator = std::hypot(A, B);
       candidate_path_distance =
         std::fabs(A * start_pose.x + B * start_pose.y + C) / denominator;
       candidate_robot_distance =
         std::fabs(A * robot_pose.pose.position.x + B * robot_pose.pose.position.y + C) / denominator;
       // 检查平行度是否满足要求
       if(candidate_parallel)
       {
         // 记录满足平行度且距离最小的墙线
         if (candidate_path_distance <= distance_tolerance && candidate_path_distance < min_distance) 
         {
           found_valid_wall = true;
           min_distance = candidate_path_distance;
           best_robot_to_edge_distance = candidate_robot_distance;
           best_wall_path = curb_line;
           best_wall_start = wall_start;
           best_wall_end = wall_end;
         }
       }
     }
   }
 
   // 5. 如果找到最佳匹配的墙线，更新配置
   if (found_valid_wall) 
   {
     const Eigen::Vector2d candidate_wall_start(best_wall_start.x, best_wall_start.y);
     const Eigen::Vector2d candidate_wall_end(best_wall_end.x, best_wall_end.y);
     const Eigen::Vector2d robot_pos(
       robot_pose.pose.position.x, robot_pose.pose.position.y);
     if (protrusionBlocksEdgeEntryForWallSegment(
         candidate_wall_start, candidate_wall_end, robot_pos))
     {
       return;
     }

     if(wall_line_points_.size() > 0) wall_line_points_.clear();
     wall_line_points_.emplace_back(Eigen::Vector2d(best_wall_start.x, best_wall_start.y));
     wall_line_points_.emplace_back(Eigen::Vector2d(best_wall_end.x, best_wall_end.y));
     
     updateScheduledWallDistWeights(best_robot_to_edge_distance);
     wall_line_update_time_ = clock_->now();
     std_msgs::msg::Float32 distance;
     distance.data = static_cast<float>(best_robot_to_edge_distance);
     edge_distance_publisher_->publish(distance);
     
     // Switch to edge-following mode parameters
     switchParameterMode(true);
     
     // 发布可视化标记
     visualization_msgs::msg::Marker marker_msg;
     marker_msg.ns = "teb_local_planner";
     marker_msg.id = 0;
     marker_msg.type = visualization_msgs::msg::Marker::LINE_LIST;
     marker_msg.action = visualization_msgs::msg::Marker::ADD;
     marker_msg.scale.x = 0.1;
     marker_msg.color.r = 1.0;
     marker_msg.color.g = 1.0;
     marker_msg.color.b = 0.0;
     marker_msg.color.a = 1.0;
     
     geometry_msgs::msg::Point start_point, end_point;
     start_point.x = best_wall_start.x;
     start_point.y = best_wall_start.y;
     start_point.z = 0.0;
     
     end_point.x = best_wall_end.x;
     end_point.y = best_wall_end.y;
     end_point.z = 0.0;
     
     marker_msg.points.push_back(start_point);
     marker_msg.points.push_back(end_point);
     
     marker_msg.header.stamp = clock_->now();
     marker_msg.header.frame_id = input_path.header.frame_id;
     
     wall_line_marker_publisher_->publish(marker_msg);
   }
   else 
   {
     // 6. 如果没有找到合适的墙线，检查是否需要清除现有配置
     if(wall_line_points_.size() > 0)
     {
       auto time_diff = clock_->now() - wall_line_update_time_;
       if (time_diff.seconds() > keep_wall_line_time_)
       {
         wall_line_points_.clear();
         RCLCPP_INFO(logger_,
                     "[updateCurbLineVec] Edge following: 超过 keep_wall_line_time(%.2fs)，清空贴边配置并退出贴边模式",
                     keep_wall_line_time_);
         
         // Switch back to normal mode parameters
         switchParameterMode(false);
       }
     }
   }
   const bool have_curb_candidate = curb_line.poses.size() >= 2;
   std::string candidate_segment = "N/A";
   if (have_curb_candidate) {
     std::ostringstream segment;
     segment << std::fixed << std::setprecision(2)
             << "(" << curb_line.poses.front().pose.position.x << ","
             << curb_line.poses.front().pose.position.y << ")-("
             << curb_line.poses.back().pose.position.x << ","
             << curb_line.poses.back().pose.position.y << ")";
     candidate_segment = segment.str();
   }
   const bool have_curb_geometry = candidate_angle_deg >= 0.0;
   const char * candidate_status = found_valid_wall ? "已选中" :
     (!have_curb_candidate ? "无候选线" :
     (!have_curb_geometry ? "墙线过短" :
     (!candidate_parallel ? "角度不符" : "距离超限")));
   const std::string wall_length_text = formatEdgeLogMetric(candidate_wall_length, have_curb_candidate, " m");
   const std::string angle_text = formatEdgeLogMetric(candidate_angle_deg, have_curb_geometry, "°");
   const std::string path_distance_text = formatEdgeLogMetric(candidate_path_distance, have_curb_geometry, " m");
   const std::string robot_distance_text = formatEdgeLogMetric(candidate_robot_distance, have_curb_geometry, " m");
   RCLCPP_INFO_THROTTLE(
     logger_, *(clock_), 2000,
     "[Edge following][curb] 状态=%s 车辆=%zu 路径长=%.2f m 候选点数=%zu "
     "墙线长=%s 夹角=%s 平行=%s 路径起点距墙=%s 机器人距墙=%s "
     "选中=%d 贴边中=%d 候选线段=%s "
     "障碍距离=%.2f m 时间权重=%.2f 墙线权重=%.2f 侧隙Pull=%.2f",
     candidate_status, nearby_vehicle_count, path_length, curb_line.poses.size(),
     wall_length_text.c_str(), angle_text.c_str(),
     have_curb_geometry ? (candidate_parallel ? "1" : "0") : "N/A",
     path_distance_text.c_str(), robot_distance_text.c_str(),
     found_valid_wall ? 1 : 0, is_edge_following_mode_ ? 1 : 0,
     candidate_segment.c_str(),
     cfg_->obstacles.min_obstacle_dist, cfg_->optim.weight_optimaltime,
     cfg_->optim.weight_wall_line_dist, cfg_->optim.weight_wall_side_pull);
 }
 
 
 void TebLocalPlannerROS::curb_line_callback(const nav_msgs::msg::Path::ConstSharedPtr msg)
 {
   
   std::lock_guard<std::mutex> l(curb_line_mutex_);
 
   curb_line_path_.poses.clear();
   if (msg->poses.size() == 0) {return;}
   // 获取当前时间戳
   rclcpp::Time current_time = clock_->now();
 
   if (msg->poses.size() > 1)
   {
     try {
       // 转换路径的起点和终点到map坐标系
       geometry_msgs::msg::PoseStamped start_pose_transformed;
       geometry_msgs::msg::PoseStamped end_pose_transformed;
       double curb_line_length = distance_points2d(msg->poses.front().pose.position, msg->poses.back().pose.position);
       if (curb_line_length < min_wall_line_length_)
       {
         return;
       }
       
       // 转换起点
       if (msg->header.frame_id != cfg_->map_frame) {
         try {
           geometry_msgs::msg::TransformStamped transform_start = tf_->lookupTransform(
             cfg_->map_frame, 
             msg->header.frame_id,
             tf2::TimePointZero,
             tf2::durationFromSec(0.5));
           tf2::doTransform(msg->poses.front(), start_pose_transformed, transform_start);
         } catch (const tf2::ExtrapolationException& ex) {
           RCLCPP_WARN(logger_, "curbLinePathCallback: 时间戳异常，重新转换起点: %s", ex.what());
           try {
             geometry_msgs::msg::TransformStamped transform_start = tf_->lookupTransform(
               cfg_->map_frame, 
               msg->header.frame_id,
               tf2::TimePointZero);
             tf2::doTransform(msg->poses.front(), start_pose_transformed, transform_start);
           } catch (const tf2::TransformException& ex2) {
             RCLCPP_ERROR(logger_, "curbLinePathCallback: 转换起点失败: %s", ex2.what());
             return; // Skip this message if transform fails
           }
         } catch (const tf2::TransformException& ex) {
           RCLCPP_ERROR(logger_, "curbLinePathCallback: 转换起点异常: %s", ex.what());
           return; // Skip this message if transform fails
         }
       } else {
         start_pose_transformed = msg->poses.front();
       }
       
       // 转换终点
       if (msg->header.frame_id != cfg_->map_frame) {
         try {
           geometry_msgs::msg::TransformStamped transform_end = tf_->lookupTransform(
             cfg_->map_frame, 
             msg->header.frame_id,
             tf2::TimePointZero,
             tf2::durationFromSec(0.5));
           tf2::doTransform(msg->poses.back(), end_pose_transformed, transform_end);
         } catch (const tf2::ExtrapolationException& ex) {
           RCLCPP_WARN(logger_, "curbLinePathCallback: 转换终点异常: %s, 重新转换", ex.what());
           try {
             geometry_msgs::msg::TransformStamped transform_end = tf_->lookupTransform(
               cfg_->map_frame, 
               msg->header.frame_id,
               tf2::TimePointZero);
             tf2::doTransform(msg->poses.back(), end_pose_transformed, transform_end);
           } catch (const tf2::TransformException& ex2) {
             RCLCPP_ERROR(logger_, "curbLinePathCallback: 转换终点失败: %s", ex2.what());
             return; // Skip this message if transform fails
           }
         } catch (const tf2::TransformException& ex) {
           RCLCPP_ERROR(logger_, "curbLinePathCallback: 转换终点异常: %s", ex.what());
           return; // Skip this message if transform fails
         }
       } else {
         end_pose_transformed = msg->poses.back();
       }
       
       // 更新转换后的位姿的时间戳和坐标系
       start_pose_transformed.header.stamp = current_time;
       start_pose_transformed.header.frame_id = cfg_->map_frame;
       end_pose_transformed.header.stamp = current_time;
       end_pose_transformed.header.frame_id = cfg_->map_frame;
       
       // 添加到路径中
       curb_line_path_.poses.emplace_back(start_pose_transformed);
       curb_line_path_.poses.emplace_back(end_pose_transformed);

       // 更新curb_line更新时间戳
       curb_line_update_time_ = clock_->now();
     }
     catch (tf2::TransformException &ex) {
       RCLCPP_WARN(logger_, 
                   "坐标变换失败: %s, 不更新curb_line_path_", ex.what());
     }
   }
 }
       
 //Eigen::Vector2d TebLocalPlannerROS::tfPoseToEigenVector2dTransRot(const tf::Pose& tf_vel)
 //{
 //  Eigen::Vector2d vel;
 //  vel.coeffRef(0) = std::sqrt( tf_vel.getOrigin().getX() * tf_vel.getOrigin().getX() + tf_vel.getOrigin().getY() * tf_vel.getOrigin().getY() );
 //  vel.coeffRef(1) = tf::getYaw(tf_vel.getRotation());
 //  return vel;
 //}
       
       

}  // namespace teb_local_planner
