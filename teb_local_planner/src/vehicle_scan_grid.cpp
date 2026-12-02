/*********************************************************************
 * Time-cached vehicle point-cloud grid + inflated convex hull obstacles for TEB
 *********************************************************************/
#include "teb_local_planner/teb_local_planner_ros.h"

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <cmath>
#include <queue>
#include <vector>

namespace teb_local_planner
{
namespace
{
constexpr uint8_t kFree = 255;
constexpr uint8_t kOcc = 0;

double cross2d(const Eigen::Vector2d& O, const Eigen::Vector2d& A, const Eigen::Vector2d& B)
{
  return (A.x() - O.x()) * (B.y() - O.y()) - (A.y() - O.y()) * (B.x() - O.x());
}

std::vector<Eigen::Vector2d> convexHullMonotone(std::vector<Eigen::Vector2d> P)
{
  const int n = static_cast<int>(P.size());
  if (n <= 2) {
    return P;
  }
  std::sort(P.begin(), P.end(), [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
    return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
  });
  int k = 0;
  std::vector<Eigen::Vector2d> H(static_cast<size_t>(2 * n));
  for (int i = 0; i < n; ++i) {
    while (k >= 2 && cross2d(H[static_cast<size_t>(k - 2)], H[static_cast<size_t>(k - 1)], P[static_cast<size_t>(i)]) <= 0.0) {
      --k;
    }
    H[static_cast<size_t>(k++)] = P[static_cast<size_t>(i)];
  }
  for (int i = n - 2, t = k + 1; i >= 0; --i) {
    while (k >= t && cross2d(H[static_cast<size_t>(k - 2)], H[static_cast<size_t>(k - 1)], P[static_cast<size_t>(i)]) <= 0.0) {
      --k;
    }
    H[static_cast<size_t>(k++)] = P[static_cast<size_t>(i)];
  }
  H.resize(static_cast<size_t>(k - 1));
  return H;
}

std::vector<Eigen::Vector2d> expandConvexHull(
  const std::vector<Eigen::Vector2d>& hull, double margin)
{
  if (hull.empty() || margin <= 0.0) {
    return hull;
  }
  // Approximate the Minkowski sum with a disk. A fixed vertex scale does not
  // give a fixed clearance along the sides of vehicles of different sizes.
  constexpr int kDirections = 32;
  std::vector<Eigen::Vector2d> expanded;
  expanded.reserve(hull.size() * kDirections);
  for (const auto& p : hull) {
    for (int i = 0; i < kDirections; ++i) {
      const double angle = 2.0 * M_PI * static_cast<double>(i) / kDirections;
      expanded.emplace_back(
        p.x() + margin * std::cos(angle),
        p.y() + margin * std::sin(angle));
    }
  }
  return convexHullMonotone(std::move(expanded));
}

std::vector<Eigen::Vector2d> circleOutline(
  const Eigen::Vector2d& center, double radius)
{
  constexpr int kDirections = 32;
  std::vector<Eigen::Vector2d> outline;
  outline.reserve(kDirections);
  for (int i = 0; i < kDirections; ++i) {
    const double angle = 2.0 * M_PI * static_cast<double>(i) / kDirections;
    outline.emplace_back(
      center.x() + radius * std::cos(angle),
      center.y() + radius * std::sin(angle));
  }
  return outline;
}

}  // namespace

void TebLocalPlannerROS::vehicleScanCloudCallback(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  if (!cfg_->obstacles.enable_vehicle_scan_grid) {
    return;
  }
  std::lock_guard<std::mutex> lock(vehicle_scan_cloud_mutex_);
  latest_vehicle_cloud_ = msg;
  latest_vehicle_cloud_received_ns_ = clock_->now().nanoseconds();
  ++latest_vehicle_cloud_sequence_;
}

void TebLocalPlannerROS::updateVehicleScanOccupancyGrid()
{
  const double res = cfg_->obstacles.vehicle_scan_grid_resolution;
  const double width = cfg_->obstacles.vehicle_scan_grid_width;
  const double height = cfg_->obstacles.vehicle_scan_grid_height;
  const double cache_time = cfg_->obstacles.vehicle_scan_cache_time_s;
  if (!std::isfinite(res) || res < 1e-9 || !std::isfinite(width) || width < 1e-4 ||
      !std::isfinite(height) || height < 1e-4 || !std::isfinite(cache_time) || cache_time <= 0.0) {
    return;
  }
  const int64_t now_ns = clock_->now().nanoseconds();
  // A simulation/bag time rewind invalidates all observations from the old timeline.
  if (now_ns < vehicle_scan_last_update_ns_ || vehicle_scan_cached_resolution_ != res) {
    vehicle_scan_grid_ready_ = false;
  }
  vehicle_scan_last_update_ns_ = now_ns;
  vehicle_scan_cached_resolution_ = res;

  const int origin_ix = static_cast<int>(std::floor((robot_pose_.x() - 0.5 * width) / res));
  const int origin_iy = static_cast<int>(std::floor((robot_pose_.y() - 0.5 * height) / res));
  const int nx = std::max(1, static_cast<int>(std::ceil(width / res)));
  const int ny = std::max(1, static_cast<int>(std::ceil(height / res)));
  const size_t cells = static_cast<size_t>(nx) * static_cast<size_t>(ny);
  std::vector<uint8_t> grid(cells, kFree);
  std::vector<int64_t> last_seen(cells, 0);
  const auto fresh = [&](int64_t observed_ns) {
    return observed_ns <= now_ns &&
      static_cast<double>(now_ns - observed_ns) * 1e-9 < cache_time;
  };

  if (vehicle_scan_grid_ready_) {
    for (int j = 0; j < vehicle_scan_ny_; ++j) {
      for (int i = 0; i < vehicle_scan_nx_; ++i) {
        const size_t old_id = static_cast<size_t>(i + j * vehicle_scan_nx_);
        if (vehicle_scan_grid_[old_id] != kOcc || !fresh(vehicle_scan_last_seen_ns_[old_id])) {
          continue;
        }
        const int ni = vehicle_scan_origin_ix_ + i - origin_ix;
        const int nj = vehicle_scan_origin_iy_ + j - origin_iy;
        if (ni >= 0 && ni < nx && nj >= 0 && nj < ny) {
          const size_t id = static_cast<size_t>(ni + nj * nx);
          grid[id] = kOcc;
          last_seen[id] = vehicle_scan_last_seen_ns_[old_id];
        }
      }
    }
  }
  vehicle_scan_origin_ix_ = origin_ix;
  vehicle_scan_origin_iy_ = origin_iy;
  vehicle_scan_nx_ = nx;
  vehicle_scan_ny_ = ny;
  vehicle_scan_grid_.swap(grid);
  vehicle_scan_last_seen_ns_.swap(last_seen);
  vehicle_scan_grid_ready_ = true;

  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
  uint64_t sequence;
  int64_t received_ns;
  {
    std::lock_guard<std::mutex> lock(vehicle_scan_cloud_mutex_);
    cloud = latest_vehicle_cloud_;
    sequence = latest_vehicle_cloud_sequence_;
    received_ns = latest_vehicle_cloud_received_ns_;
  }
  if (!cloud || sequence == vehicle_scan_processed_sequence_) {
    return;
  }

  const int64_t stamp_ns = static_cast<int64_t>(cloud->header.stamp.sec) * 1000000000LL +
      cloud->header.stamp.nanosec;
  // Receive time bounds future stamps; old stamped messages cannot renew old geometry.
  const int64_t observed_ns = stamp_ns == 0 ? received_ns : std::min(stamp_ns, received_ns);
  if (observed_ns < 0 || stamp_ns > now_ns || !fresh(observed_ns)) {
    vehicle_scan_processed_sequence_ = sequence;
    RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 2000,
      "vehicle scan: expired or future frame (age=%.3f s, cache=%.3f s)",
      static_cast<double>(now_ns - observed_ns) * 1e-9, cache_time);
    return;
  }
  if (cloud->data.empty() || cloud->width == 0 || cloud->height == 0) {
    vehicle_scan_processed_sequence_ = sequence;
    return;
  }

  bool has_x = false, has_y = false, has_z = false;
  for (const auto& field : cloud->fields) {
    const bool valid = field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
      field.count == 1 && static_cast<uint64_t>(field.offset) + sizeof(float) <= cloud->point_step;
    if (field.name == "x") has_x = valid;
    if (field.name == "y") has_y = valid;
    if (field.name == "z") has_z = valid;
  }
  if (!has_x || !has_y || !has_z ||
      static_cast<uint64_t>(cloud->row_step) * cloud->height > cloud->data.size() ||
      static_cast<uint64_t>(cloud->point_step) * cloud->width > cloud->row_step) {
    vehicle_scan_processed_sequence_ = sequence;
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000,
      "vehicle scan: invalid PointCloud2 layout or FLOAT32 xyz fields");
    return;
  }

  sensor_msgs::msg::PointCloud2 cloud_map;
  if (cloud->header.frame_id == cfg_->map_frame) {
    cloud_map = *cloud;
  } else {
    try {
      const auto transform = tf_->lookupTransform(
        cfg_->map_frame, cloud->header.frame_id,
        rclcpp::Time(cloud->header.stamp, clock_->get_clock_type()));
      tf2::doTransform(*cloud, cloud_map, transform);
    } catch (const tf2::TransformException& ex) {
      // Retry this pending frame while it is fresh, without refreshing its observation time.
      RCLCPP_DEBUG_THROTTLE(logger_, *clock_, 2000,
        "vehicle scan: TF %s<-%s: %s", cfg_->map_frame.c_str(), cloud->header.frame_id.c_str(), ex.what());
      return;
    }
  }
  vehicle_scan_processed_sequence_ = sequence;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud_map, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud_map, "y");
  for (; x != x.end(); ++x, ++y) {
    const double mx = *x, my = *y;
    if (!std::isfinite(mx) || !std::isfinite(my)) continue;
    // Bound coordinates before conversion to integer, also avoiding overflow for distant points.
    const double gx = std::floor(mx / res) - origin_ix;
    const double gy = std::floor(my / res) - origin_iy;
    if (gx >= 0 && gx < nx && gy >= 0 && gy < ny) {
      const size_t id = static_cast<size_t>(gx) + static_cast<size_t>(gy) * nx;
      vehicle_scan_grid_[id] = kOcc;
      vehicle_scan_last_seen_ns_[id] = std::max(vehicle_scan_last_seen_ns_[id], observed_ns);
    }
  }
}

void TebLocalPlannerROS::prepareVehicleScanObstacles()
{
  vehicle_scan_obstacles_.clear();
  if (!cfg_->obstacles.enable_vehicle_scan_grid) return;
  updateVehicleScanOccupancyGrid();
  buildVehicleScanInflatedHullObstacles();
  if (cfg_->obstacles.publish_vehicle_scan_grid) publishVehicleScanOccupancyGrid();
}

void TebLocalPlannerROS::appendVehicleScanInflatedHullObstacles()
{
  obstacles_.insert(obstacles_.end(), vehicle_scan_obstacles_.begin(), vehicle_scan_obstacles_.end());
}

void TebLocalPlannerROS::buildVehicleScanInflatedHullObstacles()
{
  vehicle_scan_obstacles_.clear();
  if (!vehicle_scan_grid_ready_ || vehicle_scan_nx_ <= 0 || vehicle_scan_ny_ <= 0) {
    return;
  }
  const double res = cfg_->obstacles.vehicle_scan_grid_resolution;
  const double margin = std::max(0.0, cfg_->obstacles.vehicle_hull_margin_m);
  const int nx = vehicle_scan_nx_;
  const int ny = vehicle_scan_ny_;

  const bool publish_debug =
    cfg_->obstacles.publish_vehicle_hull_debug && vehicle_hull_debug_pub_;
  visualization_msgs::msg::MarkerArray debug_markers;
  if (publish_debug) {
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = cfg_->map_frame;
    clear.header.stamp = clock_->now();
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    debug_markers.markers.push_back(clear);
  }
  int cluster_id = 0;
  const auto add_outline = [&](const std::vector<Eigen::Vector2d>& vertices,
                               const char* marker_ns, int id,
                               float red, float green, float blue) {
    if (!publish_debug || vertices.empty()) {
      return;
    }
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = cfg_->map_frame;
    marker.header.stamp = clock_->now();
    marker.ns = marker_ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.05;
    marker.color.r = red;
    marker.color.g = green;
    marker.color.b = blue;
    marker.color.a = 1.0;
    marker.lifetime = rclcpp::Duration::from_seconds(0.5);
    for (const auto& vertex : vertices) {
      geometry_msgs::msg::Point point;
      point.x = vertex.x();
      point.y = vertex.y();
      point.z = 0.05;
      marker.points.push_back(point);
    }
    marker.points.push_back(marker.points.front());
    debug_markers.markers.push_back(std::move(marker));
  };

  const int di[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
  const int dj[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

  std::vector<uint8_t> visited(static_cast<size_t>(nx * ny), 0);

  for (int j = 0; j < ny; ++j) {
    for (int i = 0; i < nx; ++i) {
      const size_t sid = static_cast<size_t>(i + j * nx);
      if (visited[sid] != 0 || vehicle_scan_grid_[sid] != kOcc) {
        continue;
      }

      std::vector<Eigen::Vector2d> cluster_pts;
      std::queue<std::pair<int, int>> q;
      q.push({i, j});
      visited[sid] = 1;

      while (!q.empty()) {
        const auto cur = q.front();
        q.pop();
        const int ci = cur.first;
        const int cj = cur.second;
        const double cx = (vehicle_scan_origin_ix_ + ci + 0.5) * res;
        const double cy = (vehicle_scan_origin_iy_ + cj + 0.5) * res;
        cluster_pts.emplace_back(cx, cy);

        for (int k = 0; k < 8; ++k) {
          const int ni = ci + di[k];
          const int nj = cj + dj[k];
          if (ni < 0 || ni >= nx || nj < 0 || nj >= ny) {
            continue;
          }
          const size_t nid = static_cast<size_t>(ni + nj * nx);
          if (visited[nid] != 0 || vehicle_scan_grid_[nid] != kOcc) {
            continue;
          }
          visited[nid] = 1;
          q.push({ni, nj});
        }
      }

      if (cluster_pts.empty()) {
        continue;
      }
      if (cluster_pts.size() == 1) {
        const double raw_radius = res * 0.5;
        const double r = raw_radius + margin;
        vehicle_scan_obstacles_.push_back(ObstaclePtr(
          new CircularObstacle(cluster_pts[0].x(), cluster_pts[0].y(), r)));
        vehicle_scan_obstacles_.back()->setVehicleObstacle();
        add_outline(circleOutline(cluster_pts[0], raw_radius),
          "vehicle_hull_raw", cluster_id, 0.0f, 0.8f, 1.0f);
        add_outline(circleOutline(cluster_pts[0], r),
          "vehicle_hull_margin", cluster_id++, 1.0f, 0.45f, 0.0f);
        continue;
      }
      if (cluster_pts.size() == 2) {
        const Eigen::Vector2d a = cluster_pts[0];
        const Eigen::Vector2d b = cluster_pts[1];
        const double midx = 0.5 * (a.x() + b.x());
        const double midy = 0.5 * (a.y() + b.y());
        const double half_len = 0.5 * (a - b).norm();
        const double r = half_len + margin;
        vehicle_scan_obstacles_.push_back(ObstaclePtr(new CircularObstacle(midx, midy, r)));
        vehicle_scan_obstacles_.back()->setVehicleObstacle();
        const Eigen::Vector2d center(midx, midy);
        add_outline(circleOutline(center, half_len),
          "vehicle_hull_raw", cluster_id, 0.0f, 0.8f, 1.0f);
        add_outline(circleOutline(center, r),
          "vehicle_hull_margin", cluster_id++, 1.0f, 0.45f, 0.0f);
        continue;
      }

      std::vector<Eigen::Vector2d> hull = convexHullMonotone(cluster_pts);
      if (hull.size() < 3) {
        continue;
      }
      const std::vector<Eigen::Vector2d> raw_hull = hull;
      hull = expandConvexHull(hull, margin);

      PolygonObstacle* polyobst = new PolygonObstacle();
      for (const auto& v : hull) {
        polyobst->pushBackVertex(v.x(), v.y());
      }
      polyobst->finalizePolygon();
      polyobst->setVehicleObstacle();
      vehicle_scan_obstacles_.push_back(ObstaclePtr(polyobst));
      add_outline(raw_hull, "vehicle_hull_raw", cluster_id,
        0.0f, 0.8f, 1.0f);
      add_outline(hull, "vehicle_hull_margin", cluster_id++,
        1.0f, 0.45f, 0.0f);
    }
  }
  if (publish_debug) {
    vehicle_hull_debug_pub_->publish(debug_markers);
  }
}

void TebLocalPlannerROS::publishVehicleScanOccupancyGrid()
{
  if (!vehicle_scan_grid_pub_) {
    return;
  }
  if (!vehicle_scan_grid_ready_ || vehicle_scan_nx_ <= 0 || vehicle_scan_ny_ <= 0) {
    return;
  }
  nav_msgs::msg::OccupancyGrid msg;
  msg.header.stamp = clock_->now();
  msg.header.frame_id = cfg_->map_frame;
  msg.info.resolution = cfg_->obstacles.vehicle_scan_grid_resolution;
  msg.info.width = static_cast<uint32_t>(vehicle_scan_nx_);
  msg.info.height = static_cast<uint32_t>(vehicle_scan_ny_);
  msg.info.origin.position.x = vehicle_scan_origin_ix_ * msg.info.resolution;
  msg.info.origin.position.y = vehicle_scan_origin_iy_ * msg.info.resolution;
  msg.info.origin.position.z = 0.0;
  msg.info.origin.orientation.w = 1.0;

  msg.data.resize(vehicle_scan_grid_.size());
  for (size_t i = 0; i < vehicle_scan_grid_.size(); ++i) {
    msg.data[i] = (vehicle_scan_grid_[i] == kOcc) ? 100 : 0;
  }

  vehicle_scan_grid_pub_->publish(msg);
}

void TebLocalPlannerROS::vehiclePosesCallback(const geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
{
  
  if (!msg || !initialized_ || !costmap_ros_ || !tf_) {
    return;
  }

  // 获取机器人在 map 坐标系下的当前位姿
  geometry_msgs::msg::PoseStamped robot_pose_map;
  try {
    geometry_msgs::msg::TransformStamped tf_base_to_map =
      tf_->lookupTransform(
        cfg_->map_frame,
        costmap_ros_->getBaseFrameID(),
        tf2::TimePointZero,
        tf2::durationFromSec(0.5));

    robot_pose_map.header.stamp = tf_base_to_map.header.stamp;
    robot_pose_map.header.frame_id = cfg_->map_frame;
    robot_pose_map.pose.position.x = tf_base_to_map.transform.translation.x;
    robot_pose_map.pose.position.y = tf_base_to_map.transform.translation.y;
    robot_pose_map.pose.position.z = tf_base_to_map.transform.translation.z;
    robot_pose_map.pose.orientation = tf_base_to_map.transform.rotation;
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *(clock_), 2000,
      "车辆位姿回调: 获取机器人 map 系位姿失败: %s", ex.what());
    return;
  }

  const double new_vehicle_distance_threshold_sq = new_vehicle_distance_threshold_ * new_vehicle_distance_threshold_;

  // 先构造当前消息中、距离机器人小于阈值的候选车辆（位姿统一转换到 map 坐标系）
  std::vector<geometry_msgs::msg::PoseStamped> near_vehicles;
  near_vehicles.reserve(msg->poses.size());

  for (const auto &pose : msg->poses) {
    geometry_msgs::msg::PoseStamped vehicle_pose;
    vehicle_pose.header = msg->header;
    vehicle_pose.pose = pose;

    // 如有必要，将车辆位姿转换到 map 坐标系
    if (vehicle_pose.header.frame_id != cfg_->map_frame) {
      try {
        geometry_msgs::msg::TransformStamped tf_to_map =
          tf_->lookupTransform(
            cfg_->map_frame,
            vehicle_pose.header.frame_id,
            tf2::TimePointZero,
            tf2::durationFromSec(0.5));
        tf2::doTransform(vehicle_pose, vehicle_pose, tf_to_map);
      } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN_THROTTLE(
          logger_, *(clock_), 2000,
          "车辆位姿回调: 车辆位姿变换到 map 系失败: %s", ex.what());
        continue;
      }
    }

    const double dx = vehicle_pose.pose.position.x - robot_pose_map.pose.position.x;
    const double dy = vehicle_pose.pose.position.y - robot_pose_map.pose.position.y;
    const double dist_sq = dx * dx + dy * dy;

    if (dist_sq <= new_vehicle_distance_threshold_sq) {
      RCLCPP_INFO_THROTTLE(
        logger_, *(clock_), 2000,
        "车辆位姿回调: 发现附近车辆 (%.2f, %.2f)，距机器人: %.2f m",
        vehicle_pose.pose.position.x, vehicle_pose.pose.position.y, std::sqrt(dist_sq));
      near_vehicles.emplace_back(vehicle_pose);
    }
  }

  // 更新全局车辆列表：
  // (1) 先根据机器人位置剔除 global_vehicle_poses_ 中距离超过阈值的车辆
  // (2) 再从 near_vehicles 中加入新的车辆，如果与现有车辆距离太近则不加入
  const double erase_vehicle_distance_threshold_sq = erase_vehicle_distance_threshold_ * erase_vehicle_distance_threshold_;
  {
    std::lock_guard<std::mutex> veh_lock(global_vehicle_poses_mutex_);

    // (1) 移除距离机器人超过阈值的已有车辆
    auto it = global_vehicle_poses_.begin();
    while (it != global_vehicle_poses_.end()) {
      const double dx = it->pose.position.x - robot_pose_map.pose.position.x;
      const double dy = it->pose.position.y - robot_pose_map.pose.position.y;
      const double dist_sq = dx * dx + dy * dy;

      if (dist_sq > erase_vehicle_distance_threshold_sq) {
        RCLCPP_INFO_THROTTLE(
          logger_, *(clock_), 2000,
          "车辆位姿回调: 从全局列表移除车辆 (%.2f, %.2f)，距机器人: %.2f m",
          it->pose.position.x, it->pose.position.y, std::sqrt(dist_sq));
        it = global_vehicle_poses_.erase(it);
      } else {
        ++it;
      }
    }

    // (2) 对每一个候选车辆，若与现有车辆“距离相近”则认为是同一辆车，不重复加入
    for (const auto &candidate : near_vehicles) {
      bool exists_similar = false;
      for (const auto &existing : global_vehicle_poses_) {
        const double dx = existing.pose.position.x - candidate.pose.position.x;
        const double dy = existing.pose.position.y - candidate.pose.position.y;
        const double dist_sq = dx * dx + dy * dy;
        if (dist_sq <= same_vehicle_threshold_sq_) {
          RCLCPP_INFO_THROTTLE(
            logger_, *(clock_), 2000,
            "车辆位姿回调: 候选车辆 (%.2f, %.2f) 与已有车辆 (%.2f, %.2f) 过近 (%.2f m)，不加入全局列表",
            candidate.pose.position.x, candidate.pose.position.y,
            existing.pose.position.x, existing.pose.position.y,
            std::sqrt(dist_sq));
          exists_similar = true;
          break;
        }
      }

      if (!exists_similar) {
        global_vehicle_poses_.emplace_back(candidate);
      }
    }
  }
}

}  // namespace teb_local_planner
