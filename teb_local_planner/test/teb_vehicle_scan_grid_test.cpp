#include <gtest/gtest.h>
#include <rcl/time.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include "teb_local_planner/teb_local_planner_ros.h"
#include <limits>

namespace teb_local_planner
{
struct TebSplitModuleTestAccess
{
  static void setup(TebLocalPlannerROS& p, const rclcpp::Clock::SharedPtr& clock)
  {
    p.clock_ = clock;
    p.tf_ = std::make_shared<tf2_ros::Buffer>(clock);
    p.cfg_->map_frame = "map";
    p.cfg_->obstacles.enable_vehicle_scan_grid = true;
    p.cfg_->obstacles.vehicle_scan_cache_time_s = 0.5;
    p.cfg_->obstacles.publish_vehicle_hull_debug = false;
    p.cfg_->obstacles.publish_vehicle_scan_grid = false;
    p.cfg_->wall_line.enable_front_scan_protrusion_check = false;
    p.robot_pose_ = PoseSE2(0, 0, 0);
  }
  static void receive(TebLocalPlannerROS& p, sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud)
  { p.vehicleScanCloudCallback(cloud); }
  static void update(TebLocalPlannerROS& p) { p.updateVehicleScanOccupancyGrid(); }
  static bool occupied(const TebLocalPlannerROS& p, double x, double y)
  {
    const double res = p.cfg_->obstacles.vehicle_scan_grid_resolution;
    const int i = std::floor(x / res) - p.vehicle_scan_origin_ix_;
    const int j = std::floor(y / res) - p.vehicle_scan_origin_iy_;
    return i >= 0 && i < p.vehicle_scan_nx_ && j >= 0 && j < p.vehicle_scan_ny_ &&
      p.vehicle_scan_grid_[i + j * p.vehicle_scan_nx_] == 0;
  }
  static std::size_t count(const TebLocalPlannerROS& p)
  { return std::count(p.vehicle_scan_grid_.begin(), p.vehicle_scan_grid_.end(), 0); }
  static void move(TebLocalPlannerROS& p, double x) { p.robot_pose_.x() = x; }
  static void cacheTime(TebLocalPlannerROS& p, double seconds)
  { p.cfg_->obstacles.vehicle_scan_cache_time_s = seconds; }
  static void resolution(TebLocalPlannerROS& p, double resolution)
  { p.cfg_->obstacles.vehicle_scan_grid_resolution = resolution; }
  static void transform(TebLocalPlannerROS& p, double stamp, double x, bool is_static = false)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.child_frame_id = "sensor";
    tf.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9), RCL_ROS_TIME);
    tf.transform.translation.x = x;
    tf.transform.rotation.w = 1;
    ASSERT_TRUE(p.tf_->setTransform(tf, "unit_test", is_static));
  }
  static void converter(TebLocalPlannerROS& p, std::shared_ptr<costmap_converter::BaseCostmapToPolygons> converter)
  { p.costmap_converter_ = std::move(converter); }
  static void updateWithConverter(TebLocalPlannerROS& p)
  { p.prepareVehicleScanObstacles(); p.obstacles_.clear(); p.updateObstacleContainerWithCostmapConverter(); p.appendVehicleScanInflatedHullObstacles(); }
  static std::size_t vehicleHulls(TebLocalPlannerROS& p)
  {
    p.buildVehicleScanInflatedHullObstacles();
    p.obstacles_.clear(); p.appendVehicleScanInflatedHullObstacles();
    return std::count_if(p.obstacles_.begin(), p.obstacles_.end(),
      [](const ObstaclePtr& obstacle) { return obstacle->isVehicleObstacle(); });
  }
};
}

namespace
{
using namespace teb_local_planner;
using Access = TebSplitModuleTestAccess;

class ConverterWithPolygon : public costmap_converter::BaseCostmapToPolygons
{
public:
  void setCostmap2D(nav2_costmap_2d::Costmap2D*) override {}
  void updateCostmap2D() override {}
  void compute() override {}
  costmap_converter::ObstacleArrayConstPtr getObstacles() override
  {
    auto result = std::make_shared<costmap_converter_msgs::msg::ObstacleArrayMsg>();
    result->header.frame_id = "map";
    result->obstacles.emplace_back();
    for (const auto& p : std::vector<std::pair<float, float>>{{-2,-2},{2,-2},{2,2},{-2,2}}) {
      geometry_msgs::msg::Point32 point;
      point.x = p.first; point.y = p.second;
      result->obstacles.back().polygon.points.push_back(point);
    }
    return result;
  }
};

class VehicleScanGridTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override
  {
    clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    ASSERT_EQ(rcl_enable_ros_time_override(clock->get_clock_handle()), RCL_RET_OK);
    setTime(10.0);
    planner = std::make_unique<TebLocalPlannerROS>();
    Access::setup(*planner, clock);
  }
  void setTime(double time)
  { ASSERT_EQ(rcl_set_ros_time_override(clock->get_clock_handle(), static_cast<int64_t>(time * 1e9)), RCL_RET_OK); }
  void update(double time) { setTime(time); Access::update(*planner); }
  sensor_msgs::msg::PointCloud2::SharedPtr cloud(
    std::initializer_list<std::pair<float, float>> points, double stamp = 10.0, std::string frame = "map")
  {
    auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
    msg->header.frame_id = frame;
    msg->header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9), RCL_ROS_TIME);
    sensor_msgs::PointCloud2Modifier modifier(*msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(*msg, "x"), y(*msg, "y"), z(*msg, "z");
    for (const auto& point : points) { *x = point.first; *y = point.second; *z = 0.2f; ++x; ++y; ++z; }
    return msg;
  }
  rclcpp::Clock::SharedPtr clock;
  std::unique_ptr<TebLocalPlannerROS> planner;
};

TEST_F(VehicleScanGridTest, HistoryExpiresByTimeNotPlanningCycles)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}));
  update(10.0);
  for (int i = 0; i < 100; ++i) update(10.1);
  EXPECT_TRUE(Access::occupied(*planner, 0.1, 0.1));
  update(10.499);
  EXPECT_TRUE(Access::occupied(*planner, 0.1, 0.1));
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
  EXPECT_EQ(Access::vehicleHulls(*planner), 0u);
  update(11.0);
  EXPECT_EQ(Access::count(*planner), 0u);  // Cached message never renews the grid.
}

TEST_F(VehicleScanGridTest, NewFramesRefreshOnlyTheirOwnCells)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}, {1.1f, 0.1f}}));
  update(10.0);
  setTime(10.3);
  Access::receive(*planner, cloud({{1.1f, 0.1f}}, 10.3));
  update(10.3);
  update(10.51);
  EXPECT_FALSE(Access::occupied(*planner, 0.1, 0.1));
  EXPECT_TRUE(Access::occupied(*planner, 1.1, 0.1));
  update(10.81);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, EmptyFrameKeepsHistoryUntilTimeout)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}));
  update(10.0);
  setTime(10.2);
  Access::receive(*planner, cloud({}, 10.2));
  update(10.2);
  EXPECT_EQ(Access::count(*planner), 1u);
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, DelayedRepeatedAndFutureStampedMessagesCannotRenewCells)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}));
  update(10.0);
  setTime(10.3);
  Access::receive(*planner, cloud({{0.1f, 0.1f}}, 10.0));
  update(10.3);
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
  Access::receive(*planner, cloud({{0.1f, 0.1f}}, 10.0));
  update(10.6);
  EXPECT_EQ(Access::count(*planner), 0u);
  Access::receive(*planner, cloud({{0.1f, 0.1f}}, 50.0));
  update(10.6);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, UnstampedFrameUsesReceptionTime)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}, 0.0));
  update(10.1);
  EXPECT_EQ(Access::count(*planner), 1u);
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, RollingWindowPreservesWorldPositionAndObservationTime)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}));
  update(10.0);
  Access::move(*planner, 1.0);
  update(10.2);
  EXPECT_TRUE(Access::occupied(*planner, 0.1, 0.1));
  EXPECT_FALSE(Access::occupied(*planner, 1.1, 0.1));
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, TransformUsesMeasurementTimeAndIsNotRepeated)
{
  Access::transform(*planner, 10.0, 1.0);
  Access::transform(*planner, 10.4, 3.0);
  Access::receive(*planner, cloud({{0.1f, 0.1f}}, 10.0, "sensor"));
  update(10.1);
  EXPECT_TRUE(Access::occupied(*planner, 1.1, 0.1));
  EXPECT_FALSE(Access::occupied(*planner, 3.1, 0.1));
  update(10.4);
  EXPECT_TRUE(Access::occupied(*planner, 1.1, 0.1));
  EXPECT_FALSE(Access::occupied(*planner, 3.1, 0.1));
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, TransformRetryDoesNotExtendLifetime)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}, 10.0, "sensor"));
  update(10.1);
  EXPECT_EQ(Access::count(*planner), 0u);
  Access::transform(*planner, 0.0, 2.0, true);
  update(10.3);
  EXPECT_TRUE(Access::occupied(*planner, 2.1, 0.1));
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, ClockRewindClearsOldTimeline)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}));
  update(10.0);
  update(5.0);
  EXPECT_EQ(Access::count(*planner), 0u);
  Access::receive(*planner, cloud({{1.1f, 0.1f}}, 5.0));
  update(5.0);
  EXPECT_TRUE(Access::occupied(*planner, 1.1, 0.1));
  update(5.5);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, ChangedCacheTimeAndResolutionTakeEffect)
{
  Access::receive(*planner, cloud({{0.1f, 0.1f}}));
  update(10.0);
  Access::cacheTime(*planner, 0.1);
  update(10.2);
  EXPECT_EQ(Access::count(*planner), 0u);
  setTime(10.3);
  Access::receive(*planner, cloud({{0.1f, 0.1f}}, 10.3));
  update(10.3);
  Access::resolution(*planner, 0.4);
  update(10.31);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, ConverterPolygonNeverFillsOrRefreshesVehicleGrid)
{
  Access::converter(*planner, std::make_shared<ConverterWithPolygon>());
  Access::receive(*planner, cloud({{-1.1f,-1.1f},{-0.7f,-1.1f},{-0.3f,-1.1f},
    {0.1f,-1.1f},{0.5f,-1.1f},{0.9f,-1.1f},{1.3f,-1.1f},
    {-1.1f,1.1f},{-0.7f,1.1f},{-0.3f,1.1f},{0.1f,1.1f},{0.5f,1.1f},{0.9f,1.1f},{1.3f,1.1f}}));
  Access::updateWithConverter(*planner);
  EXPECT_EQ(Access::count(*planner), 14u);
  EXPECT_FALSE(Access::occupied(*planner, 0.1, 0.1));
  setTime(10.6);
  Access::updateWithConverter(*planner);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, InvalidCoordinatesAndMissingFieldsAreIgnored)
{
  Access::receive(*planner, cloud({{std::numeric_limits<float>::quiet_NaN(),0},
    {std::numeric_limits<float>::infinity(),0},{0.1f,0.1f}}));
  update(10.0);
  EXPECT_EQ(Access::count(*planner), 1u);
  auto invalid = cloud({{1.1f,0.1f}},10.2);
  invalid->fields.front().name = "missing_x";
  setTime(10.2);
  Access::receive(*planner, invalid);
  update(10.2);
  EXPECT_EQ(Access::count(*planner), 1u);
  update(10.5);
  EXPECT_EQ(Access::count(*planner), 0u);
}

TEST_F(VehicleScanGridTest, CacheParameterLoadsAndRejectsInvalidDynamicValues)
{
  auto node = std::make_shared<nav2_util::LifecycleNode>("vehicle_cache_params_test", "");
  TebConfig cfg;
  cfg.declareParameters(node, "FollowPath");
  EXPECT_TRUE(node->has_parameter("FollowPath.vehicle_scan_cache_time_s"));
  EXPECT_FALSE(node->has_parameter("FollowPath.vehicle_scan_max_stale_cycles"));
  EXPECT_FALSE(node->has_parameter("FollowPath.vehicle_scan_polygon_fill_threshold"));
  node->set_parameter(rclcpp::Parameter("FollowPath.vehicle_scan_cache_time_s", 0.8));
  cfg.loadRosParamFromNodeHandle(node, "FollowPath");
  EXPECT_DOUBLE_EQ(cfg.obstacles.vehicle_scan_cache_time_s, 0.8);
  for (const double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
    EXPECT_FALSE(cfg.dynamicParametersCallback({rclcpp::Parameter("FollowPath.vehicle_scan_cache_time_s", invalid)}).successful);
    EXPECT_DOUBLE_EQ(cfg.obstacles.vehicle_scan_cache_time_s, 0.8);
  }
  EXPECT_TRUE(cfg.dynamicParametersCallback({rclcpp::Parameter("FollowPath.vehicle_scan_cache_time_s", 0.3)}).successful);
  EXPECT_DOUBLE_EQ(cfg.obstacles.vehicle_scan_cache_time_s, 0.3);
  node->set_parameter(rclcpp::Parameter("FollowPath.vehicle_scan_cache_time_s", 0.0));
  EXPECT_THROW(cfg.loadRosParamFromNodeHandle(node, "FollowPath"), std::invalid_argument);
}
}
