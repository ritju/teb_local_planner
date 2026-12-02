#include <gtest/gtest.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav2_costmap_2d/footprint.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "teb_local_planner/teb_local_planner_ros.h"

namespace teb_local_planner
{
struct TebSplitModuleTestAccess
{
  static void setup(TebLocalPlannerROS& p, nav2_costmap_2d::Costmap2D& map)
  {
    p.clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    p.tf_ = std::make_shared<tf2_ros::Buffer>(p.clock_);
    p.costmap_ = &map;
    p.cfg_->map_frame = "map";
    p.cfg_->obstacles.enable_vehicle_scan_grid = true;
    p.cfg_->obstacles.vehicle_scan_grid_width = 10;
    p.cfg_->obstacles.vehicle_scan_grid_height = 10;
    p.cfg_->obstacles.vehicle_goal_search_debug_log_interval = 0;
    p.cfg_->obstacles.publish_vehicle_hull_debug = false;
    p.cfg_->obstacles.publish_vehicle_scan_grid = false;
    p.cfg_->obstacles.min_obstacle_dist = 0.1;
    p.cfg_->trajectory.feas_contour_margin = 0.05;
    p.cfg_->trajectory.global_plan_overwrite_orientation = false;
    p.cfg_->trajectory.transform_global_plan_costmap_span_scale = 2;
    p.cfg_->trajectory.theta_threshold = 120;
    p.cfg_->trajectory.enable_occupied_goal_stop = false;
    p.cfg_->trajectory.transformed_plan_collision_pose_to_end_distance = 0;
    p.cfg_->trajectory.transformed_plan_collision_pose_safe_distance_front = 0;
    p.cfg_->trajectory.transformed_plan_collision_pose_safe_distance_back = 0;
    p.cfg_->trajectory.transformed_plan_row_terminal_arrive_distance = 0;
    nav2_costmap_2d::makeFootprintFromString("[[0.2,0.2],[0.2,-0.2],[-0.2,-0.2],[-0.2,0.2]]", p.footprint_spec_);
    p.cfg_->robot_model = std::make_shared<PolygonRobotFootprint>(Point2dContainer{
      {0.2,0.2},{0.2,-0.2},{-0.2,-0.2},{-0.2,0.2}});
  }
  static TebConfig& cfg(TebLocalPlannerROS& p) { return *p.cfg_; }
  static void obstacle(TebLocalPlannerROS& p, double xmin, double xmax, double ymin=-1, double ymax=1)
  {
    auto hull = std::make_shared<PolygonObstacle>(Point2dContainer{{xmin,ymin},{xmax,ymin},{xmax,ymax},{xmin,ymax}});
    hull->setVehicleObstacle(); p.vehicle_scan_obstacles_.push_back(hull);
  }
  static void clearVehicles(TebLocalPlannerROS& p) { p.vehicle_scan_obstacles_.clear(); }
  static bool window(TebLocalPlannerROS& p, const std::vector<geometry_msgs::msg::PoseStamped>& plan,
    double horizon, std::vector<geometry_msgs::msg::PoseStamped>& out, int& idx, int& from, int& to)
  { return p.transformGlobalPlan(plan, plan.front(), *p.costmap_, "map", horizon, out, &idx, nullptr, &from, &to); }
  static double limit(const TebLocalPlannerROS& p) { return p.vehicle_goal_search_debug_.search_limit; }
  static std::string reason(const TebLocalPlannerROS& p) { return p.vehicle_goal_search_debug_.reason; }
  static int limitIndex(const TebLocalPlannerROS& p) { return p.vehicle_goal_search_debug_.limit_idx; }
  static bool active(const TebLocalPlannerROS& p) { return p.occupied_goal_active_; }
  static bool hold(const TebLocalPlannerROS& p) { return p.occupied_goal_no_standoff_; }
  static bool vehicleFree(const TebLocalPlannerROS& p, const geometry_msgs::msg::PoseStamped& pose)
  { return p.vehicleGoalPoseFree(pose); }
  static auto markers(const TebLocalPlannerROS& p) -> visualization_msgs::msg::MarkerArray
  { return p.buildVehicleGoalSearchMarkers(); }
  static void actualGrid(TebLocalPlannerROS& p, int nx, int ny, double res)
  { p.vehicle_scan_grid_ready_=true; p.vehicle_scan_nx_=nx; p.vehicle_scan_ny_=ny; p.vehicle_scan_cached_resolution_=res; }
  static bool rejectedBoth(const TebLocalPlannerROS& p)
  { return !p.vehicle_goal_search_debug_.costmap_rejected.empty() && !p.vehicle_goal_search_debug_.vehicle_rejected.empty(); }
  static void receiveAndPrepare(TebLocalPlannerROS& p, sensor_msgs::msg::PointCloud2::SharedPtr cloud)
  { cloud->header.stamp=p.clock_->now(); p.vehicleScanCloudCallback(cloud); p.prepareVehicleScanObstacles(); }
  static bool snapshotShared(TebLocalPlannerROS& p)
  {
    p.obstacles_.clear(); p.appendVehicleScanInflatedHullObstacles();
    return !p.obstacles_.empty() && p.obstacles_.front() == p.vehicle_scan_obstacles_.front();
  }
};
}

namespace
{
using namespace teb_local_planner;
using Access=TebSplitModuleTestAccess;
geometry_msgs::msg::PoseStamped pose(double x, double y=0, double yaw=0)
{
  geometry_msgs::msg::PoseStamped p; p.header.frame_id="map";
  p.pose.position.x=x; p.pose.position.y=y;
  tf2::Quaternion q; q.setRPY(0,0,yaw); p.pose.orientation=tf2::toMsg(q); return p;
}
std::vector<geometry_msgs::msg::PoseStamped> straight(double length=18)
{
  std::vector<geometry_msgs::msg::PoseStamped> plan;
  for(int i=0;i<=std::lround(length*10);++i) plan.push_back(pose(i*0.1));
  return plan;
}
class VehicleGoalSearchTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0,nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override
  {
    map=std::make_unique<nav2_costmap_2d::Costmap2D>(100,100,0.1,-5,-5,0);
    p=std::make_unique<TebLocalPlannerROS>(); Access::setup(*p,*map);
  }
  bool run(const std::vector<geometry_msgs::msg::PoseStamped>& plan=straight(),double horizon=5)
  { return Access::window(*p,plan,horizon,out,idx,from,to); }
  std::unique_ptr<nav2_costmap_2d::Costmap2D> map;
  std::unique_ptr<TebLocalPlannerROS> p;
  std::vector<geometry_msgs::msg::PoseStamped> out;
  int idx=-1,from=-1,to=-1;
};

TEST_F(VehicleGoalSearchTest, VehicleBeyondLocalMapMovesFixedGoalOutsideHull)
{
  Access::obstacle(*p,4,7);
  ASSERT_TRUE(run());
  EXPECT_NEAR(out.back().pose.position.x,7.3,1e-6);
  EXPECT_TRUE(Access::vehicleFree(*p,out.back()));
  EXPECT_EQ(Access::reason(*p),"advanced");
  EXPECT_EQ(from,-1); EXPECT_EQ(to,-1);
}

TEST_F(VehicleGoalSearchTest, FirstSafeGapWinsBeforeMoreDistantVehicle)
{
  Access::obstacle(*p,4,7); Access::obstacle(*p,9,9.5);
  Access::cfg(*p).trajectory.transformed_plan_collision_pose_to_end_distance=1.0;
  ASSERT_TRUE(run());
  EXPECT_NEAR(out.back().pose.position.x,7.3,1e-6);
}

TEST_F(VehicleGoalSearchTest, ClearOriginalGoalKeepsNormalLookahead)
{
  Access::obstacle(*p,9,9.5);
  ASSERT_TRUE(run());
  EXPECT_NEAR(out.back().pose.position.x,5,1e-6);
  EXPECT_DOUBLE_EQ(Access::limit(*p),10);
  EXPECT_EQ(Access::reason(*p),"unchanged");
}

TEST_F(VehicleGoalSearchTest, PositiveMarginExtendsBudgetAndNegativeMarginRetreats)
{
  Access::obstacle(*p,4,12);
  Access::cfg(*p).trajectory.transform_global_plan_search_margin_m=4;
  ASSERT_TRUE(run());
  EXPECT_DOUBLE_EQ(Access::limit(*p),14);
  EXPECT_NEAR(out.back().pose.position.x,12.3,1e-6);
  Access::cfg(*p).trajectory.transform_global_plan_search_margin_m=-4;
  ASSERT_TRUE(run());
  EXPECT_DOUBLE_EQ(Access::limit(*p),6);
  EXPECT_LT(out.back().pose.position.x,4);
  EXPECT_EQ(Access::reason(*p),"retreated");
  Access::cfg(*p).trajectory.transform_global_plan_search_margin_m=-100;
  ASSERT_TRUE(run());
  EXPECT_DOUBLE_EQ(Access::limit(*p),5);
}

TEST_F(VehicleGoalSearchTest, ActualBothGridSizesDetermineLimit)
{
  Access::cfg(*p).obstacles.vehicle_scan_grid_width=40;
  Access::cfg(*p).obstacles.vehicle_scan_grid_height=40;
  Access::actualGrid(*p,80,120,0.1);
  Access::cfg(*p).trajectory.transform_global_plan_search_margin_m=1;
  ASSERT_TRUE(run()); EXPECT_DOUBLE_EQ(Access::limit(*p),13);
}

TEST_F(VehicleGoalSearchTest, DisabledVehicleFeatureKeepsLegacySpan)
{
  Access::cfg(*p).obstacles.enable_vehicle_scan_grid=false;
  Access::cfg(*p).trajectory.transform_global_plan_search_margin_m=100;
  ASSERT_TRUE(run()); EXPECT_DOUBLE_EQ(Access::limit(*p),20);
  EXPECT_NEAR(out.back().pose.position.x,5,1e-6);
}

TEST_F(VehicleGoalSearchTest, FullFootprintAndInflatedContourAreCheckedNotGridCell)
{
  Access::obstacle(*p,4,7);
  EXPECT_FALSE(Access::vehicleFree(*p,pose(7.1)));
  EXPECT_FALSE(Access::vehicleFree(*p,pose(7.2)));
  EXPECT_TRUE(Access::vehicleFree(*p,pose(7.3)));
}

TEST_F(VehicleGoalSearchTest, CornerStopsForwardSearch)
{
  auto plan=straight(6);
  for(int i=1;i<=80;++i) plan.push_back(pose(6,i*0.1,M_PI_2));
  Access::obstacle(*p,4,7);
  ASSERT_TRUE(run(plan));
  EXPECT_EQ(Access::limitIndex(*p),60);
  EXPECT_LT(out.back().pose.position.x,4);
  EXPECT_NEAR(out.back().pose.position.y,0,1e-6);
}

TEST_F(VehicleGoalSearchTest, NoSafePointFailsWithoutDeletingCoverageRow)
{
  auto plan=straight(); Access::obstacle(*p,-2,30,-2,2);
  EXPECT_FALSE(run(plan));
  EXPECT_EQ(from,-1); EXPECT_EQ(to,-1);
  EXPECT_EQ(plan.size(),181u);
  EXPECT_EQ(Access::reason(*p),"no_safe_terminal");
}

TEST_F(VehicleGoalSearchTest, BothObstacleSourcesRejectCandidates)
{
  unsigned int x,y; ASSERT_TRUE(map->worldToMap(4,0,x,y)); map->setCost(x,y,254);
  Access::obstacle(*p,4.1,5);
  ASSERT_TRUE(run(straight(),4));
  EXPECT_GT(out.back().pose.position.x,5.2);
  EXPECT_TRUE(Access::rejectedBoth(*p));
}

TEST_F(VehicleGoalSearchTest, GlobalGoalOutsideMapUsesVehicleHoldAndCanRelease)
{
  Access::cfg(*p).trajectory.enable_occupied_goal_stop=true;
  Access::cfg(*p).trajectory.enable_occupied_goal_standoff_search=false;
  Access::cfg(*p).trajectory.occupied_goal_clear_duration=0;
  Access::obstacle(*p,7,9);
  ASSERT_TRUE(run(straight(8),10));
  EXPECT_TRUE(Access::active(*p)); EXPECT_TRUE(Access::hold(*p));
  EXPECT_EQ(Access::reason(*p),"global_goal_hold");
  Access::clearVehicles(*p);
  ASSERT_TRUE(run(straight(8),10));
  EXPECT_FALSE(Access::active(*p)); EXPECT_NEAR(out.back().pose.position.x,8,1e-6);
}

TEST_F(VehicleGoalSearchTest, GlobalStandoffCannotBeInsideVehicle)
{
  Access::cfg(*p).trajectory.enable_occupied_goal_stop=true;
  Access::cfg(*p).trajectory.enable_occupied_goal_standoff_search=true;
  Access::obstacle(*p,3,5);
  ASSERT_TRUE(run(straight(4),5));
  EXPECT_TRUE(Access::active(*p)); EXPECT_FALSE(Access::hold(*p));
  EXPECT_TRUE(Access::vehicleFree(*p,out.back()));
  EXPECT_LT(out.back().pose.position.x,3);
}

TEST_F(VehicleGoalSearchTest, UsesFinalEstimatedGoalYaw)
{
  Access::cfg(*p).trajectory.global_plan_overwrite_orientation=true;
  Access::cfg(*p).robot_model=std::make_shared<PolygonRobotFootprint>(Point2dContainer{
    {1.0,0.1},{1.0,-0.1},{-1.0,-0.1},{-1.0,0.1}});
  auto plan=straight(); for(auto& q:plan) q.pose.orientation=pose(0,0,M_PI_2).pose.orientation;
  Access::obstacle(*p,4,7);
  ASSERT_TRUE(run(plan));
  EXPECT_GT(out.back().pose.position.x,8.0);
  EXPECT_NEAR(tf2::getYaw(out.back().pose.orientation),0,1e-6);
  EXPECT_NEAR(tf2::getYaw(out.at(1).pose.orientation),M_PI_2,1e-6);
  EXPECT_TRUE(Access::vehicleFree(*p,out.back()));
}

TEST_F(VehicleGoalSearchTest, MarkersDescribeOriginalSelectionAndRejectsAndClearWhenDisabled)
{
  Access::obstacle(*p,4,7); ASSERT_TRUE(run());
  auto markers=Access::markers(*p);
  EXPECT_EQ(markers.markers.front().action,visualization_msgs::msg::Marker::DELETEALL);
  bool original=false,selected=false,rejected=false,path=false,text=false;
  for(const auto& m:markers.markers) {
    if(m.ns=="original_goal") { original=true; EXPECT_NEAR(m.pose.position.x,5,1e-6); }
    if(m.ns=="selected_goal") { selected=true; EXPECT_NEAR(m.pose.position.x,7.3,1e-6); }
    if(m.ns=="vehicle_rejected") rejected=!m.points.empty();
    if(m.ns=="search_range") path=m.points.size()>2;
    if(m.ns=="decision") text=m.text.find("advanced")!=std::string::npos;
  }
  EXPECT_TRUE(original&&selected&&rejected&&path&&text);
  Access::cfg(*p).obstacles.publish_vehicle_goal_search_debug=false;
  EXPECT_EQ(Access::markers(*p).markers.size(),1u);
}

TEST_F(VehicleGoalSearchTest, FailureMarkerDoesNotClaimSafeSelection)
{
  Access::obstacle(*p,-2,30,-2,2); EXPECT_FALSE(run());
  for(const auto& m:Access::markers(*p).markers) EXPECT_NE(m.ns,"selected_goal");
}

TEST_F(VehicleGoalSearchTest, SparsePlanCannotExtendPastSearchLimit)
{
  auto plan=straight(8);
  plan.push_back(pose(11)); plan.push_back(pose(18));
  Access::obstacle(*p,4,10);
  ASSERT_TRUE(run(plan));
  EXPECT_EQ(Access::limitIndex(*p),80);
  EXPECT_LT(out.back().pose.position.x,4);
  EXPECT_EQ(Access::reason(*p),"retreated");
}

TEST_F(VehicleGoalSearchTest, PreparedSnapshotIsSharedWithOptimizerObstacleContainer)
{
  auto cloud=std::make_shared<sensor_msgs::msg::PointCloud2>(); cloud->header.frame_id="map";
  sensor_msgs::PointCloud2Modifier mod(*cloud); mod.setPointCloud2FieldsByString(1,"xyz"); mod.resize(1);
  sensor_msgs::PointCloud2Iterator<float> x(*cloud,"x"),y(*cloud,"y"),z(*cloud,"z");
  *x=4.1f; *y=0.1f; *z=0.2f;
  Access::receiveAndPrepare(*p,cloud);
  EXPECT_TRUE(Access::snapshotShared(*p));
}

TEST_F(VehicleGoalSearchTest, NewParametersLoadAndUpdateWithValidation)
{
  auto node=std::make_shared<nav2_util::LifecycleNode>("goal_search_param_test","");
  TebConfig cfg; cfg.declareParameters(node,"FollowPath"); cfg.loadRosParamFromNodeHandle(node,"FollowPath");
  EXPECT_DOUBLE_EQ(cfg.trajectory.transform_global_plan_search_margin_m,0);
  EXPECT_TRUE(cfg.obstacles.publish_vehicle_goal_search_debug);
  EXPECT_DOUBLE_EQ(cfg.obstacles.vehicle_goal_search_debug_log_interval,1);
  EXPECT_TRUE(cfg.dynamicParametersCallback({rclcpp::Parameter("FollowPath.transform_global_plan_search_margin_m",-2.0),
    rclcpp::Parameter("FollowPath.publish_vehicle_goal_search_debug",false),
    rclcpp::Parameter("FollowPath.vehicle_goal_search_debug_log_interval",0.0)}).successful);
  EXPECT_DOUBLE_EQ(cfg.trajectory.transform_global_plan_search_margin_m,-2);
  EXPECT_FALSE(cfg.obstacles.publish_vehicle_goal_search_debug);
  EXPECT_FALSE(cfg.dynamicParametersCallback({rclcpp::Parameter("FollowPath.transform_global_plan_search_margin_m",
    std::numeric_limits<double>::infinity())}).successful);
  EXPECT_DOUBLE_EQ(cfg.trajectory.transform_global_plan_search_margin_m,-2);
}
}
