#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include "teb_local_planner/optimal_planner.h"
#include "teb_local_planner/g2o_types/edge_obstacle.h"

using namespace teb_local_planner;

namespace
{
Point2dContainer rectangle(double xmin, double ymin, double xmax, double ymax)
{
  return {{xmin, ymin}, {xmax, ymin}, {xmax, ymax}, {xmin, ymax}};
}

ObstaclePtr vehicle(const Point2dContainer& vertices)
{
  auto obstacle = std::make_shared<PolygonObstacle>(vertices);
  obstacle->setVehicleObstacle();
  return obstacle;
}

RobotFootprintModelPtr robot()
{
  return std::make_shared<PolygonRobotFootprint>(rectangle(-0.68, -0.65, 1.15, 0.65));
}

class VehiclePlanner : public TebOptimalPlanner
{
public:
  using TebOptimalPlanner::buildGraph;
  using TebOptimalPlanner::clearGraph;
  using TebOptimalPlanner::updateVehicleObstacleDiagnostics;
};

class VehicleObstacleTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  void SetUp() override
  {
    node = std::make_shared<nav2_util::LifecycleNode>("vehicle_obstacle_unit_test", "");
    cfg.robot_model = robot();
    cfg.obstacles.min_obstacle_dist = 0.1;
    cfg.obstacles.inflation_dist = 0.4;
    cfg.obstacles.vehicle_obstacle_debug_log_interval = 0.0;
    cfg.optim.penalty_epsilon = 0.05;
    cfg.optim.weight_obstacle = 1000.0;
    cfg.optim.weight_inflation = 0.1;
    cfg.optim.obstacle_cost_exponent = 1.0;
    cfg.trajectory.feasibility_check_obstacle_contours = false;
    cfg.trajectory.feasibility_check_dynamic_prediction = false;
    cfg.trajectory.feas_contour_margin = 0.0;
    planner.initialize(node, cfg, &obstacles);
  }
  void trajectory(std::initializer_list<PoseSE2> poses)
  {
    planner.clearPlanner();
    std::size_t i = 0;
    for (const auto& pose : poses)
    {
      planner.teb().addPose(pose, i == 0 || i + 1 == poses.size());
      if (i++) planner.teb().addTimeDiff(0.3);
    }
  }
  nav2_util::LifecycleNode::SharedPtr node;
  TebConfig cfg;
  ObstContainer obstacles;
  VehiclePlanner planner;
};
}

TEST(VehicleGeometry, ClearanceContainmentAndEscapeDepth)
{
  auto obstacle = vehicle(rectangle(1.6, -1.4, 4.6, 1.6));
  auto model = robot();
  EXPECT_NEAR(model->calculateDistance(PoseSE2(3.0, 0.0, 0.0), obstacle.get()), -2.05, 1e-9);
  EXPECT_NEAR(model->calculateDistance(PoseSE2(4.5, 0.0, 0.0), obstacle.get()), -0.78, 1e-9);
  EXPECT_NEAR(model->calculateDistance(PoseSE2(6.0, 0.0, 0.0), obstacle.get()), 0.72, 1e-9);
  EXPECT_NEAR(obstacle->getMinimumDistance(Eigen::Vector2d(3.0, 0.0)), -1.4, 1e-9);
  EXPECT_NEAR(obstacle->getMinimumDistance(rectangle(0, -3, 6, 3)), -4.4, 1e-9);
}

TEST(VehicleGeometry, OrientationAndDiagonalClearance)
{
  auto a = rectangle(-1, -1, 1, 1);
  auto b = rectangle(2, 2, 3, 3);
  EXPECT_NEAR(signed_distance_convex_polygons_2d(a, b), std::sqrt(2.0), 1e-9);
  b = rectangle(0.5, -0.5, 2, 0.5);
  const double expected = signed_distance_convex_polygons_2d(a, b);
  std::reverse(b.begin(), b.end());
  EXPECT_NEAR(signed_distance_convex_polygons_2d(a, b), expected, 1e-9);
  for (auto* points : {&a, &b})
    for (auto& v : *points) v = Eigen::Rotation2Dd(0.43) * v + Eigen::Vector2d(5, -7);
  EXPECT_NEAR(signed_distance_convex_polygons_2d(a, b), expected, 1e-9);
}

TEST(VehicleGeometry, PointSegmentAndPrediction)
{
  auto obstacle = vehicle(rectangle(-1, -1, 1, 1));
  EXPECT_NEAR(obstacle->getMinimumDistance(Eigen::Vector2d(0.2, 0)), -0.8, 1e-9);
  EXPECT_NEAR(obstacle->getMinimumDistance(Eigen::Vector2d(-2, 0), Eigen::Vector2d(2, 0)), -1.0, 1e-9);
  obstacle->setCentroidVelocity(Eigen::Vector2d(2, 0));
  const Point2dContainer point{{2.2, 0}};
  EXPECT_NEAR(obstacle->getMinimumSpatioTemporalDistance(point, 1.0), -0.8, 1e-9);
}

TEST(VehicleGeometry, SmallVehicleCircleInsideFootprint)
{
  CircularObstacle obstacle(0.5, 0.0, 0.1);
  obstacle.setVehicleObstacle();
  PolygonRobotFootprint model(rectangle(-2, -2, 2, 2));
  EXPECT_NEAR(model.calculateDistance(PoseSE2(0, 0, 0), &obstacle), -1.6, 1e-9);
}

TEST(VehicleGeometry, OrdinaryPolygonKeepsExistingDistance)
{
  PolygonObstacle obstacle(rectangle(1.6, -1.4, 4.6, 1.6));
  EXPECT_FALSE(obstacle.isVehicleObstacle());
  EXPECT_NEAR(robot()->calculateDistance(PoseSE2(3, 0, 0), &obstacle), 0.45, 1e-9);
}

TEST_F(VehicleObstacleTest, ResidualAndActualG2oJacobianRespondToPenetration)
{
  auto obstacle = vehicle(rectangle(1.6, -1.4, 4.6, 1.6));
  VertexPose vertex;
  EdgeInflatedObstacle edge;
  edge.setVertex(0, &vertex);
  edge.setParameters(cfg, cfg.robot_model.get(), obstacle.get());
  g2o::JacobianWorkspace workspace;
  workspace.updateSize(&edge);
  ASSERT_TRUE(workspace.allocate());
  for (const auto& pose : {PoseSE2(3, 0, 0), PoseSE2(4.5, 0, 0)})
  {
    vertex.setEstimate(pose);
    EXPECT_GT(edge.getError()[0], 0.15);
    edge.linearizeOplus(workspace);
    EXPECT_GT(edge.jacobianOplusXn<0>().norm(), 0.5);
  }
  vertex.setEstimate(PoseSE2(4.5, 0, 0));
  const double penetrating_error = edge.getError()[0];
  vertex.setEstimate(PoseSE2(4.6, 0, 0));
  EXPECT_LT(edge.getError()[0], penetrating_error);
}

TEST_F(VehicleObstacleTest, VehicleEdgesAndDiagnosticsInBothAssociationModes)
{
  obstacles.push_back(vehicle(rectangle(1.6, -1.4, 4.6, 1.6)));
  obstacles.push_back(vehicle(rectangle(2.0, -1.3, 4.5, 1.5)));
  for (const bool legacy : {false, true})
  {
    cfg.obstacles.legacy_obstacle_association = legacy;
    trajectory({PoseSE2(2.8, 0, 0), PoseSE2(3, 0, 0), PoseSE2(3.1, 0, 0), PoseSE2(3.3, 0, 0)});
    ASSERT_TRUE(planner.buildGraph());
    ASSERT_TRUE(planner.optimizer()->initializeOptimization());
    planner.updateVehicleObstacleDiagnostics();
    const auto& dbg = planner.vehicleObstacleDiagnostics();
    EXPECT_EQ(dbg.contours, 2u);
    EXPECT_EQ(dbg.edges, 4u);
    EXPECT_EQ(dbg.nonzero_edges, 4u);
    EXPECT_LT(dbg.min_edge_distance, -1.0);
    EXPECT_GT(dbg.max_penetration, 1.0);
    EXPECT_GT(dbg.obstacle_cost, 1000.0);
    planner.clearGraph();
  }
}

TEST_F(VehicleObstacleTest, ZeroMinimumDistanceStillAssociatesPenetration)
{
  cfg.obstacles.min_obstacle_dist = 0.0;
  cfg.obstacles.inflation_dist = 0.0;
  obstacles.push_back(vehicle(rectangle(1.6, -1.4, 4.6, 1.6)));
  trajectory({PoseSE2(2.8, 0, 0), PoseSE2(3, 0, 0), PoseSE2(3.3, 0, 0)});
  ASSERT_TRUE(planner.buildGraph());
  ASSERT_TRUE(planner.optimizer()->initializeOptimization());
  planner.updateVehicleObstacleDiagnostics();
  EXPECT_EQ(planner.vehicleObstacleDiagnostics().edges, 1u);
  EXPECT_GT(planner.vehicleObstacleDiagnostics().max_obstacle_error, 1.0);
}

TEST_F(VehicleObstacleTest, HardVetoDespiteDisabledGenericFlagsAndZeroWeight)
{
  cfg.optim.weight_obstacle = 0.0;
  obstacles.push_back(vehicle(rectangle(1.6, -1.4, 4.6, 1.6)));
  trajectory({PoseSE2(6, 0, 0), PoseSE2(3, 0, 0)});
  EXPECT_FALSE(planner.isTrajectoryContourFeasible());
  EXPECT_FALSE(planner.vehicleObstacleDiagnostics().feasible);
  EXPECT_GT(planner.vehicleObstacleDiagnostics().max_penetration, 1.0);
}

TEST_F(VehicleObstacleTest, ForceInclusionStillAppliesWhenCutoffIsZero)
{
  cfg.obstacles.min_obstacle_dist = 1.0;
  cfg.obstacles.inflation_dist = 0.0;
  cfg.obstacles.obstacle_association_cutoff_factor = 0.0;
  cfg.obstacles.obstacle_association_force_inclusion_factor = 1.5;
  obstacles.push_back(vehicle(rectangle(1.6, -1.4, 4.6, 1.6)));
  trajectory({PoseSE2(5.6, 0, 0), PoseSE2(5.7, 0, 0), PoseSE2(5.8, 0, 0)});
  ASSERT_TRUE(planner.buildGraph());
  ASSERT_TRUE(planner.optimizer()->initializeOptimization());
  planner.updateVehicleObstacleDiagnostics();
  EXPECT_EQ(planner.vehicleObstacleDiagnostics().edges, 1u);
  EXPECT_GT(planner.vehicleObstacleDiagnostics().max_obstacle_error, 0.0);
}

TEST_F(VehicleObstacleTest, InterpolationRejectsThinVehicleBetweenSafeEndpoints)
{
  cfg.robot_model = std::make_shared<PointRobotFootprint>();
  obstacles.push_back(vehicle(rectangle(0.1230, -0.1, 0.1231, 0.1)));
  trajectory({PoseSE2(-1, 0, 0), PoseSE2(1, 0, 0)});
  EXPECT_FALSE(planner.isTrajectoryContourFeasible());
  EXPECT_GT(planner.vehicleObstacleDiagnostics().check_samples, 2u);
}

TEST_F(VehicleObstacleTest, RotationSweepRejectsCollisionBetweenSafeEndpoints)
{
  cfg.robot_model = std::make_shared<PolygonRobotFootprint>(rectangle(-2, -0.05, 2, 0.05));
  obstacles.push_back(vehicle(rectangle(1.7, -0.1, 1.8, 0.1)));
  trajectory({PoseSE2(0, 0, -0.8), PoseSE2(0, 0, 0.8)});
  EXPECT_FALSE(planner.isTrajectoryContourFeasible());
  EXPECT_GT(planner.vehicleObstacleDiagnostics().check_samples, 2u);
}

TEST_F(VehicleObstacleTest, ShortYawInterpolationAndClearPathPass)
{
  cfg.robot_model = std::make_shared<LineRobotFootprint>(Eigen::Vector2d(0, 0), Eigen::Vector2d(2, 0));
  obstacles.push_back(vehicle(rectangle(1.7, -0.1, 1.8, 0.1)));
  trajectory({PoseSE2(0, 0, 3.13), PoseSE2(0, 0, -3.13)});
  EXPECT_TRUE(planner.isTrajectoryContourFeasible());
  trajectory({PoseSE2(-2, 3, 0), PoseSE2(3, 3, 0)});
  EXPECT_TRUE(planner.isTrajectoryContourFeasible());
}

TEST_F(VehicleObstacleTest, ContactAndMarginAreRejected)
{
  cfg.robot_model = std::make_shared<PointRobotFootprint>();
  obstacles.push_back(vehicle(rectangle(-1, -1, 1, 1)));
  trajectory({PoseSE2(1, 0, 0)});
  EXPECT_FALSE(planner.isTrajectoryContourFeasible());
  cfg.trajectory.feas_contour_margin = 0.05;
  trajectory({PoseSE2(1.02, 0, 0)});
  EXPECT_FALSE(planner.isTrajectoryContourFeasible());
  trajectory({PoseSE2(1.1, 0, 0)});
  EXPECT_TRUE(planner.isTrajectoryContourFeasible());
}

TEST_F(VehicleObstacleTest, OrdinaryContoursAndWallGuidesAreNotVehicleVetoes)
{
  obstacles.push_back(std::make_shared<PolygonObstacle>(rectangle(-2, -2, 2, 2)));
  auto guide = vehicle(rectangle(-2, -2, 2, 2));
  guide->setWallGuide(true);
  obstacles.push_back(guide);
  trajectory({PoseSE2(0, 0, 0), PoseSE2(1, 0, 0)});
  EXPECT_TRUE(planner.isTrajectoryContourFeasible());
  EXPECT_EQ(planner.vehicleObstacleDiagnostics().contours, 0u);
}
