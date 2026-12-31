// Copyright 2026 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_common/RobotGeometry.hpp"
#include "easynav_sensors/types/PointPerception.hpp"

#include "easynav_diagnostic_recovery/evaluators/ObstacleTooCloseEvaluator.hpp"

class ObstacleTooCloseEvaluatorTestCase : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    easynav::TFInfo tf_info;
    tf_info.robot_frame = "base_link";
    easynav::RTTFBuffer::getInstance()->set_tf_info(tf_info);
  }

  static nav_msgs::msg::Odometry make_odom(double vx, double wz)
  {
    nav_msgs::msg::Odometry odom;
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.angular.z = wz;
    return odom;
  }

  // A point there, by default at a height that is an obstacle.
  static easynav::PointPerception make_obstacle_at(double x, double y, double z = 0.2)
  {
    easynav::PointPerception perception;
    perception.frame_id = "base_link";
    perception.stamp = rclcpp::Time(0);
    perception.valid = true;
    perception.data.points.resize(1);
    perception.data.points[0].x = x;
    perception.data.points[0].y = y;
    perception.data.points[0].z = z;
    return perception;
  }

  std::shared_ptr<easynav::ObstacleTooCloseEvaluator> make_ready_evaluator(
    const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node, const std::string & name)
  {
    auto eval = std::make_shared<easynav::ObstacleTooCloseEvaluator>();
    eval->initialize(node, name);
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    return eval;
  }
};

TEST_F(ObstacleTooCloseEvaluatorTestCase, OkWithoutRobotPose)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_no_pose_node");
  auto eval = make_ready_evaluator(node, "close1");

  easynav::NavState nav_state;
  eval->internal_update(nav_state);

  const auto & status =
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close1");
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(ObstacleTooCloseEvaluatorTestCase, OkWhileStillMovingEvenIfObstacleIsClose)
{
  // Compound condition: must not fire while the robot is still moving (e.g. the level-0 reflex
  // is still braking).
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_moving_node");
  auto eval = make_ready_evaluator(node, "close2");

  easynav::NavState nav_state;
  nav_state.set("robot_pose", make_odom(0.5, 0.0));  // still moving
  nav_state.set("obstacle_scan", make_obstacle_at(0.1, 0.0));  // very close

  eval->internal_update(nav_state);

  const auto & status =
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close2");
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(ObstacleTooCloseEvaluatorTestCase, OkWhenStoppedButNoObstacleNearby)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_stopped_far_node");
  auto eval = make_ready_evaluator(node, "close3");

  easynav::NavState nav_state;
  nav_state.set("robot_pose", make_odom(0.0, 0.0));
  nav_state.set("obstacle_scan", make_obstacle_at(5.0, 0.0));  // far away

  eval->internal_update(nav_state);

  const auto & status =
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close3");
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(ObstacleTooCloseEvaluatorTestCase, ErrorWhenStoppedTooCloseToAnObstacle)
{
  // debounce_duration is overridden to 0 so a single sample already counts as "sustained
  // stopped" — the debounce window itself has its own dedicated tests below.
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "test_stopped_close_node",
    rclcpp::NodeOptions().append_parameter_override("close4.debounce_duration", 0.0));
  auto eval = make_ready_evaluator(node, "close4");

  easynav::NavState nav_state;
  nav_state.set("robot_pose", make_odom(0.0, 0.0));
  // 0.05 m from its 0.3 m circle: within the default safe_distance
  nav_state.set("obstacle_scan", make_obstacle_at(0.35, 0.0));

  eval->internal_update(nav_state);

  const auto & status =
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close4");
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.hardware_id, "obstacle_proximity");
  ASSERT_EQ(status.values.size(), 2u);
  EXPECT_EQ(status.values[0].key, "distance");
  EXPECT_NEAR(std::stod(status.values[0].value), 0.05, 1e-3) << "from its outline";
}

TEST_F(ObstacleTooCloseEvaluatorTestCase, IgnoresPointsOutsideTheRobotHeight)
{
  // The ground seen by a 3D lidar (below z_min_filter, 0.1 m by default) and anything above
  // the robot (robot_geometry height) are not obstacles.
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "test_height_node",
    rclcpp::NodeOptions()
    .append_parameter_override("close_h.debounce_duration", 0.0)
    .append_parameter_override("close_h.freq", 200.0));
  auto eval = make_ready_evaluator(node, "close_h");

  easynav::NavState nav_state;
  nav_state.set("robot_pose", make_odom(0.0, 0.0));
  auto ground = make_obstacle_at(0.2, 0.0, 0.0);
  nav_state.set("obstacle_scan", ground);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));  // At most at "freq"
  eval->internal_update(nav_state);
  EXPECT_EQ(
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close_h").level,
    diagnostic_msgs::msg::DiagnosticStatus::OK) << "the ground";

  auto above = make_obstacle_at(0.2, 0.0);
  above.data.points[0].z = 3.0;
  nav_state.set("obstacle_scan", above);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));  // At most at "freq"
  eval->internal_update(nav_state);
  EXPECT_EQ(
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close_h").level,
    diagnostic_msgs::msg::DiagnosticStatus::OK) << "above the robot";

  auto real = make_obstacle_at(0.2, 0.0);
  real.data.points[0].z = 0.3;
  nav_state.set("obstacle_scan", real);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));  // At most at "freq"
  eval->internal_update(nav_state);
  EXPECT_EQ(
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close_h").level,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR);
}

// ---------------------------------------------------------------------------
// Debounce window: "stopped" must be sustained for a short interval before it is trusted, so a
// single low-velocity sample taken mid-brake (RT and non-RT cycles run in parallel) cannot be
// mistaken for "already stopped".
// ---------------------------------------------------------------------------

TEST_F(ObstacleTooCloseEvaluatorTestCase, RemainsOkWithinDebounceWindowEvenIfObstacleIsClose)
{
  // Default debounce_duration (0.2 s): a single sample right after stopping must not yet
  // trigger ERROR, however close the obstacle is.
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_debounce_ok_node");
  auto eval = make_ready_evaluator(node, "close5");

  easynav::NavState nav_state;
  nav_state.set("robot_pose", make_odom(0.0, 0.0));
  nav_state.set("obstacle_scan", make_obstacle_at(0.2, 0.0));

  eval->internal_update(nav_state);

  const auto & status =
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close5");
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST_F(ObstacleTooCloseEvaluatorTestCase, ErrorOnceDebounceWindowElapses)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "test_debounce_elapses_node",
    rclcpp::NodeOptions()
    .append_parameter_override("close6.debounce_duration", 0.05)
    .append_parameter_override("close6.freq", 200.0));
  auto eval = make_ready_evaluator(node, "close6");

  easynav::NavState nav_state;
  nav_state.set("robot_pose", make_odom(0.0, 0.0));
  nav_state.set("obstacle_scan", make_obstacle_at(0.2, 0.0));

  eval->internal_update(nav_state);  // starts the debounce timer, still OK
  ASSERT_EQ(
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close6").level,
    diagnostic_msgs::msg::DiagnosticStatus::OK);

  std::this_thread::sleep_for(std::chrono::milliseconds(60));  // past the 50 ms debounce
  eval->internal_update(nav_state);

  EXPECT_EQ(
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close6").level,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR);
}

TEST_F(ObstacleTooCloseEvaluatorTestCase, DebounceResetsIfRobotMovesAgain)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "test_debounce_reset_node",
    rclcpp::NodeOptions()
    .append_parameter_override("close7.debounce_duration", 0.05)
    .append_parameter_override("close7.freq", 200.0));
  auto eval = make_ready_evaluator(node, "close7");

  easynav::NavState nav_state;
  nav_state.set("obstacle_scan", make_obstacle_at(0.2, 0.0));

  // Stops, most of the way through the debounce window...
  nav_state.set("robot_pose", make_odom(0.0, 0.0));
  eval->internal_update(nav_state);
  std::this_thread::sleep_for(std::chrono::milliseconds(60));  // would clear a 50 ms debounce

  // ...but moves again before it fires, which must restart the debounce clock.
  nav_state.set("robot_pose", make_odom(0.5, 0.0));
  eval->internal_update(nav_state);
  // 10 ms << the 50 ms debounce: well within a fresh window if the reset actually happened.
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  // Stops again: if the clock had NOT been reset, elapsed time since the very first stop would
  // already exceed the debounce window and this would incorrectly report ERROR.
  nav_state.set("robot_pose", make_odom(0.0, 0.0));
  eval->internal_update(nav_state);

  EXPECT_EQ(
    nav_state.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.close7").level,
    diagnostic_msgs::msg::DiagnosticStatus::OK);
}

// ---------------------------------------------------------------------------
// The safe distance is free space between the robot's outline and the obstacle.
// ---------------------------------------------------------------------------

class ObstacleTooCloseOutlineTest : public ObstacleTooCloseEvaluatorTestCase
{
protected:
  void TearDown() override
  {
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(easynav::RobotGeometry{});
  }

  // Stopped, no debounce: what it says with these points.
  void start(double safe_distance = -1.0)
  {
    auto options = rclcpp::NodeOptions()
      .append_parameter_override("eval.debounce_duration", 0.0)
      .append_parameter_override("eval.freq", 200.0);
    if (safe_distance >= 0.0) {
      options.append_parameter_override("eval.safe_distance", safe_distance);
    }
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_outline_node", options);
    eval_ = make_ready_evaluator(node_, "eval");
    nav_state_.set("robot_pose", make_odom(0.0, 0.0));
  }

  diagnostic_msgs::msg::DiagnosticStatus update(const std::vector<pcl::PointXYZ> & points)
  {
    auto perception = make_obstacle_at(0.0, 0.0);
    perception.data.points.assign(points.begin(), points.end());
    nav_state_.set("obstacle_scan", perception);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));  // At most at "freq"
    eval_->internal_update(nav_state_);
    return nav_state_.get<diagnostic_msgs::msg::DiagnosticStatus>("diagnostics.eval");
  }

  diagnostic_msgs::msg::DiagnosticStatus update(float x, float y, float z = 0.2f)
  {
    return update(std::vector<pcl::PointXYZ>{{x, y, z}});
  }

  static double value(const diagnostic_msgs::msg::DiagnosticStatus & status, size_t i)
  {
    return status.values.size() > i ? std::stod(status.values[i].value) : std::nan("");
  }

  // A long, narrow robot: 0.70 x 0.31 m, its frame 0.04 m behind the middle.
  static void set_a_long_robot()
  {
    easynav::RobotGeometryRegistry::getInstance()->set_geometry(
      easynav::RobotGeometry(
        0.41, 0.155, 0.5, {{0.37, 0.155}, {0.37, -0.155}, {-0.33, -0.155}, {-0.33, 0.155}}),
      {"radius", "inscribed_radius", "footprint"});
  }

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::shared_ptr<easynav::ObstacleTooCloseEvaluator> eval_;
  easynav::NavState nav_state_;
};

using diagnostic_msgs::msg::DiagnosticStatus;

TEST_F(ObstacleTooCloseOutlineTest, ByDefaultTooCloseIsNearerThanTenCentimetresFromItsOutline)
{
  // The default robot is a 0.3 m circle: too close is nearer than 0.4 m from its centre.
  start();
  EXPECT_EQ(update(0.39f, 0.0f).level, DiagnosticStatus::ERROR);
  EXPECT_EQ(update(std::nextafter(0.4f, 0.0f), 0.0f).level, DiagnosticStatus::ERROR);
  EXPECT_EQ(update(0.4f, 0.0f).level, DiagnosticStatus::OK) << "a float just over 0.4";
  EXPECT_EQ(update(0.41f, 0.0f).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(0.0f, -0.39f).level, DiagnosticStatus::ERROR) << "in any direction";
  EXPECT_EQ(update(-0.41f, 0.0f).level, DiagnosticStatus::OK) << "in any direction";
  EXPECT_EQ(update(0.0f, 0.0f).level, DiagnosticStatus::ERROR) << "inside it";
}

TEST_F(ObstacleTooCloseOutlineTest, ItSaysHowFarFromItsOutlineAndWhichWayFromItsCentre)
{
  start();
  struct Case
  {
    float x, y;
    double distance, bearing;
  };
  for (const auto & c : {Case{-0.35, 0.0, 0.05, M_PI}, Case{0.0, 0.38, 0.08, M_PI_2},
      Case{0.0, -0.38, 0.08, -M_PI_2}, Case{0.25, 0.25, std::sqrt(0.125) - 0.3, M_PI_4},
      Case{0.1, 0.0, 0.0, 0.0}})
  {
    const auto status = update(c.x, c.y);
    ASSERT_EQ(status.level, DiagnosticStatus::ERROR) << c.x << ", " << c.y;
    EXPECT_NEAR(value(status, 0), c.distance, 1e-5) << c.x << ", " << c.y;
    EXPECT_NEAR(value(status, 1), c.bearing, 1e-5) << c.x << ", " << c.y;
  }
}

TEST_F(ObstacleTooCloseOutlineTest, AnObstacleExactlyAtTheSafeDistanceIsNotTooClose)
{
  // A 0.25 m robot and 0.5 m: 0.75 m from its centre, all held exactly by a float.
  easynav::RobotGeometryRegistry::getInstance()->set_geometry(
    easynav::RobotGeometry(0.25, 0.25, 0.5), {"radius"});
  start(0.5);
  const auto status = update(0.75f, 0.0f);
  EXPECT_EQ(status.level, DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "no obstacle too close");
  EXPECT_EQ(update(std::nextafter(0.75f, 0.0f), 0.0f).level, DiagnosticStatus::ERROR);
  EXPECT_EQ(update(0.6f, 0.0f).level, DiagnosticStatus::ERROR) << "not too close by default";
}

TEST_F(ObstacleTooCloseOutlineTest, WithAFootprintTheSafeDistanceIsFromItsPolygon)
{
  set_a_long_robot();
  start();
  // Within its 0.41 m circle but 0.145 m from its side; 0.105 m beside; 0.11 m from its front
  // and its back; 0.16 m from a corner
  for (const auto & p : std::vector<std::pair<float, float>>{{0.0f, 0.3f}, {0.0f, -0.26f},
      {0.48f, 0.0f}, {-0.44f, 0.0f}, {0.5f, 0.25f}})
  {
    const auto status = update(p.first, p.second);
    EXPECT_EQ(status.level, DiagnosticStatus::OK) << p.first << ", " << p.second;
    EXPECT_TRUE(status.values.empty()) << p.first << ", " << p.second;
  }
  struct Case
  {
    float x, y;
    double distance;
  };
  for (const auto & c : {Case{0.0, 0.25, 0.095}, Case{0.42, 0.0, 0.05}, Case{-0.4, 0.0, 0.07},
      Case{0.0, 0.1, 0.0}})
  {
    const auto status = update(c.x, c.y);
    ASSERT_EQ(status.level, DiagnosticStatus::ERROR) << c.x << ", " << c.y;
    EXPECT_NEAR(value(status, 0), c.distance, 1e-5) << c.x << ", " << c.y;
    EXPECT_NEAR(value(status, 1), std::atan2(c.y, c.x), 1e-5) << c.x << ", " << c.y;
  }
}

TEST_F(ObstacleTooCloseOutlineTest, WithAFootprintTheNearestToItsPolygonCounts)
{
  // Nearer to its centre is not nearer to its outline: the one ahead of its front counts.
  set_a_long_robot();
  start();
  const auto status = update({{0.0f, 0.24f, 0.2f}, {0.4f, 0.0f, 0.2f}});
  ASSERT_EQ(status.level, DiagnosticStatus::ERROR);
  EXPECT_NEAR(value(status, 0), 0.03, 1e-5);
  EXPECT_NEAR(value(status, 1), 0.0, 1e-5);
}

TEST_F(ObstacleTooCloseOutlineTest, ByDefaultPointsBelowTenCentimetresAreNoObstacles)
{
  // z_min_filter is 0.1 m by default: the floor and its noise do not count.
  start();
  EXPECT_EQ(update(0.2f, 0.0f, 0.0f).level, DiagnosticStatus::OK) << "the floor";
  EXPECT_EQ(update(0.2f, 0.0f, -0.01f).level, DiagnosticStatus::OK) << "below it";
  EXPECT_EQ(update(0.2f, 0.0f, std::nextafter(0.1f, 0.0f)).level, DiagnosticStatus::OK);
  EXPECT_EQ(update(0.2f, 0.0f, 0.1f).level, DiagnosticStatus::ERROR) << "from 0.1 m up";
  EXPECT_EQ(update(0.2f, 0.0f, 0.5f).level, DiagnosticStatus::ERROR) << "up to its top";
  EXPECT_EQ(update(0.2f, 0.0f, 0.51f).level, DiagnosticStatus::OK) << "above the robot";
}
