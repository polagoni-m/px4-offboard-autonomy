// Node-level tests of the lifecycle configure() transition: valid parameters
// configure, invalid parameters and unsafe missions leave the node unconfigured.
// No PX4 is needed: configure only reads parameters and plans the mission.
#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "px4_offboard_control/offboard_controller_node.hpp"

using lifecycle_msgs::msg::State;
using px4_offboard_control::OffboardControllerNode;

namespace
{

class NodeConfigure : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  /// Parameters of a small valid mission in an open fence, plus overrides.
  static std::vector<rclcpp::Parameter> base()
  {
    return {
      rclcpp::Parameter("controller", "mpc"),
      rclcpp::Parameter("mission.waypoints", std::vector<double>{4.0, 0.0, 3.0, 4.0, 4.0, 3.0}),
      rclcpp::Parameter("geofence.min", std::vector<double>{-10.0, -10.0, -1.0}),
      rclcpp::Parameter("geofence.max", std::vector<double>{10.0, 10.0, 8.0}),
    };
  }

  static uint8_t configureWith(const std::vector<rclcpp::Parameter> & overrides)
  {
    auto params = base();
    for (const auto & o : overrides) {
      bool replaced = false;
      for (auto & p : params) {
        if (p.get_name() == o.get_name()) {
          p = o;
          replaced = true;
        }
      }
      if (!replaced) {
        params.push_back(o);
      }
    }
    rclcpp::NodeOptions options;
    options.parameter_overrides(params);
    auto node = std::make_shared<OffboardControllerNode>(options);
    return node->configure().id();
  }
};

}  // namespace

TEST_F(NodeConfigure, ValidParametersConfigure)
{
  EXPECT_EQ(configureWith({}), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(NodeConfigure, ValidStepTestConfigures)
{
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("mission.enabled", false),
    rclcpp::Parameter("takeoff.hover_s", 10.0),
    rclcpp::Parameter("step.times_s", std::vector<double>{2.0, 6.0}),
    rclcpp::Parameter("step.offsets", std::vector<double>{0.0, 0.0, 1.0, 2.0, 0.0, 1.0}),
    }), State::PRIMARY_STATE_INACTIVE);
}

TEST_F(NodeConfigure, RejectsUnknownController)
{
  EXPECT_EQ(configureWith({rclcpp::Parameter("controller", "pid")}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsControlRateBelowPx4Minimum)
{
  EXPECT_EQ(configureWith({rclcpp::Parameter("control_rate_hz", 1.0)}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsMalformedWaypoints)
{
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("mission.waypoints", std::vector<double>{1.0, 2.0})}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsMalformedGeofence)
{
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("geofence.min", std::vector<double>{-10.0, -10.0})}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsMalformedObstacles)
{
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("obstacles.cylinders", std::vector<double>{1.0, 1.0, 0.5})}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsMissionThroughObstacle)
{
  // Pillar at (4, 2) on the straight leg from (4, 0) to (4, 4).
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("obstacles.names", std::vector<std::string>{"pillar"}),
    rclcpp::Parameter("obstacles.cylinders", std::vector<double>{4.0, 2.0, 0.5, 8.0}),
    rclcpp::Parameter("obstacles.clearance", 1.0)}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsMissionLeavingGeofence)
{
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("geofence.max", std::vector<double>{3.0, 10.0, 8.0})}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, AcceptsMissionLeavingGeofenceWhenValidationIsOff)
{
  // The geofence failsafe scenario relies on this switch.
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("geofence.max", std::vector<double>{3.0, 10.0, 8.0}),
    rclcpp::Parameter("mission.validate", false)}),
    State::PRIMARY_STATE_INACTIVE);
}

TEST_F(NodeConfigure, RejectsStepOutsideHover)
{
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("mission.enabled", false),
    rclcpp::Parameter("takeoff.hover_s", 5.0),
    rclcpp::Parameter("step.times_s", std::vector<double>{6.0}),
    rclcpp::Parameter("step.offsets", std::vector<double>{0.0, 0.0, 1.0})}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsMalformedStep)
{
  EXPECT_EQ(configureWith({
    rclcpp::Parameter("mission.enabled", false),
    rclcpp::Parameter("takeoff.hover_s", 5.0),
    rclcpp::Parameter("step.times_s", std::vector<double>{1.0}),
    rclcpp::Parameter("step.offsets", std::vector<double>{0.0, 1.0})}),
    State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(NodeConfigure, RejectsNegativeCommandDelay)
{
  EXPECT_EQ(configureWith({rclcpp::Parameter("fault.command_delay_s", -0.1)}),
    State::PRIMARY_STATE_UNCONFIGURED);
}
