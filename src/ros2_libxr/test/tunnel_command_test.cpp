#include "message.hpp"
#include "ros2_libxr/navigation_link.hpp"

#include <array>
#include <vector>

#include <chrono>
#include <cmath>
#include <functional>
#include <geometry_msgs/msg/twist.hpp>
#include <gtest/gtest.h>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
#include <numbers>
#include <ros_interfaces/msg/behavior.hpp>
#include <thread>

namespace {
using namespace std::chrono_literals;

class TunnelCommandTest : public testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    bridge_ = ros2_libxr::createNavigationLink([this](const auto & command, const auto & behavior) {
      command_ = command;
      packet_.resize(LibXR::Topic::PACK_BASE_SIZE + sizeof(command));
      LibXR::Topic::PackData(LibXR::CRC32::Calculate("nav_data", 8),
        {packet_.data(), packet_.size()},
        LibXR::MicrosecondTimestamp(123),
        {&command, sizeof(command)});
      output_time_ = input_ ? input_->now().seconds() : 0.0;
      wire_behavior_ = behavior;
      ++outputs_;
    });
    input_ = std::make_shared<rclcpp::Node>("tunnel_command_input");
    velocity_ =
      input_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_mpc", rclcpp::SensorDataQoS());
    odometry_ = input_->create_publisher<nav_msgs::msg::Odometry>("/chassis/odom", rclcpp::SensorDataQoS());
    behavior_ = input_->create_publisher<ros_interfaces::msg::Behavior>("/sentry/behaivor_send", 10);
    executor_.add_node(bridge_);
    executor_.add_node(input_);
    ASSERT_TRUE(waitFor([this] {
      return velocity_->get_subscription_count() && odometry_->get_subscription_count() &&
             behavior_->get_subscription_count();
    }));
    velocity_message_.linear.x = 1.0;
    velocity_message_.linear.y = -0.4;
    velocity_message_.angular.z = 0.5;
  }

  void TearDown() override
  {
    executor_.remove_node(bridge_);
    executor_.remove_node(input_);
    bridge_.reset();
    input_.reset();
  }

  bool waitFor(const std::function<bool()> & predicate, bool publish = false)
  {
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (publish) {
        publishInputs();
      }
      executor_.spin_some();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return false;
  }

  void publishInputs()
  {
    nav_msgs::msg::Odometry odom;
    last_odom_stamp_ = input_->now().seconds() - odom_age_;
    odom.header.stamp = rclcpp::Time(static_cast<int64_t>(last_odom_stamp_ * 1e9));
    odom.header.frame_id = "camera_init";
    odom.child_frame_id = "base_link";
    // Rz(yaw) Rx(roll); the test can tilt chassis axes independently of yaw.
    odom.pose.pose.orientation.x = std::cos(yaw_ / 2.0) * std::sin(roll_ / 2.0);
    odom.pose.pose.orientation.y = std::sin(yaw_ / 2.0) * std::sin(roll_ / 2.0);
    odom.pose.pose.orientation.z = std::sin(yaw_ / 2.0) * std::cos(roll_ / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw_ / 2.0) * std::cos(roll_ / 2.0);
    odom.twist.twist.angular.y = angular_y_;
    odom.twist.twist.angular.z = angular_z_;
    if (publish_odometry_) {
      odometry_->publish(odom);
    }
    if (publish_velocity_) {
      velocity_->publish(velocity_message_);
    }
    if (publish_behavior_) {
      behavior_->publish(behavior_message_);
    }
  }

  bool matches(float vx, float vy, float wz = 0.5F) const
  {
    return command_.valid && std::abs(command_.vx - vx) < 1e-5F && std::abs(command_.vy - vy) < 1e-5F &&
           std::abs(command_.wz - wz) < 1e-5F;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::shared_ptr<rclcpp::Node> bridge_, input_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<ros_interfaces::msg::Behavior>::SharedPtr behavior_;
  geometry_msgs::msg::Twist velocity_message_;
  ros_interfaces::msg::Behavior behavior_message_;
  ros2_libxr::wire::ChassisTarget command_{};
  ros2_libxr::wire::BehaviorData wire_behavior_{};
  int outputs_{0};
  double yaw_{0.0}, roll_{0.0}, angular_y_{0.0}, angular_z_{0.0}, odom_age_{0.0};
  double last_odom_stamp_{0.0}, output_time_{0.0};
  std::vector<uint8_t> packet_;
  bool publish_velocity_{true}, publish_odometry_{true}, publish_behavior_{true};
};

TEST_F(TunnelCommandTest, PreparationStateDoesNotModifyFinalCommand)
{
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F);
    },
    true));
  behavior_message_.tunnel_prepare_active = true;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F);
    },
    true));
  behavior_message_.tunnel_ready = true;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F);
    },
    true));
}

TEST_F(TunnelCommandTest, StanceRequestExpiresWithoutNewBehavior)
{
  behavior_message_.desired_stance = 3U;
  ASSERT_TRUE(waitFor(
    [this] {
      return wire_behavior_.stance == 3U;
    },
    true));
  EXPECT_TRUE(waitFor([this] {
    return wire_behavior_.stance == 0U;
  }));
}

TEST_F(TunnelCommandTest, ForwardsStanceRequestsUnchanged)
{
  for (const uint8_t stance : {1U, 2U, 3U, 4U, 5U, 6U, 0U}) {
    behavior_message_.desired_stance = stance;
    ASSERT_TRUE(waitFor(
      [this, stance] {
        return wire_behavior_.stance == stance;
      },
      true));
  }
}

TEST_F(TunnelCommandTest, GyroSpeedUsesSignedRadiansPerSecondOnlyInGyroMode)
{
  behavior_message_.gyro_vel = 60.0F;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F) && !wire_behavior_.gyro;
    },
    true));

  behavior_message_.use_gyro_mode = true;
  for (const float turns_per_second : {1.0F, -1.0F, 0.0F}) {
    behavior_message_.gyro_vel = 60.0F * turns_per_second;
    const float expected_yaw_rate = 2.0F * std::numbers::pi_v<float> * turns_per_second;
    ASSERT_TRUE(waitFor(
      [this, expected_yaw_rate] {
        return matches(1.0F, -0.4F, expected_yaw_rate) && wire_behavior_.gyro;
      },
      true));
  }

  for (const float invalid_rpm :
    {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 400.0F}) {
    behavior_message_.gyro_vel = 60.0F;
    ASSERT_TRUE(waitFor(
      [this] {
        return wire_behavior_.gyro;
      },
      true));
    behavior_message_.gyro_vel = invalid_rpm;
    ASSERT_TRUE(waitFor(
      [this] {
        return matches(1.0F, -0.4F) && !wire_behavior_.gyro;
      },
      true));
  }
}

TEST_F(TunnelCommandTest, GyroSpeedExpiresIndependentlyOfNavigation)
{
  behavior_message_.use_gyro_mode = true;
  behavior_message_.gyro_vel = -60.0F;
  const auto spinning = [this] {
    return matches(1.0F, -0.4F, -2.0F * std::numbers::pi_v<float>) && wire_behavior_.gyro;
  };
  ASSERT_TRUE(waitFor(spinning, true));

  publish_behavior_ = false;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F) && !wire_behavior_.gyro;
    },
    true));

  publish_behavior_ = true;
  ASSERT_TRUE(waitFor(spinning, true));
  publish_velocity_ = false;
  EXPECT_TRUE(waitFor(
    [this] {
      return !command_.valid && command_.wz == 0.0F && !wire_behavior_.gyro;
    },
    true));
}

TEST_F(TunnelCommandTest, TunnelStateDoesNotOverrideNavigationCommand)
{
  yaw_ = M_PI / 2.0;
  behavior_message_.tunnel_escape_active = true;
  behavior_message_.tunnel_escape_vx = -0.4F;
  behavior_message_.tunnel_escape_vy = 0.2F;
  for (const bool prepare : {false, true}) {
    for (const bool ready : {false, true}) {
      behavior_message_.tunnel_prepare_active = prepare;
      behavior_message_.tunnel_ready = ready;
      ASSERT_TRUE(waitFor(
        [this] {
          return matches(-0.4F, -1.0F);
        },
        true));
      const int baseline = outputs_;
      ASSERT_TRUE(waitFor(
        [this, baseline] {
          return outputs_ >= baseline + 25;
        },
        true));
      EXPECT_TRUE(matches(-0.4F, -1.0F));
    }
  }
  behavior_message_.tunnel_escape_active = false;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(-0.4F, -1.0F);
    },
    true));
}

TEST_F(TunnelCommandTest, PreparationTruthTablePreservesYawAndDoesNotAccumulateScaling)
{
  behavior_message_.tunnel_align_active = true;
  behavior_message_.tunnel_align_angle_deg = 90.0F;
  behavior_message_.use_gyro_mode = true;
  behavior_message_.gyro_vel = 15.0F / std::numbers::pi_v<float>;
  for (const bool prepare : {false, true}) {
    for (const bool ready : {false, true}) {
      behavior_message_.tunnel_prepare_active = prepare;
      behavior_message_.tunnel_ready = ready;
      ASSERT_TRUE(waitFor(
        [this] {
          return matches(1.0F, -0.4F);
        },
        true));
      const int baseline = outputs_;
      ASSERT_TRUE(waitFor(
        [this, baseline] {
          return outputs_ >= baseline + 25;
        },
        true));
      EXPECT_TRUE(matches(1.0F, -0.4F));
      EXPECT_TRUE(wire_behavior_.tunnel);
      EXPECT_TRUE(wire_behavior_.gyro);
      EXPECT_NEAR(wire_behavior_.tunnel_angle, 1.57079633F, 1e-5F);
    }
  }
  behavior_message_.tunnel_ready = false;
  behavior_message_.use_gyro_mode = false;
  velocity_message_ = geometry_msgs::msg::Twist{};
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(0.0F, 0.0F, 0.0F);
    },
    true));
}

TEST_F(TunnelCommandTest, InvalidNavigationOrOdometryCannotBeRevivedByTunnelState)
{
  behavior_message_.tunnel_escape_active = true;
  behavior_message_.tunnel_escape_vx = -0.4F;
  behavior_message_.tunnel_escape_vy = 0.2F;
  behavior_message_.tunnel_prepare_active = true;
  const auto stopped = [this] {
    return !command_.valid && command_.vx == 0.0F && command_.vy == 0.0F && command_.wz == 0.0F;
  };
  for (const double invalid : {static_cast<double>(NAN), static_cast<double>(INFINITY), 100.0}) {
    velocity_message_.linear.x = 1.0;
    ASSERT_TRUE(waitFor(
      [this] {
        return matches(1.0F, -0.4F);
      },
      true));
    velocity_message_.linear.x = invalid;
    ASSERT_TRUE(waitFor(stopped, true));
  }
  velocity_message_.linear.x = 1.0;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F);
    },
    true));
  publish_velocity_ = false;
  ASSERT_TRUE(waitFor(stopped, true));
  publish_velocity_ = true;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F);
    },
    true));
  publish_odometry_ = false;
  ASSERT_TRUE(waitFor(stopped, true));
  publish_odometry_ = true;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F);
    },
    true));
  behavior_message_.tunnel_escape_vx = NAN;
  ASSERT_TRUE(waitFor(
    [this] {
      return matches(1.0F, -0.4F);
    },
    true));
}
TEST_F(TunnelCommandTest, StationaryChassisIgnoresLidarSweepAtWireBoundary)
{
  auto raw_lio =
    input_->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", rclcpp::SensorDataQoS());
  velocity_message_.linear.y = 0.0;
  // World +X remains chassis +X even while the IMU turns through these angles.
  for (const double lidar_yaw : {0.0, M_PI / 6.0, -M_PI / 2.0, M_PI}) {
    nav_msgs::msg::Odometry raw;
    raw.header.stamp = input_->now();
    raw.header.frame_id = "camera_init";
    raw.child_frame_id = "body";
    raw.pose.pose.orientation.z = std::sin(lidar_yaw / 2.0);
    raw.pose.pose.orientation.w = std::cos(lidar_yaw / 2.0);
    raw.twist.twist.angular.z = 2.0;
    raw_lio->publish(raw);
    ASSERT_TRUE(waitFor(
      [this] {
        return matches(1.0F, 0.0F);
      },
      true));
    ASSERT_EQ(packet_.size(), LibXR::Topic::PACK_BASE_SIZE + 13);
    // Literal IEEE754 bytes: vx=1, vy=0, wz=0.5, valid=true.
    const std::array<uint8_t, 13> expected{0, 0, 128, 63, 0, 0, 0, 0, 0, 0, 0, 63, 1};
    EXPECT_TRUE(std::equal(
      expected.begin(), expected.end(), packet_.begin() + sizeof(LibXR::Topic::PackedDataHeader)));
  }
}

TEST_F(TunnelCommandTest, TiltedChassisUsesBodyAngularAxesAndMeasurementAge)
{
  velocity_message_.linear.y = 0.0;
  yaw_ = M_PI / 2.0;
  roll_ = M_PI / 2.0;
  // Body +Y is world +Z. A 0.1s old measurement plus 0.02s link delay
  // predicts a yaw of pi/2 + 0.12 rad, while body angular.z is zero.
  angular_y_ = 1.0;
  odom_age_ = 0.1;
  ASSERT_TRUE(waitFor(
    [this] {
      const double predicted = M_PI / 2.0 + output_time_ - last_odom_stamp_ + 0.02;
      return command_.valid && std::abs(command_.vx - std::cos(predicted)) < 0.005 &&
             std::abs(command_.vy + std::sin(predicted)) < 0.005 && command_.wz == 0.5F;
    },
    true));
}

TEST_F(TunnelCommandTest, ChassisRotationAndCombinedMotionPreserveWorldDirectionOnWire)
{
  auto raw_lio =
    input_->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", rclcpp::SensorDataQoS());
  velocity_message_.linear.y = 0.0;
  for (const double joint_angle : {0.0, M_PI / 3.0}) {
    yaw_ = M_PI / 2.0;
    nav_msgs::msg::Odometry raw;
    raw.header.frame_id = "camera_init";
    raw.child_frame_id = "body";
    raw.pose.pose.orientation.z = std::sin((yaw_ + joint_angle) / 2.0);
    raw.pose.pose.orientation.w = std::cos((yaw_ + joint_angle) / 2.0);
    raw.twist.twist.angular.z = joint_angle == 0.0 ? 0.0 : 4.0;
    raw_lio->publish(raw);
    ASSERT_TRUE(waitFor(
      [this] {
        return matches(0.0F, -1.0F);
      },
      true));
    // Independent little-endian receiver decodes the actual packed payload.
    ros2_libxr::wire::ChassisTarget received{};
    ASSERT_TRUE(ros2_libxr::wire::DecodePayload(
      packet_.data() + sizeof(LibXR::Topic::PackedDataHeader), sizeof(received), received));
    EXPECT_NEAR(received.vx, 0.0F, 1e-6F);
    EXPECT_FLOAT_EQ(received.vy, -1.0F);
    EXPECT_FLOAT_EQ(received.wz, 0.5F);
    EXPECT_TRUE(received.valid);
  }
}

}  // namespace
