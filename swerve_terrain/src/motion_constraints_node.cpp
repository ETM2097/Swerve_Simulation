// Copyright 2026 ETM2097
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

// Publishes the motion constraints a wheeled rover satisfies by construction,
// as a body-frame twist for robot_localization to fuse.
//
// Two regimes, selected by whether the wheels are turning:
//
//   moving   : vz = 0 in the BODY frame, loose covariance.
//              The rover drives on the terrain, so its velocity is tangent to
//              the surface and has no vertical component *relative to its own
//              chassis*. This does NOT flatten z: the filter rotates the
//              constraint by the IMU's gravity-referenced attitude.
//              It ties height change to measured pitch and forward
//              speed instead of letting z random-walk.
//              The covariance is sized to the rocker travel, which
//              is the real body-frame vertical motion the constraint ignores.
//
//   stopped  : full zero-velocity update (ZUPT), tight covariance.
//              With the wheels genuinely stopped the velocity is zero in every
//              frame, so this one can be asserted hard. It removes the drift
//              that accumulates while parked.
//
// robot_localization's per-input config is static, so both regimes publish the
// same fields and the covariance decides what actually influences the estimate.
//
// ---------------------------------------------------------------------------
// ROS interface
// ---------------------------------------------------------------------------
// Subscribes
//   <odom_topic>    nav_msgs/Odometry          reliable, KeepLast(10)
//                   used ONLY to decide whether the wheels are turning
//   /joint_states   sensor_msgs/JointState     reliable, KeepLast(10)
//                   used ONLY to watch the suspension rate
// Publishes
//   <output_topic>  geometry_msgs/TwistWithCovarianceStamped, KeepLast(10),
//                   on a fixed timer, independent of either input
//
// Parameters
//   odom_topic              (string, "/odom")
//   output_topic            (string, "/motion_constraints")
//   body_frame              (string, "base_footprint")
//   publish_rate            (double, 20.0 Hz)
//   vz_stddev               (double, 0.08 m/s)  moving regime, sized to rocker travel
//   zupt_stddev             (double, 0.005 m/s) stopped regime
//   zupt_linear_threshold   (double, 0.02 m/s)
//   zupt_angular_threshold  (double, 0.02 rad/s)
//   zupt_settle_time        (double, 0.5 s)
//   ignored_variance        (double, 1.0e6)     "do not use this axis"
//   suspension_joints       (string[], rocker_l_joint, rocker_r_joint)
//   suspension_quiet_rate   (double, 0.02 rad/s) below this, vz is fully trusted
//   suspension_active_rate  (double, 0.30 rad/s) above this, vz is ignored
//
// Frames
//   The output twist is stamped in body_frame and contains only zeros; it is a
//   statement about the body frame, never about the world. Nothing here reads
//   TF -- the rotation into the world is the EKF's job, using its own attitude.
//
// Threading
//   Single-threaded spin (see main). onOdom(), the joint-state lambda and the
//   timer callback are mutually exclusive, which is what makes the plain
//   `stationary_` and `still_since_` members safe without a lock.
//
// Degraded behaviour
//   no odometry     -> ZUPT never engages; the vz constraint still publishes,
//                      because the rover being on the ground does not depend on
//                      wheel odometry having arrived
//   no joint states -> suspension_rate_ stays 0, so vz is trusted at its
//                      nominal covariance. Note this is the OPTIMISTIC failure:
//                      a dead /joint_states looks exactly like a perfectly
//                      still suspension.

#include <algorithm>
#include <cmath>
#include <atomic>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace swerve_terrain
{

class MotionConstraintsNode : public rclcpp::Node
{
public:
  MotionConstraintsNode()
  : Node("motion_constraints")
  {
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    output_topic_ = declare_parameter<std::string>("output_topic", "/motion_constraints");
    body_frame_ = declare_parameter<std::string>("body_frame", "base_footprint");

    publish_rate_ = declare_parameter<double>("publish_rate", 20.0);

    // Sized to the rocker's (suspension) +-5.4 cm of travel: the chassis really does move
    // vertically relative to the wheels, so this must not be asserted tightly.
    vz_stddev_ = declare_parameter<double>("vz_stddev", 0.08);

    // With the wheels stopped, zero velocity is a hard fact.
    zupt_stddev_ = declare_parameter<double>("zupt_stddev", 0.005);

    // Below this the rover counts as stationary.
    zupt_linear_threshold_ = declare_parameter<double>("zupt_linear_threshold", 0.02);
    zupt_angular_threshold_ = declare_parameter<double>("zupt_angular_threshold", 0.02);

    // How long the wheels must stay still before ZUPT engages, so a moment of
    // near-zero speed mid-manoeuvre does not inject a false stop.
    zupt_settle_time_ = declare_parameter<double>("zupt_settle_time", 0.5);

    // Effectively "ignore this axis".
    ignored_variance_ = declare_parameter<double>("ignored_variance", 1.0e6);

    // The vz = 0 premise is only true while the suspension is still. Going over
    // a bump the chassis really does move vertically with respect to the
    // wheels, and denying it biases the estimate DOWNWARD: the body can rise as
    // far as the bump is tall but cannot sink below the ground, so the upward
    // excursion is the larger one and the constraint pulls down more often than
    // up. Every bump then leaves a small downward step.
    // So watch the rocker joints and back off while they are moving.
    suspension_joints_ = declare_parameter<std::vector<std::string>>(
      "suspension_joints", std::vector<std::string>{"rocker_l_joint", "rocker_r_joint"});
    suspension_quiet_ = declare_parameter<double>("suspension_quiet_rate", 0.02);
    suspension_active_ = declare_parameter<double>("suspension_active_rate", 0.30);

    pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
      output_topic_, rclcpp::QoS(10));

    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(10),
      std::bind(&MotionConstraintsNode::onOdom, this, std::placeholders::_1));

    // Track the fastest-moving suspension joint. WORST, not mean: one rocker
    // swinging is enough to break the vz = 0 premise, and averaging it with a
    // still one would halve the evidence that it is broken.
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::QoS(10),
      [this](const sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        double worst = 0.0;
        for (size_t i = 0; i < msg->name.size() && i < msg->velocity.size(); ++i) {
          for (const auto & j : suspension_joints_) {
            if (msg->name[i] == j) {worst = std::max(worst, std::abs(msg->velocity[i]));}
          }
        }
        suspension_rate_ = worst;
      });

    // Publish on a TIMER rather than per odometry message. The constraint is a
    // standing fact about the vehicle, not a measurement derived from odometry,
    // so its rate should not follow (or stop with) an input topic. max(1.0, ...)
    // guards against a zero or negative rate turning into an infinite period.
    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(1.0, publish_rate_)),
      std::bind(&MotionConstraintsNode::publish, this));

    RCLCPP_INFO(
      get_logger(),
      "body-frame vz constraint (sigma %.3f m/s) + ZUPT (sigma %.3f m/s) on %s",
      vz_stddev_, zupt_stddev_, output_topic_.c_str());
  }

private:
  /// Decide whether the rover counts as stopped, with hysteresis in time.
  ///
  /// Engaging ZUPT is asymmetric on purpose: it takes zupt_settle_time of
  /// continuous stillness to turn ON, and a single moving sample to turn OFF.
  /// A false ZUPT asserts near-zero velocity with a tight covariance while the
  /// rover is actually moving, which is a hard error the filter cannot argue
  /// with; a missed ZUPT merely gives up a correction. The cheap failure is
  /// the one to prefer.
  void onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr & msg)
  {
    const auto & t = msg->twist.twist;
    const double lin = std::hypot(std::hypot(t.linear.x, t.linear.y), t.linear.z);
    const double ang = std::hypot(std::hypot(t.angular.x, t.angular.y), t.angular.z);

    const bool still = lin < zupt_linear_threshold_ && ang < zupt_angular_threshold_;
    const auto now = this->now();

    if (!still) {
      still_since_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      stationary_ = false;
      return;
    }
    if (still_since_.nanoseconds() == 0) {
      still_since_ = now;
      return;
    }
    if (!stationary_ && (now - still_since_).seconds() >= zupt_settle_time_) {
      stationary_ = true;
      RCLCPP_DEBUG(get_logger(), "ZUPT engaged");
    }
  }

  /// Emit the constraint. Same message shape in both regimes; only the
  /// covariance distinguishes them.
  void publish()
  {
    // The vz constraint holds from the first instant: the rover is on the
    // ground whether or not wheel odometry has arrived yet. Only ZUPT waits,
    // and it does so through stationary_.
    geometry_msgs::msg::TwistWithCovarianceStamped msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = body_frame_;

    // Velocities are zero in both regimes; only the covariance differs.
    msg.twist.twist.linear.x = 0.0;
    msg.twist.twist.linear.y = 0.0;
    msg.twist.twist.linear.z = 0.0;
    msg.twist.twist.angular.x = 0.0;
    msg.twist.twist.angular.y = 0.0;
    msg.twist.twist.angular.z = 0.0;

    for (auto & c : msg.twist.covariance) {c = 0.0;}

    // Scale the vz variance up as the suspension works: fully trusted when the
    // rockers are still, effectively ignored when they are swinging.
    const double rate = suspension_rate_.load();
    double slack = 1.0;
    if (rate > suspension_quiet_) {
      const double f = std::min(
        1.0, (rate - suspension_quiet_) / std::max(1e-6, suspension_active_ - suspension_quiet_));
      slack = 1.0 + f * 400.0;  // sigma grows 20x, variance 400x
    }
    const double vz_var = stationary_ ? zupt_stddev_ * zupt_stddev_
      : vz_stddev_ * vz_stddev_ * slack;
    const double planar_var = stationary_ ? zupt_stddev_ * zupt_stddev_
      : ignored_variance_;

    // Row-major 6x6 over [vx, vy, vz, vroll, vpitch, vyaw]. Only the diagonal
    // is set: the off-diagonal zeros left by the loop above declare the axes
    // uncorrelated, which is what "these are independent statements about
    // independent axes" means.
    //
    // vroll and vpitch are ALWAYS ignored, even under ZUPT: the rockers can
    // rotate the chassis while the wheels are locked, so a stopped rover does
    // not imply zero body angular rate about those two.
    msg.twist.covariance[0]  = planar_var;        // vx
    msg.twist.covariance[7]  = planar_var;        // vy
    msg.twist.covariance[14] = vz_var;            // vz
    msg.twist.covariance[21] = ignored_variance_; // vroll
    msg.twist.covariance[28] = ignored_variance_; // vpitch
    msg.twist.covariance[35] = planar_var;        // vyaw

    pub_->publish(msg);
  }

  std::string odom_topic_, output_topic_, body_frame_;
  double publish_rate_{20.0};
  double vz_stddev_{0.08}, zupt_stddev_{0.005};
  double zupt_linear_threshold_{0.02}, zupt_angular_threshold_{0.02};
  double zupt_settle_time_{0.5}, ignored_variance_{1.0e6};
  bool stationary_{false};
  std::vector<std::string> suspension_joints_;
  double suspension_quiet_{0.02}, suspension_active_{0.30};
  /// Atomic although the single-threaded spin already serialises its writer and
  /// reader: it is the one member crossing a callback boundary purely as data,
  /// so keeping it lock-free means moving this node onto a multi-threaded
  /// executor does not silently introduce a race here.
  std::atomic<double> suspension_rate_{0.0};
  /// Zero means "not still right now"; otherwise the time stillness began.
  rclcpp::Time still_since_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace swerve_terrain

// Single-threaded spin: serialising the two subscriptions with the timer is
// what the unguarded members above rely on.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<swerve_terrain::MotionConstraintsNode>());
  rclcpp::shutdown();
  return 0;
}
