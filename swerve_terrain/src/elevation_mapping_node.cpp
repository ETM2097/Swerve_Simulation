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

// Robot-centric elevation mapping, after the ANYbotics design.
//
// Attribution. The approach is the one published in P. Fankhauser, M. Bloesch
// and M. Hutter, "Probabilistic Terrain Mapping for Mobile Robots with
// Uncertain Localization", IEEE RA-L 3(4), 2018. This is an independent
// implementation of that published method, NOT a port of ANYbotics'
// elevation_mapping package (BSD-3-Clause): no source from it is reproduced
// here, the decomposition differs (a single node with one variance function
// against their SensorProcessor class hierarchy), and the sensor model below
// is a deliberately reduced form of theirs -- see the NoiseModel comment.
// Recorded so the licence header above can be taken at face value.
//
// The map is a fixed-size window that follows the robot, built in the `odom`
// frame rather than `map`. That choice is deliberate: `odom` is smooth and
// drifts, `map` jumps when SLAM closes a loop, and a map under the robot's own
// wheels must not jump. The drift is absorbed instead of fought -- every cell
// carries its own height variance, so the map reports not just how high the
// ground is but how much it trusts that number.
//
// Fusion is a scalar Kalman update per cell, gated by Mahalanobis distance:
//   - consistent with the current estimate  -> fuse
//   - inconsistent and higher               -> take the higher value (an
//                                              obstacle you have not seen
//                                              before is the dangerous case)
//   - inconsistent and lower                -> distrust, widen the variance
// The asymmetry is what makes the map safe to plan on.
//
// Sources are heterogeneous by design and must not be treated alike: this
// robot's lidar returns ~2600 points per scan and sees nothing at all inside
// 2.9 m, while each depth camera returns ~630k points from 0.35 m outward.
// Each source therefore carries its own noise model.
//
// ---------------------------------------------------------------------------
// ROS interface
// ---------------------------------------------------------------------------
// Subscribes (one set per entry in `sources`)
//   source.<n>.topic       sensor_msgs/PointCloud2 or sensor_msgs/Image,
//                          best effort, KeepLast(2)
//   source.<n>.info_topic  sensor_msgs/CameraInfo, KeepLast(1); its presence is
//                          what marks a source as a depth image rather than a cloud
// Publishes
//   elevation_map          grid_map_msgs/GridMap  transient local, depth 1
//                          layers: elevation, variance, n_points, time
//   elevation_map_global   grid_map_msgs/GridMap  transient local, depth 1
//                          layers: elevation, variance, time
//   odom_terrain           nav_msgs/Odometry      depth 10; z-only pose
//                          observation for the state estimator
// Services
//   ~/clear_map            std_srvs/Trigger; clears the LOCAL map only
//
// Parameters
//   map_frame                    (string, "odom")  see the note above on why odom
//   robot_frame                  (string, "base_footprint")
//   length_x, length_y           (double, 12.0 m)  local window size
//   resolution                   (double, 0.08 m)
//   min_variance                 (double, 0.0004)  (2 cm)^2, POSE uncertainty
//   max_variance                 (double, 0.04)    (20 cm)^2
//   mahalanobis_threshold        (double, 2.5)
//   multi_height_noise           (double, 0.0009)
//   pose_variance                (double, 0.0001)  added to every measurement
//   scanning_duration            (double, 0.2 s)
//   move_rate                    (double, 10.0 Hz)
//   publish_rate                 (double, 5.0 Hz)
//   sources                      (string[])        names; each expands to source.<n>.*
//   source.<n>.topic             (string)
//   source.<n>.model             (string, "laser") "laser" or "depth"
//   source.<n>.min_range         (double, 0.3 m)
//   source.<n>.max_range         (double, 20.0 m)
//   source.<n>.decimation        (int, 1)          per axis for images, per point for clouds
//   source.<n>.lateral_factor    (double, 0.006)
//   source.<n>.info_topic        (string, "")
//   global_map.enabled           (bool, true)
//   global_map.length_x/y        (double, 60.0 m)
//   global_map.resolution        (double, 0.10 m)
//   global_map.position_x/y      (double, 14.0 / -2.0)  world-fixed centre
//   global_map.publish_rate      (double, 0.5 Hz)
//   global_map.border_margin_cells (int, 3)
//   global_map.anchor_variance   (double, 0.0016)  below this a cell FREEZES
//   global_map.settle_delay      (double, 10.0 s)  integration hold after first pose
//   terrain_z.enabled            (bool, true)      REQUIRES global_map.enabled
//   terrain_z.min_cell_age       (double, 5.0 s)
//   terrain_z.radius             (double, 0.45 m)
//   terrain_z.min_cells          (int, 12)
//   terrain_z.extra_variance     (double, 0.0025)
//   terrain_z.wheel_radius       (double, 0.1225 m)
//   terrain_z.wheel_frames       (string[], empty)
//   terrain_z.publish_rate       (double, 5.0 Hz)
//
// Frames
//   Both maps live in map_frame and follow/are anchored in it. TF is needed
//   from map_frame to robot_frame, to every source's frame, and to each of
//   terrain_z.wheel_frames. Every lookup failure is a skipped update, never an
//   error: TF gaps are routine during bringup.
//
// ---------------------------------------------------------------------------
// Concurrency -- read this before touching any callback
// ---------------------------------------------------------------------------
// TWO executors run this one node:
//
//   1. A MultiThreadedExecutor in main(), which dispatches the sensor
//      subscriptions and the ~/clear_map service. Each source owns a
//      MUTUALLY EXCLUSIVE callback group, so different sources integrate in
//      parallel but a source never runs concurrently with itself.
//   2. A private SingleThreadedExecutor on timer_thread_, which owns
//      timer_group_ and therefore ALL five timers. That group is created with
//      automatically_add_to_executor_with_node = false precisely so the main
//      executor never sees it. See the comment at its construction for the
//      upstream bug that forced this.
//
// map_mutex_ guards the layer matrices of BOTH maps. Note the deliberate
// asymmetry in who needs it:
//   - map_ is written by sensor threads and read by timer callbacks, so every
//     access to it is under the lock, including its serialisation in publishMap().
//   - global_map_ is touched ONLY from the timer thread (accumulateGlobal,
//     publishGlobalMap, publishTerrainZ), so its serialisation happens outside
//     the lock. That is safe today only because of that invariant; anything
//     that starts writing global_map_ from a sensor callback breaks it.
//
// Cross-thread scalars are atomic (have_pose_, datum_settled_, the DIAG
// counters). Members commented "timer-thread only" are plain because only the
// single-threaded timer executor ever touches them -- keep it that way.
//
// Diagnostics
//   Setting ELEV_DIAG_DIR in the environment makes the node append per-cell
//   anchor events and per-assertion terrain-z records to CSVs in that
//   directory. Off unless the variable is set; written only from the timer
//   thread.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.hpp>

#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_ros/grid_map_ros.hpp>

namespace swerve_terrain
{

// Height variance a single measurement contributes, in the sensor frame.
//
// Both forms follow the ANYbotics sensor processors in SHAPE, and are reduced
// from them in substance. Their structured-light deviation is
// a + b*(d - c)^2 + d_*pow(d, e_); the trailing power term is dropped here
// because these cameras are used well inside the range where it matters. Their
// height variance also folds in a rotation Jacobian and divides by a
// confidence ratio; neither is reproduced -- this rotates the sensor-frame
// covariance and takes the z element, with pose uncertainty added separately
// by the caller as pose_variance. Understand that before tuning against any
// number quoted for their implementation: the models are not interchangeable.
struct NoiseModel
{
  enum class Kind { Laser, Depth };
  Kind kind{Kind::Laser};

  // Laser: radial noise grows with range, lateral noise with beam divergence.
  double beam_constant{0.0015};
  double beam_angle{0.0006};
  double lateral_factor{0.006};

  // Depth: noise grows with the SQUARE of depth along the optical axis, which
  // is why a stereo camera that is excellent at 1 m is poor at 8 m.
  double a{0.000611};
  double b{0.003};
  double c{0.1};

  /// Variance of the z component after rotating the sensor-frame covariance
  /// into the map frame. R is the sensor->map rotation.
  ///
  /// Only the (2,2) element survives, because the map stores height alone. The
  /// rotation is what makes that element depend on the sensor's ATTITUDE: the
  /// same point measured by a downward-looking camera and a grazing lidar
  /// carries very different height uncertainty even at equal range, since a
  /// grazing beam's large radial error projects almost entirely into z.
  double varianceZ(const Eigen::Vector3d & p_sensor, const Eigen::Matrix3d & R) const
  {
    Eigen::Matrix3d C = Eigen::Matrix3d::Zero();
    if (kind == Kind::Laser) {
      const double r = p_sensor.norm();
      if (r < 1e-6) {return 1.0;}
      const Eigen::Vector3d u = p_sensor / r;
      const double s_r = beam_constant + beam_angle * r;
      const double s_l = lateral_factor * r;
      C = s_r * s_r * (u * u.transpose()) +
        s_l * s_l * (Eigen::Matrix3d::Identity() - u * u.transpose());
    } else {
      const double d = std::max(0.0, p_sensor.z());   // optical axis
      const double s_z = a + b * (d - c) * (d - c);
      const double s_l = lateral_factor * d;
      C(0, 0) = s_l * s_l;
      C(1, 1) = s_l * s_l;
      C(2, 2) = s_z * s_z;
    }
    return (R * C * R.transpose())(2, 2);
  }
};

/// A measurement already in the map frame, with its variance.
///
/// x and y stay double because they are compared against map coordinates that
/// grow without bound as the rover drives; z and var are float to match the
/// GridMap layers they are about to be fused into.
struct Measured
{
  double x, y;
  float z, var;
};

/// One configured sensor: its subscriptions, its noise model, and its
/// per-source scratch and counters. Built once in declareSources() and never
/// added to or removed from afterwards, which is what makes it safe for the
/// subscription lambdas and reportStats() to walk `sources_` without a lock.
struct InputSource
{
  std::string name;
  std::string topic;          // cloud topic, or depth image topic
  std::string info_topic;     // camera_info, for depth sources
  bool is_depth_image{false};
  NoiseModel noise;
  double min_range{0.3};
  double max_range{20.0};
  int decimation{1};          // applied per axis for images, per point for clouds
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub;
  // Pinhole intrinsics, filled from camera_info.
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
  bool have_info{false};
  // Statistics only. Incremented by fuse() on this source's thread (which
  // happens to hold map_mutex_), then read and reset by reportStats() on the
  // timer thread WITHOUT that lock -- so these three are formally racy. Left
  // as is deliberately: they feed a log line, a torn read costs at worst one
  // wrong percentage in one report, and putting the reset under map_mutex_
  // would extend a lock that the whole design works to keep short. Do not
  // start making control decisions from them.
  size_t accepted{0}, rejected{0}, seen{0};
  // Per-source scratch for the two-phase integration: safe without a lock
  // because each source's callbacks are mutually exclusive with themselves,
  // and reused across messages so it settles at its high-water size.
  std::vector<Measured> scratch;
};

class ElevationMappingNode : public rclcpp::Node
{
public:
  ElevationMappingNode()
  : Node("elevation_mapping"),
    map_({"elevation", "variance", "n_points", "time"})
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "odom");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");
    const double len_x = declare_parameter<double>("length_x", 12.0);
    const double len_y = declare_parameter<double>("length_y", 12.0);
    resolution_ = declare_parameter<double>("resolution", 0.08);

    // Floor and ceiling on per-cell variance. min_variance must reflect POSE
    // uncertainty, not sensor precision: set it to the sensor's own noise and
    // the estimate becomes overconfident within a few observations, after
    // which the Mahalanobis gate rejects every honest measurement the moment
    // the robot's pose shifts.
    min_variance_ = declare_parameter<double>("min_variance", 0.0004);   // (2 cm)^2
    max_variance_ = declare_parameter<double>("max_variance", 0.04);     // (20 cm)^2
    mahalanobis_ = declare_parameter<double>("mahalanobis_threshold", 2.5);
    multi_height_noise_ = declare_parameter<double>("multi_height_noise", 0.0009);
    pose_variance_ = declare_parameter<double>("pose_variance", 0.0001);
    scanning_duration_ = declare_parameter<double>("scanning_duration", 0.2);

    const double move_rate = declare_parameter<double>("move_rate", 10.0);
    const double publish_rate = declare_parameter<double>("publish_rate", 5.0);
    const double global_publish_rate =
      declare_parameter<double>("global_map.publish_rate", 0.5);

    // Terrain-relative height. The wheels are on the ground and the wheel
    // radius is exact, so base_footprint's height IS the terrain height beneath
    // it. What was missing was knowing where the ground is, and the map now answers that.
    //
    // The circularity (the map is built from the robot's own z) is broken by
    // only reading cells older than terrain_min_age: the rover maps the ground
    // 3-5 m ahead and drives onto it seconds later, so the comparison is
    // against terrain it recorded BEFORE arriving. Any disagreement is exactly
    // the drift accumulated in between, which is what gets corrected. Drift is
    // then bounded by what accumulates in that look-ahead interval instead of
    // over the whole mission.
    terrain_z_enabled_ = declare_parameter<bool>("terrain_z.enabled", true);
    terrain_min_age_ = declare_parameter<double>("terrain_z.min_cell_age", 5.0);
    terrain_radius_ = declare_parameter<double>("terrain_z.radius", 0.45);
    terrain_min_cells_ = declare_parameter<int>("terrain_z.min_cells", 12);
    terrain_extra_var_ = declare_parameter<double>("terrain_z.extra_variance", 0.0025);
    terrain_wheel_radius_ = declare_parameter<double>("terrain_z.wheel_radius", 0.1225);
    terrain_wheel_frames_ = declare_parameter<std::vector<std::string>>(
      "terrain_z.wheel_frames", std::vector<std::string>{});
    const double terrain_rate = declare_parameter<double>("terrain_z.publish_rate", 5.0);

    map_.setFrameId(map_frame_);
    map_.setGeometry(grid_map::Length(len_x, len_y), resolution_, grid_map::Position(0.0, 0.0));
    map_.setBasicLayers({"elevation", "variance"});
    map_.clearAll();
    map_["n_points"].setZero();

    // The local window is what the robot navigates on: it follows the rover and
    // forgets what scrolls out, which is what lets it absorb pose drift. That
    // also means it only ever shows a few metres, so everything observed is
    // additionally accumulated into a second, world-fixed grid. Same data, two
    // purposes: the local map to plan on, the global one to look at and to plan
    // long routes over.
    global_enabled_ = declare_parameter<bool>("global_map.enabled", true);
    const double g_len_x = declare_parameter<double>("global_map.length_x", 60.0);
    const double g_len_y = declare_parameter<double>("global_map.length_y", 60.0);
    const double g_res = declare_parameter<double>("global_map.resolution", 0.10);
    const double g_pos_x = declare_parameter<double>("global_map.position_x", 14.0);
    const double g_pos_y = declare_parameter<double>("global_map.position_y", -2.0);
    // Cells at the very edge of the local window have only just come into view
    // and carry the least evidence; do not push them out to the global map.
    global_margin_ = declare_parameter<int>("global_map.border_margin_cells", 3);
    anchor_variance_ = declare_parameter<double>("global_map.anchor_variance", 0.0016);
    // Round 2: nothing is INTEGRATED until the z datum has settled. Measured:
    // MOLA-LO emits a spurious -0.47 m z transient in its first second, the
    // EKF inherits ~-0.41 via its differential-z input, and every cell
    // measured in that window carries the corrupted datum (r=0.94-0.97
    // between anchored-cell error and EKF error at measurement time). Those
    // cells then anchor, the rover later stands on them, and /odom_terrain
    // asserts the corruption back into the filter. Holding INTEGRATION (not
    // just the anchor copy: the local map would still hoard poisoned cells
    // and dump them wholesale when the hold lifts -- tried, measured, worse)
    // for settle_delay after the first pose skips the whole bringup
    // transient; whatever datum remains afterwards is constant, and a
    // constant datum is all a relative odom frame needs.
    settle_delay_ = declare_parameter<double>("global_map.settle_delay", 10.0);
    if (global_enabled_) {
      global_map_.setFrameId(map_frame_);
      global_map_.setGeometry(
        grid_map::Length(g_len_x, g_len_y), g_res, grid_map::Position(g_pos_x, g_pos_y));
      global_map_.add("elevation");
      global_map_.add("variance");
      global_map_.add("time");
      global_map_.setBasicLayers({"elevation", "variance"});
      global_map_.clearAll();
      global_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(
        "elevation_map_global", rclcpp::QoS(1).transient_local());
      RCLCPP_INFO(
        get_logger(), "global map %.0f x %.0f m at %.2f m/cell centred on (%.1f, %.1f)",
        g_len_x, g_len_y, g_res, g_pos_x, g_pos_y);
    }

    declareSources();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    pub_ = create_publisher<grid_map_msgs::msg::GridMap>(
      "elevation_map", rclcpp::QoS(1).transient_local());

    clear_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_map",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        // This runs on the default callback group while the sensor callbacks
        // (reentrant groups, other threads) may be writing the same layer
        // matrices: clearing without the lock is a data race.
        std::lock_guard<std::mutex> lock(map_mutex_);
        map_.clearAll();
        map_["n_points"].setZero();
        res->success = true;
        res->message = "cleared";
      });

    // All timers live in their own mutually exclusive group, spun by a
    // dedicated single-threaded executor (timer_thread_), NOT by the main
    // multi-threaded executor. Round-1 evidence: with several perpetually
    // ready timers sharing a group under heavy subscription traffic, the
    // Jazzy MultiThreadedExecutor dispatches them grossly unfairly
    // (ros2/rclcpp#2645, open upstream) -- the first-created timers here got
    // ZERO dispatches for minutes (move/publish dead) while later ones ran.
    // A private executor makes their dispatch independent of both the
    // subscription load and that bug. Semantics are unchanged: these
    // callbacks already serialised with each other in the default group.
    timer_group_ = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive,
      /*automatically_add_to_executor_with_node=*/false);
    move_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / move_rate),
      std::bind(&ElevationMappingNode::followRobot, this), timer_group_);
    publish_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      std::bind(&ElevationMappingNode::publishMap, this), timer_group_);
    if (terrain_z_enabled_) {
      terrain_pub_ = create_publisher<nav_msgs::msg::Odometry>(
        "odom_terrain", rclcpp::QoS(10));
      terrain_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / terrain_rate),
        std::bind(&ElevationMappingNode::publishTerrainZ, this), timer_group_);
    }
    if (global_enabled_) {
      global_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / global_publish_rate),
        std::bind(&ElevationMappingNode::publishGlobalMap, this), timer_group_);
    }
    stats_timer_ = create_wall_timer(
      std::chrono::seconds(10),
      std::bind(&ElevationMappingNode::reportStats, this), timer_group_);

    // DIAG (round 2): per-cell attribution of terrain-z bias. When
    // ELEV_DIAG_DIR is set, every global-map anchor event and every terrain-z
    // assertion is appended to CSVs there. Only ever written from the timer
    // thread.
    if (const char * d = std::getenv("ELEV_DIAG_DIR")) {
      diag_anchors_.open(std::string(d) + "/anchors.csv");
      diag_anchors_ << "t_now,cell_x,cell_y,e,v,t_meas,first,robot_x,robot_y,robot_z,dist\n";
      diag_assert_.open(std::string(d) + "/assert.csv");
      diag_assert_ <<
        "t,n,mean,p90,max,min,var_spread,filter_z,claimed,suspension,n_wheels\n";
    }

    timer_exec_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    timer_exec_->add_callback_group(timer_group_, get_node_base_interface());
    timer_thread_ = std::thread([this]() {timer_exec_->spin();});

    RCLCPP_INFO(
      get_logger(), "%.1f x %.1f m at %.3f m/cell in '%s', following '%s'",
      len_x, len_y, resolution_, map_frame_.c_str(), robot_frame_.c_str());
  }

  /// Stop and join the private timer executor.
  ///
  /// Mandatory, not tidiness: timer_thread_ captures `this` and calls back into
  /// members, so it must be joined before any of them are destroyed. Without
  /// the join, shutdown races a live timer against half-destructed maps.
  ~ElevationMappingNode() override
  {
    timer_exec_->cancel();
    if (timer_thread_.joinable()) {timer_thread_.join();}
  }

private:
  /// Read the `sources` list and wire up one subscription set per entry.
  ///
  /// Sources are declared dynamically from a name list rather than hard-coded,
  /// so adding a camera is a YAML change. A source with no topic is skipped
  /// with a warning instead of aborting: losing one sensor should degrade the
  /// map, not prevent the node from starting.
  void declareSources()
  {
    const auto names = declare_parameter<std::vector<std::string>>(
      "sources", std::vector<std::string>{});
    for (const auto & n : names) {
      InputSource s;
      s.name = n;
      s.topic = declare_parameter<std::string>("source." + n + ".topic", "");
      const auto model = declare_parameter<std::string>("source." + n + ".model", "laser");
      s.min_range = declare_parameter<double>("source." + n + ".min_range", 0.3);
      s.max_range = declare_parameter<double>("source." + n + ".max_range", 20.0);
      s.decimation = declare_parameter<int>("source." + n + ".decimation", 1);
      s.noise.kind = (model == "depth") ? NoiseModel::Kind::Depth : NoiseModel::Kind::Laser;
      s.noise.lateral_factor =
        declare_parameter<double>("source." + n + ".lateral_factor", s.noise.lateral_factor);
      s.info_topic = declare_parameter<std::string>("source." + n + ".info_topic", "");
      s.is_depth_image = !s.info_topic.empty();
      if (s.topic.empty()) {
        RCLCPP_WARN(get_logger(), "source '%s' has no topic, skipping", n.c_str());
        continue;
      }
      sources_.push_back(std::move(s));
    }

    rclcpp::QoS qos(rclcpp::KeepLast(2));
    qos.best_effort();

    // One MUTUALLY EXCLUSIVE callback group per source: different sources run
    // in parallel on the multi-threaded executor, but a source never runs
    // concurrently with itself. These groups used to be Reentrant, and that
    // was the liveness bug of round 1: two callbacks of the same source only
    // serialise on map_mutex_ anyway, so reentrancy bought nothing -- but it
    // let every arriving message claim an executor thread and park it on the
    // mutex. Measured under load: ~30 of the 32 pool threads blocked on
    // map_mutex_ continuously (individual waits up to 6.5 s), no thread left
    // to dispatch the map timers, and the map itself seconds stale. With one
    // in-flight callback per source the backlog waits in the DDS queue
    // instead (best-effort KeepLast(2): stale data is dropped, which is what
    // a robot-centric map wants).
    for (auto & s : sources_) {
      const std::string name = s.name;
      auto opts = rclcpp::SubscriptionOptions();
      opts.callback_group =
        create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      if (s.is_depth_image) {
        s.info_sub = create_subscription<sensor_msgs::msg::CameraInfo>(
          s.info_topic, rclcpp::QoS(1),
          [this, name](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
            for (auto & src : sources_) {
              if (src.name != name) {continue;}
              src.fx = msg->k[0]; src.cx = msg->k[2];
              src.fy = msg->k[4]; src.cy = msg->k[5];
              src.have_info = src.fx > 1e-6 && src.fy > 1e-6;
              return;
            }
          });
        s.depth_sub = create_subscription<sensor_msgs::msg::Image>(
          s.topic, qos,
          [this, name](const sensor_msgs::msg::Image::ConstSharedPtr msg) {
            for (auto & src : sources_) {
              if (src.name == name) {integrateDepth(msg, src); return;}
            }
          }, opts);
      } else {
        s.sub = create_subscription<sensor_msgs::msg::PointCloud2>(
          s.topic, qos,
          [this, name](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
            for (auto & src : sources_) {
              if (src.name == name) {integrate(msg, src); return;}
            }
          }, opts);
      }
      RCLCPP_INFO(
        get_logger(), "source '%s' on %s (%s%s, %.2f-%.2f m, 1/%d)",
        s.name.c_str(), s.topic.c_str(),
        s.noise.kind == NoiseModel::Kind::Depth ? "depth" : "laser",
        s.is_depth_image ? " image" : " cloud",
        s.min_range, s.max_range, s.decimation);
    }
  }

  /// Acquire map_mutex_ while measuring how long the wait took.
  ///
  /// DIAG instrumentation (round 1), kept in place because contention on this
  /// mutex is the failure mode this node has actually suffered: when the map
  /// goes stale, the wait statistics in reportStats() say immediately whether
  /// it is contention or a starved executor. Returns the lock by value, so
  /// callers scope it exactly as they would a plain unique_lock.
  std::unique_lock<std::mutex> timedLock()
  {
    const auto t0 = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lock(map_mutex_);
    const auto w = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now() - t0).count());
    lock_wait_ns_.fetch_add(w, std::memory_order_relaxed);
    uint64_t prev = lock_wait_max_ns_.load(std::memory_order_relaxed);
    while (w > prev &&
      !lock_wait_max_ns_.compare_exchange_weak(prev, w, std::memory_order_relaxed)) {}
    return lock;
  }

  /// Shift the window with the robot, and release the datum settle hold.
  ///
  /// move() slides the circular buffer and NaN-clears only the strip that
  /// scrolled in, so this is O(cells cleared) rather than O(map) -- that is
  /// what makes a robot-centric map affordable.
  ///
  /// Also the node's liveness gate: this is the only place have_pose_ is set,
  /// so every other callback is inert until TF has produced one robot pose.
  void followRobot()
  {
    move_fires_.fetch_add(1, std::memory_order_relaxed);
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }
    {
      auto lock = timedLock();
      map_.move(grid_map::Position(tf.transform.translation.x, tf.transform.translation.y));
    }
    // Timer-thread-only state, for the DIAG anchor log and the settle hold.
    last_robot_x_ = tf.transform.translation.x;
    last_robot_y_ = tf.transform.translation.y;
    last_robot_z_ = tf.transform.translation.z;
    const double t_now = now().seconds();
    if (first_pose_t_ < 0.0) {first_pose_t_ = t_now;}
    if (!datum_settled_.load(std::memory_order_relaxed) &&
      t_now - first_pose_t_ >= settle_delay_)
    {
      RCLCPP_INFO(
        get_logger(), "datum settle hold released %.1f s after first pose",
        settle_delay_);
      datum_settled_.store(true, std::memory_order_relaxed);
    }
    have_pose_ = true;
  }

  /// Integrate one point cloud into the local map.
  ///
  /// Runs on `src`'s own mutually exclusive callback group, so it is never
  /// concurrent with itself for the same source, and freely concurrent with
  /// other sources.
  ///
  /// Transform lookup uses the CLOUD'S stamp with a short timeout, not the
  /// latest transform: a scan taken 100 ms ago belongs where the robot was
  /// then, and using the current pose would smear every sweep along the
  /// direction of travel. A lookup failure drops the cloud rather than falling
  /// back to the latest pose, for exactly that reason.
  void integrate(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud,
    InputSource & src)
  {
    if (!have_pose_ || !datum_settled_.load(std::memory_order_relaxed)) {return;}

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(
        map_frame_, cloud->header.frame_id, cloud->header.stamp,
        rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException &) {
      return;
    }
    const Eigen::Isometry3d T = tf2::transformToEigen(tf);
    const Eigen::Matrix3d R = T.linear();
    const double stamp = rclcpp::Time(cloud->header.stamp).seconds();

    sensor_msgs::PointCloud2ConstIterator<float> ix(*cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(*cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iz(*cloud, "z");

    const double min_sq = src.min_range * src.min_range;
    const double max_sq = src.max_range * src.max_range;
    int counter = 0;

    // Phase 1, WITHOUT the lock: filter, transform and run the noise model.
    // None of it touches the map, and it is the expensive part -- the 3x3
    // products in varianceZ over ~200k points/s were being run inside the
    // lock, which kept map_mutex_ busy most of the wall clock (measured
    // ~30-50 ms of hold per depth image) and starved the map timers down to
    // ~4 lock acquisitions per second between the four of them.
    src.scratch.clear();
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      if (++counter % src.decimation) {continue;}
      const float x = *ix, y = *iy, z = *iz;
      // The lidar returns inf on ~93% of its rays (it points at the sky).
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {continue;}

      const Eigen::Vector3d p_s(x, y, z);
      const double r_sq = p_s.squaredNorm();
      if (r_sq < min_sq || r_sq > max_sq) {continue;}

      const Eigen::Vector3d p_m = T * p_s;
      const double var = src.noise.varianceZ(p_s, R) + pose_variance_;
      src.scratch.push_back(
        {p_m.x(), p_m.y(), static_cast<float>(p_m.z()), static_cast<float>(var)});
    }

    // Phase 2, with the lock: bin and fuse. getIndex must stay inside (the
    // map position moves under this same lock).
    fuseScratch(stamp, src);
  }

  /// Phase 2 of both integration paths: bin `src.scratch` into cells and fuse.
  ///
  /// This is the ONLY part of integration that holds map_mutex_, and the only
  /// part that has to: getIndex() must be evaluated under the same lock as the
  /// fusion, because followRobot() moves the map's position and an index
  /// computed against the old origin would be written to the wrong cell.
  ///
  /// Caches the layer matrices first: GridMap::at(layer, idx) does a string
  /// lookup on every call, which at hundreds of thousands of points per cloud
  /// is the difference between keeping up and not.
  void fuseScratch(double stamp, InputSource & src)
  {
    auto lock = timedLock();
    grid_map::Matrix & E = map_["elevation"];
    grid_map::Matrix & V = map_["variance"];
    grid_map::Matrix & N = map_["n_points"];
    grid_map::Matrix & T_ = map_["time"];
    for (const Measured & m : src.scratch) {
      grid_map::Index idx;
      if (!map_.getIndex(grid_map::Position(m.x, m.y), idx)) {continue;}
      fuse(E(idx(0), idx(1)), V(idx(0), idx(1)), N(idx(0), idx(1)), T_(idx(0), idx(1)),
        m.z, m.var, stamp, src);
    }
  }

  /// Project a depth image straight into the map, skipping the point cloud.
  ///
  /// Transporting the image and expanding it here costs 8x less bandwidth than
  /// shipping a point cloud that this node would immediately decimate:
  /// measured, the two camera clouds were 195 of 218 MB/s and 92% of those
  /// points were discarded on arrival.
  ///
  /// Decimation is per AXIS here and per point in integrate(), so the same
  /// `decimation` value thins an image quadratically and a cloud linearly.
  /// That is intentional -- it preserves the image's spatial coverage instead
  /// of stripping whole rows -- but it means the two paths are not comparable
  /// at equal settings.
  void integrateDepth(
    const sensor_msgs::msg::Image::ConstSharedPtr & img,
    InputSource & src)
  {
    if (!have_pose_ || !src.have_info ||
      !datum_settled_.load(std::memory_order_relaxed)) {return;}
    const bool is_float = (img->encoding == "32FC1");
    const bool is_u16 = (img->encoding == "16UC1");
    if (!is_float && !is_u16) {
      RCLCPP_WARN_ONCE(
        get_logger(), "source '%s': unsupported depth encoding '%s'",
        src.name.c_str(), img->encoding.c_str());
      return;
    }

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(
        map_frame_, img->header.frame_id, img->header.stamp,
        rclcpp::Duration::from_seconds(0.05));
    } catch (const tf2::TransformException &) {
      return;
    }
    const Eigen::Isometry3d T = tf2::transformToEigen(tf);
    const Eigen::Matrix3d R = T.linear();
    const double stamp = rclcpp::Time(img->header.stamp).seconds();

    const int step = std::max(1, src.decimation);
    const auto W = static_cast<int>(img->width);
    const auto H = static_cast<int>(img->height);

    // Same two-phase split as integrate(): all the per-pixel work happens
    // outside the lock, only binning and fusing inside.
    src.scratch.clear();
    for (int v = 0; v < H; v += step) {
      const uint8_t * row = img->data.data() + static_cast<size_t>(v) * img->step;
      for (int u = 0; u < W; u += step) {
        double d;
        if (is_float) {
          float f;
          std::memcpy(&f, row + static_cast<size_t>(u) * 4, sizeof(float));
          d = f;
        } else {
          uint16_t q;
          std::memcpy(&q, row + static_cast<size_t>(u) * 2, sizeof(uint16_t));
          d = q * 1e-3;                       // 16UC1 is millimetres
        }
        if (!std::isfinite(d) || d < src.min_range || d > src.max_range) {continue;}

        // Optical frame: x right, y down, z forward.
        const Eigen::Vector3d p_s(
          (u - src.cx) * d / src.fx,
          (v - src.cy) * d / src.fy,
          d);
        const Eigen::Vector3d p_m = T * p_s;
        const double var = src.noise.varianceZ(p_s, R) + pose_variance_;
        src.scratch.push_back(
          {p_m.x(), p_m.y(), static_cast<float>(p_m.z()), static_cast<float>(var)});
      }
    }

    fuseScratch(stamp, src);
  }

  /// Fuse one measurement into one cell. The safety-critical function of the
  /// node: everything else exists to feed it.
  ///
  /// Cell state is passed by reference rather than by index so the caller keeps
  /// its cached layer matrices; `e`, `v`, `n` and `t` are that cell's
  /// elevation, variance, observation count and last-update time, all updated
  /// in place. Called with map_mutex_ held.
  ///
  /// Three outcomes, in order: seed an unobserved cell, handle a measurement
  /// the Mahalanobis gate rejects (asymmetrically -- see below), or run the
  /// ordinary scalar Kalman update.
  void fuse(
    float & e, float & v, float & n, float & t,
    float z, double var, double stamp, InputSource & src)
  {
    ++src.seen;

    // Unobserved cell: adopt the measurement wholesale. There is nothing to be
    // consistent with, so the gate below would be meaningless here.
    if (n < 1.0f || !std::isfinite(e)) {
      e = z; v = static_cast<float>(var); n = 1.0f; t = static_cast<float>(stamp);
      ++src.accepted;
      return;
    }

    // Mahalanobis gate: is this measurement consistent with what the cell
    // already believes, given BOTH uncertainties? Normalising by the combined
    // sigma is what lets a well-observed cell be sceptical while a freshly
    // seeded one stays open to correction.
    const double d = static_cast<double>(z) - static_cast<double>(e);
    const double sigma = std::sqrt(static_cast<double>(v) + var);
    if (sigma > 1e-9 && std::abs(d) / sigma > mahalanobis_) {
      if (d > 0.0) {
        // Higher than believed. Taking it outright was wrong: with thousands of
        // measurements per cell, every noise spike raised the surface and no
        // lower measurement could ever bring it back, so cells converged to the
        // MAXIMUM observed height rather than the mean. The map grew bumps that
        // were not there.
        //
        // A raise now has to be confirmed. The first high outlier only widens
        // the variance, which makes the gate more permissive; if the terrain
        // really is higher, the next measurements agree and the ordinary Kalman
        // update below carries the cell up within a few frames. A lone spike
        // decays away instead.
        v = static_cast<float>(std::min(
            static_cast<double>(v) + multi_height_noise_, max_variance_));
        // A genuinely new obstacle, seen well after the last update, is a
        // different case from a spike inside one sweep: re-seed on that.
        if (stamp - static_cast<double>(t) > scanning_duration_ &&
          var < min_variance_ * 4.0)
        {
          e = z; v = static_cast<float>(var); n = 1.0f;
          t = static_cast<float>(stamp);
          ++src.accepted;
        } else {
          ++src.rejected;
        }
      } else {
        // Lower than believed: could be a gap seen through, could be noise.
        // Do not lower the surface on one disagreeing measurement; widen the
        // variance so repeated evidence can eventually win.
        v = static_cast<float>(std::min(
            static_cast<double>(v) + multi_height_noise_, max_variance_));
        ++src.rejected;
      }
      return;
    }

    // Scalar Kalman update: inverse-variance weighted mean, with the posterior
    // variance clamped. The min_variance floor is the important half -- without
    // it the variance collapses towards zero after enough observations and the
    // gate above starts rejecting every honest measurement the moment the
    // robot's pose shifts. See the min_variance parameter comment.
    const double vv = static_cast<double>(v);
    e = static_cast<float>((vv * z + var * e) / (vv + var));
    v = static_cast<float>(std::clamp((vv * var) / (vv + var), min_variance_, max_variance_));
    n += 1.0f;
    t = static_cast<float>(stamp);
    ++src.accepted;
  }

  /// Publish the local map.
  ///
  /// Serialisation happens INSIDE the lock, unlike publishGlobalMap(): sensor
  /// threads write map_ continuously, so converting it unlocked would read
  /// layers mid-update. The lock is released before publish() itself, which is
  /// the expensive part and touches nothing shared.
  void publishMap()
  {
    publish_fires_.fetch_add(1, std::memory_order_relaxed);
    if (!have_pose_) {return;}
    std::unique_ptr<grid_map_msgs::msg::GridMap> msg;
    {
      auto lock = timedLock();
      map_.setTimestamp(now().nanoseconds());
      msg = grid_map::GridMapRosConverter::toMessage(map_);
    }
    pub_->publish(std::move(*msg));

  }

  /// Fold the local window into the global map and publish it.
  ///
  /// Deliberately on its own, much slower timer. Accumulating 22.5k local cells
  /// and serialising a 360k-cell message is expensive, and this executor also
  /// runs the point-cloud callbacks: doing it at the local map's rate starved
  /// the lidar down from 9.2 Hz to 3.5 Hz, which tripled the motion between
  /// scans and brought the ICP drift straight back. A map you look at does not
  /// need the rate of a map you plan on.
  ///
  /// Only accumulateGlobal() takes the lock -- it reads map_, which the sensor
  /// threads write. The serialisation below is unlocked because global_map_ is
  /// timer-thread-only; see the concurrency notes at the top of the file.
  void publishGlobalMap()
  {
    global_fires_.fetch_add(1, std::memory_order_relaxed);
    if (!have_pose_ || !global_enabled_) {return;}
    {
      auto lock = timedLock();
      accumulateGlobal();
    }
    global_map_.setTimestamp(now().nanoseconds());
    auto gmsg = grid_map::GridMapRosConverter::toMessage(global_map_);
    global_pub_->publish(std::move(*gmsg));
  }

  /// Fold the local window into the world-fixed grid, keeping whichever
  /// estimate is more certain. Lower variance wins rather than newest-wins: a
  /// cell measured from 1 m away should not be overwritten by the same cell
  /// glimpsed from 7 m as the rover drives off.
  ///
  /// Caller must hold map_mutex_ (it reads the local map's layers).
  void accumulateGlobal()
  {
    // Redundant with the integration hold (nothing can be in the local map
    // before the datum settles), kept as a cheap belt-and-braces.
    if (!datum_settled_.load(std::memory_order_relaxed)) {return;}
    const grid_map::Matrix & E = map_["elevation"];
    const grid_map::Matrix & V = map_["variance"];
    const grid_map::Matrix & T = map_["time"];
    grid_map::Matrix & GE = global_map_["elevation"];
    grid_map::Matrix & GV = global_map_["variance"];
    grid_map::Matrix & GT = global_map_["time"];
    const grid_map::Size size = map_.getSize();

    for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
      const grid_map::Index i = *it;
      if (i(0) < global_margin_ || i(1) < global_margin_ ||
        i(0) >= size(0) - global_margin_ || i(1) >= size(1) - global_margin_)
      {
        continue;
      }
      const float e = E(i(0), i(1));
      if (!std::isfinite(e)) {continue;}

      grid_map::Position p;
      if (!map_.getPosition(i, p)) {continue;}
      grid_map::Index gi;
      if (!global_map_.getIndex(p, gi)) {continue;}

      const float v = V(i(0), i(1));
      float & ge = GE(gi(0), gi(1));
      float & gv = GV(gi(0), gi(1));

      // Once a cell is well observed it is FROZEN. "Lowest variance wins" was
      // the obvious rule and it quietly defeated the whole mechanism: coming
      // back to an area means driving over it, and a close-range measurement
      // always has lower variance than the one taken from 5 m away on the first
      // pass. So every return overwrote the reference with the drifted value,
      // the disagreement was zero by construction, and nothing was corrected.
      //
      // The global map is an anchor, not a running average. The first good look
      // at a patch is what later visits are measured against.
      const bool empty = !std::isfinite(ge);
      const bool settled = !empty && gv <= static_cast<float>(anchor_variance_);
      if (empty || (!settled && v < gv)) {
        ge = e;
        gv = v;
        GT(gi(0), gi(1)) = T(i(0), i(1));
        if (diag_anchors_.is_open()) {
          const double dx = p.x() - last_robot_x_, dy = p.y() - last_robot_y_;
          diag_anchors_ << now().seconds() << ',' << p.x() << ',' << p.y() << ','
                        << e << ',' << v << ',' << T(i(0), i(1)) << ','
                        << (empty ? 1 : 0) << ',' << last_robot_x_ << ','
                        << last_robot_y_ << ',' << last_robot_z_ << ','
                        << std::sqrt(dx * dx + dy * dy) << '\n';
        }
      }
    }
    if (diag_anchors_.is_open()) {diag_anchors_.flush();}
  }

  /// Height of the robot implied by the terrain it is standing on, published as
  /// an absolute z observation for the state estimator.
  ///
  /// This is the loop that closes drift in z: the map records the ground, the
  /// rover later stands on that same ground, and the disagreement is the drift
  /// accumulated in between. Everything here is arranged so the comparison
  /// cannot degenerate into the estimate checking itself -- the age filter, the
  /// use of the global rather than the local map, and the settle hold all serve
  /// that one requirement.
  ///
  /// Publishes nothing at all when the evidence is thin (see terrain_min_cells).
  /// Silence is the correct output: robot_localization treats a missing message
  /// as no information, whereas a guessed one is indistinguishable from a real
  /// observation.
  void publishTerrainZ()
  {
    terrain_fires_.fetch_add(1, std::memory_order_relaxed);
    // Reads the GLOBAL map (see below), so it needs it to exist: without this
    // guard, terrain_z.enabled + global_map.enabled=false dereferences layers
    // that were never created.
    if (!have_pose_ || !terrain_z_enabled_ || !global_enabled_) {return;}

    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(map_frame_, robot_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }
    const grid_map::Position centre(tf.transform.translation.x, tf.transform.translation.y);
    const double now_s = rclcpp::Time(tf.header.stamp).seconds();

    // Disc mean around the robot. A per-wheel "highest aged cell in the
    // wheel's footprint patch" estimator was tried in round 2 and measurably
    // failed: with 0.10 m cells, rocks adjacent to (not under) a wheel land
    // in its patch and the max over-reads the contact plane by the rock
    // height -- observed as +-0.4 m yanks on the filter at the rocky spawn.
    // The disc mean under-reads by the local relief (~-0.07 m measured), but
    // that offset is CONSTANT, and a constant offset is invisible to a
    // relative odom frame; what corrupts the estimate is a datum that MOVES,
    // which the settle hold above eliminates.
    double sum = 0.0, sum_sq = 0.0;
    size_t n = 0;
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      // The GLOBAL map, not the local window. The local one is robot-centric
      // and clears whatever scrolls out behind, so on returning to an area it
      // has forgotten the old ground and simply re-maps it from the current,
      // already-drifted z -- the reference then agrees with the drift and
      // corrects nothing, which is exactly what "fine while driving, sunk on
      // the way back" looks like. The global map is world-fixed and keeps the
      // height it recorded minutes ago, so the disagreement on return is the
      // whole accumulated drift.
      const grid_map::Matrix & E = global_map_["elevation"];
      const grid_map::Matrix & T_ = global_map_["time"];
      for (grid_map::CircleIterator it(global_map_, centre, terrain_radius_);
        !it.isPastEnd(); ++it)
      {
        const grid_map::Index i = *it;
        const float e = E(i(0), i(1));
        const float t = T_(i(0), i(1));
        if (!std::isfinite(e) || !std::isfinite(t)) {continue;}
        // Only ground recorded before the rover got here. Reading a cell it is
        // measuring right now would just compare the estimate against itself.
        if (now_s - static_cast<double>(t) < terrain_min_age_) {continue;}
        sum += e;
        sum_sq += static_cast<double>(e) * e;
        ++n;
      }
    }

    // Too little settled ground underneath (virgin terrain, or a patch only
    // just observed): say nothing rather than guess.
    if (n < static_cast<size_t>(terrain_min_cells_)) {return;}

    const double mean = sum / n;
    const double var_spread = std::max(0.0, sum_sq / n - mean * mean);

    // base_footprint is rigid with respect to base_link, so it does not know
    // where the wheels actually are. What rests on the terrain is the mean
    // wheel contact; measuring the suspension offset from tf states the
    // constraint about the right quantity (identically zero on this URDF's
    // rigid suspension -- verified, 4 wheels found -- but articulated
    // suspensions need it).
    double suspension_offset = 0.0;
    size_t n_wheels = 0;
    for (const auto & wf : terrain_wheel_frames_) {
      try {
        const auto wtf = tf_buffer_->lookupTransform(robot_frame_, wf, tf2::TimePointZero);
        suspension_offset += wtf.transform.translation.z - terrain_wheel_radius_;
        ++n_wheels;
      } catch (const tf2::TransformException &) {
        // one wheel missing is survivable; the mean over the rest still holds
      }
    }
    if (n_wheels > 0) {suspension_offset /= static_cast<double>(n_wheels);}

    publishTerrainMsg(
      tf, mean - suspension_offset, var_spread, n, suspension_offset, n_wheels,
      now_s);
  }

  /// Emit the terrain-z observation, and report how far the filter is from it.
  ///
  /// An Odometry message carrying ONE usable number: pose.position.z. Every
  /// other axis is given a variance of 1e6 so robot_localization ignores it;
  /// the identity orientation is a placeholder, not a claim about attitude.
  /// Odometry is used rather than a narrower type because that is what
  /// robot_localization consumes for absolute pose inputs.
  void publishTerrainMsg(
    const geometry_msgs::msg::TransformStamped & tf,
    double claimed, double var_spread, size_t n_cells,
    double suspension, size_t n_wheels, double now_s)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = tf.header.stamp;
    msg.header.frame_id = map_frame_;
    msg.child_frame_id = robot_frame_;
    msg.pose.pose.position.z = claimed;
    msg.pose.pose.orientation.w = 1.0;
    for (auto & c : msg.pose.covariance) {c = 0.0;}
    const double big = 1.0e6;
    msg.pose.covariance[0] = big;    // x
    msg.pose.covariance[7] = big;    // y
    // Less coplanar wheel contacts (or rougher ground) mean a weaker
    // statement about where base_footprint actually is.
    msg.pose.covariance[14] = var_spread + terrain_extra_var_;
    msg.pose.covariance[21] = big;   // roll
    msg.pose.covariance[28] = big;   // pitch
    msg.pose.covariance[35] = big;   // yaw
    terrain_pub_->publish(msg);

    // Say out loud what the constraint is asking for, so a correction that
    // never arrives can be told apart from one that was never requested.
    const double actual = tf.transform.translation.z;
    terrain_err_sum_ += claimed - actual;
    ++terrain_err_n_;
    if (terrain_err_n_ >= 25) {
      RCLCPP_INFO(
        get_logger(),
        "terrain z: map says %+.3f, filter says %+.3f, mean gap %+.3f m "
        "(%zu cells, suspension %+.3f from %zu wheels)",
        claimed, actual, terrain_err_sum_ / terrain_err_n_, n_cells, suspension,
        n_wheels);
      terrain_err_sum_ = 0.0;
      terrain_err_n_ = 0;
    }

    if (diag_assert_.is_open()) {
      diag_assert_ << now_s << ',' << n_cells << ',' << claimed << ",nan,nan,nan,"
                   << var_spread << ',' << actual << ',' << claimed << ','
                   << suspension << ',' << n_wheels << '\n';
      diag_assert_.flush();
    }
  }

  /// Ten-second health line. The node's main operational instrument: it is what
  /// tells an operator whether the map is being starved, contended, or quietly
  /// rejecting everything it is told.
  void reportStats()
  {
    // DIAG (round 1): entry counts per timer callback since the last report,
    // counted BEFORE any early-out or lock, plus map_mutex_ wait statistics.
    // Frozen counters while this line keeps printing = the executor stopped
    // dispatching the timer; large lock waits = mutex contention.
    RCLCPP_INFO(
      get_logger(),
      "DIAG timers/10s: move=%u publish=%u global=%u terrain=%u | "
      "lock wait sum %.1f ms max %.2f ms",
      move_fires_.exchange(0), publish_fires_.exchange(0),
      global_fires_.exchange(0), terrain_fires_.exchange(0),
      lock_wait_ns_.exchange(0) / 1e6, lock_wait_max_ns_.exchange(0) / 1e6);
    // A steady rejection rate above ~20% means min_variance is too small: the
    // map has become overconfident and is refusing honest measurements.
    for (auto & s : sources_) {
      if (s.seen == 0) {
        RCLCPP_WARN(get_logger(), "source '%s': no points", s.name.c_str());
        continue;
      }
      RCLCPP_INFO(
        get_logger(), "source '%s': %zu points, %.1f%% rejected by the gate",
        s.name.c_str(), s.seen, 100.0 * s.rejected / s.seen);
      s.seen = s.accepted = s.rejected = 0;
    }
    size_t valid = 0;
    std::lock_guard<std::mutex> lock(map_mutex_);
    for (grid_map::GridMapIterator it(map_); !it.isPastEnd(); ++it) {
      if (map_.isValid(*it, "elevation")) {++valid;}
    }
    const size_t total = map_.getSize().prod();
    RCLCPP_INFO(
      get_logger(), "map: %zu/%zu cells observed (%.1f%%)",
      valid, total, 100.0 * valid / std::max<size_t>(1, total));
  }

  grid_map::GridMap map_;
  grid_map::GridMap global_map_;
  bool global_enabled_{true};
  int global_margin_{3};
  double anchor_variance_{0.0016};
  std::string map_frame_, robot_frame_;
  double resolution_{0.08};
  double min_variance_, max_variance_, mahalanobis_;
  double multi_height_noise_, pose_variance_, scanning_duration_;
  std::atomic<bool> have_pose_{false};
  bool terrain_z_enabled_{true};
  double terrain_min_age_{5.0}, terrain_radius_{0.45}, terrain_extra_var_{0.0025};
  int terrain_min_cells_{12};
  double terrain_wheel_radius_{0.1225};
  double settle_delay_{10.0};
  double first_pose_t_{-1.0};            // timer-thread only
  std::atomic<bool> datum_settled_{false};
  std::vector<std::string> terrain_wheel_frames_;
  double terrain_err_sum_{0.0};
  size_t terrain_err_n_{0};
  // Timer-thread-only (written by followRobot, read by the DIAG writers).
  double last_robot_x_{0.0}, last_robot_y_{0.0}, last_robot_z_{0.0};
  std::ofstream diag_anchors_, diag_assert_;
  std::mutex map_mutex_;
  std::vector<InputSource> sources_;

  // DIAG instrumentation (round 1).
  std::atomic<uint32_t> move_fires_{0}, publish_fires_{0}, global_fires_{0},
    terrain_fires_{0};
  std::atomic<uint64_t> lock_wait_ns_{0}, lock_wait_max_ns_{0};

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub_, global_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_srv_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr terrain_pub_;
  rclcpp::TimerBase::SharedPtr move_timer_, publish_timer_, global_timer_,
    terrain_timer_, stats_timer_;
  rclcpp::CallbackGroup::SharedPtr timer_group_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> timer_exec_;
  std::thread timer_thread_;
};

}  // namespace swerve_terrain

// MultiThreadedExecutor so the sensor sources integrate in parallel: one
// mutually exclusive callback group per source (see declareSources) turns the
// thread pool into per-source concurrency without letting a source race itself.
//
// It does NOT dispatch the timers. They live in timer_group_, which the node
// spins on its own thread; see the concurrency notes at the top of this file.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<swerve_terrain::ElevationMappingNode>();
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
