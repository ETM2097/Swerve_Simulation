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

// cloud_sanitizer -- conditions a raw PointCloud2 for the consumers downstream
// of it (MOLA-LO registration, the elevation mapper).
//
// Three jobs, all consequences of the lidar mounting and of what those
// consumers assume about their input:
//
//   1. Self-filtering. The hemispherical lidar is mounted INVERTED on a centre
//      mast, so it sees the rover's own body.
//   2. Rejecting non-finite and out-of-range points, which the consumers that
//      assume a dense cloud want.
//   3. Optionally synthesising a `ring` channel (see add_ring_field below).
//
// The body volume comes from the URDF, and every link is looked up through TF
// at cloud time, which means articulated parts are handled without special
// cases: the rockers as they travel, and an arm as it moves, in any pose.
// Adding the arm requires no change here as long as its collision geometry is
// primitives.
//
// ---------------------------------------------------------------------------
// ROS interface
// ---------------------------------------------------------------------------
// Subscribes
//   <input_topic>       sensor_msgs/PointCloud2  best effort, KeepLast(5)
//   /robot_description  std_msgs/String          transient local, KeepLast(1),
//                                                only when self_filter
// Publishes
//   <output_topic>      sensor_msgs/PointCloud2  reliable, KeepLast(5)
//
// Parameters
//   input_topic           (string, "points_in")
//   output_topic          (string, "points_out")
//   min_range             (double, 0.0 m)   0 disables the near gate
//   max_range             (double, 0.0 m)   0 disables the far gate
//   report_period         (double, 10.0 s)  0 disables the keep-rate log
//   self_filter           (bool,   true)
//   self_filter_margin    (double, 0.06 m)  inflation applied to every shape
//   preserve_organization (bool,   true)    see "Output layout"
//   add_ring_field        (bool,   false)
//   shadow_margin_points  (int,    2)
//
// Frames
//   All the geometry happens in the incoming cloud's own header.frame_id, and
//   the output keeps that header unchanged. TF is needed only from each URDF
//   collision link to that sensor frame, and only while self-filtering.
//
// Output layout
//   preserve_organization = true (the default) keeps height x width and writes
//   NaN into the x/y/z of every rejected point, with is_dense = false. Note
//   what that means: on the default path the non-finite points are REPLACED,
//   not removed, and the cloud keeps its original size. A consumer that cannot
//   cope with NaN must run with preserve_organization = false, which compacts
//   the cloud to 1 x n_kept and sets is_dense = true. Organisation is worth
//   keeping when the consumer needs scan lines, and worth dropping when not.
//
// Threading
//   Single-threaded spin (see main), so every callback is mutually exclusive
//   with every other and none of the member state needs a lock.
//
// Degraded behaviour -- this node never stops the pipeline:
//   no URDF yet           -> cloud passes through unfiltered, warning every 10 s
//   URDF unparseable      -> self filter stays off for the process lifetime
//   TF missing for a link -> that whole cloud passes through unfiltered
//   no x/y/z fields       -> message dropped, error logged once
//   unorganised input     -> add_ring_field ignored, warning logged once

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <urdf/model.h>

namespace swerve_terrain
{

/// Stateless per-cloud filter: nothing carries over between messages except
/// the URDF-derived shapes and the reporting counters.
class CloudSanitizerNode : public rclcpp::Node
{
public:
  CloudSanitizerNode()
  : Node("cloud_sanitizer")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "points_in");
    output_topic_ = declare_parameter<std::string>("output_topic", "points_out");
    min_range_ = declare_parameter<double>("min_range", 0.0);
    max_range_ = declare_parameter<double>("max_range", 0.0);   // 0 = no limit
    report_period_s_ = declare_parameter<double>("report_period", 10.0);

    self_filter_ = declare_parameter<bool>("self_filter", true);
    // Grown by the pose uncertainty of the links, not by the sensor's noise:
    // the shapes are exact, what is approximate is where they are.
    self_margin_ = declare_parameter<double>("self_filter_margin", 0.06);
    preserve_organization_ = declare_parameter<bool>("preserve_organization", true);

    // Synthesise a 'ring' channel from the row index.
    //
    // LOAM-family curvature filters compute curvature ALONG each laser
    // scan-line, so they need to know which beam produced each point.
    // mp2p_icp's FilterCurvature refuses outright without it:
    //   "this filter needs the input layer 'deskewed' to has a 'ring' channel"
    // Gazebo's gpu_lidar does not publish one, but it does not need to: the
    // cloud arrives ORGANISED at height x width = 96 x 360, where height is
    // the number of vertical beams. The row index IS the ring, so the channel
    // is not missing information, only a missing label.
    // This is what unlocks separating edges from surfaces, which is in turn
    // what stops ground points from swamping the registration and leaving
    // x, y and yaw unobserved.
    add_ring_field_ = declare_parameter<bool>("add_ring_field", false);

    // How many neighbours either side of a body return are also removed
    // to avoid the robot's shadow.
    //
    // The shapes are exact but the beam is not a ray: a return whose footprint
    // straddles the edge of the chassis reports a range somewhere between the
    // body and the ground behind it, so it lands just OUTSIDE the inflated
    // shape and survives the test. Those grazing returns are the ones that
    // produce a ring of phantom obstacles at the rover's own radius. Dilating
    // the cut along the scan line removes them; it is a per-column dilation,
    // so it costs a couple of azimuth bins and nothing in range.
    shadow_margin_ = declare_parameter<int>("shadow_margin_points", 2);

    // Best effort in: the cloud is high-rate and a dropped scan costs less than
    // a retransmit queue growing behind a sanitiser that cannot keep up.
    rclcpp::QoS sub_qos(rclcpp::KeepLast(5));
    sub_qos.best_effort();

    // Reliable out: this is deliberately NOT symmetric with the input. The
    // output rate equals the input rate, so the asymmetry is not about volume
    // -- it is that the consumers (registration, mapping) accumulate state from
    // every scan, and a silently dropped one shows up later as unexplained
    // drift rather than as an obvious gap.
    rclcpp::QoS pub_qos(rclcpp::KeepLast(5));
    pub_qos.reliable();

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, sub_qos,
      std::bind(&CloudSanitizerNode::onCloud, this, std::placeholders::_1));
    // If the URDF is not available, the node still works: it just does not self-filter.
    if (self_filter_) {
      tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

      // Latched: robot_state_publisher sends the description once, so a plain
      // subscription that starts late never sees it.
      rclcpp::QoS desc_qos(rclcpp::KeepLast(1));
      desc_qos.transient_local().reliable();
      desc_sub_ = create_subscription<std_msgs::msg::String>(
        "/robot_description", desc_qos,
        std::bind(&CloudSanitizerNode::onDescription, this, std::placeholders::_1));
    }

    RCLCPP_INFO(
      get_logger(), "sanitising %s -> %s (self_filter %s, margin %.2f m)",
      input_topic_.c_str(), output_topic_.c_str(),
      self_filter_ ? "on" : "off", self_margin_);
  }

private:
  enum class ShapeType { Box, Cylinder, Sphere };

  /// One URDF collision primitive, pre-inflated by self_filter_margin so the
  /// per-point test is a bare comparison with no arithmetic on the margin.
  /// Meshes are not represented: they are skipped with a warning in
  /// onDescription(), because an exact mesh test per point is far too
  /// expensive at this rate and an approximate one would silently over- or
  /// under-cut the cloud.
  struct BodyShape
  {
    std::string link;
    ShapeType type;
    double hx{0}, hy{0}, hz{0};     // box half extents, already inflated
    double radius{0}, half_len{0};  // cylinder / sphere, already inflated
    tf2::Transform link_T_shape;    // collision origin within its link
    double bound_radius{0};         // bounding sphere, for cheap rejection
  };

  /// Build the self-filtering shapes from the URDF. Effectively runs once:
  /// robot_state_publisher latches the description, and the early return makes
  /// a republished description a no-op rather than a duplicated shape list.
  ///
  /// A parse failure leaves shapes_ empty, which onCloud() treats as "not
  /// ready" and reports on a throttle -- the node keeps passing clouds through
  /// rather than blocking the pipeline on a malformed URDF.
  void onDescription(const std_msgs::msg::String::ConstSharedPtr & msg)
  {
    if (!shapes_.empty()) {return;}

    urdf::Model model;
    if (!model.initString(msg->data)) {
      RCLCPP_ERROR(get_logger(), "could not parse /robot_description; self filter disabled");
      return;
    }

    std::vector<urdf::LinkSharedPtr> links;
    model.getLinks(links);
    for (const auto & link : links) {
      for (const auto & col : link->collision_array) {
        if (!col || !col->geometry) {continue;}
        BodyShape s;
        s.link = link->name;

        const auto & o = col->origin;
        s.link_T_shape = tf2::Transform(
          tf2::Quaternion(o.rotation.x, o.rotation.y, o.rotation.z, o.rotation.w),
          tf2::Vector3(o.position.x, o.position.y, o.position.z));

        switch (col->geometry->type) {
          case urdf::Geometry::BOX: {
              const auto b = std::static_pointer_cast<urdf::Box>(col->geometry);
              s.type = ShapeType::Box;
              s.hx = b->dim.x / 2.0 + self_margin_;
              s.hy = b->dim.y / 2.0 + self_margin_;
              s.hz = b->dim.z / 2.0 + self_margin_;
              s.bound_radius = std::sqrt(s.hx * s.hx + s.hy * s.hy + s.hz * s.hz);
              break;
            }
          case urdf::Geometry::CYLINDER: {
              const auto c = std::static_pointer_cast<urdf::Cylinder>(col->geometry);
              s.type = ShapeType::Cylinder;
              s.radius = c->radius + self_margin_;
              s.half_len = c->length / 2.0 + self_margin_;
              s.bound_radius = std::sqrt(s.radius * s.radius + s.half_len * s.half_len);
              break;
            }
          case urdf::Geometry::SPHERE: {
              const auto sp = std::static_pointer_cast<urdf::Sphere>(col->geometry);
              s.type = ShapeType::Sphere;
              s.radius = sp->radius + self_margin_;
              s.bound_radius = s.radius;
              break;
            }
          default:
            RCLCPP_WARN(
              get_logger(), "link %s has a non primitive collision shape; not self filtered",
              link->name.c_str());
            continue;
        }
        shapes_.push_back(s);
      }
    }
    RCLCPP_INFO(
      get_logger(), "self filter built from URDF: %zu collision shapes", shapes_.size());
  }

  /// Resolve every shape's pose relative to the sensor, once per cloud.
  ///
  /// This is the whole reason the per-point test is affordable: one TF lookup
  /// per link per cloud, then a pure arithmetic test per point. Doing it the
  /// other way round would be hundreds of thousands of lookups per second.
  ///
  /// Tries the cloud's own stamp first (correct for a moving suspension) and
  /// falls back to the latest available transform. Returns false if even the
  /// fallback fails for any link, in which case the caller skips self-filtering
  /// for this cloud entirely -- filtering with a partial shape set would remove
  /// some of the body and leave the rest as phantom obstacles, which is worse
  /// than not filtering at all.
  bool buildTransforms(const std::string & sensor_frame, const rclcpp::Time & stamp)
  {
    shape_T_sensor_.clear();
    centre_in_sensor_.clear();
    shape_T_sensor_.reserve(shapes_.size());
    centre_in_sensor_.reserve(shapes_.size());

    for (const auto & s : shapes_) {
      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = tf_buffer_->lookupTransform(s.link, sensor_frame, stamp, rclcpp::Duration::from_seconds(0.05));
      } catch (const tf2::TransformException &) {
        try {
          tf = tf_buffer_->lookupTransform(s.link, sensor_frame, tf2::TimePointZero);
        } catch (const tf2::TransformException & e) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "no transform %s <- %s: %s",
            s.link.c_str(), sensor_frame.c_str(), e.what());
          return false;
        }
      }
      tf2::Transform link_T_sensor;
      tf2::fromMsg(tf.transform, link_T_sensor);

      const tf2::Transform t = s.link_T_shape.inverse() * link_T_sensor;
      shape_T_sensor_.push_back(t);
      centre_in_sensor_.push_back(t.inverse().getOrigin());
    }
    return true;
  }

  /// True if the point, given in SENSOR coordinates, is inside any body shape.
  ///
  /// The hot path of the node: called once per point, so it is written as a
  /// bounding-sphere rejection followed by an exact test in the shape's own
  /// frame. Requires buildTransforms() to have succeeded for this cloud.
  bool insideBody(float x, float y, float z) const
  {
    const tf2::Vector3 p(x, y, z);
    for (size_t k = 0; k < shapes_.size(); ++k) {
      const auto & s = shapes_[k];
      // Check the bounding sphere first, because it is cheap and rejects most points.
      if (p.distance2(centre_in_sensor_[k]) > s.bound_radius * s.bound_radius) {continue;}

      const tf2::Vector3 q = shape_T_sensor_[k] * p;
      switch (s.type) {
        case ShapeType::Box:
          if (std::abs(q.x()) <= s.hx && std::abs(q.y()) <= s.hy &&
            std::abs(q.z()) <= s.hz)
          {
            return true;
          }
          break;
        case ShapeType::Cylinder:
          if (std::abs(q.z()) <= s.half_len &&
            (q.x() * q.x() + q.y() * q.y()) <= s.radius * s.radius)
          {
            return true;
          }
          break;
        case ShapeType::Sphere:
          if (q.length2() <= s.radius * s.radius) {return true;}
          break;
      }
    }
    return false;
  }

  /// Filter one cloud: reject non-finite, out-of-range and own-body points,
  /// then emit in whichever layout preserve_organization asks for.
  ///
  /// Structured as three explicit passes rather than one fused loop, because
  /// the shadow dilation in pass 2 needs the complete body mask from pass 1 --
  /// a single pass cannot dilate around hits it has not seen yet. The masks
  /// cost one byte per point, which is negligible next to the cloud itself.
  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & in)
  {
    // Field offsets are read from this message, not cached: a publisher is free
    // to change its layout, and a stale offset would silently reinterpret
    // whatever now sits at that byte as a coordinate.
    const int x_off = fieldOffset(*in, "x");
    const int y_off = fieldOffset(*in, "y");
    const int z_off = fieldOffset(*in, "z");
    if (x_off < 0 || y_off < 0 || z_off < 0) {
      RCLCPP_ERROR_ONCE(get_logger(), "cloud on %s has no x/y/z fields", input_topic_.c_str());
      return;
    }
    // If the URDF is not available, the node still works: it just does not self-filter.
    const bool filter_body = self_filter_ && !shapes_.empty() &&
      buildTransforms(in->header.frame_id, rclcpp::Time(in->header.stamp));

    if (self_filter_ && shapes_.empty()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 10000,
        "self filter requested but no URDF received yet; passing cloud through");
    }

    // The cloud is one contiguous array whatever its organisation, so the point
    // count is width * height in both the organised and unorganised cases.
    const size_t n_in = static_cast<size_t>(in->width) * in->height;
    const size_t stride = in->point_step;
    const float nan = std::numeric_limits<float>::quiet_NaN();

    const double min_sq = min_range_ * min_range_;
    const double max_sq = max_range_ * max_range_;

    // A ring can only be recovered from an organised cloud: without rows there
    // is no scan-line to index. Say so once rather than silently emitting a
    // channel of zeros, which would make FilterCurvature "work" and return
    // nonsense.
    const bool ring = add_ring_field_ && in->height > 1;
    if (add_ring_field_ && in->height <= 1) {
      RCLCPP_WARN_ONCE(
        get_logger(),
        "add_ring_field requested but the input cloud is unorganised (height=%u); "
        "the row index carries the ring, so there is nothing to derive it from",
        in->height);
    }
    // 2 bytes of ring plus 2 of padding: keeps the point step 4-byte aligned,
    // which several readers assume.
    const size_t out_stride = stride + (ring ? 4 : 0);
    const size_t ring_off = stride;

    auto out = std::make_unique<sensor_msgs::msg::PointCloud2>();
    out->header = in->header;
    out->fields = in->fields;
    out->point_step = static_cast<uint32_t>(out_stride);
    out->is_bigendian = in->is_bigendian;
    if (ring) {
      sensor_msgs::msg::PointField f;
      f.name = "ring";
      f.offset = static_cast<uint32_t>(ring_off);
      f.datatype = sensor_msgs::msg::PointField::UINT16;
      f.count = 1;
      out->fields.push_back(f);
    }

    // ------------------------------------------------------------------
    // Pass 1: decide what to drop, and remember WHY.
    //
    // Two masks, because the robot's own returns need different treatment from
    // everything else: they are the seed for the shadow dilation below.
    // ------------------------------------------------------------------
    std::vector<uint8_t> drop(n_in, 0), body(n_in, 0);
    size_t n_self = 0;

    for (size_t i = 0; i < n_in; ++i) {
      const uint8_t * p = in->data.data() + i * stride;
      float x, y, z;
      std::memcpy(&x, p + x_off, sizeof(float));
      std::memcpy(&y, p + y_off, sizeof(float));
      std::memcpy(&z, p + z_off, sizeof(float));

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {drop[i] = 1; continue;}
      const double r_sq = static_cast<double>(x) * x + static_cast<double>(y) * y +
        static_cast<double>(z) * z;
      if (min_range_ > 0.0 && r_sq < min_sq) {drop[i] = 1; continue;}
      if (max_range_ > 0.0 && r_sq > max_sq) {drop[i] = 1; continue;}
      if (filter_body && insideBody(x, y, z)) {drop[i] = 1; body[i] = 1; ++n_self;}
    }

    // ------------------------------------------------------------------
    // Pass 2: widen the cut around the robot's SHADOW.
    //
    // Dilation runs ALONG each scan line (across columns, within a row), not
    // across rows: neighbouring columns are neighbouring azimuths of the same
    // beam, which is where a grazing return's partner lies. Dilating across
    // rows would instead cut into a different beam's elevation and remove
    // genuine ground.
    //
    // Requires an organised cloud, hence the height > 1 guard; an unorganised
    // input has no scan lines to walk and is left with the pass-1 cut only.
    // ------------------------------------------------------------------
    size_t n_shadow = 0;
    if (filter_body && shadow_margin_ > 0 && in->height > 1 && in->width > 2) {
      const int W = static_cast<int>(in->width);
      const int m = std::min<int>(shadow_margin_, W / 2);
      std::vector<uint8_t> grown(n_in, 0);
      for (size_t r = 0; r < in->height; ++r) {
        const size_t base = r * in->width;
        for (int c = 0; c < W; ++c) {
          if (!body[base + c]) {continue;}
          for (int k = -m; k <= m; ++k) {
            const int cc = ((c + k) % W + W) % W; // wrap the 360 deg seam
            grown[base + cc] = 1;
          }
        }
      }
      for (size_t i = 0; i < n_in; ++i) {
        if (grown[i] && !drop[i]) {drop[i] = 1; ++n_shadow;}
      }
    }

    // ------------------------------------------------------------------
    // Pass 3: emit, in one of the two layouts documented at the top of this
    // file. Both branches produce identical geometry; they differ only in
    // whether rejected points are blanked in place or removed.
    // ------------------------------------------------------------------
    std::vector<uint8_t> data;
    size_t n_out = 0;

    if (preserve_organization_) {
      if (ring) {
        data.assign(n_in * out_stride, 0);
        for (size_t i = 0; i < n_in; ++i) {
          std::memcpy(data.data() + i * out_stride, in->data.data() + i * stride, stride);
          const uint16_t rr = static_cast<uint16_t>(i / in->width);
          std::memcpy(data.data() + i * out_stride + ring_off, &rr, sizeof(rr));
        }
      } else {
        // Without a ring field out_stride == stride, so the input buffer can be
        // taken verbatim and the rejects blanked in place below.
        data = in->data;
      }
      for (size_t i = 0; i < n_in; ++i) {
        uint8_t * p = data.data() + i * out_stride;
        if (drop[i]) {
          std::memcpy(p + x_off, &nan, sizeof(float));
          std::memcpy(p + y_off, &nan, sizeof(float));
          std::memcpy(p + z_off, &nan, sizeof(float));
        } else {
          ++n_out;
        }
      }
      out->height = in->height;
      out->width = in->width;
      out->row_step = static_cast<uint32_t>(out_stride * in->width);
      out->is_dense = false;
    } else {
      data.reserve(n_in * out_stride);
      for (size_t i = 0; i < n_in; ++i) {
        if (drop[i]) {continue;}
        const uint8_t * p = in->data.data() + i * stride;
        data.insert(data.end(), p, p + stride);
        if (ring) {
          // Ring comes from the row of the ORIGINAL organised cloud, so it must
          // be derived from the input index i, not from the output position:
          // points are being dropped, and the surviving order says nothing
          // about which beam produced them.
          const uint16_t rr = static_cast<uint16_t>(i / in->width);
          const uint8_t * rp = reinterpret_cast<const uint8_t *>(&rr);
          data.insert(data.end(), rp, rp + sizeof(rr));
          data.insert(data.end(), 2, 0);      // padding to keep 4-byte alignment
        }
        ++n_out;
      }
      out->height = 1;
      out->width = static_cast<uint32_t>(n_out);
      out->row_step = static_cast<uint32_t>(out_stride * n_out);
      out->is_dense = true;
    }
    total_shadow_ += n_shadow;

    out->data = std::move(data);
    pub_->publish(std::move(out));

    // Keep-rate reporting. The counters are RESET at every report, so the
    // percentage describes the last window and not the whole run -- a filter
    // that starts misbehaving mid-mission shows up immediately instead of
    // being averaged away by a good first hour.
    total_in_ += n_in;
    total_out_ += n_out;
    total_self_ += n_self;
    const auto now = this->now();
    if (report_period_s_ > 0.0 &&
      (last_report_.nanoseconds() == 0 ||
      (now - last_report_).seconds() >= report_period_s_))
    {
      const double keep_pct = total_in_ > 0 ? 100.0 * total_out_ / total_in_ : 0.0;
      RCLCPP_INFO(
        get_logger(), "%s: kept %.1f%% (%zu of %zu), %zu own body, %zu shadow edge",
        input_topic_.c_str(), keep_pct, total_out_, total_in_, total_self_, total_shadow_);
      last_report_ = now;
      total_in_ = total_out_ = total_self_ = total_shadow_ = 0;
    }
  }

  /// Byte offset of a named field within a point, or -1 if absent.
  static int fieldOffset(const sensor_msgs::msg::PointCloud2 & msg, const std::string & name)
  {
    for (const auto & f : msg.fields) {
      if (f.name == name) {return static_cast<int>(f.offset);}
    }
    return -1;
  }

  std::string input_topic_, output_topic_;
  double min_range_{0.0}, max_range_{0.0}, report_period_s_{10.0};
  bool self_filter_{true}, preserve_organization_{true}, add_ring_field_{false};
  int shadow_margin_{2};
  double self_margin_{0.06};
  size_t total_in_{0}, total_out_{0}, total_self_{0}, total_shadow_{0};
  rclcpp::Time last_report_{0, 0, RCL_ROS_TIME};

  /// Built once from the URDF; empty until it arrives (or forever if it fails
  /// to parse), which is the "pass everything through" state.
  std::vector<BodyShape> shapes_;
  /// Rebuilt per cloud by buildTransforms() and indexed in lockstep with
  /// shapes_: shape_T_sensor_[k] maps a sensor-frame point into shape k's own
  /// frame, and centre_in_sensor_[k] is that shape's centre back in the sensor
  /// frame, cached for the bounding-sphere rejection.
  std::vector<tf2::Transform> shape_T_sensor_;
  std::vector<tf2::Vector3> centre_in_sensor_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};

}  // namespace swerve_terrain

// Single-threaded spin: the work is one cloud at a time, and serialising the
// callbacks is what lets every member above go unguarded.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<swerve_terrain::CloudSanitizerNode>());
  rclcpp::shutdown();
  return 0;
}
