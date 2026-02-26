#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "laser_line_extraction/msg/line_segment_list.hpp"

using namespace std::chrono_literals;

// ---------------------------------------------------------------------------
// Helper: 2D point
// ---------------------------------------------------------------------------
struct Point2D
{
  double x, y;
};

static double dist2d(const Point2D & a, const Point2D & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

// Compute 2D line-line intersection (parametric form).
// Lines are defined by segments P1->P2 and P3->P4.
// ext: fraction of segment length allowed outside [0,1] (extension).
// t_thresh: threshold to decide if intersection is near an endpoint (< t_thresh or > 1-t_thresh).
// Returns true if a valid intersection exists within the extended range and near endpoints.
static bool lineIntersect2D(
  const Point2D & p1, const Point2D & p2,
  const Point2D & p3, const Point2D & p4,
  double ext,
  double t_thresh,
  double & ix, double & iy,
  double & t_out, double & s_out)
{
  const double dx1 = p2.x - p1.x, dy1 = p2.y - p1.y;
  const double dx2 = p4.x - p3.x, dy2 = p4.y - p3.y;

  const double det = dx1 * dy2 - dy1 * dx2;
  if (std::abs(det) < 1e-9) {
    return false;  // parallel
  }

  const double dpx = p3.x - p1.x, dpy = p3.y - p1.y;
  const double t = (dpx * dy2 - dpy * dx2) / det;
  const double s = (dpx * dy1 - dpy * dx1) / det;

  // Must be within extended segment range
  if (t < -ext || t > 1.0 + ext) {return false;}
  if (s < -ext || s > 1.0 + ext) {return false;}

  // Intersection must be near an endpoint of each segment
  bool t_near_end = (t < t_thresh) || (t > 1.0 - t_thresh);
  bool s_near_end = (s < t_thresh) || (s > 1.0 - t_thresh);
  if (!t_near_end || !s_near_end) {return false;}

  ix = p1.x + t * dx1;
  iy = p1.y + t * dy1;
  t_out = t;
  s_out = s;
  return true;
}

// ---------------------------------------------------------------------------
class VShapeDetectorNode : public rclcpp::Node
{
public:
  VShapeDetectorNode()
  : Node("v_shape_detector")
  {
    // ---- Parameters -------------------------------------------------------
    declare_parameter("target_angle", 120.0);
    declare_parameter("angle_tolerance", 10.0);
    declare_parameter("max_intersection_ext", 0.3);

    declare_parameter("min_arm_length", 0.15);
    declare_parameter("max_arm_length", 2.0);
    declare_parameter("arm_length_ratio_max", 3.0);

    declare_parameter("min_vertex_distance", 0.1);
    declare_parameter("max_vertex_distance", 3.0);

    declare_parameter("output_frame", std::string("map"));
    declare_parameter("child_frame", std::string("v_shape_vertex"));
    declare_parameter("tf_timeout", 0.1);

    declare_parameter("detection_timeout", 0.5);
    declare_parameter("position_filter_alpha", 0.0);
    declare_parameter("publish_markers", true);

    loadParams();
    param_cb_handle_ = add_on_set_parameters_callback(
      std::bind(&VShapeDetectorNode::onParamsChanged, this, std::placeholders::_1));

    // ---- TF ---------------------------------------------------------------
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    // ---- Publishers -------------------------------------------------------
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
      "v_shape/pose", 10);
    detected_pub_ = create_publisher<std_msgs::msg::Bool>(
      "v_shape/detected", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "v_shape/markers", 10);

    // ---- Subscriber -------------------------------------------------------
    line_sub_ = create_subscription<laser_line_extraction::msg::LineSegmentList>(
      "line_segments", 10,
      std::bind(&VShapeDetectorNode::lineSegmentCb, this, std::placeholders::_1));

    // ---- Service ----------------------------------------------------------
    enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/enable",
      std::bind(
        &VShapeDetectorNode::enableCb, this,
        std::placeholders::_1, std::placeholders::_2));

    RCLCPP_INFO(get_logger(), "v_shape_detector started (enabled=%s)", enabled_ ? "true" : "false");
  }

private:
  // ---- Parameters (cached) -----------------------------------------------
  double target_angle_rad_{};
  double angle_tolerance_rad_{};
  double max_intersection_ext_{};
  double min_arm_length_{};
  double max_arm_length_{};
  double arm_length_ratio_max_{};
  double min_vertex_distance_{};
  double max_vertex_distance_{};
  std::string output_frame_;
  std::string child_frame_;
  double tf_timeout_{};
  double detection_timeout_{};
  double position_filter_alpha_{};
  bool publish_markers_{true};

  bool enabled_{true};

  // EMA state
  bool ema_initialized_{false};
  double ema_x_{0.0}, ema_y_{0.0};

  // Last detection time
  rclcpp::Time last_detection_time_{0, 0, RCL_ROS_TIME};
  bool marker_active_{false};

  // ROS objects
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr detected_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<laser_line_extraction::msg::LineSegmentList>::SharedPtr line_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // -------------------------------------------------------------------------
  void loadParams()
  {
    double ta_deg = get_parameter("target_angle").as_double();
    double tol_deg = get_parameter("angle_tolerance").as_double();
    target_angle_rad_ = ta_deg * M_PI / 180.0;
    angle_tolerance_rad_ = tol_deg * M_PI / 180.0;
    max_intersection_ext_ = get_parameter("max_intersection_ext").as_double();
    min_arm_length_ = get_parameter("min_arm_length").as_double();
    max_arm_length_ = get_parameter("max_arm_length").as_double();
    arm_length_ratio_max_ = get_parameter("arm_length_ratio_max").as_double();
    min_vertex_distance_ = get_parameter("min_vertex_distance").as_double();
    max_vertex_distance_ = get_parameter("max_vertex_distance").as_double();
    output_frame_ = get_parameter("output_frame").as_string();
    child_frame_ = get_parameter("child_frame").as_string();
    tf_timeout_ = get_parameter("tf_timeout").as_double();
    detection_timeout_ = get_parameter("detection_timeout").as_double();
    position_filter_alpha_ = std::clamp(
      get_parameter("position_filter_alpha").as_double(), 0.0, 1.0);
    publish_markers_ = get_parameter("publish_markers").as_bool();
  }

  // -------------------------------------------------------------------------
  rcl_interfaces::msg::SetParametersResult onParamsChanged(
    const std::vector<rclcpp::Parameter> &)
  {
    loadParams();
    RCLCPP_INFO(get_logger(), "Parameters updated dynamically");
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    return result;
  }

  // -------------------------------------------------------------------------
  void enableCb(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res)
  {
    enabled_ = req->data;
    res->success = true;
    res->message = enabled_ ? "Detection enabled" : "Detection disabled";
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());

    if (!enabled_) {
      publishDetected(false);
      if (marker_active_) {
        publishDeleteMarkers();
        marker_active_ = false;
      }
      ema_initialized_ = false;
    }
  }

  // -------------------------------------------------------------------------
  void lineSegmentCb(
    const laser_line_extraction::msg::LineSegmentList::SharedPtr msg)
  {
    if (!enabled_) {
      return;
    }

    const auto & segs = msg->line_segments;
    const std::string & sensor_frame = msg->header.frame_id;
    const rclcpp::Time stamp = msg->header.stamp;

    // nC2 pairs
    struct Candidate
    {
      Point2D vertex;     // in sensor frame
      double arm1_len;
      double arm2_len;
      Point2D arm1_far;   // far end of arm1 in sensor frame
      Point2D arm2_far;   // far end of arm2 in sensor frame
      double angle_diff;  // |measured - target|
    };

    std::vector<Candidate> candidates;

    for (size_t i = 0; i < segs.size(); ++i) {
      for (size_t j = i + 1; j < segs.size(); ++j) {
        // Endpoints of segment i: start[0,1], end[0,1]
        Point2D si_s{segs[i].start[0], segs[i].start[1]};
        Point2D si_e{segs[i].end[0],   segs[i].end[1]};
        Point2D sj_s{segs[j].start[0], segs[j].start[1]};
        Point2D sj_e{segs[j].end[0],   segs[j].end[1]};

        // Compute virtual intersection of the two lines (extending segments if needed)
        {
          double ix, iy, t, s;
          if (!lineIntersect2D(si_s, si_e, sj_s, sj_e,
                               max_intersection_ext_, 0.35,
                               ix, iy, t, s))
          {
            continue;
          }

          Point2D vertex{ix, iy};

          // Far end: the endpoint of each segment that is away from the intersection
          Point2D far_i = (t < 0.5) ? si_e : si_s;
          Point2D far_j = (s < 0.5) ? sj_e : sj_s;

          double arm1 = dist2d(vertex, far_i);
          double arm2 = dist2d(vertex, far_j);

          // Arm length filters
          if (arm1 < min_arm_length_ || arm1 > max_arm_length_) {continue;}
          if (arm2 < min_arm_length_ || arm2 > max_arm_length_) {continue;}

          double ratio = (arm1 > arm2) ? (arm1 / arm2) : (arm2 / arm1);
          if (ratio > arm_length_ratio_max_) {continue;}

          // Interior angle via dot product
          double dx1 = far_i.x - vertex.x, dy1 = far_i.y - vertex.y;
          double dx2 = far_j.x - vertex.x, dy2 = far_j.y - vertex.y;
          double cos_angle = std::clamp(
            (dx1 * dx2 + dy1 * dy2) / (arm1 * arm2), -1.0, 1.0);
          double angle = std::acos(cos_angle);

          double angle_diff = std::abs(angle - target_angle_rad_);
          if (angle_diff > angle_tolerance_rad_) {continue;}

          // Vertex distance from origin (sensor)
          double vdist = std::hypot(vertex.x, vertex.y);
          if (vdist < min_vertex_distance_ || vdist > max_vertex_distance_) {continue;}

          candidates.push_back({vertex, arm1, arm2, far_i, far_j, angle_diff});
        }
      }
    }

    if (candidates.empty()) {
      // Check timeout
      double elapsed = (stamp - last_detection_time_).seconds();
      if (last_detection_time_.nanoseconds() != 0 && elapsed > detection_timeout_) {
        publishDetected(false);
        if (marker_active_) {
          publishDeleteMarkers();
          marker_active_ = false;
        }
        last_detection_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        ema_initialized_ = false;
      }
      return;
    }

    // Pick best candidate (smallest angle deviation from target)
    auto & best = *std::min_element(
      candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) {
        return a.angle_diff < b.angle_diff;
      });

    last_detection_time_ = stamp;

    // ---- EMA filter --------------------------------------------------------
    double vx = best.vertex.x;
    double vy = best.vertex.y;
    if (position_filter_alpha_ > 0.0) {
      if (!ema_initialized_) {
        ema_x_ = vx;
        ema_y_ = vy;
        ema_initialized_ = true;
      } else {
        ema_x_ = position_filter_alpha_ * vx + (1.0 - position_filter_alpha_) * ema_x_;
        ema_y_ = position_filter_alpha_ * vy + (1.0 - position_filter_alpha_) * ema_y_;
      }
      vx = ema_x_;
      vy = ema_y_;
    }

    // ---- Compute bisector yaw (x-axis points from vertex toward open end) --
    double dx1 = best.arm1_far.x - vx;
    double dy1 = best.arm1_far.y - vy;
    double dx2 = best.arm2_far.x - vx;
    double dy2 = best.arm2_far.y - vy;
    double len1 = std::hypot(dx1, dy1);
    double len2 = std::hypot(dx2, dy2);
    double bisector_angle = 0.0;
    if (len1 > 1e-9 && len2 > 1e-9) {
      double bx = dx1 / len1 + dx2 / len2;
      double by = dy1 / len1 + dy2 / len2;
      bisector_angle = std::atan2(by, bx);
    }
    // x-axis points open-end → vertex  (robot approaches in +x direction)
    double yaw = bisector_angle + M_PI;

    // ---- Build PoseStamped in sensor frame ---------------------------------
    geometry_msgs::msg::PoseStamped pose_sensor;
    pose_sensor.header.stamp = stamp;
    pose_sensor.header.frame_id = sensor_frame;
    pose_sensor.pose.position.x = vx;
    pose_sensor.pose.position.y = vy;
    pose_sensor.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    pose_sensor.pose.orientation = tf2::toMsg(q);

    // Arm far endpoints in sensor frame (for markers)
    geometry_msgs::msg::PoseStamped arm1_far_sensor, arm2_far_sensor;
    arm1_far_sensor.header = pose_sensor.header;
    arm1_far_sensor.pose.position.x = best.arm1_far.x;
    arm1_far_sensor.pose.position.y = best.arm1_far.y;
    arm1_far_sensor.pose.position.z = 0.0;
    arm1_far_sensor.pose.orientation = pose_sensor.pose.orientation;
    arm2_far_sensor.header = pose_sensor.header;
    arm2_far_sensor.pose.position.x = best.arm2_far.x;
    arm2_far_sensor.pose.position.y = best.arm2_far.y;
    arm2_far_sensor.pose.position.z = 0.0;
    arm2_far_sensor.pose.orientation = pose_sensor.pose.orientation;

    // ---- TF transform to output_frame --------------------------------------
    geometry_msgs::msg::PoseStamped pose_out = pose_sensor;
    geometry_msgs::msg::PoseStamped arm1_out = arm1_far_sensor;
    geometry_msgs::msg::PoseStamped arm2_out = arm2_far_sensor;
    std::string marker_frame = sensor_frame;  // fallback

    bool tf_ok = false;
    try {
      pose_out  = tf_buffer_->transform(
        pose_sensor, output_frame_,
        tf2::durationFromSec(tf_timeout_));
      arm1_out  = tf_buffer_->transform(
        arm1_far_sensor, output_frame_,
        tf2::durationFromSec(tf_timeout_));
      arm2_out  = tf_buffer_->transform(
        arm2_far_sensor, output_frame_,
        tf2::durationFromSec(tf_timeout_));
      marker_frame = output_frame_;
      tf_ok = true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "TF transform failed (%s): falling back to sensor frame '%s'",
        ex.what(), sensor_frame.c_str());
    }

    // ---- Broadcast TF ------------------------------------------------------
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = tf_ok ? output_frame_ : sensor_frame;
    tf_msg.child_frame_id = child_frame_;
    tf_msg.transform.translation.x = pose_out.pose.position.x;
    tf_msg.transform.translation.y = pose_out.pose.position.y;
    tf_msg.transform.translation.z = pose_out.pose.position.z;
    tf_msg.transform.rotation = pose_out.pose.orientation;
    tf_broadcaster_->sendTransform(tf_msg);

    // ---- Publish PoseStamped -----------------------------------------------
    pose_pub_->publish(pose_out);

    // ---- Publish detected=true ---------------------------------------------
    publishDetected(true);

    // ---- Markers -----------------------------------------------------------
    if (publish_markers_) {
      publishMarkers(stamp, marker_frame, pose_out, arm1_out, arm2_out);
      marker_active_ = true;
    }
  }

  // -------------------------------------------------------------------------
  void publishDetected(bool detected)
  {
    std_msgs::msg::Bool msg;
    msg.data = detected;
    detected_pub_->publish(msg);
  }

  // -------------------------------------------------------------------------
  void publishMarkers(
    const rclcpp::Time & stamp,
    const std::string & frame,
    const geometry_msgs::msg::PoseStamped & vertex,
    const geometry_msgs::msg::PoseStamped & arm1_far,
    const geometry_msgs::msg::PoseStamped & arm2_far)
  {
    visualization_msgs::msg::MarkerArray arr;

    // -- Vertex sphere -------------------------------------------------------
    {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = frame;
      m.ns = "v_shape";
      m.id = 0;
      m.type = visualization_msgs::msg::Marker::SPHERE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose = vertex.pose;
      m.scale.x = m.scale.y = m.scale.z = 0.05;
      m.color.r = 1.0f; m.color.g = 0.0f; m.color.b = 0.0f; m.color.a = 1.0f;
      m.lifetime = rclcpp::Duration::from_seconds(detection_timeout_ * 2.0);
      arr.markers.push_back(m);
    }

    // -- Arm lines -----------------------------------------------------------
    auto makeLineMarker = [&](int id,
      const geometry_msgs::msg::PoseStamped & from,
      const geometry_msgs::msg::PoseStamped & to) {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = frame;
      m.ns = "v_shape";
      m.id = id;
      m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.orientation.w = 1.0;
      m.scale.x = 0.02;
      m.color.r = 0.0f; m.color.g = 1.0f; m.color.b = 0.0f; m.color.a = 1.0f;
      m.lifetime = rclcpp::Duration::from_seconds(detection_timeout_ * 2.0);
      geometry_msgs::msg::Point p0, p1;
      p0.x = from.pose.position.x; p0.y = from.pose.position.y; p0.z = 0.0;
      p1.x = to.pose.position.x;   p1.y = to.pose.position.y;   p1.z = 0.0;
      m.points.push_back(p0);
      m.points.push_back(p1);
      return m;
    };

    arr.markers.push_back(makeLineMarker(1, vertex, arm1_far));
    arr.markers.push_back(makeLineMarker(2, vertex, arm2_far));

    // -- Approach arrow (x-axis direction) -----------------------------------
    {
      visualization_msgs::msg::Marker m;
      m.header.stamp = stamp;
      m.header.frame_id = frame;
      m.ns = "v_shape";
      m.id = 3;
      m.type = visualization_msgs::msg::Marker::ARROW;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose = vertex.pose;
      m.scale.x = 0.15;   // shaft length
      m.scale.y = 0.03;   // shaft diameter
      m.scale.z = 0.05;   // head diameter
      m.color.r = 0.0f; m.color.g = 0.5f; m.color.b = 1.0f; m.color.a = 1.0f;
      m.lifetime = rclcpp::Duration::from_seconds(detection_timeout_ * 2.0);
      arr.markers.push_back(m);
    }

    marker_pub_->publish(arr);
  }

  // -------------------------------------------------------------------------
  void publishDeleteMarkers()
  {
    visualization_msgs::msg::MarkerArray arr;
    for (int id = 0; id <= 3; ++id) {
      visualization_msgs::msg::Marker m;
      m.ns = "v_shape";
      m.id = id;
      m.action = visualization_msgs::msg::Marker::DELETE;
      arr.markers.push_back(m);
    }
    marker_pub_->publish(arr);
  }
};

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VShapeDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
