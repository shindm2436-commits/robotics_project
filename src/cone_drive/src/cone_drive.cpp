#include "cone_drive/cone_drive.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <utility>

using cone_drive::Cone;
using cone_drive::DriveParams;
using cone_drive::NearestCones;
using cone_drive::Point2D;

ConeDrive::ConeDrive() : Node("cone_drive") {
  declare_parameters();
  param_callback_handle_ = this->add_on_set_parameters_callback(
    std::bind(&ConeDrive::on_parameters_set, this, std::placeholders::_1));

  cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  marker_publisher_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>("/cone_markers", 10);
  scan_subscription_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    std::bind(&ConeDrive::on_scan, this, std::placeholders::_1));

  configure_nonblocking_stdin();
  keyboard_poll_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&ConeDrive::poll_keyboard_toggle, this));
}

ConeDrive::~ConeDrive() {
  restore_stdin_settings();
}

void ConeDrive::declare_parameters() {
  params_.look_distance = this->declare_parameter<double>("look_distance", params_.look_distance);
  params_.cluster_tolerance =
    this->declare_parameter<double>("cluster_tolerance", params_.cluster_tolerance);
  params_.min_cluster_points =
    this->declare_parameter<int>("min_cluster_points", params_.min_cluster_points);
  params_.max_cluster_points =
    this->declare_parameter<int>("max_cluster_points", params_.max_cluster_points);
  params_.speed = this->declare_parameter<double>("speed", params_.speed);
  params_.kp = this->declare_parameter<double>("kp", params_.kp);
  params_.single_cone_offset =
    this->declare_parameter<double>("single_cone_offset", params_.single_cone_offset);
  params_.max_pair_dist_diff =
    this->declare_parameter<double>("max_pair_dist_diff", params_.max_pair_dist_diff);
  params_.smoothing_alpha =
    this->declare_parameter<double>("smoothing_alpha", params_.smoothing_alpha);
  params_.max_yaw_rate = this->declare_parameter<double>("max_yaw_rate", params_.max_yaw_rate);
  params_.min_curve_speed_ratio =
    this->declare_parameter<double>("min_curve_speed_ratio", params_.min_curve_speed_ratio);
  params_.emergency_stop_dist =
    this->declare_parameter<double>("emergency_stop_dist", params_.emergency_stop_dist);
}

void ConeDrive::apply_parameter(DriveParams & target_params, const rclcpp::Parameter & param) {
  static constexpr std::array<std::pair<const char *, double DriveParams::*>, 10> kDoubleParams{{
    {"look_distance", &DriveParams::look_distance},
    {"cluster_tolerance", &DriveParams::cluster_tolerance},
    {"speed", &DriveParams::speed},
    {"kp", &DriveParams::kp},
    {"single_cone_offset", &DriveParams::single_cone_offset},
    {"max_pair_dist_diff", &DriveParams::max_pair_dist_diff},
    {"smoothing_alpha", &DriveParams::smoothing_alpha},
    {"max_yaw_rate", &DriveParams::max_yaw_rate},
    {"min_curve_speed_ratio", &DriveParams::min_curve_speed_ratio},
    {"emergency_stop_dist", &DriveParams::emergency_stop_dist},
  }};
  for (const auto & [param_name, field_ptr] : kDoubleParams) {
    if (param.get_name() == param_name) {
      target_params.*field_ptr = param.as_double();
      return;
    }
  }
  if (param.get_name() == "min_cluster_points") {
    target_params.min_cluster_points = static_cast<int>(param.as_int());
  } else if (param.get_name() == "max_cluster_points") {
    target_params.max_cluster_points = static_cast<int>(param.as_int());
  }
}

bool ConeDrive::are_params_valid(const DriveParams & params) {
  return params.look_distance > 0.16 && params.cluster_tolerance > 0.0 &&
         params.min_cluster_points >= 1 &&
         params.max_cluster_points >= params.min_cluster_points &&
         params.speed >= 0.0 && params.kp >= 0.0 && params.single_cone_offset >= 0.0 &&
         params.max_pair_dist_diff > 0.0 && params.smoothing_alpha > 0.0 &&
         params.smoothing_alpha <= 1.0 && params.max_yaw_rate >= 0.0 &&
         params.min_curve_speed_ratio >= 0.1 && params.min_curve_speed_ratio <= 1.0 &&
         params.emergency_stop_dist >= 0.0;
}

rcl_interfaces::msg::SetParametersResult ConeDrive::on_parameters_set(
  const std::vector<rclcpp::Parameter> & params) {
  rcl_interfaces::msg::SetParametersResult result;
  DriveParams updated_params = params_;
  for (const auto & param : params) {
    apply_parameter(updated_params, param);
  }
  if (!are_params_valid(updated_params)) {
    result.successful = false;
    result.reason = "Invalid parameter range";
    return result;
  }
  params_ = updated_params;
  result.successful = true;
  return result;
}

std::vector<Point2D> ConeDrive::extract_front_points(
  const sensor_msgs::msg::LaserScan & scan_msg) const {
  std::vector<Point2D> front_points;
  for (size_t ray_idx = 0; ray_idx < scan_msg.ranges.size(); ++ray_idx) {
    const float range_m = scan_msg.ranges[ray_idx];
    if (!std::isfinite(range_m) || range_m < 0.16f ||
        static_cast<double>(range_m) > params_.look_distance) {
      continue;
    }
    const double angle_rad =
      scan_msg.angle_min + static_cast<double>(ray_idx) * scan_msg.angle_increment;
    const double x = static_cast<double>(range_m) * std::cos(angle_rad);
    const double y = static_cast<double>(range_m) * std::sin(angle_rad);
    if (x > 0.0) {
      front_points.push_back(Point2D{x, y});
    }
  }
  std::sort(front_points.begin(), front_points.end(), [](const Point2D & lhs, const Point2D & rhs) {
    return std::atan2(lhs.y, lhs.x) < std::atan2(rhs.y, rhs.x);
  });
  return front_points;
}

void ConeDrive::flush_cluster_as_cone(
  std::vector<Point2D> & cluster_points, std::vector<Cone> & cones) const {
  const int point_count = static_cast<int>(cluster_points.size());
  if (point_count >= params_.min_cluster_points && point_count <= params_.max_cluster_points) {
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const auto & point : cluster_points) {
      sum_x += point.x;
      sum_y += point.y;
    }
    cones.push_back(Cone{sum_x / point_count, sum_y / point_count});
  }
  cluster_points.clear();
}

std::vector<Cone> ConeDrive::extract_cones(const std::vector<Point2D> & front_points) const {
  std::vector<Cone> cones;
  if (front_points.empty()) {
    return cones;
  }

  std::vector<Point2D> cluster_points{front_points.front()};
  for (size_t idx = 1; idx < front_points.size(); ++idx) {
    const double point_gap = std::hypot(
      front_points[idx].x - front_points[idx - 1].x,
      front_points[idx].y - front_points[idx - 1].y);
    if (point_gap > params_.cluster_tolerance) {
      flush_cluster_as_cone(cluster_points, cones);
    }
    cluster_points.push_back(front_points[idx]);
  }
  flush_cluster_as_cone(cluster_points, cones);
  return cones;
}

NearestCones ConeDrive::find_nearest_cones(const std::vector<Cone> & cones) {
  NearestCones nearest;
  for (const auto & cone : cones) {
    const double distance = std::hypot(cone.x, cone.y);
    if (distance < nearest.any_dist) {
      nearest.any_dist = distance;
      nearest.any = &cone;
    }
    if (cone.y > 0.0 && distance < nearest.left_dist) {
      nearest.left_dist = distance;
      nearest.left = &cone;
    } else if (cone.y < 0.0 && distance < nearest.right_dist) {
      nearest.right_dist = distance;
      nearest.right = &cone;
    }
  }
  return nearest;
}

std::optional<Point2D> ConeDrive::compute_target_point(const std::vector<Cone> & cones) const {
  if (cones.empty()) {
    return std::nullopt;
  }
  const NearestCones nearest = find_nearest_cones(cones);
  if (nearest.left != nullptr && nearest.right != nullptr &&
      std::abs(nearest.left_dist - nearest.right_dist) <= params_.max_pair_dist_diff) {
    return Point2D{
      0.5 * (nearest.left->x + nearest.right->x),
      0.5 * (nearest.left->y + nearest.right->y)};
  }
  if (nearest.any != nullptr) {
    const double lateral_sign = (nearest.any->y >= 0.0) ? -1.0 : 1.0;
    return Point2D{nearest.any->x, nearest.any->y + lateral_sign * params_.single_cone_offset};
  }
  return std::nullopt;
}

visualization_msgs::msg::Marker ConeDrive::make_cone_marker(
  const std_msgs::msg::Header & header, int marker_id, const Cone & cone) {
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = "cones";
  marker.id = marker_id;
  marker.type = visualization_msgs::msg::Marker::CYLINDER;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = cone.x;
  marker.pose.position.y = cone.y;
  marker.pose.position.z = 0.10;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.08;
  marker.scale.y = 0.08;
  marker.scale.z = 0.20;
  marker.color.r = 1.0f;
  marker.color.g = 0.5f;
  marker.color.b = 0.0f;
  marker.color.a = 0.9f;
  return marker;
}

visualization_msgs::msg::Marker ConeDrive::make_target_marker(
  const std_msgs::msg::Header & header, const Point2D & target_point) {
  visualization_msgs::msg::Marker target_arrow;
  target_arrow.header = header;
  target_arrow.ns = "target";
  target_arrow.id = 0;
  target_arrow.type = visualization_msgs::msg::Marker::ARROW;
  target_arrow.action = visualization_msgs::msg::Marker::ADD;
  geometry_msgs::msg::Point origin_point;
  origin_point.z = 0.05;
  geometry_msgs::msg::Point end_point;
  end_point.x = target_point.x;
  end_point.y = target_point.y;
  end_point.z = 0.05;
  target_arrow.points = {origin_point, end_point};
  target_arrow.scale.x = 0.03;
  target_arrow.scale.y = 0.06;
  target_arrow.scale.z = 0.08;
  target_arrow.color.g = 1.0f;
  target_arrow.color.b = 0.2f;
  target_arrow.color.a = 0.95f;
  return target_arrow;
}

void ConeDrive::publish_markers(
  const std_msgs::msg::Header & header,
  const std::vector<Cone> & cones,
  const std::optional<Point2D> & target_point) {
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.header = header;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  int marker_id = 0;
  for (const auto & cone : cones) {
    marker_array.markers.push_back(make_cone_marker(header, marker_id++, cone));
  }
  if (target_point.has_value()) {
    marker_array.markers.push_back(make_target_marker(header, *target_point));
  }
  marker_publisher_->publish(marker_array);
}

void ConeDrive::configure_nonblocking_stdin() {
  const int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
  if (flags != -1) {
    saved_stdin_flags_ = flags;
    if (::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) != -1) {
      has_saved_stdin_flags_ = true;
    }
  }

  if (::isatty(STDIN_FILENO) == 1 && ::tcgetattr(STDIN_FILENO, &saved_termios_) == 0) {
    has_saved_termios_ = true;
    struct termios nonblocking_termios = saved_termios_;
    nonblocking_termios.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
    nonblocking_termios.c_cc[VMIN] = 0;
    nonblocking_termios.c_cc[VTIME] = 0;
    ::tcsetattr(STDIN_FILENO, TCSANOW, &nonblocking_termios);
  }
}

void ConeDrive::restore_stdin_settings() {
  if (has_saved_termios_) {
    ::tcsetattr(STDIN_FILENO, TCSANOW, &saved_termios_);
    has_saved_termios_ = false;
  }
  if (has_saved_stdin_flags_) {
    ::fcntl(STDIN_FILENO, F_SETFL, saved_stdin_flags_);
    has_saved_stdin_flags_ = false;
  }
}

void ConeDrive::publish_stop_command() {
  smoothed_heading_.reset();
  geometry_msgs::msg::TwistStamped stop_cmd;
  stop_cmd.header.stamp = this->now();
  stop_cmd.twist.linear.x = 0.0;
  stop_cmd.twist.angular.z = 0.0;
  cmd_vel_publisher_->publish(stop_cmd);
}

void ConeDrive::poll_keyboard_toggle() {
  char input_char = 0;
  while (true) {
    const ssize_t bytes_read = ::read(STDIN_FILENO, &input_char, 1);
    if (bytes_read == 1) {
      if (input_char == ' ') {
        driving_enabled_ = !driving_enabled_;
        if (driving_enabled_) {
          RCLCPP_INFO(this->get_logger(), "DRIVING START");
        } else {
          publish_stop_command();
          RCLCPP_INFO(this->get_logger(), "DRIVING STOP");
        }
      }
      continue;
    }
    if (bytes_read < 0 && errno == EINTR) {
      continue;
    }
    break;
  }
}

bool ConeDrive::should_stop(const std::vector<Point2D> & front_points) const {
  if (!driving_enabled_) {
    return true;
  }
  if (params_.emergency_stop_dist <= 0.0) {
    return false;
  }
  double min_front_dist = std::numeric_limits<double>::infinity();
  for (const auto & point : front_points) {
    min_front_dist = std::min(min_front_dist, std::hypot(point.x, point.y));
  }
  return min_front_dist < params_.emergency_stop_dist;
}

double ConeDrive::update_smoothed_heading(const std::optional<Point2D> & target_point) {
  if (!target_point.has_value()) {
    smoothed_heading_.reset();
    return 0.0;
  }
  const double raw_heading_rad = std::atan2(target_point->y, target_point->x);
  const double smoothed_heading_rad = smoothed_heading_.has_value()
    ? params_.smoothing_alpha * raw_heading_rad +
      (1.0 - params_.smoothing_alpha) * (*smoothed_heading_)
    : raw_heading_rad;
  smoothed_heading_ = smoothed_heading_rad;
  return smoothed_heading_rad;
}

geometry_msgs::msg::TwistStamped ConeDrive::make_drive_command(double heading_rad) {
  geometry_msgs::msg::TwistStamped drive_cmd;
  drive_cmd.header.stamp = this->now();
  const double curve_speed_ratio = std::clamp(
    1.0 - std::abs(heading_rad) / (M_PI * 0.5),
    params_.min_curve_speed_ratio,
    1.0);
  drive_cmd.twist.linear.x = params_.speed * curve_speed_ratio;
  drive_cmd.twist.angular.z = std::clamp(
    params_.kp * heading_rad, -params_.max_yaw_rate, params_.max_yaw_rate);
  return drive_cmd;
}

void ConeDrive::on_scan(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg) {
  const auto front_points = extract_front_points(*scan_msg);
  const auto cones = extract_cones(front_points);
  const auto target_point = compute_target_point(cones);
  publish_markers(scan_msg->header, cones, target_point);

  if (should_stop(front_points)) {
    publish_stop_command();
    return;
  }

  const double heading_rad = update_smoothed_heading(target_point);
  const auto drive_cmd = make_drive_command(heading_rad);
  cmd_vel_publisher_->publish(drive_cmd);

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 1000,
    "cones=%zu target=%s v=%.3f w=%.3f",
    cones.size(), target_point.has_value() ? "yes" : "no",
    drive_cmd.twist.linear.x, drive_cmd.twist.angular.z);
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConeDrive>());
  rclcpp::shutdown();
  return 0;
}
