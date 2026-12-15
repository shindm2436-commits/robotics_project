#ifndef CONE_DRIVE__CONE_DRIVE_HPP_
#define CONE_DRIVE__CONE_DRIVE_HPP_

#include <termios.h>

#include <limits>
#include <optional>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/header.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace cone_drive {

struct Point2D {
  double x;
  double y;
};

struct Cone {
  double x;
  double y;
};

struct NearestCones {
  const Cone * left{nullptr};
  double left_dist{std::numeric_limits<double>::infinity()};
  const Cone * right{nullptr};
  double right_dist{std::numeric_limits<double>::infinity()};
  const Cone * any{nullptr};
  double any_dist{std::numeric_limits<double>::infinity()};
};

struct DriveParams {
  double look_distance{0.80};
  double cluster_tolerance{0.08};
  int min_cluster_points{2};
  int max_cluster_points{30};
  double speed{0.05};
  double kp{1.0};
  double single_cone_offset{0.25};
  double max_pair_dist_diff{0.35};
  double smoothing_alpha{0.5};
  double max_yaw_rate{1.2};
  double min_curve_speed_ratio{0.5};
  double emergency_stop_dist{0.22};
};

}  // namespace cone_drive

class ConeDrive : public rclcpp::Node {
public:
  ConeDrive();
  ~ConeDrive() override;

private:
  void declare_parameters();
  static void apply_parameter(
    cone_drive::DriveParams & target_params, const rclcpp::Parameter & param);
  static bool are_params_valid(const cone_drive::DriveParams & params);
  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & params);

  std::vector<cone_drive::Point2D> extract_front_points(
    const sensor_msgs::msg::LaserScan & scan_msg) const;
  void flush_cluster_as_cone(
    std::vector<cone_drive::Point2D> & cluster_points,
    std::vector<cone_drive::Cone> & cones) const;
  std::vector<cone_drive::Cone> extract_cones(
    const std::vector<cone_drive::Point2D> & front_points) const;
  static cone_drive::NearestCones find_nearest_cones(
    const std::vector<cone_drive::Cone> & cones);
  std::optional<cone_drive::Point2D> compute_target_point(
    const std::vector<cone_drive::Cone> & cones) const;

  static visualization_msgs::msg::Marker make_cone_marker(
    const std_msgs::msg::Header & header, int marker_id, const cone_drive::Cone & cone);
  static visualization_msgs::msg::Marker make_target_marker(
    const std_msgs::msg::Header & header, const cone_drive::Point2D & target_point);
  void publish_markers(
    const std_msgs::msg::Header & header,
    const std::vector<cone_drive::Cone> & cones,
    const std::optional<cone_drive::Point2D> & target_point);

  void configure_nonblocking_stdin();
  void restore_stdin_settings();
  void publish_stop_command();
  void poll_keyboard_toggle();

  bool should_stop(const std::vector<cone_drive::Point2D> & front_points) const;
  double update_smoothed_heading(
    const std::optional<cone_drive::Point2D> & target_point);
  geometry_msgs::msg::TwistStamped make_drive_command(double heading_rad);
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg);

  cone_drive::DriveParams params_;

  std::optional<double> smoothed_heading_;
  bool driving_enabled_{false};
  bool has_saved_termios_{false};
  bool has_saved_stdin_flags_{false};
  int saved_stdin_flags_{0};
  struct termios saved_termios_{};

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::TimerBase::SharedPtr keyboard_poll_timer_;
};

#endif  // CONE_DRIVE__CONE_DRIVE_HPP_
