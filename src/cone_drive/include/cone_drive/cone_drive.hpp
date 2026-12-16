#ifndef CONE_DRIVE__CONE_DRIVE_HPP_
#define CONE_DRIVE__CONE_DRIVE_HPP_

#include <termios.h>

#include <cstddef>
#include <cstdint>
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

struct WallChains {
  std::vector<size_t> left;
  std::vector<size_t> right;
};

struct DriveParams {
  double look_distance{1.00};
  double cluster_tolerance{0.08};
  int min_cluster_points{2};
  int max_cluster_points{60};
  double speed{0.12};
  double kp{1.2};
  double min_gate_width{0.42};
  double smoothing_alpha{0.5};
  double max_yaw_rate{1.3};
  double min_curve_speed_ratio{0.4};
  double emergency_stop_dist{0.20};
};

}  // namespace cone_drive

class ConeDrive : public rclcpp::Node {
public:
  ConeDrive();
  ~ConeDrive() override;

  static double normalize_angle(double angle_rad);
  static double smooth_angle(double prev_rad, double raw_rad, double alpha);

private:
  static constexpr double kGridRes = 0.02;
  static constexpr double kGridMinX = -0.30;
  static constexpr double kGridMinY = -0.70;
  static constexpr int kGridCols = 70;
  static constexpr int kGridRows = 70;
  static constexpr size_t kGridTotal = static_cast<size_t>(kGridRows * kGridCols);

  void declare_parameters();
  static bool apply_parameter(
    cone_drive::DriveParams & target_params, const rclcpp::Parameter & param);
  static bool are_params_valid(const cone_drive::DriveParams & params);
  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & params);

  static bool is_valid_scan(const sensor_msgs::msg::LaserScan::SharedPtr & scan_msg);
  std::vector<cone_drive::Point2D> extract_front_points(
    const sensor_msgs::msg::LaserScan & scan_msg, double min_x = 0.0) const;
  void flush_cluster_as_cone(
    std::vector<cone_drive::Point2D> & cluster_points,
    std::vector<cone_drive::Cone> & cones) const;
  std::vector<cone_drive::Cone> extract_cones(
    const std::vector<cone_drive::Point2D> & front_points,
    double angle_increment = 0.0) const;

  static double chain_step_cost(
    const std::vector<cone_drive::Cone> & cones,
    const std::vector<size_t> & chain, const cone_drive::Cone & candidate);
  static cone_drive::WallChains seed_wall_chains(
    const std::vector<cone_drive::Cone> & cones,
    std::vector<bool> & assigned, double min_gate_width);
  static cone_drive::WallChains build_wall_chains(
    const std::vector<cone_drive::Cone> & cones, double min_gate_width);

  static bool world_to_grid(double x, double y, int & row, int & col);
  static cone_drive::Point2D grid_to_world(int row, int col);
  static void mark_disk(
    std::vector<uint8_t> & obs, double cx, double cy, double radius);
  static void draw_wall_segment(
    std::vector<uint8_t> & obs,
    const cone_drive::Point2D & p0, const cone_drive::Point2D & p1, double radius);
  static void draw_chain_walls(
    std::vector<uint8_t> & obs,
    const std::vector<cone_drive::Cone> & cones, const std::vector<size_t> & chain);
  void build_local_obstacle_grid(
    const std::vector<cone_drive::Cone> & cones, const cone_drive::WallChains & chains);
  void compute_clearance_grid();
  std::vector<cone_drive::Point2D> run_corridor_dijkstra(double min_clearance);
  std::vector<cone_drive::Point2D> plan_local_track_path(
    const std::vector<cone_drive::Cone> & cones);
  static double estimate_path_curvature(const std::vector<cone_drive::Point2D> & path);
  static std::optional<cone_drive::Point2D> pick_lookahead_target(
    const std::vector<cone_drive::Point2D> & path);

  static visualization_msgs::msg::Marker make_cone_marker(
    const std_msgs::msg::Header & header, int marker_id, const cone_drive::Cone & cone);
  static visualization_msgs::msg::Marker make_path_marker(
    const std_msgs::msg::Header & header, const std::vector<cone_drive::Point2D> & path);
  static visualization_msgs::msg::Marker make_target_marker(
    const std_msgs::msg::Header & header, const cone_drive::Point2D & target_point);
  void publish_markers(
    const std_msgs::msg::Header & header,
    const std::vector<cone_drive::Cone> & cones,
    const std::vector<cone_drive::Point2D> & path,
    const std::optional<cone_drive::Point2D> & target_point);

  void configure_nonblocking_stdin();
  void restore_stdin_settings();
  void publish_stop_command();
  void poll_keyboard_toggle();

  bool should_stop(const std::vector<cone_drive::Point2D> & points) const;
  double update_smoothed_heading(
    const std::optional<cone_drive::Point2D> & target_point);
  geometry_msgs::msg::TwistStamped make_drive_command(
    double heading_rad, double path_bend_rad = 0.0);
  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg);

  cone_drive::DriveParams params_;

  std::optional<double> smoothed_heading_;
  std::optional<double> prev_angular_z_;
  std::optional<cone_drive::Point2D> prev_target_point_;
  bool driving_enabled_{false};
  bool has_saved_termios_{false};
  bool has_saved_stdin_flags_{false};
  int saved_stdin_flags_{0};
  struct termios saved_termios_{};

  std::vector<uint8_t> grid_obs_;
  std::vector<double> grid_clearance_;
  std::vector<int> grid_src_r_;
  std::vector<int> grid_src_c_;
  std::vector<double> dijkstra_dist_;
  std::vector<int> dijkstra_parent_;

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::TimerBase::SharedPtr keyboard_poll_timer_;
};

#endif  // CONE_DRIVE__CONE_DRIVE_HPP_
