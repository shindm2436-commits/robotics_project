#include "cone_drive/cone_drive.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <queue>
#include <utility>

using cone_drive::Cone;
using cone_drive::DriveParams;
using cone_drive::Point2D;
using cone_drive::WallChains;

ConeDrive::ConeDrive()
: Node("cone_drive"),
  grid_obs_(kGridTotal, 0),
  grid_clearance_(kGridTotal, 1.0),
  grid_src_r_(kGridTotal, -1),
  grid_src_c_(kGridTotal, -1),
  dijkstra_dist_(kGridTotal, std::numeric_limits<double>::infinity()),
  dijkstra_parent_(kGridTotal, -1) {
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

double ConeDrive::normalize_angle(double angle_rad) {
  return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

double ConeDrive::smooth_angle(double prev_rad, double raw_rad, double alpha) {
  const double diff = normalize_angle(raw_rad - prev_rad);
  return normalize_angle(prev_rad + alpha * diff);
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
  params_.min_gate_width =
    this->declare_parameter<double>("min_gate_width", params_.min_gate_width);
  params_.smoothing_alpha =
    this->declare_parameter<double>("smoothing_alpha", params_.smoothing_alpha);
  params_.max_yaw_rate = this->declare_parameter<double>("max_yaw_rate", params_.max_yaw_rate);
  params_.min_curve_speed_ratio =
    this->declare_parameter<double>("min_curve_speed_ratio", params_.min_curve_speed_ratio);
  params_.emergency_stop_dist =
    this->declare_parameter<double>("emergency_stop_dist", params_.emergency_stop_dist);
}

bool ConeDrive::apply_parameter(DriveParams & target_params, const rclcpp::Parameter & param) {
  static constexpr std::array<std::pair<const char *, double DriveParams::*>, 9> kDoubleParams{{
    {"look_distance", &DriveParams::look_distance},
    {"cluster_tolerance", &DriveParams::cluster_tolerance},
    {"speed", &DriveParams::speed},
    {"kp", &DriveParams::kp},
    {"min_gate_width", &DriveParams::min_gate_width},
    {"smoothing_alpha", &DriveParams::smoothing_alpha},
    {"max_yaw_rate", &DriveParams::max_yaw_rate},
    {"min_curve_speed_ratio", &DriveParams::min_curve_speed_ratio},
    {"emergency_stop_dist", &DriveParams::emergency_stop_dist},
  }};
  for (const auto & [param_name, field_ptr] : kDoubleParams) {
    if (param.get_name() == param_name) {
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          param.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        return false;
      }
      target_params.*field_ptr =
        (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
          ? static_cast<double>(param.as_int())
          : param.as_double();
      return true;
    }
  }
  if (param.get_name() == "min_cluster_points") {
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
      return false;
    }
    target_params.min_cluster_points = static_cast<int>(param.as_int());
  } else if (param.get_name() == "max_cluster_points") {
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
      return false;
    }
    target_params.max_cluster_points = static_cast<int>(param.as_int());
  }
  return true;
}

bool ConeDrive::are_params_valid(const DriveParams & params) {
  const bool finite_doubles =
    std::isfinite(params.look_distance) && std::isfinite(params.cluster_tolerance) &&
    std::isfinite(params.speed) && std::isfinite(params.kp) &&
    std::isfinite(params.min_gate_width) && std::isfinite(params.smoothing_alpha) &&
    std::isfinite(params.max_yaw_rate) && std::isfinite(params.min_curve_speed_ratio) &&
    std::isfinite(params.emergency_stop_dist);
  return finite_doubles && params.look_distance > 0.16 && params.cluster_tolerance > 0.0 &&
         params.min_cluster_points >= 1 &&
         params.max_cluster_points >= params.min_cluster_points &&
         params.speed >= 0.0 && params.kp >= 0.0 && params.min_gate_width > 0.0 &&
         params.smoothing_alpha > 0.0 && params.smoothing_alpha <= 1.0 &&
         params.max_yaw_rate >= 0.0 && params.min_curve_speed_ratio >= 0.1 &&
         params.min_curve_speed_ratio <= 1.0 && params.emergency_stop_dist >= 0.0;
}

rcl_interfaces::msg::SetParametersResult ConeDrive::on_parameters_set(
  const std::vector<rclcpp::Parameter> & params) {
  rcl_interfaces::msg::SetParametersResult result;
  DriveParams updated_params = params_;
  for (const auto & param : params) {
    if (!apply_parameter(updated_params, param)) {
      result.successful = false;
      result.reason = "Invalid parameter type";
      return result;
    }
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

bool ConeDrive::is_valid_scan(const sensor_msgs::msg::LaserScan::SharedPtr & scan_msg) {
  return scan_msg != nullptr && !scan_msg->ranges.empty() &&
         std::isfinite(scan_msg->angle_min) && std::isfinite(scan_msg->angle_increment) &&
         scan_msg->angle_increment != 0.0f && std::isfinite(scan_msg->range_min) &&
         std::isfinite(scan_msg->range_max);
}

std::vector<Point2D> ConeDrive::extract_front_points(
  const sensor_msgs::msg::LaserScan & scan_msg, double min_x) const {
  std::vector<Point2D> front_points;
  front_points.reserve(scan_msg.ranges.size() / 2);
  const float min_range = std::max(0.16f, scan_msg.range_min);
  const bool has_valid_range_max = scan_msg.range_max > scan_msg.range_min;
  for (size_t ray_idx = 0; ray_idx < scan_msg.ranges.size(); ++ray_idx) {
    const float range_m = scan_msg.ranges[ray_idx];
    if (!std::isfinite(range_m) || range_m < min_range ||
        (has_valid_range_max && range_m > scan_msg.range_max) ||
        static_cast<double>(range_m) > params_.look_distance) {
      continue;
    }
    const double angle_rad =
      scan_msg.angle_min + static_cast<double>(ray_idx) * scan_msg.angle_increment;
    const double x = static_cast<double>(range_m) * std::cos(angle_rad);
    const double y = static_cast<double>(range_m) * std::sin(angle_rad);
    if (x > min_x) {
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

std::vector<Cone> ConeDrive::extract_cones(
  const std::vector<Point2D> & front_points, double angle_increment) const {
  std::vector<Cone> cones;
  if (front_points.empty()) {
    return cones;
  }
  cones.reserve(16);
  std::vector<Point2D> cluster_points;
  cluster_points.reserve(32);
  cluster_points.push_back(front_points.front());
  const double abs_inc = std::abs(angle_increment);
  for (size_t idx = 1; idx < front_points.size(); ++idx) {
    const double point_gap = std::hypot(
      front_points[idx].x - front_points[idx - 1].x,
      front_points[idx].y - front_points[idx - 1].y);
    const double avg_range = 0.5 * (
      std::hypot(front_points[idx - 1].x, front_points[idx - 1].y) +
      std::hypot(front_points[idx].x, front_points[idx].y));
    const double adaptive_tol =
      std::max(params_.cluster_tolerance, avg_range * abs_inc * 2.5 + 0.02);
    if (point_gap > adaptive_tol) {
      flush_cluster_as_cone(cluster_points, cones);
    }
    cluster_points.push_back(front_points[idx]);
  }
  flush_cluster_as_cone(cluster_points, cones);
  return cones;
}

double ConeDrive::chain_step_cost(
  const std::vector<Cone> & cones, const std::vector<size_t> & chain, const Cone & candidate) {
  if (chain.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  const Cone & tip = cones[chain.back()];
  const double step_dist = std::hypot(candidate.x - tip.x, candidate.y - tip.y);
  if (step_dist < 0.10 || step_dist > 0.95) {
    return std::numeric_limits<double>::infinity();
  }
  if (chain.size() < 2) {
    if (candidate.x < tip.x - 0.22) {
      return std::numeric_limits<double>::infinity();
    }
    return 0.70 * step_dist + 0.65 * std::abs(candidate.y - tip.y);
  }
  const Cone & prev = cones[chain[chain.size() - 2]];
  const double prev_len = std::hypot(tip.x - prev.x, tip.y - prev.y);
  if (prev_len < 1e-6) {
    return step_dist;
  }
  const double ux = (tip.x - prev.x) / prev_len;
  const double uy = (tip.y - prev.y) / prev_len;
  const double dx = candidate.x - tip.x;
  const double dy = candidate.y - tip.y;
  const double align = (dx * ux + dy * uy) / step_dist;
  const double perp = std::abs(dx * uy - dy * ux);
  if (align <= 0.15 || perp > 0.46) {
    return std::numeric_limits<double>::infinity();
  }
  return step_dist * (1.25 - 0.65 * align);
}

WallChains ConeDrive::seed_wall_chains(
  const std::vector<Cone> & cones, std::vector<bool> & assigned, double min_gate_width) {
  WallChains chains;
  std::optional<size_t> best_l;
  std::optional<size_t> best_r;
  double best_pair_score = std::numeric_limits<double>::infinity();
  for (size_t idx_l = 0; idx_l < cones.size(); ++idx_l) {
    if (cones[idx_l].x <= -0.25 || cones[idx_l].y <= 0.0) {
      continue;
    }
    const double dist_l = std::hypot(cones[idx_l].x, cones[idx_l].y);
    if (dist_l > 0.95) {
      continue;
    }
    for (size_t idx_r = 0; idx_r < cones.size(); ++idx_r) {
      if (cones[idx_r].x <= -0.25 || cones[idx_r].y >= 0.0) {
        continue;
      }
      const double dist_r = std::hypot(cones[idx_r].x, cones[idx_r].y);
      const double dx = std::abs(cones[idx_l].x - cones[idx_r].x);
      const double lat_sep = cones[idx_l].y - cones[idx_r].y;
      const double sep = std::hypot(dx, lat_sep);
      if (dist_r > 0.95 || dx > 0.45 || lat_sep < min_gate_width * 0.70 ||
          sep < min_gate_width || sep > 0.95) {
        continue;
      }
      const double mid_x = 0.5 * (cones[idx_l].x + cones[idx_r].x);
      const double mid_y = 0.5 * (cones[idx_l].y + cones[idx_r].y);
      const double score = std::hypot(mid_x, mid_y) + 0.55 * dx +
                           0.45 * std::abs(mid_y) + 0.30 * std::abs(dist_l - dist_r);
      if (score < best_pair_score) {
        best_pair_score = score;
        best_l = idx_l;
        best_r = idx_r;
      }
    }
  }
  if (best_l.has_value() && best_r.has_value()) {
    assigned[*best_l] = true;
    assigned[*best_r] = true;
    chains.left.push_back(*best_l);
    chains.right.push_back(*best_r);
    return chains;
  }
  std::optional<size_t> nearest_idx;
  double nearest_dist = std::numeric_limits<double>::infinity();
  for (size_t idx = 0; idx < cones.size(); ++idx) {
    const double dist = std::hypot(cones[idx].x, cones[idx].y);
    if (cones[idx].x > -0.25 && dist <= 0.75 && dist < nearest_dist) {
      nearest_dist = dist;
      nearest_idx = idx;
    }
  }
  if (nearest_idx.has_value()) {
    assigned[*nearest_idx] = true;
    (cones[*nearest_idx].y >= 0.0 ? chains.left : chains.right).push_back(*nearest_idx);
  }
  return chains;
}

WallChains ConeDrive::build_wall_chains(
  const std::vector<Cone> & cones, double min_gate_width) {
  std::vector<bool> assigned(cones.size(), false);
  WallChains chains = seed_wall_chains(cones, assigned, min_gate_width);
  while (true) {
    double best_cost = std::numeric_limits<double>::infinity();
    std::optional<size_t> best_idx;
    bool add_to_left = true;
    for (size_t idx = 0; idx < cones.size(); ++idx) {
      if (assigned[idx]) {
        continue;
      }
      if (const double c_left = chain_step_cost(cones, chains.left, cones[idx]); c_left < best_cost) {
        best_cost = c_left;
        best_idx = idx;
        add_to_left = true;
      }
      if (const double c_right = chain_step_cost(cones, chains.right, cones[idx]);
          c_right < best_cost) {
        best_cost = c_right;
        best_idx = idx;
        add_to_left = false;
      }
    }
    if (!best_idx.has_value()) {
      break;
    }
    assigned[*best_idx] = true;
    (add_to_left ? chains.left : chains.right).push_back(*best_idx);
  }
  return chains;
}

bool ConeDrive::world_to_grid(double x, double y, int & row, int & col) {
  col = static_cast<int>(std::floor((x - kGridMinX) / kGridRes));
  row = static_cast<int>(std::floor((y - kGridMinY) / kGridRes));
  return row >= 0 && row < kGridRows && col >= 0 && col < kGridCols;
}

Point2D ConeDrive::grid_to_world(int row, int col) {
  return Point2D{
    kGridMinX + (static_cast<double>(col) + 0.5) * kGridRes,
    kGridMinY + (static_cast<double>(row) + 0.5) * kGridRes};
}

void ConeDrive::mark_disk(
  std::vector<uint8_t> & obs, double cx, double cy, double radius) {
  int center_r = 0;
  int center_c = 0;
  if (!world_to_grid(cx, cy, center_r, center_c)) {
    return;
  }
  const int cell_rad = static_cast<int>(std::ceil(radius / kGridRes));
  for (int dr = -cell_rad; dr <= cell_rad; ++dr) {
    for (int dc = -cell_rad; dc <= cell_rad; ++dc) {
      const int rr = center_r + dr;
      const int cc = center_c + dc;
      if (rr >= 0 && rr < kGridRows && cc >= 0 && cc < kGridCols &&
          std::hypot(dr * kGridRes, dc * kGridRes) <= radius) {
        obs[static_cast<size_t>(rr * kGridCols + cc)] = 1;
      }
    }
  }
}

void ConeDrive::draw_wall_segment(
  std::vector<uint8_t> & obs, const Point2D & p0, const Point2D & p1, double radius) {
  const double len = std::hypot(p1.x - p0.x, p1.y - p0.y);
  const int steps = std::max(1, static_cast<int>(std::ceil(len / (kGridRes * 0.75))));
  for (int step = 0; step <= steps; ++step) {
    const double ratio = static_cast<double>(step) / static_cast<double>(steps);
    mark_disk(obs, p0.x + ratio * (p1.x - p0.x), p0.y + ratio * (p1.y - p0.y), radius);
  }
}

void ConeDrive::draw_chain_walls(
  std::vector<uint8_t> & obs, const std::vector<Cone> & cones, const std::vector<size_t> & chain) {
  if (chain.empty()) {
    return;
  }
  const Cone & first = cones[chain.front()];
  if (first.x > 0.0) {
    draw_wall_segment(obs, Point2D{kGridMinX, first.y}, Point2D{first.x, first.y}, 0.035);
  }
  for (size_t idx = 1; idx < chain.size(); ++idx) {
    const Cone & a = cones[chain[idx - 1]];
    const Cone & b = cones[chain[idx]];
    draw_wall_segment(obs, Point2D{a.x, a.y}, Point2D{b.x, b.y}, 0.035);
  }
}

void ConeDrive::build_local_obstacle_grid(
  const std::vector<Cone> & cones, const WallChains & chains) {
  std::fill(grid_obs_.begin(), grid_obs_.end(), 0);
  for (const auto & cone : cones) {
    mark_disk(grid_obs_, cone.x, cone.y, 0.055);
  }
  draw_chain_walls(grid_obs_, cones, chains.left);
  draw_chain_walls(grid_obs_, cones, chains.right);
}

void ConeDrive::compute_clearance_grid() {
  std::fill(grid_clearance_.begin(), grid_clearance_.end(), 1.0);
  std::fill(grid_src_r_.begin(), grid_src_r_.end(), -1);
  std::fill(grid_src_c_.begin(), grid_src_c_.end(), -1);
  std::queue<int> bfs;
  for (int row = 0; row < kGridRows; ++row) {
    for (int col = 0; col < kGridCols; ++col) {
      const size_t idx = static_cast<size_t>(row * kGridCols + col);
      if (grid_obs_[idx] != 0) {
        grid_clearance_[idx] = 0.0;
        grid_src_r_[idx] = row;
        grid_src_c_[idx] = col;
        bfs.push(static_cast<int>(idx));
      }
    }
  }
  static constexpr std::array<int, 8> kDr{-1, -1, -1, 0, 0, 1, 1, 1};
  static constexpr std::array<int, 8> kDc{-1, 0, 1, -1, 1, -1, 0, 1};
  while (!bfs.empty()) {
    const int cur = bfs.front();
    bfs.pop();
    const int r = cur / kGridCols;
    const int c = cur % kGridCols;
    for (size_t d = 0; d < 8; ++d) {
      const int nr = r + kDr[d];
      const int nc = c + kDc[d];
      if (nr < 0 || nr >= kGridRows || nc < 0 || nc >= kGridCols) {
        continue;
      }
      const size_t nidx = static_cast<size_t>(nr * kGridCols + nc);
      const double ndist = std::hypot(nr - grid_src_r_[cur], nc - grid_src_c_[cur]) * kGridRes;
      if (grid_src_r_[nidx] == -1 || ndist < grid_clearance_[nidx]) {
        grid_clearance_[nidx] = ndist;
        grid_src_r_[nidx] = grid_src_r_[cur];
        grid_src_c_[nidx] = grid_src_c_[cur];
        bfs.push(static_cast<int>(nidx));
      }
    }
  }
}

std::vector<Point2D> ConeDrive::run_corridor_dijkstra(double min_clearance) {
  int start_r = 0;
  int start_c = 0;
  if (!world_to_grid(0.0, 0.0, start_r, start_c)) {
    return {};
  }
  const int start_idx = start_r * kGridCols + start_c;
  std::fill(dijkstra_dist_.begin(), dijkstra_dist_.end(), std::numeric_limits<double>::infinity());
  std::fill(dijkstra_parent_.begin(), dijkstra_parent_.end(), -1);
  using NodePair = std::pair<double, int>;
  std::priority_queue<NodePair, std::vector<NodePair>, std::greater<NodePair>> pq;
  dijkstra_dist_[static_cast<size_t>(start_idx)] = 0.0;
  pq.emplace(0.0, start_idx);

  static constexpr std::array<int, 8> kDr{-1, -1, -1, 0, 0, 1, 1, 1};
  static constexpr std::array<int, 8> kDc{-1, 0, 1, -1, 1, -1, 0, 1};
  const std::optional<double> prev_heading = prev_target_point_.has_value()
    ? std::optional<double>(std::atan2(prev_target_point_->y, prev_target_point_->x))
    : std::nullopt;
  const double goal_min_clear = std::max(min_clearance, 0.10);
  int best_goal = -1;
  double best_goal_score = -std::numeric_limits<double>::infinity();

  while (!pq.empty()) {
    const auto [cur_cost, cur] = pq.top();
    pq.pop();
    if (cur_cost > dijkstra_dist_[static_cast<size_t>(cur)]) {
      continue;
    }
    const int r = cur / kGridCols;
    const int c = cur % kGridCols;
    const Point2D wp = grid_to_world(r, c);
    const double cell_clear = grid_clearance_[static_cast<size_t>(cur)];
    if (wp.x > 0.18 && cell_clear >= goal_min_clear) {
      const double center_reward = std::min(cell_clear, 0.22);
      const double cont_penalty = prev_heading.has_value()
        ? 0.15 * std::abs(normalize_angle(std::atan2(wp.y, wp.x) - *prev_heading))
        : 0.0;
      const double range_reward = std::min(std::hypot(wp.x, wp.y), params_.look_distance);
      const double score = range_reward + 0.8 * center_reward -
                           0.22 * std::abs(wp.y) - 0.25 * cur_cost - cont_penalty;
      if (score > best_goal_score) {
        best_goal_score = score;
        best_goal = cur;
      }
    }
    for (size_t d = 0; d < 8; ++d) {
      const int nr = r + kDr[d];
      const int nc = c + kDc[d];
      if (nr < 0 || nr >= kGridRows || nc < start_c - 2 || nc >= kGridCols) {
        continue;
      }
      const size_t nidx = static_cast<size_t>(nr * kGridCols + nc);
      if (grid_clearance_[nidx] < min_clearance) {
        continue;
      }
      const double step_m = (kDr[d] != 0 && kDc[d] != 0) ? kGridRes * 1.41421356 : kGridRes;
      const double deficit = std::max(0.0, 0.25 - grid_clearance_[nidx]) / 0.25;
      const double ncost = cur_cost + step_m * (1.0 + 6.0 * deficit * deficit);
      if (ncost < dijkstra_dist_[nidx]) {
        dijkstra_dist_[nidx] = ncost;
        dijkstra_parent_[nidx] = cur;
        pq.emplace(ncost, static_cast<int>(nidx));
      }
    }
  }
  if (best_goal < 0) {
    return {};
  }
  std::vector<Point2D> path;
  for (int cur = best_goal; cur != -1; cur = dijkstra_parent_[static_cast<size_t>(cur)]) {
    path.push_back(grid_to_world(cur / kGridCols, cur % kGridCols));
  }
  std::reverse(path.begin(), path.end());
  return path;
}

std::vector<Point2D> ConeDrive::plan_local_track_path(const std::vector<Cone> & cones) {
  if (cones.empty()) {
    return {};
  }
  const WallChains chains = build_wall_chains(cones, params_.min_gate_width);
  build_local_obstacle_grid(cones, chains);
  compute_clearance_grid();
  for (const double min_clear : {0.11, 0.08}) {
    auto path = run_corridor_dijkstra(min_clear);
    if (path.size() >= 2) {
      return path;
    }
  }
  return {};
}

double ConeDrive::estimate_path_curvature(const std::vector<Point2D> & path) {
  if (path.size() < 3) {
    return 0.0;
  }
  const Point2D * mid_pt = &path[path.size() / 2];
  for (const auto & pt : path) {
    if (std::hypot(pt.x, pt.y) >= 0.35) {
      mid_pt = &pt;
      break;
    }
  }
  const Point2D * far_pt = &path.back();
  for (const auto & pt : path) {
    if (std::hypot(pt.x, pt.y) <= 0.85) {
      far_pt = &pt;
    }
  }
  const double v1x = mid_pt->x - path.front().x;
  const double v1y = mid_pt->y - path.front().y;
  const double v2x = far_pt->x - mid_pt->x;
  const double v2y = far_pt->y - mid_pt->y;
  double max_bend = 0.0;
  if (std::hypot(v1x, v1y) >= 0.10 && std::hypot(v2x, v2y) >= 0.10) {
    max_bend = std::abs(std::atan2(v1x * v2y - v1y * v2x, v1x * v2x + v1y * v2y));
  }
  const double base_heading = std::atan2(mid_pt->y, mid_pt->x);
  for (const auto & pt : path) {
    const double d = std::hypot(pt.x, pt.y);
    if (d >= 0.38 && d <= 0.85) {
      const double dev = std::abs(normalize_angle(std::atan2(pt.y, pt.x) - base_heading));
      max_bend = std::max(max_bend, dev);
    }
  }
  return max_bend;
}

std::optional<Point2D> ConeDrive::pick_lookahead_target(const std::vector<Point2D> & path) {
  if (path.size() < 2) {
    return std::nullopt;
  }
  const double bend_rad = estimate_path_curvature(path);
  const double bend_ratio = std::clamp((bend_rad - 0.20) / 0.45, 0.0, 1.0);
  const double look_m = 0.38 + 0.32 * bend_ratio;
  for (const auto & pt : path) {
    if (std::hypot(pt.x, pt.y) >= look_m) {
      return pt;
    }
  }
  return path.back();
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

visualization_msgs::msg::Marker ConeDrive::make_path_marker(
  const std_msgs::msg::Header & header, const std::vector<Point2D> & path) {
  visualization_msgs::msg::Marker line;
  line.header = header;
  line.ns = "path";
  line.id = 0;
  line.type = visualization_msgs::msg::Marker::LINE_STRIP;
  line.action = visualization_msgs::msg::Marker::ADD;
  line.pose.orientation.w = 1.0;
  line.scale.x = 0.025;
  line.color.g = 0.8f;
  line.color.b = 1.0f;
  line.color.a = 0.9f;
  line.points.reserve(path.size());
  for (const auto & pt : path) {
    geometry_msgs::msg::Point gp;
    gp.x = pt.x;
    gp.y = pt.y;
    gp.z = 0.03;
    line.points.push_back(gp);
  }
  return line;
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
  const std::vector<Point2D> & path,
  const std::optional<Point2D> & target_point) {
  visualization_msgs::msg::MarkerArray marker_array;
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.header = header;
  clear_marker.ns = "";
  clear_marker.id = 0;
  clear_marker.pose.orientation.w = 1.0;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  int marker_id = 0;
  for (const auto & cone : cones) {
    marker_array.markers.push_back(make_cone_marker(header, marker_id++, cone));
  }
  if (path.size() >= 2) {
    marker_array.markers.push_back(make_path_marker(header, path));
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
  prev_angular_z_.reset();
  prev_target_point_.reset();
  geometry_msgs::msg::TwistStamped stop_cmd;
  stop_cmd.header.stamp = this->now();
  stop_cmd.header.frame_id = "base_link";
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

bool ConeDrive::should_stop(const std::vector<Point2D> & points) const {
  if (!driving_enabled_) {
    return true;
  }
  if (params_.emergency_stop_dist <= 0.0) {
    return false;
  }
  static constexpr double kBodyHalfWidth = 0.14;
  const double turn_angle =
    smoothed_heading_.has_value() ? std::clamp(*smoothed_heading_, -0.7, 0.7) : 0.0;
  const double cos_t = std::cos(turn_angle);
  const double sin_t = std::sin(turn_angle);
  const bool is_turning = std::abs(turn_angle) > 0.25;
  const double side_stop_dist = std::min(params_.emergency_stop_dist, 0.18);

  for (const auto & point : points) {
    const double dist = std::hypot(point.x, point.y);
    const bool in_front = point.x > 0.0 && std::abs(point.y) < kBodyHalfWidth;
    const double rot_fwd = point.x * cos_t + point.y * sin_t;
    const double rot_lat = std::abs(-point.x * sin_t + point.y * cos_t);
    const bool in_turn_arc = rot_fwd > 0.0 && rot_lat < kBodyHalfWidth;
    if ((in_front || in_turn_arc) && dist < params_.emergency_stop_dist) {
      return true;
    }
    if (is_turning && point.x > -0.05 && std::abs(point.y) < 0.17 && dist < side_stop_dist) {
      return true;
    }
  }
  return false;
}

double ConeDrive::update_smoothed_heading(const std::optional<Point2D> & target_point) {
  if (!target_point.has_value()) {
    smoothed_heading_.reset();
    return 0.0;
  }
  const double raw_heading_rad = std::atan2(target_point->y, target_point->x);
  const double smoothed_heading_rad = smoothed_heading_.has_value()
    ? smooth_angle(*smoothed_heading_, raw_heading_rad, params_.smoothing_alpha)
    : raw_heading_rad;
  smoothed_heading_ = smoothed_heading_rad;
  return smoothed_heading_rad;
}

geometry_msgs::msg::TwistStamped ConeDrive::make_drive_command(
  double heading_rad, double path_bend_rad) {
  geometry_msgs::msg::TwistStamped drive_cmd;
  drive_cmd.header.stamp = this->now();
  drive_cmd.header.frame_id = "base_link";
  const double target_w = std::clamp(
    params_.kp * heading_rad, -params_.max_yaw_rate, params_.max_yaw_rate);
  static constexpr double kMaxYawStep = 0.25;
  const double limited_w = prev_angular_z_.has_value()
    ? std::clamp(target_w, *prev_angular_z_ - kMaxYawStep, *prev_angular_z_ + kMaxYawStep)
    : target_w;
  prev_angular_z_ = limited_w;

  const double yaw_ratio =
    (params_.max_yaw_rate > 1e-6) ? std::abs(limited_w) / params_.max_yaw_rate : 0.0;
  const double bend_severity = std::clamp((path_bend_rad - 0.15) / 0.45, 0.0, 1.0);
  const double turn_severity = std::max({std::abs(heading_rad) / 0.75, yaw_ratio, bend_severity});
  const double curve_speed_ratio = std::clamp(
    1.0 - 0.75 * turn_severity,
    params_.min_curve_speed_ratio,
    1.0);
  drive_cmd.twist.linear.x = params_.speed * curve_speed_ratio;
  drive_cmd.twist.angular.z = limited_w;
  return drive_cmd;
}

void ConeDrive::on_scan(const sensor_msgs::msg::LaserScan::SharedPtr scan_msg) {
  if (!is_valid_scan(scan_msg)) {
    publish_stop_command();
    return;
  }
  const auto all_points = extract_front_points(*scan_msg, -0.35);
  const auto all_cones = extract_cones(all_points, scan_msg->angle_increment);
  std::vector<Cone> front_cones;
  front_cones.reserve(all_cones.size());
  for (const auto & cone : all_cones) {
    if (cone.x > 0.0) {
      front_cones.push_back(cone);
    }
  }
  if (all_cones.empty()) {
    publish_markers(scan_msg->header, front_cones, {}, std::nullopt);
    publish_stop_command();
    return;
  }
  const auto path = plan_local_track_path(all_cones);
  const auto target_point = pick_lookahead_target(path);
  publish_markers(scan_msg->header, front_cones, path, target_point);

  if (should_stop(all_points) || path.size() < 2 || !target_point.has_value()) {
    publish_stop_command();
    return;
  }

  prev_target_point_ = target_point;
  const double path_bend_rad = estimate_path_curvature(path);
  const double heading_rad = update_smoothed_heading(target_point);
  const auto drive_cmd = make_drive_command(heading_rad, path_bend_rad);
  cmd_vel_publisher_->publish(drive_cmd);

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 1000,
    "cones=%zu target=yes v=%.3f w=%.3f",
    front_cones.size(), drive_cmd.twist.linear.x, drive_cmd.twist.angular.z);
}

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConeDrive>());
  rclcpp::shutdown();
  return 0;
}
