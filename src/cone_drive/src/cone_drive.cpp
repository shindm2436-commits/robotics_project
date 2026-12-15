#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <limits>
#include <optional>
#include <string>
#include <termios.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace {

struct Point2D {
  double x;
  double y;
};

struct Cone {
  double x;
  double y;
};

}  // namespace

class ConeDrive : public rclcpp::Node {
public:
  ConeDrive() : Node("cone_drive") {
    look_distance_ = this->declare_parameter<double>("look_distance", 0.80);
    cluster_tolerance_ = this->declare_parameter<double>("cluster_tolerance", 0.08);
    min_cluster_points_ = this->declare_parameter<int>("min_cluster_points", 2);
    max_cluster_points_ = this->declare_parameter<int>("max_cluster_points", 30);
    speed_ = this->declare_parameter<double>("speed", 0.05);
    kp_ = this->declare_parameter<double>("kp", 1.0);
    single_cone_offset_ = this->declare_parameter<double>("single_cone_offset", 0.25);
    max_pair_dist_diff_ = this->declare_parameter<double>("max_pair_dist_diff", 0.35);
    smoothing_alpha_ = this->declare_parameter<double>("smoothing_alpha", 0.5);
    max_yaw_rate_ = this->declare_parameter<double>("max_yaw_rate", 1.2);
    min_curve_speed_ratio_ = this->declare_parameter<double>("min_curve_speed_ratio", 0.5);
    emergency_stop_dist_ = this->declare_parameter<double>("emergency_stop_dist", 0.22);

    param_cb_handle_ = this->add_on_set_parameters_callback(
      std::bind(&ConeDrive::on_parameters_set, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/cone_markers", 10);

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      std::bind(&ConeDrive::on_scan, this, std::placeholders::_1));

    setup_stdin();
    key_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&ConeDrive::on_key_timer, this));
  }

  ~ConeDrive() override {
    restore_stdin();
  }

private:
  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    double new_look_distance = look_distance_;
    double new_cluster_tolerance = cluster_tolerance_;
    int new_min_pts = min_cluster_points_;
    int new_max_pts = max_cluster_points_;
    double new_speed = speed_;
    double new_kp = kp_;
    double new_single_offset = single_cone_offset_;
    double new_max_pair_diff = max_pair_dist_diff_;
    double new_alpha = smoothing_alpha_;
    double new_max_yaw = max_yaw_rate_;
    double new_min_ratio = min_curve_speed_ratio_;
    double new_stop_dist = emergency_stop_dist_;

    for (const auto & p : params) {
      if (p.get_name() == "look_distance") {
        new_look_distance = p.as_double();
      } else if (p.get_name() == "cluster_tolerance") {
        new_cluster_tolerance = p.as_double();
      } else if (p.get_name() == "min_cluster_points") {
        new_min_pts = static_cast<int>(p.as_int());
      } else if (p.get_name() == "max_cluster_points") {
        new_max_pts = static_cast<int>(p.as_int());
      } else if (p.get_name() == "speed") {
        new_speed = p.as_double();
      } else if (p.get_name() == "kp") {
        new_kp = p.as_double();
      } else if (p.get_name() == "single_cone_offset") {
        new_single_offset = p.as_double();
      } else if (p.get_name() == "max_pair_dist_diff") {
        new_max_pair_diff = p.as_double();
      } else if (p.get_name() == "smoothing_alpha") {
        new_alpha = p.as_double();
      } else if (p.get_name() == "max_yaw_rate") {
        new_max_yaw = p.as_double();
      } else if (p.get_name() == "min_curve_speed_ratio") {
        new_min_ratio = p.as_double();
      } else if (p.get_name() == "emergency_stop_dist") {
        new_stop_dist = p.as_double();
      }
    }

    if (new_look_distance <= 0.16 || new_cluster_tolerance <= 0.0 ||
        new_min_pts < 1 || new_max_pts < new_min_pts ||
        new_speed < 0.0 || new_kp < 0.0 || new_single_offset < 0.0 ||
        new_max_pair_diff <= 0.0 || new_alpha <= 0.0 || new_alpha > 1.0 ||
        new_max_yaw < 0.0 || new_min_ratio < 0.1 || new_min_ratio > 1.0 ||
        new_stop_dist < 0.0) {
      result.successful = false;
      result.reason = "Invalid parameter range";
      return result;
    }

    look_distance_ = new_look_distance;
    cluster_tolerance_ = new_cluster_tolerance;
    min_cluster_points_ = new_min_pts;
    max_cluster_points_ = new_max_pts;
    speed_ = new_speed;
    kp_ = new_kp;
    single_cone_offset_ = new_single_offset;
    max_pair_dist_diff_ = new_max_pair_diff;
    smoothing_alpha_ = new_alpha;
    max_yaw_rate_ = new_max_yaw;
    min_curve_speed_ratio_ = new_min_ratio;
    emergency_stop_dist_ = new_stop_dist;
    return result;
  }

  std::vector<Point2D> extract_front_points(const sensor_msgs::msg::LaserScan & scan) const {
    std::vector<Point2D> pts;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r)) {
        continue;
      }
      if (r < 0.16f || static_cast<double>(r) > look_distance_) {
        continue;
      }
      const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double x = static_cast<double>(r) * std::cos(angle);
      const double y = static_cast<double>(r) * std::sin(angle);
      if (x > 0.0) {
        pts.push_back(Point2D{x, y});
      }
    }
    std::sort(pts.begin(), pts.end(), [](const Point2D & a, const Point2D & b) {
      return std::atan2(a.y, a.x) < std::atan2(b.y, b.x);
    });
    return pts;
  }

  std::vector<Cone> extract_cones(const std::vector<Point2D> & points) const {
    std::vector<Cone> cones;
    if (points.empty()) {
      return cones;
    }

    std::vector<Point2D> cluster{points.front()};
    auto flush_cluster = [&]() {
      const int cnt = static_cast<int>(cluster.size());
      if (cnt >= min_cluster_points_ && cnt <= max_cluster_points_) {
        double sum_x = 0.0;
        double sum_y = 0.0;
        for (const auto & p : cluster) {
          sum_x += p.x;
          sum_y += p.y;
        }
        cones.push_back(Cone{sum_x / cnt, sum_y / cnt});
      }
      cluster.clear();
    };

    for (size_t i = 1; i < points.size(); ++i) {
      const double dist = std::hypot(
        points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
      if (dist <= cluster_tolerance_) {
        cluster.push_back(points[i]);
      } else {
        flush_cluster();
        cluster.push_back(points[i]);
      }
    }
    flush_cluster();
    return cones;
  }

  std::optional<Point2D> compute_target(const std::vector<Cone> & cones) const {
    if (cones.empty()) {
      return std::nullopt;
    }

    const Cone * best_left = nullptr;
    double best_left_dist = std::numeric_limits<double>::infinity();
    const Cone * best_right = nullptr;
    double best_right_dist = std::numeric_limits<double>::infinity();
    const Cone * nearest_any = nullptr;
    double nearest_any_dist = std::numeric_limits<double>::infinity();

    for (const auto & c : cones) {
      const double d = std::hypot(c.x, c.y);
      if (d < nearest_any_dist) {
        nearest_any_dist = d;
        nearest_any = &c;
      }
      if (c.y > 0.0 && d < best_left_dist) {
        best_left_dist = d;
        best_left = &c;
      } else if (c.y < 0.0 && d < best_right_dist) {
        best_right_dist = d;
        best_right = &c;
      }
    }

    if (best_left != nullptr && best_right != nullptr) {
      if (std::abs(best_left_dist - best_right_dist) <= max_pair_dist_diff_) {
        return Point2D{
          0.5 * (best_left->x + best_right->x),
          0.5 * (best_left->y + best_right->y)};
      }
    }

    if (nearest_any != nullptr) {
      const double sign = (nearest_any->y >= 0.0) ? -1.0 : 1.0;
      return Point2D{
        nearest_any->x,
        nearest_any->y + sign * single_cone_offset_};
    }

    return std::nullopt;
  }

  void publish_markers(
    const std_msgs::msg::Header & header,
    const std::vector<Cone> & cones,
    const std::optional<Point2D> & target) {
    visualization_msgs::msg::MarkerArray array;

    visualization_msgs::msg::Marker clear_marker;
    clear_marker.header = header;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    array.markers.push_back(clear_marker);

    int id = 0;
    for (const auto & c : cones) {
      visualization_msgs::msg::Marker m;
      m.header = header;
      m.ns = "cones";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::CYLINDER;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position.x = c.x;
      m.pose.position.y = c.y;
      m.pose.position.z = 0.10;
      m.pose.orientation.w = 1.0;
      m.scale.x = 0.08;
      m.scale.y = 0.08;
      m.scale.z = 0.20;
      m.color.r = 1.0f;
      m.color.g = 0.5f;
      m.color.b = 0.0f;
      m.color.a = 0.9f;
      array.markers.push_back(m);
    }

    if (target.has_value()) {
      visualization_msgs::msg::Marker arrow;
      arrow.header = header;
      arrow.ns = "target";
      arrow.id = 0;
      arrow.type = visualization_msgs::msg::Marker::ARROW;
      arrow.action = visualization_msgs::msg::Marker::ADD;
      geometry_msgs::msg::Point p0;
      p0.x = 0.0;
      p0.y = 0.0;
      p0.z = 0.05;
      geometry_msgs::msg::Point p1;
      p1.x = target->x;
      p1.y = target->y;
      p1.z = 0.05;
      arrow.points.push_back(p0);
      arrow.points.push_back(p1);
      arrow.scale.x = 0.03;
      arrow.scale.y = 0.06;
      arrow.scale.z = 0.08;
      arrow.color.r = 0.0f;
      arrow.color.g = 1.0f;
      arrow.color.b = 0.2f;
      arrow.color.a = 0.95f;
      array.markers.push_back(arrow);
    }

    marker_pub_->publish(array);
  }

  void setup_stdin() {
    const int flags = ::fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags != -1) {
      orig_stdin_flags_ = flags;
      if (::fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK) != -1) {
        stdin_flags_saved_ = true;
      }
    }

    if (::isatty(STDIN_FILENO) == 1 && ::tcgetattr(STDIN_FILENO, &orig_termios_) == 0) {
      stdin_termios_saved_ = true;
      struct termios raw = orig_termios_;
      raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
      raw.c_cc[VMIN] = 0;
      raw.c_cc[VTIME] = 0;
      ::tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
  }

  void restore_stdin() {
    if (stdin_termios_saved_) {
      ::tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios_);
      stdin_termios_saved_ = false;
    }
    if (stdin_flags_saved_) {
      ::fcntl(STDIN_FILENO, F_SETFL, orig_stdin_flags_);
      stdin_flags_saved_ = false;
    }
  }

  void publish_stop() {
    smoothed_heading_.reset();
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();
    cmd.twist.linear.x = 0.0;
    cmd.twist.angular.z = 0.0;
    cmd_pub_->publish(cmd);
  }

  void on_key_timer() {
    char ch = 0;
    while (true) {
      const ssize_t n = ::read(STDIN_FILENO, &ch, 1);
      if (n == 1) {
        if (ch == ' ') {
          driving_enabled_ = !driving_enabled_;
          if (driving_enabled_) {
            RCLCPP_INFO(this->get_logger(), "DRIVING START");
          } else {
            publish_stop();
            RCLCPP_INFO(this->get_logger(), "DRIVING STOP");
          }
        }
        continue;
      }
      if (n < 0 && errno == EINTR) {
        continue;
      }
      break;
    }
  }

  void on_scan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    const auto front_points = extract_front_points(*msg);
    const auto cones = extract_cones(front_points);
    const auto target = compute_target(cones);
    publish_markers(msg->header, cones, target);

    if (!driving_enabled_) {
      publish_stop();
      return;
    }

    double min_front_dist = std::numeric_limits<double>::infinity();
    for (const auto & p : front_points) {
      min_front_dist = std::min(min_front_dist, std::hypot(p.x, p.y));
    }

    if (emergency_stop_dist_ > 0.0 && min_front_dist < emergency_stop_dist_) {
      publish_stop();
      return;
    }

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = this->now();

    double heading = 0.0;
    if (target.has_value()) {
      const double raw_heading = std::atan2(target->y, target->x);
      if (smoothed_heading_.has_value()) {
        heading = smoothing_alpha_ * raw_heading +
                  (1.0 - smoothing_alpha_) * (*smoothed_heading_);
      } else {
        heading = raw_heading;
      }
      smoothed_heading_ = heading;
    } else {
      smoothed_heading_.reset();
    }

    const double curve_factor = std::clamp(
      1.0 - std::abs(heading) / (M_PI * 0.5),
      min_curve_speed_ratio_,
      1.0);
    cmd.twist.linear.x = speed_ * curve_factor;

    const double raw_yaw = kp_ * heading;
    cmd.twist.angular.z = std::clamp(raw_yaw, -max_yaw_rate_, max_yaw_rate_);

    cmd_pub_->publish(cmd);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "cones=%zu target=%s v=%.3f w=%.3f",
      cones.size(),
      target.has_value() ? "yes" : "no",
      cmd.twist.linear.x,
      cmd.twist.angular.z);
  }

  double look_distance_{0.80};
  double cluster_tolerance_{0.08};
  int min_cluster_points_{2};
  int max_cluster_points_{30};
  double speed_{0.05};
  double kp_{1.0};
  double single_cone_offset_{0.25};
  double max_pair_dist_diff_{0.35};
  double smoothing_alpha_{0.5};
  double max_yaw_rate_{1.2};
  double min_curve_speed_ratio_{0.5};
  double emergency_stop_dist_{0.22};

  std::optional<double> smoothed_heading_;
  bool driving_enabled_{false};
  bool stdin_termios_saved_{false};
  bool stdin_flags_saved_{false};
  int orig_stdin_flags_{0};
  struct termios orig_termios_{};

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr key_timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ConeDrive>());
  rclcpp::shutdown();
  return 0;
}
