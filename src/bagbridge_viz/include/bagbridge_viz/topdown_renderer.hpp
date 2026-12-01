#pragma once

#include <tf2/LinearMath/Transform.hpp>
#include <tf2/buffer_core.hpp>

#include <ar_track_alvar_msgs/msg/alvar_markers.hpp>
#include <cstdint>
#include <deque>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <map>
#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <object_msgs/msg/objects.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

namespace bagbridge_viz {

struct ViewOptions {
  int width = 1280;
  int height = 720;
  double pixels_per_meter = 50.0;
  std::string fixed_frame = "map";
  /// Frame the view follows (and draws as the robot); empty for a static view at `center`.
  std::string follow_frame = "base_link";
  cv::Point2d center{0.0, 0.0};
  double follow_smoothing = 0.2;  ///< 0..1, fraction of the gap closed per frame.
  double robot_radius = 0.3;
  /// Point cloud points outside this height band (in the fixed frame) are not drawn;
  /// the default hides the floor and the ceiling.
  double cloud_min_z = 0.1;
  double cloud_max_z = 2.0;
  int cloud_stride = 3;
  /// Hide markers and tracked objects that have not been updated for this long.
  double stale_after = 1.5;
  std::string camera_topic;  ///< Image shown as inset; empty: the first one seen.
  double camera_width = 0.32;  ///< Inset width as a fraction of the frame width; 0 hides it.
  std::string title;
};

/// Draws a top-down view of a robot's world from ROS2 messages, entirely off-screen.
///
/// Feed messages in time order with the add_* functions, then call render() for each frame.
/// Geometry is transformed into the fixed frame with a tf2 buffer fed from /tf and /tf_static.
class TopDownRenderer {
public:
  explicit TopDownRenderer(ViewOptions options);

  /// Sets the current bag time; call before adding each message. Used to age out markers
  /// and tracked objects that stop being updated.
  void advance(std::int64_t now_ns) { latest_ns_ = std::max(latest_ns_, now_ns); }

  void add_transform(geometry_msgs::msg::TransformStamped t, bool is_static);
  void add_grid(const std::string& topic, const nav_msgs::msg::OccupancyGrid& grid);
  void add_grid_update(const std::string& topic, const map_msgs::msg::OccupancyGridUpdate& update);
  void add_cloud(const std::string& topic, const sensor_msgs::msg::PointCloud2& cloud);
  void add_markers(const std::string& topic, const visualization_msgs::msg::MarkerArray& markers);
  void add_objects(const std::string& topic, const object_msgs::msg::Objects& objects);
  void add_alvar(const std::string& topic, const ar_track_alvar_msgs::msg::AlvarMarkers& markers);
  void add_path(const std::string& topic, const nav_msgs::msg::Path& path);
  void add_pose(const std::string& topic, const geometry_msgs::msg::PoseStamped& pose);
  /// `bgr` must be an 8-bit, 3-channel image.
  void add_image(const std::string& topic, cv::Mat bgr);

  /// Renders the scene as of bag time `now_ns` (BGR, width x height).
  [[nodiscard]] cv::Mat render(std::int64_t now_ns);

  [[nodiscard]] const ViewOptions& options() const noexcept { return opts_; }

private:
  struct Grid {
    nav_msgs::msg::OccupancyGrid msg;
    cv::Mat bgra;
    bool costmap = false;
  };
  struct CloudPoint {
    float x;
    float y;
    cv::Vec3b color;
  };
  struct StampedMarker {
    visualization_msgs::msg::Marker marker;
    std::int64_t received_ns = 0;
  };
  struct Track {
    std::string id;
    int label = 0;
    float confidence = 0;
    cv::Point2d position;
    cv::Point2d velocity;
    std::deque<cv::Point2d> trail;
    std::int64_t last_seen_ns = 0;
  };

  [[nodiscard]] std::optional<tf2::Transform> lookup(const std::string& frame, std::int64_t stamp_ns);
  [[nodiscard]] cv::Point to_screen(double x, double y) const;
  [[nodiscard]] cv::Point to_screen(const tf2::Vector3& p) const { return to_screen(p.x(), p.y()); }
  [[nodiscard]] int meters(double m) const;

  void draw_grid(cv::Mat& canvas, const Grid& grid, std::int64_t now_ns);
  void draw_metric_grid(cv::Mat& canvas) const;
  void draw_marker(cv::Mat& canvas, const visualization_msgs::msg::Marker& m);
  void draw_tracks(cv::Mat& canvas, std::int64_t now_ns);
  void draw_robot(cv::Mat& canvas, std::int64_t now_ns);
  void draw_hud(cv::Mat& canvas, std::int64_t now_ns) const;
  void draw_inset(cv::Mat& canvas) const;

  ViewOptions opts_;
  tf2::BufferCore tf_;
  std::int64_t latest_ns_ = 0;
  std::optional<cv::Point2d> center_;
  std::deque<cv::Point2d> robot_trail_;

  std::map<std::string, Grid> grids_;
  std::map<std::string, std::vector<CloudPoint>> clouds_;
  std::map<std::string, std::map<std::pair<std::string, int>, StampedMarker>> markers_;
  std::map<std::string, std::map<std::string, Track>> tracks_;
  std::map<std::string, nav_msgs::msg::Path> paths_;
  std::map<std::string, geometry_msgs::msg::PoseStamped> poses_;
  std::map<std::string, cv::Mat> images_;
};

}  // namespace bagbridge_viz
