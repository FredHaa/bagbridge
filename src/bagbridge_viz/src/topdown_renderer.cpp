#include "bagbridge_viz/topdown_renderer.hpp"

#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/exceptions.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <format>
#include <functional>
#include <opencv2/imgproc.hpp>

namespace bagbridge_viz {

namespace {

constexpr double kNs = 1e9;
const cv::Scalar kBackground(38, 36, 34);
const cv::Scalar kText(235, 235, 235);
const cv::Scalar kRobot(60, 200, 255);

std::string clean_frame(std::string f) {
  // ROS1 allowed (and often used) a leading slash; tf2 in ROS2 rejects it.
  if (!f.empty() && f.front() == '/') f.erase(0, 1);
  return f;
}

std::int64_t to_ns(const builtin_interfaces::msg::Time& t) {
  return static_cast<std::int64_t>(t.sec) * 1'000'000'000LL + t.nanosec;
}

tf2::Transform to_tf(const geometry_msgs::msg::Transform& t) {
  return tf2::Transform(tf2::Quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w),
                        tf2::Vector3(t.translation.x, t.translation.y, t.translation.z));
}

tf2::Transform to_tf(const geometry_msgs::msg::Pose& p) {
  tf2::Quaternion q(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
  if (q.length2() < 1e-9) q = tf2::Quaternion::getIdentity();  // uninitialised orientations are common
  return tf2::Transform(q.normalized(), tf2::Vector3(p.position.x, p.position.y, p.position.z));
}

double yaw_of(const tf2::Transform& t) {
  double roll = 0;
  double pitch = 0;
  double yaw = 0;
  tf2::Matrix3x3(t.getRotation()).getRPY(roll, pitch, yaw);
  return yaw;
}

cv::Scalar color_bgr(const std_msgs::msg::ColorRGBA& c) {
  return {std::clamp(c.b, 0.0F, 1.0F) * 255.0, std::clamp(c.g, 0.0F, 1.0F) * 255.0, std::clamp(c.r, 0.0F, 1.0F) * 255.0};
}

/// Stable, well-separated colour per track id.
cv::Scalar id_color(const std::string& id) {
  const auto h = std::hash<std::string>{}(id);
  cv::Mat hsv(1, 1, CV_8UC3, cv::Scalar(static_cast<double>((h * 37) % 180), 200, 255));
  cv::Mat bgr;
  cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
  const auto v = bgr.at<cv::Vec3b>(0, 0);
  return {static_cast<double>(v[0]), static_cast<double>(v[1]), static_cast<double>(v[2])};
}

std::string label_name(int label) {
  using O = object_msgs::msg::Object;
  switch (label) {
    case O::HUMAN: return "human";
    case O::BIN: return "bin";
    case O::CHAIR: return "chair";
    case O::TABLE: return "table";
    case O::TELEVISION: return "tv";
    default: return "label " + std::to_string(label);
  }
}

/// Text with a dark outline, readable on both the light map and the dark background.
void put_label(cv::Mat& canvas, const std::string& text, cv::Point at, const cv::Scalar& color, double scale = 0.45) {
  cv::putText(canvas, text, at, cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(20, 20, 20), 3, cv::LINE_AA);
  cv::putText(canvas, text, at, cv::FONT_HERSHEY_SIMPLEX, scale, color, 1, cv::LINE_AA);
}

/// Alpha-blends a BGRA layer onto a BGR canvas.
void blend(cv::Mat& canvas, const cv::Mat& layer) {
  for (int r = 0; r < canvas.rows; ++r) {
    auto* dst = canvas.ptr<cv::Vec3b>(r);
    const auto* src = layer.ptr<cv::Vec4b>(r);
    for (int c = 0; c < canvas.cols; ++c) {
      const int a = src[c][3];
      if (a == 0) continue;
      for (int k = 0; k < 3; ++k) dst[c][k] = static_cast<uchar>((src[c][k] * a + dst[c][k] * (255 - a)) / 255);
    }
  }
}

cv::Vec4b grid_color(std::int8_t v, bool costmap) {
  if (!costmap) {
    if (v < 0) return {0, 0, 0, 0};                   // unknown: background shows through
    if (v == 0) return {214, 212, 208, 255};          // free
    const auto shade = static_cast<uchar>(200 - 2 * std::min<int>(v, 100));
    return {shade, shade, shade, 255};                // occupied: darker with probability
  }
  if (v <= 0) return {0, 0, 0, 0};
  if (v >= 99) return {200, 60, 230, 200};            // inscribed / lethal
  const auto t = static_cast<double>(v) / 98.0;       // blue -> red cost gradient
  return {static_cast<uchar>(255 * (1 - t)), 40, static_cast<uchar>(255 * t), static_cast<uchar>(60 + 100 * t)};
}

}  // namespace

TopDownRenderer::TopDownRenderer(ViewOptions options)
    : opts_(std::move(options)), tf_(tf2::Duration(std::chrono::hours(4))) {}

// ---------------------------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------------------------

void TopDownRenderer::add_transform(geometry_msgs::msg::TransformStamped t, bool is_static) {
  t.header.frame_id = clean_frame(t.header.frame_id);
  t.child_frame_id = clean_frame(t.child_frame_id);
  try {
    tf_.setTransform(t, "bag", is_static);
  } catch (const tf2::TransformException&) {
    // Self-loops and similar recording mistakes: skip the transform, keep rendering.
  }
  latest_ns_ = std::max(latest_ns_, to_ns(t.header.stamp));
}

void TopDownRenderer::add_grid(const std::string& topic, const nav_msgs::msg::OccupancyGrid& grid) {
  Grid g;
  g.msg = grid;
  g.costmap = topic.find("costmap") != std::string::npos;
  const auto w = static_cast<int>(grid.info.width);
  const auto h = static_cast<int>(grid.info.height);
  g.bgra = cv::Mat(h, w, CV_8UC4);
  for (int y = 0; y < h; ++y) {
    auto* row = g.bgra.ptr<cv::Vec4b>(y);
    for (int x = 0; x < w; ++x) row[x] = grid_color(grid.data[static_cast<std::size_t>(y * w + x)], g.costmap);
  }
  grids_[topic] = std::move(g);
}

void TopDownRenderer::add_grid_update(const std::string& topic, const map_msgs::msg::OccupancyGridUpdate& u) {
  // "<grid>_updates" patches "<grid>".
  const std::string base = topic.ends_with("_updates") ? topic.substr(0, topic.size() - 8) : topic;
  const auto it = grids_.find(base);
  if (it == grids_.end()) return;
  auto& g = it->second;
  const auto gw = static_cast<int>(g.msg.info.width);
  const auto gh = static_cast<int>(g.msg.info.height);
  for (int y = 0; y < static_cast<int>(u.height); ++y) {
    for (int x = 0; x < static_cast<int>(u.width); ++x) {
      const int gx = u.x + x;
      const int gy = u.y + y;
      if (gx < 0 || gy < 0 || gx >= gw || gy >= gh) continue;
      const auto v = u.data[static_cast<std::size_t>(y * static_cast<int>(u.width) + x)];
      g.msg.data[static_cast<std::size_t>(gy * gw + gx)] = v;
      g.bgra.at<cv::Vec4b>(gy, gx) = grid_color(v, g.costmap);
    }
  }
}

void TopDownRenderer::add_cloud(const std::string& topic, const sensor_msgs::msg::PointCloud2& cloud) {
  const auto stamp = to_ns(cloud.header.stamp);
  const auto tf = lookup(cloud.header.frame_id, stamp);
  if (!tf) return;

  int ox = -1;
  int oy = -1;
  int oz = -1;
  int orgb = -1;
  for (const auto& f : cloud.fields) {
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32 && f.name != "rgb" && f.name != "rgba") continue;
    if (f.name == "x") ox = static_cast<int>(f.offset);
    if (f.name == "y") oy = static_cast<int>(f.offset);
    if (f.name == "z") oz = static_cast<int>(f.offset);
    if (f.name == "rgb" || f.name == "rgba") orgb = static_cast<int>(f.offset);
  }
  if (ox < 0 || oy < 0 || oz < 0) return;

  auto& out = clouds_[topic];
  out.clear();
  const std::size_t n = static_cast<std::size_t>(cloud.width) * cloud.height;
  const auto stride = static_cast<std::size_t>(std::max(1, opts_.cloud_stride));
  for (std::size_t i = 0; i < n; i += stride) {
    const auto* p = cloud.data.data() + i * cloud.point_step;
    float xyz[3];
    std::memcpy(&xyz[0], p + ox, 4);
    std::memcpy(&xyz[1], p + oy, 4);
    std::memcpy(&xyz[2], p + oz, 4);
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) continue;
    const auto w = *tf * tf2::Vector3(xyz[0], xyz[1], xyz[2]);
    if (w.z() < opts_.cloud_min_z || w.z() > opts_.cloud_max_z) continue;
    cv::Vec3b color(200, 200, 200);
    if (orgb >= 0) {
      std::uint32_t rgb = 0;
      std::memcpy(&rgb, p + orgb, 4);
      color = {static_cast<uchar>(rgb & 0xff), static_cast<uchar>((rgb >> 8) & 0xff), static_cast<uchar>((rgb >> 16) & 0xff)};
    }
    out.push_back({static_cast<float>(w.x()), static_cast<float>(w.y()), color});
  }
}

void TopDownRenderer::add_markers(const std::string& topic, const visualization_msgs::msg::MarkerArray& markers) {
  using M = visualization_msgs::msg::Marker;
  auto& store = markers_[topic];
  for (const auto& m : markers.markers) {
    if (m.action == M::DELETEALL) {
      store.clear();
    } else if (m.action == M::DELETE) {
      store.erase({m.ns, m.id});
    } else {
      auto& s = store[{m.ns, m.id}];
      s.marker = m;
      s.marker.header.frame_id = clean_frame(m.header.frame_id);
      s.received_ns = latest_ns_;
    }
  }
}

void TopDownRenderer::add_objects(const std::string& topic, const object_msgs::msg::Objects& objects) {
  auto& tracks = tracks_[topic];
  for (const auto& o : objects.objects) {
    if (o.poses.empty()) continue;
    const auto& frame = !o.header.frame_id.empty() ? o.header.frame_id : objects.header.frame_id;
    const auto stamp = to_ns(o.header.stamp) != 0 ? to_ns(o.header.stamp) : to_ns(objects.header.stamp);
    const auto tf = lookup(frame, stamp);
    if (!tf) continue;

    auto& t = tracks[o.id];
    t.id = o.id;
    t.label = o.label;
    t.confidence = o.confidence;
    const auto& pp = o.poses.front().pose.position;
    const auto p = *tf * tf2::Vector3(pp.x, pp.y, pp.z);
    t.position = {p.x(), p.y()};
    if (!o.twists.empty()) {
      const auto& v = o.twists.front().twist.linear;
      const auto vw = tf2::quatRotate(tf->getRotation(), tf2::Vector3(v.x, v.y, v.z));
      t.velocity = {vw.x(), vw.y()};
    }
    if (t.trail.empty() || cv::norm(t.trail.back() - t.position) > 0.03) t.trail.push_back(t.position);
    while (t.trail.size() > 120) t.trail.pop_front();
    t.last_seen_ns = latest_ns_;
  }
}

void TopDownRenderer::add_alvar(const std::string& topic, const ar_track_alvar_msgs::msg::AlvarMarkers& markers) {
  // Shown as cubes with the tag id, reusing the marker pipeline.
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);
  for (const auto& a : markers.markers) {
    visualization_msgs::msg::Marker m;
    m.header = a.pose.header.frame_id.empty() ? a.header : a.pose.header;
    m.ns = "tag";
    m.id = static_cast<int>(a.id);
    m.type = visualization_msgs::msg::Marker::CUBE;
    m.pose = a.pose.pose;
    m.scale.x = m.scale.y = m.scale.z = 0.15;
    m.color.r = 1.0F;
    m.color.g = 0.85F;
    m.color.a = 1.0F;
    m.text = "tag " + std::to_string(a.id);
    array.markers.push_back(m);
  }
  add_markers(topic, array);
}

void TopDownRenderer::add_path(const std::string& topic, const nav_msgs::msg::Path& path) { paths_[topic] = path; }

void TopDownRenderer::add_pose(const std::string& topic, const geometry_msgs::msg::PoseStamped& pose) {
  poses_[topic] = pose;
}

void TopDownRenderer::add_image(const std::string& topic, cv::Mat bgr) { images_[topic] = std::move(bgr); }

// ---------------------------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------------------------

std::optional<tf2::Transform> TopDownRenderer::lookup(const std::string& frame, std::int64_t stamp_ns) {
  const auto f = clean_frame(frame);
  if (f.empty() || f == opts_.fixed_frame) return tf2::Transform::getIdentity();
  try {
    return to_tf(tf_.lookupTransform(opts_.fixed_frame, f, tf2::TimePoint(std::chrono::nanoseconds(stamp_ns))).transform);
  } catch (const tf2::TransformException&) {
  }
  try {  // Outside the buffered interval (e.g. sensor data older than the first /tf): use the latest.
    return to_tf(tf_.lookupTransform(opts_.fixed_frame, f, tf2::TimePointZero).transform);
  } catch (const tf2::TransformException&) {
    return std::nullopt;
  }
}

cv::Point TopDownRenderer::to_screen(double x, double y) const {
  const auto c = center_.value_or(opts_.center);
  return {static_cast<int>(std::lround(opts_.width / 2.0 + (x - c.x) * opts_.pixels_per_meter)),
          static_cast<int>(std::lround(opts_.height / 2.0 - (y - c.y) * opts_.pixels_per_meter))};
}

int TopDownRenderer::meters(double m) const {
  return std::max(1, static_cast<int>(std::lround(m * opts_.pixels_per_meter)));
}

void TopDownRenderer::draw_grid(cv::Mat& canvas, const Grid& g, std::int64_t now_ns) {
  const auto frame_tf = lookup(g.msg.header.frame_id, now_ns);
  if (!frame_tf || g.bgra.empty()) return;
  const auto t = *frame_tf * to_tf(g.msg.info.origin);
  const double yaw = yaw_of(t);
  const double s = opts_.pixels_per_meter * g.msg.info.resolution;
  const auto c = center_.value_or(opts_.center);
  // Affine map from grid cell (u, v) to screen pixels (y axis flipped).
  const cv::Matx23d m(s * std::cos(yaw), -s * std::sin(yaw), opts_.width / 2.0 + (t.getOrigin().x() - c.x) * opts_.pixels_per_meter,
                      -s * std::sin(yaw), -s * std::cos(yaw), opts_.height / 2.0 - (t.getOrigin().y() - c.y) * opts_.pixels_per_meter);
  cv::Mat layer;
  cv::warpAffine(g.bgra, layer, m, canvas.size(), cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0, 0));
  blend(canvas, layer);
}

void TopDownRenderer::draw_metric_grid(cv::Mat& canvas) const {
  const auto c = center_.value_or(opts_.center);
  const double half_w = opts_.width / 2.0 / opts_.pixels_per_meter;
  const double half_h = opts_.height / 2.0 / opts_.pixels_per_meter;
  const cv::Scalar line(58, 56, 54);
  for (double x = std::floor(c.x - half_w); x <= c.x + half_w; x += 1.0) {
    cv::line(canvas, to_screen(x, c.y - half_h), to_screen(x, c.y + half_h), line, 1);
  }
  for (double y = std::floor(c.y - half_h); y <= c.y + half_h; y += 1.0) {
    cv::line(canvas, to_screen(c.x - half_w, y), to_screen(c.x + half_w, y), line, 1);
  }
}

void TopDownRenderer::draw_marker(cv::Mat& canvas, const visualization_msgs::msg::Marker& m) {
  using M = visualization_msgs::msg::Marker;
  const auto frame = lookup(m.header.frame_id, to_ns(m.header.stamp));
  if (!frame) return;
  const auto pose = *frame * to_tf(m.pose);
  const auto color = color_bgr(m.color);
  const auto center = to_screen(pose.getOrigin());
  const auto point = [&](const geometry_msgs::msg::Point& p) { return to_screen(pose * tf2::Vector3(p.x, p.y, p.z)); };
  const auto point_color = [&](std::size_t i) { return i < m.colors.size() ? color_bgr(m.colors[i]) : color; };
  const int thickness = std::max(1, meters(m.scale.x));

  switch (m.type) {
    case M::ARROW: {
      cv::Point a = center;
      cv::Point b = to_screen(pose * tf2::Vector3(std::max(m.scale.x, 0.2), 0, 0));
      if (m.points.size() >= 2) {
        a = point(m.points[0]);
        b = point(m.points[1]);
      }
      cv::arrowedLine(canvas, a, b, color, 2, cv::LINE_AA, 0, 0.3);
      break;
    }
    case M::CUBE:
    case M::CUBE_LIST: {
      const auto draw_cube = [&](const tf2::Vector3& c, const cv::Scalar& col) {
        const auto sc = to_screen(c);
        const cv::RotatedRect r(sc, cv::Size2f(static_cast<float>(meters(m.scale.x)), static_cast<float>(meters(m.scale.y))),
                                static_cast<float>(-yaw_of(pose) * 180.0 / CV_PI));
        cv::Point2f v[4];
        r.points(v);
        std::vector<cv::Point> poly(v, v + 4);
        cv::fillConvexPoly(canvas, poly, col, cv::LINE_AA);
      };
      if (m.type == M::CUBE) draw_cube(pose.getOrigin(), color);
      for (std::size_t i = 0; i < m.points.size(); ++i) {
        draw_cube(pose * tf2::Vector3(m.points[i].x, m.points[i].y, m.points[i].z), point_color(i));
      }
      if (!m.text.empty()) put_label(canvas, m.text, center + cv::Point(8, -8), kText);
      break;
    }
    case M::SPHERE:
    case M::CYLINDER:
      cv::circle(canvas, center, std::max(2, meters(m.scale.x / 2)), color, cv::FILLED, cv::LINE_AA);
      break;
    case M::SPHERE_LIST:
    case M::POINTS:
      for (std::size_t i = 0; i < m.points.size(); ++i) {
        cv::circle(canvas, point(m.points[i]), std::max(1, meters(m.scale.x / 2)), point_color(i), cv::FILLED);
      }
      break;
    case M::LINE_STRIP:
      for (std::size_t i = 1; i < m.points.size(); ++i) {
        cv::line(canvas, point(m.points[i - 1]), point(m.points[i]), point_color(i), thickness, cv::LINE_AA);
      }
      break;
    case M::LINE_LIST:
      for (std::size_t i = 1; i < m.points.size(); i += 2) {
        cv::line(canvas, point(m.points[i - 1]), point(m.points[i]), point_color(i), thickness, cv::LINE_AA);
      }
      break;
    case M::TEXT_VIEW_FACING:
      put_label(canvas, m.text, center + cv::Point(6, 14), color);
      break;
    default:  // meshes and triangle lists: mark the position
      cv::drawMarker(canvas, center, color, cv::MARKER_DIAMOND, 10, 2);
      break;
  }
}

void TopDownRenderer::draw_tracks(cv::Mat& canvas, std::int64_t now_ns) {
  const auto stale = static_cast<std::int64_t>(opts_.stale_after * kNs);
  for (auto& [topic, tracks] : tracks_) {
    for (auto& [id, t] : tracks) {
      if (now_ns - t.last_seen_ns > stale) continue;
      const auto color = id_color(topic + id);
      for (std::size_t i = 1; i < t.trail.size(); ++i) {
        const double fade = static_cast<double>(i) / static_cast<double>(t.trail.size());
        cv::line(canvas, to_screen(t.trail[i - 1].x, t.trail[i - 1].y), to_screen(t.trail[i].x, t.trail[i].y),
                 color * (0.3 + 0.7 * fade), 2, cv::LINE_AA);
      }
      const auto p = to_screen(t.position.x, t.position.y);
      cv::circle(canvas, p, meters(0.25), color, cv::FILLED, cv::LINE_AA);
      cv::circle(canvas, p, meters(0.25), cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
      if (cv::norm(t.velocity) > 0.05) {
        cv::arrowedLine(canvas, p, to_screen(t.position.x + t.velocity.x, t.position.y + t.velocity.y), color, 2,
                        cv::LINE_AA, 0, 0.25);
      }
      const auto text = std::format("#{} {} {:.0f}%", id, label_name(t.label), t.confidence * 100.0F);
      put_label(canvas, text, p + cv::Point(meters(0.25) + 4, 4), kText);
    }
  }
}

void TopDownRenderer::draw_robot(cv::Mat& canvas, std::int64_t now_ns) {
  if (opts_.follow_frame.empty()) return;
  const auto t = lookup(opts_.follow_frame, now_ns);
  if (!t) return;
  const cv::Point2d pos(t->getOrigin().x(), t->getOrigin().y());
  if (robot_trail_.empty() || cv::norm(robot_trail_.back() - pos) > 0.02) robot_trail_.push_back(pos);
  while (robot_trail_.size() > 2000) robot_trail_.pop_front();
  for (std::size_t i = 1; i < robot_trail_.size(); ++i) {
    cv::line(canvas, to_screen(robot_trail_[i - 1].x, robot_trail_[i - 1].y), to_screen(robot_trail_[i].x, robot_trail_[i].y),
             kRobot * 0.6, 2, cv::LINE_AA);
  }
  const auto p = to_screen(pos.x, pos.y);
  const auto front = to_screen(*t * tf2::Vector3(opts_.robot_radius * 1.6, 0, 0));
  cv::circle(canvas, p, meters(opts_.robot_radius), kRobot * 0.35, cv::FILLED, cv::LINE_AA);
  cv::circle(canvas, p, meters(opts_.robot_radius), kRobot, 2, cv::LINE_AA);
  cv::arrowedLine(canvas, p, front, kRobot, 2, cv::LINE_AA, 0, 0.3);
}

void TopDownRenderer::draw_inset(cv::Mat& canvas) const {
  const cv::Mat* img = nullptr;
  std::string name;
  if (const auto it = images_.find(opts_.camera_topic); it != images_.end()) {
    img = &it->second;
    name = it->first;
  } else if (opts_.camera_topic.empty() && !images_.empty()) {
    img = &images_.begin()->second;
    name = images_.begin()->first;
  }
  if (img == nullptr || img->empty() || opts_.camera_width <= 0.0) return;
  const int w = static_cast<int>(opts_.width * opts_.camera_width);
  const int h = w * img->rows / std::max(1, img->cols);
  const cv::Rect roi(canvas.cols - w - 12, 12, w, h);
  if (roi.y + roi.height + 20 > canvas.rows) return;
  cv::Mat small;
  cv::resize(*img, small, roi.size(), 0, 0, cv::INTER_AREA);
  small.copyTo(canvas(roi));
  cv::rectangle(canvas, roi, cv::Scalar(220, 220, 220), 1);
  cv::putText(canvas, name, {roi.x, roi.y + roi.height + 16}, cv::FONT_HERSHEY_SIMPLEX, 0.42, kText, 1, cv::LINE_AA);
}

void TopDownRenderer::draw_hud(cv::Mat& canvas, std::int64_t now_ns) const {
  const auto secs = static_cast<std::time_t>(now_ns / 1'000'000'000LL);
  std::tm tm{};
  gmtime_r(&secs, &tm);
  char when[64];
  std::strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S", &tm);
  const auto stamp = std::format("{}.{:03} UTC", when, (now_ns / 1'000'000) % 1000);

  cv::rectangle(canvas, {0, 0, 470, 58}, cv::Scalar(0, 0, 0), cv::FILLED);
  cv::putText(canvas, opts_.title, {12, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.6, kText, 1, cv::LINE_AA);
  cv::putText(canvas, stamp, {12, 46}, cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(180, 180, 180), 1, cv::LINE_AA);

  // Scale bar.
  const int bar = meters(2.0);
  const cv::Point a(16, canvas.rows - 20);
  cv::line(canvas, a, a + cv::Point(bar, 0), kText, 2);
  cv::line(canvas, a + cv::Point(0, -5), a + cv::Point(0, 5), kText, 2);
  cv::line(canvas, a + cv::Point(bar, -5), a + cv::Point(bar, 5), kText, 2);
  cv::putText(canvas, "2 m", a + cv::Point(bar + 8, 5), cv::FONT_HERSHEY_SIMPLEX, 0.45, kText, 1, cv::LINE_AA);
}

cv::Mat TopDownRenderer::render(std::int64_t now_ns) {
  // Camera: follow the robot smoothly, or stay put.
  if (!opts_.follow_frame.empty()) {
    if (const auto t = lookup(opts_.follow_frame, now_ns)) {
      const cv::Point2d target(t->getOrigin().x(), t->getOrigin().y());
      center_ = center_ ? *center_ + (target - *center_) * opts_.follow_smoothing : target;
    }
  }

  cv::Mat canvas(opts_.height, opts_.width, CV_8UC3, kBackground);
  draw_metric_grid(canvas);
  for (const auto& [topic, g] : grids_) {
    if (!g.costmap) draw_grid(canvas, g, now_ns);
  }
  for (const auto& [topic, g] : grids_) {
    if (g.costmap) draw_grid(canvas, g, now_ns);
  }
  for (const auto& [topic, pts] : clouds_) {
    for (const auto& p : pts) {
      const auto s = to_screen(p.x, p.y);
      if (s.x >= 1 && s.y >= 1 && s.x < canvas.cols - 1 && s.y < canvas.rows - 1) {
        canvas(cv::Rect(s.x - 1, s.y - 1, 2, 2)).setTo(p.color);
      }
    }
  }
  for (const auto& [topic, path] : paths_) {
    for (std::size_t i = 1; i < path.poses.size(); ++i) {
      const auto& a = path.poses[i - 1].pose.position;
      const auto& b = path.poses[i].pose.position;
      cv::line(canvas, to_screen(a.x, a.y), to_screen(b.x, b.y), cv::Scalar(120, 220, 120), 2, cv::LINE_AA);
    }
  }
  const auto stale = static_cast<std::int64_t>(opts_.stale_after * kNs);
  for (auto& [topic, store] : markers_) {
    for (const auto& [key, s] : store) {
      const auto lifetime = static_cast<std::int64_t>(s.marker.lifetime.sec) * 1'000'000'000LL + s.marker.lifetime.nanosec;
      const auto age = now_ns - s.received_ns;
      if ((lifetime > 0 && age > lifetime) || age > stale) continue;
      draw_marker(canvas, s.marker);
    }
  }
  for (const auto& [topic, pose] : poses_) {
    if (const auto frame = lookup(pose.header.frame_id, to_ns(pose.header.stamp))) {
      const auto t = *frame * to_tf(pose.pose);
      cv::arrowedLine(canvas, to_screen(t.getOrigin()), to_screen(t * tf2::Vector3(0.5, 0, 0)), cv::Scalar(255, 160, 60),
                      2, cv::LINE_AA, 0, 0.3);
    }
  }
  draw_tracks(canvas, now_ns);
  draw_robot(canvas, now_ns);
  draw_hud(canvas, now_ns);
  draw_inset(canvas);
  return canvas;
}

}  // namespace bagbridge_viz
