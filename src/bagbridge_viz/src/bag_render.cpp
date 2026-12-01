// bag_render: turn a rosbag2 (e.g. converted by `bagbridge convert`) into a top-down video,
// without a display. Runs anywhere the bag is, including CI and headless servers.
//
//   ros2 run bagbridge_viz bag_render out/people1 -o people1.mp4 --speed 2

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <format>
#include <functional>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "bagbridge/cli_args.hpp"
#include "bagbridge_viz/topdown_renderer.hpp"

namespace fs = std::filesystem;
using bagbridge::cli::ArgParser;
using bagbridge::cli::UsageError;
using bagbridge_viz::TopDownRenderer;

namespace {

template <typename T>
T deserialize(const rosbag2_storage::SerializedBagMessage& m) {
  static const rclcpp::Serialization<T> serialization;
  T msg;
  const rclcpp::SerializedMessage s(*m.serialized_data);
  serialization.deserialize_message(&s, &msg);
  return msg;
}

/// Converts the image encodings found in robotics bags to 8-bit BGR.
cv::Mat to_bgr(const sensor_msgs::msg::Image& img) {
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast): cv::Mat wraps without copying.
  auto* data = const_cast<std::uint8_t*>(img.data.data());
  const auto rows = static_cast<int>(img.height);
  const auto cols = static_cast<int>(img.width);
  const auto step = static_cast<std::size_t>(img.step);
  cv::Mat out;
  if (img.encoding == "bgr8") {
    cv::Mat(rows, cols, CV_8UC3, data, step).copyTo(out);
  } else if (img.encoding == "rgb8") {
    cv::cvtColor(cv::Mat(rows, cols, CV_8UC3, data, step), out, cv::COLOR_RGB2BGR);
  } else if (img.encoding == "bgra8") {
    cv::cvtColor(cv::Mat(rows, cols, CV_8UC4, data, step), out, cv::COLOR_BGRA2BGR);
  } else if (img.encoding == "rgba8") {
    cv::cvtColor(cv::Mat(rows, cols, CV_8UC4, data, step), out, cv::COLOR_RGBA2BGR);
  } else if (img.encoding == "mono8" || img.encoding == "8UC1") {
    cv::cvtColor(cv::Mat(rows, cols, CV_8UC1, data, step), out, cv::COLOR_GRAY2BGR);
  } else if (img.encoding == "16UC1" || img.encoding == "mono16") {
    // Depth in millimetres: 0..5 m mapped onto a colour map.
    cv::Mat depth8;
    cv::Mat(rows, cols, CV_16UC1, data, step).convertTo(depth8, CV_8U, 255.0 / 5000.0);
    cv::applyColorMap(depth8, out, cv::COLORMAP_TURBO);
  }
  return out;
}

struct Options {
  fs::path input;
  fs::path output;
  double fps = 15.0;
  double speed = 1.0;
  std::optional<double> start;
  std::optional<double> duration;
  std::optional<double> snapshot;
};

}  // namespace

int main(int argc, char** argv) {
  ArgParser a("bag_render <rosbag2> -o OUT [options]",
              "Render a rosbag2 as a top-down video (.mp4/.avi) or a single image (--snapshot, .png/.jpg):\n"
              "occupancy grids, point clouds, markers, tracked objects (object_msgs), AR tags, the robot\n"
              "and its trail, and a camera inset.",
              {{"output", 'o', "OUT", "Output video or image"},
               {"fps", 0, "N", "Video frame rate (default 15)"},
               {"speed", 0, "X", "Playback speed factor (default 1)"},
               {"start", 0, "SEC", "Start this many seconds into the bag"},
               {"duration", 0, "SEC", "Render at most this many seconds of the bag"},
               {"snapshot", 0, "SEC", "Write a single frame at SEC seconds into the bag"},
               {"size", 0, "WxH", "Frame size (default 1280x720)"},
               {"scale", 0, "PX", "Pixels per metre (default 50)"},
               {"fixed-frame", 0, "FRAME", "World frame (default map)"},
               {"follow", 0, "FRAME", "Frame to follow and draw as the robot (default base_link; '' for none)"},
               {"center", 0, "X,Y", "View centre when not following"},
               {"camera", 0, "TOPIC", "Image topic for the inset (default: first one)"},
               {"no-camera", 0, "", "Do not show a camera inset"},
               {"title", 0, "TEXT", "Title (default: bag name)"}});
  try {
    a.parse(std::span<char*>(argv + 1, static_cast<std::size_t>(argc - 1)));
    if (a.help_requested()) {
      std::cout << a.help();
      return 0;
    }
    if (a.positional().size() != 1 || !a.has("output")) throw UsageError("expected <rosbag2> and -o OUT");

    Options o;
    o.input = a.positional()[0];
    o.output = *a.get("output");
    o.fps = a.get_double("fps").value_or(15.0);
    o.speed = a.get_double("speed").value_or(1.0);
    o.start = a.get_double("start");
    o.duration = a.get_double("duration");
    o.snapshot = a.get_double("snapshot");
    if (o.fps <= 0 || o.speed <= 0) throw UsageError("--fps and --speed must be positive");

    bagbridge_viz::ViewOptions view;
    if (const auto size = a.get("size")) {
      if (std::sscanf(size->c_str(), "%dx%d", &view.width, &view.height) != 2) throw UsageError("--size expects WxH");
    }
    if (const auto center = a.get("center")) {
      if (std::sscanf(center->c_str(), "%lf,%lf", &view.center.x, &view.center.y) != 2) throw UsageError("--center expects X,Y");
    }
    view.pixels_per_meter = a.get_double("scale").value_or(view.pixels_per_meter);
    view.fixed_frame = a.get("fixed-frame").value_or(view.fixed_frame);
    view.follow_frame = a.get("follow").value_or(view.follow_frame);
    view.camera_topic = a.get("camera").value_or("");
    if (a.has("no-camera")) view.camera_width = 0.0;
    view.title = a.get("title").value_or(fs::path(o.input).lexically_normal().filename().string());
    if (view.title.empty()) view.title = fs::path(o.input).lexically_normal().parent_path().filename().string();
    TopDownRenderer renderer(view);

    rosbag2_cpp::Reader reader;
    reader.open(o.input.string());
    const auto meta = reader.get_metadata();
    const auto bag_start = meta.starting_time.time_since_epoch().count();
    const auto bag_end = bag_start + meta.duration.count();

    // Message handlers by type. Unknown types are ignored.
    using Handler = std::function<void(const std::string&, const rosbag2_storage::SerializedBagMessage&)>;
    std::map<std::string, Handler> handlers{
        {"tf2_msgs/msg/TFMessage",
         [&](const std::string& topic, const auto& m) {
           for (auto& t : deserialize<tf2_msgs::msg::TFMessage>(m).transforms) renderer.add_transform(t, topic == "/tf_static");
         }},
        {"nav_msgs/msg/OccupancyGrid",
         [&](const std::string& topic, const auto& m) { renderer.add_grid(topic, deserialize<nav_msgs::msg::OccupancyGrid>(m)); }},
        {"map_msgs/msg/OccupancyGridUpdate",
         [&](const std::string& topic, const auto& m) {
           renderer.add_grid_update(topic, deserialize<map_msgs::msg::OccupancyGridUpdate>(m));
         }},
        {"sensor_msgs/msg/PointCloud2",
         [&](const std::string& topic, const auto& m) { renderer.add_cloud(topic, deserialize<sensor_msgs::msg::PointCloud2>(m)); }},
        {"visualization_msgs/msg/MarkerArray",
         [&](const std::string& topic, const auto& m) {
           renderer.add_markers(topic, deserialize<visualization_msgs::msg::MarkerArray>(m));
         }},
        {"visualization_msgs/msg/Marker",
         [&](const std::string& topic, const auto& m) {
           visualization_msgs::msg::MarkerArray arr;
           arr.markers.push_back(deserialize<visualization_msgs::msg::Marker>(m));
           renderer.add_markers(topic, arr);
         }},
        {"object_msgs/msg/Objects",
         [&](const std::string& topic, const auto& m) { renderer.add_objects(topic, deserialize<object_msgs::msg::Objects>(m)); }},
        {"ar_track_alvar_msgs/msg/AlvarMarkers",
         [&](const std::string& topic, const auto& m) {
           renderer.add_alvar(topic, deserialize<ar_track_alvar_msgs::msg::AlvarMarkers>(m));
         }},
        {"nav_msgs/msg/Path", [&](const std::string& topic, const auto& m) { renderer.add_path(topic, deserialize<nav_msgs::msg::Path>(m)); }},
        {"geometry_msgs/msg/PoseStamped",
         [&](const std::string& topic, const auto& m) { renderer.add_pose(topic, deserialize<geometry_msgs::msg::PoseStamped>(m)); }},
        {"sensor_msgs/msg/Image",
         [&](const std::string& topic, const auto& m) {
           auto bgr = to_bgr(deserialize<sensor_msgs::msg::Image>(m));
           if (!bgr.empty()) renderer.add_image(topic, std::move(bgr));
         }},
        {"sensor_msgs/msg/CompressedImage",
         [&](const std::string& topic, const auto& m) {
           const auto img = deserialize<sensor_msgs::msg::CompressedImage>(m);
           // Wrap the bytes rather than passing the container: its type differs between distros.
           // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast): imdecode only reads.
           const cv::Mat buf(1, static_cast<int>(img.data.size()), CV_8UC1, const_cast<std::uint8_t*>(img.data.data()));
           auto bgr = cv::imdecode(buf, cv::IMREAD_COLOR);
           if (!bgr.empty()) renderer.add_image(topic, std::move(bgr));
         }},
    };
    std::map<std::string, std::string> topic_types;
    for (const auto& t : reader.get_all_topics_and_types()) topic_types[t.name] = t.type;

    // Images are expensive to decode; only decode the one shown.
    std::string inset_topic = view.camera_topic;
    const auto is_image = [](const std::string& type) { return type.find("Image") != std::string::npos; };

    const auto first = bag_start + static_cast<std::int64_t>(o.start.value_or(0.0) * 1e9);
    auto last = bag_end;
    if (o.duration) last = std::min(last, first + static_cast<std::int64_t>(*o.duration * 1e9));
    const auto step = static_cast<std::int64_t>(1e9 * o.speed / o.fps);
    std::int64_t next_frame = first;
    if (o.snapshot) {
      next_frame = bag_start + static_cast<std::int64_t>(*o.snapshot * 1e9);
      last = next_frame;
    }

    cv::VideoWriter video;
    std::size_t frames = 0;
    const auto emit = [&](std::int64_t t) {
      const auto frame = renderer.render(t);
      if (o.snapshot) {
        if (!cv::imwrite(o.output.string(), frame)) throw std::runtime_error("cannot write " + o.output.string());
        ++frames;
        return;
      }
      if (!video.isOpened()) {
        // H.264 plays in browsers and on GitHub; fall back to MPEG-4 part 2 if unavailable.
        for (const auto fourcc : {cv::VideoWriter::fourcc('a', 'v', 'c', '1'), cv::VideoWriter::fourcc('m', 'p', '4', 'v')}) {
          if (video.open(o.output.string(), fourcc, o.fps, frame.size())) break;
        }
        if (!video.isOpened()) throw std::runtime_error("cannot open video writer for " + o.output.string());
      }
      video.write(frame);
      if (++frames % 50 == 0) {
        std::cerr << std::format("\r  frame {} ({:.0f}%)", frames,
                                 100.0 * static_cast<double>(t - first) / std::max<double>(1.0, static_cast<double>(last - first)))
                  << std::flush;
      }
    };

    while (reader.has_next() && next_frame <= last) {
      const auto msg = reader.read_next();
      const auto t = static_cast<std::int64_t>(msg->recv_timestamp);
      while (t > next_frame && next_frame <= last) {
        if (next_frame >= first) emit(next_frame);
        next_frame += step;
      }
      const auto& type = topic_types[msg->topic_name];
      if (is_image(type)) {
        if (view.camera_width <= 0.0) continue;  // no inset: skip decoding
        if (inset_topic.empty()) inset_topic = msg->topic_name;
        if (msg->topic_name != inset_topic) continue;
      }
      if (const auto h = handlers.find(type); h != handlers.end()) {
        renderer.advance(t);
        try {
          h->second(msg->topic_name, *msg);
        } catch (const std::exception& e) {
          std::cerr << std::format("\nskipping message on {}: {}\n", msg->topic_name, e.what());
        }
      }
    }
    // Frames after the last message (and a snapshot requested at the very end).
    if (o.snapshot) {
      if (frames == 0) emit(next_frame);
    } else {
      for (; next_frame <= last; next_frame += step) emit(next_frame);
    }
    std::cerr << "\r\033[K";
    std::cout << std::format("wrote {} ({} frame{})\n", o.output.string(), frames, frames == 1 ? "" : "s");
    return 0;
  } catch (const UsageError& e) {
    std::cerr << "error: " << e.what() << "\n\n" << a.help();
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
}
