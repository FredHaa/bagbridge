// marker_calibration: pose of a fixed reference marker in the camera frame, averaged over a
// calibration recording. C++/ROS 2 port of calibrate_marker_plane.py.
//
//   marker_calibration /data/experiments/collision_detection/calibration_static.bag            # print it
//   marker_calibration /data/.../calibration_static.bag --publish                               # serve it on /tf_static

#include <format>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "bagbridge/cli_args.hpp"
#include "bagbridge_eval/calibration.hpp"

using bagbridge::cli::ArgParser;
using bagbridge::cli::UsageError;

int main(int argc, char** argv) {
  ArgParser a("marker_calibration <bag> [options] [--publish [--ros-args ...]]",
              "Averages the pose of a reference AR marker over a calibration recording (mean position,\n"
              "eigenvector quaternion average) and prints the camera -> marker transform, or publishes it on\n"
              "/tf_static as a ROS 2 node.",
              {{"marker", 'm', "ID", "Reference marker id (default 5)"},
               {"topic", 0, "TOPIC", "Default /ar_track_alvar1"},
               {"child-frame", 0, "FRAME", "Default marker_<ID>"},
               {"publish", 0, "", "Run a node that broadcasts the transform on /tf_static"}});
  try {
    // Leave ROS arguments to rclcpp.
    std::vector<char*> own;
    for (int i = 1; i < argc && std::string_view(argv[i]) != "--ros-args"; ++i) own.push_back(argv[i]);
    a.parse(own);
    if (a.help_requested()) return std::cout << a.help(), 0;
    if (a.positional().size() != 1) throw UsageError("expected one calibration bag");
    const auto id = static_cast<std::uint32_t>(a.get_double("marker").value_or(5));
    const auto topic = a.get("topic").value_or("/ar_track_alvar1");

    const auto cal = bagbridge_eval::calibrate_marker(a.positional()[0], id, topic);
    const auto& camera_frame = cal.camera_frame;
    const auto& pose = cal.camera_to_marker;
    const auto child = a.get("child-frame").value_or(std::format("marker_{}", id));
    const auto& t = pose.getOrigin();
    const auto q = pose.getRotation();
    std::cout << std::format("{} -> {} from {} detections\n", camera_frame, child, cal.detections)
              << std::format("  translation: [{}, {}, {}]\n  rotation (xyzw): [{}, {}, {}, {}]\n", t.x(), t.y(), t.z(),
                             q.x(), q.y(), q.z(), q.w())
              << std::format("ros2 run tf2_ros static_transform_publisher --x {} --y {} --z {} --qx {} --qy {} --qz {} "
                             "--qw {} --frame-id {} --child-frame-id {}\n",
                             t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w(), camera_frame, child);
    if (!a.has("publish")) return 0;

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("marker_calibration");
    // What tf2_ros::StaticTransformBroadcaster does, without its constructor API that differs
    // between distros: one latched (transient local) message on /tf_static.
    auto pub = node->create_publisher<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    geometry_msgs::msg::TransformStamped msg;
    msg.header.stamp = node->now();
    msg.header.frame_id = camera_frame;
    msg.child_frame_id = child;
    msg.transform.translation.x = t.x();
    msg.transform.translation.y = t.y();
    msg.transform.translation.z = t.z();
    msg.transform.rotation.x = q.x();
    msg.transform.rotation.y = q.y();
    msg.transform.rotation.z = q.z();
    msg.transform.rotation.w = q.w();
    tf2_msgs::msg::TFMessage tf;
    tf.transforms.push_back(msg);
    pub->publish(tf);
    RCLCPP_INFO(node->get_logger(), "publishing %s -> %s on /tf_static", camera_frame.c_str(), child.c_str());
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const UsageError& e) {
    std::cerr << "error: " << e.what() << "\n\n" << a.help();
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
}
