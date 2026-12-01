// The live evaluator node, fed through real ROS 2 topics.

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include "bagbridge_eval/mot_evaluator_node.hpp"

namespace bagbridge_eval {
namespace {

using namespace std::chrono_literals;

TEST(MotEvaluatorNode, EvaluatesFramesFromTopics) {
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions opts;
    opts.parameter_overrides({{"restrict_to_area", false}, {"publish_period", 0.05}});
    auto eval = std::make_shared<MotEvaluatorNode>(opts);
    auto pub_node = std::make_shared<rclcpp::Node>("feeder");
    auto gt_pub = pub_node->create_publisher<ar_track_alvar_msgs::msg::AlvarMarkers>("/ar_pose_marker", rclcpp::QoS(50).reliable());
    auto trk_pub = pub_node->create_publisher<object_msgs::msg::Objects>("/object_tracker/objects", rclcpp::QoS(50).reliable());
    diagnostic_msgs::msg::DiagnosticArray last;
    auto diag = pub_node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/mot_evaluator/metrics", 10, [&](const diagnostic_msgs::msg::DiagnosticArray& m) { last = m; });

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(eval);
    exec.add_node(pub_node);
    const auto spin_until = [&](auto pred) {
      const auto deadline = std::chrono::steady_clock::now() + 10s;
      while (!pred() && std::chrono::steady_clock::now() < deadline) exec.spin_some(10ms);
    };
    spin_until([&] { return gt_pub->get_subscription_count() > 0 && trk_pub->get_subscription_count() > 0; });

    // Marker 0 at the camera origin; the tracker reports person "a" 0.1 m from where the
    // default camera-to-map calibration puts it.
    ar_track_alvar_msgs::msg::AlvarMarkers gt;
    gt.markers.resize(1);
    gt.markers[0].id = 0;
    object_msgs::msg::Objects trk;
    trk.objects.resize(1);
    trk.objects[0].id = "a";
    trk.objects[0].poses.resize(1);
    const auto truth = ground_truth(gt, [] {
      TrackingSetup s;
      s.restrict_to_area = false;
      return s;
    }());
    ASSERT_EQ(truth.size(), 1U);
    trk.objects[0].poses[0].pose.position.x = truth[0].x + 0.1;
    trk.objects[0].poses[0].pose.position.y = truth[0].y;

    for (int i = 0; i < 3; ++i) {
      gt_pub->publish(gt);
      spin_until([&] { return eval->metrics().num_frames == static_cast<std::size_t>(i); });
      trk_pub->publish(trk);
      spin_until([&] { return eval->metrics().num_frames == static_cast<std::size_t>(i + 1); });
    }
    const auto m = eval->metrics();
    EXPECT_EQ(m.num_frames, 3U);
    EXPECT_EQ(m.num_matches, 3U);
    EXPECT_NEAR(m.motp, 0.1, 1e-9);
    EXPECT_DOUBLE_EQ(m.mota, 1.0);

    spin_until([&] { return !last.status.empty() && last.status[0].values.size() == 10; });
    ASSERT_FALSE(last.status.empty());
    EXPECT_EQ(last.status[0].values[0].key, "num_frames");
    EXPECT_EQ(last.status[0].values[0].value, "3");
  }
  rclcpp::shutdown();
}

}  // namespace
}  // namespace bagbridge_eval
