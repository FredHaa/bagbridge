#pragma once

// Online CLEAR-MOT evaluation: subscribe to the ground truth and the tracker, publish metrics.
//
// Parameters mirror mot_eval's options. Metrics go out on ~/metrics (diagnostic_msgs) every
// `publish_period` seconds and are logged when the node shuts down; ~/reset starts over.
// Frames are formed in arrival order, so unlike mot_eval on a bag, results can differ slightly
// if the middleware reorders messages across the two topics.

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <format>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "bagbridge_eval/tracking_eval.hpp"

namespace bagbridge_eval {

class MotEvaluatorNode : public rclcpp::Node {
public:
  explicit MotEvaluatorNode(const rclcpp::NodeOptions& options) : rclcpp::Node("mot_evaluator", options) {
    const auto gt_topic = declare_parameter<std::string>("ground_truth_topic", "/ar_pose_marker");
    const auto tracker_topic = declare_parameter<std::string>("tracker_topic", "/object_tracker/objects");
    const auto markers = declare_parameter<std::vector<std::int64_t>>("person_markers", std::vector<std::int64_t>{0, 2});
    const auto max_distance = declare_parameter<double>("max_distance", 0.0);  // <= 0: no gate
    setup_.restrict_to_area = declare_parameter<bool>("restrict_to_area", true);
    const auto period = declare_parameter<double>("publish_period", 1.0);

    setup_.person_markers.clear();
    for (const auto m : markers) setup_.person_markers.insert(static_cast<std::uint32_t>(m));
    if (max_distance > 0) setup_.max_distance = max_distance;
    evaluator_ = std::make_unique<TrackingEvaluator>(setup_);

    // Each stream is processed in arrival order; a mutex makes this safe in a multi-threaded executor.
    const auto qos = rclcpp::QoS(50).reliable();
    gt_sub_ = create_subscription<ar_track_alvar_msgs::msg::AlvarMarkers>(
        gt_topic, qos, [this](const ar_track_alvar_msgs::msg::AlvarMarkers& m) {
          const std::scoped_lock lock(mutex_);
          evaluator_->add_ground_truth(m);
        });
    tracker_sub_ = create_subscription<object_msgs::msg::Objects>(tracker_topic, qos, [this](const object_msgs::msg::Objects& m) {
      const std::scoped_lock lock(mutex_);
      evaluator_->add_tracks(m);
    });
    metrics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("~/metrics", 10);
    timer_ = create_wall_timer(std::chrono::duration<double>(period), [this] { publish(); });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          const std::scoped_lock lock(mutex_);
          log_summary();
          evaluator_ = std::make_unique<TrackingEvaluator>(setup_);
          res->success = true;
          res->message = "metrics reset";
        });
    RCLCPP_INFO(get_logger(), "evaluating %s against ground truth %s", tracker_topic.c_str(), gt_topic.c_str());
  }

  ~MotEvaluatorNode() override {
    const std::scoped_lock lock(mutex_);
    log_summary();
  }

  MotEvaluatorNode(const MotEvaluatorNode&) = delete;
  MotEvaluatorNode& operator=(const MotEvaluatorNode&) = delete;

  /// Current metrics (thread-safe).
  [[nodiscard]] MotMetrics metrics() const {
    const std::scoped_lock lock(mutex_);
    return evaluator_->accumulator().metrics();
  }

private:
  void publish() {
    const auto m = metrics();
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = std::string(get_fully_qualified_name()) + ": CLEAR-MOT";
    status.hardware_id = "people_tracker";
    status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
    status.message = std::format("MOTA {:.3f}, MOTP {:.3f} m over {} frames", m.mota, m.motp, m.num_frames);
    const auto kv = [&](const char* key, auto value) {
      diagnostic_msgs::msg::KeyValue k;
      k.key = key;
      k.value = std::format("{}", value);
      status.values.push_back(k);
    };
    kv("num_frames", m.num_frames);
    kv("num_matches", m.num_matches);
    kv("num_switches", m.num_switches);
    kv("num_misses", m.num_misses);
    kv("num_false_positives", m.num_false_positives);
    kv("num_unique_objects", m.num_unique_objects);
    kv("mostly_tracked", m.mostly_tracked);
    kv("num_fragmentations", m.num_fragmentations);
    kv("motp", m.motp);
    kv("mota", m.mota);
    array.status.push_back(status);
    metrics_pub_->publish(array);
  }

  void log_summary() const {
    const auto m = evaluator_->accumulator().metrics();
    if (m.num_frames == 0) return;
    const std::array<std::string, 1> names{"session"};
    RCLCPP_INFO(get_logger(), "\n%s", format_table(names, std::span(&m, 1)).c_str());
  }

  TrackingSetup setup_;
  mutable std::mutex mutex_;
  std::unique_ptr<TrackingEvaluator> evaluator_;
  rclcpp::Subscription<ar_track_alvar_msgs::msg::AlvarMarkers>::SharedPtr gt_sub_;
  rclcpp::Subscription<object_msgs::msg::Objects>::SharedPtr tracker_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr metrics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
};

}  // namespace bagbridge_eval
