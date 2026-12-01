#pragma once

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stop_token>
#include <string>
#include <thread>
#include <unordered_map>

#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/node.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "bagbridge/bag_session.hpp"

namespace bagbridge {

/// Plays a ROS1 bag into a ROS2 graph, translating messages on the fly — no conversion step.
///
/// Parameters:
///   bag (string, required)      path to the ROS1 .bag
///   rate (double, 1.0)          playback speed factor
///   loop (bool, false)          restart at the end
///   start_offset (double, 0.0)  seconds to skip at the beginning
///   start_delay (double, 1.0)   wall seconds to wait before playing, so subscribers can connect
///   topics (string[], [])       regexes of topics to play (empty: all)
///   publish_clock (bool, true)  publish bag time on /clock (use with use_sim_time:=true)
///   clock_frequency (double, 100.0)
///   msg_dirs (string[], [])     extra interface trees, see SessionOptions::msg_dirs
///
/// Services:
///   ~/set_paused (std_srvs/SetBool)
class Ros1BagPlayer : public rclcpp::Node {
public:
  explicit Ros1BagPlayer(const rclcpp::NodeOptions& options);
  ~Ros1BagPlayer() override;

  Ros1BagPlayer(const Ros1BagPlayer&) = delete;
  Ros1BagPlayer& operator=(const Ros1BagPlayer&) = delete;

private:
  using Clock = std::chrono::steady_clock;

  void play(const std::stop_token& stop);
  /// Sleeps until bag time `target_ns` is due, publishing /clock meanwhile and honouring
  /// pause and stop requests. Returns false if stopped.
  bool wait_for(std::int64_t target_ns, const std::stop_token& stop);
  void publish_clock(std::int64_t bag_ns);
  [[nodiscard]] std::int64_t playback_now_ns() const;

  std::unique_ptr<BagSession> session_;
  std::unordered_map<std::string, rclcpp::GenericPublisher::SharedPtr> publishers_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr pause_srv_;

  double rate_ = 1.0;
  bool loop_ = false;
  double start_offset_ = 0.0;
  double start_delay_ = 1.0;
  bool publish_clock_ = true;
  std::chrono::nanoseconds clock_period_{10'000'000};

  // Playback timeline: bag time `anchor_bag_ns_` corresponds to wall time `anchor_wall_`.
  mutable std::mutex mutex_;
  std::condition_variable_any cv_;
  bool paused_ = false;
  Clock::time_point anchor_wall_;
  std::int64_t anchor_bag_ns_ = 0;

  std::jthread thread_;  // Last member: stopped and joined before the rest is destroyed.
};

}  // namespace bagbridge
