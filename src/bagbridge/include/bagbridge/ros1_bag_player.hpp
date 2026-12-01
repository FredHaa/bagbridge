#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <rclcpp/generic_publisher.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <rclcpp_lifecycle/lifecycle_publisher.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include "bagbridge/bag_session.hpp"

namespace bagbridge {

/// Plays a ROS1 bag into a ROS 2 graph, translating messages on the fly (no conversion step).
///
/// A managed (lifecycle) node:
///   configure   opens the bag, plans the translation and creates the publishers
///   activate    starts or continues playback
///   deactivate  holds playback; nothing is published, not even /clock
///   cleanup     stops playback and releases the bag, so `bag` can be changed and reconfigured
/// With `autostart` (the default) it configures and activates itself, so it also works where
/// nothing manages its lifecycle, e.g. a plain `ros2 run` or a component container.
///
/// Parameters (read on configure):
///   bag (string, required)      path to the ROS1 .bag
///   rate (double, 1.0)          initial playback speed factor
///   loop (bool, false)          restart at the end
///   start_offset (double, 0.0)  seconds to skip at the beginning
///   start_delay (double, 1.0)   wall seconds to wait before playing, so subscribers can connect
///   start_paused (bool, false)  wait for ~/resume or ~/play_next
///   topics (string[], [])       regexes of topics to play (empty: all)
///   publish_clock (bool, true)  publish bag time on /clock (use with use_sim_time:=true)
///   clock_frequency (double, 100.0)
///   msg_dirs (string[], [])     extra interface trees, see SessionOptions::msg_dirs
///   autostart (bool, true)      configure and activate on construction
///
/// Services, with the names and types of rosbag2's player (rosbag2_interfaces/srv/...), so
/// tools written for `ros2 bag play` work unchanged:
///   ~/pause, ~/resume, ~/toggle_paused, ~/is_paused
///   ~/get_rate, ~/set_rate
///   ~/play_next   publish the next message; only while paused
///   ~/burst       publish the next N messages (0: the rest of the bag) at once; only while paused
///   ~/seek        continue from a bag time; also works paused and after the end of the bag
class Ros1BagPlayer : public rclcpp_lifecycle::LifecycleNode {
public:
  explicit Ros1BagPlayer(const rclcpp::NodeOptions& options);
  ~Ros1BagPlayer() override;

  Ros1BagPlayer(const Ros1BagPlayer&) = delete;
  Ros1BagPlayer& operator=(const Ros1BagPlayer&) = delete;

  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

  // What the services do, also usable in-process.
  void set_paused(bool paused);
  void toggle_paused();
  [[nodiscard]] bool is_paused() const;
  bool set_rate(double rate);
  [[nodiscard]] double rate() const;
  /// Publishes up to `count` messages (0: all remaining) without waiting for their time and
  /// returns how many were published. Blocks until done. Only while active and paused.
  std::uint64_t burst(std::uint64_t count);
  /// Continues playback from bag time `bag_ns`. False if it lies outside the bag.
  bool seek(std::int64_t bag_ns);

private:
  using Clock = std::chrono::steady_clock;
  enum class Wait : std::uint8_t { Publish, Seek, Stop };

  void load();
  void create_services();
  void stop_playback();
  void play(const std::stop_token& stop);
  /// Sleeps until bag time `target_ns` is due, or a burst lets the message through,
  /// publishing /clock meanwhile.
  Wait wait_for(std::int64_t target_ns, const std::stop_token& stop);
  void publish_clock(std::int64_t bag_ns);
  /// Sets paused_ to `decide(paused_)`.
  template <typename F>
  void update_paused(F&& decide);

  // Timeline; the caller holds mutex_.
  [[nodiscard]] bool running() const { return active_ && !paused_; }
  [[nodiscard]] std::int64_t playback_now_ns(Clock::time_point now) const;
  /// Applies a change to active_, paused_ or rate_ without a jump in bag time.
  template <typename F>
  void retime(F&& change);

  std::unique_ptr<BagSession> session_;
  std::unordered_map<std::string, rclcpp::GenericPublisher::SharedPtr> publishers_;
  rclcpp_lifecycle::LifecyclePublisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  std::exception_ptr configure_error_;

  // Configuration, fixed from configure to cleanup.
  bool loop_ = false;
  double start_delay_ = 1.0;
  std::int64_t start_ns_ = 0;  ///< Where playback, and every loop, begins.
  std::int64_t bag_begin_ns_ = 0;
  std::int64_t bag_end_ns_ = 0;
  std::chrono::nanoseconds clock_period_{10'000'000};

  // Shared with the playback thread. Bag time `anchor_bag_ns_` corresponds to wall time
  // `anchor_wall_`; while not running, bag time stands still at `anchor_bag_ns_`.
  mutable std::mutex mutex_;
  std::condition_variable_any cv_;
  bool active_ = false;
  bool paused_ = false;
  double rate_ = 1.0;
  Clock::time_point anchor_wall_;
  std::int64_t anchor_bag_ns_ = 0;
  std::optional<std::int64_t> seek_to_;
  std::uint64_t burst_left_ = 0;  ///< Messages that may still go out without waiting.
  std::uint64_t published_ = 0;   ///< Messages published, to count bursts.
  bool at_end_ = false;           ///< Reached the end and waits for a seek.
  bool stopped_ = true;           ///< No playback thread is running.
  std::uint64_t generation_ = 0;  ///< Incremented on every change, to wake waiters.

  std::jthread thread_;  // Last member: stopped and joined before the rest is destroyed.
};

}  // namespace bagbridge
