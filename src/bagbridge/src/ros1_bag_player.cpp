#include "bagbridge/ros1_bag_player.hpp"

#include <cstring>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "bagbridge/core/type_mapping.hpp"

namespace bagbridge {

namespace {

rcl_interfaces::msg::ParameterDescriptor describe(const std::string& text, bool read_only = true) {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = text;
  d.read_only = read_only;
  return d;
}

}  // namespace

Ros1BagPlayer::Ros1BagPlayer(const rclcpp::NodeOptions& options) : rclcpp::Node("ros1_bag_player", options) {
  const auto bag = declare_parameter<std::string>("bag", "", describe("Path to the ROS1 bag"));
  rate_ = declare_parameter<double>("rate", 1.0, describe("Playback speed factor"));
  loop_ = declare_parameter<bool>("loop", false, describe("Restart at the end of the bag"));
  start_offset_ = declare_parameter<double>("start_offset", 0.0, describe("Seconds to skip"));
  start_delay_ = declare_parameter<double>("start_delay", 1.0, describe("Wall seconds before playback"));
  publish_clock_ = declare_parameter<bool>("publish_clock", true, describe("Publish bag time on /clock"));
  const auto clock_hz = declare_parameter<double>("clock_frequency", 100.0, describe("/clock rate in Hz"));
  const auto topics = declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{},
                                                                  describe("Regexes of topics to play"));
  const auto msg_dirs = declare_parameter<std::vector<std::string>>("msg_dirs", std::vector<std::string>{},
                                                                    describe("Extra interface directories"));

  if (bag.empty()) throw std::invalid_argument("parameter 'bag' is required");
  if (rate_ <= 0.0) throw std::invalid_argument("parameter 'rate' must be positive");
  if (clock_hz <= 0.0) throw std::invalid_argument("parameter 'clock_frequency' must be positive");
  clock_period_ = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / clock_hz));

  SessionOptions so;
  for (const auto& t : topics) so.filter.add_include(t);
  for (const auto& d : msg_dirs) so.msg_dirs.emplace_back(d);
  session_ = std::make_unique<BagSession>(bag, std::move(so));

  for (const auto& t : session_->topics()) {
    if (!t.ok()) {
      RCLCPP_WARN(get_logger(), "skipping %s: %s", t.ros1_topic.c_str(), t.error.c_str());
      continue;
    }
    auto qos = t.latching ? rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local()
                          : rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    try {
      publishers_.emplace(t.ros2_topic, create_generic_publisher(t.ros2_topic, t.ros2_type, qos));
      RCLCPP_INFO(get_logger(), "%-50s %s%s", t.ros2_topic.c_str(), t.ros2_type.c_str(),
                  t.latching ? " (latched)" : "");
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(),
                  "skipping %s: no type support for %s. Generate and build it with `bagbridge msggen` (%s)",
                  t.ros2_topic.c_str(), t.ros2_type.c_str(), e.what());
    }
  }
  if (publishers_.empty()) throw std::runtime_error("none of the topics in the bag can be published");

  if (publish_clock_) clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());

  pause_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/set_paused", [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
                             std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        {
          const std::scoped_lock lock(mutex_);
          if (req->data != paused_) {
            // Re-anchor the timeline so playback resumes exactly where it paused.
            const auto now = Clock::now();
            const auto bag_now = anchor_bag_ns_ + static_cast<std::int64_t>(
                                                      static_cast<double>((now - anchor_wall_).count()) * rate_);
            anchor_bag_ns_ = bag_now;
            anchor_wall_ = now;
            paused_ = req->data;
          }
        }
        cv_.notify_all();
        res->success = true;
        res->message = req->data ? "paused" : "playing";
      });

  thread_ = std::jthread([this](const std::stop_token& stop) { play(stop); });
}

Ros1BagPlayer::~Ros1BagPlayer() {
  thread_.request_stop();
  cv_.notify_all();
}

std::int64_t Ros1BagPlayer::playback_now_ns() const {
  if (paused_) return anchor_bag_ns_;
  const auto elapsed = static_cast<double>((Clock::now() - anchor_wall_).count());
  return anchor_bag_ns_ + static_cast<std::int64_t>(elapsed * rate_);
}

void Ros1BagPlayer::publish_clock(std::int64_t bag_ns) {
  if (!clock_pub_) return;
  rosgraph_msgs::msg::Clock msg;
  msg.clock = rclcpp::Time(bag_ns, RCL_ROS_TIME);
  clock_pub_->publish(msg);
}

bool Ros1BagPlayer::wait_for(std::int64_t target_ns, const std::stop_token& stop) {
  std::unique_lock lock(mutex_);
  for (;;) {
    if (stop.stop_requested()) return false;
    const auto now_ns = playback_now_ns();
    if (!paused_ && now_ns >= target_ns) return true;

    // Wake at the next /clock tick or when the message is due, whichever is first.
    auto deadline = Clock::now() + clock_period_;
    if (!paused_) {
      const auto due = anchor_wall_ + std::chrono::nanoseconds(static_cast<std::int64_t>(
                                          static_cast<double>(target_ns - anchor_bag_ns_) / rate_));
      deadline = std::min(deadline, due);
    }
    lock.unlock();
    publish_clock(now_ns);
    lock.lock();
    cv_.wait_until(lock, stop, deadline, [] { return false; });
  }
}

void Ros1BagPlayer::play(const std::stop_token& stop) {
  {
    std::unique_lock lock(mutex_);
    cv_.wait_for(lock, stop, std::chrono::duration<double>(start_delay_), [] { return false; });
  }
  const auto start = Time::from_ns(session_->bag().start_time().to_ns() +
                                   static_cast<std::uint64_t>(start_offset_ * 1e9));
  do {
    {
      const std::scoped_lock lock(mutex_);
      anchor_wall_ = Clock::now();
      anchor_bag_ns_ = static_cast<std::int64_t>(start.to_ns());
    }
    RCLCPP_INFO(get_logger(), "playing %s at %.2fx", session_->bag().path().c_str(), rate_);
    rclcpp::SerializedMessage serialized;
    session_->read(
        start, std::nullopt,
        [&](const TopicPlan& t, const MessageView& m, std::span<const std::byte> cdr) {
          const auto pub = publishers_.find(t.ros2_topic);
          if (pub == publishers_.end()) return !stop.stop_requested();
          const auto target = static_cast<std::int64_t>(m.time.to_ns());
          if (!wait_for(target, stop)) return false;
          publish_clock(target);

          serialized.reserve(cdr.size());
          auto& raw = serialized.get_rcl_serialized_message();
          std::memcpy(raw.buffer, cdr.data(), cdr.size());
          raw.buffer_length = cdr.size();
          pub->second->publish(serialized);
          return true;
        },
        [&](const TopicPlan& t, const std::exception& e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "dropping message on %s: %s", t.ros1_topic.c_str(),
                               e.what());
        });
  } while (loop_ && !stop.stop_requested());
  if (!stop.stop_requested()) RCLCPP_INFO(get_logger(), "playback finished");
}

}  // namespace bagbridge

RCLCPP_COMPONENTS_REGISTER_NODE(bagbridge::Ros1BagPlayer)
