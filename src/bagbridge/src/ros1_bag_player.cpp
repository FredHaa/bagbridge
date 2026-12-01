#include "bagbridge/ros1_bag_player.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rosbag2_interfaces/srv/burst.hpp>
#include <rosbag2_interfaces/srv/get_rate.hpp>
#include <rosbag2_interfaces/srv/is_paused.hpp>
#include <rosbag2_interfaces/srv/pause.hpp>
#include <rosbag2_interfaces/srv/play_next.hpp>
#include <rosbag2_interfaces/srv/resume.hpp>
#include <rosbag2_interfaces/srv/seek.hpp>
#include <rosbag2_interfaces/srv/set_rate.hpp>
#include <rosbag2_interfaces/srv/toggle_paused.hpp>

namespace bagbridge {

namespace {

constexpr auto kWholeBag = std::numeric_limits<std::uint64_t>::max();

rcl_interfaces::msg::ParameterDescriptor describe(const std::string& text, bool read_only = false) {
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = text;
  d.read_only = read_only;
  return d;
}

/// A service whose handler works on the request and response objects directly.
template <typename Srv, typename Handler>
rclcpp::ServiceBase::SharedPtr make_service(rclcpp_lifecycle::LifecycleNode& node, const std::string& name,
                                            Handler handler) {
  return node.create_service<Srv>(
      "~/" + name, [handler = std::move(handler)](const std::shared_ptr<typename Srv::Request> req,
                                                  std::shared_ptr<typename Srv::Response> res) { handler(*req, *res); });
}

std::string seconds(std::int64_t ns) { return std::to_string(static_cast<double>(ns) * 1e-9); }

}  // namespace

Ros1BagPlayer::Ros1BagPlayer(const rclcpp::NodeOptions& options)
    : rclcpp_lifecycle::LifecycleNode("ros1_bag_player", options) {
  declare_parameter<std::string>("bag", "", describe("Path to the ROS1 bag"));
  declare_parameter<double>("rate", 1.0, describe("Initial playback speed factor"));
  declare_parameter<bool>("loop", false, describe("Restart at the end of the bag"));
  declare_parameter<double>("start_offset", 0.0, describe("Seconds to skip"));
  declare_parameter<double>("start_delay", 1.0, describe("Wall seconds before playback"));
  declare_parameter<bool>("start_paused", false, describe("Wait for ~/resume or ~/play_next"));
  declare_parameter<bool>("publish_clock", true, describe("Publish bag time on /clock"));
  declare_parameter<double>("clock_frequency", 100.0, describe("/clock rate in Hz"));
  declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{},
                                              describe("Regexes of topics to play"));
  declare_parameter<std::vector<std::string>>("msg_dirs", std::vector<std::string>{},
                                              describe("Extra interface directories"));
  const bool autostart =
      declare_parameter<bool>("autostart", true, describe("Configure and activate on construction", true));
  if (!autostart) return;

  if (LifecycleNode::configure().id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
    if (configure_error_) std::rethrow_exception(configure_error_);
    throw std::runtime_error("ros1_bag_player: configure failed");
  }
  LifecycleNode::activate();
}

Ros1BagPlayer::~Ros1BagPlayer() { stop_playback(); }

// ---------------------------------------------------------------------------------------------
// Lifecycle

Ros1BagPlayer::CallbackReturn Ros1BagPlayer::on_configure(const rclcpp_lifecycle::State& /*state*/) {
  configure_error_ = nullptr;
  try {
    load();
    return CallbackReturn::SUCCESS;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "configure failed: %s", e.what());
    configure_error_ = std::current_exception();
  }
  publishers_.clear();
  clock_pub_.reset();
  services_.clear();
  session_.reset();
  return CallbackReturn::FAILURE;
}

Ros1BagPlayer::CallbackReturn Ros1BagPlayer::on_activate(const rclcpp_lifecycle::State& state) {
  LifecycleNode::on_activate(state);  // activates the /clock lifecycle publisher
  {
    const std::scoped_lock lock(mutex_);
    retime([this] { active_ = true; });
    ++generation_;
  }
  cv_.notify_all();
  if (!thread_.joinable()) {
    stopped_ = false;
    thread_ = std::jthread([this](const std::stop_token& stop) { play(stop); });
  }
  return CallbackReturn::SUCCESS;
}

Ros1BagPlayer::CallbackReturn Ros1BagPlayer::on_deactivate(const rclcpp_lifecycle::State& state) {
  {
    const std::scoped_lock lock(mutex_);
    retime([this] { active_ = false; });
    ++generation_;
  }
  cv_.notify_all();
  LifecycleNode::on_deactivate(state);
  return CallbackReturn::SUCCESS;
}

Ros1BagPlayer::CallbackReturn Ros1BagPlayer::on_cleanup(const rclcpp_lifecycle::State& /*state*/) {
  stop_playback();
  services_.clear();
  publishers_.clear();
  clock_pub_.reset();
  session_.reset();
  return CallbackReturn::SUCCESS;
}

Ros1BagPlayer::CallbackReturn Ros1BagPlayer::on_shutdown(const rclcpp_lifecycle::State& state) {
  return on_cleanup(state);
}

void Ros1BagPlayer::load() {
  const auto bag = get_parameter("bag").as_string();
  const auto rate = get_parameter("rate").as_double();
  const auto start_offset = get_parameter("start_offset").as_double();
  const auto clock_hz = get_parameter("clock_frequency").as_double();
  loop_ = get_parameter("loop").as_bool();
  start_delay_ = get_parameter("start_delay").as_double();

  if (bag.empty()) throw std::invalid_argument("parameter 'bag' is required");
  if (!(rate > 0.0)) throw std::invalid_argument("parameter 'rate' must be positive");
  if (!(clock_hz > 0.0)) throw std::invalid_argument("parameter 'clock_frequency' must be positive");
  clock_period_ = std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / clock_hz));

  SessionOptions so;
  // Copies: get_parameter() returns a temporary, so iterating its array directly would dangle.
  const auto topics = get_parameter("topics").as_string_array();
  const auto msg_dirs = get_parameter("msg_dirs").as_string_array();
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
  if (get_parameter("publish_clock").as_bool()) {
    clock_pub_ = create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  }

  bag_begin_ns_ = static_cast<std::int64_t>(session_->bag().start_time().to_ns());
  bag_end_ns_ = static_cast<std::int64_t>(session_->bag().end_time().to_ns());
  start_ns_ = std::clamp(bag_begin_ns_ + static_cast<std::int64_t>(start_offset * 1e9), bag_begin_ns_, bag_end_ns_);
  {
    const std::scoped_lock lock(mutex_);
    active_ = false;
    paused_ = get_parameter("start_paused").as_bool();
    rate_ = rate;
    anchor_wall_ = Clock::now();
    anchor_bag_ns_ = start_ns_;
    seek_to_.reset();
    burst_left_ = 0;
    published_ = 0;
    at_end_ = false;
  }
  create_services();
}

void Ros1BagPlayer::create_services() {
  namespace srv = rosbag2_interfaces::srv;
  services_ = {
      make_service<srv::Pause>(*this, "pause", [this](const auto&, auto&) { set_paused(true); }),
      make_service<srv::Resume>(*this, "resume", [this](const auto&, auto&) { set_paused(false); }),
      make_service<srv::TogglePaused>(*this, "toggle_paused", [this](const auto&, auto&) { toggle_paused(); }),
      make_service<srv::IsPaused>(*this, "is_paused", [this](const auto&, auto& res) { res.paused = is_paused(); }),
      make_service<srv::GetRate>(*this, "get_rate", [this](const auto&, auto& res) { res.rate = rate(); }),
      make_service<srv::SetRate>(*this, "set_rate",
                                 [this](const auto& req, auto& res) { res.success = set_rate(req.rate); }),
      make_service<srv::PlayNext>(*this, "play_next", [this](const auto&, auto& res) { res.success = burst(1) == 1; }),
      make_service<srv::Burst>(*this, "burst",
                               [this](const auto& req, auto& res) { res.actually_burst = burst(req.num_messages); }),
      make_service<srv::Seek>(*this, "seek", [this](const auto& req, auto& res) {
        res.success = seek(rclcpp::Time(req.time, RCL_ROS_TIME).nanoseconds());
      }),
  };
}

void Ros1BagPlayer::stop_playback() {
  {
    const std::scoped_lock lock(mutex_);
    stopped_ = true;
    ++generation_;
  }
  thread_.request_stop();
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  thread_ = std::jthread();
}

// ---------------------------------------------------------------------------------------------
// Controls

std::int64_t Ros1BagPlayer::playback_now_ns(Clock::time_point now) const {
  if (!running()) return anchor_bag_ns_;
  return anchor_bag_ns_ + static_cast<std::int64_t>(static_cast<double>((now - anchor_wall_).count()) * rate_);
}

template <typename F>
void Ros1BagPlayer::retime(F&& change) {
  const auto now = Clock::now();
  const auto bag_now = playback_now_ns(now);
  std::forward<F>(change)();
  anchor_wall_ = now;
  anchor_bag_ns_ = bag_now;
}

template <typename F>
void Ros1BagPlayer::update_paused(F&& decide) {
  bool paused = false;
  {
    const std::scoped_lock lock(mutex_);
    paused = std::forward<F>(decide)(paused_);
    if (paused == paused_) return;
    retime([&] { paused_ = paused; });
    burst_left_ = 0;  // a running burst ends when playback resumes
    ++generation_;
  }
  cv_.notify_all();
  RCLCPP_INFO(get_logger(), paused ? "paused" : "resumed");
}

void Ros1BagPlayer::set_paused(bool paused) {
  update_paused([paused](bool) { return paused; });
}

void Ros1BagPlayer::toggle_paused() {
  update_paused([](bool paused) { return !paused; });
}

bool Ros1BagPlayer::is_paused() const {
  const std::scoped_lock lock(mutex_);
  return paused_;
}

bool Ros1BagPlayer::set_rate(double rate) {
  if (!std::isfinite(rate) || rate <= 0.0) return false;
  {
    const std::scoped_lock lock(mutex_);
    retime([&] { rate_ = rate; });
    ++generation_;
  }
  cv_.notify_all();
  return true;
}

double Ros1BagPlayer::rate() const {
  const std::scoped_lock lock(mutex_);
  return rate_;
}

std::uint64_t Ros1BagPlayer::burst(std::uint64_t count) {
  std::unique_lock lock(mutex_);
  if (!active_ || !paused_ || at_end_ || stopped_) return 0;
  const auto before = published_;
  burst_left_ = count == 0 ? kWholeBag : count;
  ++generation_;
  cv_.notify_all();
  cv_.wait(lock, [&] { return burst_left_ == 0 || at_end_ || stopped_ || !active_ || !paused_; });
  burst_left_ = 0;
  return published_ - before;
}

bool Ros1BagPlayer::seek(std::int64_t bag_ns) {
  {
    const std::scoped_lock lock(mutex_);
    if (!session_ || bag_ns < bag_begin_ns_ || bag_ns > bag_end_ns_) return false;
    seek_to_ = bag_ns;
    at_end_ = false;
    anchor_wall_ = Clock::now();
    anchor_bag_ns_ = bag_ns;  // /clock shows the new time right away, also while paused
    ++generation_;
  }
  cv_.notify_all();
  RCLCPP_INFO(get_logger(), "seek to %s s", seconds(bag_ns).c_str());
  return true;
}

// ---------------------------------------------------------------------------------------------
// Playback thread

void Ros1BagPlayer::publish_clock(std::int64_t bag_ns) {
  if (!clock_pub_ || !clock_pub_->is_activated()) return;
  rosgraph_msgs::msg::Clock msg;
  msg.clock = rclcpp::Time(bag_ns, RCL_ROS_TIME);
  clock_pub_->publish(msg);
}

Ros1BagPlayer::Wait Ros1BagPlayer::wait_for(std::int64_t target_ns, const std::stop_token& stop) {
  std::unique_lock lock(mutex_);
  for (;;) {
    if (stop.stop_requested()) return Wait::Stop;
    if (seek_to_) return Wait::Seek;
    if (active_ && paused_ && burst_left_ > 0) {
      anchor_bag_ns_ = std::max(anchor_bag_ns_, target_ns);
      return Wait::Publish;
    }
    const auto now = Clock::now();
    const auto now_ns = playback_now_ns(now);
    if (running() && now_ns >= target_ns) return Wait::Publish;

    // Wake at the next /clock tick, when the message is due, or when the controls change.
    auto deadline = now + clock_period_;
    if (running()) {
      const auto due = anchor_wall_ + std::chrono::nanoseconds(static_cast<std::int64_t>(
                                          static_cast<double>(target_ns - anchor_bag_ns_) / rate_));
      deadline = std::min(deadline, due);
    }
    const bool tick = active_;
    const auto seen = generation_;
    lock.unlock();
    if (tick) publish_clock(now_ns);
    lock.lock();
    if (active_) {
      cv_.wait_until(lock, stop, deadline, [&] { return generation_ != seen; });
    } else {
      cv_.wait(lock, stop, [&] { return generation_ != seen; });
    }
  }
}

void Ros1BagPlayer::play(const std::stop_token& stop) {
  {
    std::unique_lock lock(mutex_);
    cv_.wait_for(lock, stop, std::chrono::duration<double>(start_delay_), [] { return false; });
  }
  std::int64_t from = start_ns_;
  rclcpp::SerializedMessage serialized;
  while (!stop.stop_requested()) {
    {
      const std::scoped_lock lock(mutex_);
      if (seek_to_) from = *std::exchange(seek_to_, std::nullopt);
      at_end_ = false;
      anchor_wall_ = Clock::now();
      anchor_bag_ns_ = from;
    }
    RCLCPP_INFO(get_logger(), "playing %s from %s s", session_->bag().path().c_str(), seconds(from).c_str());

    bool interrupted = false;
    session_->read(
        Time::from_ns(static_cast<std::uint64_t>(from)), std::nullopt,
        [&](const TopicPlan& t, const MessageView& m, std::span<const std::byte> cdr) {
          const auto pub = publishers_.find(t.ros2_topic);
          if (pub == publishers_.end()) return !stop.stop_requested();
          const auto target = static_cast<std::int64_t>(m.time.to_ns());
          if (wait_for(target, stop) != Wait::Publish) {
            interrupted = true;
            return false;
          }
          publish_clock(target);
          serialized.reserve(cdr.size());
          auto& raw = serialized.get_rcl_serialized_message();
          std::memcpy(raw.buffer, cdr.data(), cdr.size());
          raw.buffer_length = cdr.size();
          pub->second->publish(serialized);
          {
            const std::scoped_lock lock(mutex_);
            ++published_;
            if (paused_ && burst_left_ > 0 && burst_left_ != kWholeBag) --burst_left_;
            ++generation_;
          }
          cv_.notify_all();
          return true;
        },
        [&](const TopicPlan& t, const std::exception& e) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "dropping message on %s: %s", t.ros1_topic.c_str(),
                               e.what());
        });
    if (interrupted) continue;  // a seek (taken at the top of the loop) or a stop

    from = start_ns_;
    if (loop_) {
      const std::scoped_lock lock(mutex_);
      if (burst_left_ == kWholeBag) burst_left_ = 0;  // "the rest of the bag" ends here
      ++generation_;
      cv_.notify_all();
      continue;
    }
    RCLCPP_INFO(get_logger(), "playback finished; ~/seek to play again");
    std::unique_lock lock(mutex_);
    at_end_ = true;
    burst_left_ = 0;
    ++generation_;
    cv_.notify_all();
    cv_.wait(lock, stop, [&] { return seek_to_.has_value(); });
  }
  const std::scoped_lock lock(mutex_);
  stopped_ = true;
  ++generation_;
  cv_.notify_all();
}

}  // namespace bagbridge

RCLCPP_COMPONENTS_REGISTER_NODE(bagbridge::Ros1BagPlayer)
