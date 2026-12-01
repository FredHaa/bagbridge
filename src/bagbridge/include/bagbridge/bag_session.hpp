#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <regex>
#include <span>
#include <string>
#include <unordered_map>
#include <vector>

#include "bagbridge/core/bag_reader.hpp"
#include "bagbridge/core/msg_spec.hpp"
#include "bagbridge/core/translator.hpp"

namespace bagbridge {

/// Looks up installed ROS2 interface definitions through the ament index.
[[nodiscard]] SpecRegistry::Loader ament_loader();

/// Selects topics by regular expression (ECMAScript, full match).
struct TopicFilter {
  std::vector<std::regex> include;  ///< Empty: everything.
  std::vector<std::regex> exclude;

  [[nodiscard]] bool matches(const std::string& topic) const;
  void add_include(const std::string& pattern) { include.emplace_back(pattern); }
  void add_exclude(const std::string& pattern) { exclude.emplace_back(pattern); }
};

struct SessionOptions {
  /// Extra interface trees laid out as <dir>/<pkg>/msg/<Type>.msg, searched before the
  /// installed packages (e.g. the output of `bagbridge msggen` before it is built).
  std::vector<std::filesystem::path> msg_dirs;
  bool use_installed_interfaces = true;
  bool strict = false;
  TopicFilter filter;
  std::map<std::string, std::string> renames;  ///< ROS1 topic -> ROS2 topic.
};

/// Where the ROS2 definition of a topic's type came from.
enum class TypeSource : std::uint8_t {
  Installed,  ///< Found in an interface package (installed or in msg_dirs).
  Derived,    ///< Not available; derived from the definition embedded in the bag.
};

struct TopicPlan {
  std::string ros1_topic;
  std::string ros2_topic;
  std::string ros1_type;  ///< "pkg/Type"
  std::string ros2_type;  ///< "pkg/msg/Type"
  std::vector<std::uint32_t> connection_ids;
  bool latching = false;
  std::uint64_t message_count = 0;
  TypeSource source = TypeSource::Installed;
  std::optional<MessagePlan> plan;
  std::string error;  ///< Why the topic cannot be converted (plan is empty).

  [[nodiscard]] bool ok() const noexcept { return plan.has_value(); }
};

/// A ROS1 bag together with ROS1 -> ROS2 conversion plans for its topics.
class BagSession {
public:
  using Callback = std::function<bool(const TopicPlan&, const MessageView&, std::span<const std::byte> cdr)>;
  using ErrorCallback = std::function<void(const TopicPlan&, const std::exception&)>;
  using TopicSelector = std::function<bool(const TopicPlan&)>;

  explicit BagSession(const std::filesystem::path& bag, SessionOptions options = {});
  ~BagSession();
  BagSession(const BagSession&) = delete;
  BagSession& operator=(const BagSession&) = delete;

  [[nodiscard]] const Ros1Bag& bag() const noexcept { return *bag_; }
  /// Topics that passed the filter, sorted by name.
  [[nodiscard]] const std::vector<TopicPlan>& topics() const noexcept { return topics_; }
  [[nodiscard]] const SpecRegistry& ros2_registry() const noexcept { return ros2_; }

  /// The topic's ROS2 type and its dependencies in the "ros2msg" encoding (MCAP schemas).
  [[nodiscard]] std::string ros2_definition(const TopicPlan& topic) const;
  /// Same for any installed ROS2 type ("pkg/msg/Type").
  [[nodiscard]] std::string ros2_definition(std::string_view ros2_type) const;

  /// Reads convertible topics in timestamp order and hands each message over as CDR. Messages
  /// that fail to translate go to `on_error` and are skipped. Return false to stop. Topics
  /// rejected by `select` are not even decompressed.
  void read(std::optional<Time> start, std::optional<Time> end, const Callback& callback,
            const ErrorCallback& on_error = {}, const TopicSelector& select = {}) const;

private:
  /// Makes sure the ROS2 registry knows `ros1_type`'s ROS2 counterpart, deriving it (and its
  /// dependencies) from the bag if needed. Returns true if anything had to be derived.
  bool ensure_ros2_type(const std::string& ros1_type);

  SessionOptions options_;
  std::unique_ptr<Ros1Bag> bag_;
  SpecRegistry ros1_{Dialect::Ros1};
  SpecRegistry ros2_{Dialect::Ros2};
  std::unique_ptr<Translator> translator_;
  std::vector<TopicPlan> topics_;
  std::unordered_map<std::uint32_t, std::size_t> topic_of_connection_;
};

}  // namespace bagbridge
