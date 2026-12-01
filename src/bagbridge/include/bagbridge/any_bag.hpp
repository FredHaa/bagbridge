#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <string>
#include <utility>
#include <vector>

namespace bagbridge {

/// One message from AnyBagReader, already in ROS 2 (CDR) form.
struct BagMessage {
  const std::string& topic;
  const std::string& type;  ///< ROS 2 type, e.g. "std_msgs/msg/Bool"
  std::int64_t time_ns;     ///< Receive time recorded in the bag.
  const rclcpp::SerializedMessage& data;
};

/// Reads ROS1 bags (translated on the fly) and rosbag2 recordings through one interface, so
/// tools work on either without a conversion step.
class AnyBagReader {
public:
  explicit AnyBagReader(const std::filesystem::path& path);
  ~AnyBagReader();
  AnyBagReader(const AnyBagReader&) = delete;
  AnyBagReader& operator=(const AnyBagReader&) = delete;

  [[nodiscard]] static bool is_ros1_bag(const std::filesystem::path& path);

  [[nodiscard]] std::int64_t start_ns() const noexcept { return start_ns_; }
  [[nodiscard]] std::int64_t end_ns() const noexcept { return end_ns_; }
  /// (topic, ROS 2 type) of every readable topic.
  [[nodiscard]] const std::vector<std::pair<std::string, std::string>>& topics() const noexcept { return topics_; }

  /// Visits messages of `topics` (all if empty) in time order; return false to stop.
  void read(const std::vector<std::string>& topics, const std::function<bool(const BagMessage&)>& callback);

private:
  struct Ros1;
  std::filesystem::path path_;
  std::unique_ptr<Ros1> ros1_;
  std::int64_t start_ns_ = 0;
  std::int64_t end_ns_ = 0;
  std::vector<std::pair<std::string, std::string>> topics_;
};

/// Deserialises a message read from AnyBagReader into its C++ type.
template <typename T>
[[nodiscard]] T deserialize(const rclcpp::SerializedMessage& data) {
  static const rclcpp::Serialization<T> serialization;
  T msg;
  serialization.deserialize_message(&data, &msg);
  return msg;
}

}  // namespace bagbridge
