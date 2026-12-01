#include "bagbridge/any_bag.hpp"

#include <algorithm>
#include <cstring>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>

#include "bagbridge/bag_session.hpp"

namespace bagbridge {

struct AnyBagReader::Ros1 {
  explicit Ros1(const std::filesystem::path& p) : session(p) {}
  BagSession session;
};

bool AnyBagReader::is_ros1_bag(const std::filesystem::path& path) {
  const auto name = path.filename().string();
  return std::filesystem::is_regular_file(path) && (name.ends_with(".bag") || name.ends_with(".bag.active"));
}

AnyBagReader::AnyBagReader(const std::filesystem::path& path) : path_(path) {
  if (is_ros1_bag(path)) {
    ros1_ = std::make_unique<Ros1>(path);
    const auto& bag = ros1_->session.bag();
    start_ns_ = static_cast<std::int64_t>(bag.start_time().to_ns());
    end_ns_ = static_cast<std::int64_t>(bag.end_time().to_ns());
    for (const auto& t : ros1_->session.topics()) {
      if (t.ok()) topics_.emplace_back(t.ros2_topic, t.ros2_type);
    }
    return;
  }
  rosbag2_cpp::Reader reader;
  reader.open(path.string());
  const auto meta = reader.get_metadata();
  start_ns_ = meta.starting_time.time_since_epoch().count();
  end_ns_ = start_ns_ + meta.duration.count();
  for (const auto& t : reader.get_all_topics_and_types()) topics_.emplace_back(t.name, t.type);
}

AnyBagReader::~AnyBagReader() = default;

void AnyBagReader::read(const std::vector<std::string>& topics, const std::function<bool(const BagMessage&)>& callback) {
  const auto wanted = [&](const std::string& topic) {
    return topics.empty() || std::ranges::find(topics, topic) != topics.end();
  };

  if (ros1_) {
    rclcpp::SerializedMessage msg;
    ros1_->session.read(std::nullopt, std::nullopt,
                        [&](const TopicPlan& t, const MessageView& m, std::span<const std::byte> cdr) {
                          msg.reserve(cdr.size());
                          auto& raw = msg.get_rcl_serialized_message();
                          std::memcpy(raw.buffer, cdr.data(), cdr.size());
                          raw.buffer_length = cdr.size();
                          return callback({t.ros2_topic, t.ros2_type, static_cast<std::int64_t>(m.time.to_ns()), msg});
                        },
                        {}, [&](const TopicPlan& t) { return wanted(t.ros2_topic); });
    return;
  }

  rosbag2_cpp::Reader reader;
  reader.open(path_.string());
  if (!topics.empty()) {
    rosbag2_storage::StorageFilter filter;
    filter.topics = topics;
    reader.set_filter(filter);
  }
  std::map<std::string, std::string> types(topics_.begin(), topics_.end());
  while (reader.has_next()) {
    const auto m = reader.read_next();
    const rclcpp::SerializedMessage msg(*m->serialized_data);
    if (!callback({m->topic_name, types[m->topic_name], m->recv_timestamp, msg})) return;
  }
}

}  // namespace bagbridge
