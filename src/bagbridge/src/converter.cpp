#include "bagbridge/converter.hpp"

#include <rcutils/types/uint8_array.h>

#include <chrono>
#include <cstring>
#include <map>
#include <memory>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/ros_helper.hpp>
#include <rosbag2_storage/serialized_bag_message.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>

#include <sensor_msgs/msg/image.hpp>

#include "bagbridge/core/error.hpp"

namespace bagbridge {

namespace {

std::uint64_t directory_size(const std::filesystem::path& p) {
  std::uint64_t n = 0;
  std::error_code ec;
  for (const auto& e : std::filesystem::recursive_directory_iterator(p, ec)) {
    if (e.is_regular_file(ec)) n += e.file_size(ec);
  }
  return n;
}

/// ROS1 latched topics behave like ROS2 transient-local publishers: late subscribers (RViz
/// started after the map was published) still receive the last message.
rclcpp::QoS qos_for(const TopicPlan& t) {
  if (t.latching) return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
  return rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
}

/// The encoding of a sensor_msgs/Image topic's first message, which decides how image
/// transforms treat the topic. Empty if the topic has no readable message.
std::string first_image_encoding(const BagSession& session, const TopicPlan& topic) {
  std::string encoding;
  session.read(
      std::nullopt, std::nullopt,
      [&](const TopicPlan&, const MessageView&, std::span<const std::byte> cdr) {
        rclcpp::SerializedMessage sm(cdr.size());
        std::memcpy(sm.get_rcl_serialized_message().buffer, cdr.data(), cdr.size());
        sm.get_rcl_serialized_message().buffer_length = cdr.size();
        sensor_msgs::msg::Image img;
        rclcpp::Serialization<sensor_msgs::msg::Image>().deserialize_message(&sm, &img);
        encoding = img.encoding;
        return false;
      },
      {}, [&](const TopicPlan& t) { return &t == &topic; });
  return encoding;
}

}  // namespace

ConvertResult convert_bag(const std::filesystem::path& input, const std::filesystem::path& output,
                          const ConvertOptions& options, const std::function<void(double)>& progress) {
  const auto t0 = std::chrono::steady_clock::now();
  const BagSession session(input, options.session);

  if (std::filesystem::exists(output)) {
    if (!options.overwrite) throw Error("output '" + output.string() + "' exists (use --force to overwrite)");
    std::filesystem::remove_all(output);
  }
  if (output.has_parent_path()) std::filesystem::create_directories(output.parent_path());

  ConvertResult result;
  result.output = output;
  result.bytes_in = session.bag().file_size();

  rosbag2_storage::StorageOptions storage;
  storage.uri = output.string();
  storage.storage_id = options.storage_id;
  storage.storage_preset_profile = options.storage_preset;
  rosbag2_cpp::Writer writer;
  writer.open(storage, {"cdr", "cdr"});

  std::map<std::string, std::size_t> stats_index;
  std::vector<std::optional<TopicPipeline>> pipelines;  // parallel to result.topics
  for (const auto& t : session.topics()) {
    if (!t.ok()) {
      result.skipped.emplace_back(t.ros1_topic, t.error);
      continue;
    }
    Stream in{t.ros2_topic, t.ros2_type, ""};
    std::optional<TopicPipeline> pipeline;
    if (!options.transforms.empty()) {
      if (t.ros2_type == "sensor_msgs/msg/Image") in.encoding = first_image_encoding(session, t);
      pipeline = TopicPipeline::build(options.transforms, in);
    }
    const Stream out = pipeline ? pipeline->output() : in;

    rosbag2_storage::TopicMetadata meta;
    meta.name = out.topic;
    meta.type = out.type;
    meta.serialization_format = "cdr";
    meta.offered_qos_profiles = {qos_for(t)};
    rosbag2_storage::MessageDefinition definition;
    definition.topic_type = out.type;
    definition.encoding = "ros2msg";
    definition.encoded_message_definition = pipeline ? session.ros2_definition(out.type) : session.ros2_definition(t);
    writer.create_topic(meta, definition);

    stats_index[t.ros1_topic] = result.topics.size();
    TopicStats stats;
    stats.topic = out.topic;
    stats.ros2_type = out.type;
    stats.transform = pipeline ? pipeline->describe() : "";
    stats.source = t.source;
    stats.notes = t.plan->notes();
    result.topics.push_back(std::move(stats));
    pipelines.push_back(std::move(pipeline));
  }

  const auto bag_start = session.bag().start_time();
  const auto bag_end = session.bag().end_time();
  std::optional<Time> start;
  std::optional<Time> end;
  if (options.start) start = Time::from_ns(bag_start.to_ns() + static_cast<std::uint64_t>(*options.start * 1e9));
  if (options.end) end = Time::from_ns(bag_start.to_ns() + static_cast<std::uint64_t>(*options.end * 1e9));
  const double span = std::max(1.0, static_cast<double>((end.value_or(bag_end).to_ns()) - start.value_or(bag_start).to_ns()));
  const auto first = start.value_or(bag_start).to_ns();

  std::uint64_t count = 0;
  session.read(
      start, end,
      [&](const TopicPlan& t, const MessageView& m, std::span<const std::byte> cdr) {
        const auto index = stats_index.at(t.ros1_topic);
        auto& stats = result.topics[index];
        const auto time = static_cast<rcutils_time_point_value_t>(m.time.to_ns());
        std::span<const std::byte> data = cdr;
        if (auto& pipeline = pipelines[index]) {
          try {
            const auto transformed = pipeline->apply(time, cdr);
            if (!transformed) {
              ++stats.dropped;
              return true;
            }
            data = *transformed;
          } catch (const std::exception& e) {
            if (stats.failed++ == 0) stats.first_error = e.what();
            ++result.failed;
            return true;
          }
        }
        auto msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
        msg->topic_name = stats.topic;
        msg->recv_timestamp = time;
        msg->send_timestamp = time;
        msg->serialized_data = rosbag2_storage::make_serialized_message(data.data(), data.size());
        writer.write(msg);
        ++stats.written;
        ++result.messages;
        if (progress && (++count % 256) == 0) {
          progress(std::clamp(static_cast<double>(m.time.to_ns() - first) / span, 0.0, 1.0));
        }
        return true;
      },
      [&](const TopicPlan& t, const std::exception& e) {
        auto& s = result.topics[stats_index.at(t.ros1_topic)];
        if (s.failed++ == 0) s.first_error = e.what();
        ++result.failed;
      });
  writer.close();
  if (progress) progress(1.0);

  result.bytes_out = directory_size(output);
  result.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  return result;
}

std::vector<VerifyTopic> verify_bag(const std::filesystem::path& rosbag2) {
  rosbag2_cpp::Reader reader;
  reader.open(rosbag2.string());

  struct TypeSupport {
    std::shared_ptr<rcpputils::SharedLibrary> lib;
    std::shared_ptr<rcpputils::SharedLibrary> intro_lib;
    const rosidl_typesupport_introspection_cpp::MessageMembers* members = nullptr;
    std::unique_ptr<rclcpp::SerializationBase> serialization;
  };
  std::map<std::string, TypeSupport> support;
  std::map<std::string, VerifyTopic> results;

  for (const auto& meta : reader.get_all_topics_and_types()) {
    auto& r = results[meta.name];
    r.topic = meta.name;
    r.type = meta.type;
    if (support.contains(meta.type)) continue;
    try {
      TypeSupport ts;
      ts.lib = rclcpp::get_typesupport_library(meta.type, "rosidl_typesupport_cpp");
      const auto* handle = rclcpp::get_message_typesupport_handle(meta.type, "rosidl_typesupport_cpp", *ts.lib);
      ts.intro_lib = rclcpp::get_typesupport_library(meta.type, "rosidl_typesupport_introspection_cpp");
      const auto* intro =
          rclcpp::get_message_typesupport_handle(meta.type, "rosidl_typesupport_introspection_cpp", *ts.intro_lib);
      ts.members = static_cast<const rosidl_typesupport_introspection_cpp::MessageMembers*>(intro->data);
      ts.serialization = std::make_unique<rclcpp::SerializationBase>(handle);
      support.emplace(meta.type, std::move(ts));
    } catch (const std::exception& e) {
      r.error = std::string("type support not available: ") + e.what();
    }
  }

  while (reader.has_next()) {
    const auto msg = reader.read_next();
    auto& r = results[msg->topic_name];
    ++r.messages;
    const auto it = support.find(r.type);
    if (it == support.end()) continue;
    const auto& ts = it->second;

    // Instantiate the C++ message generically through the introspection type support.
    const auto deleter = [&ts](void* p) {
      ts.members->fini_function(p);
      ::operator delete(p, std::align_val_t{alignof(std::max_align_t)});
    };
    std::unique_ptr<void, decltype(deleter)> ros_msg(
        ::operator new(ts.members->size_of_, std::align_val_t{alignof(std::max_align_t)}), deleter);
    ts.members->init_function(ros_msg.get(), rosidl_runtime_cpp::MessageInitialization::ALL);

    const rclcpp::SerializedMessage in(*msg->serialized_data);
    try {
      ts.serialization->deserialize_message(&in, ros_msg.get());
      ++r.deserialized;
      // Fast-CDR skips alignment padding without writing it, so a fresh (malloc'ed) buffer
      // would contain garbage there. Pre-zero a buffer big enough that rmw does not reallocate.
      const auto in_len = in.get_rcl_serialized_message().buffer_length;
      rclcpp::SerializedMessage out(2 * in_len + 64);
      std::memset(out.get_rcl_serialized_message().buffer, 0, out.capacity());
      ts.serialization->serialize_message(ros_msg.get(), &out);
      const auto& a = in.get_rcl_serialized_message();
      const auto& b = out.get_rcl_serialized_message();
      if (a.buffer_length == b.buffer_length && std::memcmp(a.buffer, b.buffer, a.buffer_length) == 0) {
        ++r.byte_identical;
      }
    } catch (const std::exception& e) {
      if (r.error.empty()) r.error = e.what();
    }
  }

  std::vector<VerifyTopic> out;
  for (auto& [k, v] : results) out.push_back(std::move(v));
  return out;
}

}  // namespace bagbridge
