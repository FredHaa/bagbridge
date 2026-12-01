#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "bagbridge/bag_session.hpp"
#include "bagbridge/transforms.hpp"

namespace bagbridge {

struct ConvertOptions {
  SessionOptions session;
  std::string storage_id = "mcap";  ///< "mcap" or "sqlite3".
  std::string storage_preset;       ///< e.g. "zstd_fast" (MCAP chunk compression).
  std::optional<double> start;      ///< Seconds from the start of the bag.
  std::optional<double> end;        ///< Seconds from the start of the bag.
  bool overwrite = false;
  /// Applied per topic in this order, see TransformSpec (e.g. compress images, thin out clouds).
  std::vector<TransformSpec> transforms;
};

struct TopicStats {
  std::string topic;      ///< As written (a transform may have renamed it).
  std::string ros2_type;  ///< As written.
  std::string transform;  ///< Description of the transforms applied, empty if none.
  std::uint64_t dropped = 0;  ///< Messages a transform dropped (e.g. throttle).
  TypeSource source = TypeSource::Installed;
  std::uint64_t written = 0;
  std::uint64_t failed = 0;
  std::string first_error;
  std::vector<std::string> notes;
};

struct ConvertResult {
  std::filesystem::path output;
  std::uint64_t messages = 0;
  std::uint64_t failed = 0;
  std::uint64_t bytes_in = 0;
  std::uint64_t bytes_out = 0;
  double seconds = 0;
  std::vector<TopicStats> topics;
  /// Topics that could not be converted at all, with the reason.
  std::vector<std::pair<std::string, std::string>> skipped;
};

/// Converts a ROS1 bag into a rosbag2. Message definitions are embedded in the output, so
/// MCAP viewers (e.g. Foxglove) can decode even the types derived from the bag.
/// `progress` receives values in [0, 1].
ConvertResult convert_bag(const std::filesystem::path& input, const std::filesystem::path& output,
                          const ConvertOptions& options, const std::function<void(double)>& progress = {});

struct VerifyTopic {
  std::string topic;
  std::string type;
  std::uint64_t messages = 0;
  std::uint64_t deserialized = 0;    ///< Accepted by the installed type support.
  std::uint64_t byte_identical = 0;  ///< Re-serialising reproduces the exact bytes.
  std::string error;
};

/// Reads every message of a rosbag2 back with the installed C++ type support, deserialising
/// and re-serialising it. Byte-identical round trips show the converter's CDR matches what
/// the middleware itself produces, padding included.
std::vector<VerifyTopic> verify_bag(const std::filesystem::path& rosbag2);

}  // namespace bagbridge
