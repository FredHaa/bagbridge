#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "bagbridge/core/mapped_file.hpp"
#include "bagbridge/core/time.hpp"

namespace bagbridge {

/// A ROS1 publisher connection as recorded in the bag (one topic can have several).
struct Connection {
  std::uint32_t id = 0;
  std::string topic;
  std::string type;  ///< "pkg/Type"
  std::string md5sum;
  std::string message_definition;
  std::string callerid;
  bool latching = false;
};

/// Index entry for one chunk, from the bag's index section (or rebuilt by scanning).
struct ChunkInfo {
  std::uint64_t position = 0;  ///< File offset of the chunk record.
  Time start;
  Time end;
  /// (connection id, message count) pairs.
  std::vector<std::pair<std::uint32_t, std::uint32_t>> counts;
};

/// A message as stored in the bag. `data` points into the mapped file or a decompressed
/// chunk buffer and is only valid during the callback it is passed to.
struct MessageView {
  const Connection& connection;
  Time time;
  std::span<const std::byte> data;
};

struct ReadOptions {
  /// Return true to read messages of a connection; unset = all connections.
  std::function<bool(const Connection&)> connection_filter;
  std::optional<Time> start;  ///< Inclusive.
  std::optional<Time> end;    ///< Inclusive.
};

/// Reader for ROS1 bag format 2.0 (http://wiki.ros.org/Bags/Format/2.0).
///
/// Supports uncompressed, bz2 and lz4 chunks. Bags whose index was never written (recording
/// killed before close, typically left as `*.bag.active`) are re-indexed by scanning.
class Ros1Bag {
public:
  explicit Ros1Bag(const std::filesystem::path& path);
  ~Ros1Bag();
  Ros1Bag(Ros1Bag&&) noexcept;
  Ros1Bag& operator=(Ros1Bag&&) noexcept;
  Ros1Bag(const Ros1Bag&) = delete;
  Ros1Bag& operator=(const Ros1Bag&) = delete;

  [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }
  [[nodiscard]] std::uint64_t file_size() const noexcept { return file_.size(); }
  [[nodiscard]] const std::vector<Connection>& connections() const noexcept { return connections_; }
  [[nodiscard]] const std::vector<ChunkInfo>& chunks() const noexcept { return chunks_; }
  /// True if the index was missing or damaged and had to be rebuilt.
  [[nodiscard]] bool reindexed() const noexcept { return reindexed_; }

  [[nodiscard]] Time start_time() const noexcept;
  [[nodiscard]] Time end_time() const noexcept;
  [[nodiscard]] std::uint64_t message_count() const noexcept;
  [[nodiscard]] std::uint64_t message_count(std::uint32_t connection_id) const noexcept;
  /// Compression of a chunk: "none", "bz2" or "lz4".
  [[nodiscard]] std::string chunk_compression(const ChunkInfo& chunk) const;

  /// Visits messages in timestamp order; equal timestamps are ordered like ROS1's Python
  /// rosbag API (by connection id, then file position). Return false to stop early.
  void read(const ReadOptions& options, const std::function<bool(const MessageView&)>& callback) const;
  void read(const std::function<bool(const MessageView&)>& callback) const { read({}, callback); }

private:
  void read_index(std::uint64_t index_pos);
  void reindex();

  std::filesystem::path path_;
  MappedFile file_;
  std::vector<Connection> connections_;
  std::vector<ChunkInfo> chunks_;
  bool reindexed_ = false;
};

}  // namespace bagbridge
