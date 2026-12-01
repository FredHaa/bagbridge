#pragma once

// Test utilities: a ROS1 serializer and a minimal ROS1 bag v2.0 writer, so tests can create
// bags with any compression, chunking, ordering or corruption they need.

#include <bzlib.h>
#include <lz4frame.h>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "bagbridge/core/time.hpp"

namespace bagbridge::test {

/// Builds ROS1-serialized messages (packed little-endian).
class Ros1Buffer {
public:
  template <typename T>
  Ros1Buffer& put(T v) {
    const auto* p = reinterpret_cast<const std::byte*>(&v);
    bytes.insert(bytes.end(), p, p + sizeof(T));
    return *this;
  }
  Ros1Buffer& str(std::string_view s) {
    put(static_cast<std::uint32_t>(s.size()));
    const auto* p = reinterpret_cast<const std::byte*>(s.data());
    bytes.insert(bytes.end(), p, p + s.size());
    return *this;
  }
  Ros1Buffer& time(std::uint32_t sec, std::uint32_t nsec) { return put(sec).put(nsec); }
  Ros1Buffer& header(std::uint32_t seq, std::uint32_t sec, std::uint32_t nsec, std::string_view frame) {
    return put(seq).time(sec, nsec).str(frame);
  }

  std::vector<std::byte> bytes;
};

inline const std::string kHeaderDef =
    "uint32 seq\n"
    "time stamp\n"
    "string frame_id\n";

inline std::string bundle(std::string_view main, std::initializer_list<std::pair<std::string, std::string>> deps) {
  std::string out(main);
  for (const auto& [name, def] : deps) {
    out += "\n================================================================================\nMSG: " + name + "\n" + def;
  }
  return out;
}

struct TestConnection {
  std::string topic;
  std::string type;
  std::string definition;
  bool latching = false;
};

/// Writes ROS1 bag v2.0 files.
class BagWriter {
public:
  enum class Compression { None, Bz2, Lz4 };

  explicit BagWriter(Compression compression = Compression::None) : compression_(compression) {}

  std::uint32_t add_connection(TestConnection c) {
    connections_.push_back(std::move(c));
    return static_cast<std::uint32_t>(connections_.size() - 1);
  }

  /// Appends a message to the current chunk.
  void write(std::uint32_t conn, Time t, std::span<const std::byte> data) {
    current_.push_back({conn, t, std::vector<std::byte>(data.begin(), data.end())});
  }

  /// Closes the current chunk; the next write starts a new one.
  void flush_chunk() {
    if (!current_.empty()) chunks_.push_back(std::move(current_));
    current_.clear();
  }

  /// Writes the bag. `with_index = false` simulates a recorder killed before closing the bag;
  /// `truncate_bytes` additionally cuts that many bytes off the end.
  void save(const std::filesystem::path& path, bool with_index = true, std::size_t truncate_bytes = 0) {
    flush_chunk();
    std::vector<std::byte> body;
    std::vector<std::pair<std::uint64_t, std::vector<Msg>>> chunk_positions;
    const std::size_t header_size = 13 + record_size(bag_header_fields(0, 0, 0), 4096 - 50);
    std::vector<bool> conn_written(connections_.size(), false);

    for (const auto& msgs : chunks_) {
      std::vector<std::byte> inner;
      for (const auto& m : msgs) {
        if (!conn_written[m.conn]) {
          append_connection(inner, m.conn);
          conn_written[m.conn] = true;
        }
        append_record(inner, {field("op", std::uint8_t{0x02}), field("conn", m.conn), time_field("time", m.t)}, m.data);
      }
      const auto compressed = compress(inner);
      chunk_positions.emplace_back(header_size + body.size(), msgs);
      append_record(body,
                    {field("op", std::uint8_t{0x05}), str_field("compression", compression_name()),
                     field("size", static_cast<std::uint32_t>(inner.size()))},
                    compressed);
      std::map<std::uint32_t, std::uint32_t> per_conn;
      for (const auto& m : msgs) ++per_conn[m.conn];
      for (const auto& [conn, count] : per_conn) {
        std::vector<std::byte> idx;
        for (const auto& m : msgs) {
          if (m.conn == conn) {
            put(idx, m.t.sec);
            put(idx, m.t.nsec);
            put(idx, std::uint32_t{0});  // offset (not used by the reader)
          }
        }
        append_record(body,
                      {field("op", std::uint8_t{0x04}), field("ver", std::uint32_t{1}), field("conn", conn),
                       field("count", count)},
                      idx);
      }
    }

    const std::uint64_t index_pos = with_index ? header_size + body.size() : 0;
    if (with_index) {
      for (std::uint32_t c = 0; c < connections_.size(); ++c) append_connection(body, c);
      for (const auto& [pos, msgs] : chunk_positions) {
        std::map<std::uint32_t, std::uint32_t> per_conn;
        Time start = msgs.front().t;
        Time end = msgs.front().t;
        for (const auto& m : msgs) {
          ++per_conn[m.conn];
          start = std::min(start, m.t);
          end = std::max(end, m.t);
        }
        std::vector<std::byte> data;
        for (const auto& [conn, count] : per_conn) {
          put(data, conn);
          put(data, count);
        }
        append_record(body,
                      {field("op", std::uint8_t{0x06}), field("ver", std::uint32_t{1}), field("chunk_pos", pos),
                       time_field("start_time", start), time_field("end_time", end),
                       field("count", static_cast<std::uint32_t>(per_conn.size()))},
                      data);
      }
    }

    std::vector<std::byte> file;
    const std::string magic = "#ROSBAG V2.0\n";
    file.insert(file.end(), reinterpret_cast<const std::byte*>(magic.data()),
                reinterpret_cast<const std::byte*>(magic.data()) + magic.size());
    const auto hdr = bag_header_fields(index_pos, static_cast<std::uint32_t>(connections_.size()),
                                       static_cast<std::uint32_t>(chunks_.size()));
    append_record(file, hdr, std::vector<std::byte>(4096 - 50, std::byte{' '}));
    if (file.size() != header_size) throw std::logic_error("bag header size mismatch");
    file.insert(file.end(), body.begin(), body.end());
    file.resize(file.size() - std::min(truncate_bytes, file.size()));

    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(file.data()), static_cast<std::streamsize>(file.size()));
  }

private:
  struct Msg {
    std::uint32_t conn;
    Time t;
    std::vector<std::byte> data;
  };
  using Fields = std::vector<std::vector<std::byte>>;

  template <typename T>
  static void put(std::vector<std::byte>& out, T v) {
    const auto* p = reinterpret_cast<const std::byte*>(&v);
    out.insert(out.end(), p, p + sizeof(T));
  }

  static std::vector<std::byte> str_field(std::string_view name, std::string_view value) {
    std::vector<std::byte> f;
    put(f, static_cast<std::uint32_t>(name.size() + 1 + value.size()));
    for (const char c : name) f.push_back(static_cast<std::byte>(c));
    f.push_back(std::byte{'='});
    for (const char c : value) f.push_back(static_cast<std::byte>(c));
    return f;
  }

  template <typename T>
  static std::vector<std::byte> field(std::string_view name, T value) {
    std::string raw(sizeof(T), '\0');
    std::memcpy(raw.data(), &value, sizeof(T));
    return str_field(name, raw);
  }

  static std::vector<std::byte> time_field(std::string_view name, Time t) {
    std::string raw(8, '\0');
    std::memcpy(raw.data(), &t.sec, 4);
    std::memcpy(raw.data() + 4, &t.nsec, 4);
    return str_field(name, raw);
  }

  static Fields bag_header_fields(std::uint64_t index_pos, std::uint32_t conns, std::uint32_t chunks) {
    return {field("op", std::uint8_t{0x03}), field("index_pos", index_pos), field("conn_count", conns),
            field("chunk_count", chunks)};
  }

  static std::size_t record_size(const Fields& fields, std::size_t data_size) {
    std::size_t n = 8 + data_size;
    for (const auto& f : fields) n += f.size();
    return n;
  }

  static void append_record(std::vector<std::byte>& out, const Fields& fields, std::span<const std::byte> data) {
    std::size_t hlen = 0;
    for (const auto& f : fields) hlen += f.size();
    put(out, static_cast<std::uint32_t>(hlen));
    for (const auto& f : fields) out.insert(out.end(), f.begin(), f.end());
    put(out, static_cast<std::uint32_t>(data.size()));
    out.insert(out.end(), data.begin(), data.end());
  }

  void append_connection(std::vector<std::byte>& out, std::uint32_t id) const {
    const auto& c = connections_[id];
    std::vector<std::byte> data;
    for (const auto& f : {str_field("topic", c.topic), str_field("type", c.type), str_field("md5sum", "*"),
                          str_field("message_definition", c.definition), str_field("callerid", "/test"),
                          str_field("latching", c.latching ? "1" : "0")}) {
      data.insert(data.end(), f.begin(), f.end());
    }
    append_record(out, {field("op", std::uint8_t{0x07}), field("conn", id), str_field("topic", c.topic)}, data);
  }

  [[nodiscard]] std::string compression_name() const {
    switch (compression_) {
      case Compression::None: return "none";
      case Compression::Bz2: return "bz2";
      case Compression::Lz4: return "lz4";
    }
    return "none";
  }

  [[nodiscard]] std::vector<std::byte> compress(const std::vector<std::byte>& in) const {
    if (compression_ == Compression::None) return in;
    if (compression_ == Compression::Bz2) {
      std::vector<std::byte> out(in.size() + in.size() / 100 + 600);
      auto len = static_cast<unsigned>(out.size());
      // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast)
      auto* src = const_cast<char*>(reinterpret_cast<const char*>(in.data()));
      if (BZ2_bzBuffToBuffCompress(reinterpret_cast<char*>(out.data()), &len, src, static_cast<unsigned>(in.size()),
                                   9, 0, 0) != BZ_OK) {
        throw std::runtime_error("bz2 compression failed");
      }
      out.resize(len);
      return out;
    }
    std::vector<std::byte> out(LZ4F_compressFrameBound(in.size(), nullptr));
    const auto n = LZ4F_compressFrame(out.data(), out.size(), in.data(), in.size(), nullptr);
    if (LZ4F_isError(n)) throw std::runtime_error("lz4 compression failed");
    out.resize(n);
    return out;
  }

  Compression compression_;
  std::vector<TestConnection> connections_;
  std::vector<std::vector<Msg>> chunks_;
  std::vector<Msg> current_;
};

/// A temporary directory removed on destruction.
class TempDir {
public:
  TempDir() {
    std::random_device rd;
    path_ = std::filesystem::temp_directory_path() / ("bagbridge_test_" + std::to_string(rd()));
    std::filesystem::create_directories(path_);
  }
  ~TempDir() {
    std::error_code ec;
    std::filesystem::remove_all(path_, ec);
  }
  TempDir(const TempDir&) = delete;
  TempDir& operator=(const TempDir&) = delete;
  [[nodiscard]] const std::filesystem::path& path() const { return path_; }
  [[nodiscard]] std::filesystem::path operator/(std::string_view name) const { return path_ / name; }

private:
  std::filesystem::path path_;
};

}  // namespace bagbridge::test
