#include "bagbridge/core/bag_reader.hpp"

#include <bzlib.h>
#include <lz4frame.h>

#include <algorithm>
#include <limits>
#include <cstring>
#include <map>
#include <memory>
#include <queue>
#include <string_view>
#include <unordered_map>
#include <utility>

#include "bagbridge/core/byte_io.hpp"
#include "bagbridge/core/error.hpp"

namespace bagbridge {

namespace {

constexpr std::string_view kMagic = "#ROSBAG V2.0\n";

enum Op : std::uint8_t {
  kMessageData = 0x02,
  kBagHeader = 0x03,
  kIndexData = 0x04,
  kChunk = 0x05,
  kChunkInfo = 0x06,
  kConnection = 0x07,
};

/// The "name=value" fields of a record header (or of a connection record's data block).
class FieldMap {
public:
  explicit FieldMap(std::span<const std::byte> bytes) {
    ByteReader r(bytes);
    while (!r.done()) {
      const auto len = r.read<std::uint32_t>();
      const auto field = r.take(len);
      const auto* chars = reinterpret_cast<const char*>(field.data());
      const std::string_view sv(chars, field.size());
      const auto eq = sv.find('=');
      if (eq == std::string_view::npos) throw FormatError("record header field without '='");
      fields_.emplace_back(sv.substr(0, eq), field.subspan(eq + 1));
    }
  }

  [[nodiscard]] std::optional<std::span<const std::byte>> find(std::string_view name) const {
    for (const auto& [k, v] : fields_) {
      if (k == name) return v;
    }
    return std::nullopt;
  }

  [[nodiscard]] std::span<const std::byte> get(std::string_view name) const {
    if (auto v = find(name)) return *v;
    throw FormatError("record header is missing field '" + std::string(name) + "'");
  }

  template <WirePrimitive T>
  [[nodiscard]] T as(std::string_view name) const {
    const auto v = get(name);
    if (v.size() != sizeof(T)) throw FormatError("record header field '" + std::string(name) + "' has wrong size");
    T out;
    std::memcpy(&out, v.data(), sizeof(T));
    return out;
  }

  [[nodiscard]] Time time(std::string_view name) const {
    const auto v = get(name);
    if (v.size() != 8) throw FormatError("record header field '" + std::string(name) + "' is not a time");
    ByteReader r(v);
    const auto sec = r.read<std::uint32_t>();
    return {sec, r.read<std::uint32_t>()};
  }

  [[nodiscard]] std::string str(std::string_view name, std::string_view fallback = {}) const {
    if (auto v = find(name)) return {reinterpret_cast<const char*>(v->data()), v->size()};
    return std::string(fallback);
  }

  [[nodiscard]] std::uint8_t op() const { return as<std::uint8_t>("op"); }

private:
  std::vector<std::pair<std::string_view, std::span<const std::byte>>> fields_;
};

struct Record {
  FieldMap header;
  std::span<const std::byte> data;
};

Record read_record(ByteReader& r) {
  const auto header_len = r.read<std::uint32_t>();
  FieldMap header(r.take(header_len));
  const auto data_len = r.read<std::uint32_t>();
  return {std::move(header), r.take(data_len)};
}

Connection parse_connection(const Record& rec) {
  const FieldMap data(rec.data);
  Connection c;
  c.id = rec.header.as<std::uint32_t>("conn");
  c.topic = rec.header.str("topic");
  c.type = data.str("type");
  c.md5sum = data.str("md5sum");
  c.message_definition = data.str("message_definition");
  c.callerid = data.str("callerid");
  c.latching = data.str("latching") == "1";
  return c;
}

/// Bytes of a chunk, either a view into the mapped file or an owned decompressed buffer.
struct ChunkData {
  std::span<const std::byte> bytes;
  std::shared_ptr<const std::vector<std::byte>> owned;
};

/// Output buffer for decompressing a chunk whose header claims `declared` bytes. It grows with
/// the data actually produced instead of trusting the header, so a damaged or hostile bag
/// claiming gigabytes cannot make the reader allocate them.
class GrowingBuffer {
public:
  // One byte beyond the declared size: decoders may need free space to report the end of the
  // stream, and finish() tells "exactly right" from "too much".
  GrowingBuffer(std::size_t declared, std::size_t compressed)
      : declared_(declared), limit_(declared + 1), data_(std::min(limit_, compressed * 4 + 4096)) {}

  /// Free space after `used` bytes, growing the buffer if it is full.
  std::span<std::byte> room(std::size_t used) {
    if (used == data_.size()) {
      if (data_.size() == limit_) throw FormatError("chunk decompresses to more than its declared size");
      data_.resize(std::min(limit_, std::max<std::size_t>(data_.size() * 2, 4096)));
    }
    return std::span(data_).subspan(used);
  }
  std::vector<std::byte> finish(std::size_t used) {
    if (used != declared_) throw FormatError("chunk decompresses to a different size than declared");
    data_.resize(used);
    return std::move(data_);
  }

private:
  std::size_t declared_;
  std::size_t limit_;
  std::vector<std::byte> data_;
};

std::vector<std::byte> decompress_bz2(std::span<const std::byte> in, std::size_t declared) {
  bz_stream stream{};
  if (BZ2_bzDecompressInit(&stream, 0, 0) != BZ_OK) throw Error("cannot initialise bz2 decompression");
  const std::unique_ptr<bz_stream, decltype(&BZ2_bzDecompressEnd)> guard(&stream, &BZ2_bzDecompressEnd);
  // bzlib's API is not const-correct; it does not modify the source.
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-const-cast)
  stream.next_in = const_cast<char*>(reinterpret_cast<const char*>(in.data()));
  stream.avail_in = static_cast<unsigned int>(in.size());

  GrowingBuffer out(declared, in.size());
  std::size_t used = 0;
  for (;;) {
    const auto room = out.room(used);
    const auto chunk = std::min<std::size_t>(room.size(), std::numeric_limits<unsigned int>::max());
    stream.next_out = reinterpret_cast<char*>(room.data());
    stream.avail_out = static_cast<unsigned int>(chunk);
    const int rc = BZ2_bzDecompress(&stream);
    used += chunk - stream.avail_out;
    if (rc == BZ_STREAM_END) break;
    if (rc != BZ_OK) throw FormatError("bz2 chunk decompression failed (code " + std::to_string(rc) + ")");
    if (stream.avail_in == 0 && stream.avail_out != 0) throw FormatError("bz2 chunk is truncated");
  }
  return out.finish(used);
}

std::vector<std::byte> decompress_lz4(std::span<const std::byte> in, std::size_t declared) {
  // roslz4 writes standard LZ4 frames.
  LZ4F_dctx* raw = nullptr;
  if (LZ4F_isError(LZ4F_createDecompressionContext(&raw, LZ4F_VERSION))) {
    throw Error("cannot create lz4 decompression context");
  }
  const std::unique_ptr<LZ4F_dctx, decltype(&LZ4F_freeDecompressionContext)> ctx(raw, &LZ4F_freeDecompressionContext);

  GrowingBuffer out(declared, in.size());
  std::size_t src_off = 0;
  std::size_t used = 0;
  while (src_off < in.size()) {
    const auto room = out.room(used);
    std::size_t dst_size = room.size();
    std::size_t src_size = in.size() - src_off;
    const std::size_t ret = LZ4F_decompress(ctx.get(), room.data(), &dst_size, in.data() + src_off, &src_size, nullptr);
    if (LZ4F_isError(ret)) throw FormatError(std::string("lz4 chunk decompression failed: ") + LZ4F_getErrorName(ret));
    src_off += src_size;
    used += dst_size;
    if (ret == 0) break;
    if (src_size == 0 && dst_size == 0) throw FormatError("lz4 chunk decompression made no progress");
  }
  return out.finish(used);
}

ChunkData load_chunk(std::span<const std::byte> file, std::uint64_t position) {
  ByteReader r(file);
  r.seek(position);
  const auto rec = read_record(r);
  if (rec.header.op() != kChunk) throw FormatError("index points at a record that is not a chunk");

  const auto compression = rec.header.str("compression");
  const auto size = rec.header.as<std::uint32_t>("size");
  if (compression == "none") {
    if (size != rec.data.size()) throw FormatError("uncompressed chunk size does not match its header");
    return {rec.data, nullptr};
  }
  std::vector<std::byte> data;
  if (compression == "bz2") data = decompress_bz2(rec.data, size);
  else if (compression == "lz4") data = decompress_lz4(rec.data, size);
  else throw FormatError("unsupported chunk compression '" + compression + "'");
  auto buffer = std::make_shared<const std::vector<std::byte>>(std::move(data));
  return {std::span<const std::byte>(*buffer), buffer};
}

/// Calls `fn(record)` for each record inside a chunk.
template <typename Fn>
void for_each_record(std::span<const std::byte> chunk, Fn&& fn) {
  ByteReader r(chunk);
  while (!r.done()) fn(read_record(r));
}

}  // namespace

Ros1Bag::Ros1Bag(const std::filesystem::path& path) : path_(path), file_(path) {
  const auto bytes = file_.bytes();
  if (bytes.size() < kMagic.size() ||
      std::memcmp(bytes.data(), kMagic.data(), kMagic.size()) != 0) {
    throw FormatError("'" + path.string() + "' is not a ROS1 bag (format 2.0)");
  }
  ByteReader r(bytes);
  r.skip(kMagic.size());
  const auto header = read_record(r);
  if (header.header.op() != kBagHeader) throw FormatError("missing bag header record");
  const auto index_pos = header.header.as<std::uint64_t>("index_pos");

  if (index_pos == 0 || index_pos >= bytes.size()) {
    reindex();
    return;
  }
  try {
    read_index(index_pos);
  } catch (const FormatError&) {
    reindex();
  }
}

Ros1Bag::~Ros1Bag() = default;
Ros1Bag::Ros1Bag(Ros1Bag&&) noexcept = default;
Ros1Bag& Ros1Bag::operator=(Ros1Bag&&) noexcept = default;

void Ros1Bag::read_index(std::uint64_t index_pos) {
  std::vector<Connection> connections;
  std::vector<ChunkInfo> chunks;
  ByteReader r(file_.bytes());
  r.seek(index_pos);
  while (!r.done()) {
    const auto rec = read_record(r);
    switch (rec.header.op()) {
      case kConnection: connections.push_back(parse_connection(rec)); break;
      case kChunkInfo: {
        ChunkInfo ci;
        ci.position = rec.header.as<std::uint64_t>("chunk_pos");
        ci.start = rec.header.time("start_time");
        ci.end = rec.header.time("end_time");
        const auto n = rec.header.as<std::uint32_t>("count");
        // Check the claimed count against the record before reserving memory for it.
        if (static_cast<std::uint64_t>(n) * 8 > rec.data.size()) throw FormatError("chunk info count exceeds its record");
        ByteReader d(rec.data);
        ci.counts.reserve(n);
        for (std::uint32_t i = 0; i < n; ++i) {
          const auto conn = d.read<std::uint32_t>();
          ci.counts.emplace_back(conn, d.read<std::uint32_t>());
        }
        chunks.push_back(std::move(ci));
        break;
      }
      default: break;
    }
  }
  std::ranges::sort(connections, {}, &Connection::id);
  std::ranges::sort(chunks, {}, &ChunkInfo::position);
  connections_ = std::move(connections);
  chunks_ = std::move(chunks);
}

void Ros1Bag::reindex() {
  reindexed_ = true;
  connections_.clear();
  chunks_.clear();
  std::map<std::uint32_t, Connection> connections;

  ByteReader r(file_.bytes());
  r.skip(kMagic.size());
  (void)read_record(r);  // bag header

  // Scan record by record; a truncated record marks where the recorder was killed.
  while (!r.done()) {
    const auto position = r.pos();
    try {
      const auto rec = read_record(r);
      const auto op = rec.header.op();
      if (op == kConnection) {
        auto c = parse_connection(rec);
        connections.try_emplace(c.id, std::move(c));
      } else if (op == kChunk) {
        const auto chunk = load_chunk(file_.bytes(), position);
        ChunkInfo ci;
        ci.position = position;
        std::map<std::uint32_t, std::uint32_t> counts;
        bool any = false;
        for_each_record(chunk.bytes, [&](const Record& inner) {
          const auto inner_op = inner.header.op();
          if (inner_op == kConnection) {
            auto c = parse_connection(inner);
            connections.try_emplace(c.id, std::move(c));
          } else if (inner_op == kMessageData) {
            const auto t = inner.header.time("time");
            ci.start = any ? std::min(ci.start, t) : t;
            ci.end = any ? std::max(ci.end, t) : t;
            any = true;
            ++counts[inner.header.as<std::uint32_t>("conn")];
          }
        });
        if (any) {
          ci.counts.assign(counts.begin(), counts.end());
          chunks_.push_back(std::move(ci));
        }
      }
    } catch (const FormatError&) {
      break;
    }
  }
  for (auto& [id, c] : connections) connections_.push_back(std::move(c));
}

Time Ros1Bag::start_time() const noexcept {
  if (chunks_.empty()) return {};
  return std::ranges::min(chunks_, {}, &ChunkInfo::start).start;
}

Time Ros1Bag::end_time() const noexcept {
  if (chunks_.empty()) return {};
  return std::ranges::max(chunks_, {}, &ChunkInfo::end).end;
}

std::uint64_t Ros1Bag::message_count() const noexcept {
  std::uint64_t n = 0;
  for (const auto& c : chunks_) {
    for (const auto& [id, count] : c.counts) n += count;
  }
  return n;
}

std::uint64_t Ros1Bag::message_count(std::uint32_t connection_id) const noexcept {
  std::uint64_t n = 0;
  for (const auto& c : chunks_) {
    for (const auto& [id, count] : c.counts) {
      if (id == connection_id) n += count;
    }
  }
  return n;
}

std::string Ros1Bag::chunk_compression(const ChunkInfo& chunk) const {
  ByteReader r(file_.bytes());
  r.seek(chunk.position);
  return read_record(r).header.str("compression", "none");
}

void Ros1Bag::read(const ReadOptions& options, const std::function<bool(const MessageView&)>& callback) const {
  std::unordered_map<std::uint32_t, const Connection*> selected;
  for (const auto& c : connections_) {
    if (!options.connection_filter || options.connection_filter(c)) selected.emplace(c.id, &c);
  }
  if (selected.empty()) return;

  const auto in_range = [&](Time t) {
    return (!options.start || t >= *options.start) && (!options.end || t <= *options.end);
  };

  std::vector<const ChunkInfo*> chunks;
  for (const auto& ci : chunks_) {
    if (options.start && ci.end < *options.start) continue;
    if (options.end && ci.start > *options.end) continue;
    const bool relevant = std::ranges::any_of(ci.counts, [&](const auto& p) { return selected.contains(p.first); });
    if (relevant) chunks.push_back(&ci);
  }
  std::ranges::sort(chunks, [](const ChunkInfo* a, const ChunkInfo* b) {
    return std::tie(a->start, a->position) < std::tie(b->start, b->position);
  });

  // K-way merge: chunks may overlap in time, and messages inside a chunk are in arrival
  // order, not timestamp order. A chunk is only decompressed once the merge reaches its start
  // time, so memory stays bounded by the chunks that overlap in time.
  //
  // Messages with equal timestamps come out in the order of ROS1's Python rosbag API, which
  // merges per-connection indexes: by connection id, then by position in the file. Ties are
  // common in bags recorded from a simulated /clock, and analysis code that pairs messages
  // across topics depends on this order.
  struct Pending {
    Time time;
    std::uint32_t connection_id;
    std::uint64_t chunk_position;
    std::uint64_t record;  ///< Index of the record within its chunk.
    const Connection* connection;
    std::span<const std::byte> data;
    std::shared_ptr<const std::vector<std::byte>> keep_alive;
  };
  const auto later = [](const Pending& a, const Pending& b) {
    return std::tie(a.time, a.connection_id, a.chunk_position, a.record) >
           std::tie(b.time, b.connection_id, b.chunk_position, b.record);
  };
  std::priority_queue<Pending, std::vector<Pending>, decltype(later)> heap(later);
  std::size_t next = 0;

  const auto load = [&](const ChunkInfo& ci) {
    auto chunk = load_chunk(file_.bytes(), ci.position);
    std::uint64_t record = 0;
    for_each_record(chunk.bytes, [&](const Record& rec) {
      ++record;
      if (rec.header.op() != kMessageData) return;
      const auto it = selected.find(rec.header.as<std::uint32_t>("conn"));
      if (it == selected.end()) return;
      const auto t = rec.header.time("time");
      if (!in_range(t)) return;
      heap.push({t, it->first, ci.position, record, it->second, rec.data, chunk.owned});
    });
  };

  for (;;) {
    while (next < chunks.size() && (heap.empty() || chunks[next]->start <= heap.top().time)) load(*chunks[next++]);
    if (heap.empty()) break;
    const Pending top = heap.top();
    heap.pop();
    if (!callback(MessageView{*top.connection, top.time, top.data})) return;
  }
}

}  // namespace bagbridge
