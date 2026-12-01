#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>

#include "bagbridge/core/bag_reader.hpp"
#include "bagbridge/core/error.hpp"
#include "bagbridge/core/testing.hpp"

namespace bagbridge {
namespace {

using test::BagWriter;
using test::Ros1Buffer;
using test::TempDir;

std::vector<std::byte> payload(std::uint32_t v) {
  Ros1Buffer b;
  b.put(v);
  return b.bytes;
}

std::uint32_t value_of(std::span<const std::byte> data) {
  std::uint32_t v = 0;
  std::memcpy(&v, data.data(), sizeof v);
  return v;
}

/// Two connections; chunk 2 overlaps chunk 1 in time and is internally out of order.
void fill(BagWriter& w) {
  const auto a = w.add_connection({"/a", "std_msgs/UInt32", "uint32 data\n", false});
  const auto b = w.add_connection({"/b", "std_msgs/UInt32", "uint32 data\n", true});
  w.write(a, {10, 0}, payload(1));
  w.write(b, {12, 0}, payload(3));
  w.write(a, {14, 0}, payload(5));
  w.flush_chunk();
  w.write(b, {13, 0}, payload(4));
  w.write(a, {11, 0}, payload(2));
  w.write(a, {15, 0}, payload(6));
  w.flush_chunk();
  w.write(b, {20, 0}, payload(7));
}

std::vector<std::uint32_t> read_values(const Ros1Bag& bag, const ReadOptions& opts = {}) {
  std::vector<std::uint32_t> out;
  bag.read(opts, [&](const MessageView& m) {
    out.push_back(value_of(m.data));
    return true;
  });
  return out;
}

class BagReaderCompression : public ::testing::TestWithParam<BagWriter::Compression> {};

TEST_P(BagReaderCompression, ReadsAllMessagesInTimeOrder) {
  TempDir dir;
  BagWriter w(GetParam());
  fill(w);
  w.save(dir / "t.bag");

  const Ros1Bag bag(dir / "t.bag");
  EXPECT_FALSE(bag.reindexed());
  ASSERT_EQ(bag.connections().size(), 2U);
  EXPECT_EQ(bag.connections()[1].topic, "/b");
  EXPECT_TRUE(bag.connections()[1].latching);
  EXPECT_EQ(bag.connections()[0].message_definition, "uint32 data\n");
  EXPECT_EQ(bag.chunks().size(), 3U);
  EXPECT_EQ(bag.message_count(), 7U);
  EXPECT_EQ(bag.message_count(0), 4U);
  EXPECT_EQ(bag.start_time(), (Time{10, 0}));
  EXPECT_EQ(bag.end_time(), (Time{20, 0}));
  EXPECT_EQ(read_values(bag), (std::vector<std::uint32_t>{1, 2, 3, 4, 5, 6, 7}));
}

INSTANTIATE_TEST_SUITE_P(AllCompressions, BagReaderCompression,
                         ::testing::Values(BagWriter::Compression::None, BagWriter::Compression::Bz2,
                                           BagWriter::Compression::Lz4));

TEST(BagReader, BreaksTimestampTiesLikeRosbagPython) {
  // Equal timestamps: rosbag (Python) yields lower connection ids first, then file order,
  // whatever chunk the message is in.
  TempDir dir;
  BagWriter w;
  const auto a = w.add_connection({"/a", "std_msgs/UInt32", "uint32 data\n", false});
  const auto b = w.add_connection({"/b", "std_msgs/UInt32", "uint32 data\n", false});
  w.write(b, {5, 0}, payload(1));
  w.write(b, {6, 0}, payload(4));
  w.flush_chunk();
  w.write(a, {5, 0}, payload(0));  // later in the file, but connection /a comes first
  w.write(b, {5, 0}, payload(2));
  w.write(a, {6, 0}, payload(3));
  w.save(dir / "t.bag");
  EXPECT_EQ(read_values(Ros1Bag(dir / "t.bag")), (std::vector<std::uint32_t>{0, 1, 2, 3, 4}));
}

TEST(BagReader, ReportsChunkCompression) {
  TempDir dir;
  BagWriter w(BagWriter::Compression::Lz4);
  fill(w);
  w.save(dir / "t.bag");
  const Ros1Bag bag(dir / "t.bag");
  EXPECT_EQ(bag.chunk_compression(bag.chunks().front()), "lz4");
}

TEST(BagReader, FiltersByConnectionAndTime) {
  TempDir dir;
  BagWriter w;
  fill(w);
  w.save(dir / "t.bag");
  const Ros1Bag bag(dir / "t.bag");

  ReadOptions only_a;
  only_a.connection_filter = [](const Connection& c) { return c.topic == "/a"; };
  EXPECT_EQ(read_values(bag, only_a), (std::vector<std::uint32_t>{1, 2, 5, 6}));

  ReadOptions window;
  window.start = Time{12, 0};
  window.end = Time{14, 0};
  EXPECT_EQ(read_values(bag, window), (std::vector<std::uint32_t>{3, 4, 5}));
}

TEST(BagReader, StopsWhenCallbackReturnsFalse) {
  TempDir dir;
  BagWriter w;
  fill(w);
  w.save(dir / "t.bag");
  const Ros1Bag bag(dir / "t.bag");
  int n = 0;
  bag.read([&](const MessageView&) { return ++n < 3; });
  EXPECT_EQ(n, 3);
}

TEST(BagReader, ReindexesBagWithoutIndex) {
  TempDir dir;
  BagWriter w(BagWriter::Compression::Bz2);
  fill(w);
  w.save(dir / "t.bag.active", /*with_index=*/false);
  const Ros1Bag bag(dir / "t.bag.active");
  EXPECT_TRUE(bag.reindexed());
  EXPECT_EQ(bag.connections().size(), 2U);
  EXPECT_EQ(read_values(bag), (std::vector<std::uint32_t>{1, 2, 3, 4, 5, 6, 7}));
}

TEST(BagReader, RecoversCompleteChunksFromTruncatedRecording) {
  TempDir dir;
  BagWriter w;
  fill(w);
  // The last chunk is followed by a 67-byte index data record; cut into the chunk itself.
  w.save(dir / "t.bag.active", /*with_index=*/false, /*truncate_bytes=*/80);
  const Ros1Bag bag(dir / "t.bag.active");
  EXPECT_TRUE(bag.reindexed());
  EXPECT_EQ(read_values(bag), (std::vector<std::uint32_t>{1, 2, 3, 4, 5, 6}));  // last chunk lost
}

TEST(BagReader, RejectsNonBagFiles) {
  TempDir dir;
  std::ofstream(dir / "x.bag") << "#ROSBAG V1.2\nold format";
  EXPECT_THROW(Ros1Bag(dir / "x.bag"), FormatError);
  EXPECT_THROW(Ros1Bag(dir / "missing.bag"), Error);
}

/// Opt-in check against real recordings: BAGBRIDGE_REAL_BAG=/path/to/file.bag
TEST(BagReader, RealBagMatchesItsIndex) {
  const char* path = std::getenv("BAGBRIDGE_REAL_BAG");
  if (path == nullptr) GTEST_SKIP() << "set BAGBRIDGE_REAL_BAG to run";
  const Ros1Bag bag(path);
  std::uint64_t n = 0;
  Time last{};
  bag.read([&](const MessageView& m) {
    EXPECT_GE(m.time, last);
    last = m.time;
    ++n;
    return true;
  });
  EXPECT_EQ(n, bag.message_count());
}

}  // namespace
}  // namespace bagbridge
