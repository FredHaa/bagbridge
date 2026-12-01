// Fuzzes the ROS1 bag reader: record parsing, the index, chunk decompression (bz2, lz4) and
// re-indexing of bags without an index. Malformed input must raise bagbridge::Error; anything
// else (crash, sanitizer report, other exception, runaway allocation) is a bug.

#include <cstddef>
#include <cstdint>

#include "bagbridge/core/error.hpp"
#include "fuzz_common.hpp"

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  const bagbridge::fuzz::MemFile file({data, size});
  try {
    const bagbridge::Ros1Bag bag(file.path());
    (void)bag.start_time();
    (void)bag.end_time();
    (void)bag.message_count();
    for (const auto& c : bag.chunks()) (void)bag.chunk_compression(c);
    std::size_t checksum = 0;
    bag.read([&](const bagbridge::MessageView& m) {
      for (const auto b : m.data) checksum += static_cast<std::size_t>(b);  // touch every byte
      checksum += m.connection.topic.size();
      return true;
    });
    // Reading a window exercises the chunk selection by time.
    bagbridge::ReadOptions window;
    window.start = bag.start_time();
    window.end = bag.start_time();
    bag.read(window, [](const bagbridge::MessageView&) { return true; });
  } catch (const bagbridge::Error&) {
  }
  return 0;
}
