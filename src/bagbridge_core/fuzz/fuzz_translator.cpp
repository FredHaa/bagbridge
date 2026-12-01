// Fuzzes ROS1 -> CDR translation with the real message types from the recordings (images,
// point clouds, maps, markers, TF, the custom tracker messages). The first byte picks the type,
// the rest is the serialized ROS1 message. Truncated or inconsistent messages must raise
// bagbridge::FormatError, never read out of bounds.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "bagbridge/core/error.hpp"
#include "fuzz_common.hpp"

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  static const auto fixtures = bagbridge::fuzz::make_fixtures();
  if (size == 0) return 0;
  const auto& f = *fixtures[data[0] % fixtures.size()];
  const std::span<const std::byte> ros1(reinterpret_cast<const std::byte*>(data + 1), size - 1);
  std::vector<std::byte> out;
  try {
    f.plan->translate(ros1, out);
  } catch (const bagbridge::FormatError&) {
  }
  return 0;
}
