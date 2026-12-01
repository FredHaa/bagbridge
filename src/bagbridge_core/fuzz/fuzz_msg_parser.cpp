// Fuzzes the .msg parser in both dialects and the ROS1 definition bundles found in bags.
// Beyond not crashing, checks the msggen round trip: whatever parses must re-emit as ROS2 .msg
// text that parses to the same definition.

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <string_view>

#include "bagbridge/core/error.hpp"
#include "fuzz_common.hpp"

namespace {

bool same_fields(const bagbridge::MsgSpec& a, const bagbridge::MsgSpec& b) {
  if (a.fields.size() != b.fields.size() || a.constants.size() != b.constants.size()) return false;
  for (std::size_t i = 0; i < a.fields.size(); ++i) {
    if (a.fields[i].name != b.fields[i].name || a.fields[i].type.str() != b.fields[i].type.str()) return false;
  }
  for (std::size_t i = 0; i < a.constants.size(); ++i) {
    if (a.constants[i].name != b.constants[i].name || a.constants[i].value != b.constants[i].value) return false;
  }
  return true;
}

}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const std::uint8_t* data, std::size_t size) {
  if (size == 0) return 0;
  using bagbridge::Dialect;
  const auto mode = data[0] % 3;
  const std::string_view text(reinterpret_cast<const char*>(data + 1), size - 1);
  try {
    if (mode == 2) {
      for (const auto& spec : bagbridge::parse_ros1_bundle("fuzz_msgs/Top", text)) (void)bagbridge::to_msg_text(spec);
      return 0;
    }
    // What msggen does: a parsed definition (ROS1: after deriving its ROS2 form) is written out
    // as ROS2 .msg text, which must parse back to the same definition.
    const auto dialect = mode == 0 ? Dialect::Ros1 : Dialect::Ros2;
    auto spec = bagbridge::parse_msg("fuzz_msgs/Fuzz", text, dialect);
    if (dialect == Dialect::Ros1) spec = bagbridge::derive_ros2_spec(spec, bagbridge::TypeMapping::defaults());
    const auto emitted = bagbridge::to_msg_text(spec);
    std::optional<bagbridge::MsgSpec> again;
    try {
      again = bagbridge::parse_msg(spec.full_name(), emitted, Dialect::Ros2);
    } catch (const bagbridge::Error& e) {
      std::cerr << "emitted definition does not parse: " << e.what() << "\n--- emitted:\n" << emitted << '\n';
      std::abort();
    }
    if (!same_fields(spec, *again)) {
      std::cerr << "round trip changed the definition\n--- emitted:\n" << emitted << "\n--- parsed again as:\n"
                << bagbridge::to_msg_text(*again) << '\n';
      std::abort();
    }
  } catch (const bagbridge::Error&) {
  }
  return 0;
}
