#pragma once

#include <functional>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "bagbridge/core/msg_spec.hpp"

namespace bagbridge {

/// Rules for naming ROS1 types in ROS2.
///
/// Almost every type keeps its "pkg/Type" name; the exceptions are types that moved package
/// when ROS2 was designed (e.g. tf's message moved into tf2_msgs).
class TypeMapping {
public:
  /// Mapping with the renames needed for the common ROS1 ecosystem.
  [[nodiscard]] static TypeMapping defaults();

  void add_rename(const std::string& ros1, const std::string& ros2);

  /// "pkg/Type" (ROS1) -> "pkg/Type" (ROS2).
  [[nodiscard]] std::string ros2_type(std::string_view ros1_type) const;

private:
  std::map<std::string, std::string, std::less<>> renames_;
};

/// "pkg/Type" -> "pkg/msg/Type", the form ROS2 uses for topic types.
[[nodiscard]] std::string to_ros2_interface_name(std::string_view type);

/// Converts identifiers to the snake_case ROS2 requires for field names: "D" -> "d",
/// "frameId" -> "frame_id", "HTTPStatus" -> "http_status".
[[nodiscard]] std::string to_snake_case(std::string_view name);

/// Derives the ROS2 equivalent of a ROS1 message definition, for types with no ROS2 port:
/// time/duration become builtin_interfaces messages, referenced types are renamed through
/// `mapping`, field names become snake_case and constant names upper case.
[[nodiscard]] MsgSpec derive_ros2_spec(const MsgSpec& ros1, const TypeMapping& mapping);

/// Merges several versions of one message (highest priority first) into a superset, so a
/// single ROS2 type can hold data recorded with any of them. Starts from versions[0]; a field
/// that only exists in a later version is inserted right after the field it followed there.
/// When versions disagree on a field's type the higher-priority type wins. Constants are
/// unioned. Each decision is appended to `notes` if given.
[[nodiscard]] MsgSpec merge_versions(std::span<const MsgSpec> versions, std::vector<std::string>* notes = nullptr);

}  // namespace bagbridge
