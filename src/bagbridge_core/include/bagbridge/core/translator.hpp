#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "bagbridge/core/msg_spec.hpp"
#include "bagbridge/core/type_mapping.hpp"

namespace bagbridge {

namespace detail {
struct StructPlan;
struct SrcLayout;
}  // namespace detail

/// A compiled ROS1 -> ROS2 conversion for one pair of types. Cheap to copy; valid for as long
/// as the Translator that produced it. `translate` is const and safe to call concurrently.
class MessagePlan {
public:
  /// Converts one ROS1-serialized message into a CDR payload (replacing `out`'s contents).
  /// Throws FormatError if `ros1` is malformed.
  void translate(std::span<const std::byte> ros1, std::vector<std::byte>& out) const;

  [[nodiscard]] const std::string& ros1_type() const;
  [[nodiscard]] const std::string& ros2_type() const;
  /// Human-readable notes about lossy steps: dropped/defaulted fields, narrowed numbers.
  [[nodiscard]] const std::vector<std::string>& notes() const { return *notes_; }

private:
  friend class Translator;
  MessagePlan(const detail::StructPlan* root, std::shared_ptr<const std::vector<std::string>> notes)
      : root_(root), notes_(std::move(notes)) {}

  const detail::StructPlan* root_;
  std::shared_ptr<const std::vector<std::string>> notes_;
};

/// Compiles structural mappings between ROS1 and ROS2 message definitions.
///
/// Fields are matched by name (exactly, then via snake_case, then case-insensitively), so the
/// usual ROS1 -> ROS2 differences are handled without hand-written converters:
///   * std_msgs/Header lost `seq`                         -> source field skipped
///   * `time`/`duration` became builtin_interfaces msgs   -> converted (durations normalised)
///   * sensor_msgs/CameraInfo `K` became `k`              -> matched case-insensitively
///   * visualization_msgs/Marker gained texture/mesh fields -> filled with defaults
/// Fields must keep their relative order (true for every ROS port we know of); reordering
/// raises TypeError at compile time instead of producing garbage.
///
/// Nested messages are only mapped onto each other when their names correspond through the
/// TypeMapping, so e.g. a sensor_msgs/Image is never reinterpreted as a CompressedImage.
///
/// Compiling is not thread-safe; translating with the resulting plans is.
class Translator {
public:
  struct Options {
    /// false: a field whose type changed incompatibly (schema drift between message
    /// versions) is dropped and the ROS2 field defaulted, with a note. true: TypeError.
    bool strict = false;
  };

  Translator(const SpecRegistry& ros1, const SpecRegistry& ros2, TypeMapping mapping = TypeMapping::defaults());
  Translator(const SpecRegistry& ros1, const SpecRegistry& ros2, TypeMapping mapping, Options options);
  ~Translator();
  Translator(const Translator&) = delete;
  Translator& operator=(const Translator&) = delete;

  /// Compiles (or returns the cached) plan. Throws TypeError if the types are incompatible or unknown.
  [[nodiscard]] MessagePlan plan(std::string_view ros1_type, std::string_view ros2_type);
  /// Same, with the ROS2 type chosen by the TypeMapping.
  [[nodiscard]] MessagePlan plan(std::string_view ros1_type);

  [[nodiscard]] const TypeMapping& mapping() const noexcept { return mapping_; }

private:
  const detail::StructPlan& compile(const std::string& src_type, const std::string& dst_type,
                                    std::vector<std::string>& notes);
  const detail::SrcLayout& layout(const std::string& src_type);

  const SpecRegistry& ros1_;
  const SpecRegistry& ros2_;
  TypeMapping mapping_;
  Options options_;
  std::map<std::pair<std::string, std::string>, std::unique_ptr<detail::StructPlan>> plans_;
  std::map<std::string, std::unique_ptr<detail::SrcLayout>> layouts_;
  std::map<std::pair<std::string, std::string>, std::shared_ptr<const std::vector<std::string>>> notes_;
};

}  // namespace bagbridge
