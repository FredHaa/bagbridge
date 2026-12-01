#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace bagbridge {

/// Which flavour of the .msg language a definition is written in.
enum class Dialect : std::uint8_t { Ros1, Ros2 };

/// Built-in field types. `Time` and `Duration` only exist in ROS1; ROS2 models them as
/// builtin_interfaces/{Time,Duration} messages.
enum class Prim : std::uint8_t {
  Bool, Int8, UInt8, Int16, UInt16, Int32, UInt32, Int64, UInt64, Float32, Float64, String, Time, Duration
};

/// Wire size of a primitive, or 0 for variable-length strings.
[[nodiscard]] std::size_t prim_size(Prim p) noexcept;
[[nodiscard]] std::string_view prim_name(Prim p) noexcept;
/// Parses a primitive type keyword (including the `char`/`byte` aliases of each dialect).
[[nodiscard]] std::optional<Prim> parse_prim(std::string_view name, Dialect dialect) noexcept;
[[nodiscard]] constexpr bool is_numeric(Prim p) noexcept { return p != Prim::String && p != Prim::Time && p != Prim::Duration; }

/// The type of a field: a primitive or a message ("pkg/Type"), optionally an array.
struct TypeRef {
  enum class Array : std::uint8_t { None, Fixed, Unbounded, Bounded };

  std::optional<Prim> prim;
  std::string complex;  ///< "pkg/Type" when not primitive.
  Array array = Array::None;
  std::uint32_t array_size = 0;    ///< Length for Fixed, upper bound for Bounded.
  std::uint32_t string_bound = 0;  ///< ROS2 `string<=N`; 0 = unbounded.

  [[nodiscard]] bool is_primitive() const noexcept { return prim.has_value(); }
  [[nodiscard]] bool is_array() const noexcept { return array != Array::None; }
  /// Element type spelled in .msg syntax, e.g. "float64", "geometry_msgs/Point", "string<=8".
  [[nodiscard]] std::string element_str() const;
  /// Full type spelled in .msg syntax, e.g. "float64[9]", "string[<=3]".
  [[nodiscard]] std::string str() const;
};

struct Field {
  std::string name;
  TypeRef type;
  std::string default_value;  ///< ROS2 default literal, empty if none.
};

struct Constant {
  Prim type{};
  std::string name;
  std::string value;  ///< Literal as written (unquoted for strings).
};

/// A parsed message definition.
struct MsgSpec {
  std::string package;
  std::string name;
  std::vector<Field> fields;
  std::vector<Constant> constants;
  std::string source_text;  ///< Original text, kept for re-emitting definitions.

  [[nodiscard]] std::string full_name() const { return package + "/" + name; }
};

/// Normalises "pkg/msg/Type" to "pkg/Type".
[[nodiscard]] std::string normalize_type_name(std::string_view name);

/// Parses one .msg definition. `full_name` ("pkg/Type") provides the package used to resolve
/// unqualified type names. Throws FormatError.
[[nodiscard]] MsgSpec parse_msg(std::string_view full_name, std::string_view text, Dialect dialect);

/// Parses the concatenated definition stored in a ROS1 bag connection record: the top-level
/// message followed by "=====\nMSG: pkg/Type" sections for every dependency.
[[nodiscard]] std::vector<MsgSpec> parse_ros1_bundle(std::string_view top_level_type, std::string_view text);

/// Renders a spec as ROS2 .msg text (canonical form: no comments, one item per line).
[[nodiscard]] std::string to_msg_text(const MsgSpec& spec);

/// Thread-safe collection of message specs with optional lazy loading.
class SpecRegistry {
public:
  /// Returns the .msg text for "pkg/Type", or nullopt if this loader does not know it.
  using Loader = std::function<std::optional<std::string>(std::string_view package, std::string_view type)>;

  explicit SpecRegistry(Dialect dialect) : dialect_(dialect) {}

  [[nodiscard]] Dialect dialect() const noexcept { return dialect_; }

  /// Adds a spec. Returns false (and keeps the existing one) if the name is already known.
  bool add(MsgSpec spec);
  /// Loaders are consulted in order when `find` misses.
  void add_loader(Loader loader);

  /// Returns nullptr if the type is unknown. Pointers stay valid for the registry's lifetime.
  [[nodiscard]] const MsgSpec* find(std::string_view full_name) const;
  /// Like find() but throws TypeError for unknown types.
  [[nodiscard]] const MsgSpec& get(std::string_view full_name) const;
  [[nodiscard]] std::vector<std::string> names() const;

private:
  Dialect dialect_;
  mutable std::mutex mutex_;
  mutable std::map<std::string, std::unique_ptr<MsgSpec>, std::less<>> specs_;
  mutable std::map<std::string, bool, std::less<>> negative_cache_;
  std::vector<Loader> loaders_;
};

/// Loader for directory trees laid out like an install space: <root>/<pkg>/msg/<Type>.msg.
[[nodiscard]] SpecRegistry::Loader directory_loader(std::vector<std::filesystem::path> roots);

/// Registers builtin_interfaces/{Time,Duration}; handy where no ROS2 install is available (tests).
void add_builtin_interfaces(SpecRegistry& registry);

/// Encodes `type` and all its dependencies in the "ros2msg" format used by MCAP schemas:
/// the main definition followed by "=====\nMSG: pkg/Type\n<definition>" sections.
[[nodiscard]] std::string encode_ros2msg_bundle(const SpecRegistry& registry, std::string_view type);

}  // namespace bagbridge
