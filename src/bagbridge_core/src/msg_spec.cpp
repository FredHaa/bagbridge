#include "bagbridge/core/msg_spec.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cstdlib>
#include <limits>
#include <fstream>
#include <set>
#include <sstream>
#include <utility>

#include "bagbridge/core/error.hpp"

namespace bagbridge {

namespace {

constexpr std::string_view kWhitespace = " \t\r\n";

std::string_view trim(std::string_view s) {
  const auto b = s.find_first_not_of(kWhitespace);
  if (b == std::string_view::npos) return {};
  const auto e = s.find_last_not_of(kWhitespace);
  return s.substr(b, e - b + 1);
}

std::vector<std::string_view> split_lines(std::string_view text) {
  std::vector<std::string_view> lines;
  while (!text.empty()) {
    const auto nl = text.find('\n');
    lines.push_back(text.substr(0, nl));
    if (nl == std::string_view::npos) break;
    text.remove_prefix(nl + 1);
  }
  return lines;
}

/// Position of the first '#' that is not inside a quoted string, or npos.
std::size_t find_comment(std::string_view s) {
  char quote = 0;
  for (std::size_t i = 0; i < s.size(); ++i) {
    const char c = s[i];
    if (quote != 0) {
      if (c == '\\') ++i;
      else if (c == quote) quote = 0;
    } else if (c == '"' || c == '\'') {
      quote = c;
    } else if (c == '#') {
      return i;
    }
  }
  return std::string_view::npos;
}

std::size_t find_unquoted(std::string_view s, char needle) {
  char quote = 0;
  for (std::size_t i = 0; i < s.size(); ++i) {
    const char c = s[i];
    if (quote != 0) {
      if (c == '\\') ++i;
      else if (c == quote) quote = 0;
    } else if (c == '"' || c == '\'') {
      quote = c;
    } else if (c == needle) {
      return i;
    }
  }
  return std::string_view::npos;
}

std::string unquote(std::string_view s) {
  if (s.size() >= 2 && (s.front() == '"' || s.front() == '\'') && s.back() == s.front()) {
    std::string out;
    for (std::size_t i = 1; i + 1 < s.size(); ++i) {
      if (s[i] == '\\' && i + 2 < s.size()) ++i;
      out.push_back(s[i]);
    }
    return out;
  }
  return std::string(s);
}

/// [A-Za-z][A-Za-z0-9_]*: what genmsg and rosidl accept for package, type, field and constant
/// names (rosidl is stricter about case, which derive_ros2_spec takes care of).
bool is_identifier(std::string_view s) {
  if (s.empty() || std::isalpha(static_cast<unsigned char>(s.front())) == 0) return false;
  return std::ranges::all_of(s, [](char c) { return std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '_'; });
}

bool is_type_name(std::string_view s) {
  const auto slash = s.find('/');
  if (slash == std::string_view::npos) return is_identifier(s);
  return is_identifier(s.substr(0, slash)) && is_identifier(s.substr(slash + 1));
}

template <typename T>
bool fits(std::string_view v) {
  if (v.starts_with('+')) v.remove_prefix(1);
  T x{};
  const auto* end = v.data() + v.size();
  const auto [ptr, ec] = std::from_chars(v.data(), end, x);
  return ec == std::errc{} && ptr == end;
}

/// Whether a constant's literal is valid for its type, as genmsg/rosidl would check it.
bool valid_constant(Prim type, std::string_view v) {
  switch (type) {
    case Prim::Bool: {
      std::string lower(v);
      for (auto& c : lower) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
      return lower == "true" || lower == "false" || lower == "0" || lower == "1";
    }
    case Prim::Int8: return fits<std::int8_t>(v);
    case Prim::UInt8: return fits<std::uint8_t>(v);
    case Prim::Int16: return fits<std::int16_t>(v);
    case Prim::UInt16: return fits<std::uint16_t>(v);
    case Prim::Int32: return fits<std::int32_t>(v);
    case Prim::UInt32: return fits<std::uint32_t>(v);
    case Prim::Int64: return fits<std::int64_t>(v);
    case Prim::UInt64: return fits<std::uint64_t>(v);
    case Prim::Float32:
    case Prim::Float64: {
      if (v.empty()) return false;
      const std::string text(v);
      char* end = nullptr;
      (void)std::strtod(text.c_str(), &end);
      return end == text.c_str() + text.size();
    }
    case Prim::String: return true;
    case Prim::Time:
    case Prim::Duration: return false;
  }
  return false;
}

std::uint32_t parse_u32(std::string_view s, std::string_view context) {
  std::uint32_t v = 0;
  const auto* end = s.data() + s.size();
  const auto [ptr, ec] = std::from_chars(s.data(), end, v);
  if (ec != std::errc{} || ptr != end) {
    throw FormatError("invalid number '" + std::string(s) + "' in " + std::string(context));
  }
  return v;
}

[[noreturn]] void fail(std::string_view type, std::string_view line, const std::string& why) {
  throw FormatError("cannot parse definition of " + std::string(type) + ": " + why + " (line: '" +
                    std::string(line) + "')");
}

std::pair<std::string, std::string> split_package(std::string_view full_name) {
  const auto n = normalize_type_name(full_name);
  const auto slash = n.find('/');
  if (slash == std::string::npos) return {"", n};
  return {n.substr(0, slash), n.substr(slash + 1)};
}

TypeRef parse_type(std::string_view token, std::string_view package, Dialect dialect, std::string_view type,
                   std::string_view line) {
  TypeRef t;
  std::string_view base = token;
  if (const auto lb = token.find('['); lb != std::string_view::npos) {
    if (token.back() != ']') fail(type, line, "unterminated array brackets");
    base = token.substr(0, lb);
    const auto inner = token.substr(lb + 1, token.size() - lb - 2);
    if (inner.empty()) {
      t.array = TypeRef::Array::Unbounded;
    } else if (inner.starts_with("<=")) {
      if (dialect == Dialect::Ros1) fail(type, line, "bounded arrays are not valid ROS1");
      t.array = TypeRef::Array::Bounded;
      t.array_size = parse_u32(inner.substr(2), line);
    } else {
      t.array = TypeRef::Array::Fixed;
      t.array_size = parse_u32(inner, line);
    }
  }
  if (const auto le = base.find("<="); le != std::string_view::npos) {
    if (dialect == Dialect::Ros1 || base.substr(0, le) != "string") fail(type, line, "unsupported bounded type");
    t.prim = Prim::String;
    t.string_bound = parse_u32(base.substr(le + 2), line);
    return t;
  }
  if (base == "wstring") fail(type, line, "wstring is not supported");
  if (auto p = parse_prim(base, dialect)) {
    t.prim = p;
    return t;
  }
  if (base.find('/') != std::string_view::npos) {
    t.complex = normalize_type_name(base);
    if (!is_type_name(t.complex)) fail(type, line, "invalid type name '" + std::string(base) + "'");
  } else if (dialect == Dialect::Ros1 && base == "Header") {
    t.complex = "std_msgs/Header";
  } else {
    if (!is_identifier(base)) fail(type, line, "invalid type name '" + std::string(base) + "'");
    t.complex = std::string(package) + "/" + std::string(base);
  }
  return t;
}

}  // namespace

std::size_t prim_size(Prim p) noexcept {
  switch (p) {
    case Prim::Bool:
    case Prim::Int8:
    case Prim::UInt8: return 1;
    case Prim::Int16:
    case Prim::UInt16: return 2;
    case Prim::Int32:
    case Prim::UInt32:
    case Prim::Float32: return 4;
    case Prim::Int64:
    case Prim::UInt64:
    case Prim::Float64:
    case Prim::Time:
    case Prim::Duration: return 8;
    case Prim::String: return 0;
  }
  return 0;
}

std::string_view prim_name(Prim p) noexcept {
  switch (p) {
    case Prim::Bool: return "bool";
    case Prim::Int8: return "int8";
    case Prim::UInt8: return "uint8";
    case Prim::Int16: return "int16";
    case Prim::UInt16: return "uint16";
    case Prim::Int32: return "int32";
    case Prim::UInt32: return "uint32";
    case Prim::Int64: return "int64";
    case Prim::UInt64: return "uint64";
    case Prim::Float32: return "float32";
    case Prim::Float64: return "float64";
    case Prim::String: return "string";
    case Prim::Time: return "time";
    case Prim::Duration: return "duration";
  }
  return "?";
}

std::optional<Prim> parse_prim(std::string_view name, Dialect dialect) noexcept {
  static constexpr std::array<std::pair<std::string_view, Prim>, 12> kCommon{{
      {"bool", Prim::Bool},       {"int8", Prim::Int8},       {"uint8", Prim::UInt8},     {"int16", Prim::Int16},
      {"uint16", Prim::UInt16},   {"int32", Prim::Int32},     {"uint32", Prim::UInt32},   {"int64", Prim::Int64},
      {"uint64", Prim::UInt64},   {"float32", Prim::Float32}, {"float64", Prim::Float64}, {"string", Prim::String},
  }};
  for (const auto& [n, p] : kCommon) {
    if (n == name) return p;
  }
  if (name == "char") return Prim::UInt8;  // Both dialects: char is an unsigned 8-bit value.
  if (dialect == Dialect::Ros1) {
    if (name == "byte") return Prim::Int8;  // ROS1: deprecated alias for int8.
    if (name == "time") return Prim::Time;
    if (name == "duration") return Prim::Duration;
  } else if (name == "byte") {
    return Prim::UInt8;  // ROS2: byte is an IDL octet.
  }
  return std::nullopt;
}

std::string TypeRef::element_str() const {
  std::string s = prim ? std::string(prim_name(*prim)) : complex;
  if (string_bound != 0) s += "<=" + std::to_string(string_bound);
  return s;
}

std::string TypeRef::str() const {
  std::string s = element_str();
  switch (array) {
    case Array::None: break;
    case Array::Fixed: s += "[" + std::to_string(array_size) + "]"; break;
    case Array::Unbounded: s += "[]"; break;
    case Array::Bounded: s += "[<=" + std::to_string(array_size) + "]"; break;
  }
  return s;
}

std::string normalize_type_name(std::string_view name) {
  std::string n(trim(name));
  if (const auto p = n.find("/msg/"); p != std::string::npos) n.erase(p, 4);
  return n;
}

MsgSpec parse_msg(std::string_view full_name, std::string_view text, Dialect dialect) {
  MsgSpec spec;
  std::tie(spec.package, spec.name) = split_package(full_name);
  if (!is_identifier(spec.name) || (!spec.package.empty() && !is_identifier(spec.package))) {
    throw FormatError("invalid message type name '" + std::string(full_name) + "'");
  }
  spec.source_text = std::string(text);
  std::set<std::string, std::less<>> field_names;
  std::set<std::string, std::less<>> constant_names;

  for (const auto raw : split_lines(text)) {
    auto line = trim(raw);
    if (line.empty() || line.front() == '#') continue;

    const auto ws = line.find_first_of(" \t");
    if (ws == std::string_view::npos) fail(full_name, raw, "expected '<type> <name>'");
    const auto type_token = line.substr(0, ws);
    auto rest = trim(line.substr(ws));

    // ROS1 string constants take the rest of the line verbatim, '#' included.
    const bool ros1_string_constant = dialect == Dialect::Ros1 && type_token == "string" &&
                                      rest.find('=') != std::string_view::npos;
    if (!ros1_string_constant) {
      const auto hash = dialect == Dialect::Ros1 ? rest.find('#') : find_comment(rest);
      if (hash != std::string_view::npos) rest = trim(rest.substr(0, hash));
    }
    if (rest.empty()) fail(full_name, raw, "missing field name");

    const auto type = parse_type(type_token, spec.package, dialect, full_name, raw);
    const auto eq = dialect == Dialect::Ros1 ? rest.find('=') : find_unquoted(rest, '=');
    if (eq != std::string_view::npos) {
      if (!type.prim || type.is_array() || *type.prim == Prim::Time || *type.prim == Prim::Duration) {
        fail(full_name, raw, "constants must be of a primitive, non-array type");
      }
      auto value = trim(rest.substr(eq + 1));
      const auto name = trim(rest.substr(0, eq));
      if (!is_identifier(name)) fail(full_name, raw, "invalid constant name");
      if (!constant_names.emplace(name).second) fail(full_name, raw, "duplicate constant name");
      if (!valid_constant(*type.prim, value)) fail(full_name, raw, "invalid value for a " + std::string(prim_name(*type.prim)));
      spec.constants.push_back({*type.prim, std::string(name),
                                dialect == Dialect::Ros2 && *type.prim == Prim::String ? unquote(value)
                                                                                         : std::string(value)});
      continue;
    }

    Field f;
    f.type = type;
    const auto name_end = rest.find_first_of(" \t");
    f.name = std::string(rest.substr(0, name_end));
    if (!is_identifier(f.name)) fail(full_name, raw, "invalid field name");
    if (!field_names.emplace(f.name).second) fail(full_name, raw, "duplicate field name");
    if (name_end != std::string_view::npos) {
      if (dialect == Dialect::Ros1) fail(full_name, raw, "unexpected text after field name");
      f.default_value = std::string(trim(rest.substr(name_end)));
    }
    spec.fields.push_back(std::move(f));
  }
  return spec;
}

std::vector<MsgSpec> parse_ros1_bundle(std::string_view top_level_type, std::string_view text) {
  std::vector<MsgSpec> specs;
  std::string current_type = normalize_type_name(top_level_type);
  std::string current_text;
  bool expect_msg_header = false;

  auto flush = [&] {
    if (!current_type.empty()) specs.push_back(parse_msg(current_type, current_text, Dialect::Ros1));
    current_text.clear();
  };

  for (const auto raw : split_lines(text)) {
    const auto line = trim(raw);
    if (line.size() >= 10 && line.find_first_not_of('=') == std::string_view::npos) {
      flush();
      current_type.clear();
      expect_msg_header = true;
      continue;
    }
    if (expect_msg_header) {
      if (line.empty()) continue;
      if (!line.starts_with("MSG:")) {
        throw FormatError("malformed ROS1 definition bundle for " + std::string(top_level_type) +
                          ": expected 'MSG:' after separator");
      }
      current_type = normalize_type_name(line.substr(4));
      expect_msg_header = false;
      continue;
    }
    current_text.append(raw).push_back('\n');
  }
  flush();
  return specs;
}

std::string to_msg_text(const MsgSpec& spec) {
  std::ostringstream os;
  for (const auto& c : spec.constants) {
    os << prim_name(c.type) << ' ' << c.name << '=';
    if (c.type == Prim::String) {
      os << '"';
      for (const char ch : c.value) {
        if (ch == '"' || ch == '\\') os << '\\';
        os << ch;
      }
      os << '"';
    } else {
      os << c.value;
    }
    os << '\n';
  }
  for (const auto& f : spec.fields) {
    os << f.type.str() << ' ' << f.name;
    if (!f.default_value.empty()) os << ' ' << f.default_value;
    os << '\n';
  }
  return os.str();
}

bool SpecRegistry::add(MsgSpec spec) {
  const std::scoped_lock lock(mutex_);
  auto name = spec.full_name();
  negative_cache_.erase(name);
  return specs_.try_emplace(std::move(name), std::make_unique<MsgSpec>(std::move(spec))).second;
}

void SpecRegistry::add_loader(Loader loader) {
  const std::scoped_lock lock(mutex_);
  loaders_.push_back(std::move(loader));
  negative_cache_.clear();
}

const MsgSpec* SpecRegistry::find(std::string_view full_name) const {
  const auto name = normalize_type_name(full_name);
  const std::scoped_lock lock(mutex_);
  if (auto it = specs_.find(name); it != specs_.end()) return it->second.get();
  if (negative_cache_.contains(name)) return nullptr;

  const auto [pkg, type] = split_package(name);
  for (const auto& loader : loaders_) {
    if (auto text = loader(pkg, type)) {
      auto spec = std::make_unique<MsgSpec>(parse_msg(name, *text, dialect_));
      return specs_.emplace(name, std::move(spec)).first->second.get();
    }
  }
  negative_cache_.emplace(name, true);
  return nullptr;
}

const MsgSpec& SpecRegistry::get(std::string_view full_name) const {
  if (const auto* s = find(full_name)) return *s;
  throw TypeError("unknown message type '" + std::string(full_name) + "'");
}

std::vector<std::string> SpecRegistry::names() const {
  const std::scoped_lock lock(mutex_);
  std::vector<std::string> out;
  out.reserve(specs_.size());
  for (const auto& [k, v] : specs_) out.push_back(k);
  return out;
}

SpecRegistry::Loader directory_loader(std::vector<std::filesystem::path> roots) {
  return [roots = std::move(roots)](std::string_view pkg, std::string_view type) -> std::optional<std::string> {
    for (const auto& root : roots) {
      const auto path = root / pkg / "msg" / (std::string(type) + ".msg");
      const std::ifstream in(path);
      if (!in) continue;
      std::ostringstream ss;
      ss << in.rdbuf();
      return ss.str();
    }
    return std::nullopt;
  };
}

void add_builtin_interfaces(SpecRegistry& registry) {
  registry.add(parse_msg("builtin_interfaces/Time", "int32 sec\nuint32 nanosec\n", Dialect::Ros2));
  registry.add(parse_msg("builtin_interfaces/Duration", "int32 sec\nuint32 nanosec\n", Dialect::Ros2));
}

std::string encode_ros2msg_bundle(const SpecRegistry& registry, std::string_view type) {
  std::vector<const MsgSpec*> order;
  std::set<std::string, std::less<>> seen;
  // Depth-first, recording each dependency at its first use (same order as rosbag2).
  std::function<void(std::string_view)> visit = [&](std::string_view name) {
    const auto& spec = registry.get(name);
    if (!seen.insert(spec.full_name()).second) return;
    order.push_back(&spec);
    for (const auto& f : spec.fields) {
      if (!f.type.is_primitive()) visit(f.type.complex);
    }
  };
  visit(type);

  std::string out;
  for (std::size_t i = 0; i < order.size(); ++i) {
    const auto* spec = order[i];
    if (i > 0) {
      out += "\n================================================================================\nMSG: ";
      out += spec->package + "/msg/" + spec->name + "\n";
    }
    out += spec->source_text.empty() ? to_msg_text(*spec) : spec->source_text;
  }
  return out;
}

}  // namespace bagbridge
