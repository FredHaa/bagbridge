#include "bagbridge/core/translator.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cstdint>
#include <optional>
#include <set>
#include <stdexcept>
#include <variant>

#include "bagbridge/core/byte_io.hpp"
#include "bagbridge/core/error.hpp"

namespace bagbridge {

namespace detail {

/// How to skip over a ROS1-serialized value without interpreting it.
struct SrcField {
  TypeRef type;
  std::optional<std::size_t> elem_fixed;  ///< Wire size of one element if constant.
  const SrcLayout* sub = nullptr;         ///< Variable-size message element.
};

struct SrcLayout {
  std::vector<SrcField> fields;
  bool is_fixed = false;
  std::size_t fixed_size = 0;
};

using Literal = std::variant<std::monostate, bool, std::int64_t, std::uint64_t, double, std::string>;

struct ValuePlan {
  enum class Kind : std::uint8_t { Numeric, String, Struct, TimeStruct };
  Kind kind = Kind::Numeric;
  Prim src{};
  Prim dst{};
  const StructPlan* sub = nullptr;
};

struct FieldPlan {
  std::string name;
  int src_index = -1;  ///< -1: field has no source and is written from defaults.
  TypeRef src_type;
  TypeRef dst_type;
  ValuePlan value;
  bool memcpy_elements = false;           ///< Primitive array with identical element type.
  std::vector<Literal> defaults;          ///< Parsed ROS2 default value(s).
  const StructPlan* default_struct = nullptr;
};

struct StructPlan {
  std::string src_type;
  std::string dst_type;
  const SrcLayout* src = nullptr;  ///< nullptr for default-only plans.
  std::vector<FieldPlan> fields;
  std::vector<std::string> notes;
};

}  // namespace detail

namespace {

using detail::FieldPlan;
using detail::Literal;
using detail::SrcField;
using detail::SrcLayout;
using detail::StructPlan;
using detail::ValuePlan;
using Array = TypeRef::Array;

constexpr std::int64_t kNsPerSec = 1'000'000'000;

// ---------------------------------------------------------------------------------------------
// Execution
// ---------------------------------------------------------------------------------------------

void skip_struct(const SrcLayout& layout, ByteReader& r);

void skip_field(const SrcField& f, ByteReader& r) {
  std::size_t count = 1;
  if (f.type.array == Array::Fixed) count = f.type.array_size;
  else if (f.type.array == Array::Unbounded) count = r.read<std::uint32_t>();

  if (f.elem_fixed) {
    r.skip(count * *f.elem_fixed);
    return;
  }
  for (std::size_t i = 0; i < count; ++i) {
    if (f.sub != nullptr) skip_struct(*f.sub, r);
    else (void)r.read_ros1_string();
  }
}

void skip_struct(const SrcLayout& layout, ByteReader& r) {
  if (layout.is_fixed) {
    r.skip(layout.fixed_size);
    return;
  }
  for (const auto& f : layout.fields) skip_field(f, r);
}

template <typename T>
T read_as(Prim src, ByteReader& r) {
  switch (src) {
    case Prim::Bool: return static_cast<T>(r.read<std::uint8_t>() != 0);
    case Prim::Int8: return static_cast<T>(r.read<std::int8_t>());
    case Prim::UInt8: return static_cast<T>(r.read<std::uint8_t>());
    case Prim::Int16: return static_cast<T>(r.read<std::int16_t>());
    case Prim::UInt16: return static_cast<T>(r.read<std::uint16_t>());
    case Prim::Int32: return static_cast<T>(r.read<std::int32_t>());
    case Prim::UInt32: return static_cast<T>(r.read<std::uint32_t>());
    case Prim::Int64: return static_cast<T>(r.read<std::int64_t>());
    case Prim::UInt64: return static_cast<T>(r.read<std::uint64_t>());
    case Prim::Float32: return static_cast<T>(r.read<float>());
    case Prim::Float64: return static_cast<T>(r.read<double>());
    default: throw std::logic_error("read_as: not a numeric primitive");
  }
}

void convert_numeric(Prim src, Prim dst, ByteReader& r, CdrWriter& w) {
  switch (dst) {
    case Prim::Bool: w.write<std::uint8_t>(read_as<bool>(src, r) ? 1 : 0); break;
    case Prim::Int8: w.write(read_as<std::int8_t>(src, r)); break;
    case Prim::UInt8: w.write(read_as<std::uint8_t>(src, r)); break;
    case Prim::Int16: w.write(read_as<std::int16_t>(src, r)); break;
    case Prim::UInt16: w.write(read_as<std::uint16_t>(src, r)); break;
    case Prim::Int32: w.write(read_as<std::int32_t>(src, r)); break;
    case Prim::UInt32: w.write(read_as<std::uint32_t>(src, r)); break;
    case Prim::Int64: w.write(read_as<std::int64_t>(src, r)); break;
    case Prim::UInt64: w.write(read_as<std::uint64_t>(src, r)); break;
    case Prim::Float32: w.write(read_as<float>(src, r)); break;
    case Prim::Float64: w.write(read_as<double>(src, r)); break;
    default: throw std::logic_error("convert_numeric: not a numeric primitive");
  }
}

template <typename T>
T literal_as(const Literal& lit) {
  return std::visit(
      [](const auto& v) -> T {
        using V = std::decay_t<decltype(v)>;
        if constexpr (std::is_same_v<V, std::monostate> || std::is_same_v<V, std::string>) return T{};
        else return static_cast<T>(v);
      },
      lit);
}

void write_literal(Prim dst, const Literal& lit, CdrWriter& w) {
  switch (dst) {
    case Prim::Bool: w.write<std::uint8_t>(literal_as<bool>(lit) ? 1 : 0); break;
    case Prim::Int8: w.write(literal_as<std::int8_t>(lit)); break;
    case Prim::UInt8: w.write(literal_as<std::uint8_t>(lit)); break;
    case Prim::Int16: w.write(literal_as<std::int16_t>(lit)); break;
    case Prim::UInt16: w.write(literal_as<std::uint16_t>(lit)); break;
    case Prim::Int32: w.write(literal_as<std::int32_t>(lit)); break;
    case Prim::UInt32: w.write(literal_as<std::uint32_t>(lit)); break;
    case Prim::Int64: w.write(literal_as<std::int64_t>(lit)); break;
    case Prim::UInt64: w.write(literal_as<std::uint64_t>(lit)); break;
    case Prim::Float32: w.write(literal_as<float>(lit)); break;
    case Prim::Float64: w.write(literal_as<double>(lit)); break;
    case Prim::String: w.write_string(std::holds_alternative<std::string>(lit) ? std::get<std::string>(lit) : ""); break;
    default: throw std::logic_error("write_literal: unsupported primitive");
  }
}

void run_struct(const StructPlan& plan, ByteReader* r, CdrWriter& w);

void write_default_element(const FieldPlan& f, const Literal& lit, CdrWriter& w) {
  if (const auto p = f.dst_type.prim) write_literal(*p, lit, w);
  else run_struct(*f.default_struct, nullptr, w);
}

void write_default(const FieldPlan& f, CdrWriter& w) {
  static const Literal kZero{};
  const auto at = [&](std::size_t i) -> const Literal& { return i < f.defaults.size() ? f.defaults[i] : kZero; };
  switch (f.dst_type.array) {
    case Array::None: write_default_element(f, at(0), w); break;
    case Array::Fixed:
      for (std::size_t i = 0; i < f.dst_type.array_size; ++i) write_default_element(f, at(i), w);
      break;
    case Array::Unbounded:
    case Array::Bounded:
      w.write(static_cast<std::uint32_t>(f.defaults.size()));
      for (const auto& lit : f.defaults) write_default_element(f, lit, w);
      break;
  }
}

void run_value(const ValuePlan& v, ByteReader& r, CdrWriter& w) {
  switch (v.kind) {
    case ValuePlan::Kind::Numeric:
      if (v.src == v.dst) {
        const auto n = prim_size(v.dst);
        w.align(n);
        w.write_bytes(r.take(n));
      } else {
        convert_numeric(v.src, v.dst, r, w);
      }
      break;
    case ValuePlan::Kind::String: w.write_string(r.read_ros1_string()); break;
    case ValuePlan::Kind::Struct: run_struct(*v.sub, &r, w); break;
    case ValuePlan::Kind::TimeStruct: {
      // ROS1 time is (uint32, uint32); duration is (int32, int32) and may have negative or
      // out-of-range nanoseconds. ROS2 wants (int32 sec, uint32 nanosec in [0, 1e9)).
      std::int64_t total = 0;
      if (v.src == Prim::Time) {
        const auto s = r.read<std::uint32_t>();
        total = static_cast<std::int64_t>(s) * kNsPerSec + r.read<std::uint32_t>();
      } else {
        const auto s = r.read<std::int32_t>();
        total = static_cast<std::int64_t>(s) * kNsPerSec + r.read<std::int32_t>();
      }
      std::int64_t sec = total / kNsPerSec;
      std::int64_t nsec = total % kNsPerSec;
      if (nsec < 0) {
        nsec += kNsPerSec;
        --sec;
      }
      w.write(static_cast<std::int32_t>(sec));
      w.write(static_cast<std::uint32_t>(nsec));
      break;
    }
  }
}

void run_field(const FieldPlan& f, ByteReader& r, CdrWriter& w) {
  if (!f.dst_type.is_array()) {
    run_value(f.value, r, w);
    return;
  }
  const std::uint32_t count =
      f.src_type.array == Array::Fixed ? f.src_type.array_size : r.read<std::uint32_t>();
  switch (f.dst_type.array) {
    case Array::Fixed:
      if (count != f.dst_type.array_size) {
        throw FormatError("field '" + f.name + "' has " + std::to_string(count) + " elements, ROS2 type requires " +
                          std::to_string(f.dst_type.array_size));
      }
      break;
    case Array::Bounded:
      if (count > f.dst_type.array_size) {
        throw FormatError("field '" + f.name + "' has " + std::to_string(count) + " elements, ROS2 bound is " +
                          std::to_string(f.dst_type.array_size));
      }
      [[fallthrough]];
    case Array::Unbounded: w.write(count); break;
    case Array::None: break;
  }
  if (f.memcpy_elements) {
    // Fast path for blobs (images, point clouds): both formats are little-endian and packed,
    // so the payload is copied after aligning to the element size. Like Fast-CDR, no
    // alignment is emitted for empty sequences.
    if (count > 0) {
      const auto n = prim_size(f.value.dst);
      w.align(n);
      w.write_bytes(r.take(static_cast<std::size_t>(count) * n));
    }
    return;
  }
  for (std::uint32_t i = 0; i < count; ++i) run_value(f.value, r, w);
}

void run_struct(const StructPlan& plan, ByteReader* r, CdrWriter& w) {
  std::size_t cursor = 0;
  for (const auto& f : plan.fields) {
    if (f.src_index < 0) {
      write_default(f, w);
      continue;
    }
    if (r == nullptr) throw std::logic_error("run_struct: source field without input");
    const auto idx = static_cast<std::size_t>(f.src_index);
    while (cursor < idx) skip_field(plan.src->fields[cursor++], *r);
    run_field(f, *r, w);
    ++cursor;
  }
  if (r != nullptr && plan.src != nullptr) {
    while (cursor < plan.src->fields.size()) skip_field(plan.src->fields[cursor++], *r);
  }
}

// ---------------------------------------------------------------------------------------------
// Compilation helpers
// ---------------------------------------------------------------------------------------------

bool iequals(std::string_view a, std::string_view b) {
  return std::ranges::equal(a, b, [](char x, char y) {
    return std::tolower(static_cast<unsigned char>(x)) == std::tolower(static_cast<unsigned char>(y));
  });
}

int match_field(const MsgSpec& src, std::string_view dst_name) {
  const auto find = [&](auto pred) -> int {
    for (std::size_t i = 0; i < src.fields.size(); ++i) {
      if (pred(src.fields[i].name)) return static_cast<int>(i);
    }
    return -1;
  };
  if (const int i = find([&](const std::string& n) { return n == dst_name; }); i >= 0) return i;
  if (const int i = find([&](const std::string& n) { return to_snake_case(n) == dst_name; }); i >= 0) return i;
  return find([&](const std::string& n) { return iequals(n, dst_name); });
}

Literal parse_literal(Prim p, std::string_view text) {
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.front()))) text.remove_prefix(1);
  while (!text.empty() && std::isspace(static_cast<unsigned char>(text.back()))) text.remove_suffix(1);
  if (text.empty()) return {};
  if (p == Prim::String) {
    if (text.size() >= 2 && (text.front() == '"' || text.front() == '\'')) text = text.substr(1, text.size() - 2);
    return std::string(text);
  }
  if (p == Prim::Bool) return text == "true" || text == "True" || text == "1";
  const auto* end = text.data() + text.size();
  if (p == Prim::Float32 || p == Prim::Float64) {
    double d = 0;
    if (std::from_chars(text.data(), end, d).ec == std::errc{}) return d;
  } else if (p == Prim::UInt64) {
    std::uint64_t u = 0;
    if (std::from_chars(text.data(), end, u).ec == std::errc{}) return u;
  } else {
    std::int64_t i = 0;
    if (std::from_chars(text.data(), end, i).ec == std::errc{}) return i;
  }
  throw FormatError("cannot parse default value '" + std::string(text) + "' as " + std::string(prim_name(p)));
}

std::vector<Literal> parse_defaults(const Field& f) {
  if (f.default_value.empty() || !f.type.prim) return {};
  const auto p = *f.type.prim;
  if (!f.type.is_array()) return {parse_literal(p, f.default_value)};

  std::string_view s = f.default_value;
  if (s.size() < 2 || s.front() != '[' || s.back() != ']') {
    throw FormatError("array default must be [..]: " + f.default_value);
  }
  s = s.substr(1, s.size() - 2);
  std::vector<Literal> out;
  std::size_t start = 0;
  char quote = 0;
  for (std::size_t i = 0; i <= s.size(); ++i) {
    const char c = i < s.size() ? s[i] : ',';
    if (quote != 0) {
      if (c == quote) quote = 0;
    } else if (c == '"' || c == '\'') {
      quote = c;
    } else if (c == ',') {
      const auto item = s.substr(start, i - start);
      if (item.find_first_not_of(" \t") != std::string_view::npos) out.push_back(parse_literal(p, item));
      start = i + 1;
    }
  }
  return out;
}

bool is_narrowing(Prim src, Prim dst) {
  const auto is_float = [](Prim p) { return p == Prim::Float32 || p == Prim::Float64; };
  if (is_float(src) && !is_float(dst)) return true;
  return prim_size(dst) < prim_size(src);
}

void collect_notes(const StructPlan& plan, std::set<const StructPlan*>& seen, std::vector<std::string>& out) {
  if (!seen.insert(&plan).second) return;
  out.insert(out.end(), plan.notes.begin(), plan.notes.end());
  for (const auto& f : plan.fields) {
    if (f.value.sub != nullptr) collect_notes(*f.value.sub, seen, out);
  }
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// MessagePlan / Translator
// ---------------------------------------------------------------------------------------------

void MessagePlan::translate(std::span<const std::byte> ros1, std::vector<std::byte>& out) const {
  out.reserve(ros1.size() + 64);
  CdrWriter w(out);
  ByteReader r(ros1);
  run_struct(*root_, &r, w);
  if (!r.done()) {
    throw FormatError(std::to_string(r.remaining()) + " trailing bytes after " + root_->src_type +
                      " message; the definition does not match the data");
  }
}

const std::string& MessagePlan::ros1_type() const { return root_->src_type; }
const std::string& MessagePlan::ros2_type() const { return root_->dst_type; }

Translator::Translator(const SpecRegistry& ros1, const SpecRegistry& ros2, TypeMapping mapping)
    : Translator(ros1, ros2, std::move(mapping), Options{}) {}

Translator::Translator(const SpecRegistry& ros1, const SpecRegistry& ros2, TypeMapping mapping, Options options)
    : ros1_(ros1), ros2_(ros2), mapping_(std::move(mapping)), options_(options) {}

Translator::~Translator() = default;

MessagePlan Translator::plan(std::string_view ros1_type) {
  return plan(ros1_type, mapping_.ros2_type(ros1_type));
}

MessagePlan Translator::plan(std::string_view ros1_type, std::string_view ros2_type) {
  const auto src = normalize_type_name(ros1_type);
  const auto dst = normalize_type_name(ros2_type);
  const auto key = std::make_pair(src, dst);

  std::vector<std::string> unused;
  const auto& root = compile(src, dst, unused);

  auto& notes = notes_[key];
  if (!notes) {
    std::set<const StructPlan*> seen;
    std::vector<std::string> all;
    collect_notes(root, seen, all);
    notes = std::make_shared<const std::vector<std::string>>(std::move(all));
  }
  return {&root, notes};
}

const SrcLayout& Translator::layout(const std::string& src_type) {
  if (auto it = layouts_.find(src_type); it != layouts_.end()) return *it->second;

  const auto& spec = ros1_.get(src_type);
  auto l = std::make_unique<SrcLayout>();
  bool fixed = true;
  std::size_t total = 0;
  for (const auto& f : spec.fields) {
    SrcField sf;
    sf.type = f.type;
    if (const auto prim = f.type.prim) {
      if (const auto n = prim_size(*prim); n > 0) sf.elem_fixed = n;
    } else {
      const auto& sub = layout(f.type.complex);
      if (sub.is_fixed) sf.elem_fixed = sub.fixed_size;
      else sf.sub = &sub;
    }
    if (sf.elem_fixed && f.type.array != Array::Unbounded) {
      total += *sf.elem_fixed * (f.type.array == Array::Fixed ? f.type.array_size : 1U);
    } else {
      fixed = false;
    }
    l->fields.push_back(std::move(sf));
  }
  l->is_fixed = fixed;
  l->fixed_size = fixed ? total : 0;
  return *layouts_.emplace(src_type, std::move(l)).first->second;
}

const StructPlan& Translator::compile(const std::string& src_type, const std::string& dst_type,
                                      std::vector<std::string>& notes) {
  if (auto it = plans_.find({src_type, dst_type}); it != plans_.end()) return *it->second;

  const MsgSpec& dst = ros2_.get(dst_type);
  const MsgSpec* src = src_type.empty() ? nullptr : &ros1_.get(src_type);

  auto plan = std::make_unique<StructPlan>();
  plan->src_type = src_type;
  plan->dst_type = dst_type;
  if (src != nullptr) plan->src = &layout(src_type);

  std::vector<bool> used(src != nullptr ? src->fields.size() : 0, false);
  int last_index = -1;

  const auto use_default = [&](FieldPlan& fp, const Field& df) {
    fp.src_index = -1;
    fp.value = {};
    fp.memcpy_elements = false;
    fp.defaults = parse_defaults(df);
    if (!df.type.is_primitive()) fp.default_struct = &compile("", df.type.complex, notes);
  };

  for (const auto& df : dst.fields) {
    FieldPlan fp;
    fp.name = df.name;
    fp.dst_type = df.type;
    const int idx = src != nullptr ? match_field(*src, df.name) : -1;

    if (idx < 0) {
      if (src != nullptr) {
        plan->notes.push_back(dst_type + "." + df.name + ": no matching field in ROS1 " + src_type +
                              ", filled with default");
      }
      use_default(fp, df);
      plan->fields.push_back(std::move(fp));
      continue;
    }

    const Field& sf = src->fields[static_cast<std::size_t>(idx)];
    const auto where = src_type + "." + sf.name + " -> " + dst_type + "." + df.name;
    fp.src_index = idx;
    fp.src_type = sf.type;

    // Returns an empty string if the field can be converted, otherwise the reason it cannot.
    const auto check = [&]() -> std::string {
      if (idx <= last_index) return "fields are reordered";
      if (sf.type.is_array() != df.type.is_array()) return "array vs. scalar mismatch";
      if (sf.type.array == Array::Fixed && df.type.array == Array::Fixed && sf.type.array_size != df.type.array_size) {
        return "fixed array lengths differ";
      }
      auto& v = fp.value;
      const auto sp = sf.type.prim;
      const auto dp = df.type.prim;
      if (sp && dp && *sp == Prim::String && *dp == Prim::String) {
        v.kind = ValuePlan::Kind::String;
      } else if (sp && dp && is_numeric(*sp) && is_numeric(*dp)) {
        v.kind = ValuePlan::Kind::Numeric;
        v.src = *sp;
        v.dst = *dp;
        if (is_narrowing(*sp, *dp)) {
          plan->notes.push_back(where + ": narrowing " + std::string(prim_name(*sp)) + " to " +
                                std::string(prim_name(*dp)));
        }
        fp.memcpy_elements = df.type.is_array() && *sp == *dp;
      } else if (sp && (*sp == Prim::Time || *sp == Prim::Duration) && !dp) {
        const std::string expected = *sp == Prim::Time ? "builtin_interfaces/Time" : "builtin_interfaces/Duration";
        if (df.type.complex != expected) return "ROS1 " + std::string(prim_name(*sp)) + " needs " + expected;
        v.kind = ValuePlan::Kind::TimeStruct;
        v.src = *sp;
      } else if (!sp && !dp) {
        if (mapping_.ros2_type(sf.type.complex) != df.type.complex) {
          return "message type changed from " + sf.type.complex + " to " + df.type.complex;
        }
        v.kind = ValuePlan::Kind::Struct;
        v.sub = &compile(sf.type.complex, df.type.complex, notes);
      } else {
        return "incompatible types " + sf.type.str() + " and " + df.type.str();
      }
      return {};
    };

    if (const auto problem = check(); !problem.empty()) {
      if (options_.strict) throw TypeError(where + ": " + problem);
      plan->notes.push_back(where + ": " + problem + "; ROS1 value dropped, ROS2 field filled with default");
      use_default(fp, df);
    } else {
      last_index = idx;
      used[static_cast<std::size_t>(idx)] = true;
    }
    plan->fields.push_back(std::move(fp));
  }

  for (std::size_t i = 0; i < used.size(); ++i) {
    // Every ROS1 header carries `seq`, which ROS2 removed by design; noting it on every topic
    // would drown out the notes that matter.
    if (src_type == "std_msgs/Header" && src->fields[i].name == "seq") continue;
    const bool reported = std::ranges::any_of(plan->fields, [&](const FieldPlan& f) {
      return f.src_index < 0 && match_field(*src, f.name) == static_cast<int>(i);
    });
    if (!used[i] && !reported) {
      plan->notes.push_back(src_type + "." + src->fields[i].name + ": not present in ROS2 " + dst_type + ", dropped");
    }
  }
  notes.insert(notes.end(), plan->notes.begin(), plan->notes.end());
  return *plans_.emplace(std::make_pair(src_type, dst_type), std::move(plan)).first->second;
}

}  // namespace bagbridge
