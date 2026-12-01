#include "bagbridge/core/type_mapping.hpp"

#include "bagbridge/core/error.hpp"

#include <algorithm>
#include <cctype>
#include <stdexcept>
#include <utility>

namespace bagbridge {

TypeMapping TypeMapping::defaults() {
  TypeMapping m;
  m.add_rename("tf/tfMessage", "tf2_msgs/TFMessage");
  return m;
}

void TypeMapping::add_rename(const std::string& ros1, const std::string& ros2) {
  renames_.insert_or_assign(normalize_type_name(ros1), normalize_type_name(ros2));
}

std::string TypeMapping::ros2_type(std::string_view ros1_type) const {
  auto n = normalize_type_name(ros1_type);
  if (auto it = renames_.find(n); it != renames_.end()) return it->second;
  return n;
}

std::string to_ros2_interface_name(std::string_view type) {
  auto n = normalize_type_name(type);
  const auto slash = n.find('/');
  if (slash == std::string::npos) return n;
  return n.substr(0, slash) + "/msg/" + n.substr(slash + 1);
}

std::string to_snake_case(std::string_view name) {
  std::string out;
  out.reserve(name.size() + 4);
  const auto up = [](char c) { return std::isupper(static_cast<unsigned char>(c)) != 0; };
  const auto lo = [](char c) { return std::islower(static_cast<unsigned char>(c)) != 0; };
  const auto digit = [](char c) { return std::isdigit(static_cast<unsigned char>(c)) != 0; };
  for (std::size_t i = 0; i < name.size(); ++i) {
    const char c = name[i];
    if (up(c)) {
      // Word boundary: "aB" or the last capital of an acronym followed by lower case ("HTTPStatus").
      const bool prev_lower = i > 0 && (lo(name[i - 1]) || digit(name[i - 1]));
      const bool acronym_end = i > 0 && up(name[i - 1]) && i + 1 < name.size() && lo(name[i + 1]);
      if ((prev_lower || acronym_end) && !out.empty() && out.back() != '_') out.push_back('_');
      out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
    } else if (c == '_') {
      if (!out.empty() && out.back() != '_') out.push_back('_');  // ROS2 forbids "__".
    } else {
      out.push_back(c);
    }
  }
  while (!out.empty() && out.back() == '_') out.pop_back();  // ...and trailing underscores.
  return out;
}

MsgSpec derive_ros2_spec(const MsgSpec& ros1, const TypeMapping& mapping) {
  MsgSpec out;
  const auto renamed = mapping.ros2_type(ros1.full_name());
  const auto slash = renamed.find('/');
  out.package = renamed.substr(0, slash);
  out.name = renamed.substr(slash + 1);

  for (const auto& c : ros1.constants) {
    Constant rc = c;
    for (auto& ch : rc.name) ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    if (std::ranges::any_of(out.constants, [&](const Constant& d) { return d.name == rc.name; })) {
      throw TypeError("cannot derive a ROS2 definition of " + ros1.full_name() + ": two constants become '" + rc.name + "'");
    }
    out.constants.push_back(std::move(rc));
  }
  for (const auto& f : ros1.fields) {
    // ROS2 dropped the sequence number from the standard header.
    if (ros1.full_name() == "std_msgs/Header" && f.name == "seq") continue;
    Field rf;
    rf.name = to_snake_case(f.name);
    rf.type = f.type;
    if (f.type.prim == Prim::Time || f.type.prim == Prim::Duration) {
      rf.type.complex = f.type.prim == Prim::Time ? "builtin_interfaces/Time" : "builtin_interfaces/Duration";
      rf.type.prim.reset();
    } else if (!f.type.is_primitive()) {
      rf.type.complex = mapping.ros2_type(f.type.complex);
    }
    // ROS2 field names are case-sensitive snake_case, so "fooBar" and "foo_bar" collide.
    if (std::ranges::any_of(out.fields, [&](const Field& g) { return g.name == rf.name; })) {
      throw TypeError("cannot derive a ROS2 definition of " + ros1.full_name() + ": two fields become '" + rf.name + "'");
    }
    out.fields.push_back(std::move(rf));
  }
  out.source_text = to_msg_text(out);
  return out;
}

MsgSpec merge_versions(std::span<const MsgSpec> versions, std::vector<std::string>* notes) {
  if (versions.empty()) throw std::invalid_argument("merge_versions: no versions given");
  MsgSpec merged = versions.front();
  const auto note = [&](const std::string& s) {
    if (notes == nullptr) return;
    auto line = merged.full_name() + ": " + s;
    if (std::ranges::find(*notes, line) == notes->end()) notes->push_back(std::move(line));
  };

  for (const auto& version : versions.subspan(1)) {
    std::ptrdiff_t insert_after = -1;
    for (const auto& f : version.fields) {
      const auto it = std::ranges::find(merged.fields, f.name, &Field::name);
      if (it != merged.fields.end()) {
        if (it->type.str() != f.type.str()) {
          note("field '" + f.name + "' is " + f.type.str() + " in another version, keeping " + it->type.str());
        }
        insert_after = std::distance(merged.fields.begin(), it);
        continue;
      }
      merged.fields.insert(merged.fields.begin() + insert_after + 1, f);
      ++insert_after;
      note("added field '" + f.type.str() + " " + f.name + "' from another version");
    }
    for (const auto& c : version.constants) {
      if (std::ranges::find(merged.constants, c.name, &Constant::name) == merged.constants.end()) {
        merged.constants.push_back(c);
        note("added constant '" + c.name + "' from another version");
      }
    }
  }
  if (versions.size() > 1) merged.source_text.clear();  // No longer matches any original text.
  return merged;
}

}  // namespace bagbridge
