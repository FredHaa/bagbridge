#include "bagbridge/bag_session.hpp"

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_path.hpp>

#include <algorithm>

#include <fstream>
#include <set>
#include <sstream>

#include "bagbridge/core/error.hpp"
#include "bagbridge/core/type_mapping.hpp"

namespace bagbridge {

SpecRegistry::Loader ament_loader() {
  return [](std::string_view pkg, std::string_view type) -> std::optional<std::string> {
    std::filesystem::path share;
    try {
      share = ament_index_cpp::get_package_share_path(std::string(pkg));
    } catch (const ament_index_cpp::PackageNotFoundError&) {
      return std::nullopt;
    }
    std::ifstream in(share / "msg" / (std::string(type) + ".msg"));
    if (!in) return std::nullopt;
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
  };
}

bool TopicFilter::matches(const std::string& topic) const {
  const auto hit = [&](const std::regex& re) { return std::regex_match(topic, re); };
  if (!include.empty() && std::ranges::none_of(include, hit)) return false;
  return std::ranges::none_of(exclude, hit);
}

BagSession::BagSession(const std::filesystem::path& bag, SessionOptions options)
    : options_(std::move(options)), bag_(std::make_unique<Ros1Bag>(bag)) {
  if (!options_.msg_dirs.empty()) ros2_.add_loader(directory_loader(options_.msg_dirs));
  if (options_.use_installed_interfaces) ros2_.add_loader(ament_loader());
  else add_builtin_interfaces(ros2_);
  translator_ = std::make_unique<Translator>(ros1_, ros2_, TypeMapping::defaults(),
                                             Translator::Options{.strict = options_.strict});

  // Group connections by topic; one topic may have been recorded from several publishers.
  std::map<std::string, TopicPlan> by_topic;
  std::map<std::string, std::uint32_t> connection_for_topic;
  std::map<std::uint32_t, std::string> definition_errors;
  for (const auto& c : bag_->connections()) {
    if (!options_.filter.matches(c.topic)) continue;
    try {
      for (auto& spec : parse_ros1_bundle(c.type, c.message_definition)) ros1_.add(std::move(spec));
    } catch (const Error& e) {
      definition_errors[c.id] = e.what();
    }
    auto& t = by_topic[c.topic];
    if (t.connection_ids.empty()) {
      t.ros1_topic = c.topic;
      t.ros1_type = normalize_type_name(c.type);
      const auto rn = options_.renames.find(c.topic);
      t.ros2_topic = rn != options_.renames.end() ? rn->second : c.topic;
    } else if (normalize_type_name(c.type) != t.ros1_type) {
      t.error = "connections disagree on the type (" + t.ros1_type + " vs " + c.type + ")";
    }
    t.connection_ids.push_back(c.id);
    t.latching = t.latching || c.latching;
    t.message_count += bag_->message_count(c.id);
    if (auto e = definition_errors.find(c.id); e != definition_errors.end() && t.error.empty()) t.error = e->second;
  }

  for (auto& [name, t] : by_topic) {
    t.ros2_type = to_ros2_interface_name(translator_->mapping().ros2_type(t.ros1_type));
    if (t.error.empty()) {
      try {
        t.source = ensure_ros2_type(t.ros1_type) ? TypeSource::Derived : TypeSource::Installed;
        t.plan = translator_->plan(t.ros1_type);
      } catch (const Error& e) {
        t.error = e.what();
      }
    }
    topics_.push_back(std::move(t));
  }
  for (std::size_t i = 0; i < topics_.size(); ++i) {
    for (const auto id : topics_[i].connection_ids) topic_of_connection_.emplace(id, i);
  }
}

BagSession::~BagSession() = default;

bool BagSession::ensure_ros2_type(const std::string& ros1_type) {
  const auto& mapping = translator_->mapping();
  if (ros2_.find(mapping.ros2_type(ros1_type)) != nullptr) return false;

  // Derive the missing type and, depth first, any of its dependencies that are missing too.
  std::set<std::string> visiting;
  const std::function<void(const std::string&)> derive = [&](const std::string& name) {
    if (!visiting.insert(name).second || ros2_.find(mapping.ros2_type(name)) != nullptr) return;
    const auto& spec = ros1_.get(name);
    for (const auto& f : spec.fields) {
      if (!f.type.is_primitive()) derive(f.type.complex);
    }
    ros2_.add(derive_ros2_spec(spec, mapping));
  };
  derive(ros1_type);
  return true;
}

std::string BagSession::ros2_definition(const TopicPlan& topic) const {
  return encode_ros2msg_bundle(ros2_, topic.ros2_type);
}

std::string BagSession::ros2_definition(std::string_view ros2_type) const {
  return encode_ros2msg_bundle(ros2_, ros2_type);
}

void BagSession::read(std::optional<Time> start, std::optional<Time> end, const Callback& callback,
                      const ErrorCallback& on_error, const TopicSelector& select) const {
  ReadOptions opts;
  opts.start = start;
  opts.end = end;
  opts.connection_filter = [this, &select](const Connection& c) {
    const auto it = topic_of_connection_.find(c.id);
    if (it == topic_of_connection_.end()) return false;
    const auto& topic = topics_[it->second];
    return topic.ok() && (!select || select(topic));
  };
  std::vector<std::byte> cdr;
  bag_->read(opts, [&](const MessageView& m) {
    const auto& topic = topics_[topic_of_connection_.at(m.connection.id)];
    try {
      topic.plan->translate(m.data, cdr);
    } catch (const FormatError& e) {
      if (on_error) on_error(topic, e);
      return true;
    }
    return callback(topic, m, cdr);
  });
}

}  // namespace bagbridge
