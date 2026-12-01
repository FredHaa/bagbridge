#pragma once

// A small declarative command-line parser (no dependency beyond the standard library).

#include <algorithm>
#include <format>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace bagbridge::cli {

class UsageError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

struct Option {
  std::string name;       ///< Long name without dashes.
  char short_name = 0;    ///< 0: none.
  std::string value;      ///< Value placeholder for help; empty for flags.
  std::string help;
  bool repeatable = false;
};

class ArgParser {
public:
  ArgParser(std::string usage, std::string description, std::vector<Option> options)
      : usage_(std::move(usage)), description_(std::move(description)), options_(std::move(options)) {
    options_.push_back({"help", 'h', "", "Show this help"});
  }

  void parse(std::span<char*> args) {
    for (std::size_t i = 0; i < args.size(); ++i) {
      std::string_view a = args[i];
      if (a == "--") {
        for (++i; i < args.size(); ++i) positional_.emplace_back(args[i]);
        break;
      }
      if (!a.starts_with('-') || a == "-") {
        positional_.emplace_back(a);
        continue;
      }
      std::optional<std::string> inline_value;
      const Option* opt = nullptr;
      if (a.starts_with("--")) {
        auto name = a.substr(2);
        if (const auto eq = name.find('='); eq != std::string_view::npos) {
          inline_value = std::string(name.substr(eq + 1));
          name = name.substr(0, eq);
        }
        opt = find([&](const Option& o) { return o.name == name; });
      } else if (a.size() == 2) {
        opt = find([&](const Option& o) { return o.short_name == a[1]; });
      }
      if (opt == nullptr) throw UsageError(std::format("unknown option '{}'", a));

      auto& values = values_[opt->name];
      if (!values.empty() && !opt->repeatable) throw UsageError(std::format("option '--{}' given twice", opt->name));
      if (opt->value.empty()) {
        if (inline_value) throw UsageError(std::format("option '--{}' takes no value", opt->name));
        values.emplace_back();
      } else if (inline_value) {
        values.push_back(*inline_value);
      } else if (i + 1 < args.size()) {
        values.emplace_back(args[++i]);
      } else {
        throw UsageError(std::format("option '--{}' needs a value", opt->name));
      }
    }
  }

  [[nodiscard]] bool help_requested() const { return has("help"); }
  [[nodiscard]] bool has(const std::string& name) const { return values_.contains(name); }
  [[nodiscard]] std::optional<std::string> get(const std::string& name) const {
    const auto it = values_.find(name);
    if (it == values_.end()) return std::nullopt;
    return it->second.front();
  }
  [[nodiscard]] std::vector<std::string> all(const std::string& name) const {
    const auto it = values_.find(name);
    return it == values_.end() ? std::vector<std::string>{} : it->second;
  }
  [[nodiscard]] std::optional<double> get_double(const std::string& name) const {
    const auto v = get(name);
    if (!v) return std::nullopt;
    try {
      return std::stod(*v);
    } catch (const std::exception&) {
      throw UsageError(std::format("option '--{}' expects a number, got '{}'", name, *v));
    }
  }
  [[nodiscard]] const std::vector<std::string>& positional() const { return positional_; }

  [[nodiscard]] std::string help() const {
    std::string out = std::format("usage: {}\n\n{}\n\noptions:\n", usage_, description_);
    for (const auto& o : options_) {
      std::string flags = o.short_name != 0 ? std::format("-{}, --{}", o.short_name, o.name) : std::format("    --{}", o.name);
      if (!o.value.empty()) flags += " " + o.value;
      out += std::format("  {:<30} {}{}\n", flags, o.help, o.repeatable ? " (repeatable)" : "");
    }
    return out;
  }

private:
  template <typename Pred>
  const Option* find(Pred pred) const {
    const auto it = std::ranges::find_if(options_, pred);
    return it == options_.end() ? nullptr : &*it;
  }

  std::string usage_;
  std::string description_;
  std::vector<Option> options_;
  std::map<std::string, std::vector<std::string>> values_;
  std::vector<std::string> positional_;
};

}  // namespace bagbridge::cli
