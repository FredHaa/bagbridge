// bagbridge: command-line front end.
//
//   bagbridge info    <bag>                 topics, types, ROS2 mapping and conversion notes
//   bagbridge convert <bag> [-o out]        ROS1 bag -> rosbag2 (MCAP by default)
//   bagbridge batch   <dir|bag>... -o out   convert whole trees in parallel
//   bagbridge msggen  <dir|bag>... -o src   generate ROS2 interface packages for custom types
//   bagbridge verify  <rosbag2>...          check converted bags against the installed type support

#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <format>
#include <iostream>
#include <mutex>
#include <span>
#include <string>
#include <thread>
#include <vector>

#include "bagbridge/bag_session.hpp"
#include "bagbridge/converter.hpp"
#include "bagbridge/core/error.hpp"
#include "bagbridge/msggen.hpp"
#include "bagbridge/cli_args.hpp"

namespace fs = std::filesystem;
using bagbridge::cli::ArgParser;
using bagbridge::cli::Option;
using bagbridge::cli::UsageError;

namespace {

template <typename... Args>
void println(std::format_string<Args...> fmt, Args&&... args) {
  std::cout << std::format(fmt, std::forward<Args>(args)...) << '\n';
}

std::string human_bytes(std::uint64_t n) {
  constexpr std::array<const char*, 5> kUnits{"B", "KB", "MB", "GB", "TB"};
  auto v = static_cast<double>(n);
  std::size_t u = 0;
  while (v >= 1000.0 && u + 1 < kUnits.size()) {
    v /= 1000.0;
    ++u;
  }
  return u == 0 ? std::format("{} B", n) : std::format("{:.1f} {}", v, kUnits[u]);
}

std::string utc(bagbridge::Time t) {
  const std::chrono::sys_seconds s{std::chrono::seconds(t.sec)};
  return std::format("{:%F %T} UTC", s);
}

std::string json_escape(std::string_view s) {
  std::string out;
  for (const char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (static_cast<unsigned char>(c) < 0x20) {
      out += std::format("\\u{:04x}", static_cast<int>(c));
      continue;
    }
    out += c;
  }
  return out;
}

bool is_bag(const fs::path& p) {
  const auto name = p.filename().string();
  return name.ends_with(".bag") || name.ends_with(".bag.active");
}

std::string bag_stem(const fs::path& p) {
  auto name = p.filename().string();
  for (const std::string_view suffix : {".active", ".bag"}) {
    if (name.ends_with(suffix)) name.resize(name.size() - suffix.size());
  }
  return name;
}

/// Expands directories into the bags below them, skipping hidden directories (e.g. Syncthing's
/// .stversions, which holds old copies).
std::vector<fs::path> collect_bags(const fs::path& root) {
  if (!fs::is_directory(root)) return {root};
  std::vector<fs::path> out;
  for (auto it = fs::recursive_directory_iterator(root, fs::directory_options::skip_permission_denied);
       it != fs::recursive_directory_iterator(); ++it) {
    if (it->is_directory() && it->path().filename().string().starts_with('.')) {
      it.disable_recursion_pending();
    } else if (it->is_regular_file() && is_bag(it->path())) {
      out.push_back(it->path());
    }
  }
  std::ranges::sort(out);
  return out;
}

std::vector<Option> session_options() {
  return {
      {"include", 'i', "REGEX", "Only topics matching REGEX", true},
      {"exclude", 'x', "REGEX", "Skip topics matching REGEX", true},
      {"msg-dir", 0, "DIR", "Extra ROS2 interface tree (<DIR>/<pkg>/msg/<T>.msg)", true},
      {"strict", 0, "", "Fail on schema drift instead of dropping incompatible fields"},
  };
}

std::vector<Option> convert_options() {
  auto opts = session_options();
  opts.insert(opts.end(), {
                              {"storage", 's', "ID", "rosbag2 storage plugin: mcap (default) or sqlite3"},
                              {"preset", 0, "NAME", "Storage preset, e.g. zstd_fast or zstd_small for MCAP"},
                              {"rename", 'r', "FROM:=TO", "Rename a topic", true},
                              {"start", 0, "SEC", "Start this many seconds into the bag"},
                              {"end", 0, "SEC", "Stop this many seconds into the bag"},
                              {"transform", 't', "SPEC", "Transform messages (repeatable, see below)", true},
                              {"force", 'f', "", "Overwrite existing output"},
                          });
  return opts;
}

bagbridge::SessionOptions parse_session(const ArgParser& a) {
  bagbridge::SessionOptions so;
  try {
    for (const auto& r : a.all("include")) so.filter.add_include(r);
    for (const auto& r : a.all("exclude")) so.filter.add_exclude(r);
  } catch (const std::regex_error& e) {
    throw UsageError(std::string("invalid regular expression: ") + e.what());
  }
  for (const auto& d : a.all("msg-dir")) so.msg_dirs.emplace_back(d);
  so.strict = a.has("strict");
  return so;
}

bagbridge::ConvertOptions parse_convert(const ArgParser& a) {
  bagbridge::ConvertOptions co;
  co.session = parse_session(a);
  for (const auto& r : a.all("rename")) {
    const auto sep = r.find(":=");
    if (sep == std::string::npos) throw UsageError("--rename expects FROM:=TO, got '" + r + "'");
    co.session.renames[r.substr(0, sep)] = r.substr(sep + 2);
  }
  co.storage_id = a.get("storage").value_or("mcap");
  co.storage_preset = a.get("preset").value_or("");
  co.start = a.get_double("start");
  co.end = a.get_double("end");
  co.overwrite = a.has("force");
  for (const auto& t : a.all("transform")) {
    try {
      co.transforms.push_back(bagbridge::TransformSpec::parse(t));
    } catch (const std::invalid_argument& e) {
      throw UsageError(e.what());
    }
  }
  return co;
}

constexpr std::string_view kTransformHelp =
    "\n"
    "Transforms (--transform NAME[=ARG][@TOPIC_REGEX], applied in the order given):\n"
    "  jpeg[=QUALITY]  8-bit sensor_msgs/Image -> CompressedImage on <topic>/compressed (default 90)\n"
    "  png[=LEVEL]     lossless; 8-bit -> <topic>/compressed, 16-bit depth -> <topic>/compressedDepth\n"
    "  voxel=SIZE      PointCloud2: one point per SIZE m voxel, NaNs dropped\n"
    "  throttle=HZ     any topic: at most HZ messages per second of bag time\n"
    "Example: -t jpeg -t png -t voxel=0.02 -t 'throttle=5@/camera/.*'  (colour as JPEG, depth as PNG)\n";

const char* source_label(bagbridge::TypeSource s) {
  return s == bagbridge::TypeSource::Installed ? "installed" : "derived from bag";
}

// ---------------------------------------------------------------------------------------------

int cmd_info(std::span<char*> args) {
  auto opts = session_options();
  opts.push_back({"notes", 'n', "", "List lossy conversion steps per topic"});
  opts.push_back({"json", 0, "", "Machine-readable output"});
  ArgParser a("bagbridge info <bag> [options]", "Show a ROS1 bag's contents and how each topic maps to ROS2.", opts);
  a.parse(args);
  if (a.help_requested()) return std::cout << a.help(), 0;
  if (a.positional().size() != 1) throw UsageError("expected exactly one bag");

  const bagbridge::BagSession s(a.positional()[0], parse_session(a));
  const auto& bag = s.bag();
  const double duration = static_cast<double>(bag.end_time().to_ns() - bag.start_time().to_ns()) * 1e-9;
  std::map<std::string, std::size_t> compression;
  for (const auto& c : bag.chunks()) ++compression[bag.chunk_compression(c)];
  std::string comp;
  for (const auto& [k, v] : compression) comp += std::format("{}{} {}", comp.empty() ? "" : ", ", v, k);

  if (a.has("json")) {
    std::string topics;
    for (const auto& t : s.topics()) {
      topics += std::format(
          R"({}{{"topic":"{}","ros1_type":"{}","ros2_type":"{}","messages":{},"latching":{},"convertible":{},"notes":{}}})",
          topics.empty() ? "" : ",", json_escape(t.ros2_topic), json_escape(t.ros1_type), json_escape(t.ros2_type),
          t.message_count, t.latching, t.ok(), t.ok() ? t.plan->notes().size() : 0);
    }
    println(R"({{"path":"{}","start_ns":{},"end_ns":{},"messages":{},"topics":[{}]}})", json_escape(bag.path().string()),
            bag.start_time().to_ns(), bag.end_time().to_ns(), bag.message_count(), topics);
    return 0;
  }

  println("path:      {}", bag.path().string());
  println("size:      {}", human_bytes(bag.file_size()));
  println("start:     {}", utc(bag.start_time()));
  println("duration:  {:.1f} s", duration);
  println("messages:  {}", bag.message_count());
  println("chunks:    {}{}", bag.chunks().size(), comp.empty() ? "" : " (" + comp + ")");
  if (bag.reindexed()) println("index:     missing or damaged, rebuilt by scanning the file");
  println("topics:");
  for (const auto& t : s.topics()) {
    const double hz = duration > 0 ? static_cast<double>(t.message_count) / duration : 0.0;
    println("  {:<44} {:>7} msgs {:>7.1f} Hz{}", t.ros1_topic, t.message_count, hz, t.latching ? "  latched" : "");
    if (t.ok()) {
      println("      {} -> {} ({}){}", t.ros1_type, t.ros2_type, source_label(t.source),
              t.plan->notes().empty() ? "" : std::format(", {} note(s)", t.plan->notes().size()));
      if (a.has("notes")) {
        for (const auto& n : t.plan->notes()) println("        - {}", n);
      }
    } else {
      println("      {} -> cannot convert: {}", t.ros1_type, t.error);
    }
  }
  return 0;
}

void print_result(const bagbridge::ConvertResult& r) {
  println("wrote {} ({} messages, {} -> {}, {:.1f} s, {:.0f} MB/s)", r.output.string(), r.messages,
          human_bytes(r.bytes_in), human_bytes(r.bytes_out), r.seconds,
          static_cast<double>(r.bytes_in) / 1e6 / std::max(r.seconds, 1e-3));
  for (const auto& t : r.topics) {
    println("  {:<44} {:>7} msgs  {}{}", t.topic, t.written, t.ros2_type,
            t.source == bagbridge::TypeSource::Derived ? "  (derived)" : "");
    if (!t.transform.empty()) {
      println("      {}{}", t.transform, t.dropped > 0 ? std::format(", {} message(s) dropped", t.dropped) : "");
    }
    if (t.failed > 0) println("      {} message(s) failed, first error: {}", t.failed, t.first_error);
  }
  for (const auto& [topic, why] : r.skipped) println("  skipped {}: {}", topic, why);
}

int cmd_convert(std::span<char*> args) {
  ArgParser a("bagbridge convert <bag> [-o OUT] [options]",
              std::string("Convert a ROS1 bag to a rosbag2. OUT defaults to the bag's name without the .bag extension.\n") +
                  std::string(kTransformHelp),
              [] {
                auto o = convert_options();
                o.insert(o.begin(), {"output", 'o', "OUT", "Output rosbag2 directory"});
                return o;
              }());
  a.parse(args);
  if (a.help_requested()) return std::cout << a.help(), 0;
  if (a.positional().size() != 1) throw UsageError("expected exactly one bag (use `bagbridge batch` for several)");

  const fs::path in = a.positional()[0];
  const fs::path out = a.get("output").value_or((in.parent_path() / bag_stem(in)).string());
  const bool tty = ::isatty(STDERR_FILENO) != 0;
  const auto r = bagbridge::convert_bag(in, out, parse_convert(a), [&](double p) {
    if (tty) std::cerr << std::format("\r  converting... {:3.0f}%", p * 100) << std::flush;
  });
  if (tty) std::cerr << "\r\033[K";
  print_result(r);
  return r.failed == 0 && r.skipped.empty() ? 0 : 2;
}

int cmd_batch(std::span<char*> args) {
  auto opts = convert_options();
  opts.insert(opts.begin(), {{"output", 'o', "DIR", "Output root (required)"},
                             {"jobs", 'j', "N", "Parallel conversions (default: hardware threads / 2)"},
                             {"dry-run", 'n', "", "Only list what would be converted"}});
  ArgParser a("bagbridge batch <dir|bag>... -o DIR [options]",
              std::string("Convert many bags in parallel, mirroring the input directory layout under DIR. Bags whose\n"
                          "output is newer than the input are skipped unless --force is given.\n") +
                  std::string(kTransformHelp),
              opts);
  a.parse(args);
  if (a.help_requested()) return std::cout << a.help(), 0;
  if (a.positional().empty()) throw UsageError("expected at least one input");
  if (!a.has("output")) throw UsageError("--output is required");
  const fs::path out_root = *a.get("output");
  const auto options = parse_convert(a);
  const auto jobs = static_cast<std::size_t>(
      a.get_double("jobs").value_or(std::max(1U, std::thread::hardware_concurrency() / 2)));

  struct Job {
    fs::path in;
    fs::path out;
  };
  std::vector<Job> todo;
  std::size_t up_to_date = 0;
  for (const auto& arg : a.positional()) {
    fs::path root = fs::path(arg).lexically_normal();
    if (root.filename().empty()) root = root.parent_path();
    for (const auto& bag : collect_bags(root)) {
      const auto rel = fs::is_directory(root) ? root.filename() / bag.parent_path().lexically_relative(root) : fs::path{};
      const auto out = (out_root / rel / bag_stem(bag)).lexically_normal();
      const auto meta = out / "metadata.yaml";
      if (!options.overwrite && fs::exists(meta) && fs::last_write_time(meta) >= fs::last_write_time(bag)) {
        ++up_to_date;
        continue;
      }
      todo.push_back({bag, out});
    }
  }
  println("{} bag(s) to convert, {} up to date, {} worker(s)", todo.size(), up_to_date, jobs);
  if (a.has("dry-run")) {
    for (const auto& j : todo) println("  {} -> {}", j.in.string(), j.out.string());
    return 0;
  }

  std::atomic<std::size_t> next{0};
  std::atomic<std::size_t> done{0};
  std::mutex io;
  std::uint64_t total_in = 0;
  std::uint64_t total_out = 0;
  std::uint64_t total_msgs = 0;
  std::vector<std::string> failures;
  std::size_t warnings = 0;
  const auto t0 = std::chrono::steady_clock::now();
  {
    std::vector<std::jthread> workers;
    for (std::size_t w = 0; w < std::min(jobs, todo.size()); ++w) {
      workers.emplace_back([&] {
        for (std::size_t i; (i = next++) < todo.size();) {
          auto opts_i = options;
          opts_i.overwrite = true;  // stale or partial output from an earlier run
          std::string line;
          try {
            const auto r = bagbridge::convert_bag(todo[i].in, todo[i].out, opts_i);
            const bool warn = r.failed > 0 || !r.skipped.empty();
            line = std::format("{} {} ({} msgs, {} -> {}){}", warn ? "WARN" : "ok  ", todo[i].in.string(), r.messages,
                               human_bytes(r.bytes_in), human_bytes(r.bytes_out),
                               warn ? std::format(": {} failed message(s), {} skipped topic(s)", r.failed, r.skipped.size())
                                    : "");
            const std::scoped_lock lock(io);
            total_in += r.bytes_in;
            total_out += r.bytes_out;
            total_msgs += r.messages;
            warnings += warn ? 1 : 0;
          } catch (const std::exception& e) {
            line = std::format("FAIL {}: {}", todo[i].in.string(), e.what());
            const std::scoped_lock lock(io);
            failures.push_back(line);
          }
          const std::scoped_lock lock(io);
          println("[{:>{}}/{}] {}", ++done, std::to_string(todo.size()).size(), todo.size(), line);
        }
      });
    }
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  println("\nconverted {} bag(s): {} messages, {} -> {} in {:.1f} s ({:.0f} MB/s); {} with warnings, {} failed",
          todo.size() - failures.size(), total_msgs, human_bytes(total_in), human_bytes(total_out), secs,
          static_cast<double>(total_in) / 1e6 / std::max(secs, 1e-3), warnings, failures.size());
  for (const auto& f : failures) println("  {}", f);
  return failures.empty() ? 0 : 1;
}

int cmd_msggen(std::span<char*> args) {
  ArgParser a("bagbridge msggen <dir|bag>... -o DIR [options]",
              "Generate ROS2 interface packages for the message types in ROS1 bags that have no ROS2\n"
              "counterpart, from the definitions embedded in the bags. Diverging versions of a type are\n"
              "merged into one superset definition.",
              {{"output", 'o', "DIR", "Where to write the packages (e.g. a workspace's src/)"},
               {"package", 'p', "NAME", "Only generate this package", true},
               {"msg-dir", 0, "DIR", "Interface tree that counts as available", true},
               {"force", 'f', "", "Overwrite existing packages"}});
  a.parse(args);
  if (a.help_requested()) return std::cout << a.help(), 0;
  if (a.positional().empty()) throw UsageError("expected at least one input");
  if (!a.has("output")) throw UsageError("--output is required");

  std::vector<fs::path> bags;
  for (const auto& p : a.positional()) {
    const auto found = collect_bags(p);
    bags.insert(bags.end(), found.begin(), found.end());
  }
  bagbridge::MsgGenOptions mo;
  for (const auto& d : a.all("msg-dir")) mo.msg_dirs.emplace_back(d);
  for (const auto& p : a.all("package")) mo.packages.insert(p);
  mo.overwrite = a.has("force");

  const auto r = bagbridge::generate_interface_packages(bags, *a.get("output"), mo);
  println("scanned {} bag(s)", r.bags_scanned);
  if (r.packages.empty()) {
    println("every message type already has a ROS2 interface package");
    return 0;
  }
  std::string names;
  for (const auto& p : r.packages) {
    std::string deps;
    for (const auto& d : p.dependencies) deps += (deps.empty() ? "" : ", ") + d;
    println("generated {} ({} types; depends on {})", p.path.string(), p.types.size(), deps);
    for (const auto& t : p.types) println("    {}/msg/{}", p.name, t);
    names += " " + p.name;
  }
  if (!r.notes.empty()) {
    println("merged diverging message versions:");
    for (const auto& n : r.notes) println("  - {}", n);
  }
  println("\nnext: colcon build --packages-select{}", names);
  return 0;
}

int cmd_verify(std::span<char*> args) {
  ArgParser a("bagbridge verify <rosbag2>...",
              "Deserialise and re-serialise every message of converted bags with the installed type\n"
              "support. Exit status 1 if any message cannot be deserialised.",
              {});
  a.parse(args);
  if (a.help_requested()) return std::cout << a.help(), 0;
  if (a.positional().empty()) throw UsageError("expected at least one rosbag2");

  bool ok = true;
  for (const auto& p : a.positional()) {
    println("{}", p);
    for (const auto& t : bagbridge::verify_bag(p)) {
      println("  {:<44} {:>7} msgs  {:>7} deserialized  {:>7} byte-identical  {}", t.topic, t.messages, t.deserialized,
              t.byte_identical, t.error);
      ok = ok && t.error.empty() && t.deserialized == t.messages;
    }
  }
  return ok ? 0 : 1;
}

constexpr std::string_view kUsage =
    "usage: bagbridge <command> [options]\n\n"
    "commands:\n"
    "  info      show a ROS1 bag's topics and how they map to ROS2\n"
    "  convert   convert a ROS1 bag to a rosbag2 (MCAP or sqlite3)\n"
    "  batch     convert directory trees of bags in parallel\n"
    "  msggen    generate ROS2 interface packages for custom message types\n"
    "  verify    check converted bags against the installed type support\n\n"
    "Run `bagbridge <command> --help` for details.\n";

}  // namespace

int main(int argc, char** argv) {
  const std::span<char*> args(argv, static_cast<std::size_t>(argc));
  if (args.size() < 2 || std::string_view(args[1]) == "-h" || std::string_view(args[1]) == "--help") {
    std::cout << kUsage;
    return args.size() < 2 ? 1 : 0;
  }
  const std::string_view cmd = args[1];
  const auto rest = args.subspan(2);
  try {
    if (cmd == "info") return cmd_info(rest);
    if (cmd == "convert") return cmd_convert(rest);
    if (cmd == "batch") return cmd_batch(rest);
    if (cmd == "msggen") return cmd_msggen(rest);
    if (cmd == "verify") return cmd_verify(rest);
    std::cerr << "unknown command '" << cmd << "'\n\n" << kUsage;
    return 1;
  } catch (const UsageError& e) {
    std::cerr << "error: " << e.what() << "\nRun `bagbridge " << cmd << " --help` for usage.\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
}
