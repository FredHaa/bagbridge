// proxemics_eval: how close does the robot come to people, per navigation method?
// C++/ROS 2 port of calc_dist.py from the collision-avoidance experiments.
//
// A scenario directory holds, per session, <name>.bag with the overhead camera's AR marker
// detections, and <name>/ with one small bag per trial whose /flag says which method ran
// (true: CASN, the method under test; false: SNL, the baseline). A trial's time span selects
// its marker detections.
//
//   proxemics_eval /data/experiments/collision_detection/group --scenario group --plot group.svg
//       --calibration /data/experiments/collision_detection/calibration_dynamic_groups.bag

#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <std_msgs/msg/bool.hpp>

#include "bagbridge/any_bag.hpp"
#include "bagbridge/cli_args.hpp"
#include "bagbridge_eval/calibration.hpp"
#include "bagbridge_eval/proxemics.hpp"
#include "bagbridge_eval/svg_plot.hpp"

namespace fs = std::filesystem;
using bagbridge::cli::ArgParser;
using bagbridge::cli::UsageError;
using namespace bagbridge_eval;

namespace {

/// Formats like Python's repr(float), so --legacy output can be diffed against the original.
std::string py_repr(double v) {
  if (std::isnan(v)) return "nan";
  if (std::isinf(v)) return v > 0 ? "inf" : "-inf";
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof buf, v, std::chars_format::scientific);
  const std::string sci(buf, r.ptr);  // shortest round-trip digits, e.g. "-1.2345e-05"
  const auto e = sci.find('e');
  const int exp = std::stoi(sci.substr(e + 1));
  const bool neg = sci.front() == '-';
  std::string digits;
  for (const char c : sci.substr(neg ? 1 : 0, e - (neg ? 1 : 0))) {
    if (c != '.') digits += c;
  }
  std::string out;
  if (exp < -4 || exp >= 16) {  // Python switches to exponent notation here
    out = digits.substr(0, 1) + (digits.size() > 1 ? "." + digits.substr(1) : "") +
          std::format("e{}{:02}", exp < 0 ? '-' : '+', std::abs(exp));
  } else if (exp < 0) {
    out = "0." + std::string(static_cast<std::size_t>(-exp - 1), '0') + digits;
  } else {
    const auto point = static_cast<std::size_t>(exp + 1);
    if (digits.size() <= point) out = digits + std::string(point - digits.size(), '0') + ".0";
    else out = digits.substr(0, point) + "." + digits.substr(point);
  }
  return neg ? "-" + out : out;
}

std::vector<fs::path> list_dir(const fs::path& dir, bool sorted) {
  std::vector<fs::path> out;
  for (const auto& e : fs::directory_iterator(dir)) out.push_back(e.path());
  // calc_dist.py used os.listdir() order; --legacy keeps it because it affects the results.
  if (sorted) std::ranges::sort(out);
  return out;
}

/// Python's str.rstrip('.bag'), which strips any trailing '.', 'b', 'a' and 'g' characters.
std::string legacy_rstrip(std::string s) {
  while (!s.empty() && std::string_view(".bag").find(s.back()) != std::string_view::npos) s.pop_back();
  return s;
}

struct Session {
  fs::path markers;
  fs::path trials;
};

std::vector<Session> sessions_in(const fs::path& dir, bool legacy) {
  std::vector<Session> out;
  for (const auto& p : list_dir(dir, !legacy)) {
    const auto name = p.filename().string();
    if (legacy) {
      if (name.find(".bag") != std::string::npos) out.push_back({p, legacy_rstrip(p.string())});
    } else if (bagbridge::AnyBagReader::is_ros1_bag(p) && fs::is_directory(p.parent_path() / p.stem())) {
      out.push_back({p, p.parent_path() / p.stem()});
    }
  }
  return out;
}

struct Scenario {
  double plot_window = 20.0;
  bool color_by_person = false;
};

Scenario scenario_preset(const std::string& name) {
  // Plot settings of make_{static,straight,orthogonal,group}_plot() in calc_dist.py.
  if (name == "static") return {20.0, false};
  if (name == "straight") return {10.0, false};
  if (name == "diagonal" || name == "orthogonal") return {7.0, false};
  if (name == "group") return {20.0, true};
  throw UsageError("unknown scenario '" + name + "' (static, straight, diagonal, group)");
}

void write_plot(const fs::path& out, const std::vector<ProxemicsTrial>& trials, const ProxemicsSetup& setup,
                const Scenario& sc) {
  // matplotlib's default colours C0..C3, as in the original figures.
  constexpr const char* kC0 = "#1f77b4";
  constexpr const char* kC1 = "#ff7f0e";
  constexpr const char* kC2 = "#2ca02c";
  constexpr const char* kC3 = "#d62728";
  std::vector<PlotPanel> panels{{"CASN", {}, {setup.personal_zone, setup.intimate_zone}},
                                {"SNL", {}, {setup.personal_zone, setup.intimate_zone}}};
  for (const auto& t : trials) {
    if (t.stamps().empty() || t.stamps().back() - t.stamps().front() >= sc.plot_window) continue;
    for (const auto& [id, d] : t.distances()) {
      PlotSeries s;
      for (const double stamp : t.stamps_of(id)) s.x.push_back(stamp - t.stamps().front());
      s.y = d;
      if (sc.color_by_person) s.color = t.ours() ? (id == 6 ? kC0 : kC3) : (id == 6 ? kC1 : kC2);
      else s.color = t.ours() ? kC0 : kC1;
      panels[t.ours() ? 0 : 1].series.push_back(std::move(s));
    }
  }
  std::ofstream(out) << render_svg(panels, sc.plot_window, "Time (s)", "Distance to person (m)");
}

void print_legacy(const ProxemicsSummary& s) {
  std::string speeds;
  for (std::size_t i = 0; i < s.ours_slowest_speeds.size(); ++i) {
    speeds += (i ? ", " : "") + py_repr(s.ours_slowest_speeds[i]);
  }
  std::cout << '(' << speeds << (s.ours_slowest_speeds.size() == 1 ? ",)" : ")") << '\n';
  for (const bool ours : {true, false}) {
    std::cout << (ours ? "Our: \n" : "Their: \n");
    const auto& rows = ours ? s.ours : s.theirs;
    for (std::size_t g = 0; g < rows.size(); ++g) {
      const auto& r = rows[g];
      std::cout << std::format("min dist: {}\tn: {}\npersonal: {}\tintimate: {}\nv: {}\n", py_repr(r.mean_min_distance),
                               r.trials, r.personal_violations, r.intimate_violations, py_repr(r.mean_speed));
      if (ours || g + 1 < rows.size()) std::cout << '\n';
    }
  }
}

void print_table(const ProxemicsSummary& s, const ProxemicsSetup& setup) {
  std::cout << std::format("{:<5} {:<7} {:>6} {:>14} {:>12} {:>12} {:>11}\n", "", "speed", "trials", "min dist [m]",
                           std::format("<{} m", setup.personal_zone), std::format("<{} m", setup.intimate_zone),
                           "speed [m/s]");
  constexpr std::array<const char*, 4> kGroups{"slow", "medium", "fast", "all"};
  for (const bool ours : {true, false}) {
    const auto& rows = ours ? s.ours : s.theirs;
    for (std::size_t g = 0; g < rows.size(); ++g) {
      const auto& r = rows[g];
      std::cout << std::format("{:<5} {:<7} {:>6} {:>14.3f} {:>12} {:>12} {:>11.3f}\n", g == 0 ? (ours ? "CASN" : "SNL") : "",
                               kGroups[g], r.trials, r.mean_min_distance, r.personal_violations, r.intimate_violations,
                               r.mean_speed);
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  ArgParser a("proxemics_eval <scenario dir> (--calibration BAG | --transform X,Y,Z,QX,QY,QZ,QW) [options]",
              "Robot-person distances in the collision-avoidance experiments: per navigation method, the mean\n"
              "closest approach and how many trials entered the personal (1.2 m) and intimate (0.45 m) zones,\n"
              "for the slowest, middle and fastest third of the trials and overall.",
              {{"calibration", 'c', "BAG", "Calibration recording of the reference marker (see marker_calibration)"},
               {"reference-marker", 0, "ID", "Reference marker id for --calibration (default 5)"},
               {"transform", 0, "X,Y,Z,QX,QY,QZ,QW", "Reference marker pose in the camera frame, instead of --calibration"},
               {"marker-topic", 0, "TOPIC", "Default /ar_track_alvar1"},
               {"flag-topic", 0, "TOPIC", "Default /flag"},
               {"legacy", 0, "", "Reproduce calc_dist.py exactly, including its speed bookkeeping"},
               {"plot", 'p', "FILE.svg", "Distance-over-time plot per method"},
               {"scenario", 0, "NAME", "Plot preset: static, straight, diagonal or group"},
               {"csv", 0, "FILE", "Per-trial results"}});
  try {
    a.parse(std::span<char*>(argv + 1, static_cast<std::size_t>(argc - 1)));
    if (a.help_requested()) return std::cout << a.help(), 0;
    if (a.positional().size() != 1) throw UsageError("expected one scenario directory");
    const bool legacy = a.has("legacy");
    const auto marker_topic = a.get("marker-topic").value_or("/ar_track_alvar1");
    const auto flag_topic = a.get("flag-topic").value_or("/flag");

    ProxemicsSetup setup;
    std::string camera_frame;
    if (const auto cal = a.get("calibration")) {
      const auto id = static_cast<std::uint32_t>(a.get_double("reference-marker").value_or(5));
      const auto c = calibrate_marker(*cal, id, marker_topic);
      setup.camera_to_floor = c.camera_to_marker.inverse();
      camera_frame = c.camera_frame;
    } else if (const auto tr = a.get("transform")) {
      std::array<double, 7> v{};
      if (std::sscanf(tr->c_str(), "%lf,%lf,%lf,%lf,%lf,%lf,%lf", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6]) != 7) {
        throw UsageError("--transform expects 7 comma-separated numbers");
      }
      setup.camera_to_floor =
          tf2::Transform(tf2::Quaternion(v[3], v[4], v[5], v[6]).normalized(), tf2::Vector3(v[0], v[1], v[2])).inverse();
    } else {
      throw UsageError("give --calibration or --transform");
    }

    std::vector<ProxemicsTrial> trials;
    std::size_t skipped = 0;
    std::optional<bool> flag;  // calc_dist.py carried the last flag over to trials without one
    for (const auto& session : sessions_in(a.positional()[0], legacy)) {
      if (legacy) std::cout << session.trials.string() << '\n';
      // The session's marker detections, read once.
      std::vector<std::pair<std::int64_t, ar_track_alvar_msgs::msg::AlvarMarkers>> detections;
      bagbridge::AnyBagReader marker_bag(session.markers);
      marker_bag.read({marker_topic}, [&](const bagbridge::BagMessage& m) {
        detections.emplace_back(m.time_ns, bagbridge::deserialize<ar_track_alvar_msgs::msg::AlvarMarkers>(m.data));
        return true;
      });

      for (const auto& trial_path : list_dir(session.trials, !legacy)) {
        const auto name = trial_path.filename().string();
        if (legacy) std::cout << name << '\n';
        bagbridge::AnyBagReader trial_bag(trial_path);
        if (!legacy) flag.reset();
        trial_bag.read({flag_topic}, [&](const bagbridge::BagMessage& m) {
          flag = bagbridge::deserialize<std_msgs::msg::Bool>(m.data).data;
          return true;
        });
        if (!flag) {
          std::cerr << std::format("skipping {}: no {} message\n", trial_path.string(), flag_topic);
          ++skipped;
          continue;
        }

        ProxemicsTrial trial(name, *flag, setup, legacy);
        bool any = false;
        for (const auto& [t, msg] : detections) {
          if (t <= trial_bag.start_ns() || t >= trial_bag.end_ns()) continue;
          any = true;
          if (msg.markers.empty()) continue;
          const auto& stamp = msg.markers.front().header.stamp;
          trial.add_frame(static_cast<double>(stamp.sec) + stamp.nanosec * 1e-9, floor_positions(msg, setup));
        }
        if (!any) {
          // No camera data during this trial (calc_dist.py: "Wrong bag").
          std::cout << std::format("Wrong bag: {}\t{}\n", name, *flag ? "True" : "False");
          ++skipped;
          continue;
        }
        trials.push_back(std::move(trial));
      }
    }

    const auto summary = summarize(trials, setup, legacy);
    if (legacy) {
      print_legacy(summary);
    } else {
      std::size_t ours = 0;
      for (const auto& t : trials) ours += t.ours() ? 1 : 0;
      std::cout << std::format("{}: {} CASN and {} SNL trials ({} skipped)\n", a.positional()[0], ours,
                               trials.size() - ours, skipped);
      print_table(summary, setup);
    }

    if (const auto plot = a.get("plot")) {
      write_plot(*plot, trials, setup, scenario_preset(a.get("scenario").value_or("static")));
    }
    if (const auto csv = a.get("csv")) {
      std::ofstream out(*csv);
      out << "trial,method,frames,min_distance,person_speed\n";
      for (const auto& t : trials) {
        out << std::format("{},{},{},{},{}\n", t.name(), t.ours() ? "CASN" : "SNL", t.stamps().size(), t.min_distance(),
                           t.person_speed());
      }
    }
    return 0;
  } catch (const UsageError& e) {
    std::cerr << "error: " << e.what() << "\n\n" << a.help();
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << '\n';
    return 1;
  }
}
