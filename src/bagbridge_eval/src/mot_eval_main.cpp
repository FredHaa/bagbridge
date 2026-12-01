// mot_eval: CLEAR-MOT evaluation of the people tracker against AR-marker ground truth.
// C++/ROS 2 port of calc_mot.py from the ICINCO tracking experiments.
//
//   mot_eval /data/experiments/icinco_tracking/tracked_people/ctdet_dla [--max-distance 1.0]

#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>

#include "bagbridge/any_bag.hpp"
#include "bagbridge/cli_args.hpp"
#include "bagbridge_eval/tracking_eval.hpp"

namespace fs = std::filesystem;
using bagbridge::cli::ArgParser;
using bagbridge::cli::UsageError;
using namespace bagbridge_eval;

namespace {

/// A ROS1 bag or rosbag2 directory is one trial; any other directory holds trials.
std::vector<fs::path> trials_in(const fs::path& p) {
  if (!fs::is_directory(p) || fs::exists(p / "metadata.yaml")) return {p};
  std::vector<fs::path> out;
  for (const auto& e : fs::directory_iterator(p)) {
    if (bagbridge::AnyBagReader::is_ros1_bag(e.path()) || fs::exists(e.path() / "metadata.yaml")) out.push_back(e.path());
  }
  std::ranges::sort(out);  // calc_mot.py: sorted(os.listdir(...))
  return out;
}

std::set<std::uint32_t> parse_ids(const std::string& s) {
  std::set<std::uint32_t> ids;
  std::size_t pos = 0;
  while (pos < s.size()) {
    const auto comma = s.find(',', pos);
    ids.insert(static_cast<std::uint32_t>(std::stoul(s.substr(pos, comma - pos))));
    pos = comma == std::string::npos ? s.size() : comma + 1;
  }
  return ids;
}

}  // namespace

int main(int argc, char** argv) {
  ArgParser a("mot_eval <dir|bag>... [options]",
              "CLEAR-MOT metrics of the people tracker (object_msgs/Objects) against AR-marker ground truth\n"
              "(ar_track_alvar_msgs/AlvarMarkers), per trial bag and overall. Accepts ROS1 bags and rosbag2.\n"
              "Defaults reproduce calc_mot.py (ICINCO experiments).",
              {{"ground-truth-topic", 0, "TOPIC", "Default /ar_pose_marker"},
               {"tracker-topic", 0, "TOPIC", "Default /object_tracker/objects"},
               {"markers", 0, "IDS", "Marker ids worn by people (default 0,2)"},
               {"max-distance", 0, "M", "Gate: pairs further apart cannot match (default: none, as originally)"},
               {"no-area", 0, "", "Do not restrict to the test area"},
               {"legacy", 0, "", "Reproduce calc_mot.py exactly, including messages leaking between trials"},
               {"csv", 0, "FILE", "Write all rows with full precision"}});
  try {
    a.parse(std::span<char*>(argv + 1, static_cast<std::size_t>(argc - 1)));
    if (a.help_requested()) return std::cout << a.help(), 0;
    if (a.positional().empty()) throw UsageError("expected at least one bag or directory");

    TrackingSetup setup;
    if (const auto ids = a.get("markers")) setup.person_markers = parse_ids(*ids);
    setup.max_distance = a.get_double("max-distance");
    setup.restrict_to_area = !a.has("no-area");
    const auto gt_topic = a.get("ground-truth-topic").value_or("/ar_pose_marker");
    const auto tracker_topic = a.get("tracker-topic").value_or("/object_tracker/objects");

    std::ofstream csv;
    if (const auto path = a.get("csv")) {
      csv.open(*path);
      csv << "group,trial,num_frames,num_matches,num_switches,num_misses,num_false_positives,num_objects,"
             "num_unique_objects,mostly_tracked,num_fragmentations,motp,mota\n";
    }

    for (const auto& input : a.positional()) {
      std::vector<std::string> names;
      std::vector<MotMetrics> rows;
      std::optional<TrackingEvaluator> previous;
      for (const auto& trial : trials_in(input)) {
        TrackingEvaluator eval(setup);
        if (a.has("legacy") && previous) eval.inherit_pending(*previous);
        bagbridge::AnyBagReader bag(trial);
        bag.read({gt_topic, tracker_topic}, [&](const bagbridge::BagMessage& m) {
          if (m.topic == gt_topic) eval.add_ground_truth(bagbridge::deserialize<ar_track_alvar_msgs::msg::AlvarMarkers>(m.data));
          else eval.add_tracks(bagbridge::deserialize<object_msgs::msg::Objects>(m.data));
          return true;
        });
        names.push_back(trial.filename().string());
        rows.push_back(eval.accumulator().metrics());
        previous = std::move(eval);
      }
      names.emplace_back("OVERALL");
      rows.push_back(combine(std::span(rows), a.has("legacy")));

      std::cout << std::format("{}{}\n", input, setup.max_distance ? std::format(" (gate {} m)", *setup.max_distance) : "");
      std::cout << format_table(names, rows) << '\n';
      for (std::size_t i = 0; csv.is_open() && i < rows.size(); ++i) {
        const auto& m = rows[i];
        csv << std::format("{},{},{},{},{},{},{},{},{},{},{},{},{}\n", fs::path(input).filename().string(), names[i],
                           m.num_frames, m.num_matches, m.num_switches, m.num_misses, m.num_false_positives,
                           m.num_objects, m.num_unique_objects, m.mostly_tracked, m.num_fragmentations, m.motp, m.mota);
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
