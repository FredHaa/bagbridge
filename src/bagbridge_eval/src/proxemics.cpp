#include "bagbridge_eval/proxemics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <span>
#include <stdexcept>

namespace bagbridge_eval {

namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double distance(Point2 a, Point2 b) {
  // Same arithmetic as numpy.linalg.norm of a 2-vector.
  const double dx = a.x - b.x;
  const double dy = a.y - b.y;
  return std::sqrt(dx * dx + dy * dy);
}

template <typename V>
V& entry(std::vector<std::pair<std::uint32_t, V>>& list, std::uint32_t id) {
  auto it = std::ranges::find(list, id, &std::pair<std::uint32_t, V>::first);
  if (it == list.end()) {
    list.emplace_back(id, V{});
    return list.back().second;
  }
  return it->second;
}

double mean(std::span<const double> v) {
  if (v.empty()) return kNaN;  // numpy.mean of an empty slice
  return std::accumulate(v.begin(), v.end(), 0.0) / static_cast<double>(v.size());
}

/// Mean of the middle half, sliced like vel[int(n * 0.25): int(n * 0.75)] in Python.
double middle_mean(const std::vector<double>& v) {
  const auto n = static_cast<double>(v.size());
  const auto a = static_cast<std::size_t>(n * 0.25);
  const auto b = static_cast<std::size_t>(n * 0.75);
  return mean(std::span<const double>(v).subspan(a, b - a));
}

}  // namespace

MarkerFrame floor_positions(const ar_track_alvar_msgs::msg::AlvarMarkers& msg, const ProxemicsSetup& setup) {
  MarkerFrame out;
  for (const auto& m : msg.markers) {
    if (!setup.markers.contains(m.id)) continue;
    const auto& p = m.pose.pose.position;
    const auto floor = setup.camera_to_floor * tf2::Vector3(p.x, p.y, p.z);
    out.emplace_back(m.id, Point2{floor.x(), floor.y()});
  }
  return out;
}

ProxemicsTrial::ProxemicsTrial(std::string name, bool ours, const ProxemicsSetup& setup, bool legacy)
    : name_(std::move(name)), ours_(ours), setup_(setup), legacy_(legacy) {}

void ProxemicsTrial::add_frame(double stamp, const MarkerFrame& frame) {
  const auto robot = std::ranges::find(frame, setup_.robot_marker, &MarkerFrame::value_type::first);
  if (frame.size() <= 1 || robot == frame.end()) return;

  stamps_.push_back(stamp);
  for (const auto& [id, pos] : frame) {
    auto& track = entry(tracks_, id);
    track.stamps.push_back(stamp);
    track.positions.push_back(pos);
    if (id != setup_.robot_marker) entry(distances_, id).push_back(distance(robot->second, pos));
  }
  if (!legacy_ || stamps_.size() <= 10) return;
  // calc_dist.py: for every marker, distance moved over its last 10 samples divided by the time
  // spanned by the last 10 *frames*. Markers seen in fewer than 11 frames crashed the original.
  const double dt = stamps_.back() - stamps_[stamps_.size() - 11];
  for (const auto& [id, track] : tracks_) {
    const auto& p = track.positions;
    if (p.size() < 11) {
      throw std::runtime_error(name_ + ": marker " + std::to_string(id) +
                               " has fewer than 11 samples; calc_dist.py fails here (IndexError)");
    }
    entry(legacy_speeds_, id).push_back(distance(p.back(), p[p.size() - 11]) / dt);
  }
}

std::vector<double> ProxemicsTrial::stamps_of(std::uint32_t id) const {
  const auto it = std::ranges::find(tracks_, id, &std::pair<std::uint32_t, Track>::first);
  return it == tracks_.end() ? std::vector<double>{} : it->second.stamps;
}

double ProxemicsTrial::min_distance() const {
  double m = 10.0;  // the original's initial value: "no approach closer than 10 m"
  for (const auto& [id, d] : distances_) {
    for (const double x : d) m = std::min(m, x);
  }
  return m;
}

double ProxemicsTrial::person_speed() const {
  std::vector<double> per_person;
  for (const auto& [id, track] : tracks_) {
    if (id == setup_.robot_marker) continue;
    // Speed over 10-sample windows of this person's own track and timestamps.
    std::vector<double> speeds;
    for (std::size_t k = 10; k < track.positions.size(); ++k) {
      const double dt = track.stamps[k] - track.stamps[k - 10];
      if (dt > 0) speeds.push_back(distance(track.positions[k], track.positions[k - 10]) / dt);
    }
    if (const double s = middle_mean(speeds); std::isfinite(s)) per_person.push_back(s);
  }
  return mean(per_person);
}

ProxemicsSummary summarize(const std::vector<ProxemicsTrial>& trials, const ProxemicsSetup& setup, bool legacy) {
  ProxemicsSummary summary;
  for (const bool ours : {true, false}) {
    std::vector<const ProxemicsTrial*> group;
    for (const auto& t : trials) {
      if (t.ours() == ours) group.push_back(&t);
    }

    // (speed, trial) pairs, sorted by speed.
    std::vector<std::pair<double, const ProxemicsTrial*>> ranked;
    if (legacy) {
      std::vector<double> speeds;
      for (const auto* t : group) {
        for (const auto& [id, v] : t->legacy_speeds()) speeds.push_back(middle_mean(v));
      }
      // zip() pairs by position and stops at the shorter list.
      for (std::size_t i = 0; i < std::min(speeds.size(), group.size()); ++i) {
        if (std::isnan(speeds[i])) {
          throw std::runtime_error("legacy mode: a NaN speed makes Python's sort order undefined");
        }
        ranked.emplace_back(speeds[i], group[i]);
      }
      // sorted() on (speed, timestamps, ...) tuples: ties fall back to the timestamp lists.
      std::ranges::stable_sort(ranked, [](const auto& a, const auto& b) {
        if (a.first != b.first) return a.first < b.first;
        return std::ranges::lexicographical_compare(a.second->stamps(), b.second->stamps());
      });
    } else {
      for (const auto* t : group) ranked.emplace_back(t->person_speed(), t);
      std::ranges::stable_sort(ranked, [](const auto& a, const auto& b) {
        if (std::isnan(b.first)) return !std::isnan(a.first);  // unknown speeds last
        return a.first < b.first;
      });
    }

    const std::size_t n = ranked.size();
    const auto third = static_cast<std::size_t>(static_cast<double>(n) * 0.34);
    const auto two_thirds = static_cast<std::size_t>(static_cast<double>(n) * 0.67);
    const std::array<std::pair<std::size_t, std::size_t>, 4> ranges{
        {{0, third}, {third, two_thirds}, {two_thirds, n}, {0, n}}};

    auto& out = ours ? summary.ours : summary.theirs;
    for (std::size_t g = 0; g < ranges.size(); ++g) {
      const auto [a, b] = ranges[g];
      std::vector<double> mins;
      std::vector<double> speeds;
      auto& row = out[g];
      row.trials = b - a;
      for (std::size_t i = a; i < b; ++i) {
        const double m = ranked[i].second->min_distance();
        mins.push_back(m);
        speeds.push_back(ranked[i].first);
        if (m < setup.personal_zone) ++row.personal_violations;
        if (m < setup.intimate_zone) ++row.intimate_violations;
      }
      row.mean_min_distance = mean(mins);
      row.mean_speed = mean(speeds);
    }
    if (ours) {
      for (std::size_t i = 0; i < third; ++i) summary.ours_slowest_speeds.push_back(ranked[i].first);
    }
  }
  return summary;
}

}  // namespace bagbridge_eval
