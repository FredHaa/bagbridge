#include "bagbridge_eval/clear_mot.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <stdexcept>

namespace bagbridge_eval {

void MotAccumulator::update(std::span<const TrackId> objects, std::span<const TrackId> hypotheses,
                            const CostMatrix& distances) {
  if (distances.rows() != objects.size() || distances.cols() != hypotheses.size()) {
    throw std::invalid_argument("distance matrix does not match the number of objects and hypotheses");
  }
  const std::size_t frame = frames_++;
  CostMatrix d = distances;
  std::vector<bool> object_done(objects.size(), false);
  std::vector<bool> hypothesis_done(hypotheses.size(), false);

  const auto emit = [&](EventType type, std::optional<TrackId> o, std::optional<TrackId> h, double dist) {
    events_.push_back({frame, type, std::move(o), std::move(h), dist});
  };

  if (!objects.empty() && !hypotheses.empty()) {
    // 1. Continue established tracks.
    for (std::size_t i = 0; i < objects.size(); ++i) {
      const auto prev = last_hypothesis_.find(objects[i]);
      if (prev == last_hypothesis_.end()) continue;
      for (std::size_t j = 0; j < hypotheses.size(); ++j) {
        if (hypothesis_done[j] || hypotheses[j] != prev->second) continue;
        if (std::isfinite(d(i, j))) {
          object_done[i] = hypothesis_done[j] = true;
          emit(EventType::Match, objects[i], hypotheses[j], d(i, j));
        }
        break;  // only the first unused hypothesis with that id is considered
      }
    }
    // 2. Assign the rest by minimum total distance.
    for (std::size_t i = 0; i < objects.size(); ++i) {
      for (std::size_t j = 0; j < hypotheses.size(); ++j) {
        if (object_done[i] || hypothesis_done[j]) d(i, j) = std::numeric_limits<double>::quiet_NaN();
      }
    }
    for (const auto& [i, j] : solve_assignment(d)) {
      const auto& o = objects[i];
      const auto& h = hypotheses[j];
      const auto prev = last_hypothesis_.find(o);
      const bool is_switch = prev != last_hypothesis_.end() && prev->second != h;
      emit(is_switch ? EventType::Switch : EventType::Match, o, h, d(i, j));
      object_done[i] = hypothesis_done[j] = true;
      last_hypothesis_[o] = h;
    }
  }
  // 3. and 4. Unassigned objects are missed, unassigned hypotheses are false alarms.
  for (std::size_t i = 0; i < objects.size(); ++i) {
    if (!object_done[i]) emit(EventType::Miss, objects[i], std::nullopt, std::numeric_limits<double>::quiet_NaN());
  }
  for (std::size_t j = 0; j < hypotheses.size(); ++j) {
    if (!hypothesis_done[j]) {
      emit(EventType::FalsePositive, std::nullopt, hypotheses[j], std::numeric_limits<double>::quiet_NaN());
    }
  }
}

MotMetrics MotAccumulator::metrics() const {
  MotMetrics m;
  m.num_frames = frames_;  // every update counts, even an empty one
  double distance_sum = 0;

  struct PerObject {
    std::size_t frequency = 0;
    std::size_t tracked = 0;
    std::vector<bool> missed;  ///< In event order.
  };
  std::map<TrackId, PerObject> objects;

  for (const auto& e : events_) {
    switch (e.type) {
      case EventType::Match: ++m.num_matches; break;
      case EventType::Switch: ++m.num_switches; break;
      case EventType::Miss: ++m.num_misses; break;
      case EventType::FalsePositive: ++m.num_false_positives; break;
    }
    if (e.type == EventType::Match || e.type == EventType::Switch) distance_sum += e.distance;
    if (e.object) {
      auto& o = objects[*e.object];
      ++o.frequency;
      if (e.type != EventType::Miss) ++o.tracked;
      o.missed.push_back(e.type == EventType::Miss);
    }
  }

  m.num_unique_objects = objects.size();
  for (const auto& [id, o] : objects) {
    m.num_objects += o.frequency;
    if (static_cast<double>(o.tracked) / static_cast<double>(o.frequency) >= 0.8) ++m.mostly_tracked;
    // Fragmentations: transitions from tracked to missed between the first and last frame in
    // which the object is tracked.
    const auto first = std::ranges::find(o.missed, false);
    if (first == o.missed.end()) continue;
    const auto last = std::ranges::find(o.missed.rbegin(), o.missed.rend(), false).base();
    for (auto it = first; it + 1 != last; ++it) {
      if (!*it && *(it + 1)) ++m.num_fragmentations;
    }
  }
  // Like numpy, 0/0 is NaN rather than an error.
  m.motp = distance_sum / static_cast<double>(m.num_detections());
  m.mota = 1.0 - static_cast<double>(m.num_misses + m.num_switches + m.num_false_positives) /
                     static_cast<double>(m.num_objects);
  return m;
}

MotMetrics combine(std::span<const MotMetrics> parts, bool motmetrics_compatible) {
  MotMetrics m;
  double weighted_motp = 0;
  for (const auto& p : parts) {
    m.num_frames += p.num_frames;
    m.num_matches += p.num_matches;
    m.num_switches += p.num_switches;
    m.num_misses += p.num_misses;
    m.num_false_positives += p.num_false_positives;
    m.num_objects += p.num_objects;
    m.num_unique_objects += p.num_unique_objects;
    m.mostly_tracked += p.mostly_tracked;
    m.num_fragmentations += p.num_fragmentations;
    if (motmetrics_compatible || p.num_detections() > 0) {
      weighted_motp += p.motp * static_cast<double>(p.num_detections());
    }
  }
  m.motp = weighted_motp / static_cast<double>(m.num_detections());
  m.mota = 1.0 - static_cast<double>(m.num_misses + m.num_switches + m.num_false_positives) /
                     static_cast<double>(m.num_objects);
  return m;
}

std::string format_table(std::span<const std::string> names, std::span<const MotMetrics> rows) {
  std::size_t w = 7;
  for (const auto& n : names) w = std::max(w, n.size());
  std::string out = std::format("{:<{}} {:>7} {:>6} {:>6} {:>6} {:>8} {:>5} {:>6} {:>8} {:>8}\n", "", w, "frames",
                                "IDsw", "FN", "FP", "objects", "MT", "frag", "MOTP[m]", "MOTA");
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const auto& m = rows[i];
    out += std::format("{:<{}} {:>7} {:>6} {:>6} {:>6} {:>8} {:>5} {:>6} {:>8.4f} {:>8.4f}\n", names[i], w,
                       m.num_frames, m.num_switches, m.num_misses, m.num_false_positives, m.num_unique_objects,
                       m.mostly_tracked, m.num_fragmentations, m.motp, m.mota);
  }
  return out;
}

}  // namespace bagbridge_eval
