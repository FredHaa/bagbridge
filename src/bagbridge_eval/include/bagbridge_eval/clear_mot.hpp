#pragma once

#include <cstddef>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "bagbridge_eval/assignment.hpp"

namespace bagbridge_eval {

using TrackId = std::string;

enum class EventType { Match, Switch, Miss, FalsePositive };

struct MotEvent {
  std::size_t frame = 0;
  EventType type = EventType::Match;
  std::optional<TrackId> object;      ///< Ground-truth id (not set for false positives).
  std::optional<TrackId> hypothesis;  ///< Tracker id (not set for misses).
  double distance = std::numeric_limits<double>::quiet_NaN();
};

/// CLEAR-MOT summary (Bernardin & Stiefelhagen 2008), named as in py-motmetrics.
struct MotMetrics {
  std::size_t num_frames = 0;
  std::size_t num_matches = 0;
  std::size_t num_switches = 0;
  std::size_t num_misses = 0;
  std::size_t num_false_positives = 0;
  std::size_t num_objects = 0;  ///< Ground-truth occurrences over all frames.
  std::size_t num_unique_objects = 0;
  std::size_t mostly_tracked = 0;  ///< Objects tracked in >= 80% of the frames they appear in.
  std::size_t num_fragmentations = 0;
  double motp = std::numeric_limits<double>::quiet_NaN();  ///< Mean distance of matched pairs.
  double mota = std::numeric_limits<double>::quiet_NaN();

  [[nodiscard]] std::size_t num_detections() const noexcept { return num_matches + num_switches; }
};

/// Frame-by-frame CLEAR-MOT bookkeeping, event-for-event compatible with py-motmetrics 1.2's
/// MOTAccumulator (the library the original ICINCO evaluation used):
///   1. pairs matched in an earlier frame stay matched while their distance is allowed;
///   2. the rest are assigned by minimum total distance (solve_assignment); an object matched
///      to a different hypothesis than before is a SWITCH;
///   3. unassigned objects are MISSes, unassigned hypotheses false positives.
class MotAccumulator {
public:
  /// `distances` is objects x hypotheses; NaN forbids a pair (e.g. beyond a gating distance).
  void update(std::span<const TrackId> objects, std::span<const TrackId> hypotheses, const CostMatrix& distances);

  [[nodiscard]] const std::vector<MotEvent>& events() const noexcept { return events_; }
  [[nodiscard]] MotMetrics metrics() const;

private:
  std::size_t frames_ = 0;
  std::vector<MotEvent> events_;
  std::map<TrackId, TrackId> last_hypothesis_;  ///< motmetrics `m`
};

/// Combines per-sequence results like motmetrics' OVERALL row: counts are summed, MOTP is the
/// detection-weighted mean and MOTA is recomputed from the summed counts.
///
/// motmetrics multiplies each sequence's MOTP by its detection count, so a single sequence
/// without detections (MOTP NaN) turns the overall MOTP into NaN. `motmetrics_compatible`
/// keeps that; otherwise such sequences simply contribute nothing.
[[nodiscard]] MotMetrics combine(std::span<const MotMetrics> parts, bool motmetrics_compatible = true);

/// Renders results as an aligned table (one row per name, plus OVERALL if given).
[[nodiscard]] std::string format_table(std::span<const std::string> names, std::span<const MotMetrics> rows);

}  // namespace bagbridge_eval
