#pragma once

#include <ar_track_alvar_msgs/msg/alvar_markers.hpp>
#include <array>
#include <object_msgs/msg/objects.hpp>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "bagbridge_eval/clear_mot.hpp"

namespace bagbridge_eval {

/// Setup of the people-tracking evaluation (ICINCO experiments): AR markers worn by the people,
/// seen by a fixed overhead camera, are the ground truth for the robot's people tracker.
struct TrackingSetup {
  /// Row-major 3x4 transform from the marker camera to the map, as calibrated for the
  /// experiments (`T_mc` in calc_mot.py).
  std::array<double, 12> camera_to_map{
      0.34304773,  0.92048632, -0.18714485, -12.70359055,  //
      -0.08241852, -0.16896984, -0.98216922, 3.70653843,   //
      -0.93569516, 0.35235513,  0.0179004,   11.71888452};
  /// Marker ids worn by the test persons.
  std::set<std::uint32_t> person_markers{0, 2};
  /// Only positions inside the test area count (x in [-12, -1], y in [0, 4.5], z <= 3, map frame).
  bool restrict_to_area = true;
  /// Pairs further apart than this cannot be matched. The original evaluation used no gate.
  std::optional<double> max_distance;
};

struct TrackPoint {
  TrackId id;
  double x = 0;
  double y = 0;
};

/// Ground-truth people from AR markers, in the map frame.
[[nodiscard]] std::vector<TrackPoint> ground_truth(const ar_track_alvar_msgs::msg::AlvarMarkers& markers,
                                                   const TrackingSetup& setup);
/// Tracked people from the tracker output (first pose of each object), in the map frame.
[[nodiscard]] std::vector<TrackPoint> hypotheses(const object_msgs::msg::Objects& objects, const TrackingSetup& setup);

/// Forms evaluation frames from two asynchronous streams exactly like calc_mot.py: once both a
/// ground-truth and a tracker message have arrived, the latest of each is evaluated as one
/// frame and both are cleared.
class TrackingEvaluator {
public:
  explicit TrackingEvaluator(TrackingSetup setup = {}) : setup_(std::move(setup)) {}

  void add_ground_truth(const ar_track_alvar_msgs::msg::AlvarMarkers& markers);
  void add_tracks(const object_msgs::msg::Objects& objects);

  /// calc_mot.py kept its pending (not yet paired) message across bags, so the first frame of
  /// a trial could pair it with data from the previous trial. Only for --legacy reproduction.
  void inherit_pending(const TrackingEvaluator& previous) {
    gt_ = previous.gt_;
    tracks_ = previous.tracks_;
  }

  [[nodiscard]] const MotAccumulator& accumulator() const noexcept { return acc_; }
  [[nodiscard]] const TrackingSetup& setup() const noexcept { return setup_; }

private:
  void flush();

  TrackingSetup setup_;
  MotAccumulator acc_;
  std::optional<std::vector<TrackPoint>> gt_;
  std::optional<std::vector<TrackPoint>> tracks_;
};

}  // namespace bagbridge_eval
