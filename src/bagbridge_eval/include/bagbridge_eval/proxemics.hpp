#pragma once

#include <tf2/LinearMath/Transform.hpp>

#include <ar_track_alvar_msgs/msg/alvar_markers.hpp>
#include <array>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace bagbridge_eval {

/// Proxemics evaluation of the collision-avoidance experiments: AR markers on the robot and on
/// the test persons, seen by a fixed camera, give their positions on the floor. Distances are
/// compared with Hall's personal (1.2 m) and intimate (0.45 m) zones.
struct ProxemicsSetup {
  std::uint32_t robot_marker = 2;
  std::set<std::uint32_t> markers{1, 2, 3, 4, 5, 6};  ///< Markers taken into account (robot included).
  double personal_zone = 1.2;
  double intimate_zone = 0.45;
  /// Transform from the camera frame into the floor frame (the calibrated reference marker).
  tf2::Transform camera_to_floor = tf2::Transform::getIdentity();
};

struct Point2 {
  double x = 0;
  double y = 0;
};

/// Marker id -> floor position for one camera frame, keeping the message order.
using MarkerFrame = std::vector<std::pair<std::uint32_t, Point2>>;

/// Projects the configured markers of one detection message onto the floor.
[[nodiscard]] MarkerFrame floor_positions(const ar_track_alvar_msgs::msg::AlvarMarkers& msg, const ProxemicsSetup& setup);

/// One trial: robot and person(s) passing each other with one navigation method.
class ProxemicsTrial {
public:
  /// `legacy` reproduces calc_dist.py's speed estimate (see summarize()).
  ProxemicsTrial(std::string name, bool ours, const ProxemicsSetup& setup, bool legacy = false);

  /// Adds one camera frame; frames without the robot and at least one other marker are ignored.
  void add_frame(double stamp, const MarkerFrame& frame);

  [[nodiscard]] const std::string& name() const noexcept { return name_; }
  [[nodiscard]] bool ours() const noexcept { return ours_; }
  [[nodiscard]] const std::vector<double>& stamps() const noexcept { return stamps_; }
  /// Robot-person distance over time, per person marker, in first-seen order.
  [[nodiscard]] const std::vector<std::pair<std::uint32_t, std::vector<double>>>& distances() const noexcept {
    return distances_;
  }
  /// Frame stamps at which marker `id` was seen (aligned with its distances()).
  [[nodiscard]] std::vector<double> stamps_of(std::uint32_t id) const;
  [[nodiscard]] double min_distance() const;
  /// Speeds over a 10-frame window per marker (robot included, as in the original), in
  /// first-seen order.
  [[nodiscard]] const std::vector<std::pair<std::uint32_t, std::vector<double>>>& legacy_speeds() const noexcept {
    return legacy_speeds_;
  }
  /// Mean walking speed of the person(s) during the middle half of the trial [m/s].
  [[nodiscard]] double person_speed() const;

private:
  struct Track {
    std::vector<double> stamps;
    std::vector<Point2> positions;
  };

  std::string name_;
  bool ours_;
  ProxemicsSetup setup_;
  bool legacy_;
  std::vector<double> stamps_;
  std::vector<std::pair<std::uint32_t, Track>> tracks_;
  std::vector<std::pair<std::uint32_t, std::vector<double>>> distances_;
  std::vector<std::pair<std::uint32_t, std::vector<double>>> legacy_speeds_;
};

struct ProxemicsGroup {
  std::size_t trials = 0;
  double mean_min_distance = 0;
  std::size_t personal_violations = 0;  ///< Trials whose closest approach was inside the personal zone.
  std::size_t intimate_violations = 0;
  double mean_speed = 0;
};

struct ProxemicsSummary {
  /// Slow, medium and fast thirds of the trials by speed, then all trials.
  std::array<ProxemicsGroup, 4> ours{};
  std::array<ProxemicsGroup, 4> theirs{};
  /// Speeds of the slowest third of "our" trials (calc_dist.py prints these).
  std::vector<double> ours_slowest_speeds;
};

/// Splits trials by method, sorts each by speed and summarises thirds and the whole.
///
/// `legacy` reproduces calc_dist.py exactly, including its speed bookkeeping: there, the list
/// of speeds has one entry per marker per trial (the robot's included), and pairing it with
/// the trials by position truncates it, so most trials are ranked by another marker's speed.
/// The rows over all trials do not depend on this and agree in both modes.
[[nodiscard]] ProxemicsSummary summarize(const std::vector<ProxemicsTrial>& trials, const ProxemicsSetup& setup,
                                         bool legacy);

}  // namespace bagbridge_eval
