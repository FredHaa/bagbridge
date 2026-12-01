#include "bagbridge_eval/tracking_eval.hpp"

#include <cmath>

namespace bagbridge_eval {

namespace {

bool in_area(double x, double y, double z) { return !(x > -1 || x < -12 || y < 0 || y > 4.5 || z > 3); }

}  // namespace

std::vector<TrackPoint> ground_truth(const ar_track_alvar_msgs::msg::AlvarMarkers& markers, const TrackingSetup& setup) {
  const auto& t = setup.camera_to_map;
  std::vector<TrackPoint> out;
  for (const auto& m : markers.markers) {
    if (!setup.person_markers.contains(m.id)) continue;
    // Only the translation of camera_to_map * marker_pose is used.
    const auto& p = m.pose.pose.position;
    const double x = t[0] * p.x + t[1] * p.y + t[2] * p.z + t[3];
    const double y = t[4] * p.x + t[5] * p.y + t[6] * p.z + t[7];
    const double z = t[8] * p.x + t[9] * p.y + t[10] * p.z + t[11];
    if (setup.restrict_to_area && !in_area(x, y, z)) continue;
    out.push_back({std::to_string(m.id), x, y});
  }
  return out;
}

std::vector<TrackPoint> hypotheses(const object_msgs::msg::Objects& objects, const TrackingSetup& setup) {
  std::vector<TrackPoint> out;
  for (const auto& o : objects.objects) {
    if (o.poses.empty()) continue;
    const auto& p = o.poses.front().pose.position;
    if (setup.restrict_to_area && !in_area(p.x, p.y, p.z)) continue;
    out.push_back({o.id, p.x, p.y});
  }
  return out;
}

void TrackingEvaluator::add_ground_truth(const ar_track_alvar_msgs::msg::AlvarMarkers& markers) {
  gt_ = ground_truth(markers, setup_);
  flush();
}

void TrackingEvaluator::add_tracks(const object_msgs::msg::Objects& objects) {
  tracks_ = hypotheses(objects, setup_);
  flush();
}

void TrackingEvaluator::flush() {
  if (!gt_ || !tracks_) return;
  std::vector<TrackId> oids;
  std::vector<TrackId> hids;
  for (const auto& g : *gt_) oids.push_back(g.id);
  for (const auto& h : *tracks_) hids.push_back(h.id);
  CostMatrix d(oids.size(), hids.size());
  for (std::size_t i = 0; i < oids.size(); ++i) {
    for (std::size_t j = 0; j < hids.size(); ++j) {
      const double dist = std::hypot((*gt_)[i].x - (*tracks_)[j].x, (*gt_)[i].y - (*tracks_)[j].y);
      if (!setup_.max_distance || dist <= *setup_.max_distance) d(i, j) = dist;
    }
  }
  acc_.update(oids, hids, d);
  gt_.reset();
  tracks_.reset();
}

}  // namespace bagbridge_eval
