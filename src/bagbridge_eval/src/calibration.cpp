#include "bagbridge_eval/calibration.hpp"

#include <Eigen/Eigenvalues>
#include <ar_track_alvar_msgs/msg/alvar_markers.hpp>
#include <stdexcept>
#include <vector>

#include "bagbridge/any_bag.hpp"

namespace bagbridge_eval {

tf2::Quaternion average_quaternions(std::span<const tf2::Quaternion> quaternions) {
  if (quaternions.empty()) throw std::invalid_argument("average_quaternions: no quaternions");
  Eigen::Matrix4d a = Eigen::Matrix4d::Zero();
  for (const auto& q : quaternions) {
    const Eigen::Vector4d v(q.x(), q.y(), q.z(), q.w());
    a += v * v.transpose();
  }
  a /= static_cast<double>(quaternions.size());
  // Eigenvalues come in increasing order: the last eigenvector is the average.
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(a);
  Eigen::Vector4d avg = solver.eigenvectors().col(3);
  if (avg(3) < 0) avg = -avg;
  return tf2::Quaternion(avg(0), avg(1), avg(2), avg(3)).normalized();
}

tf2::Transform average_pose(std::span<const tf2::Vector3> positions, std::span<const tf2::Quaternion> orientations) {
  if (positions.empty()) throw std::invalid_argument("average_pose: no detections");
  tf2::Vector3 sum(0, 0, 0);
  for (const auto& p : positions) sum += p;
  return tf2::Transform(average_quaternions(orientations), sum / static_cast<tf2Scalar>(positions.size()));
}

MarkerCalibration calibrate_marker(const std::filesystem::path& bag, std::uint32_t id, const std::string& topic) {
  std::vector<tf2::Vector3> positions;
  std::vector<tf2::Quaternion> orientations;
  MarkerCalibration out;
  bagbridge::AnyBagReader reader(bag);
  reader.read({topic}, [&](const bagbridge::BagMessage& m) {
    for (const auto& marker : bagbridge::deserialize<ar_track_alvar_msgs::msg::AlvarMarkers>(m.data).markers) {
      if (marker.id != id) continue;
      const auto& p = marker.pose.pose.position;
      const auto& q = marker.pose.pose.orientation;
      positions.emplace_back(p.x, p.y, p.z);
      orientations.emplace_back(q.x, q.y, q.z, q.w);
      if (out.camera_frame.empty()) {
        out.camera_frame = marker.header.frame_id;
        if (out.camera_frame.starts_with('/')) out.camera_frame.erase(0, 1);  // ROS1 style
      }
    }
    return true;
  });
  if (positions.empty()) {
    throw std::runtime_error("marker " + std::to_string(id) + " never seen on " + topic + " in " + bag.string());
  }
  out.camera_to_marker = average_pose(positions, orientations);
  out.detections = positions.size();
  return out;
}

}  // namespace bagbridge_eval
