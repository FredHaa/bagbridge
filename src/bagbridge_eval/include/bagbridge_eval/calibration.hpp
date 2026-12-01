#pragma once

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <span>
#include <string>

namespace bagbridge_eval {

/// Average rotation of a set of quaternions (Markley et al., "Averaging Quaternions", 2007):
/// the eigenvector of the largest eigenvalue of sum(q q^T). Unlike averaging components, it is
/// insensitive to the sign ambiguity q ~ -q. The result is normalised with w >= 0.
[[nodiscard]] tf2::Quaternion average_quaternions(std::span<const tf2::Quaternion> quaternions);

/// Pose of a fixed reference marker in the camera frame, averaged over many detections.
[[nodiscard]] tf2::Transform average_pose(std::span<const tf2::Vector3> positions,
                                          std::span<const tf2::Quaternion> orientations);

struct MarkerCalibration {
  tf2::Transform camera_to_marker;  ///< Pose of the marker in the camera frame.
  std::string camera_frame;
  std::size_t detections = 0;
};

/// Averages the pose of marker `id` over all ar_track_alvar_msgs/AlvarMarkers messages on
/// `topic` in a ROS1 bag or rosbag2 (calibrate_marker_plane.py).
[[nodiscard]] MarkerCalibration calibrate_marker(const std::filesystem::path& bag, std::uint32_t id,
                                                 const std::string& topic);

}  // namespace bagbridge_eval
