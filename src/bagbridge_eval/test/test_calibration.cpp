#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "bagbridge_eval/calibration.hpp"

namespace bagbridge_eval {
namespace {

tf2::Quaternion yaw(double rad) {
  tf2::Quaternion q;
  q.setRPY(0, 0, rad);
  return q;
}

TEST(Calibration, AveragesSymmetricRotationsToTheMiddle) {
  const std::vector<tf2::Quaternion> qs{yaw(0.5 - 0.1), yaw(0.5 + 0.1), yaw(0.5 - 0.05), yaw(0.5 + 0.05)};
  const auto avg = average_quaternions(qs);
  EXPECT_NEAR(avg.angleShortestPath(yaw(0.5)), 0.0, 1e-9);
}

TEST(Calibration, IsInsensitiveToQuaternionSign) {
  // q and -q are the same rotation; naive component averaging would cancel them out.
  const auto q = yaw(1.0);
  const std::vector<tf2::Quaternion> qs{q, q * -1.0, q, q * -1.0};
  const auto avg = average_quaternions(qs);
  EXPECT_NEAR(avg.angleShortestPath(q), 0.0, 1e-9);
  EXPECT_GE(avg.w(), 0.0);
  EXPECT_NEAR(avg.length(), 1.0, 1e-12);
}

TEST(Calibration, AveragePoseMeansPositions) {
  const std::vector<tf2::Vector3> ps{{1, 2, 3}, {3, 2, 1}};
  const std::vector<tf2::Quaternion> qs{yaw(0.2), yaw(0.2)};
  const auto t = average_pose(ps, qs);
  EXPECT_TRUE(t.getOrigin() == tf2::Vector3(2, 2, 2));
  EXPECT_THROW((void)average_pose({}, {}), std::invalid_argument);
}

}  // namespace
}  // namespace bagbridge_eval
