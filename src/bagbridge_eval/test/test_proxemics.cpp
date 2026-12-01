#include <gtest/gtest.h>

#include <cmath>

#include "bagbridge_eval/proxemics.hpp"

namespace bagbridge_eval {
namespace {

/// Robot (marker 2) drives along x at `robot_speed`; a person (marker 6) walks along y at
/// `person_speed` and passes, at t = 3 s, `offset` metres beside where the robot is then.
/// With a static robot the closest approach is exactly `offset`.
ProxemicsTrial crossing(const std::string& name, bool ours, double robot_speed, double person_speed, double offset,
                        bool legacy = false) {
  ProxemicsSetup setup;
  ProxemicsTrial t(name, ours, setup, legacy);
  for (int k = 0; k < 60; ++k) {
    const double s = k * 0.1;
    t.add_frame(1000.0 + s, {{2, {robot_speed * s, 0.0}}, {6, {robot_speed * 3.0 + offset, person_speed * (s - 3.0)}}});
  }
  return t;
}

TEST(Proxemics, DistancesAndClosestApproach) {
  const auto t = crossing("t", true, 0.0, 1.0, 0.5);
  ASSERT_EQ(t.distances().size(), 1U);
  EXPECT_EQ(t.distances()[0].first, 6U);
  EXPECT_EQ(t.distances()[0].second.size(), 60U);
  EXPECT_NEAR(t.min_distance(), 0.5, 1e-9);
  EXPECT_NEAR(t.person_speed(), 1.0, 1e-9);
}

TEST(Proxemics, FramesWithoutRobotOrPersonAreIgnored) {
  ProxemicsSetup setup;
  ProxemicsTrial t("t", true, setup);
  t.add_frame(1.0, {{2, {0, 0}}});           // robot only
  t.add_frame(2.0, {{6, {1, 0}}, {5, {2, 0}}});  // no robot
  EXPECT_TRUE(t.stamps().empty());
  EXPECT_EQ(t.min_distance(), 10.0);  // the original's "nothing came closer" value
}

TEST(Proxemics, LegacySpeedsIncludeTheRobot) {
  const auto t = crossing("t", true, 0.5, 1.0, 0.0, /*legacy=*/true);
  ASSERT_EQ(t.legacy_speeds().size(), 2U);  // robot and person, in first-seen order
  EXPECT_EQ(t.legacy_speeds()[0].first, 2U);
  EXPECT_NEAR(t.legacy_speeds()[0].second.front(), 0.5, 1e-9);
  EXPECT_NEAR(t.legacy_speeds()[1].second.front(), 1.0, 1e-9);
}

TEST(Proxemics, SummaryGroupsByMethodAndSpeed) {
  ProxemicsSetup setup;
  std::vector<ProxemicsTrial> trials;
  // CASN keeps its distance, SNL comes close; person speeds 0.3 .. 1.2 m/s.
  for (int i = 0; i < 6; ++i) {
    trials.push_back(crossing("ours" + std::to_string(i), true, 0.0, 0.3 + 0.15 * i, 1.5));
    trials.push_back(crossing("theirs" + std::to_string(i), false, 0.0, 0.3 + 0.15 * i, 0.3));
  }
  const auto s = summarize(trials, setup, false);
  EXPECT_EQ(s.ours[3].trials, 6U);
  EXPECT_EQ(s.ours[0].trials, 2U);  // int(6 * 0.34)
  EXPECT_EQ(s.ours[1].trials, 2U);  // int(6 * 0.67) - 2
  EXPECT_EQ(s.ours[2].trials, 2U);
  EXPECT_LT(s.ours[0].mean_speed, s.ours[2].mean_speed);
  EXPECT_EQ(s.ours[3].personal_violations, 0U);
  EXPECT_EQ(s.theirs[3].personal_violations, 6U);
  EXPECT_EQ(s.theirs[3].intimate_violations, 6U);
  EXPECT_EQ(s.ours_slowest_speeds.size(), 2U);

  // Legacy pairing ranks by misaligned speeds, but the "all trials" row is identical.
  std::vector<ProxemicsTrial> legacy;
  for (int i = 0; i < 6; ++i) {
    legacy.push_back(crossing("ours" + std::to_string(i), true, 0.0, 0.3 + 0.15 * i, 1.5, true));
    legacy.push_back(crossing("theirs" + std::to_string(i), false, 0.0, 0.3 + 0.15 * i, 0.3, true));
  }
  const auto l = summarize(legacy, setup, true);
  EXPECT_DOUBLE_EQ(l.ours[3].mean_min_distance, s.ours[3].mean_min_distance);
  EXPECT_EQ(l.theirs[3].personal_violations, s.theirs[3].personal_violations);
}

}  // namespace
}  // namespace bagbridge_eval
