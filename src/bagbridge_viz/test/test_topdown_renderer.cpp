#include <gtest/gtest.h>

#include "bagbridge_viz/topdown_renderer.hpp"

namespace bagbridge_viz {
namespace {

constexpr std::int64_t kT = 1'000'000'000'000;  // bag time used throughout

geometry_msgs::msg::TransformStamped transform(const std::string& parent, const std::string& child, double x, double y) {
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp.sec = static_cast<std::int32_t>(kT / 1'000'000'000);
  t.header.frame_id = parent;
  t.child_frame_id = child;
  t.transform.translation.x = x;
  t.transform.translation.y = y;
  t.transform.rotation.w = 1.0;
  return t;
}

class RendererTest : public ::testing::Test {
protected:
  RendererTest() {
    view.width = 400;
    view.height = 300;
    view.pixels_per_meter = 20.0;
    view.follow_frame = "";  // static view centred on (0, 0): pixel = (200 + 20x, 150 - 20y)
  }

  static cv::Vec3b at(const cv::Mat& img, double x, double y) {
    return img.at<cv::Vec3b>(static_cast<int>(150 - 20 * y), static_cast<int>(200 + 20 * x));
  }

  ViewOptions view;
};

TEST_F(RendererTest, DrawsMapCellsInTheRightPlace) {
  TopDownRenderer r(view);
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.info.resolution = 1.0F;
  grid.info.width = 4;
  grid.info.height = 4;
  grid.info.origin.position.x = -2.0;
  grid.info.origin.position.y = -2.0;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(16, 0);
  grid.data[3 * 4 + 3] = 100;  // cell (3, 3) covers x, y in [1, 2)
  r.add_grid("/map", grid);
  const auto img = r.render(kT);

  EXPECT_LT(at(img, 1.5, 1.5)[0], 40);    // occupied: dark
  EXPECT_GT(at(img, -1.5, -1.5)[0], 180);  // free: light
  EXPECT_LT(at(img, 5.0, 5.0)[0], 70);    // outside the map: background
}

TEST_F(RendererTest, FollowsRobotThroughTfChainWithRos1StyleFrames) {
  view.follow_frame = "base_link";
  view.follow_smoothing = 1.0;
  TopDownRenderer r(view);
  r.add_transform(transform("/map", "/odom", 3.0, 0.0), false);  // leading slashes, as in ROS1
  r.add_transform(transform("odom", "base_link", 0.0, 2.0), false);
  const auto img = r.render(kT);
  // The robot (at 3, 2) is drawn at the centre of the view.
  const auto c = img.at<cv::Vec3b>(150, 200);
  EXPECT_GT(c[2], 50);
  EXPECT_NE(c, cv::Vec3b(34, 36, 38));
}

TEST_F(RendererTest, DrawsTrackedObjectsAndForgetsStaleOnes) {
  view.stale_after = 1.0;
  TopDownRenderer r(view);
  object_msgs::msg::Objects objs;
  object_msgs::msg::Object o;
  o.header.frame_id = "map";
  o.id = "7";
  object_msgs::msg::PoseWithLabel p;
  p.pose.position.x = -4.0;
  p.pose.position.y = 2.0;
  o.poses.push_back(p);
  objs.objects.push_back(o);
  r.advance(kT);
  r.add_objects("/objects", objs);

  const auto background = at(r.render(kT), 4.0, -2.0);
  EXPECT_NE(at(r.render(kT), -4.0, 2.0), background);
  EXPECT_EQ(at(r.render(kT + 2'000'000'000), -4.0, 2.0), background);
}

TEST_F(RendererTest, ShowsCameraInset) {
  TopDownRenderer r(view);
  r.add_image("/camera", cv::Mat(48, 64, CV_8UC3, cv::Scalar(0, 255, 0)));
  const auto img = r.render(kT);
  EXPECT_EQ(img.at<cv::Vec3b>(30, 360), cv::Vec3b(0, 255, 0));  // top-right corner
}

}  // namespace
}  // namespace bagbridge_viz
