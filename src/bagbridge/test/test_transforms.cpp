// Conversion-time transforms: a ROS1 bag with colour, depth, a point cloud and a 10 Hz topic,
// converted with transforms and read back through rosbag2, the ROS 2 type support and OpenCV.

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <array>
#include <cmath>
#include <functional>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sstream>

#include "bagbridge/converter.hpp"
#include "bagbridge/core/testing.hpp"
#include "bagbridge/transforms.hpp"

namespace bagbridge {
namespace {

using test::BagWriter;
using test::Ros1Buffer;
using test::TempDir;

std::string real_definition(const std::string& file) {
  const auto dir = std::filesystem::path(ament_index_cpp::get_package_share_path("bagbridge_core")) / "test_data/ros1";
  std::ifstream in(dir / file);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::vector<std::byte> image(std::uint32_t w, std::uint32_t h, const std::string& encoding, std::uint32_t bpp,
                             const std::function<void(std::vector<std::uint8_t>&)>& fill) {
  std::vector<std::uint8_t> pixels(static_cast<std::size_t>(w) * h * bpp);
  fill(pixels);
  Ros1Buffer b;
  b.header(1, 100, 0, "camera").put(h).put(w).str(encoding).put<std::uint8_t>(0).put(w * bpp);
  b.put(static_cast<std::uint32_t>(pixels.size()));
  for (const auto p : pixels) b.put(p);
  return b.bytes;
}

std::vector<std::byte> cloud(const std::vector<std::array<float, 3>>& points) {
  Ros1Buffer b;
  b.header(1, 100, 0, "camera").put<std::uint32_t>(1).put(static_cast<std::uint32_t>(points.size()));
  b.put<std::uint32_t>(4);  // fields x, y, z (float32) and an rgb word
  const std::array<std::string, 4> names{"x", "y", "z", "rgb"};
  for (std::uint32_t i = 0; i < 4; ++i) b.str(names.at(i)).put(i * 4).put<std::uint8_t>(7).put<std::uint32_t>(1);
  b.put<std::uint8_t>(0).put<std::uint32_t>(16).put(static_cast<std::uint32_t>(points.size() * 16));
  b.put(static_cast<std::uint32_t>(points.size() * 16));
  float id = 0;
  for (const auto& p : points) b.put(p[0]).put(p[1]).put(p[2]).put(id++);
  b.put<std::uint8_t>(0);  // is_dense
  return b.bytes;
}

/// Works for std::vector (Jazzy) and rosidl::Buffer (Lyrical) message fields.
template <typename Bytes>
cv::Mat decode_image(const Bytes& data, std::size_t skip, int flags) {
  const std::vector<std::uint8_t> bytes(data.begin() + static_cast<std::ptrdiff_t>(skip), data.end());
  return cv::imdecode(bytes, flags);
}

template <typename Msg>
Msg decode(const rosbag2_storage::SerializedBagMessage& m) {
  Msg msg;
  const rclcpp::SerializedMessage sm(*m.serialized_data);
  rclcpp::Serialization<Msg>().deserialize_message(&sm, &msg);
  return msg;
}

TEST(TransformSpec, ParsesAndValidates) {
  EXPECT_NO_THROW(TransformSpec::parse("jpeg"));
  EXPECT_NO_THROW(TransformSpec::parse("jpeg=75@/camera/.*"));
  EXPECT_NO_THROW(TransformSpec::parse("png=9"));
  EXPECT_NO_THROW(TransformSpec::parse("voxel=0.05"));
  EXPECT_NO_THROW(TransformSpec::parse("throttle=2.5@/tf"));
  EXPECT_THROW(TransformSpec::parse("gzip"), std::invalid_argument);
  EXPECT_THROW(TransformSpec::parse("jpeg=0"), std::invalid_argument);
  EXPECT_THROW(TransformSpec::parse("jpeg=high"), std::invalid_argument);
  EXPECT_THROW(TransformSpec::parse("voxel"), std::invalid_argument);
  EXPECT_THROW(TransformSpec::parse("throttle=-1"), std::invalid_argument);
  EXPECT_THROW(TransformSpec::parse("throttle=1@("), std::invalid_argument);
}

TEST(TransformSpec, ChoosesByTypeEncodingAndTopic) {
  const std::vector specs{TransformSpec::parse("jpeg"), TransformSpec::parse("png"),
                          TransformSpec::parse("throttle=1@/cam/.*")};
  const auto color = TopicPipeline::build(specs, {"/cam/color", "sensor_msgs/msg/Image", "rgb8"});
  ASSERT_TRUE(color);
  EXPECT_EQ(color->output().topic, "/cam/color/compressed");
  EXPECT_EQ(color->describe(), "jpeg quality 90, throttle 1 Hz");  // png no longer applies after jpeg

  const auto depth = TopicPipeline::build(specs, {"/depth", "sensor_msgs/msg/Image", "16UC1"});
  ASSERT_TRUE(depth);
  EXPECT_EQ(depth->output().topic, "/depth/compressedDepth");
  EXPECT_EQ(depth->output().type, "sensor_msgs/msg/CompressedImage");

  EXPECT_FALSE(TopicPipeline::build(specs, {"/float_depth", "sensor_msgs/msg/Image", "32FC1"}));
  EXPECT_FALSE(TopicPipeline::build(specs, {"/tf", "tf2_msgs/msg/TFMessage", ""}));
}

TEST(ConvertTransforms, CompressesImagesThinsCloudsAndThrottles) {
  TempDir dir;
  BagWriter w;
  const auto image_def = real_definition("sensor_msgs__Image.msg");
  const auto color = w.add_connection({"/cam/color/image_raw", "sensor_msgs/Image", image_def});
  const auto depth = w.add_connection({"/cam/depth/image_raw", "sensor_msgs/Image", image_def});
  const auto points = w.add_connection({"/cam/points", "sensor_msgs/PointCloud2", real_definition("sensor_msgs__PointCloud2.msg")});
  const auto chatter = w.add_connection({"/chatter", "std_msgs/String", "string data\n"});

  w.write(color, {100, 0}, image(32, 16, "rgb8", 3, [](auto& px) {
            for (std::size_t i = 0; i < px.size(); i += 3) px[i] = 200, px[i + 1] = 40, px[i + 2] = 10;
          }));
  w.write(depth, {100, 0}, image(8, 4, "16UC1", 2, [](auto& px) {
            for (std::size_t i = 0; i < px.size(); i += 2) {
              const auto v = static_cast<std::uint16_t>(500 + i * 37);  // millimetres, all different
              std::memcpy(&px[i], &v, 2);
            }
          }));
  const float nan = std::numeric_limits<float>::quiet_NaN();
  w.write(points, {100, 0}, cloud({{0.01F, 0.01F, 1.0F}, {0.02F, 0.03F, 1.04F}, {nan, 0, 0}, {0.5F, 0.0F, 1.0F},
                                   {0.04F, 0.0F, 1.01F}}));
  for (std::uint32_t i = 0; i < 10; ++i) w.write(chatter, {100, i * 100'000'000}, Ros1Buffer().str("hi").bytes);
  w.save(dir / "in.bag");

  ConvertOptions o;
  for (const auto* t : {"jpeg=95", "png", "voxel=0.1", "throttle=2@/chatter"}) o.transforms.push_back(TransformSpec::parse(t));
  const auto r = convert_bag(dir / "in.bag", dir / "out", o);
  EXPECT_EQ(r.failed, 0U);

  std::map<std::string, std::string> types;
  std::map<std::string, std::vector<std::shared_ptr<rosbag2_storage::SerializedBagMessage>>> msgs;
  rosbag2_cpp::Reader reader;
  reader.open((dir / "out").string());
  for (const auto& t : reader.get_all_topics_and_types()) types[t.name] = t.type;
  while (reader.has_next()) {
    auto m = reader.read_next();
    msgs[m->topic_name].push_back(m);
  }
  EXPECT_EQ(types, (std::map<std::string, std::string>{
                       {"/cam/color/image_raw/compressed", "sensor_msgs/msg/CompressedImage"},
                       {"/cam/depth/image_raw/compressedDepth", "sensor_msgs/msg/CompressedImage"},
                       {"/cam/points", "sensor_msgs/msg/PointCloud2"},
                       {"/chatter", "std_msgs/msg/String"}}));

  // Colour: a JPEG in compressed_image_transport's format; OpenCV decodes it to BGR.
  ASSERT_EQ(msgs["/cam/color/image_raw/compressed"].size(), 1U);
  const auto jpeg = decode<sensor_msgs::msg::CompressedImage>(*msgs["/cam/color/image_raw/compressed"][0]);
  EXPECT_EQ(jpeg.format, "rgb8; jpeg compressed bgr8");
  EXPECT_EQ(jpeg.header.frame_id, "camera");
  const cv::Mat bgr = decode_image(jpeg.data, 0, cv::IMREAD_COLOR);
  ASSERT_EQ(bgr.size(), cv::Size(32, 16));
  const auto px = bgr.at<cv::Vec3b>(8, 16);
  EXPECT_NEAR(px[2], 200, 3);  // R
  EXPECT_NEAR(px[1], 40, 3);   // G
  EXPECT_NEAR(px[0], 10, 3);   // B

  // Depth: lossless, behind compressedDepth's 12-byte header.
  ASSERT_EQ(msgs["/cam/depth/image_raw/compressedDepth"].size(), 1U);
  const auto png = decode<sensor_msgs::msg::CompressedImage>(*msgs["/cam/depth/image_raw/compressedDepth"][0]);
  EXPECT_EQ(png.format, "16UC1; compressedDepth png");
  const cv::Mat d = decode_image(png.data, 12, cv::IMREAD_UNCHANGED);
  ASSERT_EQ(d.type(), CV_16UC1);
  ASSERT_EQ(d.size(), cv::Size(8, 4));
  for (int i = 0; i < 32; ++i) EXPECT_EQ(d.at<std::uint16_t>(i / 8, i % 8), 500 + i * 2 * 37);

  // Cloud: the three points near (0, 0, 1) share a 10 cm voxel, the NaN is gone.
  const auto pc = decode<sensor_msgs::msg::PointCloud2>(*msgs["/cam/points"][0]);
  EXPECT_EQ(pc.height, 1U);
  ASSERT_EQ(pc.width, 2U);
  EXPECT_EQ(pc.row_step, 32U);
  EXPECT_TRUE(pc.is_dense);
  float first_id = -1;
  float second_x = 0;
  std::memcpy(&first_id, pc.data.data() + 12, 4);
  std::memcpy(&second_x, pc.data.data() + 16, 4);
  EXPECT_EQ(first_id, 0.0F) << "keeps the first point of a voxel";
  EXPECT_FLOAT_EQ(second_x, 0.5F);

  // Throttled to 2 Hz: t = 0.0 and 0.5 of 0.0, 0.1, ..., 0.9.
  ASSERT_EQ(msgs["/chatter"].size(), 2U);
  EXPECT_EQ(msgs["/chatter"][1]->recv_timestamp - msgs["/chatter"][0]->recv_timestamp, 500'000'000);
  const auto chatter_stats = std::ranges::find_if(r.topics, [](const auto& t) { return t.topic == "/chatter"; });
  ASSERT_NE(chatter_stats, r.topics.end());
  EXPECT_EQ(chatter_stats->dropped, 8U);

  // The transformed topics are as valid to the middleware as the translated ones.
  for (const auto& v : verify_bag(dir / "out")) {
    EXPECT_EQ(v.deserialized, v.messages) << v.topic << ": " << v.error;
    EXPECT_EQ(v.byte_identical, v.messages) << v.topic;
  }
}

}  // namespace
}  // namespace bagbridge
