// End-to-end: write ROS1 bags using the exact message definitions recorded in real bags, convert
// them with bagbridge, then read the result back through rosbag2 and the *real* ROS2 C++ type
// support. If our CDR differed from what the middleware expects in any byte, the typed
// deserialisation (or the byte-identical round trip in verify_bag) would catch it.

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <fstream>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sstream>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "bagbridge/converter.hpp"
#include "bagbridge/core/error.hpp"
#include "bagbridge/core/testing.hpp"
#include "bagbridge/msggen.hpp"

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

void pose(Ros1Buffer& b, double x, double y, double z) { b.put(x).put(y).put(z).put(0.0).put(0.0).put(0.0).put(1.0); }

std::vector<std::byte> tf_message() {
  Ros1Buffer b;
  b.put<std::uint32_t>(1);                                  // transforms[1]
  b.header(5, 100, 250, "map").str("base_link");            // header, child_frame_id
  b.put(1.0).put(2.0).put(3.0).put(0.0).put(0.0).put(0.0).put(1.0);  // translation, rotation
  return b.bytes;
}

std::vector<std::byte> marker_array() {
  Ros1Buffer b;
  b.put<std::uint32_t>(1);
  b.header(1, 100, 0, "map").str("people").put<std::int32_t>(7).put<std::int32_t>(3).put<std::int32_t>(0);
  pose(b, 4.0, 5.0, 0.5);
  b.put(0.4).put(0.4).put(1.8);                              // scale
  b.put(1.0F).put(0.5F).put(0.0F).put(1.0F);                 // color
  b.put<std::int32_t>(-1).put<std::int32_t>(-500'000'000);   // lifetime = -1.5 s
  b.put<std::uint8_t>(1);                                    // frame_locked
  b.put<std::uint32_t>(2).put(0.0).put(0.0).put(0.0).put(1.0).put(1.0).put(1.0);  // points
  b.put<std::uint32_t>(0);                                   // colors
  b.str("person 7").str("package://mesh.dae").put<std::uint8_t>(1);
  return b.bytes;
}

std::vector<std::byte> camera_info() {
  Ros1Buffer b;
  b.header(2, 100, 0, "camera").put<std::uint32_t>(480).put<std::uint32_t>(640).str("plumb_bob");
  b.put<std::uint32_t>(5);
  for (int i = 0; i < 5; ++i) b.put(0.1 * i);                // D
  for (int i = 0; i < 9 + 9 + 12; ++i) b.put(static_cast<double>(i));  // K, R, P
  b.put<std::uint32_t>(1).put<std::uint32_t>(2);             // binning
  b.put<std::uint32_t>(10).put<std::uint32_t>(20).put<std::uint32_t>(30).put<std::uint32_t>(40).put<std::uint8_t>(1);
  return b.bytes;
}

std::vector<std::byte> image() {
  Ros1Buffer b;
  b.header(3, 100, 0, "camera").put<std::uint32_t>(2).put<std::uint32_t>(3).str("rgb8").put<std::uint8_t>(0);
  b.put<std::uint32_t>(9).put<std::uint32_t>(18);
  for (int i = 0; i < 18; ++i) b.put(static_cast<std::uint8_t>(i));
  return b.bytes;
}

std::vector<std::byte> occupancy_grid() {
  Ros1Buffer b;
  b.header(0, 99, 0, "map").time(99, 1).put(0.05F).put<std::uint32_t>(2).put<std::uint32_t>(2);
  pose(b, -10.0, -10.0, 0.0);
  b.put<std::uint32_t>(4).put<std::int8_t>(0).put<std::int8_t>(100).put<std::int8_t>(-1).put<std::int8_t>(50);
  return b.bytes;
}

std::vector<std::byte> objects() {
  // object_msgs/Objects, newest version recorded in the bags (has no ROS2 package).
  // Note: unlike older versions, this one has no top-level header.
  Ros1Buffer b;
  b.put<std::uint32_t>(1);
  b.header(0, 100, 0, "map").put<std::uint16_t>(0).put(0.75F).str("track-3").put<std::uint32_t>(1).str("meta");
  b.put<std::uint32_t>(1).str("center");
  pose(b, 1.0, 2.0, 0.0);
  b.put<std::uint32_t>(1).str("velocity").put(0.5).put(0.0).put(0.0).put(0.0).put(0.0).put(0.1);
  b.header(0, 0, 0, "").str("jpeg").put<std::uint32_t>(2).put<std::uint8_t>(0xff).put<std::uint8_t>(0xd8);
  return b.bytes;
}

template <typename T>
T deserialize(const rosbag2_storage::SerializedBagMessage& m) {
  T msg;
  const rclcpp::SerializedMessage s(*m.serialized_data);
  rclcpp::Serialization<T>().deserialize_message(&s, &msg);
  return msg;
}

class ConvertTest : public ::testing::Test {
protected:
  void SetUp() override {
    BagWriter w;
    const auto tf = w.add_connection({"/tf", "tf2_msgs/TFMessage", real_definition("tf2_msgs__TFMessage.msg")});
    const auto markers = w.add_connection({"/markers", "visualization_msgs/MarkerArray",
                                           real_definition("visualization_msgs__MarkerArray.msg")});
    const auto info = w.add_connection({"/camera/info", "sensor_msgs/CameraInfo", real_definition("sensor_msgs__CameraInfo.msg")});
    const auto img = w.add_connection({"/camera/image", "sensor_msgs/Image", real_definition("sensor_msgs__Image.msg")});
    const auto map = w.add_connection({"/map", "nav_msgs/OccupancyGrid", real_definition("nav_msgs__OccupancyGrid.msg"), true});
    const auto objs = w.add_connection({"/objects", "object_msgs/Objects", real_definition("object_msgs__Objects.0dba313b.msg")});
    w.write(map, {99, 0}, occupancy_grid());
    w.write(tf, {100, 0}, tf_message());
    w.write(markers, {100, 1}, marker_array());
    w.write(info, {100, 2}, camera_info());
    w.write(img, {100, 3}, image());
    w.write(objs, {100, 4}, objects());
    w.save(dir_ / "in.bag");
  }

  TempDir dir_;
};

TEST_F(ConvertTest, ConvertedMessagesDeserializeWithRealTypeSupport) {
  ConvertOptions opts;
  const auto r = convert_bag(dir_ / "in.bag", dir_ / "out", opts);
  ASSERT_TRUE(r.skipped.empty()) << r.skipped.front().second;
  EXPECT_EQ(r.messages, 6U);
  EXPECT_EQ(r.failed, 0U) << [&] {
    std::string e;
    for (const auto& t : r.topics) if (t.failed > 0) e += t.topic + ": " + t.first_error + "\n";
    return e;
  }();

  rosbag2_cpp::Reader reader;
  reader.open((dir_ / "out").string());
  std::map<std::string, rosbag2_storage::TopicMetadata> topics;
  for (const auto& t : reader.get_all_topics_and_types()) topics[t.name] = t;
  EXPECT_EQ(topics.at("/markers").type, "visualization_msgs/msg/MarkerArray");
  EXPECT_EQ(topics.at("/objects").type, "object_msgs/msg/Objects");
  // Latched ROS1 topic -> transient local, so late subscribers still get the map.
  ASSERT_EQ(topics.at("/map").offered_qos_profiles.size(), 1U);
  EXPECT_EQ(topics.at("/map").offered_qos_profiles[0].durability(), rclcpp::DurabilityPolicy::TransientLocal);
  EXPECT_EQ(topics.at("/tf").offered_qos_profiles[0].durability(), rclcpp::DurabilityPolicy::Volatile);

  std::map<std::string, std::shared_ptr<rosbag2_storage::SerializedBagMessage>> msgs;
  while (reader.has_next()) {
    auto m = reader.read_next();
    msgs[m->topic_name] = m;
  }

  const auto tf = deserialize<tf2_msgs::msg::TFMessage>(*msgs.at("/tf"));
  ASSERT_EQ(tf.transforms.size(), 1U);
  EXPECT_EQ(tf.transforms[0].header.stamp.sec, 100);
  EXPECT_EQ(tf.transforms[0].header.stamp.nanosec, 250U);
  EXPECT_EQ(tf.transforms[0].header.frame_id, "map");
  EXPECT_EQ(tf.transforms[0].child_frame_id, "base_link");
  EXPECT_EQ(tf.transforms[0].transform.translation.z, 3.0);
  EXPECT_EQ(tf.transforms[0].transform.rotation.w, 1.0);
  EXPECT_EQ(msgs.at("/tf")->recv_timestamp, 100'000'000'000);

  const auto ma = deserialize<visualization_msgs::msg::MarkerArray>(*msgs.at("/markers"));
  ASSERT_EQ(ma.markers.size(), 1U);
  const auto& m = ma.markers[0];
  EXPECT_EQ(m.ns, "people");
  EXPECT_EQ(m.id, 7);
  EXPECT_EQ(m.type, visualization_msgs::msg::Marker::CYLINDER);
  EXPECT_EQ(m.pose.position.y, 5.0);
  EXPECT_EQ(m.scale.z, 1.8);
  EXPECT_FLOAT_EQ(m.color.g, 0.5F);
  EXPECT_EQ(m.lifetime.sec, -2);  // -1.5 s normalised
  EXPECT_EQ(m.lifetime.nanosec, 500'000'000U);
  EXPECT_TRUE(m.frame_locked);
  ASSERT_EQ(m.points.size(), 2U);
  EXPECT_EQ(m.points[1].x, 1.0);
  EXPECT_TRUE(m.texture_resource.empty());  // ROS2-only fields defaulted...
  EXPECT_TRUE(m.uv_coordinates.empty());
  EXPECT_EQ(m.text, "person 7");             // ...and the ROS1 fields after them still line up
  EXPECT_EQ(m.mesh_resource, "package://mesh.dae");
  EXPECT_TRUE(m.mesh_use_embedded_materials);

  const auto ci = deserialize<sensor_msgs::msg::CameraInfo>(*msgs.at("/camera/info"));
  EXPECT_EQ(ci.width, 640U);
  EXPECT_EQ(ci.distortion_model, "plumb_bob");
  ASSERT_EQ(ci.d.size(), 5U);  // ROS1 `D` -> ROS2 `d`
  EXPECT_DOUBLE_EQ(ci.d[4], 0.4);
  EXPECT_EQ(ci.k[8], 8.0);
  EXPECT_EQ(ci.p[11], 29.0);
  EXPECT_EQ(ci.roi.width, 40U);
  EXPECT_TRUE(ci.roi.do_rectify);

  const auto im = deserialize<sensor_msgs::msg::Image>(*msgs.at("/camera/image"));
  EXPECT_EQ(im.encoding, "rgb8");
  ASSERT_EQ(im.data.size(), 18U);
  EXPECT_EQ(im.data[17], 17);

  const auto grid = deserialize<nav_msgs::msg::OccupancyGrid>(*msgs.at("/map"));
  EXPECT_EQ(grid.info.map_load_time.nanosec, 1U);
  EXPECT_FLOAT_EQ(grid.info.resolution, 0.05F);
  EXPECT_EQ(grid.info.origin.position.x, -10.0);
  EXPECT_EQ(grid.data, (std::vector<std::int8_t>{0, 100, -1, 50}));
}

TEST_F(ConvertTest, VerifyRoundTripsEveryInstalledTypeByteForByte) {
  ASSERT_NO_THROW(convert_bag(dir_ / "in.bag", dir_ / "out", {}));
  for (const auto& t : verify_bag(dir_ / "out")) {
    // Custom type: has type support only if the generated object_msgs package is built.
    if (t.topic == "/objects" && t.error.find("type support not available") != std::string::npos) continue;
    EXPECT_TRUE(t.error.empty()) << t.topic << ": " << t.error;
    EXPECT_EQ(t.deserialized, t.messages) << t.topic;
    EXPECT_EQ(t.byte_identical, t.messages) << t.topic;
  }
}

TEST_F(ConvertTest, FiltersRenamesAndRefusesToOverwrite) {
  ConvertOptions opts;
  opts.session.filter.add_include("/camera/.*");
  opts.session.filter.add_exclude(".*/info");
  opts.session.renames["/camera/image"] = "/front/image_raw";
  const auto r = convert_bag(dir_ / "in.bag", dir_ / "out", opts);
  ASSERT_EQ(r.topics.size(), 1U);
  EXPECT_EQ(r.topics[0].topic, "/front/image_raw");
  EXPECT_THROW(convert_bag(dir_ / "in.bag", dir_ / "out", opts), Error);
  opts.overwrite = true;
  EXPECT_NO_THROW(convert_bag(dir_ / "in.bag", dir_ / "out", opts));
}

TEST_F(ConvertTest, MsggenWritesBuildableInterfacePackage) {
  // Only count the distro's own packages as available, not a workspace that may already
  // contain the generated object_msgs.
  MsgGenOptions mo;
  mo.use_installed_interfaces = false;
  mo.msg_dirs = {ament_index_cpp::get_package_share_path("std_msgs").parent_path()};
  const auto r = generate_interface_packages({dir_ / "in.bag"}, dir_ / "src", mo);
  ASSERT_EQ(r.packages.size(), 1U);  // only object_msgs lacks a ROS2 port
  const auto& pkg = r.packages[0];
  EXPECT_EQ(pkg.name, "object_msgs");
  EXPECT_EQ(pkg.types, (std::vector<std::string>{"Object", "Objects", "PoseWithLabel", "TwistWithLabel"}));
  EXPECT_TRUE(pkg.dependencies.contains("sensor_msgs"));
  EXPECT_TRUE(std::filesystem::exists(pkg.path / "CMakeLists.txt"));
  std::ifstream in(pkg.path / "msg" / "Object.msg");
  std::ostringstream ss;
  ss << in.rdbuf();
  EXPECT_NE(ss.str().find("uint8 HUMAN=0"), std::string::npos);
  EXPECT_NE(ss.str().find("std_msgs/Header header"), std::string::npos);
  EXPECT_NE(ss.str().find("sensor_msgs/CompressedImage image"), std::string::npos);
  EXPECT_THROW((void)generate_interface_packages({dir_ / "in.bag"}, dir_ / "src", mo), Error);
}

}  // namespace
}  // namespace bagbridge
