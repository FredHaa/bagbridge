#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include "bagbridge/core/error.hpp"
#include "bagbridge/core/msg_spec.hpp"
#include "bagbridge/core/type_mapping.hpp"

namespace bagbridge {
namespace {

std::vector<MsgSpec> load_bundle(const std::string& file, const std::string& type) {
  std::ifstream in(std::filesystem::path(BAGBRIDGE_TEST_DATA_DIR) / "ros1" / file);
  std::ostringstream ss;
  ss << in.rdbuf();
  return parse_ros1_bundle(type, ss.str());
}

const MsgSpec& find(const std::vector<MsgSpec>& specs, const std::string& name) {
  return *std::ranges::find(specs, name, &MsgSpec::full_name);
}

TEST(TypeMapping, SnakeCase) {
  EXPECT_EQ(to_snake_case("D"), "d");
  EXPECT_EQ(to_snake_case("K"), "k");
  EXPECT_EQ(to_snake_case("frame_id"), "frame_id");
  EXPECT_EQ(to_snake_case("frameId"), "frame_id");
  EXPECT_EQ(to_snake_case("HTTPStatus"), "http_status");
  EXPECT_EQ(to_snake_case("pose2D"), "pose2_d");
  EXPECT_EQ(to_snake_case("a__b_"), "a_b");
}

TEST(TypeMapping, RenamesAndInterfaceNames) {
  const auto m = TypeMapping::defaults();
  EXPECT_EQ(m.ros2_type("tf/tfMessage"), "tf2_msgs/TFMessage");
  EXPECT_EQ(m.ros2_type("sensor_msgs/Image"), "sensor_msgs/Image");
  EXPECT_EQ(to_ros2_interface_name("sensor_msgs/Image"), "sensor_msgs/msg/Image");
  EXPECT_EQ(to_ros2_interface_name("sensor_msgs/msg/Image"), "sensor_msgs/msg/Image");
}

TEST(TypeMapping, RefusesNamesThatCollideInRos2) {
  const auto fields = parse_msg("p/T", "int32 fooBar\nint32 foo_bar\n", Dialect::Ros1);
  EXPECT_THROW((void)derive_ros2_spec(fields, TypeMapping::defaults()), TypeError);
  const auto constants = parse_msg("p/T", "int32 a=1\nint32 A=2\n", Dialect::Ros1);
  EXPECT_THROW((void)derive_ros2_spec(constants, TypeMapping::defaults()), TypeError);
}

TEST(TypeMapping, DerivesRos2Spec) {
  const auto ros1 = parse_msg("my_msgs/Track",
                              "uint8 STATE_ACTIVE=1\n"
                              "uint8 lost_count=0\n"  // lower-case constant name
                              "Header header\n"
                              "time last_seen\n"
                              "duration age\n"
                              "float64[9] covarianceMatrix\n"
                              "tf/tfMessage transforms\n",
                              Dialect::Ros1);
  const auto ros2 = derive_ros2_spec(ros1, TypeMapping::defaults());
  EXPECT_EQ(ros2.full_name(), "my_msgs/Track");
  EXPECT_EQ(to_msg_text(ros2),
            "uint8 STATE_ACTIVE=1\n"
            "uint8 LOST_COUNT=0\n"
            "std_msgs/Header header\n"
            "builtin_interfaces/Time last_seen\n"
            "builtin_interfaces/Duration age\n"
            "float64[9] covariance_matrix\n"
            "tf2_msgs/TFMessage transforms\n");
}

TEST(TypeMapping, DerivedHeaderMatchesRos2Header) {
  const auto ros1 = parse_msg("std_msgs/Header", "uint32 seq\ntime stamp\nstring frame_id\n", Dialect::Ros1);
  EXPECT_EQ(to_msg_text(derive_ros2_spec(ros1, TypeMapping::defaults())),
            "builtin_interfaces/Time stamp\nstring frame_id\n");
}

TEST(TypeMapping, MergesTheThreeRealObjectMsgsVersions) {
  // Ordered by how many bags use each version, as `bagbridge msggen` does.
  const auto v_new = load_bundle("object_msgs__Objects.0dba313b.msg", "object_msgs/Objects");
  const auto v_old = load_bundle("object_msgs__Objects.5d831bf1.msg", "object_msgs/Objects");
  const auto v_mid = load_bundle("object_msgs__Objects.17559c3c.msg", "object_msgs/Objects");
  const std::vector<MsgSpec> versions{find(v_new, "object_msgs/Object"), find(v_old, "object_msgs/Object"),
                                      find(v_mid, "object_msgs/Object")};
  std::vector<std::string> notes;
  const auto merged = merge_versions(versions, &notes);

  std::vector<std::string> names;
  for (const auto& f : merged.fields) names.push_back(f.name);
  // `keypoints` (only in the old versions) is re-inserted between `twists` and `image`.
  EXPECT_EQ(names, (std::vector<std::string>{"header", "label", "confidence", "id", "meta", "poses", "twists",
                                             "keypoints", "image"}));
  const auto& image = *std::ranges::find(merged.fields, std::string("image"), &Field::name);
  EXPECT_EQ(image.type.complex, "sensor_msgs/CompressedImage");  // the preferred version wins
  const auto& kp = *std::ranges::find(merged.fields, std::string("keypoints"), &Field::name);
  EXPECT_EQ(kp.type.complex, "object_msgs/PointWithLabel");
  EXPECT_EQ(merged.constants.size(), 5U);
  EXPECT_GE(notes.size(), 3U);  // keypoints added; image and keypoints type conflicts
}

}  // namespace
}  // namespace bagbridge
