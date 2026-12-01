#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>

#include "bagbridge/core/error.hpp"
#include "bagbridge/core/msg_spec.hpp"

namespace bagbridge {
namespace {

std::string fixture(const std::string& name) {
  std::ifstream in(std::filesystem::path(BAGBRIDGE_TEST_DATA_DIR) / "ros1" / name);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

TEST(MsgSpec, ParsesRos1FieldsCommentsAndConstants) {
  const auto spec = parse_msg("my_pkg/Thing",
                              "# leading comment\n"
                              "Header header   # trailing comment\n"
                              "uint8 KIND_A=1\n"
                              "string GREETING=hello # not a comment in ROS1\n"
                              "float64[9] K\n"
                              "Other[] others\n"
                              "geometry_msgs/Point p\n"
                              "byte b\n"
                              "char c\n"
                              "time t\n"
                              "duration d\n",
                              Dialect::Ros1);
  EXPECT_EQ(spec.full_name(), "my_pkg/Thing");
  ASSERT_EQ(spec.fields.size(), 8U);
  EXPECT_EQ(spec.fields[0].type.complex, "std_msgs/Header");
  EXPECT_EQ(spec.fields[1].name, "K");
  EXPECT_EQ(spec.fields[1].type.array, TypeRef::Array::Fixed);
  EXPECT_EQ(spec.fields[1].type.array_size, 9U);
  EXPECT_EQ(spec.fields[2].type.complex, "my_pkg/Other");
  EXPECT_EQ(spec.fields[2].type.array, TypeRef::Array::Unbounded);
  EXPECT_EQ(spec.fields[3].type.complex, "geometry_msgs/Point");
  EXPECT_EQ(spec.fields[4].type.prim, Prim::Int8);   // ROS1 byte == int8
  EXPECT_EQ(spec.fields[5].type.prim, Prim::UInt8);  // ROS1 char == uint8
  EXPECT_EQ(spec.fields[6].type.prim, Prim::Time);
  EXPECT_EQ(spec.fields[7].type.prim, Prim::Duration);

  ASSERT_EQ(spec.constants.size(), 2U);
  EXPECT_EQ(spec.constants[0].name, "KIND_A");
  EXPECT_EQ(spec.constants[0].value, "1");
  EXPECT_EQ(spec.constants[1].value, "hello # not a comment in ROS1");
}

TEST(MsgSpec, ParsesRos2BoundsDefaultsAndQuotedConstants) {
  const auto spec = parse_msg("pkg/msg/T",
                              "string<=8 name \"a # b\"  # comment\n"
                              "int32[<=3] small [1, 2]\n"
                              "string NAME=\"x=y\"\n"
                              "byte octet\n"
                              "builtin_interfaces/Time stamp\n",
                              Dialect::Ros2);
  EXPECT_EQ(spec.full_name(), "pkg/T");
  ASSERT_EQ(spec.fields.size(), 4U);
  EXPECT_EQ(spec.fields[0].type.string_bound, 8U);
  EXPECT_EQ(spec.fields[0].default_value, "\"a # b\"");
  EXPECT_EQ(spec.fields[1].type.array, TypeRef::Array::Bounded);
  EXPECT_EQ(spec.fields[1].type.array_size, 3U);
  EXPECT_EQ(spec.fields[1].default_value, "[1, 2]");
  EXPECT_EQ(spec.fields[2].type.prim, Prim::UInt8);  // ROS2 byte is unsigned
  EXPECT_EQ(spec.fields[3].type.complex, "builtin_interfaces/Time");
  ASSERT_EQ(spec.constants.size(), 1U);
  EXPECT_EQ(spec.constants[0].value, "x=y");
}

TEST(MsgSpec, RejectsMalformedDefinitions) {
  EXPECT_THROW((void)parse_msg("p/T", "int32\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int32[x] a\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int32[<=2] a\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int32 a 5\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "wstring w\n", Dialect::Ros2), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int32[] A=1\n", Dialect::Ros1), FormatError);
}

// Found by fuzz_msg_parser: definitions that genmsg/rosidl reject used to parse, and msggen then
// wrote interface packages that do not build.
TEST(MsgSpec, RejectsWhatRosToolsReject) {
  EXPECT_THROW((void)parse_msg("p/T", "int32 a|b\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int32 _a\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "we!rd w\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "p/q/r x\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", std::string("p/T\0x x\n", 8), Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int32 a\nfloat64 a\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int32 A=1\nint32 A=2\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "uint8 A=256\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "int8 A=-129\n", Dialect::Ros2), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "float64 A=1.5x\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/T", "bool A=yes\n", Dialect::Ros1), FormatError);
  EXPECT_THROW((void)parse_msg("p/1T", "int32 a\n", Dialect::Ros1), FormatError);

  const auto ok = parse_msg("p/T", "uint8 A=255\nint8 B=-128\nint64 C=+7\nfloat32 D=-1.5e-3\nbool E=True\n"
                                   "string S=anything # goes\n",
                            Dialect::Ros1);
  EXPECT_EQ(ok.constants.size(), 6U);
  EXPECT_EQ(ok.constants[5].value, "anything # goes");
}

TEST(MsgSpec, TypeRefRoundTripsToText) {
  const auto spec = parse_msg("p/T", "string<=4[<=2] a\nfloat64[3] b\np/U[] c\n", Dialect::Ros2);
  EXPECT_EQ(spec.fields[0].type.str(), "string<=4[<=2]");
  EXPECT_EQ(spec.fields[1].type.str(), "float64[3]");
  EXPECT_EQ(spec.fields[2].type.str(), "p/U[]");
  EXPECT_EQ(to_msg_text(spec), "string<=4[<=2] a\nfloat64[3] b\np/U[] c\n");
}

TEST(MsgSpec, SplitsRealRos1BundleFromBag) {
  const auto specs = parse_ros1_bundle("visualization_msgs/MarkerArray", fixture("visualization_msgs__MarkerArray.msg"));
  std::vector<std::string> names;
  for (const auto& s : specs) names.push_back(s.full_name());
  ASSERT_FALSE(names.empty());
  EXPECT_EQ(names[0], "visualization_msgs/MarkerArray");
  EXPECT_NE(std::ranges::find(names, "visualization_msgs/Marker"), names.end());
  EXPECT_NE(std::ranges::find(names, "std_msgs/Header"), names.end());
  EXPECT_NE(std::ranges::find(names, "std_msgs/ColorRGBA"), names.end());

  const auto& marker = *std::ranges::find(specs, std::string("visualization_msgs/Marker"), &MsgSpec::full_name);
  // Constants like ARROW=0 are parsed, and Pose resolves to geometry_msgs inside geometry_msgs.
  EXPECT_FALSE(marker.constants.empty());
  const auto& pose = *std::ranges::find(specs, std::string("geometry_msgs/Pose"), &MsgSpec::full_name);
  EXPECT_EQ(pose.fields[0].type.complex, "geometry_msgs/Point");
}

TEST(MsgSpec, EveryRealFixtureParses) {
  for (const auto& entry : std::filesystem::directory_iterator(std::filesystem::path(BAGBRIDGE_TEST_DATA_DIR) / "ros1")) {
    auto stem = entry.path().stem().string();
    stem = stem.substr(0, stem.find('.'));
    const auto type = stem.replace(stem.find("__"), 2, "/");
    std::ifstream in(entry.path());
    std::ostringstream ss;
    ss << in.rdbuf();
    EXPECT_NO_THROW((void)parse_ros1_bundle(type, ss.str())) << entry.path();
  }
}

TEST(SpecRegistry, LoadsLazilyAndCachesMisses) {
  SpecRegistry reg(Dialect::Ros2);
  int calls = 0;
  reg.add_loader([&](std::string_view pkg, std::string_view type) -> std::optional<std::string> {
    ++calls;
    if (pkg == "p" && type == "A") return "int32 x\n";
    return std::nullopt;
  });
  ASSERT_NE(reg.find("p/msg/A"), nullptr);
  EXPECT_EQ(reg.find("p/A")->fields[0].name, "x");
  EXPECT_EQ(reg.find("p/B"), nullptr);
  EXPECT_EQ(reg.find("p/B"), nullptr);
  EXPECT_EQ(calls, 2);  // one hit, one miss; both cached
  EXPECT_THROW((void)reg.get("p/C"), TypeError);
}

TEST(SpecRegistry, EncodesRos2msgBundleDepthFirst) {
  SpecRegistry reg(Dialect::Ros2);
  reg.add(parse_msg("p/Outer", "p/Inner a\nbuiltin_interfaces/Time t\np/Inner b\n", Dialect::Ros2));
  reg.add(parse_msg("p/Inner", "int8 v\n", Dialect::Ros2));
  add_builtin_interfaces(reg);
  const auto text = encode_ros2msg_bundle(reg, "p/Outer");
  const auto inner = text.find("MSG: p/msg/Inner");
  const auto time = text.find("MSG: builtin_interfaces/msg/Time");
  EXPECT_EQ(text.rfind("p/Inner a", 0), 0U);
  ASSERT_NE(inner, std::string::npos);
  ASSERT_NE(time, std::string::npos);
  EXPECT_LT(inner, time);
  EXPECT_EQ(text.find("MSG: p/msg/Inner", inner + 1), std::string::npos);  // emitted once
}

}  // namespace
}  // namespace bagbridge
