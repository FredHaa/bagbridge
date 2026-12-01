#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "bagbridge/core/byte_io.hpp"
#include "bagbridge/core/error.hpp"
#include "bagbridge/core/translator.hpp"
#include "bagbridge/core/testing.hpp"

namespace bagbridge {
namespace {

using test::Ros1Buffer;

std::vector<std::byte> hex(std::initializer_list<int> bytes) {
  std::vector<std::byte> out;
  for (const int b : bytes) out.push_back(static_cast<std::byte>(b));
  return out;
}

class TranslatorTest : public ::testing::Test {
protected:
  TranslatorTest() {
    add_builtin_interfaces(ros2);
    ros1.add(parse_msg("std_msgs/Header", test::kHeaderDef, Dialect::Ros1));
    ros2.add(parse_msg("std_msgs/Header", "builtin_interfaces/Time stamp\nstring frame_id\n", Dialect::Ros2));
  }

  void add(std::string_view type, std::string_view ros1_def, std::string_view ros2_def) {
    ros1.add(parse_msg(type, ros1_def, Dialect::Ros1));
    ros2.add(parse_msg(type, ros2_def, Dialect::Ros2));
  }

  std::vector<std::byte> run(std::string_view type, const Ros1Buffer& in, Translator::Options options = {}) {
    Translator t(ros1, ros2, TypeMapping::defaults(), options);
    std::vector<std::byte> out;
    t.plan(type).translate(in.bytes, out);
    return out;
  }

  SpecRegistry ros1{Dialect::Ros1};
  SpecRegistry ros2{Dialect::Ros2};
};

TEST_F(TranslatorTest, HeaderDropsSeqAndConvertsTime) {
  Ros1Buffer in;
  in.header(/*seq=*/77, 1600000000, 5, "map");
  const auto out = run("std_msgs/Header", in);
  EXPECT_EQ(out, hex({0x00, 0x01, 0x00, 0x00,              // CDR_LE encapsulation
                      0x00, 0x10, 0x5e, 0x5f,              // sec = 1600000000
                      0x05, 0x00, 0x00, 0x00,              // nanosec = 5
                      0x04, 0x00, 0x00, 0x00, 'm', 'a', 'p', 0x00}));  // "map" + NUL
}

TEST_F(TranslatorTest, AlignsPrimitivesRelativeToEncapsulation) {
  add("p/Align", "uint8 a\nfloat64 b\nuint16 c\nint32 d\n", "uint8 a\nfloat64 b\nuint16 c\nint32 d\n");
  Ros1Buffer in;
  in.put<std::uint8_t>(1).put<double>(2.0).put<std::uint16_t>(3).put<std::int32_t>(-4);
  const auto out = run("p/Align", in);
  ASSERT_EQ(out.size(), 4U + 1 + 7 + 8 + 2 + 2 + 4);
  CdrReader r(out);
  EXPECT_EQ(r.read<std::uint8_t>(), 1);
  EXPECT_EQ(r.read<double>(), 2.0);
  EXPECT_EQ(r.read<std::uint16_t>(), 3);
  EXPECT_EQ(r.read<std::int32_t>(), -4);
  EXPECT_TRUE(r.done());
}

TEST_F(TranslatorTest, NormalisesNegativeDurations) {
  add("p/D", "duration d\n", "builtin_interfaces/Duration d\n");
  Ros1Buffer in;
  in.put<std::int32_t>(-1).put<std::int32_t>(-500'000'000);  // -1.5 s
  const auto out = run("p/D", in);
  CdrReader r(out);
  EXPECT_EQ(r.read<std::int32_t>(), -2);
  EXPECT_EQ(r.read<std::uint32_t>(), 500'000'000U);
}

TEST_F(TranslatorTest, FillsNewRos2FieldsWithDefaultsAndDropsRemovedOnes) {
  add("p/Sub", "int8 x\n", "int8 x\n");
  ros1.add(parse_msg("p/Evolved", "int32 kept\nfloat32 removed\nstring name\n", Dialect::Ros1));
  ros2.add(parse_msg("p/Evolved",
                     "int32 kept\n"
                     "int32 added 42\n"
                     "string name\n"
                     "string label \"none\"\n"
                     "p/Sub sub\n"
                     "float64[2] pair [1.5, 2.5]\n"
                     "int16[] list [7]\n",
                     Dialect::Ros2));
  Translator t(ros1, ros2);
  const auto plan = t.plan("p/Evolved");
  EXPECT_EQ(plan.notes().size(), 6U);  // 5 defaulted + 1 dropped

  Ros1Buffer in;
  in.put<std::int32_t>(9).put<float>(1.0F).str("abc");
  std::vector<std::byte> out;
  plan.translate(in.bytes, out);
  CdrReader r(out);
  EXPECT_EQ(r.read<std::int32_t>(), 9);
  EXPECT_EQ(r.read<std::int32_t>(), 42);
  EXPECT_EQ(r.read_string(), "abc");
  EXPECT_EQ(r.read_string(), "none");
  EXPECT_EQ(r.read<std::int8_t>(), 0);
  EXPECT_EQ(r.read<double>(), 1.5);
  EXPECT_EQ(r.read<double>(), 2.5);
  EXPECT_EQ(r.read<std::uint32_t>(), 1U);
  EXPECT_EQ(r.read<std::int16_t>(), 7);
  EXPECT_TRUE(r.done());
}

TEST_F(TranslatorTest, MatchesFieldsCaseInsensitively) {
  // sensor_msgs/CameraInfo: ROS1 `K`, `D` became ROS2 `k`, `d`.
  add("p/Cam", "float64[] D\nfloat64[9] K\n", "float64[] d\nfloat64[9] k\n");
  Ros1Buffer in;
  in.put<std::uint32_t>(1).put<double>(0.5);
  for (int i = 0; i < 9; ++i) in.put<double>(i);
  const auto out = run("p/Cam", in);
  CdrReader r(out);
  EXPECT_EQ(r.read<std::uint32_t>(), 1U);
  EXPECT_EQ(r.read<double>(), 0.5);
  for (int i = 0; i < 9; ++i) EXPECT_EQ(r.read<double>(), i);
  EXPECT_TRUE(r.done());
}

TEST_F(TranslatorTest, CopiesBlobsAndSkipsAlignmentForEmptySequences) {
  add("p/Blob", "uint8[] data\nfloat64[] empty\nuint8 tail\n", "uint8[] data\nfloat64[] empty\nuint8 tail\n");
  Ros1Buffer in;
  in.put<std::uint32_t>(3).put<std::uint8_t>(1).put<std::uint8_t>(2).put<std::uint8_t>(3);
  in.put<std::uint32_t>(0).put<std::uint8_t>(9);
  const auto out = run("p/Blob", in);
  // 4 hdr | len 3 | 1 2 3 | pad 1 | len 0 | tail  (no 8-byte pad for the empty float64[])
  EXPECT_EQ(out, hex({0, 1, 0, 0, 3, 0, 0, 0, 1, 2, 3, 0, 0, 0, 0, 0, 9}));
}

TEST_F(TranslatorTest, NestedArraysOfMessages) {
  add("p/Point", "float64 x\nfloat64 y\n", "float64 x\nfloat64 y\n");
  add("p/Poly", "Header header\nPoint[] points\nstring[] tags\n",
      "std_msgs/Header header\np/Point[] points\nstring[] tags\n");
  Ros1Buffer in;
  in.header(1, 2, 3, "f").put<std::uint32_t>(2).put(1.0).put(2.0).put(3.0).put(4.0);
  in.put<std::uint32_t>(2).str("a").str("bc");
  const auto out = run("p/Poly", in);
  CdrReader r(out);
  EXPECT_EQ(r.read<std::int32_t>(), 2);
  EXPECT_EQ(r.read<std::uint32_t>(), 3U);
  EXPECT_EQ(r.read_string(), "f");
  EXPECT_EQ(r.read<std::uint32_t>(), 2U);
  for (const double v : {1.0, 2.0, 3.0, 4.0}) EXPECT_EQ(r.read<double>(), v);
  EXPECT_EQ(r.read<std::uint32_t>(), 2U);
  EXPECT_EQ(r.read_string(), "a");
  EXPECT_EQ(r.read_string(), "bc");
  EXPECT_TRUE(r.done());
}

TEST_F(TranslatorTest, ConvertsNumericTypes) {
  ros1.add(parse_msg("p/N", "uint32 a\nfloat64 b\nint8[] c\n", Dialect::Ros1));
  ros2.add(parse_msg("p/N", "int64 a\nfloat32 b\nint32[] c\n", Dialect::Ros2));
  Translator t(ros1, ros2);
  const auto plan = t.plan("p/N");
  EXPECT_EQ(plan.notes().size(), 1U);  // float64 -> float32 narrowing
  Ros1Buffer in;
  in.put<std::uint32_t>(4'000'000'000U).put(0.25).put<std::uint32_t>(2).put<std::int8_t>(-1).put<std::int8_t>(5);
  std::vector<std::byte> out;
  plan.translate(in.bytes, out);
  CdrReader r(out);
  EXPECT_EQ(r.read<std::int64_t>(), 4'000'000'000LL);
  EXPECT_EQ(r.read<float>(), 0.25F);
  EXPECT_EQ(r.read<std::uint32_t>(), 2U);
  EXPECT_EQ(r.read<std::int32_t>(), -1);
  EXPECT_EQ(r.read<std::int32_t>(), 5);
}

TEST_F(TranslatorTest, IncompatibleFieldsAreDroppedOrRejectedInStrictMode) {
  add("p/A", "int8 v\n", "int8 v\n");
  add("p/B", "int8 v\n", "int8 v\n");
  ros1.add(parse_msg("p/Drift", "p/A thing\nstring s\nint32 scalar\n", Dialect::Ros1));
  ros2.add(parse_msg("p/Drift", "p/B thing\nint32 s\nint32[] scalar\n", Dialect::Ros2));
  Ros1Buffer in;
  in.put<std::int8_t>(1).str("x").put<std::int32_t>(3);

  const auto out = run("p/Drift", in);  // lenient: everything defaulted, input fully consumed
  CdrReader r(out);
  EXPECT_EQ(r.read<std::int8_t>(), 0);
  EXPECT_EQ(r.read<std::int32_t>(), 0);
  EXPECT_EQ(r.read<std::uint32_t>(), 0U);
  EXPECT_THROW((void)run("p/Drift", in, {.strict = true}), TypeError);
}

TEST_F(TranslatorTest, RejectsReorderedFieldsInStrictMode) {
  ros1.add(parse_msg("p/R", "int32 a\nint32 b\n", Dialect::Ros1));
  ros2.add(parse_msg("p/R", "int32 b\nint32 a\n", Dialect::Ros2));
  Translator t(ros1, ros2, TypeMapping::defaults(), {.strict = true});
  EXPECT_THROW((void)t.plan("p/R"), TypeError);
}

TEST_F(TranslatorTest, RejectsMalformedInput) {
  add("p/S", "string s\nint32[2] fixed\n", "string s\nint32[2] fixed\n");
  Translator t(ros1, ros2);
  const auto plan = t.plan("p/S");
  std::vector<std::byte> out;

  Ros1Buffer truncated;
  truncated.put<std::uint32_t>(100).put<char>('x');
  EXPECT_THROW(plan.translate(truncated.bytes, out), FormatError);

  Ros1Buffer trailing;
  trailing.str("ok").put<std::int32_t>(1).put<std::int32_t>(2).put<std::uint8_t>(0xff);
  EXPECT_THROW(plan.translate(trailing.bytes, out), FormatError);
}

TEST_F(TranslatorTest, UnknownTypesAreReported) {
  Translator t(ros1, ros2);
  EXPECT_THROW((void)t.plan("nope/Missing"), TypeError);
}

TEST_F(TranslatorTest, RealObjectMsgsVersionsConvertIntoTheMergedType) {
  // ROS1 side: the oldest version of object_msgs, exactly as recorded in the bags.
  std::ifstream in(std::filesystem::path(BAGBRIDGE_TEST_DATA_DIR) / "ros1" / "object_msgs__Objects.5d831bf1.msg");
  std::ostringstream ss;
  ss << in.rdbuf();
  SpecRegistry bag(Dialect::Ros1);
  for (auto& s : parse_ros1_bundle("object_msgs/Objects", ss.str())) bag.add(std::move(s));

  // ROS2 side: derived from the ROS1 definitions, with `image` changed to CompressedImage
  // like the newest version.
  SpecRegistry r2(Dialect::Ros2);
  add_builtin_interfaces(r2);
  for (const auto& name : bag.names()) {
    auto spec = derive_ros2_spec(bag.get(name), TypeMapping::defaults());
    if (name == "object_msgs/Object") {
      std::ranges::find(spec.fields, std::string("image"), &Field::name)->type.complex = "sensor_msgs/CompressedImage";
    }
    r2.add(std::move(spec));
  }
  r2.add(parse_msg("sensor_msgs/CompressedImage", "std_msgs/Header header\nstring format\nuint8[] data\n", Dialect::Ros2));

  Translator t(bag, r2);
  const auto plan = t.plan("object_msgs/Objects");
  EXPECT_TRUE(std::ranges::any_of(plan.notes(), [](const std::string& n) { return n.find("image") != std::string::npos; }));

  Ros1Buffer msg;
  msg.header(0, 10, 20, "map").put<std::uint32_t>(1);                    // 1 object
  msg.header(0, 10, 20, "cam").put<std::uint16_t>(0).put(0.9F).str("7");  // header label confidence id
  msg.put<std::uint32_t>(0);                                              // meta
  msg.put<std::uint32_t>(1).str("center").put(1.0).put(2.0).put(0.0);     // poses: label + position
  msg.put(0.0).put(0.0).put(0.0).put(1.0);                                //        orientation
  msg.put<std::uint32_t>(0).put<std::uint32_t>(0);                        // twists, keypoints
  msg.header(0, 0, 0, "").put<std::uint32_t>(1).put<std::uint32_t>(2).str("rgb8");  // image hdr h w enc
  msg.put<std::uint8_t>(0).put<std::uint32_t>(6).put<std::uint32_t>(6);            // bigendian step data[6]
  for (int i = 0; i < 6; ++i) msg.put<std::uint8_t>(static_cast<std::uint8_t>(i));

  std::vector<std::byte> out;
  plan.translate(msg.bytes, out);
  CdrReader r(out);
  EXPECT_EQ(r.read<std::int32_t>(), 10);
  EXPECT_EQ(r.read<std::uint32_t>(), 20U);
  EXPECT_EQ(r.read_string(), "map");
  EXPECT_EQ(r.read<std::uint32_t>(), 1U);
  (void)r.read<std::int32_t>();
  (void)r.read<std::uint32_t>();
  EXPECT_EQ(r.read_string(), "cam");
  EXPECT_EQ(r.read<std::uint16_t>(), 0);
  EXPECT_FLOAT_EQ(r.read<float>(), 0.9F);
  EXPECT_EQ(r.read_string(), "7");
}

}  // namespace
}  // namespace bagbridge
