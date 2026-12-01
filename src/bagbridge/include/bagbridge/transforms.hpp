#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <regex>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace bagbridge {

/// A topic as it is written: name and ROS 2 type ("pkg/msg/Type").
struct Stream {
  std::string topic;
  std::string type;
  std::string encoding;  ///< sensor_msgs/Image only: the encoding of the topic's first message.
};

/// One processing step applied to the messages of a topic during conversion. Works on CDR.
/// Instances are per topic and may keep state (e.g. the last time a message was let through).
class MessageTransform {
public:
  virtual ~MessageTransform() = default;
  /// What comes out, given what goes in (a step may change the topic and type).
  [[nodiscard]] virtual Stream output(const Stream& in) const { return in; }
  /// Transforms one message. Returns false to drop it.
  virtual bool apply(std::int64_t time_ns, std::span<const std::byte> in, std::vector<std::byte>& out) = 0;
  /// Human readable description for the conversion report.
  [[nodiscard]] virtual std::string describe() const = 0;
};

/// A transform as given on the command line: NAME[=ARG][@TOPIC_REGEX].
///
///   jpeg[=QUALITY]  sensor_msgs/Image with 8-bit colour or mono -> CompressedImage on <topic>/compressed
///                   (image_transport's "compressed" format). QUALITY 1-100, default 90.
///   png[=LEVEL]     Lossless. 8-bit images -> <topic>/compressed; 16-bit depth (16UC1, mono16)
///                   -> <topic>/compressedDepth in image_transport's "compressedDepth" format.
///                   LEVEL 0-9, default 3.
///   voxel=SIZE      sensor_msgs/PointCloud2: keep one point per SIZE metre cube (the first one
///                   seen), drop NaN points. The output is unorganised (height 1).
///   throttle=HZ     Any topic: at most HZ messages per second of bag time.
///
/// Without @TOPIC_REGEX a transform applies to every topic of a suitable type. Transforms apply
/// in the order given, each to the output of the previous ones: `jpeg png` compresses colour
/// images as JPEG and the remaining (depth) images as PNG.
class TransformSpec {
public:
  /// Throws std::invalid_argument for unknown names or bad arguments.
  static TransformSpec parse(std::string_view text);

  [[nodiscard]] const std::string& text() const noexcept { return text_; }
  /// Whether the transform can handle this stream (type, image encoding, topic regex).
  [[nodiscard]] bool applies_to(const Stream& s) const;
  [[nodiscard]] std::unique_ptr<MessageTransform> create(const Stream& in) const;

private:
  enum class Kind : std::uint8_t { Jpeg, Png, Voxel, Throttle };
  Kind kind_ = Kind::Throttle;
  double arg_ = 0;
  std::optional<std::regex> topics_;
  std::string text_;
};

/// The transforms that apply to one topic, chained.
class TopicPipeline {
public:
  /// Returns nullopt if no transform applies to `in`.
  static std::optional<TopicPipeline> build(std::span<const TransformSpec> specs, const Stream& in);

  [[nodiscard]] const Stream& output() const noexcept { return out_; }
  [[nodiscard]] std::string describe() const;
  /// Runs the message through every step. Returns nullopt if a step dropped it; otherwise the
  /// result, which stays valid until the next call.
  std::optional<std::span<const std::byte>> apply(std::int64_t time_ns, std::span<const std::byte> in);

private:
  std::vector<std::unique_ptr<MessageTransform>> steps_;
  Stream out_;
  std::vector<std::byte> a_;
  std::vector<std::byte> b_;
};

}  // namespace bagbridge
