#include "bagbridge/transforms.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <format>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <stdexcept>
#include <unordered_set>

#include "bagbridge/core/error.hpp"

namespace bagbridge {

namespace {

using sensor_msgs::msg::CompressedImage;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;

constexpr std::string_view kImage = "sensor_msgs/msg/Image";
constexpr std::string_view kCompressedImage = "sensor_msgs/msg/CompressedImage";
constexpr std::string_view kPointCloud2 = "sensor_msgs/msg/PointCloud2";

template <typename Msg>
Msg from_cdr(std::span<const std::byte> cdr) {
  rclcpp::SerializedMessage sm(cdr.size());
  auto& raw = sm.get_rcl_serialized_message();
  std::memcpy(raw.buffer, cdr.data(), cdr.size());
  raw.buffer_length = cdr.size();
  Msg msg;
  rclcpp::Serialization<Msg>().deserialize_message(&sm, &msg);
  return msg;
}

/// `payload` is the size of the message's big arrays, so the pre-zeroed buffer is large enough
/// and the middleware does not reallocate: Fast-CDR skips padding without writing it, and the
/// output should not depend on what the allocator left there.
template <typename Msg>
void to_cdr(const Msg& msg, std::size_t payload, std::vector<std::byte>& out) {
  rclcpp::SerializedMessage sm(payload + 4096);
  std::memset(sm.get_rcl_serialized_message().buffer, 0, sm.capacity());
  rclcpp::Serialization<Msg>().serialize_message(&msg, &sm);
  const auto& raw = sm.get_rcl_serialized_message();
  const auto* p = reinterpret_cast<const std::byte*>(raw.buffer);
  out.assign(p, p + raw.buffer_length);
}

/// Channels of an 8-bit image encoding, 0 if it is not one.
int channels_8bit(std::string_view enc) {
  if (enc == "mono8" || enc == "8UC1") return 1;
  if (enc == "rgb8" || enc == "bgr8" || enc == "8UC3") return 3;
  if (enc == "rgba8" || enc == "bgra8" || enc == "8UC4") return 4;
  return 0;
}
bool is_16bit_depth(std::string_view enc) { return enc == "16UC1" || enc == "mono16"; }

/// The image's pixels as a cv::Mat (no copy), checked against the buffer size.
cv::Mat view(const Image& img, int cv_type, std::size_t bytes_per_pixel) {
  if (img.step < static_cast<std::size_t>(img.width) * bytes_per_pixel ||
      img.data.size() < static_cast<std::size_t>(img.step) * img.height) {
    throw FormatError(std::format("image data too short for {}x{} {}", img.width, img.height, img.encoding));
  }
  // OpenCV wants non-const data; the Mat is only read.
  return {static_cast<int>(img.height), static_cast<int>(img.width), cv_type, const_cast<std::uint8_t*>(img.data.data()),
          img.step};
}

/// 8-bit images to image_transport's "compressed" format (JPEG or PNG).
class ImageCodec final : public MessageTransform {
public:
  ImageCodec(bool jpeg, int param) : jpeg_(jpeg), param_(param) {}

  [[nodiscard]] Stream output(const Stream& in) const override {
    return {in.topic + "/compressed", std::string(kCompressedImage), ""};
  }
  [[nodiscard]] std::string describe() const override {
    return jpeg_ ? std::format("jpeg quality {}", param_) : std::format("png level {}", param_);
  }

  bool apply(std::int64_t /*time_ns*/, std::span<const std::byte> in, std::vector<std::byte>& out) override {
    const auto img = from_cdr<Image>(in);
    const int ch = channels_8bit(img.encoding);
    if (ch == 0) throw FormatError("cannot compress encoding '" + img.encoding + "' (8-bit images only)");
    cv::Mat mat = view(img, CV_8UC(ch), static_cast<std::size_t>(ch));
    cv::Mat bgr;
    if (img.encoding == "rgb8") cv::cvtColor(mat, bgr, cv::COLOR_RGB2BGR);
    else if (img.encoding == "rgba8") cv::cvtColor(mat, bgr, cv::COLOR_RGBA2BGR);
    else if (ch == 4) cv::cvtColor(mat, bgr, cv::COLOR_BGRA2BGR);
    else bgr = mat;

    CompressedImage c;
    c.header = img.header;
    // The format strings compressed_image_transport writes, so its decoder (and RViz,
    // Foxglove, rqt_image_view) handle the result.
    c.format = img.encoding + (jpeg_ ? "; jpeg compressed " : "; png compressed ") + (ch == 1 ? "" : "bgr8");
    const std::vector<int> params = jpeg_ ? std::vector<int>{cv::IMWRITE_JPEG_QUALITY, param_}
                                          : std::vector<int>{cv::IMWRITE_PNG_COMPRESSION, param_};
    // Encoded into a std::vector and moved in: from Lyrical on, uint8[] fields are rosidl::Buffer.
    std::vector<std::uint8_t> encoded;
    if (!cv::imencode(jpeg_ ? ".jpg" : ".png", bgr, encoded, params)) throw FormatError("image encoding failed");
    const auto size = encoded.size();
    c.data = std::move(encoded);
    to_cdr(c, size, out);
    return true;
  }

private:
  bool jpeg_;
  int param_;
};

/// 16-bit depth images to image_transport's "compressedDepth" format: a 12-byte header (format
/// enum, two quantisation parameters that 16-bit images do not use) followed by a PNG. Lossless.
class DepthPng final : public MessageTransform {
public:
  explicit DepthPng(int level) : level_(level) {}

  [[nodiscard]] Stream output(const Stream& in) const override {
    return {in.topic + "/compressedDepth", std::string(kCompressedImage), ""};
  }
  [[nodiscard]] std::string describe() const override { return std::format("png level {} (compressedDepth)", level_); }

  bool apply(std::int64_t /*time_ns*/, std::span<const std::byte> in, std::vector<std::byte>& out) override {
    const auto img = from_cdr<Image>(in);
    if (!is_16bit_depth(img.encoding)) throw FormatError("compressedDepth expects 16UC1 or mono16, got " + img.encoding);
    if (img.is_bigendian != 0U) throw FormatError("big-endian depth images are not supported");
    const cv::Mat mat = view(img, CV_16UC1, 2);

    struct ConfigHeader {
      std::int32_t format;  // compressed_depth_image_transport::compressionFormat; PNG = 1
      float depth_param[2];
    };
    static_assert(sizeof(ConfigHeader) == 12);
    const ConfigHeader header{1, {0.0F, 0.0F}};
    std::vector<std::uint8_t> png;
    if (!cv::imencode(".png", mat, png, {cv::IMWRITE_PNG_COMPRESSION, level_})) throw FormatError("png encoding failed");

    CompressedImage c;
    c.header = img.header;
    c.format = img.encoding + "; compressedDepth png";
    std::vector<std::uint8_t> payload(sizeof header + png.size());
    std::memcpy(payload.data(), &header, sizeof header);
    std::memcpy(payload.data() + sizeof header, png.data(), png.size());
    const auto size = payload.size();
    c.data = std::move(payload);
    to_cdr(c, size, out);
    return true;
  }

private:
  int level_;
};

/// Keeps the first point of every occupied voxel and drops non-finite points.
class VoxelFilter final : public MessageTransform {
public:
  explicit VoxelFilter(double size) : size_(size) {}

  [[nodiscard]] std::string describe() const override { return std::format("voxel {} m", size_); }

  bool apply(std::int64_t /*time_ns*/, std::span<const std::byte> in, std::vector<std::byte>& out) override {
    auto pc = from_cdr<PointCloud2>(in);
    std::array<std::uint32_t, 3> offset{};
    for (std::size_t axis = 0; axis < 3; ++axis) {
      const auto name = std::string(1, static_cast<char>('x' + axis));
      const auto it = std::ranges::find_if(pc.fields, [&](const auto& f) { return f.name == name; });
      if (it == pc.fields.end() || it->datatype != sensor_msgs::msg::PointField::FLOAT32) {
        throw FormatError("voxel filter needs float32 fields x, y and z");
      }
      offset.at(axis) = it->offset;
    }
    if (pc.is_bigendian) throw FormatError("big-endian point clouds are not supported");
    const std::size_t step = pc.point_step;
    if (std::ranges::any_of(offset, [&](std::uint32_t o) { return o + sizeof(float) > step; }) ||
        pc.row_step < pc.width * step || pc.data.size() < static_cast<std::size_t>(pc.row_step) * pc.height) {
      throw FormatError("inconsistent point cloud layout");
    }

    const double inv = 1.0 / size_;
    std::unordered_set<std::uint64_t> occupied;
    std::vector<std::uint8_t> kept;
    kept.reserve(pc.data.size() / 4);
    for (std::size_t r = 0; r < pc.height; ++r) {
      for (std::size_t c = 0; c < pc.width; ++c) {
        const auto* p = pc.data.data() + r * pc.row_step + c * step;
        std::uint64_t key = 0;
        bool finite = true;
        for (std::size_t axis = 0; axis < 3; ++axis) {
          float v = 0;
          std::memcpy(&v, p + offset.at(axis), sizeof v);
          finite = finite && std::isfinite(v);
          // 21 bits per axis: unique within ±1 million voxels, plenty for a room-sized scene.
          const auto cell = static_cast<std::int64_t>(std::floor(static_cast<double>(v) * inv));
          key = (key << 21U) | (static_cast<std::uint64_t>(cell) & 0x1FFFFFU);
        }
        if (finite && occupied.insert(key).second) kept.insert(kept.end(), p, p + step);
      }
    }
    pc.data = std::move(kept);
    pc.height = 1;
    pc.width = static_cast<std::uint32_t>(pc.data.size() / step);
    pc.row_step = static_cast<std::uint32_t>(pc.data.size());
    pc.is_dense = true;
    to_cdr(pc, pc.data.size(), out);
    return true;
  }

private:
  double size_;
};

/// Lets at most one message per period through, measured in bag time.
class Throttle final : public MessageTransform {
public:
  explicit Throttle(double hz) : hz_(hz), period_ns_(static_cast<std::int64_t>(1e9 / hz)) {}

  [[nodiscard]] std::string describe() const override { return std::format("throttle {} Hz", hz_); }

  bool apply(std::int64_t time_ns, std::span<const std::byte> in, std::vector<std::byte>& out) override {
    if (next_ns_ && time_ns < *next_ns_) return false;
    next_ns_ = time_ns + period_ns_;
    out.assign(in.begin(), in.end());
    return true;
  }

private:
  double hz_;
  std::int64_t period_ns_;
  std::optional<std::int64_t> next_ns_;
};

double parse_number(std::string_view text, std::string_view what) {
  try {
    std::size_t used = 0;
    const double v = std::stod(std::string(text), &used);
    if (used == text.size() && std::isfinite(v)) return v;
  } catch (const std::exception&) {
  }
  throw std::invalid_argument(std::format("{}: '{}' is not a number", what, text));
}

}  // namespace

TransformSpec TransformSpec::parse(std::string_view text) {
  TransformSpec s;
  s.text_ = std::string(text);
  auto body = text;
  if (const auto at = text.find('@'); at != std::string_view::npos) {
    body = text.substr(0, at);
    try {
      s.topics_.emplace(std::string(text.substr(at + 1)));
    } catch (const std::regex_error& e) {
      throw std::invalid_argument(std::format("transform '{}': invalid topic regex ({})", text, e.what()));
    }
  }
  const auto eq = body.find('=');
  const auto name = body.substr(0, eq);
  const bool has_arg = eq != std::string_view::npos;
  const double arg = has_arg ? parse_number(body.substr(eq + 1), text) : 0.0;
  const auto in_range = [&](double lo, double hi, double fallback) {
    const double v = has_arg ? arg : fallback;
    if (v < lo || v > hi) throw std::invalid_argument(std::format("transform '{}': must be in [{}, {}]", text, lo, hi));
    return v;
  };
  const auto required_positive = [&] {
    if (!has_arg || arg <= 0) throw std::invalid_argument(std::format("transform '{}' needs a positive value", text));
    return arg;
  };
  if (name == "jpeg") {
    s.kind_ = Kind::Jpeg;
    s.arg_ = std::round(in_range(1, 100, 90));
  } else if (name == "png") {
    s.kind_ = Kind::Png;
    s.arg_ = std::round(in_range(0, 9, 3));
  } else if (name == "voxel") {
    s.kind_ = Kind::Voxel;
    s.arg_ = required_positive();
  } else if (name == "throttle") {
    s.kind_ = Kind::Throttle;
    s.arg_ = required_positive();
  } else {
    throw std::invalid_argument(std::format("unknown transform '{}' (jpeg, png, voxel, throttle)", name));
  }
  return s;
}

bool TransformSpec::applies_to(const Stream& s) const {
  if (topics_ && !std::regex_match(s.topic, *topics_)) return false;
  switch (kind_) {
    case Kind::Jpeg:
      return s.type == kImage && channels_8bit(s.encoding) > 0;
    case Kind::Png:
      return s.type == kImage && (channels_8bit(s.encoding) > 0 || is_16bit_depth(s.encoding));
    case Kind::Voxel:
      return s.type == kPointCloud2;
    case Kind::Throttle:
      return true;
  }
  return false;
}

std::unique_ptr<MessageTransform> TransformSpec::create(const Stream& in) const {
  switch (kind_) {
    case Kind::Jpeg:
      return std::make_unique<ImageCodec>(true, static_cast<int>(arg_));
    case Kind::Png:
      if (is_16bit_depth(in.encoding)) return std::make_unique<DepthPng>(static_cast<int>(arg_));
      return std::make_unique<ImageCodec>(false, static_cast<int>(arg_));
    case Kind::Voxel:
      return std::make_unique<VoxelFilter>(arg_);
    case Kind::Throttle:
      return std::make_unique<Throttle>(arg_);
  }
  throw std::logic_error("unreachable");
}

std::optional<TopicPipeline> TopicPipeline::build(std::span<const TransformSpec> specs, const Stream& in) {
  TopicPipeline p;
  p.out_ = in;
  for (const auto& spec : specs) {
    if (!spec.applies_to(p.out_)) continue;
    auto step = spec.create(p.out_);
    p.out_ = step->output(p.out_);
    p.steps_.push_back(std::move(step));
  }
  if (p.steps_.empty()) return std::nullopt;
  return p;
}

std::string TopicPipeline::describe() const {
  std::string s;
  for (const auto& step : steps_) s += (s.empty() ? "" : ", ") + step->describe();
  return s;
}

std::optional<std::span<const std::byte>> TopicPipeline::apply(std::int64_t time_ns, std::span<const std::byte> in) {
  std::span<const std::byte> current = in;
  std::vector<std::byte>* target = &a_;
  for (const auto& step : steps_) {
    if (!step->apply(time_ns, current, *target)) return std::nullopt;
    current = *target;
    target = target == &a_ ? &b_ : &a_;
  }
  return current;
}

}  // namespace bagbridge
