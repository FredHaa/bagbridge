#pragma once

// Low-level readers/writers for the two wire formats involved:
//  * ROS1 serialization: packed little-endian, no alignment, uint32 length prefixes.
//  * ROS2 CDR (XCDR1, little endian): 4-byte encapsulation header, primitives aligned to
//    their size relative to the end of that header, strings NUL-terminated.

#include <bit>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include "bagbridge/core/error.hpp"

namespace bagbridge {

static_assert(std::endian::native == std::endian::little,
              "bagbridge copies little-endian wire data directly and needs a little-endian host");

template <typename T>
concept WirePrimitive = std::is_arithmetic_v<T> && std::is_trivially_copyable_v<T>;

/// Bounds-checked sequential reader over a byte span. Throws FormatError on truncation.
class ByteReader {
public:
  ByteReader() = default;
  explicit ByteReader(std::span<const std::byte> data) noexcept : data_(data) {}

  template <WirePrimitive T>
  [[nodiscard]] T read() {
    T value;
    std::memcpy(&value, take(sizeof(T)).data(), sizeof(T));
    return value;
  }

  [[nodiscard]] std::span<const std::byte> take(std::size_t n) {
    if (n > remaining()) {
      throw FormatError("truncated data: need " + std::to_string(n) + " bytes at offset " +
                        std::to_string(pos_) + ", have " + std::to_string(remaining()));
    }
    auto s = data_.subspan(pos_, n);
    pos_ += n;
    return s;
  }

  void skip(std::size_t n) { (void)take(n); }

  /// ROS1 string: uint32 length followed by that many bytes (no terminator).
  [[nodiscard]] std::string_view read_ros1_string() {
    const auto n = read<std::uint32_t>();
    auto s = take(n);
    return {reinterpret_cast<const char*>(s.data()), s.size()};
  }

  void seek(std::size_t pos) {
    if (pos > data_.size()) throw FormatError("seek past end of data");
    pos_ = pos;
  }
  [[nodiscard]] std::size_t pos() const noexcept { return pos_; }
  [[nodiscard]] std::size_t remaining() const noexcept { return data_.size() - pos_; }
  [[nodiscard]] bool done() const noexcept { return pos_ == data_.size(); }
  [[nodiscard]] std::span<const std::byte> data() const noexcept { return data_; }

private:
  std::span<const std::byte> data_;
  std::size_t pos_ = 0;
};

/// Appends a CDR little-endian encapsulated payload to a byte vector.
class CdrWriter {
public:
  static constexpr std::size_t kHeaderSize = 4;

  /// Clears `out` and writes the CDR_LE encapsulation header.
  explicit CdrWriter(std::vector<std::byte>& out) : out_(out) {
    out_.clear();
    out_.insert(out_.end(), {std::byte{0x00}, std::byte{0x01}, std::byte{0x00}, std::byte{0x00}});
  }

  void align(std::size_t n) {
    const std::size_t offset = (out_.size() - kHeaderSize) % n;
    if (offset != 0) out_.resize(out_.size() + (n - offset), std::byte{0});
  }

  template <WirePrimitive T>
  void write(T value) {
    align(sizeof(T));
    const std::size_t p = out_.size();
    out_.resize(p + sizeof(T));
    std::memcpy(out_.data() + p, &value, sizeof(T));
  }

  void write_string(std::string_view s) {
    write(static_cast<std::uint32_t>(s.size() + 1));
    const auto* b = reinterpret_cast<const std::byte*>(s.data());
    out_.insert(out_.end(), b, b + s.size());
    out_.push_back(std::byte{0});
  }

  /// Raw bytes, no alignment. Callers align first (e.g. to the element size of an array).
  void write_bytes(std::span<const std::byte> bytes) {
    out_.insert(out_.end(), bytes.begin(), bytes.end());
  }

  [[nodiscard]] std::size_t size() const noexcept { return out_.size(); }

private:
  std::vector<std::byte>& out_;
};

/// Reads a CDR little-endian encapsulated payload. Mainly used by tests and tooling.
class CdrReader {
public:
  explicit CdrReader(std::span<const std::byte> data) : r_(data) {
    const auto hdr = r_.take(CdrWriter::kHeaderSize);
    if (hdr[1] != std::byte{0x01}) throw FormatError("only CDR little-endian payloads are supported");
  }
  /// The reader keeps a view; reading from a temporary buffer would dangle.
  explicit CdrReader(std::vector<std::byte>&&) = delete;

  void align(std::size_t n) {
    const std::size_t offset = (r_.pos() - CdrWriter::kHeaderSize) % n;
    if (offset != 0) r_.skip(n - offset);
  }

  template <WirePrimitive T>
  [[nodiscard]] T read() {
    align(sizeof(T));
    return r_.read<T>();
  }

  [[nodiscard]] std::string read_string() {
    const auto n = read<std::uint32_t>();
    if (n == 0) throw FormatError("CDR string without terminator");
    auto s = r_.take(n);
    return {reinterpret_cast<const char*>(s.data()), n - 1};
  }

  [[nodiscard]] std::span<const std::byte> take(std::size_t n) { return r_.take(n); }
  [[nodiscard]] bool done() const noexcept { return r_.done(); }
  [[nodiscard]] std::size_t remaining() const noexcept { return r_.remaining(); }

private:
  ByteReader r_;
};

}  // namespace bagbridge
