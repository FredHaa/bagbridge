#pragma once

#include <compare>
#include <cstdint>

namespace bagbridge {

/// ROS1 wall/bag time: unsigned seconds + nanoseconds since the epoch.
struct Time {
  std::uint32_t sec = 0;
  std::uint32_t nsec = 0;

  static constexpr std::uint64_t kNsPerSec = 1'000'000'000ULL;

  [[nodiscard]] constexpr std::uint64_t to_ns() const noexcept {
    return static_cast<std::uint64_t>(sec) * kNsPerSec + nsec;
  }
  [[nodiscard]] constexpr double to_sec() const noexcept {
    return static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
  }
  [[nodiscard]] static constexpr Time from_ns(std::uint64_t ns) noexcept {
    return {static_cast<std::uint32_t>(ns / kNsPerSec), static_cast<std::uint32_t>(ns % kNsPerSec)};
  }
  [[nodiscard]] static constexpr Time from_sec(double s) noexcept {
    return from_ns(static_cast<std::uint64_t>(s * 1e9));
  }

  // Compare by value, not field-wise, so non-normalised nsec >= 1e9 still orders correctly.
  friend constexpr bool operator==(const Time& a, const Time& b) noexcept { return a.to_ns() == b.to_ns(); }
  friend constexpr auto operator<=>(const Time& a, const Time& b) noexcept { return a.to_ns() <=> b.to_ns(); }
};

}  // namespace bagbridge
