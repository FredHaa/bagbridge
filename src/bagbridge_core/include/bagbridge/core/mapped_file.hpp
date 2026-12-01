#pragma once

#include <cstddef>
#include <filesystem>
#include <span>

namespace bagbridge {

/// Read-only memory mapping of a whole file (RAII, move-only).
///
/// Bags can be hundreds of GB; mapping them lets the reader hand out zero-copy views of
/// uncompressed messages and leaves caching to the kernel.
class MappedFile {
public:
  MappedFile() = default;
  explicit MappedFile(const std::filesystem::path& path);
  ~MappedFile();

  MappedFile(const MappedFile&) = delete;
  MappedFile& operator=(const MappedFile&) = delete;
  MappedFile(MappedFile&& other) noexcept;
  MappedFile& operator=(MappedFile&& other) noexcept;

  [[nodiscard]] std::span<const std::byte> bytes() const noexcept { return {data_, size_}; }
  [[nodiscard]] std::size_t size() const noexcept { return size_; }

private:
  void reset() noexcept;

  const std::byte* data_ = nullptr;
  std::size_t size_ = 0;
};

}  // namespace bagbridge
