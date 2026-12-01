// Shared setup for the fuzz targets and the seed corpus generator.
#pragma once

#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <span>
#include <sstream>
#include <string>
#include <vector>

#include "bagbridge/core/bag_reader.hpp"
#include "bagbridge/core/msg_spec.hpp"
#include "bagbridge/core/translator.hpp"
#include "bagbridge/core/type_mapping.hpp"

#ifndef BAGBRIDGE_FUZZ_DEFS
#error "BAGBRIDGE_FUZZ_DEFS must point at test/data/ros1"
#endif

namespace bagbridge::fuzz {

/// Exposes a buffer as a file path without touching the disk (Ros1Bag works on paths so it can
/// mmap; a memfd keeps that code path).
class MemFile {
public:
  explicit MemFile(std::span<const std::uint8_t> data) : fd_(::memfd_create("fuzz.bag", MFD_CLOEXEC)) {
    if (fd_ < 0) std::abort();
    for (std::size_t off = 0; off < data.size();) {
      const auto n = ::write(fd_, data.data() + off, data.size() - off);
      if (n <= 0) std::abort();
      off += static_cast<std::size_t>(n);
    }
  }
  ~MemFile() { ::close(fd_); }
  MemFile(const MemFile&) = delete;
  MemFile& operator=(const MemFile&) = delete;
  [[nodiscard]] std::filesystem::path path() const { return "/proc/self/fd/" + std::to_string(fd_); }

private:
  int fd_;
};

/// One real ROS1 message type from the test data, with a translation plan to its derived ROS2
/// counterpart. Each type has its own registries because the object_msgs/Objects files are
/// three diverging versions of the same type.
struct TypeFixture {
  std::string type;
  SpecRegistry ros1{Dialect::Ros1};
  SpecRegistry ros2{Dialect::Ros2};
  std::unique_ptr<Translator> translator;
  std::optional<MessagePlan> plan;
};

inline std::string read_file(const std::filesystem::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

/// "sensor_msgs__Image.msg" -> "sensor_msgs/Image"; "object_msgs__Objects.0dba313b.msg" -> "object_msgs/Objects".
inline std::string type_of_file(const std::filesystem::path& p) {
  auto stem = p.filename().string();
  stem = stem.substr(0, stem.find('.'));
  return stem.replace(stem.find("__"), 2, "/");
}

inline std::vector<std::filesystem::path> definition_files() {
  std::vector<std::filesystem::path> files;
  for (const auto& e : std::filesystem::directory_iterator(BAGBRIDGE_FUZZ_DEFS)) files.push_back(e.path());
  std::ranges::sort(files);
  return files;
}

inline std::vector<std::unique_ptr<TypeFixture>> make_fixtures() {
  std::vector<std::unique_ptr<TypeFixture>> out;
  const auto mapping = TypeMapping::defaults();
  for (const auto& file : definition_files()) {
    auto f = std::make_unique<TypeFixture>();
    f->type = type_of_file(file);
    add_builtin_interfaces(f->ros2);
    for (auto& spec : parse_ros1_bundle(f->type, read_file(file))) {
      f->ros2.add(derive_ros2_spec(spec, mapping));
      f->ros1.add(std::move(spec));
    }
    f->translator = std::make_unique<Translator>(f->ros1, f->ros2, mapping);
    f->plan = f->translator->plan(f->type);
    out.push_back(std::move(f));
  }
  return out;
}

}  // namespace bagbridge::fuzz
