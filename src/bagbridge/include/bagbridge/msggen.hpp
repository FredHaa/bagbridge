#pragma once

#include <filesystem>
#include <set>
#include <string>
#include <vector>

namespace bagbridge {

struct MsgGenOptions {
  /// Interface trees that count as "available" in addition to installed packages.
  std::vector<std::filesystem::path> msg_dirs;
  bool use_installed_interfaces = true;
  bool overwrite = false;
  /// Only generate these packages (empty: every package with missing types).
  std::set<std::string> packages;
};

struct GeneratedPackage {
  std::string name;
  std::filesystem::path path;
  std::vector<std::string> types;
  std::set<std::string> dependencies;
};

struct MsgGenResult {
  std::vector<GeneratedPackage> packages;
  /// Decisions taken while merging diverging versions of the same message.
  std::vector<std::string> notes;
  std::size_t bags_scanned = 0;
};

/// Scans the message definitions embedded in ROS1 bags and writes a ROS2 interface package
/// (package.xml, CMakeLists.txt, msg/*.msg) for every package whose types have no ROS2
/// counterpart. When bags disagree about a type, the versions are merged into a superset
/// (see merge_versions), weighted by how many bags use each version.
///
/// Only connection records are read, so scanning is fast even for very large bags.
MsgGenResult generate_interface_packages(const std::vector<std::filesystem::path>& bags,
                                         const std::filesystem::path& output_dir, const MsgGenOptions& options);

}  // namespace bagbridge
