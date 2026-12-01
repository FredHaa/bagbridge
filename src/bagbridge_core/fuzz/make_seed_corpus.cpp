// Writes starting inputs for the fuzz targets: small valid bags in every compression, with
// and without index; the real message definitions; minimal valid messages of each type.
//
//   make_seed_corpus <dir>   ->  <dir>/bag_reader, <dir>/msg_parser, <dir>/translator

#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "bagbridge/core/error.hpp"
#include "bagbridge/core/testing.hpp"
#include "fuzz_common.hpp"

namespace fs = std::filesystem;
using namespace bagbridge;

namespace {

void write(const fs::path& p, std::string_view prefix, std::string_view body) {
  std::ofstream out(p, std::ios::binary);
  out << prefix << body;
}

void bags(const fs::path& dir) {
  using C = test::BagWriter::Compression;
  const std::vector<std::pair<C, std::string>> kinds{{C::None, "none"}, {C::Bz2, "bz2"}, {C::Lz4, "lz4"}};
  for (const auto& [compression, name] : kinds) {
    test::BagWriter w(compression);
    const auto chatter = w.add_connection({"/chatter", "std_msgs/String", "string data\n"});
    const auto pose = w.add_connection({"/pose", "geometry_msgs/Point", "float64 x\nfloat64 y\nfloat64 z\n", true});
    for (std::uint32_t i = 0; i < 3; ++i) {
      w.write(chatter, {10, i * 1000}, test::Ros1Buffer().str("hello " + std::to_string(i)).bytes);
      w.write(pose, {10, i * 1000 + 1}, test::Ros1Buffer().put(1.0).put(2.0).put(3.0).bytes);
      if (i == 1) w.flush_chunk();
    }
    w.save(dir / (name + ".bag"));
    w.save(dir / (name + "_unindexed.bag"), /*with_index=*/false);
  }
}

void definitions(const fs::path& dir) {
  for (const auto& file : fuzz::definition_files()) {
    const auto text = fuzz::read_file(file);
    const auto stem = file.stem().string();
    write(dir / (stem + ".bundle"), std::string(1, '\2'), text);
    write(dir / (stem + ".ros1"), std::string(1, '\0'), text.substr(0, text.find("\n====")));
  }
  for (const auto& f : fuzz::make_fixtures()) {
    for (const auto& name : f->ros2.names()) {
      std::string file = name;
      std::ranges::replace(file, '/', '_');
      write(dir / (file + ".ros2"), std::string(1, '\1'), to_msg_text(f->ros2.get(name)));
    }
  }
}

/// The shortest all-zero message each type accepts: empty strings and arrays, zero numbers.
void messages(const fs::path& dir) {
  const auto fixtures = fuzz::make_fixtures();
  for (std::size_t i = 0; i < fixtures.size(); ++i) {
    std::vector<std::byte> out;
    for (std::size_t len = 0; len <= 65536; ++len) {
      const std::vector<std::byte> zeros(len);
      try {
        fixtures[i]->plan->translate(zeros, out);
      } catch (const FormatError&) {
        continue;
      }
      std::string name = fixtures[i]->type;
      std::ranges::replace(name, '/', '_');
      write(dir / (std::to_string(i) + "_" + name), std::string(1, static_cast<char>(i)), std::string(len, '\0'));
      break;
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: make_seed_corpus <dir>\n";
    return 1;
  }
  const fs::path root = argv[1];
  for (const auto* d : {"bag_reader", "msg_parser", "translator"}) fs::create_directories(root / d);
  bags(root / "bag_reader");
  definitions(root / "msg_parser");
  messages(root / "translator");
  std::cout << "seed corpus written to " << root.string() << '\n';
  return 0;
}
