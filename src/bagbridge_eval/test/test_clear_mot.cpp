// The accumulator must reproduce py-motmetrics 1.2.0 event for event. The fixture was generated
// by running motmetrics itself (scripts/gen_mot_cases.py) on 31 sequences with missing pairs,
// empty frames and identities that come and go.

#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <map>
#include <sstream>

#include "bagbridge_eval/clear_mot.hpp"

namespace bagbridge_eval {
namespace {

struct Frame {
  std::vector<TrackId> oids;
  std::vector<TrackId> hids;
  std::vector<std::vector<double>> dists;
};

struct Case {
  std::string name;
  std::vector<Frame> frames;
  std::vector<std::string> events;  ///< "TYPE oid hid"
  std::vector<double> event_distances;
  std::map<std::string, double> metrics;
};

double parse_num(const std::string& s) { return s == "nan" ? std::nan("") : std::stod(s); }

std::map<std::string, double> parse_kv(std::istringstream& in) {
  std::map<std::string, double> out;
  std::string kv;
  while (in >> kv) {
    const auto eq = kv.find('=');
    out[kv.substr(0, eq)] = parse_num(kv.substr(eq + 1));
  }
  return out;
}

struct Fixture {
  std::vector<Case> cases;
  std::map<std::string, double> overall;
};

Fixture load() {
  std::ifstream in(std::string(BAGBRIDGE_EVAL_TEST_DATA) + "/motmetrics_cases.txt");
  Fixture f;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream ls(line);
    std::string tag;
    ls >> tag;
    if (tag == "case") {
      f.cases.emplace_back();
      ls >> f.cases.back().name;
    } else if (tag == "frame") {
      f.cases.back().frames.emplace_back();
    } else if (tag == "o" || tag == "h" || tag == "d") {
      auto& fr = f.cases.back().frames.back();
      std::string tok;
      std::vector<double> row;
      while (ls >> tok) {
        if (tag == "o") fr.oids.push_back(tok);
        else if (tag == "h") fr.hids.push_back(tok);
        else row.push_back(parse_num(tok));
      }
      if (tag == "d") fr.dists.push_back(row);
    } else if (tag == "event") {
      std::string type, o, h, d;
      ls >> type >> o >> h >> d;
      f.cases.back().events.push_back(type + " " + o + " " + h);
      f.cases.back().event_distances.push_back(parse_num(d));
    } else if (tag == "metrics") {
      f.cases.back().metrics = parse_kv(ls);
    } else if (tag == "overall") {
      f.overall = parse_kv(ls);
    }
  }
  return f;
}

std::string describe(const MotEvent& e) {
  static const std::map<EventType, std::string> kNames{{EventType::Match, "MATCH"},
                                                       {EventType::Switch, "SWITCH"},
                                                       {EventType::Miss, "MISS"},
                                                       {EventType::FalsePositive, "FP"}};
  return kNames.at(e.type) + " " + e.object.value_or("-") + " " + e.hypothesis.value_or("-");
}

void expect_metrics(const MotMetrics& m, const std::map<std::string, double>& expected, const std::string& where) {
  EXPECT_EQ(m.num_frames, expected.at("num_frames")) << where;
  EXPECT_EQ(m.num_matches, expected.at("num_matches")) << where;
  EXPECT_EQ(m.num_switches, expected.at("num_switches")) << where;
  EXPECT_EQ(m.num_misses, expected.at("num_misses")) << where;
  EXPECT_EQ(m.num_false_positives, expected.at("num_false_positives")) << where;
  EXPECT_EQ(m.num_objects, expected.at("num_objects")) << where;
  EXPECT_EQ(m.num_unique_objects, expected.at("num_unique_objects")) << where;
  EXPECT_EQ(m.mostly_tracked, expected.at("mostly_tracked")) << where;
  EXPECT_EQ(m.num_fragmentations, expected.at("num_fragmentations")) << where;
  for (const auto& [key, value] : {std::pair{"motp", m.motp}, std::pair{"mota", m.mota}}) {
    const double want = expected.at(key);
    if (std::isnan(want)) EXPECT_TRUE(std::isnan(value)) << where << " " << key;
    else EXPECT_NEAR(value, want, 1e-12) << where << " " << key;
  }
}

class MotmetricsParity : public ::testing::Test {
protected:
  static void SetUpTestSuite() { fixture_ = new Fixture(load()); }
  static void TearDownTestSuite() { delete fixture_; }
  static Fixture* fixture_;
};
Fixture* MotmetricsParity::fixture_ = nullptr;

TEST_F(MotmetricsParity, FixtureLoaded) {
  ASSERT_EQ(fixture_->cases.size(), 31U);
  EXPECT_EQ(fixture_->cases.front().name, "readme");
}

TEST_F(MotmetricsParity, EventsAndMetricsMatchEveryCase) {
  std::vector<MotMetrics> all;
  for (const auto& c : fixture_->cases) {
    MotAccumulator acc;
    for (const auto& fr : c.frames) {
      CostMatrix d(fr.oids.size(), fr.hids.size());
      for (std::size_t i = 0; i < fr.oids.size(); ++i) {
        for (std::size_t j = 0; j < fr.hids.size(); ++j) d(i, j) = fr.dists[i][j];
      }
      acc.update(fr.oids, fr.hids, d);
    }
    ASSERT_EQ(acc.events().size(), c.events.size()) << c.name;
    for (std::size_t k = 0; k < c.events.size(); ++k) {
      const auto& e = acc.events()[k];
      ASSERT_EQ(describe(e), c.events[k]) << c.name << " event " << k;
      if (std::isnan(c.event_distances[k])) EXPECT_TRUE(std::isnan(e.distance));
      else EXPECT_DOUBLE_EQ(e.distance, c.event_distances[k]);
    }
    expect_metrics(acc.metrics(), c.metrics, c.name);
    all.push_back(acc.metrics());
  }
  expect_metrics(combine(all), fixture_->overall, "OVERALL");
}

TEST(ClearMot, ReadmeExampleSemantics) {
  // Frame 3 of the motmetrics README: object 2 was matched to hypothesis 2 and is now closest to
  // hypothesis 3 -> SWITCH, while object 1 keeps hypothesis 1 although it is further away.
  MotAccumulator acc;
  const std::vector<TrackId> o{"1", "2"};
  CostMatrix d1(2, 3);
  d1(0, 0) = 0.1, d1(0, 2) = 0.3, d1(1, 0) = 0.5, d1(1, 1) = 0.2, d1(1, 2) = 0.3;
  acc.update(o, std::vector<TrackId>{"1", "2", "3"}, d1);
  CostMatrix d3(2, 2);
  d3(0, 0) = 0.6, d3(0, 1) = 0.2, d3(1, 0) = 0.1, d3(1, 1) = 0.6;
  acc.update(o, std::vector<TrackId>{"1", "3"}, d3);
  const auto& ev = acc.events();
  EXPECT_EQ(describe(ev[ev.size() - 2]), "MATCH 1 1");
  EXPECT_EQ(describe(ev.back()), "SWITCH 2 3");
}

TEST(ClearMot, CombineSkipsSequencesWithoutDetectionsUnlessCompatible) {
  MotMetrics with;
  with.num_matches = 2;
  with.motp = 0.5;
  with.num_objects = 2;
  MotMetrics without;  // MOTP NaN
  without.num_misses = 1;
  without.num_objects = 1;
  const std::array parts{with, without};
  EXPECT_TRUE(std::isnan(combine(parts, true).motp));
  EXPECT_DOUBLE_EQ(combine(parts, false).motp, 0.5);
  EXPECT_DOUBLE_EQ(combine(parts, false).mota, 1.0 - 1.0 / 3.0);
}

TEST(ClearMot, EmptySequenceIsNaNNotACrash) {
  MotAccumulator acc;
  acc.update({}, {}, CostMatrix(0, 0));
  const auto m = acc.metrics();
  EXPECT_EQ(m.num_frames, 1U);
  EXPECT_TRUE(std::isnan(m.motp));
  EXPECT_THROW(acc.update(std::vector<TrackId>{"a"}, {}, CostMatrix(0, 0)), std::invalid_argument);
}

}  // namespace
}  // namespace bagbridge_eval
