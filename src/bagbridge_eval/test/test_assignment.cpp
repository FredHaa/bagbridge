#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <random>

#include "bagbridge_eval/assignment.hpp"

namespace bagbridge_eval {
namespace {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Exhaustive search: most allowed pairs first, then the lowest total cost.
std::pair<std::size_t, double> brute_force(const CostMatrix& c) {
  std::pair<std::size_t, double> best{0, 0.0};
  std::vector<bool> used(c.cols(), false);
  const std::function<void(std::size_t, std::size_t, double)> rec = [&](std::size_t r, std::size_t n, double cost) {
    if (r == c.rows()) {
      if (n > best.first || (n == best.first && cost < best.second)) best = {n, cost};
      return;
    }
    rec(r + 1, n, cost);  // leave row r unassigned
    for (std::size_t j = 0; j < c.cols(); ++j) {
      if (used[j] || !std::isfinite(c(r, j))) continue;
      used[j] = true;
      rec(r + 1, n + 1, cost + c(r, j));
      used[j] = false;
    }
  };
  rec(0, 0, 0.0);
  return best;
}

TEST(Assignment, MatchesExhaustiveSearchOnRandomRectangularProblems) {
  std::mt19937 rng(42);
  std::uniform_int_distribution<std::size_t> size(0, 5);
  std::uniform_real_distribution<double> cost(-2.0, 5.0);
  std::bernoulli_distribution forbidden(0.3);
  for (int iter = 0; iter < 2000; ++iter) {
    CostMatrix c(size(rng), size(rng));
    for (std::size_t r = 0; r < c.rows(); ++r) {
      for (std::size_t j = 0; j < c.cols(); ++j) c(r, j) = forbidden(rng) ? kNaN : cost(rng);
    }
    const auto pairs = solve_assignment(c);
    double total = 0;
    std::vector<bool> rows(c.rows()), cols(c.cols());
    for (const auto& [r, j] : pairs) {
      ASSERT_FALSE(rows[r] || cols[j]) << "row or column used twice";
      ASSERT_TRUE(std::isfinite(c(r, j))) << "forbidden pair returned";
      rows[r] = cols[j] = true;
      total += c(r, j);
    }
    const auto [n, best] = brute_force(c);
    ASSERT_EQ(pairs.size(), n) << "iteration " << iter;
    ASSERT_NEAR(total, best, 1e-9) << "iteration " << iter;
  }
}

TEST(Assignment, PrefersMorePairsOverLowerCost) {
  // Pairing (0,0) alone costs 1; pairing both costs 100 + 100 but matches two.
  CostMatrix c(2, 2);
  c(0, 0) = 1, c(0, 1) = 100, c(1, 0) = 100;
  EXPECT_EQ(solve_assignment(c), (std::vector<std::pair<std::size_t, std::size_t>>{{0, 1}, {1, 0}}));
}

TEST(Assignment, EdgeCases) {
  EXPECT_TRUE(solve_assignment(CostMatrix(0, 3)).empty());
  EXPECT_TRUE(solve_assignment(CostMatrix(2, 2)).empty());  // all forbidden
  CostMatrix tall(3, 1);
  tall(0, 0) = 5, tall(1, 0) = 2, tall(2, 0) = 9;
  EXPECT_EQ(solve_assignment(tall), (std::vector<std::pair<std::size_t, std::size_t>>{{1, 0}}));
}

}  // namespace
}  // namespace bagbridge_eval
