#include "bagbridge_eval/assignment.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace bagbridge_eval {

namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

/// One Dijkstra-like search for a shortest augmenting path from row `i` (Crouse, Algorithm 1).
/// Returns the sink column, or -1 if none is reachable.
std::ptrdiff_t augmenting_path(std::size_t nc, const std::vector<double>& cost, std::vector<double>& u,
                               std::vector<double>& v, std::vector<std::ptrdiff_t>& path,
                               std::vector<std::ptrdiff_t>& row4col, std::vector<double>& shortest,
                               std::size_t i, std::vector<bool>& sr, std::vector<bool>& sc,
                               std::vector<std::size_t>& remaining, double& min_val) {
  min_val = 0;
  std::size_t num_remaining = nc;
  // Filled in reverse, as in SciPy: this decides which of several equal candidates wins.
  for (std::size_t it = 0; it < nc; ++it) remaining[it] = nc - it - 1;
  std::fill(sr.begin(), sr.end(), false);
  std::fill(sc.begin(), sc.end(), false);
  std::fill(shortest.begin(), shortest.end(), kInf);

  std::ptrdiff_t sink = -1;
  while (sink == -1) {
    std::size_t index = 0;
    bool found = false;
    double lowest = kInf;
    sr[i] = true;
    for (std::size_t it = 0; it < num_remaining; ++it) {
      const std::size_t j = remaining[it];
      const double r = min_val + cost[i * nc + j] - u[i] - v[j];
      if (r < shortest[j]) {
        path[j] = static_cast<std::ptrdiff_t>(i);
        shortest[j] = r;
      }
      // Among equally short paths prefer one ending in an unassigned column.
      if (shortest[j] < lowest || (shortest[j] == lowest && row4col[j] == -1)) {
        lowest = shortest[j];
        index = it;
        found = true;
      }
    }
    min_val = lowest;
    if (!found || min_val == kInf) return -1;

    const std::size_t j = remaining[index];
    if (row4col[j] == -1) sink = static_cast<std::ptrdiff_t>(j);
    else i = static_cast<std::size_t>(row4col[j]);
    sc[j] = true;
    remaining[index] = remaining[--num_remaining];
  }
  return sink;
}

/// Minimum-cost assignment of every row of a finite nr x nc matrix (nr <= nc).
std::vector<std::ptrdiff_t> solve_finite(std::size_t nr, std::size_t nc, const std::vector<double>& cost) {
  std::vector<double> u(nr, 0.0);
  std::vector<double> v(nc, 0.0);
  std::vector<double> shortest(nc);
  std::vector<std::ptrdiff_t> path(nc, -1);
  std::vector<std::ptrdiff_t> col4row(nr, -1);
  std::vector<std::ptrdiff_t> row4col(nc, -1);
  std::vector<bool> sr(nr);
  std::vector<bool> sc(nc);
  std::vector<std::size_t> remaining(nc);

  for (std::size_t cur = 0; cur < nr; ++cur) {
    double min_val = 0;
    const auto sink = augmenting_path(nc, cost, u, v, path, row4col, shortest, cur, sr, sc, remaining, min_val);
    if (sink < 0) throw std::runtime_error("assignment problem is infeasible");

    // Update the dual variables.
    u[cur] += min_val;
    for (std::size_t r = 0; r < nr; ++r) {
      if (sr[r] && r != cur) u[r] += min_val - shortest[static_cast<std::size_t>(col4row[r])];
    }
    for (std::size_t c = 0; c < nc; ++c) {
      if (sc[c]) v[c] -= min_val - shortest[c];
    }
    // Augment the previous solution along the path.
    auto j = sink;
    for (;;) {
      const auto r = path[static_cast<std::size_t>(j)];
      row4col[static_cast<std::size_t>(j)] = r;
      std::swap(col4row[static_cast<std::size_t>(r)], j);
      if (r == static_cast<std::ptrdiff_t>(cur)) break;
    }
  }
  return col4row;
}

}  // namespace

std::vector<std::pair<std::size_t, std::size_t>> solve_assignment(const CostMatrix& costs) {
  const std::size_t rows = costs.rows();
  const std::size_t cols = costs.cols();
  if (rows == 0 || cols == 0) return {};

  // Forbidden pairs become one large constant chosen so that using one is always worse than
  // any assignment with more allowed pairs (motmetrics.lap.add_expensive_edges).
  double max_abs = -1;
  bool any_invalid = false;
  for (std::size_t r = 0; r < rows; ++r) {
    for (std::size_t c = 0; c < cols; ++c) {
      if (std::isfinite(costs(r, c))) max_abs = std::max(max_abs, std::abs(costs(r, c)));
      else any_invalid = true;
    }
  }
  if (max_abs < 0) return {};  // nothing allowed
  const double large = 2.0 * static_cast<double>(std::min(rows, cols)) * (max_abs + 1.0) + 1.0;

  // The solver needs at least as many columns as rows; transpose otherwise.
  const bool transpose = cols < rows;
  const std::size_t nr = transpose ? cols : rows;
  const std::size_t nc = transpose ? rows : cols;
  std::vector<double> finite(nr * nc);
  for (std::size_t r = 0; r < nr; ++r) {
    for (std::size_t c = 0; c < nc; ++c) {
      const double x = transpose ? costs(c, r) : costs(r, c);
      finite[r * nc + c] = (any_invalid && !std::isfinite(x)) ? large : x;
    }
  }
  const auto col4row = solve_finite(nr, nc, finite);

  std::vector<std::pair<std::size_t, std::size_t>> out;
  for (std::size_t r = 0; r < nr; ++r) {
    const auto c = static_cast<std::size_t>(col4row[r]);
    out.emplace_back(transpose ? c : r, transpose ? r : c);
  }
  std::ranges::sort(out);
  // Drop forbidden pairs the solver had to use to complete the assignment.
  std::erase_if(out, [&](const auto& p) { return !std::isfinite(costs(p.first, p.second)); });
  return out;
}

}  // namespace bagbridge_eval
