#pragma once

#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace bagbridge_eval {

/// Dense row-major matrix of doubles. Non-finite entries (NaN) mark forbidden pairs.
class CostMatrix {
public:
  CostMatrix() = default;
  CostMatrix(std::size_t rows, std::size_t cols, double fill = std::numeric_limits<double>::quiet_NaN())
      : rows_(rows), cols_(cols), data_(rows * cols, fill) {}

  [[nodiscard]] std::size_t rows() const noexcept { return rows_; }
  [[nodiscard]] std::size_t cols() const noexcept { return cols_; }
  [[nodiscard]] double& operator()(std::size_t r, std::size_t c) { return data_[r * cols_ + c]; }
  [[nodiscard]] double operator()(std::size_t r, std::size_t c) const { return data_[r * cols_ + c]; }

private:
  std::size_t rows_ = 0;
  std::size_t cols_ = 0;
  std::vector<double> data_;
};

/// Rectangular linear sum assignment with forbidden pairs.
///
/// Returns (row, col) pairs, sorted by row, that first maximise the number of allowed pairs
/// and then minimise their total cost — the semantics of motmetrics' `linear_sum_assignment`.
/// The solver is the shortest augmenting path algorithm used by SciPy >= 1.4 (D. F. Crouse,
/// "On implementing 2D rectangular assignment algorithms", 2016), with the same tie-breaking,
/// so equal-cost alternatives resolve the same way as in the Python evaluation.
[[nodiscard]] std::vector<std::pair<std::size_t, std::size_t>> solve_assignment(const CostMatrix& costs);

}  // namespace bagbridge_eval
