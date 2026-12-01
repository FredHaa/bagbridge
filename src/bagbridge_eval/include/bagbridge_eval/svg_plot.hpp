#pragma once

#include <string>
#include <vector>

namespace bagbridge_eval {

struct PlotSeries {
  std::vector<double> x;
  std::vector<double> y;
  std::string color;  ///< Any SVG colour, e.g. "#1f77b4".
};

struct PlotPanel {
  std::string title;
  std::vector<PlotSeries> series;
  std::vector<double> reference_lines;  ///< Horizontal dashed lines (e.g. proxemic zones).
};

/// Side-by-side line plots with shared axes, as a standalone SVG document (no dependencies).
[[nodiscard]] std::string render_svg(const std::vector<PlotPanel>& panels, double x_max, const std::string& x_label,
                                     const std::string& y_label);

}  // namespace bagbridge_eval
