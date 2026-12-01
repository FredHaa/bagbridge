#include "bagbridge_eval/svg_plot.hpp"

#include <algorithm>
#include <cmath>
#include <format>

namespace bagbridge_eval {

namespace {

/// Tick spacing of 1, 2 or 5 times a power of ten giving about `target` ticks.
double nice_step(double range, int target) {
  const double raw = range / target;
  const double mag = std::pow(10.0, std::floor(std::log10(raw)));
  for (const double m : {1.0, 2.0, 5.0, 10.0}) {
    if (raw <= m * mag) return m * mag;
  }
  return 10.0 * mag;
}

std::string label(double v) { return std::format("{:g}", std::round(v * 1e6) / 1e6); }

}  // namespace

std::string render_svg(const std::vector<PlotPanel>& panels, double x_max, const std::string& x_label,
                       const std::string& y_label) {
  constexpr double kPanelW = 520;
  constexpr double kPanelH = 340;
  constexpr double kLeft = 70;
  constexpr double kTop = 40;
  constexpr double kGap = 30;
  constexpr double kBottom = 60;

  double y_max = 0;
  for (const auto& p : panels) {
    for (const auto& s : p.series) {
      for (std::size_t i = 0; i < s.x.size(); ++i) {
        if (s.x[i] <= x_max && std::isfinite(s.y[i])) y_max = std::max(y_max, s.y[i]);
      }
    }
    for (const double r : p.reference_lines) y_max = std::max(y_max, r);
  }
  y_max = y_max > 0 ? y_max * 1.05 : 1.0;
  const double x_step = nice_step(x_max, 5);
  const double y_step = nice_step(y_max, 6);

  const double width = kLeft + static_cast<double>(panels.size()) * (kPanelW + kGap);
  const double height = kTop + kPanelH + kBottom;
  std::string svg = std::format(
      R"(<svg xmlns="http://www.w3.org/2000/svg" width="{0}" height="{1}" viewBox="0 0 {0} {1}" font-family="sans-serif" font-size="14">)"
      "\n<rect width=\"100%\" height=\"100%\" fill=\"white\"/>\n",
      width, height);

  for (std::size_t k = 0; k < panels.size(); ++k) {
    const auto& p = panels[k];
    const double ox = kLeft + static_cast<double>(k) * (kPanelW + kGap);
    const auto sx = [&](double x) { return ox + x / x_max * kPanelW; };
    const auto sy = [&](double y) { return kTop + kPanelH - y / y_max * kPanelH; };

    svg += std::format(R"(<text x="{}" y="{}" text-anchor="middle" font-size="16">{}</text>)" "\n", ox + kPanelW / 2,
                       kTop - 12, p.title);
    for (double x = 0; x <= x_max + 1e-9; x += x_step) {
      svg += std::format(R"(<line x1="{0}" y1="{1}" x2="{0}" y2="{2}" stroke="#ddd"/><text x="{0}" y="{3}" text-anchor="middle">{4}</text>)" "\n",
                         sx(x), kTop, kTop + kPanelH, kTop + kPanelH + 18, label(x));
    }
    for (double y = 0; y <= y_max + 1e-9; y += y_step) {
      svg += std::format(R"(<line x1="{0}" y1="{1}" x2="{2}" y2="{1}" stroke="#ddd"/>)" "\n", ox, sy(y), ox + kPanelW);
      if (k == 0) {
        svg += std::format(R"(<text x="{}" y="{}" text-anchor="end">{}</text>)" "\n", ox - 6, sy(y) + 5, label(y));
      }
    }
    for (const double r : p.reference_lines) {
      svg += std::format(R"(<line x1="{0}" y1="{1}" x2="{2}" y2="{1}" stroke="black" stroke-dasharray="6 4"/>)" "\n",
                         ox, sy(r), ox + kPanelW);
    }
    for (const auto& s : p.series) {
      std::string points;
      for (std::size_t i = 0; i < s.x.size(); ++i) {
        if (s.x[i] > x_max || !std::isfinite(s.y[i])) continue;
        points += std::format("{:.2f},{:.2f} ", sx(s.x[i]), sy(s.y[i]));
      }
      svg += std::format(R"(<polyline fill="none" stroke="{}" stroke-width="1.5" points="{}"/>)" "\n", s.color, points);
    }
    svg += std::format(R"(<rect x="{}" y="{}" width="{}" height="{}" fill="none" stroke="black"/>)" "\n", ox, kTop,
                       kPanelW, kPanelH);
    svg += std::format(R"(<text x="{}" y="{}" text-anchor="middle">{}</text>)" "\n", ox + kPanelW / 2,
                       kTop + kPanelH + 42, x_label);
  }
  svg += std::format(R"svg(<text transform="translate(20 {}) rotate(-90)" text-anchor="middle">{}</text>)svg" "\n",
                     kTop + kPanelH / 2, y_label);
  svg += "</svg>\n";
  return svg;
}

}  // namespace bagbridge_eval
