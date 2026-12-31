#include "pass/PolishMath.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numbers>
#include <numeric>
#include <span>

namespace dwe::polish {

double percentile(Line values, double percent) {
  std::ranges::sort(values);
  const double at = percent / 100.0 * static_cast<double>(values.size() - 1);
  const auto below = static_cast<std::size_t>(at);
  if (below + 1 >= values.size()) {
    return values.back();
  }
  return std::lerp(values[below], values[below + 1], at - static_cast<double>(below));
}

double highest(std::span<const double> values) {
  return *std::ranges::max_element(values);
}

Line bell(std::size_t count) {
  Line out;
  for (std::size_t i = 0; i < count; ++i) {
    const double turn = static_cast<double>(i) / static_cast<double>(count - 1);
    out.push_back(0.5 - 0.5 * std::cos(2.0 * std::numbers::pi * turn));
  }
  return out;
}

Line padded(std::span<const double> line, std::size_t by, bool loop) {
  const std::size_t count = line.size();
  Line out;
  out.reserve(count + 2 * by);
  for (std::size_t i = 0; i < count + 2 * by; ++i) {
    const std::size_t round = (i + count * by - by) % count;
    const std::size_t inside = std::clamp(i, by, by + count - 1) - by;
    out.push_back(line[loop ? round : inside]);
  }
  return out;
}

Line smoothed(std::span<const double> wide, std::span<const double> window) {
  const double sum = std::accumulate(window.begin(), window.end(), 0.0);
  Line out;
  for (std::size_t i = 0; i + window.size() <= wide.size(); ++i) {
    const auto part = wide.subspan(i, window.size());
    out.push_back(std::inner_product(part.begin(), part.end(), window.begin(), 0.0) / sum);
  }
  return out;
}

Line spread(std::span<const double> need, std::size_t reach, std::size_t half, bool loop) {
  const Line wide = padded(need, reach + half, loop);
  Line top;
  for (std::size_t i = 0; i + 2 * reach < wide.size(); ++i) {
    top.push_back(highest(std::span{wide}.subspan(i, 2 * reach + 1)));
  }
  const Line window = bell(2 * half + 3);
  return smoothed(top, std::span{window}.subspan(1, 2 * half + 1));
}

} // namespace dwe::polish
