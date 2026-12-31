#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "pass/PolishMath.hpp"

namespace dwe::polish {

// Several numbers per point, point by point.
struct Track {
  std::size_t width = 0;
  Line values;

  [[nodiscard]] std::size_t count() const { return values.size() / width; }
  [[nodiscard]] double at(std::size_t point, std::size_t number) const {
    return values[point * width + number];
  }
  [[nodiscard]] std::span<const double> point(std::size_t index) const {
    return std::span{values}.subspan(index * width, width);
  }
  void add(std::span<const double> point) {
    values.insert(values.end(), point.begin(), point.end());
  }
};

// A smooth curve through the keys (x, rising) at the times asked for, which never swings past a
// key. A change of about `snap` within a tick or two stays straight and quick.
Track curveThrough(const Line& x, const Track& keys, const Line& times, double snap);

// The same clip as a curve: finds the poses that one pose per tick was made of, those a straight
// line misses by more than `error`, and passes the curve through them. The last `period` ticks
// repeat, when it is not 0.
Track curveOf(const Track& ticks, std::size_t period, double error, double snap, const Line& times);

} // namespace dwe::polish
