#pragma once

#include <CoreMath.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

namespace dwe::polish {

// The pass adds up many small turns, so it works in double precision.
using Vec3 = glm::dvec3;
using Quat = glm::dquat;
// One number per frame or per tick.
using Line = std::vector<double>;

inline constexpr Quat NoTurn{1.0, 0.0, 0.0, 0.0};
inline constexpr double Tiny = 1e-12;
// Larger than any length of a model.
inline constexpr double Huge = 9e99;

inline Vec3 unit(Vec3 v) {
  return v * (1.0 / std::max(glm::length(v), Tiny));
}
inline Quat unit(Quat q) {
  return q * (1.0 / std::max(std::sqrt(glm::dot(q, q)), Tiny));
}
inline double largest(Vec3 v) {
  return std::max({std::abs(v.x), std::abs(v.y), std::abs(v.z)});
}
inline double largest(Quat q) {
  return std::max({std::abs(q.x), std::abs(q.y), std::abs(q.z), std::abs(q.w)});
}

// A turn written as its axis times its angle in radians, and back (the short way round).
inline Quat turnBy(Vec3 v) {
  const double angle = glm::length(v);
  const double scale = angle > 1e-9 ? std::sin(angle / 2.0) / angle : 0.5;
  return Quat{std::cos(angle / 2.0), v.x * scale, v.y * scale, v.z * scale};
}
inline Vec3 turnVector(Quat q) {
  if (q.w < 0.0) {
    q = -q;
  }
  const Vec3 v{q.x, q.y, q.z};
  const double sine = glm::length(v);
  return v * (sine > 1e-9 ? 2.0 * std::atan2(sine, q.w) / sine : 2.0);
}
// The turn on the same side as another: q and -q are the same turn.
inline Quat near(Quat q, Quat other) {
  return glm::dot(q, other) < 0.0 ? -q : q;
}
inline Quat blend(Quat a, Quat b, double share) {
  return unit(a + (near(b, a) - a) * share);
}
inline Quat turnBetween(Vec3 from, Vec3 to) {
  from = unit(from);
  to = unit(to);
  const Vec3 axis = glm::cross(from, to);
  return unit(Quat{1.0 + glm::dot(from, to) + 1e-9, axis.x, axis.y, axis.z});
}

// 0 to 1 with a soft start and end.
inline double ease(double u) {
  u = std::clamp(u, 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}

double percentile(Line values, double percent);
double highest(std::span<const double> values);

// A bell of `count` points that starts and ends at zero.
Line bell(std::size_t count);
// The line `by` points longer on each side: round the loop, or with its ends repeated.
Line padded(std::span<const double> line, std::size_t by, bool loop);
// The weighted mean over a window, for a line padded by half of it: the line without the padding.
Line smoothed(std::span<const double> wide, std::span<const double> window);
// The highest value nearby, then a soft mean: a short need is met early and let go late.
Line spread(std::span<const double> need, std::size_t reach, std::size_t half, bool loop);

} // namespace dwe::polish
