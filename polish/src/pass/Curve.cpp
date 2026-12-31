#include "pass/Curve.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace dwe::polish {

namespace {

// How far a point is from the straight line between two others.
double missBy(const Track& track, std::size_t from, std::size_t to, std::size_t point) {
  const double share = static_cast<double>(point - from) / static_cast<double>(to - from);
  double most = 0.0;
  for (std::size_t i = 0; i < track.width; ++i) {
    const double straight = track.at(from, i) + (track.at(to, i) - track.at(from, i)) * share;
    most = std::max(most, std::abs(track.at(point, i) - straight));
  }
  return most;
}

// The poses a dense track was made of: the farthest point from the straight line, again and again.
std::vector<std::size_t> keysOf(const Track& track, double error) {
  std::vector<std::size_t> keys{0, track.count() - 1};
  std::vector<std::pair<std::size_t, std::size_t>> open{{0, track.count() - 1}};
  while (!open.empty()) {
    const auto [from, to] = open.back();
    open.pop_back();
    double most = error;
    std::size_t farthest = to;
    for (std::size_t point = from + 1; point < to; ++point) {
      const double miss = missBy(track, from, to, point);
      if (miss > most) {
        most = miss;
        farthest = point;
      }
    }
    if (farthest != to) {
      keys.push_back(farthest);
      open.emplace_back(from, farthest);
      open.emplace_back(farthest, to);
    }
  }
  std::ranges::sort(keys);
  const auto repeated = std::ranges::unique(keys);
  keys.erase(repeated.begin(), repeated.end());
  return keys;
}

// The slope at each key that keeps the curve between its neighbours (Fritsch and Carlson).
Track slopesOf(const Line& x, const Track& keys) {
  Track out{keys.width, Line(keys.values.size(), 0.0)};
  for (std::size_t key = 1; key + 1 < keys.count(); ++key) {
    const double before = x[key] - x[key - 1];
    const double after = x[key + 1] - x[key];
    for (std::size_t i = 0; i < keys.width; ++i) {
      const double in = (keys.at(key, i) - keys.at(key - 1, i)) / before;
      const double out0 = (keys.at(key + 1, i) - keys.at(key, i)) / after;
      if (in * out0 > 0.0) {
        const double w1 = 2.0 * after + before;
        const double w2 = after + 2.0 * before;
        out.values[key * keys.width + i] = (w1 + w2) / (w1 / in + w2 / out0);
      }
    }
  }
  return out;
}

// How straight to go from a key to the next, 0 to 1: a big change within a tick or two is a snap.
double straightness(const Track& keys, std::size_t key, double span, double snap) {
  constexpr double SlowTicks = 2.5;
  if (span >= SlowTicks) {
    return 0.0;
  }
  double sum = 0.0;
  for (std::size_t i = 0; i < keys.width; ++i) {
    const double change = keys.at(key + 1, i) - keys.at(key, i);
    sum += change * change;
  }
  return std::clamp(std::sqrt(sum) / snap * 2.0 - 1.0, 0.0, 1.0) * std::min(SlowTicks - span, 1.0);
}

// The point of a loop where it turns the sharpest, so that its seam is a point like any other.
std::size_t sharpest(const Track& ticks, std::size_t period) {
  const std::size_t start = ticks.count() - period;
  std::size_t out = 0;
  double most = -1.0;
  for (std::size_t tick = 0; tick < period; ++tick) {
    const auto before = ticks.point(start + (tick + period - 1) % period);
    const auto here = ticks.point(start + tick);
    const auto after = ticks.point(start + (tick + 1) % period);
    double turn = 0.0;
    for (std::size_t i = 0; i < ticks.width; ++i) {
      turn = std::max(turn, std::abs(after[i] - 2.0 * here[i] + before[i]));
    }
    if (turn > most) {
      most = turn;
      out = tick;
    }
  }
  return out;
}

} // namespace

Track curveThrough(const Line& x, const Track& keys, const Line& times, double snap) {
  Track out{keys.width, {}};
  if (keys.count() == 1) {
    for (std::size_t i = 0; i < times.size(); ++i) {
      out.add(keys.point(0));
    }
    return out;
  }
  const Track slopes = slopesOf(x, keys);
  std::size_t key = 0;
  for (const double time : times) {
    while (key + 2 < keys.count() && time > x[key + 1]) {
      ++key;
    }
    const double span = x[key + 1] - x[key];
    const double u = std::clamp((time - x[key]) / span, 0.0, 1.0);
    const double v = 1.0 - u;
    const double from = (1.0 + 2.0 * u) * v * v;
    const double fromSlope = u * v * v * span;
    const double to = u * u * (3.0 - 2.0 * u);
    const double toSlope = u * u * (u - 1.0) * span;
    const double straight = straightness(keys, key, span, snap);
    for (std::size_t i = 0; i < keys.width; ++i) {
      const double curved = from * keys.at(key, i) + fromSlope * slopes.at(key, i) +
                            to * keys.at(key + 1, i) + toSlope * slopes.at(key + 1, i);
      const double line = keys.at(key, i) + (keys.at(key + 1, i) - keys.at(key, i)) * u;
      out.values.push_back((1.0 - straight) * curved + straight * line);
    }
  }
  return out;
}

Track curveOf(const Track& ticks, std::size_t period, double error, double snap,
              const Line& times) {
  Line x;
  Track keys{ticks.width, {}};
  if (period == 0) {
    for (const std::size_t key : keysOf(ticks, error)) {
      x.push_back(static_cast<double>(key));
      keys.add(ticks.point(key));
    }
    return curveThrough(x, keys, times, snap);
  }
  // Two rounds before the last one, so that the curve is already in its loop when it starts.
  constexpr int Rounds = 3;
  const std::size_t start = ticks.count() - period;
  const std::size_t corner = sharpest(ticks, period);
  Track round{ticks.width, {}};
  for (std::size_t tick = 0; tick <= period; ++tick) {
    round.add(ticks.point(start + (corner + tick) % period));
  }
  const auto found = keysOf(round, error);
  for (int turn = Rounds - 1; turn >= 0; --turn) {
    for (const std::size_t key : std::span{found}.first(found.size() - (turn > 0 ? 1 : 0))) {
      x.push_back(static_cast<double>(key + corner + start) - static_cast<double>(period) * turn);
      keys.add(round.point(key));
    }
  }
  return curveThrough(x, keys, times, snap);
}

} // namespace dwe::polish
