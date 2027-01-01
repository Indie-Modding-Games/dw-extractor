#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "pass/ClipLibrary.hpp"

namespace dwe::polish {

// A clip on its way through the pass.
struct Take {
  // A loop shorter than this counts as none.
  static constexpr std::size_t ShortestLoop = 4;

  Take(std::uint32_t clip, const SmoothClip& from)
      : id(clip), source(&from), motion(from.motion), ticks(from.ticks),
        period(from.period < ShortestLoop ? 0 : from.period), loopFrom(from.loopFrom),
        turned(from.turned), moved(from.moved) {}

  [[nodiscard]] std::size_t frames() const { return motion.frames; }
  [[nodiscard]] double left(std::size_t frame) const {
    return static_cast<double>(ticks - 1) - tickOf(frame);
  }
  // Whether the whole clip is one loop, so that its two ends meet.
  [[nodiscard]] bool isRound() const { return period == ticks - 1; }

  std::uint32_t id = 0;
  const SmoothClip* source = nullptr;
  Motion motion;
  std::size_t ticks = 0;
  std::size_t period = 0;
  std::optional<std::size_t> loopFrom;
  std::vector<bool> turned;
  std::vector<bool> moved;
  std::optional<Motion> feet; // where a gesture of ours wants them, in world space
  bool lies = false;          // ends in our own rest on the ground
  bool crouches = false;      // a rest on its own feet
};

} // namespace dwe::polish
