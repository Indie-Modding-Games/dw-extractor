#pragma once

#include <DrawnClips.hpp>

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <vector>

#include "pass/Figure.hpp"

namespace dwe::polish {

// Poses per tick of a polished clip.
inline constexpr std::size_t FramesPerTick = DrawnFramesPerTick;

inline double tickOf(std::size_t frame) {
  return static_cast<double>(frame) / static_cast<double>(FramesPerTick);
}

// A clip of the model as a smooth motion, before anything of ours is added.
struct SmoothClip {
  Motion motion;
  std::size_t ticks = 0;
  std::size_t period = 0;              // ticks that repeat at its end, or 0
  std::optional<std::size_t> loopFrom; // the first tick of the loop it ends in
  bool moves = false;                  // whether it has any channel
  std::vector<bool> turned;            // by joint, whether the clip turns it
  std::vector<bool> moved;
};

// The clips of a model, each smoothed when it is first asked for, and the poses that others start
// or end in.
class ClipLibrary {
public:
  explicit ClipLibrary(const Figure& figure) : figure_(figure) {}

  [[nodiscard]] const Figure& figure() const { return figure_; }
  [[nodiscard]] bool has(std::uint32_t clip) const { return figure_.rig.has(clip); }
  const SmoothClip& clip(std::uint32_t id);

  // How the clip starts: as it was polished, once it is.
  Motion startOf(std::uint32_t id);
  void setStart(std::uint32_t id, Motion pose) { starts_.insert_or_assign(id, std::move(pose)); }
  // How the fall ended, when it was polished to lie down.
  [[nodiscard]] const std::optional<Motion>& fallen() const { return fallen_; }
  void setFallen(Motion pose) { fallen_ = std::move(pose); }

  // The flattest pose of its clips.
  const Motion& flattest();
  // The pose of its clips that is folded the most.
  Motion mostFolded();

private:
  using Measure = double (*)(const Figure&, std::span<const Vec3>);
  Motion smallest(std::span<const std::uint32_t> clips, Measure measure);

  const Figure& figure_;
  std::map<std::uint32_t, SmoothClip> clips_;
  std::map<std::uint32_t, Motion> starts_;
  std::optional<Motion> fallen_;
  std::optional<Motion> flattest_;
};

// How tall the solid points of a shape are.
double tallness(const Figure& figure, std::span<const Vec3> shape);
// Between the values of two ticks, for a frame.
double atFrame(const Line& ticks, std::size_t frame);

} // namespace dwe::polish
