#include "pass/ClipLibrary.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

#include "pass/SmoothClips.hpp"

namespace dwe::polish {

namespace {

// How far the points are from their middle.
double spreadOf(const Figure& figure, std::span<const Vec3> shape) {
  Vec3 middle{0.0};
  for (const Vec3 point : shape) {
    middle += point;
  }
  middle = middle * (1.0 / static_cast<double>(shape.size()));
  double sum = 0.0;
  for (const Vec3 point : shape) {
    sum += glm::length(point - middle);
  }
  return sum / static_cast<double>(figure.points.size());
}

} // namespace

double tallness(const Figure& figure, std::span<const Vec3> shape) {
  double low = Huge;
  double high = -Huge;
  for (std::size_t i = 0; i < shape.size(); ++i) {
    if (figure.solid[i]) {
      low = std::min(low, shape[i].y);
      high = std::max(high, shape[i].y);
    }
  }
  return high - low;
}

double atFrame(const Line& ticks, std::size_t frame) {
  const std::size_t tick = frame / FramesPerTick;
  const std::size_t part = frame % FramesPerTick;
  return part == 0 ? ticks[tick] : std::lerp(ticks[tick], ticks[tick + 1], tickOf(part));
}

const SmoothClip& ClipLibrary::clip(std::uint32_t id) {
  const auto found = clips_.find(id);
  if (found != clips_.end()) {
    return found->second;
  }
  return clips_.emplace(id, smoothClip(figure_, *figure_.rig.clips.at(id))).first->second;
}

Motion ClipLibrary::startOf(std::uint32_t id) {
  const auto found = starts_.find(id);
  return found == starts_.end() ? poseAt(clip(id).motion, 0) : found->second;
}

Motion ClipLibrary::smallest(std::span<const std::uint32_t> clips, Measure measure) {
  constexpr std::size_t Step = 3 * FramesPerTick;
  Motion out;
  double best = Huge;
  for (const std::uint32_t id : clips) {
    if (!has(id)) {
      continue;
    }
    const Motion& motion = clip(id).motion;
    for (std::size_t frame = 0; frame < motion.frames; frame += Step) {
      const double value = measure(figure_, shapeOf(figure_, motion, frame));
      // Clearly smaller: between two alike, the first.
      if (value < best - 1e-3 * figure_.height) {
        best = value;
        out = poseAt(motion, frame);
      }
    }
  }
  return out;
}

const Motion& ClipLibrary::flattest() {
  static constexpr std::array<std::uint32_t, 11> Clips{9, 43, 16, 17, 25, 15, 10, 5, 7, 12, 13};
  if (!flattest_) {
    flattest_ = smallest(Clips, tallness);
  }
  return *flattest_;
}

Motion ClipLibrary::mostFolded() {
  static constexpr std::array<std::uint32_t, 7> Clips{40, 41, 43, 9, 5, 7, 12};
  return smallest(Clips, spreadOf);
}

} // namespace dwe::polish
