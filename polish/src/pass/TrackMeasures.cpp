#include "pass/TrackMeasures.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "pass/ClipLibrary.hpp"

namespace dwe::polish {

double snapOf(std::span<const Quat> turns) {
  double least = 1.0;
  for (std::size_t frame = 0; frame + FramesPerTick < turns.size(); ++frame) {
    least = std::min(least, std::abs(glm::dot(turns[frame + FramesPerTick], turns[frame])));
  }
  return glm::degrees(2.0 * std::acos(std::clamp(least, 0.0, 1.0)));
}

double jerkOf(std::span<const Vec3> places) {
  double most = 0.0;
  for (std::size_t frame = 0; frame + 2 < places.size(); ++frame) {
    most = std::max(most, largest(places[frame + 2] - 2.0 * places[frame + 1] + places[frame]));
  }
  return most;
}

} // namespace dwe::polish
