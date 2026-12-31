#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <vector>

#include "pass/ClipKinds.hpp"
#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

// Two corners this close in height are the same height: the first one counts, so that a tail never
// jumps from side to side.
constexpr double SameHeight = 1e-6;
constexpr double WidestBend = 60.0;

// How deep a set of points may go: as deep as the clip already was, or as the poses it goes back
// to.
double depthLimit(ClipLibrary& library, const Take& take, const PointSet& set) {
  const Figure& figure = library.figure();
  const auto lowest = [&](const Motion& motion) {
    return std::ranges::min(bottomOf(figure, worldOf(figure.rig, motion, FramesPerTick), set));
  };
  double out = std::min(lowest(take.source->motion), -0.03 * figure.height);
  for (const std::uint32_t home : {clips::Idle, clips::Guard}) {
    if (library.has(home)) {
      out = std::min(out, lowest(library.startOf(home)));
    }
  }
  return out;
}

struct Bend {
  double angle = 0.0;
  Vec3 axis{0.0};
};

// What a part has to turn at its joint so that its lowest corner stays over the limit.
Bend bendAt(const Figure& figure, const Motion& world, std::size_t joint,
            const std::vector<Corner>& corners, std::size_t tick, double limit) {
  double lowest = Huge;
  for (const Corner& corner : corners) {
    lowest = std::min(lowest, cornerAt(world, corner, tick).y);
  }
  const Vec3 low = cornerAt(world,
                            *std::ranges::find_if(corners,
                                                  [&](const Corner& corner) {
                                                    return cornerAt(world, corner, tick).y <=
                                                           lowest + SameHeight * figure.height;
                                                  }),
                            tick);
  const Vec3 from = world.places(joint)[tick];
  const Vec3 way = low - from;
  const double length = std::max(glm::length(way), 1e-6);
  Bend out;
  if (low.y < limit - 0.005 * figure.height) {
    const double wanted = std::asin(std::clamp((limit - from.y) / length, -1.0, 1.0));
    const double is = std::asin(std::clamp(way.y / length, -1.0, 1.0));
    out.angle = std::clamp(wanted - is, 0.0, glm::radians(WidestBend));
  }
  const Vec3 flat{way.x, 0.0, way.z};
  out.axis = glm::cross(flat * (1.0 / std::max(glm::length(flat), 1e-6)), Vec3{0.0, 1.0, 0.0});
  return out;
}

// The need in time: met early and let go late, but whole at the ends of a clip that is no loop.
Line softened(const Line& need, std::size_t reach, bool loop) {
  Line out = spread(need, reach, reach, loop);
  if (loop) {
    return out;
  }
  const auto ticks = static_cast<double>(reach);
  for (std::size_t tick = 0; tick < need.size(); ++tick) {
    const double inside = ease(static_cast<double>(tick) / ticks) *
                          ease(static_cast<double>(need.size() - 1 - tick) / ticks);
    out[tick] = std::lerp(need[tick], out[tick], inside);
  }
  return out;
}

void bendPart(const Figure& figure, Take& take, std::size_t joint,
              const std::vector<Corner>& corners, double limit) {
  const Motion world = worldOf(figure.rig, take.motion, FramesPerTick);
  Line need;
  std::vector<Vec3> axes;
  for (std::size_t tick = 0; tick < take.ticks; ++tick) {
    const Bend bend = bendAt(figure, world, joint, corners, tick, limit);
    need.push_back(bend.angle);
    axes.push_back(bend.axis);
  }
  if (highest(need) < glm::radians(1.0)) {
    return;
  }
  const Line angle = softened(need, 2, take.isRound());
  std::array<Line, 3> turn;
  for (std::size_t tick = 0; tick < take.ticks; ++tick) {
    const Vec3 v = axes[tick] * angle[tick];
    turn[0].push_back(v.x);
    turn[1].push_back(v.y);
    turn[2].push_back(v.z);
  }
  const Motion smooth = worldOf(figure.rig, take.motion);
  const auto turns = take.motion.turns(joint);
  for (std::size_t frame = 0; frame < turns.size(); ++frame) {
    const Vec3 v{atFrame(turn[0], frame), atFrame(turn[1], frame), atFrame(turn[2], frame)};
    const Quat parent = figure.rig.parentTurn(smooth, joint, frame);
    turns[frame] = turnBy(glm::conjugate(parent) * v) * turns[frame];
  }
  take.turned[joint] = true;
}

} // namespace

void clearFloor(ClipLibrary& library, Take& take) {
  constexpr int Bends = 2;
  const Figure& figure = library.figure();
  const double partLimit = depthLimit(library, take, figure.every);
  for (const std::size_t joint : figure.hanging) {
    std::vector<Corner> corners;
    std::ranges::copy_if(figure.points, std::back_inserter(corners), [&](const Corner& corner) {
      return std::ranges::contains(figure.body.at[joint].below, corner.joint);
    });
    for (int again = 0; !corners.empty() && again < Bends; ++again) {
      bendPart(figure, take, joint, corners, partLimit);
    }
  }
  const double limit = depthLimit(library, take, figure.firm);
  Line need = bottomOf(figure, worldOf(figure.rig, take.motion, FramesPerTick), figure.firm);
  for (double& value : need) {
    value = std::max(limit - value, 0.0);
  }
  if (highest(need) <= 0.01 * figure.height) {
    return;
  }
  const Line rise = softened(need, 3, take.isRound());
  const auto places = take.motion.places(figure.mover);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    places[frame].y += atFrame(rise, frame);
  }
  take.moved[figure.mover] = true;
}

} // namespace dwe::polish
