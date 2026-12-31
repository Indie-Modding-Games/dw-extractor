#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <numbers>
#include <span>
#include <vector>

#include "pass/ClipKinds.hpp"
#include "pass/Steps.hpp"
#include "pass/TrackMeasures.hpp"

namespace dwe::polish {

namespace {

// How late each part comes, in ticks.
constexpr double LateHead = 0.7;
constexpr double LateForearm = 0.5;
constexpr double LateHand = 1.0;
constexpr double SnapDegrees = 35.0;

// A breath.
constexpr double BreathTicks = 44.0;
constexpr double BreathRise = 0.007;

// Standing still for this long lets the body breathe.
constexpr double StillStep = 0.004; // of the height, per tick
constexpr std::size_t StillTicks = 6;
constexpr double StillClip = 0.05; // the most the points of an idle that is almost still move
constexpr std::size_t LongIdle = 24;

double latenessOf(const Figure& figure, std::size_t joint) {
  const Part part = figure.body.at[joint].part;
  const std::size_t depth = figure.depth[joint];
  if (part == Part::Head) {
    return LateHead;
  }
  if (part != Part::Arm || depth == 0) {
    return 0.0;
  }
  return depth == 1 ? LateForearm : LateHand;
}

struct Breath {
  double degrees = 0.0;
  double after = 0.0; // radians of the breath
  Vec3 axis{0.0};
};

Breath breathOf(const Figure& figure, std::size_t joint) {
  const Part part = figure.body.at[joint].part;
  const bool isTip = (part == Part::Arm || part == Part::Wing) && figure.depth[joint] > 0;
  if (joint == figure.mover || isTip) {
    return {};
  }
  const Vec3 out{0.0, 0.0, meanOf(figure.body.at[joint].cloud).x < 0.0 ? -1.0 : 1.0};
  switch (part) {
  case Part::Head:
    return {1.6, 0.5, {1.0, 0.0, 0.0}};
  case Part::Arm:
    return {1.8, 0.9, out};
  case Part::Wing:
    return {3.0, 0.7, out};
  case Part::Tail:
    return {2.0, 1.1, {0.0, 1.0, 0.0}};
  default:
    return {};
  }
}

struct Movement {
  Line speed;        // of the fastest point at each frame, in heights per tick
  double mean = 0.0; // how far the points get from where they start, in heights
};

Movement movementOf(const Figure& figure, const Motion& world) {
  Movement out{.speed = Line(world.frames, 0.0), .mean = 0.0};
  for (const Corner& point : figure.points) {
    const Vec3 first = cornerAt(world, point, 0);
    Vec3 last = first;
    double most = 0.0;
    for (std::size_t frame = 1; frame < world.frames; ++frame) {
      const Vec3 here = cornerAt(world, point, frame);
      const double speed = glm::length(here - last) * FramesPerTick / figure.height;
      out.speed[frame - 1] = std::max(out.speed[frame - 1], speed);
      most = std::max(most, glm::length(here - first));
      last = here;
    }
    out.mean += most / static_cast<double>(figure.points.size()) / figure.height;
  }
  out.speed.back() = out.speed[world.frames - 2];
  return out;
}

// 1 where the body has stood still for long enough.
Line stillFrames(const Line& speed) {
  constexpr std::size_t Shortest = StillTicks * FramesPerTick;
  Line out(speed.size(), 0.0);
  std::size_t run = 0;
  for (std::size_t frame = 0; frame < speed.size(); ++frame) {
    run = speed[frame] < StillStep ? run + 1 : 0;
    if (run >= Shortest) {
      std::ranges::fill(std::span{out}.subspan(frame + 1 - Shortest, Shortest), 1.0);
    }
  }
  return out;
}

double breathsPerTick(const Take& take) {
  if (take.period == 0) {
    return 1.0 / BreathTicks;
  }
  // A whole number of breaths in the loop.
  const auto period = static_cast<double>(take.period);
  return std::max(std::nearbyint(period / BreathTicks), 1.0) / period;
}

} // namespace

void trail(const Figure& figure, Take& take) {
  constexpr std::size_t Shortest = 12;
  if (take.period == 0 && take.ticks < Shortest) {
    return;
  }
  Motion& motion = take.motion;
  // The parts that snap round in a tick keep their timing: late pieces would cross.
  std::map<Part, double> snaps;
  for (const std::size_t joint : figure.body.joints) {
    double& snap = snaps[figure.body.at[joint].part];
    snap = std::max(snap, snapOf(motion.turns(joint)));
  }
  const auto last = static_cast<double>(take.ticks - 1);
  for (const std::size_t joint : figure.body.joints) {
    const double snap = snaps[figure.body.at[joint].part];
    const double late = latenessOf(figure, joint) * std::clamp(2.0 - snap / SnapDegrees, 0.0, 1.0);
    if (late == 0.0 || !take.turned[joint]) {
      continue;
    }
    const auto turns = motion.turns(joint);
    const std::vector<Quat> was{turns.begin(), turns.end()};
    for (std::size_t frame = 0; frame < turns.size(); ++frame) {
      const double tick = tickOf(frame);
      double from = tick - late;
      if (take.period == 0) {
        from = tick - late * ease(tick / 2.0) * ease(take.left(frame) / 3.0);
      } else if (from < last - static_cast<double>(take.period)) {
        from += static_cast<double>(take.period);
      }
      from = std::clamp(from, 0.0, last) * FramesPerTick;
      const std::size_t before = std::min(static_cast<std::size_t>(from), turns.size() - 2);
      turns[frame] = blend(was[before], was[before + 1], from - static_cast<double>(before));
    }
  }
}

Line stillness(const Figure& figure, const Take& take, const Motion& world) {
  const Movement movement = movementOf(figure, world);
  const Line still = stillFrames(movement.speed);
  Line out(still.size(), 0.0);
  if (take.period > 0) {
    double share = 0.0;
    for (const double value : still) {
      share += value / static_cast<double>(still.size());
    }
    std::ranges::fill(out, share > 0.4 ? share : 0.0);
  } else {
    constexpr std::size_t Half = StillTicks * FramesPerTick / 2;
    const Line soft = smoothed(padded(still, Half, false), bell(2 * Half + 1));
    for (std::size_t frame = 0; frame < out.size(); ++frame) {
      out[frame] = std::min(soft[frame], still[frame]) * ease(tickOf(frame) / 4.0) *
                   ease(take.left(frame) / 4.0);
    }
  }
  if (clips::idles(take.id) && take.period >= LongIdle && movement.mean < StillClip) {
    for (double& value : out) {
      value = std::max(value, 1.0 - movement.mean / StillClip);
    }
  }
  return out;
}

void breathe(const Figure& figure, Take& take, const Line& still) {
  if (highest(still) <= 0.05) {
    return;
  }
  Motion& motion = take.motion;
  const double pace = breathsPerTick(take) * 2.0 * std::numbers::pi;
  const Motion world = worldOf(figure.rig, motion);
  for (const std::size_t joint : figure.body.joints) {
    const Breath breath = breathOf(figure, joint);
    if (breath.degrees == 0.0) {
      continue;
    }
    const auto turns = motion.turns(joint);
    for (std::size_t frame = 0; frame < turns.size(); ++frame) {
      const double angle = glm::radians(breath.degrees) * still[frame] *
                           std::sin(pace * tickOf(frame) - breath.after);
      const Quat parent = figure.rig.parentTurn(world, joint, frame);
      turns[frame] = turnBy(glm::conjugate(parent) * (breath.axis * angle)) * turns[frame];
    }
    take.turned[joint] = true;
  }
  const bool floats = figure.body.lift > 0.04 && figure.body.legs.empty();
  if (figure.limbs.empty() && !floats) {
    return;
  }
  const double rise = BreathRise * (figure.body.legs.empty() ? 3.0 : 1.0) * figure.height;
  const auto places = motion.places(figure.mover);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    places[frame].y -= rise * still[frame] * (0.5 - 0.5 * std::cos(pace * tickOf(frame)));
  }
  take.moved[figure.mover] = true;
}

} // namespace dwe::polish
