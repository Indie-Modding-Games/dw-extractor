#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include "pass/ClipKinds.hpp"
#include "pass/Curve.hpp"
#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

// Our own knock-back: its strength over the clip, and the turn of each part at full strength.
constexpr std::array<double, 7> KnockTimes{0.0, 0.055, 0.15, 0.32, 0.5, 0.7, 1.0};
constexpr std::array<double, 7> KnockStrength{0.0, 1.0, 0.82, 0.38, -0.1, 0.04, 0.0};
constexpr double KnockDip = 0.05;

// A hit that moves less than this gets our knock-back, or more of its own.
constexpr double StillHit = 0.15;
constexpr double WeakHit = 0.38;
constexpr double MostGain = 2.4;
constexpr double WidestTurn = 60.0;

// The push, in units, and its limits.
constexpr double Push = 380.0;
constexpr double LeastPush = 0.6;
constexpr double MostPush = 1.7;
constexpr double PushTicks = 10.0;
constexpr double OwnPush = 0.2; // a clip that already travels this much keeps its own

struct Knock {
  double degrees = 0.0;
  double late = 0.0; // ticks
  Vec3 axis{1.0, 0.0, 0.0};
  bool turnsRound = true; // the other way for a hit from behind
};

Knock knockOf(const Figure& figure, std::size_t joint) {
  const Body& body = figure.body;
  const Part part = body.at[joint].part;
  const double side = meanOf(body.at[joint].cloud).x < 0.0 ? -1.0 : 1.0;
  const std::size_t depth = figure.depth[joint];
  if (joint == figure.mover) {
    return {.degrees = -13.0};
  }
  if (joint == body.trunk) {
    return {.degrees = -10.0, .late = 0.5};
  }
  if (joint == body.head) {
    return {.degrees = -24.0, .late = 1.0};
  }
  if (part == Part::Arm && depth < 2) {
    return {.degrees = depth == 0 ? 26.0 : -18.0,
            .late = depth == 0 ? 1.0 : 2.0,
            .axis = {-0.4, 0.0, 0.9 * side},
            .turnsRound = false};
  }
  if (part == Part::Wing && depth == 0) {
    return {.degrees = 20.0, .late = 0.8, .axis = {0.0, 0.0, side}, .turnsRound = false};
  }
  if (part == Part::Tail || part == Part::Ear) {
    return {.degrees = part == Part::Tail ? 9.0 : -12.0, .late = 1.5};
  }
  return {};
}

Line knockLine(const Take& take, double late) {
  Line x;
  Line times;
  const Track keys{1, {KnockStrength.begin(), KnockStrength.end()}};
  for (const double time : KnockTimes) {
    x.push_back(time * static_cast<double>(take.ticks - 1));
  }
  for (std::size_t frame = 0; frame < take.frames(); ++frame) {
    times.push_back(std::max(tickOf(frame) - late, 0.0));
  }
  Line out = curveThrough(x, keys, times, Huge).values;
  for (std::size_t frame = 0; late > 0.0 && frame < out.size(); ++frame) {
    out[frame] *= ease(take.left(frame) / 3.0);
  }
  return out;
}

// For a clip that hardly moves: our knock-back over the guard.
void knockBack(ClipLibrary& library, Take& take) {
  const Figure& figure = library.figure();
  const Motion guard =
      poseAt(library.clip(library.has(clips::Guard) ? clips::Guard : clips::Idle).motion, 0);
  Motion& motion = take.motion;
  for (std::size_t joint = 0; joint < motion.joints; ++joint) {
    std::ranges::fill(motion.turns(joint), guard.turns(joint).front());
    if (joint != figure.rig.root) {
      std::ranges::fill(motion.places(joint), guard.places(joint).front());
    }
  }
  const Motion world = worldOf(figure.rig, guard);
  const double way = take.id == clips::HitFront ? 1.0 : -1.0;
  for (const std::size_t joint : figure.body.joints) {
    const Knock knock = knockOf(figure, joint);
    take.turned[joint] = true;
    if (knock.degrees == 0.0) {
      continue;
    }
    const double degrees = knock.degrees * (knock.turnsRound ? way : 1.0);
    const Vec3 turn =
        glm::conjugate(figure.rig.parentTurn(world, joint, 0)) * knock.axis * glm::radians(degrees);
    const Line strength = knockLine(take, knock.late);
    const auto turns = motion.turns(joint);
    for (std::size_t frame = 0; frame < turns.size(); ++frame) {
      turns[frame] = turnBy(turn * strength[frame]) * turns[frame];
    }
  }
  const Line strength = knockLine(take, 0.0);
  for (std::size_t frame = 0; frame < strength.size(); ++frame) {
    motion.places(figure.mover)[frame].y -= KnockDip * figure.height * std::abs(strength[frame]);
  }
  take.moved[figure.mover] = true;
}

// How far the points move from how they start, without the travel of the body.
double movementOf(const Figure& figure, const Motion& motion) {
  const Motion world = worldOf(figure.rig, motion);
  const auto count = static_cast<double>(figure.points.size());
  std::vector<Vec3> middle(world.frames, Vec3{0.0});
  for (const Corner& point : figure.points) {
    for (std::size_t frame = 0; frame < world.frames; ++frame) {
      middle[frame] += cornerAt(world, point, frame) * (1.0 / count);
    }
  }
  double sum = 0.0;
  for (const Corner& point : figure.points) {
    double most = 0.0;
    for (std::size_t frame = 0; frame < world.frames; ++frame) {
      const Vec3 travel = (middle[frame] - middle[0]) * Vec3{1.0, 0.0, 1.0};
      most = std::max(
          most, glm::length(cornerAt(world, point, frame) - cornerAt(world, point, 0) - travel));
    }
    sum += most;
  }
  return sum / count / figure.height;
}

// A weak hit with more of its own movement; the legs keep theirs.
void amplify(const Figure& figure, Motion& motion, double movement) {
  const double gain = std::min(WeakHit / std::max(movement, 0.02), MostGain);
  const double widest = glm::radians(WidestTurn);
  std::vector<bool> isLeg(motion.joints, false);
  for (const Limb& limb : figure.limbs) {
    isLeg[limb.hip] = true;
    isLeg[limb.knee] = true;
    isLeg[limb.end] = true;
  }
  for (std::size_t joint = 0; joint < motion.joints; ++joint) {
    const auto turns = motion.turns(joint);
    const Quat start = turns.front();
    for (Quat& turn : turns) {
      const Vec3 change = turnVector(glm::conjugate(start) * turn);
      const double angle = glm::length(change);
      if (isLeg[joint] || angle <= 1e-6) {
        continue;
      }
      const double limited = std::max(angle, widest * std::tanh(angle * gain / widest));
      turn = start * turnBy(change * (std::min(angle * gain, limited) / angle));
    }
  }
}

// Whether the hit from behind is the hit from the front again.
bool isCopyOfFront(ClipLibrary& library, const Take& take) {
  if (take.id != clips::HitBack || !library.has(clips::HitFront) ||
      library.clip(clips::HitFront).ticks != take.ticks) {
    return false;
  }
  return std::ranges::equal(library.clip(clips::HitFront).motion.allTurns, take.motion.allTurns,
                            [](Quat a, Quat b) { return largest(a - b) <= 2e-3; });
}

// The middle of the body bends the other way.
void bendOtherWay(const Figure& figure, Motion& motion) {
  for (const std::size_t joint : figure.body.joints) {
    const Part part = figure.body.at[joint].part;
    const bool isMiddle = part == Part::Trunk || part == Part::Head || part == Part::Tail;
    if (!isMiddle || joint == figure.rig.root) {
      continue;
    }
    const auto turns = motion.turns(joint);
    const Quat start = turns.front();
    for (Quat& turn : turns) {
      turn = start * glm::conjugate(glm::conjugate(start) * turn);
    }
  }
}

void push(const Figure& figure, Take& take) {
  if (figure.rig.root == NoJoint) {
    return;
  }
  const auto places = take.motion.places(figure.rig.root);
  const auto [back, front] = std::ranges::minmax(places, {}, &Vec3::z);
  if (front.z - back.z > OwnPush * figure.height) {
    return;
  }
  const double start = places.front().z;
  const double length = std::clamp(Push, LeastPush * figure.height, MostPush * figure.height) *
                        (take.id == clips::HitFront ? -1.0 : 1.0);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    const double left = 1.0 - std::clamp((tickOf(frame) - 1.0) / PushTicks, 0.0, 1.0);
    places[frame].z = start + length * (1.0 - left * left * left);
  }
  take.moved[figure.rig.root] = true;
}

} // namespace

void hit(ClipLibrary& library, Take& take) {
  const Figure& figure = library.figure();
  const bool copy = isCopyOfFront(library, take);
  const double movement = movementOf(figure, take.motion);
  const bool canKnock = library.has(clips::Guard) || library.has(clips::Idle);
  if (movement < StillHit && canKnock) {
    knockBack(library, take);
  } else {
    if (movement < WeakHit) {
      amplify(figure, take.motion, movement);
    }
    if (copy) {
      bendOtherWay(figure, take.motion);
    }
  }
  push(figure, take);
}

} // namespace dwe::polish
