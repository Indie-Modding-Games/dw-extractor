#include "pass/PolishPass.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "pass/ClipKinds.hpp"
#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

// Gets up from where the fall ended.
void riseFromFall(ClipLibrary& library, Take& take) {
  const double width = std::min(12.0, static_cast<double>(take.ticks) * 0.6);
  Line share;
  for (std::size_t frame = 0; frame < take.frames(); ++frame) {
    share.push_back(1.0 - ease(tickOf(frame) / width));
  }
  meet(library.figure(), take, *library.fallen(), false, share);
}

// The last tick of a loop at the end of a clip leads to its first again.
void closeEndLoop(const Figure& figure, Take& take) {
  constexpr double AlikeTurn = 0.02;
  constexpr std::size_t ShortestLoop = 4;
  const std::size_t loop = take.loopFrom.value_or(take.ticks);
  if (take.period > 0 || loop < 3 || loop + ShortestLoop >= take.ticks) {
    return;
  }
  const std::size_t before = (loop - 1) * FramesPerTick;
  const Motion& source = take.source->motion;
  for (std::size_t joint = 0; joint < source.joints; ++joint) {
    const auto turns = source.turns(joint);
    if (1.0 - std::abs(glm::dot(turns.back(), turns[before])) >= AlikeTurn) {
      return;
    }
  }
  Line share;
  for (std::size_t frame = 0; frame < take.frames(); ++frame) {
    share.push_back(ease(1.0 - take.left(frame) / 5.0));
  }
  const Motion pose = poseAt(take.motion, before);
  meet(figure, take, pose, true, share);
}

// The entity moves at one speed and the body leans over it as the clip wanted.
void evenTravel(const Figure& figure, Take& take) {
  const auto root = take.motion.places(figure.rig.root);
  const auto body = take.motion.places(figure.mover);
  const auto facing = take.motion.turns(figure.rig.root);
  const Vec3 start = root.front();
  const Vec3 way = root.back() - start;
  for (std::size_t frame = 0; frame < root.size(); ++frame) {
    const Vec3 even = start + way * (tickOf(frame) / static_cast<double>(take.ticks - 1));
    body[frame] += glm::conjugate(facing[frame]) * (root[frame] - even);
    root[frame] = even;
  }
  take.moved[figure.mover] = true;
  take.moved[figure.rig.root] = true;
}

// What the feet have to keep: the clip's own steps, or standing still in a crouch.
Motion wantedFeet(ClipLibrary& library, const Take& take) {
  const Figure& figure = library.figure();
  if (take.feet) {
    return *take.feet;
  }
  if (!take.crouches) {
    return worldOf(figure.rig, take.motion);
  }
  const Motion& stand = library.clip(clips::Idle).motion;
  Motion still{take.motion.joints, take.frames()};
  for (std::size_t joint = 0; joint < still.joints; ++joint) {
    std::ranges::fill(still.turns(joint), stand.turns(joint).front());
    std::ranges::fill(still.places(joint), stand.places(joint).front());
  }
  return worldOf(figure.rig, still);
}

// How much a standing foot runs over the ground, as a share of the entity's speed; nothing for a
// foot that never stands. `was` is the clip as it was and `now` the one measured, both in world
// space, a frame per tick.
std::optional<double> slideOf(const Figure& figure, const Corner& sole, const Motion& was,
                              const Motion& now, double speed) {
  const std::size_t root = figure.rig.root;
  double sum = 0.0;
  double count = 0.0;
  for (std::size_t tick = 0; tick + 1 < was.frames; ++tick) {
    const auto step = [&](const Motion& motion) {
      return cornerAt(motion, sole, tick + 1).z - cornerAt(motion, sole, tick).z;
    };
    if (std::abs(step(was)) >= 0.4 * speed) {
      continue;
    }
    const double travel = now.places(root)[tick + 1].z - now.places(root)[tick].z;
    sum += std::abs(step(now) - travel + speed);
    ++count;
  }
  return count > 1.0 ? std::optional{sum / count / speed} : std::nullopt;
}

// Whether the standing feet run over the ground more than in the clip as it was.
bool slidesMore(const Figure& figure, const Take& take) {
  const Motion was = worldOf(figure.rig, ticksOf(figure.rig, *figure.rig.clips.at(take.id)));
  const Motion now = worldOf(figure.rig, take.motion, FramesPerTick);
  const auto places = was.places(figure.rig.root);
  const double speed = (places.back().z - places.front().z) / static_cast<double>(take.ticks - 1);
  if (speed < 1e-3 * figure.height) {
    return false;
  }
  double before = 0.0;
  double after = 0.0;
  double legs = 0.0;
  for (const std::size_t leg : figure.body.legs) {
    const std::size_t foot = figure.body.at[leg].foot;
    const BodyJoint& joint = figure.body.at[foot];
    const auto lowest = std::ranges::min_element(joint.placed, {}, &Vec3::y) - joint.placed.begin();
    const Corner sole{foot, joint.own[static_cast<std::size_t>(lowest)] * figure.rig.scales[foot]};
    const auto wasSlide = slideOf(figure, sole, was, was, speed);
    const auto nowSlide = slideOf(figure, sole, was, now, speed);
    if (wasSlide && nowSlide) {
      before += *wasSlide;
      after += *nowSlide;
      ++legs;
    }
  }
  return legs > 0.0 && after / legs > 1.1 * before / legs + 0.02;
}

} // namespace

std::vector<std::uint32_t> polishOrder(const Rig& rig) {
  std::vector<std::uint32_t> out;
  for (const auto& [id, clip] : rig.clips) {
    out.push_back(id);
  }
  std::ranges::sort(out, {}, [](std::uint32_t id) {
    return std::tuple{!clips::idles(id), id == clips::GetUp, id};
  });
  return out;
}

std::optional<Take> polishClip(ClipLibrary& library, std::uint32_t id,
                               const GestureChoice* choice) {
  constexpr std::size_t FewestTicks = 3;
  const Figure& figure = library.figure();
  const SmoothClip& source = library.clip(id);
  if (source.ticks < FewestTicks || !source.moves) {
    return std::nullopt;
  }
  Take take{id, source};
  if (clips::isHit(id)) {
    hit(library, take);
  }
  if (choice != nullptr) {
    gesture(library, take, *choice);
  }
  joinHome(library, take);
  if (clips::lies(id) && library.has(clips::Idle)) {
    layDown(library, take);
  }
  if (id == clips::GetUp && library.fallen()) {
    riseFromFall(library, take);
  }
  const Motion wanted = wantedFeet(library, take);
  if (!clips::attacks(id) && !clips::isHit(id)) {
    const Line still = stillness(figure, take, wanted);
    if (!take.lies) {
      trail(figure, take);
    }
    breathe(figure, take, still);
  }
  swing(figure, take);
  closeEndLoop(figure, take);
  const bool travels = clips::walks(id) && figure.rig.root != NoJoint;
  if (travels) {
    evenTravel(figure, take);
  }
  if (!take.lies || take.crouches) {
    plantFeet(figure, take, wanted);
  }
  clearFloor(library, take);
  if (id == clips::Fall && take.lies) {
    library.setFallen(poseAt(take.motion, take.frames() - 1));
  }
  if (travels && slidesMore(figure, take)) {
    return std::nullopt;
  }
  if (clips::idles(id)) {
    library.setStart(id, poseAt(take.motion, 0));
  }
  return take;
}

} // namespace dwe::polish
