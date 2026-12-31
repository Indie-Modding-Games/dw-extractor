#pragma once

#include <ModelData.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <span>
#include <utility>
#include <vector>

#include "pass/PolishMath.hpp"

namespace dwe::polish {

inline constexpr std::size_t NoJoint = std::numeric_limits<std::size_t>::max();

// The turn and the place of every joint at every frame, joint by joint.
struct Motion {
  std::size_t joints = 0;
  std::size_t frames = 0;
  std::vector<Quat> allTurns;
  std::vector<Vec3> allPlaces;

  Motion() = default;
  Motion(std::size_t jointCount, std::size_t frameCount)
      : joints(jointCount), frames(frameCount), allTurns(jointCount * frameCount, NoTurn),
        allPlaces(jointCount * frameCount) {}

  [[nodiscard]] std::span<Quat> turns(std::size_t joint) {
    return std::span{allTurns}.subspan(joint * frames, frames);
  }
  [[nodiscard]] std::span<const Quat> turns(std::size_t joint) const {
    return std::span{allTurns}.subspan(joint * frames, frames);
  }
  [[nodiscard]] std::span<Vec3> places(std::size_t joint) {
    return std::span{allPlaces}.subspan(joint * frames, frames);
  }
  [[nodiscard]] std::span<const Vec3> places(std::size_t joint) const {
    return std::span{allPlaces}.subspan(joint * frames, frames);
  }
};

// The joints of a model and its clips by their original id.
struct Rig {
  explicit Rig(const assets::ModelData& model);

  [[nodiscard]] bool has(std::uint32_t clip) const { return clips.contains(clip); }
  // The joint's parent at a frame of a world motion; no turn for a joint without one.
  [[nodiscard]] Quat parentTurn(const Motion& world, std::size_t joint, std::size_t frame) const;

  std::vector<std::size_t> parents; // NoJoint at the top
  std::vector<std::size_t> order;   // each after its parent
  std::vector<Quat> restTurns;
  std::vector<Vec3> restPlaces;
  std::vector<Vec3> restScales;
  std::vector<Vec3> scales; // with the parents' own
  std::map<std::uint32_t, const assets::AnimationClip*> clips;
  std::size_t root = NoJoint; // the joint that moves the entity
  double rate = 20.0;         // ticks per second
};

// The rest pose at every frame.
Motion restMotion(const Rig& rig, std::size_t frames);
// One pose per tick of a clip, straight between its keys.
Motion ticksOf(const Rig& rig, const assets::AnimationClip& clip);
// One frame of a motion.
Motion poseAt(const Motion& motion, std::size_t frame);
// The motion in the model's space, every `step` frames.
Motion worldOf(const Rig& rig, const Motion& motion, std::size_t step = 1);

// A corner of the mesh in the space of the joint that carries it.
struct Corner {
  std::size_t joint = 0;
  Vec3 at{0.0};
};
// The corners of the mesh by joint, one group per primitive and joint.
std::vector<std::pair<std::size_t, std::vector<Vec3>>> cornersOf(const assets::ModelData& model);

} // namespace dwe::polish
