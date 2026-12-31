#include "pass/Rig.hpp"

#include <ModelData.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>
#include <vector>

namespace dwe::polish {

namespace {

// Stepped keys hold until the next one, which may sit a rounding error after its tick.
constexpr double StepMargin = 1e-4;

using Channel = assets::AnimationChannel;

// The value of a channel at every tick, as x, y, z, w.
std::vector<glm::dvec4> ticksOfChannel(const Channel& channel, std::size_t ticks, double rate) {
  std::vector<glm::dvec4> keys;
  const bool step = channel.interpolation == assets::Interpolation::Step;
  for (const glm::vec4& value : channel.values) {
    glm::dvec4 key{value};
    if (channel.path == assets::ChannelPath::Rotation && !step && !keys.empty() &&
        glm::dot(key, keys.back()) < 0.0) {
      key = -key;
    }
    keys.push_back(key);
  }
  std::vector<glm::dvec4> out;
  std::size_t key = 0;
  for (std::size_t tick = 0; tick < ticks; ++tick) {
    const double at = static_cast<double>(tick) / rate;
    while (key + 1 < keys.size() &&
           static_cast<double>(channel.times[key + 1]) <= at + (step ? StepMargin : 0.0)) {
      ++key;
    }
    const auto from = static_cast<double>(channel.times[key]);
    if (step || key + 1 >= keys.size() || at <= from) {
      out.push_back(keys[key]);
      continue;
    }
    const double share = (at - from) / (static_cast<double>(channel.times[key + 1]) - from);
    out.push_back(keys[key] + (keys[key + 1] - keys[key]) * share);
  }
  return out;
}

} // namespace

Rig::Rig(const assets::ModelData& model) {
  for (const assets::ModelNode& node : model.nodes) {
    parents.push_back(node.parent ? *node.parent : NoJoint);
    restTurns.push_back(unit(Quat{node.rest.rotation}));
    restPlaces.emplace_back(node.rest.translation);
    restScales.emplace_back(node.rest.scale);
  }
  order.assign(model.nodeOrder.begin(), model.nodeOrder.end());
  scales = restScales;
  for (const std::size_t joint : order) {
    if (parents[joint] != NoJoint) {
      scales[joint] = scales[parents[joint]] * restScales[joint];
    }
  }
  for (const assets::AnimationClip& clip : model.clips) {
    if (!clip.id || !clips.emplace(*clip.id, &clip).second) {
      continue;
    }
    if (clips.size() == 1 && clip.ticksPerSecond > 0) {
      rate = clip.ticksPerSecond;
    }
    if (root == NoJoint && clip.rootMotionNode) {
      root = *clip.rootMotionNode;
    }
  }
}

Quat Rig::parentTurn(const Motion& world, std::size_t joint, std::size_t frame) const {
  return parents[joint] == NoJoint ? NoTurn : world.turns(parents[joint])[frame];
}

Motion restMotion(const Rig& rig, std::size_t frames) {
  Motion out{rig.parents.size(), frames};
  for (std::size_t joint = 0; joint < out.joints; ++joint) {
    std::ranges::fill(out.turns(joint), rig.restTurns[joint]);
    std::ranges::fill(out.places(joint), rig.restPlaces[joint]);
  }
  return out;
}

Motion ticksOf(const Rig& rig, const assets::AnimationClip& clip) {
  Motion out = restMotion(rig, std::max<std::size_t>(clip.tickCount, 1));
  for (const Channel& channel : clip.channels) {
    if (channel.path == assets::ChannelPath::Scale) {
      continue;
    }
    const auto values = ticksOfChannel(channel, out.frames, rig.rate);
    for (std::size_t tick = 0; tick < out.frames; ++tick) {
      const glm::dvec4& v = values[tick];
      if (channel.path == assets::ChannelPath::Rotation) {
        out.turns(channel.node)[tick] = unit(Quat{v.w, v.x, v.y, v.z});
      } else {
        out.places(channel.node)[tick] = Vec3{v};
      }
    }
  }
  return out;
}

Motion poseAt(const Motion& motion, std::size_t frame) {
  Motion out{motion.joints, 1};
  for (std::size_t joint = 0; joint < motion.joints; ++joint) {
    out.turns(joint).front() = motion.turns(joint)[frame];
    out.places(joint).front() = motion.places(joint)[frame];
  }
  return out;
}

Motion worldOf(const Rig& rig, const Motion& motion, std::size_t step) {
  Motion out{motion.joints, (motion.frames - 1) / step + 1};
  for (const std::size_t joint : rig.order) {
    const auto turns = motion.turns(joint);
    const auto places = motion.places(joint);
    const auto outTurns = out.turns(joint);
    const auto outPlaces = out.places(joint);
    const std::size_t parent = rig.parents[joint];
    if (parent == NoJoint) {
      for (std::size_t frame = 0; frame < out.frames; ++frame) {
        outTurns[frame] = turns[frame * step];
        outPlaces[frame] = places[frame * step];
      }
      continue;
    }
    const auto parentTurns = out.turns(parent);
    const auto parentPlaces = out.places(parent);
    const Vec3 scale = rig.scales[parent];
    for (std::size_t frame = 0; frame < out.frames; ++frame) {
      outTurns[frame] = parentTurns[frame] * turns[frame * step];
      outPlaces[frame] = parentPlaces[frame] + parentTurns[frame] * (places[frame * step] * scale);
    }
  }
  return out;
}

std::vector<std::pair<std::size_t, std::vector<Vec3>>> cornersOf(const assets::ModelData& model) {
  std::vector<std::pair<std::size_t, std::vector<Vec3>>> out;
  for (const assets::ModelPrimitive& primitive : model.primitives) {
    std::map<std::size_t, std::vector<Vec3>> byJoint;
    for (const assets::ModelVertex& vertex : primitive.vertices) {
      glm::length_t heaviest = 0;
      for (glm::length_t i = 1; i < 4; ++i) {
        heaviest = vertex.weights[i] > vertex.weights[heaviest] ? i : heaviest;
      }
      const std::size_t joint = vertex.joints[static_cast<std::size_t>(heaviest)];
      const glm::dmat4 bind{model.skin->inverseBindMatrices[joint]};
      byJoint[joint].emplace_back(bind * glm::dvec4{glm::dvec3{vertex.position}, 1.0});
    }
    for (auto& [joint, corners] : byJoint) {
      out.emplace_back(model.skin->joints[joint], std::move(corners));
    }
  }
  return out;
}

} // namespace dwe::polish
