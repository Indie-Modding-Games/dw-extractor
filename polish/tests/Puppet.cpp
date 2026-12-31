#include "Puppet.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <functional>
#include <map>
#include <numbers>
#include <string>

#include "glb_builder.hpp"

namespace dwe::polish::testing {

namespace {

struct Bone {
  int parent = -1;
  glm::vec3 place{0.0F};
  // The box it carries, in its own space; the root carries none.
  glm::vec3 low{0.0F};
  glm::vec3 high{0.0F};
};

constexpr int Head = 2;
constexpr int LeftArm = 3;
constexpr int RightArm = 6;
constexpr int LeftHip = 9;
constexpr int LeftKnee = 10;
constexpr int RightHip = 12;
constexpr int RightKnee = 13;

const std::array<Bone, 17> Bones{{
    {-1, {0, 0, 0}, {}, {}},
    {0, {0, 110, 0}, {-40, -10, -30}, {40, 70, 30}},
    {1, {0, 75, 10}, {-32, 0, -30}, {32, 65, 40}},
    // An arm, the other one, a leg, the other one and the tail.
    {1, {45, 60, 0}, {-8, -35, -8}, {8, 5, 8}},
    {3, {0, -35, 0}, {-7, -30, -7}, {7, 0, 7}},
    {4, {0, -30, 0}, {-9, -15, -9}, {9, 0, 9}},
    {1, {-45, 60, 0}, {-8, -35, -8}, {8, 5, 8}},
    {6, {0, -35, 0}, {-7, -30, -7}, {7, 0, 7}},
    {7, {0, -30, 0}, {-9, -15, -9}, {9, 0, 9}},
    {1, {22, 0, 0}, {-12, -50, -12}, {12, 0, 12}},
    {9, {0, -50, 0}, {-10, -45, -10}, {10, 0, 10}},
    {10, {0, -45, 0}, {-14, -15, -12}, {14, 0, 30}},
    {1, {-22, 0, 0}, {-12, -50, -12}, {12, 0, 12}},
    {12, {0, -50, 0}, {-10, -45, -10}, {10, 0, 10}},
    {13, {0, -45, 0}, {-14, -15, -12}, {14, 0, 30}},
    {1, {0, 5, -30}, {-8, -8, -40}, {8, 8, 0}},
    {15, {0, 0, -40}, {-6, -6, -40}, {6, 6, 0}},
}};

// How each bone turns round X, in degrees, at a time of the clip from 0 to 1.
using Pose = std::map<int, float>;
struct PuppetClip {
  int id = 0;
  int ticks = 0;
  bool loops = false;
  float travel = 0.0F; // of the root, forwards
  std::function<Pose(float)> pose;
};

Pose guard() {
  return {{LeftArm, -50.0F}, {RightArm, -70.0F}, {LeftHip, -12.0F}, {LeftKnee, 14.0F}};
}

std::vector<PuppetClip> puppetClips() {
  const auto wave = [](float time) { return std::sin(time * 2.0F * std::numbers::pi_v<float>); };
  return {
      {0, 41, true, 0.0F,
       [=](float t) {
         return Pose{
             {Head, 3.0F * wave(t)}, {LeftArm, 6.0F * wave(t)}, {RightArm, -6.0F * wave(t)}};
       }},
      {2, 21, true, 260.0F,
       [=](float t) {
         const float swing = wave(t);
         return Pose{{LeftHip, 28.0F * swing},          {RightHip, -28.0F * swing},
                     {LeftKnee, 15.0F + 12.0F * swing}, {RightKnee, 15.0F - 12.0F * swing},
                     {LeftArm, -20.0F * swing},         {RightArm, 20.0F * swing}};
       }},
      {33, 31, true, 0.0F,
       [=](float t) {
         Pose out = guard();
         out[Head] = 4.0F * wave(t);
         return out;
       }},
      {40, 16, false, 0.0F, [](float) { return guard(); }},
      {43, 31, false, 0.0F, [](float t) { return Pose{{Head, -20.0F * t}}; }},
      {44, 21, false, 0.0F, [](float t) { return Pose{{Head, -20.0F * (1.0F - t)}}; }},
      {46, 25, false, 0.0F,
       [](float t) {
         // The arm goes up in steps of five ticks and comes down at once.
         const float raised = t < 0.6F ? std::floor(t * 5.0F) * 45.0F : 0.0F;
         return Pose{{RightArm, -raised}, {Head, raised * 0.1F}};
       }},
  };
}

class PuppetWriter {
public:
  std::vector<std::byte> write() {
    std::string clips;
    for (const PuppetClip& clip : puppetClips()) {
      clips += (clips.empty() ? "" : ",") + clipText(clip);
    }
    const std::string mesh = meshText();
    return builder_.build(std::format(
        R"({{"nodes":[{}],"meshes":[{}],"skins":[{}],"animations":[{}],"scenes":[{{"nodes":[0,{}]}}]}})",
        nodesText(), mesh, skinText(), clips, Bones.size()));
  }

private:
  static std::string nodesText() {
    std::string out;
    for (std::size_t i = 0; i < Bones.size(); ++i) {
      std::string children;
      for (std::size_t k = 0; k < Bones.size(); ++k) {
        if (Bones[k].parent == static_cast<int>(i)) {
          children += std::format("{}{}", children.empty() ? "" : ",", k);
        }
      }
      const glm::vec3 at = Bones[i].place;
      out += std::format(R"({{"translation":[{},{},{}]{}}},)", at.x, at.y, at.z,
                         children.empty() ? "" : std::format(R"(,"children":[{}])", children));
    }
    return out + R"({"mesh":0,"skin":0})";
  }

  // The bone's box where the bones have no turn.
  static glm::vec3 restOf(std::size_t bone) {
    glm::vec3 out{0.0F};
    for (int i = static_cast<int>(bone); i >= 0; i = Bones[static_cast<std::size_t>(i)].parent) {
      out += Bones[static_cast<std::size_t>(i)].place;
    }
    return out;
  }

  std::string meshText() {
    std::vector<float> positions;
    std::vector<float> weights;
    std::vector<std::uint16_t> joints;
    std::vector<std::uint16_t> indices;
    for (std::size_t bone = 1; bone < Bones.size(); ++bone) {
      const auto first = static_cast<std::uint16_t>(positions.size() / 3);
      for (unsigned corner = 0; corner < 8; ++corner) {
        for (glm::length_t axis = 0; axis < 3; ++axis) {
          const bool isHigh = ((corner >> static_cast<unsigned>(axis)) & 1U) != 0;
          positions.push_back(restOf(bone)[axis] +
                              (isHigh ? Bones[bone].high : Bones[bone].low)[axis]);
        }
        weights.insert(weights.end(), {1.0F, 0.0F, 0.0F, 0.0F});
        joints.insert(joints.end(), {static_cast<std::uint16_t>(bone), 0, 0, 0});
      }
      for (const int corner : {0, 1, 2, 1, 3, 2, 4, 6, 5, 5, 6, 7}) {
        indices.push_back(static_cast<std::uint16_t>(first + corner));
      }
    }
    const std::size_t count = positions.size() / 3;
    const int at = builder_.addFloats(positions, "VEC3", 3);
    const int weight = builder_.addFloats(weights, "VEC4", 4);
    const int joint =
        builder_.addAccessor(std::span<const std::uint16_t>{joints},
                             assets::testing::GlbBuilder::UnsignedShort, "VEC4", count);
    const int index =
        builder_.addAccessor(std::span<const std::uint16_t>{indices},
                             assets::testing::GlbBuilder::UnsignedShort, "SCALAR", indices.size());
    return std::format(
        R"({{"primitives":[{{"attributes":{{"POSITION":{},"WEIGHTS_0":{},"JOINTS_0":{}}},"indices":{}}}]}})",
        at, weight, joint, index);
  }

  std::string skinText() {
    std::vector<float> binds;
    std::string joints;
    for (std::size_t bone = 0; bone < Bones.size(); ++bone) {
      const glm::vec3 at = restOf(bone);
      binds.insert(binds.end(), {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, -at.x, -at.y, -at.z, 1});
      joints += std::format("{}{}", joints.empty() ? "" : ",", bone);
    }
    return std::format(R"({{"joints":[{}],"inverseBindMatrices":{}}})", joints,
                       builder_.addFloats(binds, "MAT4", 16));
  }

  std::string clipText(const PuppetClip& clip) {
    constexpr float TicksPerSecond = 20.0F;
    std::vector<float> times;
    std::vector<float> places;
    std::map<int, std::vector<float>> turns;
    for (int tick = 0; tick < clip.ticks; ++tick) {
      const float time = static_cast<float>(tick) / static_cast<float>(clip.ticks - 1);
      times.push_back(static_cast<float>(tick) / TicksPerSecond);
      places.insert(places.end(), {0.0F, 0.0F, clip.travel * time});
      for (const auto& [bone, degrees] : clip.pose(time)) {
        const float half = glm::radians(degrees) / 2.0F;
        turns[bone].insert(turns[bone].end(), {std::sin(half), 0.0F, 0.0F, std::cos(half)});
      }
    }
    const int input = builder_.addFloats(times, "SCALAR", 1);
    std::string samplers =
        std::format(R"({{"input":{},"output":{}}})", input, builder_.addFloats(places, "VEC3", 3));
    std::string channels = R"({"sampler":0,"target":{"node":0,"path":"translation"}})";
    int sampler = 1;
    for (const auto& [bone, values] : turns) {
      samplers += std::format(R"(,{{"input":{},"output":{}}})", input,
                              builder_.addFloats(values, "VEC4", 4));
      channels += std::format(R"(,{{"sampler":{},"target":{{"node":{},"path":"rotation"}}}})",
                              sampler++, bone);
    }
    const std::string loop =
        clip.loops
            ? std::format(
                  R"("endsInLoop":true,"loops":[{{"firstTick":1,"lastTick":{},"count":255}}])",
                  clip.ticks - 1)
            : std::string{R"("endsInLoop":false,"loops":[])"};
    return std::format(
        R"({{"name":"clip_{}","samplers":[{}],"channels":[{}],"extras":{{"id":{},"ticksPerSecond":20,)"
        R"("tickCount":{},"rootMotionNode":0,{}}}}})",
        clip.id, samplers, channels, clip.id, clip.ticks, loop);
  }

  assets::testing::GlbBuilder builder_;
};

} // namespace

std::vector<std::byte> puppetFile() {
  return PuppetWriter{}.write();
}

assets::ModelData puppet() {
  return assets::parseModel(puppetFile()).value();
}

} // namespace dwe::polish::testing
