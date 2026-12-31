#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "pass/PolishMath.hpp"
#include "pass/Rig.hpp"

namespace dwe::polish {

enum class Part : std::uint8_t { None, Trunk, Head, Jaw, Crest, Tail, Leg, Arm, Wing, Ear };
enum class Build : std::uint8_t { Biped, Quadruped, ManyLegs, Snake, Flyer, Legless };

struct Box {
  explicit Box(const std::vector<Vec3>& points);
  [[nodiscard]] Vec3 span() const { return high - low; }
  Vec3 low{Huge};
  Vec3 high{-Huge};
};
Vec3 meanOf(const std::vector<Vec3>& points);

struct BodyJoint {
  Part part = Part::None;
  std::vector<std::size_t> children;
  std::vector<std::size_t> below; // itself and everything that hangs from it
  std::vector<Vec3> own;          // the corners it carries, in its space
  std::vector<Vec3> placed;       // the same, standing
  std::vector<Vec3> cloud;        // the standing corners of everything below
  glm::dmat4 stand{1.0};          // the joint, standing
  double volume = 0.0;            // of what it carries
  std::size_t foot = NoJoint;     // the joint below that reaches lowest
};

// The parts of a model, found by its shape alone.
struct Body {
  std::vector<BodyJoint> at;         // by joint
  std::vector<std::size_t> joints;   // those that carry something, each after its parent
  std::vector<std::size_t> carriers; // those with corners of their own
  std::vector<Corner> extremes;      // the outermost corners of each carrier
  // The joints where each limb starts.
  std::vector<std::size_t> legs;
  std::vector<std::size_t> arms;
  std::vector<std::size_t> wings;
  std::vector<std::size_t> ears;
  std::size_t trunk = 0;
  std::size_t head = 0; // the trunk when it has none
  Build build = Build::Biped;
  double height = 1.0;
  double width = 1.0;
  double depth = 1.0;
  double size = 1.0; // the height, or half the width or the depth when that is more
  double floor = 0.0;
  double lift = 0.0; // how high over the origin it stands, as a share of its height
};

Body bodyOf(const assets::ModelData& model, const Rig& rig);

} // namespace dwe::polish
