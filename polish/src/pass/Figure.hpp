#pragma once

#include <ModelData.hpp>

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "pass/Body.hpp"

namespace dwe::polish {

// A part that hangs from a damped spring.
struct Loose {
  std::size_t joint = 0;
  Vec3 middle{0.0};  // of what it carries, in its space
  double pace = 0.0; // radians per second
  double damping = 0.0;
  double share = 0.0; // of the body's pull it follows
  double limit = 0.0; // radians
};

// A leg of two bones that stands on the ground.
struct Limb {
  std::size_t hip = 0;
  std::size_t knee = 0;
  std::size_t end = 0;  // the joint after the knee
  std::size_t foot = 0; // the joint that touches the ground
  Vec3 anchor{0.0};     // the middle of the sole, in the foot's space
  std::vector<Vec3> sole;
};

// The outermost corners a measure looks at, one flag each.
using PointSet = std::vector<bool>;

// What the pass measures once per model.
struct Figure {
  // Nothing for a model with no clips, no skin or no joint that carries the body.
  static std::optional<Figure> of(const assets::ModelData& model);

  Rig rig;
  Body body;
  double height = 1.0;
  std::size_t mover = 0; // the joint that carries the whole body
  std::vector<Corner> points{};
  PointSet every{};
  PointSet solid{};                 // without wings, ears and crests
  PointSet firm{};                  // without what hangs
  std::vector<std::size_t> depth{}; // of each joint in its limb
  std::vector<Loose> loose{};
  std::vector<std::size_t> hanging{}; // the first joints of tails, wings and the like
  std::vector<Limb> limbs{};
  bool manyLimbs = false;
};

// The points of a frame of a motion, without where it stands on the ground.
std::vector<Vec3> shapeOf(const Figure& figure, const Motion& motion, std::size_t frame);
// The mean distance between two shapes, as a share of the height.
double gapOf(const Figure& figure, std::span<const Vec3> a, std::span<const Vec3> b);
// How high a pose reaches.
double reachOf(const Figure& figure, const Motion& motion, std::size_t frame);
// The lowest of the points at every frame of a world motion.
Line bottomOf(const Figure& figure, const Motion& world, const PointSet& set);
// A corner at a frame of a world motion.
Vec3 cornerAt(const Motion& world, const Corner& corner, std::size_t frame);

} // namespace dwe::polish
