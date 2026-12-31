#pragma once

#include <cstddef>
#include <vector>

#include "pass/Body.hpp"

namespace dwe::polish {

// Whether everything below a joint hangs on one side of the body.
bool isAside(const Body& body, std::size_t joint);
bool isUnder(const Body& body, std::size_t top, std::size_t joint);
// How thin a cloud of points is: its smallest width over the middle one.
double flatness(const std::vector<Vec3>& points);
// Every joint's matrix at a tick.
std::vector<glm::dmat4> matricesAt(const Rig& rig, const Motion& motion, std::size_t tick);

// How low everything below each joint reaches over the resting clip and the walk, from the floor:
// what touches the ground most of the time is a foot.
class LowPoints {
public:
  LowPoints(const Rig& rig, const Body& body, const Motion& resting);
  [[nodiscard]] double of(std::size_t joint) const;

private:
  using ByJoint = std::vector<Line>;
  void add(const Rig& rig, const Motion& motion);

  const Body& body_;
  std::vector<ByJoint> clips_;
};

// Names the parts of a body whose shape is already measured, and picks its build.
void nameParts(Body& body, const Rig& rig, const LowPoints& lows);

} // namespace dwe::polish
