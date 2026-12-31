#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "pass/Figure.hpp"

namespace dwe::polish {

// Puts the end of a limb of two bones where asked, keeping how it was turned.
class LimbReach {
public:
  // `world` is the motion before the limb moves and `turned` how its end has to be turned, both in
  // world space.
  LimbReach(const Figure& figure, const Limb& limb, const Motion& world,
            std::span<const Quat> turned);

  // Turns the three joints so that the end is at the goal, or as near as the limb gets.
  void reach(Motion& motion, std::span<const Vec3> goals) const;

private:
  void findHinge();
  [[nodiscard]] double opening(std::size_t frame, double distance) const;

  const Figure& figure_;
  const Limb& limb_;
  const Motion& world_;
  std::span<const Quat> turned_;
  std::vector<Vec3> hinge_; // the knee's axis at each frame
};

} // namespace dwe::polish
