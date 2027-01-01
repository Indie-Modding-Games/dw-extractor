#pragma once

#include <PolishedClips.hpp>

#include "pass/PolishMath.hpp"

namespace dwe::polish {

// What a part does while the gesture gathers strength, and at the strike.
struct Swing {
  Vec3 windup{0.0};
  Vec3 strike{0.0};
};

// Turns are degrees round x (leans ahead), y (looks to its left) and z. An arm is where it points:
// out, up, ahead. Places are shares of the height.
struct Moves {
  Swing body{};
  Swing head{};
  Swing arm{};
  Swing otherArm{};
  Swing place{};
  double wing = 0.0; // how high it goes at the strike, in degrees
  double jaw = 0.0;
  double hop = 0.0;
  double hold = 6.0; // ticks the strike lasts
  bool spins = false;
  bool rears = false; // the front legs leave the ground
};

[[nodiscard]] const Moves& movesOf(Gesture gesture);

} // namespace dwe::polish
