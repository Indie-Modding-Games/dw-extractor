#pragma once

#include <span>

#include "pass/PolishMath.hpp"

namespace dwe::polish {

// The largest turn within a tick, in degrees.
double snapOf(std::span<const Quat> turns);
// The largest change of speed from a frame to the next.
double jerkOf(std::span<const Vec3> places);

} // namespace dwe::polish
