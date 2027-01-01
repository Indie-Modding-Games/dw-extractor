#pragma once

#include <PolishedClips.hpp>

#include "pass/Take.hpp"

// The steps of the pass, in the order PolishPass.cpp runs them. Angles are in degrees, times in
// ticks and lengths shares of the body's height, unless they say otherwise.
namespace dwe::polish {

// Hits get weight and a push.
void hit(ClipLibrary& library, Take& take);

// A motion of our own over the guard, in place of the clip's.
void gesture(ClipLibrary& library, Take& take, const GestureChoice& choice);

// Brings one end of the clip to a pose: the difference fades with `share`, one number per frame,
// and the motion keeps its timing.
void meet(const Figure& figure, Take& take, const Motion& pose, bool atEnd, const Line& share);
// Starts and ends in the poses the game goes back to.
void joinHome(ClipLibrary& library, Take& take);

// Lies down in a clip of rest that ends standing.
void layDown(ClipLibrary& library, Take& take);

// Head and arms come a little later than the body.
void trail(const Figure& figure, Take& take);
// How still the body stands at each frame, 0 to 1.
Line stillness(const Figure& figure, const Take& take, const Motion& world);
// A body that stands still breathes.
void breathe(const Figure& figure, Take& take, const Line& still);
// Tails, ears, crests and wings hang from a damped spring.
void swing(const Figure& figure, Take& take);

// The feet stay where the clip wanted them, `wanted` being its motion in world space: still while
// they stand and not under the floor.
void plantFeet(const Figure& figure, Take& take, const Motion& wanted);
// No deeper in the floor than the clip already was.
void clearFloor(ClipLibrary& library, Take& take);

} // namespace dwe::polish
