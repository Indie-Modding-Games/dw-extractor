#pragma once

#include <ModelData.hpp>
#include <PolishedClips.hpp>

#include <optional>

#include "pass/Take.hpp"

namespace dwe::polish {

// Runs every step on one clip. Nothing for a clip that has to stay as it is: too short, without
// movement, or a walk whose feet would slide more than before.
// `gesture`, when there is one, takes the place of the clip's own motion.
std::optional<Take> polishClip(ClipLibrary& library, std::uint32_t id,
                               const GestureChoice* gesture = nullptr);

// The clips in the order they are polished: first the poses that the others go back to, and
// getting up after the fall.
std::vector<std::uint32_t> polishOrder(const Rig& rig);

} // namespace dwe::polish
