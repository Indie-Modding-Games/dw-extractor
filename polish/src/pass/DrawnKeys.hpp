#pragma once

#include <DrawnClips.hpp>

#include <vector>

#include "pass/Take.hpp"

namespace dwe::polish {

// The joints a polished clip moves, with only the keys a straight line between them needs; `fine`
// keeps them closer.
std::vector<DrawnTrack> drawnKeys(const Take& take, double height, bool fine);

} // namespace dwe::polish
