#pragma once

#include "pass/Figure.hpp"

namespace dwe::polish {

std::vector<Loose> looseParts(const Figure& figure);
std::vector<Limb> standingLimbs(const Figure& figure);

} // namespace dwe::polish
