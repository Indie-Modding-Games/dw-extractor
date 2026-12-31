#pragma once

#include <ModelData.hpp>

#include <cstddef>
#include <vector>

namespace dwe::polish::testing {

// A made-up model for the tests: a puppet of boxes 250 units tall with a head, two arms, two legs
// and a tail, that moves one pose per tick as the extracted models do.
std::vector<std::byte> puppetFile();
assets::ModelData puppet();

} // namespace dwe::polish::testing
