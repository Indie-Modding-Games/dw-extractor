#pragma once

#include <DrawnClips.hpp>
#include <ModelData.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace dwe::polish {

// Raise it whenever the pass, its numbers or the format of its files change: what an earlier
// version made is then made again.
inline constexpr std::uint32_t PolishVersion = 2;

// Motions of our own for attacks that were another attack of the species again.
enum class Gesture : std::uint8_t {
  Lunge,
  Sweep,
  Rear,
  Spin,
  Toss,
  Roar,
  Blow,
  Throw,
  Raise,
  Hop,
  Push,
};

struct GestureChoice {
  std::uint8_t clip = 0;
  Gesture gesture = Gesture::Lunge;
  std::uint8_t strike = 0; // the tick its effect starts at
};

// What somebody decided by looking, by animation id.
struct ClipChoices {
  std::span<const std::uint8_t> keep; // stay as the model has them
  std::span<const std::uint8_t> fine; // need closer keys
  std::span<const GestureChoice> gestures{};
};

// The choices for a species of the original, by its number there.
ClipChoices choicesFor(std::uint32_t species);

// Smooths the clips of a rigged model: soft curves through the poses its ticks were made of, starts
// and ends that meet the poses the game goes back to, weight for hits and falls, feet that stay on
// the ground and parts that swing. It knows no species: it reads the parts of the body from the
// model's shape. Empty for a model it cannot read.
//
// They are only for drawing: they take as many ticks as the model's own, but the root and the
// joints go other ways, so whatever decides something in a fight keeps reading the model.
std::vector<DrawnClip> polishedClips(const assets::ModelData& model, const ClipChoices& choices);

} // namespace dwe::polish
