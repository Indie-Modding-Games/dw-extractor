#pragma once

#include <CoreError.hpp>
#include <ModelData.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace dwe::polish {

inline constexpr std::uint32_t DrawnFramesPerTick = 3;

// The keys of one joint's turn or place, at frames counted from the start of the clip,
// DrawnFramesPerTick of them per tick of the original.
struct DrawnTrack {
  std::uint32_t node = 0;
  assets::ChannelPath path = assets::ChannelPath::Rotation;
  std::vector<std::uint16_t> frames;
  // As many per key as numbersOf(path): a turn is x, y, z, w.
  std::vector<float> values;

  bool operator==(const DrawnTrack&) const = default;
};

// How a clip is drawn: the tracks that take the place of the model's own. What it does not name
// stays as the model has it.
struct DrawnClip {
  std::uint32_t id = 0; // the original's animation id
  std::vector<DrawnTrack> tracks;

  bool operator==(const DrawnClip&) const = default;
};

constexpr std::size_t numbersOf(assets::ChannelPath path) {
  return path == assets::ChannelPath::Rotation ? 4 : 3;
}

// The clips of a model as one file, little-endian (README.md), and back. Reading checks everything
// but the nodes, which withDrawnTracks checks against the model.
std::vector<std::byte> writeDrawnClips(std::span<const DrawnClip> clips);
core::Result<std::vector<DrawnClip>> readDrawnClips(std::span<const std::byte> bytes);

// The model's clip with the drawn tracks: same length, loops, sounds and root. Fails for a track of
// a node the model does not have or a key past the clip's end.
core::Result<assets::AnimationClip> withDrawnTracks(const assets::ModelData& model,
                                                    const assets::AnimationClip& clip,
                                                    const DrawnClip& drawn);

} // namespace dwe::polish
