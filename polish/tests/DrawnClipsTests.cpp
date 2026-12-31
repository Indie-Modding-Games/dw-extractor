#include <DrawnClips.hpp>

#include <doctest/doctest.h>

#include <span>
#include <vector>

#include "Puppet.hpp"

using namespace dwe::polish;
namespace assets = dwe::assets;

namespace {

std::vector<DrawnClip> someClips() {
  return {{.id = 2,
           .tracks = {{.node = 1,
                       .path = assets::ChannelPath::Rotation,
                       .frames = {0, 7, 60},
                       .values = {0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 0, 1}},
                      {.node = 0,
                       .path = assets::ChannelPath::Translation,
                       .frames = {0, 60},
                       .values = {0, 0, 0, 0, 1, 200}}}},
          {.id = 46, .tracks = {}}};
}

} // namespace

TEST_CASE("drawn clips read back as they were written") {
  const auto read = readDrawnClips(writeDrawnClips(someClips()));
  REQUIRE(read.has_value());
  CHECK(*read == someClips());
}

TEST_CASE("a file of drawn clips that is cut short or too long is refused") {
  auto bytes = writeDrawnClips(someClips());
  for (std::size_t size = 0; size < bytes.size(); ++size) {
    CHECK_FALSE(readDrawnClips(std::span{bytes}.first(size)).has_value());
  }
  bytes.push_back(std::byte{0});
  CHECK_FALSE(readDrawnClips(bytes).has_value());
}

TEST_CASE("keys out of order are refused") {
  auto clips = someClips();
  clips[0].tracks[0].frames = {0, 60, 7};
  CHECK_FALSE(readDrawnClips(writeDrawnClips(clips)).has_value());
}

TEST_CASE("the drawn tracks take the place of the model's own and the rest stays") {
  const auto model = dwe::polish::testing::puppet();
  const assets::AnimationClip& clip = *model.findClip(2U);
  const auto drawn = withDrawnTracks(model, clip, someClips()[0]);
  REQUIRE(drawn.has_value());
  CHECK(drawn->tickCount == clip.tickCount);
  CHECK(drawn->duration == clip.duration);
  // The root's track replaces the one of the clip; the body had none.
  CHECK(drawn->channels.size() == clip.channels.size() + 1);
  const assets::AnimationChannel& turn = drawn->channels[drawn->channels.size() - 2];
  CHECK(turn.node == 1);
  CHECK(turn.times[2] == doctest::Approx(1.0));
  CHECK(turn.values[1].x == 1.0F);
}

TEST_CASE("the drawn clip of another model is refused") {
  const auto model = dwe::polish::testing::puppet();
  const assets::AnimationClip& clip = *model.findClip(2U);
  auto otherNode = someClips()[0];
  otherNode.tracks[0].node = 40;
  CHECK_FALSE(withDrawnTracks(model, clip, otherNode).has_value());
  auto longer = someClips()[0];
  longer.tracks[0].frames.back() = 61;
  CHECK_FALSE(withDrawnTracks(model, clip, longer).has_value());
}
