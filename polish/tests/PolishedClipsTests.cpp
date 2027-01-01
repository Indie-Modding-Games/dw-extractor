#include <PolishedClips.hpp>

#include <doctest/doctest.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

#include "Puppet.hpp"
#include "pass/Figure.hpp"
#include "pass/FigureParts.hpp"

using namespace dwe::polish;
namespace assets = dwe::assets;

namespace {

const DrawnClip* clipOf(const std::vector<DrawnClip>& clips, std::uint32_t id) {
  const auto found = std::ranges::find(clips, id, &DrawnClip::id);
  return found == clips.end() ? nullptr : &*found;
}

// The polished clip as poses, one per tick.
Motion drawnMotion(const assets::ModelData& model, const std::vector<DrawnClip>& clips,
                   std::uint32_t id) {
  const DrawnClip* drawn = clipOf(clips, id);
  REQUIRE(drawn != nullptr);
  const auto clip = withDrawnTracks(model, *model.findClip(id), *drawn);
  REQUIRE(clip.has_value());
  return ticksOf(Rig{model}, *clip);
}

} // namespace

TEST_CASE("the parts of a body are found by its shape") {
  const auto figure = Figure::of(dwe::polish::testing::puppet());
  REQUIRE(figure.has_value());
  CHECK(figure->body.build == Build::Biped);
  CHECK(figure->height == doctest::Approx(250.0));
  CHECK(figure->body.trunk == 1);
  CHECK(figure->body.head == 2);
  CHECK(figure->body.arms == std::vector<std::size_t>{3, 6});
  CHECK(figure->body.legs == std::vector<std::size_t>{9, 12});
  CHECK(figure->body.at[16].part == Part::Tail);
  CHECK(figure->limbs.size() == 2);
}

TEST_CASE("every clip comes back with its own length") {
  const auto model = dwe::polish::testing::puppet();
  const auto clips = polishedClips(model, {});
  REQUIRE(clips.size() == model.clips.size());
  for (const DrawnClip& drawn : clips) {
    const assets::AnimationClip& clip = *model.findClip(drawn.id);
    CHECK_FALSE(drawn.tracks.empty());
    for (const DrawnTrack& track : drawn.tracks) {
      CHECK(track.frames.front() == 0);
      CHECK(track.frames.back() == (clip.tickCount - 1) * DrawnFramesPerTick);
    }
  }
}

TEST_CASE("a chosen clip stays as the model has it, and a fine one keeps more keys") {
  const auto model = dwe::polish::testing::puppet();
  constexpr std::array<std::uint8_t, 1> Walk{2};
  const auto clips = polishedClips(model, {});
  const auto kept = polishedClips(model, {.keep = Walk, .fine = {}});
  const auto fine = polishedClips(model, {.keep = {}, .fine = Walk});
  CHECK(clipOf(kept, 2) == nullptr);
  CHECK(kept.size() == clips.size() - 1);
  const auto keys = [](const DrawnClip* clip) {
    std::size_t out = 0;
    for (const DrawnTrack& track : clip->tracks) {
      out += track.frames.size();
    }
    return out;
  };
  CHECK(keys(clipOf(fine, 2)) > keys(clipOf(clips, 2)));
}

TEST_CASE("an attack starts and ends in the guard") {
  const auto model = dwe::polish::testing::puppet();
  const auto clips = polishedClips(model, {});
  const auto figure = Figure::of(model);
  const Motion guard = drawnMotion(model, clips, 33);
  const Motion attack = drawnMotion(model, clips, 46);
  const auto home = shapeOf(*figure, guard, 0);
  const Motion own = ticksOf(figure->rig, *model.findClip(46U));
  CHECK(gapOf(*figure, shapeOf(*figure, own, 0), home) > 0.05);
  CHECK(gapOf(*figure, shapeOf(*figure, attack, 0), home) < 0.01);
  CHECK(gapOf(*figure, shapeOf(*figure, attack, attack.frames - 1), home) < 0.01);
}

TEST_CASE("every gesture of ours is another motion between two guards") {
  constexpr std::array All{Gesture::Lunge, Gesture::Sweep, Gesture::Rear, Gesture::Spin,
                           Gesture::Toss,  Gesture::Roar,  Gesture::Blow, Gesture::Throw,
                           Gesture::Raise, Gesture::Hop,   Gesture::Push};
  const auto model = dwe::polish::testing::puppet();
  const auto figure = Figure::of(model);
  const auto before = polishedClips(model, {});
  const auto home = shapeOf(*figure, drawnMotion(model, before, 33), 0);
  std::vector<Motion> seen{drawnMotion(model, before, 46)};
  for (const Gesture gesture : All) {
    CAPTURE(static_cast<int>(gesture));
    const std::array<GestureChoice, 1> own{{{.clip = 46, .gesture = gesture, .strike = 10}}};
    const Motion attack =
        drawnMotion(model, polishedClips(model, {.keep = {}, .fine = {}, .gestures = own}), 46);
    REQUIRE(attack.frames == seen.front().frames);
    CHECK(gapOf(*figure, shapeOf(*figure, attack, 0), home) < 0.01);
    CHECK(gapOf(*figure, shapeOf(*figure, attack, attack.frames - 1), home) < 0.01);
    for (const Motion& other : seen) {
      double most = 0.0;
      for (std::size_t tick = 0; tick < attack.frames; ++tick) {
        most = std::max(
            most, gapOf(*figure, shapeOf(*figure, attack, tick), shapeOf(*figure, other, tick)));
      }
      CHECK(most > 0.06);
    }
    const Line low = bottomOf(*figure, worldOf(figure->rig, attack), figure->every);
    CHECK(*std::ranges::min_element(low) > -0.05 * figure->height);
    seen.push_back(attack);
  }
}

TEST_CASE("the feet stand still under a gesture that does not leave the ground") {
  constexpr std::array<GestureChoice, 1> Own{
      {{.clip = 46, .gesture = Gesture::Push, .strike = 10}}};
  const auto model = dwe::polish::testing::puppet();
  const auto figure = Figure::of(model);
  const Motion world = worldOf(
      figure->rig,
      drawnMotion(model, polishedClips(model, {.keep = {}, .fine = {}, .gestures = Own}), 46));
  for (const Limb& limb : figure->limbs) {
    for (std::size_t tick = 0; tick < world.frames; ++tick) {
      CHECK(glm::length(world.places(limb.end)[tick] - world.places(limb.end)[0]) <
            0.04 * figure->height);
    }
  }
}

TEST_CASE("a fall that ended standing ends on the ground, and getting up starts there") {
  const auto model = dwe::polish::testing::puppet();
  const auto clips = polishedClips(model, {});
  const auto figure = Figure::of(model);
  const Motion fall = drawnMotion(model, clips, 43);
  const Motion rise = drawnMotion(model, clips, 44);
  const std::size_t last = fall.frames - 1;
  const double standing = reachOf(*figure, fall, 0);
  CHECK(standing > 0.7 * figure->height);
  CHECK(reachOf(*figure, fall, last) < 0.65 * standing);
  CHECK(gapOf(*figure, shapeOf(*figure, fall, last), shapeOf(*figure, rise, 0)) < 0.02);
  CHECK(reachOf(*figure, rise, rise.frames - 1) == doctest::Approx(standing).epsilon(0.02));
}

TEST_CASE("a hit without movement knocks the body back") {
  const auto model = dwe::polish::testing::puppet();
  const auto figure = Figure::of(model);
  const Motion hit = drawnMotion(model, polishedClips(model, {}), 40);
  const auto start = shapeOf(*figure, hit, 0);
  double most = 0.0;
  for (std::size_t tick = 0; tick < hit.frames; ++tick) {
    most = std::max(most, gapOf(*figure, shapeOf(*figure, hit, tick), start));
  }
  CHECK(most > 0.05);
  CHECK(hit.places(0).back().z < -0.5 * figure->height);
}

TEST_CASE("a walk travels as far at one speed, with its feet over the floor") {
  const auto model = dwe::polish::testing::puppet();
  const auto figure = Figure::of(model);
  const Motion walk = drawnMotion(model, polishedClips(model, {}), 2);
  const auto root = walk.places(0);
  CHECK(root.back().z == doctest::Approx(260.0));
  CHECK(root[10].z == doctest::Approx(130.0).epsilon(0.01));
  const Line low = bottomOf(*figure, worldOf(figure->rig, walk), figure->every);
  CHECK(*std::ranges::min_element(low) > -0.05 * figure->height);
}

TEST_CASE("a model without a skin or without clips has nothing to polish") {
  auto model = dwe::polish::testing::puppet();
  model.clips.clear();
  CHECK(polishedClips(model, {}).empty());
  model = dwe::polish::testing::puppet();
  model.skin.reset();
  CHECK(polishedClips(model, {}).empty());
}

TEST_CASE("the choices of a species are found by its number") {
  // The first and the last of the table, one between them and one that is not there.
  CHECK(std::ranges::contains(choicesFor(3).keep, 35));
  CHECK_FALSE(choicesFor(9).keep.empty());
  CHECK(choicesFor(9999).keep.empty());
  CHECK(choicesFor(9999).fine.empty());
  CHECK(choicesFor(3).gestures.size() == 2);
  CHECK(choicesFor(9999).gestures.empty());
}
