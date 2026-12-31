#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "pass/ClipKinds.hpp"
#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

// How far from the pose it goes back to a clip may be before the way there takes longer.
constexpr double NearGap = 0.1;
constexpr double NearGapBlock = 0.3;
constexpr double FarGap = 0.3;
constexpr double NearTicks = 5.0;
constexpr double FarTicks = 8.0;
constexpr std::size_t ShortClip = 9;
// A height over or under the floor that has to go.
constexpr double WrongHeight = 0.1;

using Shape = std::vector<Vec3>;

double lowestOf(const Shape& shape) {
  return std::ranges::min_element(shape, {}, &Vec3::y)->y;
}

std::vector<std::uint32_t> homesOf(const ClipLibrary& library, std::uint32_t id) {
  std::vector<std::uint32_t> out;
  if (id == clips::GetUp && library.has(clips::Fall)) {
    return out;
  }
  if (clips::cares(id)) {
    out = {clips::Idle, clips::TiredIdle};
  } else if (clips::fights(id) || clips::attacks(id)) {
    out = {clips::Guard, clips::TiredGuard};
  }
  std::erase_if(out, [&](std::uint32_t clip) { return !library.has(clip); });
  return out;
}

class Homecoming {
public:
  Homecoming(ClipLibrary& library, Take& take, std::vector<std::uint32_t> homes)
      : library_(library), figure_(library.figure()), take_(take), homes_(std::move(homes)) {
    for (const std::uint32_t home : homes_) {
      shapes_.push_back(shapeOf(figure_, library.clip(home).motion, 0));
    }
    first_ = shapeOf(figure_, take.motion, 0);
    last_ = shapeOf(figure_, take.motion, take.frames() - 1);
    // Fights go back to the guard, not to the tired one.
    if (!clips::isHit(take.id) && !clips::attacks(take.id)) {
      start_ = nearest(first_);
      end_ = nearest(last_);
    }
  }

  void run() {
    fixHeight();
    const double startGap = gapOf(figure_, first_, shapes_[start_]);
    const double endGap = gapOf(figure_, last_, shapes_[end_]);
    const double near = take_.id == clips::Block ? NearGapBlock : NearGap;
    // The far end first: the near one then keeps the pose exactly.
    if (startGap > near) {
      meetStart(startGap);
    }
    if (endGap > near) {
      meetEnd(endGap);
    }
    if (startGap <= near) {
      meetStart(startGap);
    }
    if (endGap <= near) {
      meetEnd(endGap);
    }
  }

private:
  [[nodiscard]] std::size_t nearest(const Shape& shape) const;
  [[nodiscard]] bool goesBack() const { return clips::goesBack(take_.id); }
  [[nodiscard]] double widthFor(double gap) const;
  void fixHeight();
  void meetStart(double gap);
  void meetEnd(double gap);

  ClipLibrary& library_;
  const Figure& figure_;
  Take& take_;
  std::vector<std::uint32_t> homes_;
  std::vector<Shape> shapes_; // of the homes
  Shape first_;
  Shape last_;
  std::size_t start_ = 0; // the home it starts and the one it ends in
  std::size_t end_ = 0;
};

std::size_t Homecoming::nearest(const Shape& shape) const {
  const auto gap = [&](const Shape& home) { return gapOf(figure_, shape, home); };
  return static_cast<std::size_t>(std::ranges::min_element(shapes_, {}, gap) - shapes_.begin());
}

double Homecoming::widthFor(double gap) const {
  return std::min(gap > FarGap ? FarTicks : NearTicks, static_cast<double>(take_.ticks) / 3.0);
}

// A clip over or under the height of its home comes to it, down to the floor and not into it.
void Homecoming::fixHeight() {
  const double limit = WrongHeight * figure_.height;
  const double atStart = lowestOf(first_) - lowestOf(shapes_[start_]);
  const double atEnd = lowestOf(last_) - lowestOf(shapes_[end_]);
  const double foot =
      bottomOf(figure_, worldOf(figure_.rig, poseAt(take_.motion, 0)), figure_.every).front();
  const bool isLow = atStart < 0.0 && foot < 0.05 * figure_.height &&
                     (clips::lies(take_.id) || atStart > -0.25 * figure_.height);
  if (std::abs(atStart) <= limit || isLow) {
    return;
  }
  const bool whole = !goesBack() || (std::abs(atEnd) > limit && atStart * atEnd > 0.0);
  const double fade = std::max(static_cast<double>(take_.ticks) * 0.35, 1.0);
  const Line low =
      bottomOf(figure_, worldOf(figure_.rig, take_.motion, FramesPerTick), figure_.every);
  const auto places = take_.motion.places(figure_.mover);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    double drop = whole ? atStart : atStart * (1.0 - ease(tickOf(frame) / fade));
    if (atStart > 0.0) {
      drop = std::min(drop, std::max(atFrame(low, frame) - lowestOf(shapes_[start_]), 0.0));
    }
    places[frame].y -= drop;
  }
  take_.moved[figure_.mover] = true;
  first_ = shapeOf(figure_, take_.motion, 0);
  last_ = shapeOf(figure_, take_.motion, take_.frames() - 1);
}

void Homecoming::meetStart(double gap) {
  const std::size_t loop = take_.loopFrom.value_or(take_.ticks);
  if (take_.ticks < ShortClip || take_.period > 0 || loop < 3) {
    return;
  }
  const double width = std::min(widthFor(gap), static_cast<double>(loop));
  Line share;
  for (std::size_t frame = 0; frame < take_.frames(); ++frame) {
    share.push_back(1.0 - ease(tickOf(frame) / width));
  }
  meet(figure_, take_, library_.startOf(homes_[start_]), false, share);
}

void Homecoming::meetEnd(double gap) {
  if (take_.ticks < ShortClip || take_.loopFrom || !goesBack()) {
    return;
  }
  const double width = widthFor(gap);
  Line share;
  for (std::size_t frame = 0; frame < take_.frames(); ++frame) {
    share.push_back(ease(1.0 - take_.left(frame) / width));
  }
  meet(figure_, take_, library_.startOf(homes_[end_]), true, share);
}

} // namespace

void joinHome(ClipLibrary& library, Take& take) {
  auto homes = homesOf(library, take.id);
  if (!homes.empty()) {
    Homecoming{library, take, std::move(homes)}.run();
  }
}

} // namespace dwe::polish
