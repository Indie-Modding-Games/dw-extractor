#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>
#include <utility>
#include <vector>

#include "pass/ClipKinds.hpp"
#include "pass/LimbReach.hpp"
#include "pass/Steps.hpp"
#include "pass/TrackMeasures.hpp"

namespace dwe::polish {

namespace {

// The most a foot is moved to stand still, or lifted off the floor.
constexpr double MostSlide = 0.12;
constexpr double MostLiftWalking = 0.12;
constexpr double MostLift = 0.08;

// How far a foot's correction takes to come in and to go out.
constexpr std::size_t FadeFrames = 3 * FramesPerTick;

struct Span {
  std::size_t first = 0;
  std::size_t end = 0;
};
// The runs of frames that pass a test.
template <typename Test>
std::vector<Span> spansWhere(std::size_t count, const Test& test) {
  std::vector<Span> out;
  for (std::size_t frame = 0; frame < count; ++frame) {
    if (!test(frame)) {
      continue;
    }
    if (out.empty() || out.back().end != frame) {
      out.push_back({frame, frame});
    }
    out.back().end = frame + 1;
  }
  return out;
}

// Where a foot is in the clip, and where it should be.
struct FootTrack {
  std::vector<Vec3> sole;  // the middle of the sole
  Line low;                // the lowest corner
  std::vector<Vec3> slide; // what keeps it still while it stands
  std::vector<bool> stands;
};

FootTrack trackOf(const Limb& limb, const Motion& wanted) {
  FootTrack out;
  out.slide.assign(wanted.frames, Vec3{0.0});
  out.stands.assign(wanted.frames, false);
  for (std::size_t frame = 0; frame < wanted.frames; ++frame) {
    out.sole.push_back(cornerAt(wanted, {limb.foot, limb.anchor}, frame));
    double low = Huge;
    for (const Vec3 corner : limb.sole) {
      low = std::min(low, cornerAt(wanted, {limb.foot, corner}, frame).y);
    }
    out.low.push_back(low);
  }
  return out;
}

// The speed of the sole over the ground, in units per tick.
Line speedOf(const std::vector<Vec3>& sole) {
  static constexpr std::array<double, 5> Window{1.0, 2.0, 3.0, 2.0, 1.0};
  Line out;
  for (std::size_t frame = 0; frame + 1 < sole.size(); ++frame) {
    const Vec3 step = sole[frame + 1] - sole[frame];
    out.push_back(std::hypot(step.x, step.z) * static_cast<double>(FramesPerTick));
  }
  out.push_back(out.back());
  return smoothed(padded(out, Window.size() / 2, false), Window);
}

class Planting {
public:
  Planting(const Figure& figure, Take& take, const Motion& wanted)
      : figure_(figure), take_(take), wanted_(wanted), world_(worldOf(figure.rig, take.motion)),
        walks_(clips::walks(take.id)) {}

  void plant(const Limb& limb);

private:
  void findStanding(FootTrack& foot) const;
  void fadeSlides(FootTrack& foot) const;
  [[nodiscard]] Line liftOf(const FootTrack& foot) const;
  [[nodiscard]] double edgeFade(std::size_t frame) const;
  void follow(const Limb& limb, const std::vector<Vec3>& target);
  [[nodiscard]] double jerkOfLimb(const Limb& limb) const;

  const Figure& figure_;
  Take& take_;
  const Motion& wanted_; // the clip's own motion, in world space
  Motion world_;         // the motion as it is now
  bool walks_;
};

// A clip that does not loop keeps its first and last poses.
double Planting::edgeFade(std::size_t frame) const {
  return take_.period > 0 ? 1.0 : ease(tickOf(frame) / 2.0) * ease(take_.left(frame) / 2.0);
}

// A foot stands while it is near the floor and slow; it is then kept at the middle of where it was.
void Planting::findStanding(FootTrack& foot) const {
  constexpr std::size_t Shortest = 2 * FramesPerTick;
  const std::size_t root = figure_.rig.root;
  const Line speed = speedOf(foot.sole);
  const double near = std::max(percentile(foot.low, 20.0), 0.0) + 0.04 * figure_.height;
  double slow = 0.012 * figure_.height;
  if (walks_) {
    const auto places = std::as_const(take_.motion).places(root == NoJoint ? 0 : root);
    const double way = root == NoJoint ? 0.0 : glm::length(places.back() - places.front());
    slow = 0.65 * way / static_cast<double>(take_.ticks - 1);
  }
  const auto spans = spansWhere(foot.low.size(), [&](std::size_t frame) {
    return foot.low[frame] < near && speed[frame] < slow;
  });
  const double most = MostSlide * figure_.height;
  for (const Span span : spans) {
    if (span.end - span.first < Shortest) {
      continue;
    }
    const auto soles = std::span{foot.sole}.subspan(span.first, span.end - span.first);
    const Vec3 middle = meanOf({soles.begin(), soles.end()});
    for (std::size_t frame = span.first; frame < span.end; ++frame) {
      const Vec3 off = middle - foot.sole[frame];
      foot.slide[frame] = {std::clamp(off.x, -most, most), 0.0, std::clamp(off.z, -most, most)};
      foot.stands[frame] = true;
    }
  }
}

// The correction comes in and goes out softly; round a loop, over its seam.
void Planting::fadeSlides(FootTrack& foot) const {
  const std::size_t frames = foot.slide.size();
  const std::size_t side = take_.isRound() ? frames - 1 : 0;
  const std::size_t count = frames + 2 * side;
  const auto inside = [&](std::size_t frame) {
    return frame < side ? frame : frame < side + frames ? frame - side : frame - side - frames + 1;
  };
  const auto spans =
      spansWhere(count, [&](std::size_t frame) { return foot.stands[inside(frame)]; });
  std::vector<Vec3> added(count, Vec3{0.0});
  const auto fade = [&](std::size_t from, std::size_t room, bool forward) {
    const std::size_t far = std::min(FadeFrames, std::max<std::size_t>(room, 1));
    for (std::size_t i = 1; i <= far; ++i) {
      const bool fits = forward ? from + i < count : from >= i;
      if (fits) {
        added[forward ? from + i : from - i] +=
            foot.slide[inside(from)] *
            (1.0 - ease(static_cast<double>(i) / static_cast<double>(far + 1)));
      }
    }
  };
  for (std::size_t i = 0; i < spans.size(); ++i) {
    fade(spans[i].first, spans[i].first - (i > 0 ? spans[i - 1].end : 0), false);
    fade(spans[i].end - 1, (i + 1 < spans.size() ? spans[i + 1].first : count) - spans[i].end,
         true);
  }
  for (std::size_t frame = 0; frame < frames; ++frame) {
    foot.slide[frame] = (foot.slide[frame] + added[frame + side]) * edgeFade(frame);
  }
}

// How much the foot has to rise to stay off the floor.
Line Planting::liftOf(const FootTrack& foot) const {
  constexpr std::size_t Half = 4;
  Line out(foot.low.size(), 0.0);
  const bool stays =
      walks_ || clips::idles(take_.id) || (clips::cares(take_.id) && !clips::lies(take_.id));
  if (!stays) {
    return out;
  }
  const double most = (walks_ ? MostLiftWalking : MostLift) * figure_.height;
  for (std::size_t frame = 0; frame < out.size(); ++frame) {
    const double over = foot.stands[frame] ? -0.005 : walks_ ? 0.025 : -0.01;
    out[frame] = std::clamp(over * figure_.height - foot.low[frame], 0.0, most);
  }
  out = smoothed(padded(out, Half, take_.isRound()), bell(2 * Half + 1));
  for (std::size_t frame = 0; frame < out.size(); ++frame) {
    out[frame] *= edgeFade(frame);
  }
  return out;
}

// The largest jerk of the knee and the end as the motion has them now.
double Planting::jerkOfLimb(const Limb& limb) const {
  std::vector<std::size_t> chain;
  for (std::size_t joint = limb.end; joint != limb.hip; joint = figure_.rig.parents[joint]) {
    chain.insert(chain.begin(), joint);
  }
  const auto hips = world_.places(limb.hip);
  std::vector<Vec3> places{hips.begin(), hips.end()};
  std::vector<Quat> turns;
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    turns.push_back(figure_.rig.parentTurn(world_, limb.hip, frame) *
                    take_.motion.turns(limb.hip)[frame]);
  }
  double most = 0.0;
  for (const std::size_t joint : chain) {
    const Vec3 scale = figure_.rig.scales[figure_.rig.parents[joint]];
    for (std::size_t frame = 0; frame < places.size(); ++frame) {
      places[frame] += turns[frame] * (take_.motion.places(joint)[frame] * scale);
      turns[frame] = turns[frame] * take_.motion.turns(joint)[frame];
    }
    if (joint == limb.knee || joint == limb.end) {
      most = std::max(most, jerkOf(places));
    }
  }
  return most;
}

// Moves the leg as much of the way to its target as it can go without a snap.
void Planting::follow(const Limb& limb, const std::vector<Vec3>& target) {
  const std::array<std::size_t, 3> joints{limb.hip, limb.knee, limb.end};
  std::array<std::vector<Quat>, 3> was;
  std::array<double, 3> limits{};
  double limit = 0.0;
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const auto turns = std::as_const(take_.motion).turns(joints[i]);
    was[i].assign(turns.begin(), turns.end());
    const double snap = std::max(snapOf(turns), snapOf(take_.source->motion.turns(joints[i])));
    limits[i] = std::max(1.4 * snap + 6.0, 40.0);
  }
  for (const std::size_t joint : {limb.knee, limb.end}) {
    limit = std::max(
        {limit, jerkOf(wanted_.places(joint)), jerkOf(std::as_const(world_).places(joint))});
  }
  limit = 1.3 * limit + 0.04 * figure_.height;
  const LimbReach reach{figure_, limb, world_, wanted_.turns(limb.end)};
  const auto ends = std::as_const(world_).places(limb.end);
  const auto restore = [&] {
    for (std::size_t i = 0; i < joints.size(); ++i) {
      std::ranges::copy(was[i], take_.motion.turns(joints[i]).begin());
      take_.turned[joints[i]] = true;
    }
  };
  for (const double share : {1.0, 0.6, 0.3}) {
    restore();
    std::vector<Vec3> goals;
    for (std::size_t frame = 0; frame < target.size(); ++frame) {
      goals.push_back(ends[frame] + (target[frame] - ends[frame]) * share);
    }
    reach.reach(take_.motion, goals);
    bool fits = true;
    for (std::size_t i = 0; i < joints.size(); ++i) {
      fits = fits && snapOf(take_.motion.turns(joints[i])) <= limits[i];
    }
    if (fits && jerkOfLimb(limb) <= limit) {
      return;
    }
  }
  restore();
}

void Planting::plant(const Limb& limb) {
  FootTrack foot = trackOf(limb, wanted_);
  findStanding(foot);
  if (std::ranges::contains(foot.stands, true)) {
    fadeSlides(foot);
  }
  const Line lift = liftOf(foot);
  std::vector<Vec3> target;
  for (std::size_t frame = 0; frame < wanted_.frames; ++frame) {
    target.push_back(wanted_.places(limb.end)[frame] + foot.slide[frame] +
                     Vec3{0.0, lift[frame], 0.0});
  }
  follow(limb, target);
}

} // namespace

void plantFeet(const Figure& figure, Take& take, const Motion& wanted) {
  Planting planting{figure, take, wanted};
  for (const Limb& limb : figure.limbs) {
    planting.plant(limb);
  }
}

} // namespace dwe::polish
