#include "pass/SmoothClips.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include "pass/Curve.hpp"

namespace dwe::polish {

namespace {

// What a straight line may miss before a tick counts as a pose of its own.
constexpr double PoseDegrees = 0.6;
constexpr double PoseLength = 0.003; // of the height
// The change that counts as a snap.
constexpr double SnapTurn = 0.3;    // between two quaternions
constexpr double SnapLength = 0.12; // of the height
// The gap between the ends of a loop that its last ticks close.
constexpr double OpenTurn = 0.12;
constexpr double OpenLength = 0.05; // of the height
constexpr std::size_t ClosingTicks = 5;

struct Times {
  std::size_t ticks = 0;
  std::size_t period = 0;
  Line frames; // in ticks
};

// Brings the last ticks of a loop to how it starts.
template <typename Value>
void closeLoop(std::vector<Value>& values, Value gap) {
  const std::size_t width = std::min(ClosingTicks, values.size() / 3);
  for (std::size_t i = 0; i <= width; ++i) {
    values[values.size() - 1 - width + i] +=
        gap * ease(static_cast<double>(i) / static_cast<double>(width));
  }
}

// Straight between ticks: for a loop that turns half round between its ends.
void straightTurns(const std::vector<Quat>& ticks, std::span<Quat> out) {
  for (std::size_t frame = 0; frame < out.size(); ++frame) {
    const std::size_t tick = frame / FramesPerTick;
    const Quat next = ticks[std::min(tick + 1, ticks.size() - 1)];
    out[frame] = unit(ticks[tick] + (next - ticks[tick]) * tickOf(frame % FramesPerTick));
  }
}

void smoothTurns(std::span<const Quat> ticks, const Times& times, bool closes,
                 std::span<Quat> out) {
  std::vector<Quat> values{ticks.begin(), ticks.end()};
  for (std::size_t tick = 1; tick < values.size(); ++tick) {
    values[tick] = near(values[tick], values[tick - 1]);
  }
  if (closes) {
    const Quat gap = near(values.front(), values.back()) - values.back();
    if (std::sqrt(glm::dot(gap, gap)) > OpenTurn) {
      closeLoop(values, gap);
      std::ranges::transform(values, values.begin(), [](Quat q) { return unit(q); });
    }
  }
  if (times.period > 0 && glm::dot(values.back(), values[times.ticks - times.period]) < 0.0) {
    straightTurns(values, out);
    return;
  }
  Track track{4, {}};
  for (const Quat& q : values) {
    track.values.insert(track.values.end(), {q.x, q.y, q.z, q.w});
  }
  const double error = std::sin(glm::radians(PoseDegrees) / 2.0);
  const Track curve = curveOf(track, times.period, error, SnapTurn, times.frames);
  for (std::size_t frame = 0; frame < out.size(); ++frame) {
    const auto q = curve.point(frame);
    out[frame] = unit(Quat{q[3], q[0], q[1], q[2]});
  }
}

void smoothPlaces(std::span<const Vec3> ticks, const Times& times, bool closes, double height,
                  std::span<Vec3> out) {
  std::vector<Vec3> values{ticks.begin(), ticks.end()};
  const std::size_t last = values.size() - 1;
  if (closes) {
    const Vec3 gap = values.front() - values.back();
    if (glm::length(gap) > OpenLength * height) {
      closeLoop(values, gap);
    }
  }
  // A loop that travels is smoothed as if it stood still.
  const Vec3 drift = times.period > 0 && times.period <= last
                         ? (values.back() - values[last - times.period]) *
                               (1.0 / static_cast<double>(times.period))
                         : Vec3{0.0};
  Track track{3, {}};
  for (std::size_t tick = 0; tick <= last; ++tick) {
    const Vec3 v = values[tick] - static_cast<double>(tick) * drift;
    track.values.insert(track.values.end(), {v.x, v.y, v.z});
  }
  const Track curve =
      curveOf(track, times.period, PoseLength * height, SnapLength * height, times.frames);
  for (std::size_t frame = 0; frame < out.size(); ++frame) {
    const auto v = curve.point(frame);
    out[frame] = Vec3{v[0], v[1], v[2]} + times.frames[frame] * drift;
  }
}

double spanOf(std::span<const Quat> values) {
  Quat low = values.front();
  Quat high = low;
  for (const Quat q : values) {
    for (glm::length_t i = 0; i < 4; ++i) {
      low[i] = std::min(low[i], q[i]);
      high[i] = std::max(high[i], q[i]);
    }
  }
  return largest(high - low);
}
double spanOf(std::span<const Vec3> values) {
  return largest(Box{{values.begin(), values.end()}}.span());
}

template <typename Value>
void holdTicks(std::span<const Value> ticks, std::span<Value> out) {
  for (std::size_t frame = 0; frame < out.size(); ++frame) {
    out[frame] = ticks[frame / FramesPerTick];
  }
}

} // namespace

SmoothClip smoothClip(const Figure& figure, const assets::AnimationClip& clip) {
  constexpr double Still = 1e-6;
  constexpr std::size_t FewestTicks = 5;
  const Motion ticks = ticksOf(figure.rig, clip);
  SmoothClip out;
  Times times{.ticks = ticks.frames, .period = 0, .frames = {}};
  if (clip.endsInLoop && !clip.loops.empty()) {
    out.loopFrom = clip.loops.back().firstTick;
    if (*out.loopFrom <= 1 && times.ticks >= FewestTicks) {
      times.period = times.ticks - *out.loopFrom;
    }
  }
  const std::size_t frames = (times.ticks - 1) * FramesPerTick + 1;
  for (std::size_t frame = 0; frame < frames; ++frame) {
    times.frames.push_back(tickOf(frame));
  }
  out.ticks = times.ticks;
  out.period = times.period;
  out.motion = restMotion(figure.rig, frames);
  out.turned.assign(ticks.joints, false);
  out.moved.assign(ticks.joints, false);
  for (const assets::AnimationChannel& channel : clip.channels) {
    if (channel.path == assets::ChannelPath::Scale) {
      continue;
    }
    out.moves = true;
    const std::size_t joint = channel.node;
    const bool steps = channel.interpolation == assets::Interpolation::Step;
    const bool closes = times.period == times.ticks - 1 && joint != figure.rig.root;
    if (channel.path == assets::ChannelPath::Rotation) {
      const auto from = std::as_const(ticks).turns(joint);
      out.turned[joint] = true;
      if (steps || spanOf(from) < Still) {
        holdTicks(from, out.motion.turns(joint));
      } else {
        smoothTurns(from, times, closes, out.motion.turns(joint));
      }
      continue;
    }
    const auto from = std::as_const(ticks).places(joint);
    out.moved[joint] = true;
    if (steps || spanOf(from) < Still) {
      holdTicks(from, out.motion.places(joint));
    } else {
      smoothPlaces(from, times, closes, figure.height, out.motion.places(joint));
    }
  }
  return out;
}

} // namespace dwe::polish
