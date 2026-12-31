#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

// How the parts that hang move: all their tracks are one round of the loop, or the whole clip.
class Swinging {
public:
  Swinging(const Figure& figure, Take& take)
      : figure_(figure), take_(take), world_(worldOf(figure.rig, take.motion)),
        loops_(take.period > 0), count_(loops_ ? take.period * FramesPerTick : take.frames()),
        frameTime_(1.0 / (figure.rig.rate * static_cast<double>(FramesPerTick))) {
    const std::size_t root = figure.rig.root;
    if (loops_ && root != NoJoint) {
      const auto places = take.motion.places(root);
      travel_ = (places.back() - places.front()) *
                (static_cast<double>(take.period) / static_cast<double>(take.ticks - 1));
    }
  }

  void swing(const Loose& loose);

private:
  using Places = std::vector<Vec3>;

  [[nodiscard]] Places oneRound(const Places& track, Vec3 travel) const;
  [[nodiscard]] Places pullOn(const Places& middle) const;
  [[nodiscard]] Places answer(const Loose& loose, const Places& force) const;
  [[nodiscard]] std::size_t roundFrame(std::size_t frame) const;

  const Figure& figure_;
  Take& take_;
  Motion world_;
  bool loops_;
  std::size_t count_;
  double frameTime_; // seconds
  Vec3 travel_{0.0}; // of the entity in one round
};

// One round of the loop, closed over the frames it lacks.
Swinging::Places Swinging::oneRound(const Places& track, Vec3 travel) const {
  const std::size_t frames = track.size();
  if (count_ <= frames) {
    return {track.end() - static_cast<std::ptrdiff_t>(count_), track.end()};
  }
  Places out = track;
  const auto missing = static_cast<double>(count_ - frames + 1);
  for (std::size_t i = 1; out.size() < count_; ++i) {
    out.push_back(track.back() +
                  (track.front() + travel - track.back()) * (static_cast<double>(i) / missing));
  }
  return out;
}

// The acceleration of the middle of the part, softened.
Swinging::Places Swinging::pullOn(const Places& middle) const {
  const auto around = [&](const Places& track, std::size_t frame, Vec3 travel) {
    const Vec3 before = frame > 0 ? track[frame - 1] : loops_ ? track.back() - travel : track[0];
    const Vec3 after = frame + 1 < count_ ? track[frame + 1]
                       : loops_           ? track.front() + travel
                                          : track.back();
    return before + after;
  };
  Places pull;
  for (std::size_t frame = 0; frame < count_; ++frame) {
    pull.push_back((around(middle, frame, travel_) - 2.0 * middle[frame]) *
                   (1.0 / frameTime_ / frameTime_));
  }
  if (!loops_) {
    pull.front() = Vec3{0.0};
    pull.back() = Vec3{0.0};
  }
  Places out;
  for (std::size_t frame = 0; frame < count_; ++frame) {
    out.push_back((around(pull, frame, Vec3{0.0}) + pull[frame]) * (1.0 / 3.0));
  }
  return out;
}

// The spring's turn at each frame. A loop runs a few rounds first, until it repeats.
Swinging::Places Swinging::answer(const Loose& loose, const Places& force) const {
  constexpr int WarmUp = 3;
  constexpr int Halves = 2;
  const double half = frameTime_ / Halves;
  Places out(count_);
  Vec3 turn{0.0};
  Vec3 speed{0.0};
  for (int round = loops_ ? WarmUp : 0; round >= 0; --round) {
    for (std::size_t frame = 0; frame < count_; ++frame) {
      for (int step = 0; step < Halves; ++step) {
        speed += (force[frame] - loose.pace * loose.pace * turn -
                  2.0 * loose.damping * loose.pace * speed) *
                 half;
        turn += speed * half;
      }
      const double angle = glm::length(turn);
      out[frame] =
          angle < 1e-9 ? turn : turn * (loose.limit * std::tanh(angle / loose.limit) / angle);
    }
  }
  return out;
}

std::size_t Swinging::roundFrame(std::size_t frame) const {
  const std::size_t frames = take_.frames();
  if (count_ > frames) {
    return frame;
  }
  const std::size_t start = frames - count_;
  return frame >= start ? frame - start : count_ - start + frame;
}

void Swinging::swing(const Loose& loose) {
  Places arm;
  Places middle;
  for (std::size_t frame = 0; frame < take_.frames(); ++frame) {
    arm.push_back(world_.turns(loose.joint)[frame] * loose.middle);
    middle.push_back(world_.places(loose.joint)[frame] + arm.back());
  }
  arm = oneRound(arm, Vec3{0.0});
  Places force = pullOn(oneRound(middle, travel_));
  const double strongest = loose.pace * loose.pace * loose.limit * 1.2;
  const double shortest = 0.03 * figure_.height;
  for (std::size_t frame = 0; frame < count_; ++frame) {
    const double size = std::max(glm::dot(arm[frame], arm[frame]), shortest * shortest);
    const Vec3 pull = glm::cross(arm[frame], force[frame]) * (-loose.share / size);
    force[frame] = pull * std::min(1.0, strongest / std::max(glm::length(pull), 1e-9));
  }
  const Places turn = answer(loose, force);
  const auto turns = take_.motion.turns(loose.joint);
  for (std::size_t frame = 0; frame < turns.size(); ++frame) {
    const double fade = loops_ ? 1.0 : ease(take_.left(frame) / 4.0);
    const Quat parent = figure_.rig.parentTurn(world_, loose.joint, frame);
    turns[frame] = turnBy(glm::conjugate(parent) * (turn[roundFrame(frame)] * fade)) * turns[frame];
  }
  take_.turned[loose.joint] = true;
}

} // namespace

void swing(const Figure& figure, Take& take) {
  Swinging swinging{figure, take};
  for (const Loose& loose : figure.loose) {
    swinging.swing(loose);
  }
}

} // namespace dwe::polish
