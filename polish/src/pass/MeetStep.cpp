#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

// Differences too small to see.
constexpr double SameTurn = 1e-4;
constexpr double SamePlace = 1e-3;
constexpr double SameHeight = 0.01;

// Turns are compared as the body sees them, not joint by joint.
class Meeting {
public:
  Meeting(const Figure& figure, Take& take, const Motion& pose, bool atEnd, const Line& share)
      : figure_(figure), take_(take), pose_(pose), share_(share),
        edge_(atEnd ? take.frames() - 1 : 0), was_(worldOf(figure.rig, take.motion)), now_(was_),
        goal_(worldOf(figure.rig, pose)) {
    const std::size_t root = figure.rig.root;
    if (root != NoJoint) {
      facing_ = was_.turns(root)[edge_] * glm::conjugate(goal_.turns(root).front());
    }
  }

  void run() {
    for (const std::size_t joint : figure_.rig.order) {
      const bool bends = std::ranges::contains(figure_.body.joints, joint) &&
                         joint != figure_.rig.root && !turnHinge(joint);
      if (bends) {
        turnInWorld(joint);
      } else {
        carry(joint);
      }
    }
  }

private:
  bool turnHinge(std::size_t joint);
  void turnInWorld(std::size_t joint);
  void carry(std::size_t joint);
  void move();

  const Figure& figure_;
  Take& take_;
  const Motion& pose_;
  const Line& share_;
  std::size_t edge_; // the frame that meets the pose
  Motion was_;
  Motion now_;
  Motion goal_;
  Quat facing_ = NoTurn; // from the pose's own way of standing to the clip's
};

// The joint's turn in the world from its parent's new one.
void Meeting::carry(std::size_t joint) {
  const auto turns = take_.motion.turns(joint);
  for (std::size_t frame = 0; frame < turns.size(); ++frame) {
    now_.turns(joint)[frame] = figure_.rig.parentTurn(now_, joint, frame) * turns[frame];
  }
}

// A knee or an elbow opens and closes in its own hinge, unless it is turned round.
bool Meeting::turnHinge(std::size_t joint) {
  const auto& parts = figure_.body.at;
  const std::size_t parent = figure_.rig.parents[joint];
  const Part part = parts[joint].part;
  if ((part != Part::Leg && part != Part::Arm) || parent == NoJoint || parts[parent].part != part) {
    return false;
  }
  const auto turns = take_.motion.turns(joint);
  const Vec3 change = turnVector(glm::conjugate(turns[edge_]) * pose_.turns(joint).front());
  if (glm::length(change) >= std::numbers::pi / 2.0) {
    return false;
  }
  if (largest(change) > SameTurn) {
    for (std::size_t frame = 0; frame < turns.size(); ++frame) {
      turns[frame] = turns[frame] * turnBy(change * share_[frame]);
    }
    take_.turned[joint] = true;
  }
  return true;
}

void Meeting::turnInWorld(std::size_t joint) {
  const auto was = std::as_const(was_).turns(joint);
  const auto now = now_.turns(joint);
  const auto turns = take_.motion.turns(joint);
  const Vec3 change = turnVector(facing_ * goal_.turns(joint).front() * glm::conjugate(was[edge_]));
  const bool changes = largest(change) > SameTurn;
  std::vector<Quat> own;
  double most = 0.0;
  for (std::size_t frame = 0; frame < turns.size(); ++frame) {
    now[frame] = changes ? turnBy(change * share_[frame]) * was[frame] : was[frame];
    own.push_back(glm::conjugate(figure_.rig.parentTurn(now_, joint, frame)) * now[frame]);
    most = std::max(most, 1.0 - std::abs(glm::dot(own.back(), turns[frame])));
  }
  if (most > 1e-8) {
    std::ranges::copy(own, turns.begin());
    take_.turned[joint] = true;
  }
  if (joint == figure_.mover) {
    move();
  }
}

void Meeting::move() {
  const auto places = take_.motion.places(figure_.mover);
  const Vec3 change = pose_.places(figure_.mover).front() - places[edge_];
  if (largest(change) <= SamePlace * figure_.height) {
    return;
  }
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    places[frame] += change * share_[frame];
  }
  take_.moved[figure_.mover] = true;
}

struct Bottoms {
  Line firm;
  Line every;
};
Bottoms bottomsOf(const Figure& figure, const Motion& motion) {
  const Motion world = worldOf(figure.rig, motion, FramesPerTick);
  return {bottomOf(figure, world, figure.firm), bottomOf(figure, world, figure.every)};
}

// The lowest point goes evenly from one pose to the other: the body never sinks and jumps back
// while the legs fold.
void levelBottom(const Figure& figure, Take& take, const Bottoms& was, bool atEnd,
                 const Line& share) {
  const Bottoms now = bottomsOf(figure, take.motion);
  const std::size_t edge = atEnd ? take.ticks - 1 : 0;
  Line lift;
  double most = 0.0;
  for (std::size_t tick = 0; tick < take.ticks; ++tick) {
    const double part = share[tick * FramesPerTick];
    const double inside = std::min({part * 20.0, (1.0 - part) * 20.0, 1.0});
    const auto missing = [&](const Line& before, const Line& after) {
      return (std::lerp(before[tick], after[edge], part) - after[tick]) * inside;
    };
    const double firm = missing(was.firm, now.firm);
    const double every = missing(was.every, now.every);
    const double smaller = std::abs(firm) < std::abs(every) ? firm : every;
    lift.push_back(firm * every > 0.0 ? smaller : 0.0);
    most = std::max(most, std::abs(lift.back()));
  }
  if (most <= SameHeight * figure.height) {
    return;
  }
  const auto places = take.motion.places(figure.mover);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    places[frame].y += atFrame(lift, frame);
  }
  take.moved[figure.mover] = true;
}

} // namespace

void meet(const Figure& figure, Take& take, const Motion& pose, bool atEnd, const Line& share) {
  const Bottoms was = bottomsOf(figure, take.motion);
  Meeting{figure, take, pose, atEnd, share}.run();
  levelBottom(figure, take, was, atEnd, share);
}

} // namespace dwe::polish
