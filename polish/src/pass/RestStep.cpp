#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>

#include "pass/ClipKinds.hpp"
#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

enum class Rest : std::uint8_t { OwnPose, OnBack, OnSide, Crouch };

// A lying body reaches this much of what it reached standing, at most.
constexpr double LyingReach = 0.92;
// Its own flattest pose serves when it is this low.
constexpr double FlatEnough = 0.55;

// The share of its standing reach over which a clip's end counts as standing.
double standingLimit(const Figure& figure, bool falls) {
  const Body& body = figure.body;
  if (body.height < 0.55 * std::max(body.width, body.depth)) {
    return figure.manyLimbs && !falls ? 0.9 : 1.15;
  }
  return falls ? 0.8 : 0.87;
}

double clearance(const Body& body, std::size_t joint) {
  const auto& placed = body.at[joint].placed;
  return placed.empty() ? 0.0 : Box{placed}.low.y - body.floor;
}

class LayingDown {
public:
  LayingDown(ClipLibrary& library, Take& take)
      : library_(library), figure_(library.figure()), take_(take),
        stand_(poseAt(
            library.clip(falls() && library.has(clips::Guard) ? clips::Guard : clips::Idle).motion,
            0)),
        goal_(stand_), top_(reachOf(figure_, stand_, 0)) {}

  // Whether the clip ends standing and there is a way to lie down.
  bool plan();
  // Goes down on its side or its back instead of the way it had planned.
  void planTurn(Rest rest) {
    rest_ = rest;
    goal_ = stand_;
  }
  void run();

private:
  [[nodiscard]] bool falls() const { return take_.id == clips::Fall; }
  void readTimes();
  void goToPose();
  void crouch();
  void turnOver();
  void touchFloor();

  ClipLibrary& library_;
  const Figure& figure_;
  Take& take_;
  Motion stand_;
  Motion goal_;
  double top_; // how high it reaches standing
  Rest rest_ = Rest::Crouch;
  double drop_ = 0.0; // of a crouch
  Line down_;         // how far down it is at each frame, with a bounce at the end of a fall
  Line share_;        // how much of the goal's pose it has
};

bool LayingDown::plan() {
  const Body& body = figure_.body;
  if (reachOf(figure_, take_.motion, take_.frames() - 1) < standingLimit(figure_, falls()) * top_) {
    return false;
  }
  const bool onFours = body.build == Build::Quadruped || body.build == Build::ManyLegs;
  const Motion& flattest = library_.flattest();
  const bool lowPose = tallness(figure_, shapeOf(figure_, flattest, 0)) < FlatEnough * top_;
  const double head =
      body.at[body.head].placed.empty() ? 0.0 : clearance(body, body.head) + 0.04 * figure_.height;
  drop_ = std::min(0.95 * std::min(clearance(body, body.trunk), head), 0.6 * figure_.height);
  if (!falls() && (figure_.manyLimbs || (onFours && !lowPose)) &&
      (drop_ < 0.12 * figure_.height || figure_.limbs.empty())) {
    return false;
  }
  if (figure_.manyLimbs) {
    rest_ = falls() ? Rest::OnBack : Rest::Crouch;
    goal_ = falls() ? library_.mostFolded() : stand_;
  } else if (lowPose) {
    rest_ = Rest::OwnPose;
    goal_ = flattest;
  } else if (falls()) {
    rest_ = body.build == Build::Biped ? Rest::OnBack : Rest::OnSide;
  } else {
    rest_ = onFours ? Rest::Crouch : Rest::OnSide;
  }
  return true;
}

void LayingDown::readTimes() {
  const double start = falls() ? 0.12 : 0.1;
  const double end = falls() ? 0.6 : 0.8;
  const auto last = static_cast<double>(take_.ticks - 1);
  const auto ticks = static_cast<double>(take_.ticks);
  down_.clear();
  share_.clear();
  for (std::size_t frame = 0; frame < take_.frames(); ++frame) {
    const double time = tickOf(frame) / last;
    const double u = std::clamp((time - start) / (end - start), 0.0, 1.0);
    double down = falls() ? std::pow(u, 2.2) : ease(u);
    if (falls() && u >= 1.0) { // bounces once
      const double after = std::clamp((time - end) / 0.22, 0.0, 1.0);
      down -= 0.08 * std::sin(std::numbers::pi * after) * (1.0 - after);
    }
    if (falls() && u < 0.2) { // rises a little before it goes
      down -= 0.05 * std::sin(std::numbers::pi * std::clamp(time / start / 2.0, 0.0, 1.0));
    }
    down_.push_back(down);
    share_.push_back(rest_ == Rest::OwnPose
                         ? std::clamp(down, 0.0, 1.0)
                         : ease((tickOf(frame) - ticks * start) / (ticks * (end - start))));
  }
}

void LayingDown::goToPose() {
  constexpr double OtherPose = 0.3;
  Motion& motion = take_.motion;
  const std::size_t root = figure_.rig.root;
  const bool startsStanding = gapOf(figure_, shapeOf(figure_, take_.source->motion, 0),
                                    shapeOf(figure_, stand_, 0)) <= OtherPose;
  for (std::size_t joint = 0; joint < motion.joints; ++joint) {
    const auto turns = motion.turns(joint);
    const auto places = motion.places(joint);
    if (!startsStanding) {
      std::ranges::fill(turns, stand_.turns(joint).front());
    }
    if (!startsStanding && joint != root) {
      std::ranges::fill(places, stand_.places(joint).front());
    }
    const Quat goal = near(goal_.turns(joint).front(), turns[turns.size() / 2]);
    for (std::size_t frame = 0; frame < turns.size(); ++frame) {
      turns[frame] = unit(turns[frame] + (goal - turns[frame]) * share_[frame]);
      if (joint != root) {
        places[frame] += (goal_.places(joint).front() - places[frame]) * share_[frame];
      }
    }
  }
}

void LayingDown::crouch() {
  const auto places = take_.motion.places(figure_.mover);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    places[frame].y -= down_[frame] * drop_;
  }
  take_.crouches = true;
}

void LayingDown::turnOver() {
  const bool onBack = rest_ == Rest::OnBack;
  const double angle = figure_.manyLimbs ? -168.0 : onBack ? -86.0 : 80.0;
  const Vec3 axis = onBack ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 0.0, 1.0};
  const std::size_t root = figure_.rig.root;
  const bool underRoot = root != NoJoint && figure_.rig.parents[figure_.mover] == root;
  const auto turns = take_.motion.turns(figure_.mover);
  for (std::size_t frame = 0; frame < turns.size(); ++frame) {
    const Quat facing = underRoot ? take_.motion.turns(root)[frame] : NoTurn;
    const Quat over = turnBy(axis * (glm::radians(angle) * down_[frame]));
    turns[frame] = glm::conjugate(facing) * over * facing * turns[frame];
  }
}

void LayingDown::touchFloor() {
  const Line low = bottomOf(figure_, worldOf(figure_.rig, take_.motion), figure_.solid);
  const auto places = take_.motion.places(figure_.mover);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    places[frame].y -= low[frame] * std::clamp(down_[frame] * 3.0, 0.0, 1.0);
  }
}

void LayingDown::run() {
  readTimes();
  goToPose();
  if (rest_ == Rest::Crouch) {
    crouch();
  } else {
    if (rest_ != Rest::OwnPose) {
      turnOver();
    }
    touchFloor();
  }
  for (const std::size_t joint : figure_.body.joints) {
    take_.turned[joint] = true;
  }
  take_.moved[figure_.mover] = true;
}

} // namespace

void layDown(ClipLibrary& library, Take& take) {
  const Figure& figure = library.figure();
  const double before = reachOf(figure, take.motion, take.frames() - 1);
  const Take kept = take;
  for (const auto other :
       {std::optional<Rest>{}, std::optional{Rest::OnSide}, std::optional{Rest::OnBack}}) {
    take = kept;
    LayingDown rest{library, take};
    if (!rest.plan()) {
      return;
    }
    if (other) {
      rest.planTurn(*other);
    }
    rest.run();
    if (reachOf(figure, take.motion, take.frames() - 1) < LyingReach * before) {
      take.lies = true;
      return;
    }
  }
  take = kept;
}

} // namespace dwe::polish
