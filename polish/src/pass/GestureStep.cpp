#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <vector>

#include "pass/ClipKinds.hpp"
#include "pass/Curve.hpp"
#include "pass/GestureMoves.hpp"
#include "pass/Steps.hpp"

namespace dwe::polish {

namespace {

// Where what hangs from a joint points, in the guard.
Vec3 wayOf(const Figure& figure, const Motion& stand, std::size_t joint) {
  std::vector<Vec3> corners;
  for (const Corner& point : figure.points) {
    if (std::ranges::contains(figure.body.at[joint].below, point.joint)) {
      corners.push_back(cornerAt(stand, point, 0));
    }
  }
  return corners.empty() ? Vec3{0.0} : meanOf(corners) - stand.places(joint).front();
}

double sideOf(const Figure& figure, std::size_t joint) {
  return meanOf(figure.body.at[joint].cloud).x < 0.0 ? -1.0 : 1.0;
}

// The joints that the gesture moves above the hips.
struct UpperBody {
  std::size_t skull = NoJoint;
  std::size_t jaw = NoJoint;
  std::size_t chest = NoJoint; // bends with the body, when it can
  std::vector<std::size_t> arms;
  bool hipsStay = false; // the legs cannot be told apart, so only the chest moves
};

// The body's head is often its jaw, which hangs from the skull; and the chest is what holds the
// arms, or the neck of a snake.
UpperBody readUpperBody(const Figure& figure) {
  UpperBody out;
  const Body& body = figure.body;
  const auto& parents = figure.rig.parents;
  out.skull = body.head;
  const std::size_t over = parents[body.head];
  if (over != NoJoint && over != figure.mover && body.at[body.head].children.empty() &&
      !body.at[over].placed.empty() &&
      meanOf(body.at[body.head].placed).y < meanOf(body.at[over].placed).y) {
    out.jaw = body.head;
    out.skull = over;
  }
  out.arms = body.arms;
  const bool isSnake = body.build == Build::Snake;
  for (std::size_t joint = parents[out.skull]; joint != NoJoint && joint != figure.mover;
       joint = parents[joint]) {
    const bool holdsArms =
        std::ranges::any_of(body.arms, [&](std::size_t arm) { return parents[arm] == joint; });
    if (holdsArms || isSnake) {
      out.chest = joint;
    }
  }
  return out;
}

// Arms that hang lower than the feet are read as the legs, and a leg as the head. Then what hangs
// from the chest tells which is which.
std::optional<UpperBody> hangingUpperBody(const Figure& figure, const Motion& stand) {
  const Body& body = figure.body;
  const auto height = [&](std::size_t joint) { return stand.places(joint).front().y; };
  const double hips = height(figure.mover);
  if (height(body.head) > hips ||
      std::ranges::any_of(body.arms, [&](std::size_t arm) { return height(arm) > hips; })) {
    return std::nullopt;
  }
  const auto chest = std::ranges::find_if(body.joints, [&](std::size_t joint) {
    return joint != figure.mover && body.at[joint].children.size() > 2 &&
           !std::ranges::contains(body.at[joint].below, body.head);
  });
  if (chest == body.joints.end()) {
    return std::nullopt;
  }
  UpperBody out;
  for (const std::size_t branch : body.at[*chest].children) {
    if (std::ranges::contains(body.wings, branch)) {
      continue;
    }
    if (std::abs(wayOf(figure, stand, branch).x) > 0.1 * figure.height) {
      out.arms.push_back(branch);
    } else {
      out.skull = body.at[branch].children.empty() ? branch : body.at[branch].children.front();
    }
  }
  out.chest = *chest;
  out.hipsStay = true;
  return out;
}

// When each moment of the gesture comes.
class Beats {
public:
  Beats(const Take& take, double strike, double hold) {
    const auto last = static_cast<double>(take.ticks - 1);
    strike_ = std::clamp(strike, 4.0, last * 0.6);
    const double left = last - strike_;
    const double rest = std::min(strike_ + std::max(hold, 0.3 * left), last - 3.0);
    times_ = {0.0,     strike_ * 0.55, strike_ - 1.3,
              strike_, rest,           std::min(rest + std::max(9.0, 0.35 * left), last - 0.5),
              last};
    for (std::size_t frame = 0; frame < take.frames(); ++frame) {
      frames_.push_back(tickOf(frame));
    }
  }

  [[nodiscard]] std::vector<Vec3> lineOf(const Swing& swing) const;
  [[nodiscard]] std::vector<Vec3> spinLine() const;
  [[nodiscard]] Line hopLine(double hop, double height) const;

private:
  double strike_ = 0.0;
  std::array<double, 7> times_{};
  Line frames_;
};

// From the guard to the windup, the strike and back.
std::vector<Vec3> Beats::lineOf(const Swing& swing) const {
  const std::array<Vec3, 7> keys{Vec3{0.0},    swing.windup,        swing.windup * 1.06,
                                 swing.strike, swing.strike * 0.85, swing.strike * 0.04,
                                 Vec3{0.0}};
  Track track{3, {}};
  for (const Vec3 key : keys) {
    track.add(std::array{key.x, key.y, key.z});
  }
  const Track curve = curveThrough({times_.begin(), times_.end()}, track, frames_, Huge);
  std::vector<Vec3> out;
  for (std::size_t frame = 0; frame < frames_.size(); ++frame) {
    const auto at = curve.point(frame);
    out.emplace_back(at[0], at[1], at[2]);
  }
  return out;
}

// Round once, or more in a long clip.
std::vector<Vec3> Beats::spinLine() const {
  const double from = strike_ * 0.4;
  const double turns = std::max(1.0, std::round(times_.back() / 30.0));
  const double to = std::min(strike_ * (0.6 + turns), times_.back() - 1.0);
  std::vector<Vec3> line;
  for (const double tick : frames_) {
    line.emplace_back(0.0, -2.0 * turns * std::numbers::pi * ease((tick - from) / (to - from)),
                      0.0);
  }
  return line;
}

// Off the ground from the windup to the strike.
Line Beats::hopLine(double hop, double height) const {
  Line out;
  const double from = strike_ * 0.45;
  for (const double tick : frames_) {
    const double u = std::clamp((tick - from) / (strike_ - from), 0.0, 1.0);
    out.push_back(4.0 * u * (1.0 - u) * hop * height);
  }
  return out;
}

class Gesturing {
public:
  Gesturing(ClipLibrary& library, Take& take, const GestureChoice& choice)
      : figure_(library.figure()), take_(take), moves_(movesOf(choice.gesture)),
        guard_(
            poseAt(library.clip(library.has(clips::Guard) ? clips::Guard : clips::Idle).motion, 0)),
        stand_(worldOf(figure_.rig, guard_)),
        upper_(hangingUpperBody(figure_, stand_).value_or(readUpperBody(figure_))),
        beats_(take, static_cast<double>(choice.strike), moves_.hold) {}

  void run();

private:
  void standInGuard();
  void turn(std::size_t joint, const Swing& degrees);
  void turnWorld(std::size_t joint, const std::vector<Vec3>& line);
  void point(std::size_t arm);
  void place(const Line& hop);
  void keepFeet(const Line& hop);

  const Figure& figure_;
  Take& take_;
  Moves moves_;
  Motion guard_;
  Motion stand_; // the guard in world space
  UpperBody upper_;
  Beats beats_;
};

void Gesturing::standInGuard() {
  for (std::size_t joint = 0; joint < take_.motion.joints; ++joint) {
    if (joint == figure_.rig.root) {
      continue;
    }
    std::ranges::fill(take_.motion.turns(joint), guard_.turns(joint).front());
    std::ranges::fill(take_.motion.places(joint), guard_.places(joint).front());
  }
  for (const std::size_t joint : figure_.body.joints) {
    take_.turned[joint] = true;
  }
}

void Gesturing::turnWorld(std::size_t joint, const std::vector<Vec3>& line) {
  const Quat parent = glm::conjugate(figure_.rig.parentTurn(stand_, joint, 0));
  const auto turns = take_.motion.turns(joint);
  for (std::size_t frame = 0; frame < turns.size(); ++frame) {
    turns[frame] = turnBy(parent * line[frame]) * turns[frame];
  }
}

void Gesturing::turn(std::size_t joint, const Swing& degrees) {
  turnWorld(joint, beats_.lineOf({glm::radians(degrees.windup), glm::radians(degrees.strike)}));
}

void Gesturing::point(std::size_t arm) {
  const double side = sideOf(figure_, arm);
  const auto isInside = [&](std::size_t joint) {
    return std::abs(stand_.places(joint).front().x) < 0.04 * figure_.height &&
           figure_.body.at[joint].children.size() == 1;
  };
  while (isInside(arm)) {
    arm = figure_.body.at[arm].children.front();
  }
  const Swing& aim = side > 0.0 ? moves_.arm : moves_.otherArm;
  const Vec3 way = wayOf(figure_, stand_, arm);
  if (glm::length(way) < 0.01 * figure_.height) {
    return;
  }
  const auto turnTo = [&](Vec3 goal) {
    return turnVector(turnBetween(way, Vec3{goal.x * side, goal.y, goal.z}));
  };
  turnWorld(arm, beats_.lineOf({turnTo(aim.windup), turnTo(aim.strike)}));
  for (const std::size_t fore : figure_.body.at[arm].children) {
    const Vec3 bent = wayOf(figure_, stand_, fore);
    const Vec3 upper = stand_.places(fore).front() - stand_.places(arm).front();
    if (std::min(glm::length(bent), glm::length(upper)) < 0.01 * figure_.height) {
      continue;
    }
    const Vec3 straight = turnVector(turnBetween(bent, upper));
    turnWorld(fore, beats_.lineOf({straight * 0.2, straight * 0.7}));
  }
}

void Gesturing::place(const Line& hop) {
  const double height = upper_.hipsStay ? 0.0 : figure_.height;
  const std::vector<Vec3> line =
      beats_.lineOf({moves_.place.windup * height, moves_.place.strike * height});
  const Quat parent = glm::conjugate(figure_.rig.parentTurn(stand_, figure_.mover, 0));
  const auto places = take_.motion.places(figure_.mover);
  for (std::size_t frame = 0; frame < places.size(); ++frame) {
    places[frame] += parent * (line[frame] + Vec3{0.0, hop[frame], 0.0});
  }
  take_.moved[figure_.mover] = true;
}

// The feet stay where they stood, go up with a hop, or follow the body.
void Gesturing::keepFeet(const Line& hop) {
  const std::size_t root = figure_.rig.root;
  Motion still = take_.motion;
  for (std::size_t joint = 0; joint < still.joints; ++joint) {
    if (joint != root) {
      std::ranges::fill(still.turns(joint), guard_.turns(joint).front());
      std::ranges::fill(still.places(joint), guard_.places(joint).front());
    }
  }
  still = worldOf(figure_.rig, still);
  const Motion free = worldOf(figure_.rig, take_.motion);
  const double middle = stand_.places(figure_.mover).front().z;
  for (const Limb& limb : figure_.limbs) {
    const bool follows =
        moves_.spins || (moves_.rears && figure_.limbs.size() > 2 &&
                         stand_.places(limb.hip).front().z > middle + 0.05 * figure_.height);
    for (const std::size_t joint : figure_.body.at[limb.hip].below) {
      if (follows) {
        std::ranges::copy(free.turns(joint), still.turns(joint).begin());
        std::ranges::copy(free.places(joint), still.places(joint).begin());
        continue;
      }
      const auto places = still.places(joint);
      for (std::size_t frame = 0; frame < places.size(); ++frame) {
        places[frame].y += hop[frame];
      }
    }
  }
  take_.feet = std::move(still);
}

void Gesturing::run() {
  const Body& body = figure_.body;
  standInGuard();
  const double share = upper_.chest == NoJoint ? 1.0 : upper_.hipsStay ? 0.0 : 0.5;
  const double rears = moves_.rears && figure_.limbs.size() > 2 ? 1.5 : 1.0;
  turn(figure_.mover, {moves_.body.windup * (share * rears), moves_.body.strike * share});
  if (upper_.chest != NoJoint) {
    turn(upper_.chest, {moves_.body.windup * (1.0 - share), moves_.body.strike * (1.0 - share)});
  }
  if (moves_.spins) {
    turnWorld(figure_.mover, beats_.spinLine());
  }
  if (upper_.skull != NoJoint && upper_.skull != figure_.mover && upper_.skull != upper_.chest) {
    turn(upper_.skull, moves_.head);
  }
  if (upper_.jaw != NoJoint && moves_.jaw > 0.0) {
    turn(upper_.jaw, {{0.0, 0.0, 0.0}, {moves_.jaw, 0.0, 0.0}});
  }
  for (const std::size_t arm : upper_.arms) {
    point(arm);
  }
  for (const std::size_t wing : body.wings) {
    const Vec3 up{0.0, 0.0, glm::radians(moves_.wing) * sideOf(figure_, wing)};
    turnWorld(wing, beats_.lineOf({up * -0.5, up}));
  }
  for (const std::size_t joint : body.joints) {
    if (!upper_.hipsStay && body.at[joint].part == Part::Jaw && joint != upper_.jaw &&
        moves_.jaw > 0.0) {
      turn(joint, {{0.0, 0.0, 0.0}, {moves_.jaw, 0.0, 0.0}});
    }
  }
  const Line hop = beats_.hopLine(moves_.hop, figure_.height);
  place(hop);
  keepFeet(hop);
}

} // namespace

void gesture(ClipLibrary& library, Take& take, const GestureChoice& choice) {
  constexpr std::size_t FewestTicks = 12;
  const bool stands = library.has(clips::Guard) || library.has(clips::Idle);
  if (stands && take.ticks >= FewestTicks) {
    Gesturing{library, take, choice}.run();
  }
}

} // namespace dwe::polish
