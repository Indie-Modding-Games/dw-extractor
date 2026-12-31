#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "pass/BodyShape.hpp"

namespace dwe::polish {

namespace {

// Lengths are shares of the body's height or size.
class PartNamer {
public:
  PartNamer(Body& body, const Rig& rig, const LowPoints& lows)
      : body_(body), rig_(rig), lows_(lows), middle_(meanOf(body.at[body.trunk].placed)) {}

  void run() {
    findBranches();
    findMiddle();
    findHead();
    nameLimbs();
    dropReachingArms();
    dropLoneLegs();
    body_.build = build();
  }

private:
  using Joints = std::vector<std::size_t>;

  void findBranches();
  void findMiddle();
  void findHead();
  void nameLimbs();
  void dropReachingArms();
  void dropLoneLegs();
  [[nodiscard]] Build build() const;
  [[nodiscard]] bool isLeg(std::size_t branch) const;
  [[nodiscard]] bool isWing(std::size_t branch) const;
  void name(std::size_t branch, Part part, Joints& list);
  void makeArms(const Joints& legs);

  Body& body_;
  const Rig& rig_;
  const LowPoints& lows_;
  Vec3 middle_; // of the trunk
  Joints branches_;
  Joints spine_; // what hangs from no branch
  std::size_t tail_ = 0;
};

// The first joints from the top that hang on one side, in the order of the tree.
void PartNamer::findBranches() {
  Joints inside;
  for (const std::size_t joint : body_.at[body_.joints.front()].below) {
    const std::size_t parent = rig_.parents[joint];
    body_.at[joint].part = Part::Trunk;
    if (joint == body_.joints.front()) {
      inside.push_back(joint);
    } else if (std::ranges::contains(inside, parent)) {
      (isAside(body_, joint) ? branches_ : inside).push_back(joint);
    }
  }
}

void PartNamer::findMiddle() {
  for (const std::size_t joint : body_.joints) {
    const bool inBranch = std::ranges::any_of(
        branches_, [&](std::size_t branch) { return isUnder(body_, branch, joint); });
    if (!body_.at[joint].own.empty() && !inBranch) {
      spine_.push_back(joint);
    }
  }
  for (const std::size_t joint : spine_) {
    if (joint == body_.trunk || isUnder(body_, joint, body_.trunk)) {
      continue;
    }
    const Vec3 way = meanOf(body_.at[joint].cloud) - middle_;
    if (way.z < -0.12 * body_.size && way.z < -0.6 * std::abs(way.y)) {
      body_.at[joint].part = Part::Tail;
      ++tail_;
    }
  }
}

void PartNamer::findHead() {
  body_.head = body_.trunk;
  double best = -Huge;
  for (const std::size_t joint : spine_) {
    const bool holdsLegs = std::ranges::any_of(branches_, [&](std::size_t branch) {
      return isUnder(body_, joint, branch) && isLeg(branch);
    });
    if (body_.at[joint].part == Part::Tail || isUnder(body_, joint, body_.trunk) || holdsLegs) {
      continue;
    }
    const Vec3 way = meanOf(body_.at[joint].placed) - middle_;
    const double score = std::cbrt(body_.at[joint].volume) * 0.5 + way.y * 0.6 + way.z * 0.4;
    if (score > best) {
      best = score;
      body_.head = joint;
    }
  }
  if (body_.head == body_.trunk) {
    return;
  }
  const BodyJoint& head = body_.at[body_.head];
  const double height = meanOf(head.placed).y;
  for (const std::size_t joint : spine_) {
    BodyJoint& own = body_.at[joint];
    if (joint != body_.head && own.part == Part::Trunk && isUnder(body_, body_.head, joint)) {
      const Vec3 at = meanOf(own.placed);
      own.part = at.y < height && at.z > head.stand[3].z ? Part::Jaw : Part::Crest;
    }
  }
  body_.at[body_.head].part = Part::Head;
}

bool PartNamer::isLeg(std::size_t branch) const {
  const Box box{body_.at[branch].cloud};
  return lows_.of(branch) / body_.height < 0.06 && box.high.y - body_.floor < 0.8 * body_.height &&
         glm::length(box.span()) > 0.1 * body_.size && body_.lift < 0.12;
}

bool PartNamer::isWing(std::size_t branch) const {
  constexpr std::size_t MostJoints = 6;
  const BodyJoint& own = body_.at[branch];
  const Box box{own.cloud};
  return glm::length(box.span()) > 0.45 * body_.size &&
         own.stand[3].z < middle_.z + 0.12 * body_.size && own.below.size() <= MostJoints &&
         box.low.y - body_.floor > 0.1 * body_.height && flatness(own.cloud) < 0.33;
}

void PartNamer::name(std::size_t branch, Part part, Joints& list) {
  list.push_back(branch);
  for (const std::size_t joint : body_.at[branch].below) {
    body_.at[joint].part = part;
  }
}

void PartNamer::nameLimbs() {
  for (const std::size_t branch : branches_) {
    if (isLeg(branch)) {
      name(branch, Part::Leg, body_.legs);
    } else if (body_.head != body_.trunk && isUnder(body_, body_.head, branch)) {
      name(branch, Part::Ear, body_.ears);
    } else if (isWing(branch)) {
      name(branch, Part::Wing, body_.wings);
    } else {
      name(branch, Part::Arm, body_.arms);
    }
  }
}

void PartNamer::makeArms(const Joints& legs) {
  for (const std::size_t leg : legs) {
    std::erase(body_.legs, leg);
    name(leg, Part::Arm, body_.arms);
  }
}

// Long arms that reach the ground hang from higher up than the other pair, at the same depth.
void PartNamer::dropReachingArms() {
  if (body_.legs.size() <= 2) {
    return;
  }
  const auto high = [&](std::size_t leg) {
    return (body_.at[leg].stand[3].y - body_.floor) / body_.height;
  };
  const auto forward = [&](std::size_t leg) { return meanOf(body_.at[leg].cloud).z; };
  const double lowest = high(*std::ranges::min_element(body_.legs, {}, high));
  double sum = 0.0;
  double count = 0.0;
  for (const std::size_t leg : body_.legs) {
    if (high(leg) < lowest + 0.08) {
      sum += forward(leg);
      ++count;
    }
  }
  const double near = 0.22 * std::max(body_.depth, 0.6 * body_.height);
  Joints arms;
  for (const std::size_t leg : body_.legs) {
    if (high(leg) > lowest + 0.15 && std::abs(forward(leg) - sum / count) < near) {
      arms.push_back(leg);
    }
  }
  if (body_.legs.size() - arms.size() >= 2) {
    makeArms(arms);
  }
}

// A leg has another one across.
void PartNamer::dropLoneLegs() {
  Joints alone;
  for (const std::size_t leg : body_.legs) {
    const Vec3 across = meanOf(body_.at[leg].cloud) * Vec3{-1.0, 1.0, 1.0};
    double nearest = Huge;
    for (const std::size_t other : body_.legs) {
      if (other != leg) {
        nearest = std::min(nearest, glm::length(across - meanOf(body_.at[other].cloud)));
      }
    }
    if (nearest > 0.3 * body_.size) {
      alone.push_back(leg);
    }
  }
  makeArms(alone);
}

Build PartNamer::build() const {
  const std::size_t legs = body_.legs.size();
  const bool isLong = spine_.size() >= 6 && body_.depth > 0.6 * body_.height;
  if (legs >= 2) {
    return legs < 4 ? Build::Biped : legs < 6 ? Build::Quadruped : Build::ManyLegs;
  }
  if (isLong && tail_ >= 4) {
    return Build::Snake;
  }
  if (body_.lift > 0.06) {
    return Build::Flyer;
  }
  return isLong ? Build::Snake : Build::Legless;
}

} // namespace

void nameParts(Body& body, const Rig& rig, const LowPoints& lows) {
  PartNamer{body, rig, lows}.run();
}

} // namespace dwe::polish
