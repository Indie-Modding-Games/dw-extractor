#include "pass/LimbReach.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

namespace dwe::polish {

namespace {

// The turn of the joints between two of a chain.
Quat linkOf(const Rig& rig, const Motion& motion, std::size_t from, std::size_t to,
            std::size_t frame) {
  Quat out = NoTurn;
  for (std::size_t joint = rig.parents[to]; joint != from; joint = rig.parents[joint]) {
    out = motion.turns(joint)[frame] * out;
  }
  return out;
}

// Axes on the same side one after another, and most of them as they were.
std::vector<Vec3> onOneSide(const std::vector<Vec3>& axes) {
  std::vector<Vec3> out;
  double side = 1.0;
  double sum = 0.0;
  for (const Vec3 axis : axes) {
    if (!out.empty() && glm::dot(axis, out.back() * side) < 0.0) {
      side = -side;
    }
    out.push_back(axis * side);
    sum += side;
  }
  for (Vec3& axis : out) {
    axis = sum < 0.0 ? -axis : axis;
  }
  return out;
}

} // namespace

LimbReach::LimbReach(const Figure& figure, const Limb& limb, const Motion& world,
                     std::span<const Quat> turned)
    : figure_(figure), limb_(limb), world_(world), turned_(turned) {
  findHinge();
}

// The hinge of a nearly straight leg comes from the closest bent moments, so it never flips.
void LimbReach::findHinge() {
  constexpr double Bent = 0.05;
  std::vector<std::size_t> frames;
  std::vector<Vec3> axes;
  for (std::size_t frame = 0; frame < world_.frames; ++frame) {
    const Vec3 hip = world_.places(limb_.hip)[frame];
    const Vec3 knee = world_.places(limb_.knee)[frame];
    const Vec3 end = world_.places(limb_.end)[frame];
    const Vec3 axis = glm::cross(hip - knee, end - knee);
    if (glm::length(axis) > Bent * glm::length(knee - hip) * glm::length(end - knee)) {
      frames.push_back(frame);
      axes.push_back(unit(axis));
    }
    const Vec3 side = figure_.rig.parentTurn(world_, limb_.hip, frame) * Vec3{1.0, 0.0, 0.0};
    const Vec3 down = unit(end - hip);
    hinge_.push_back(unit(side - down * glm::dot(side, down)));
  }
  if (frames.empty()) {
    return;
  }
  axes = onOneSide(axes);
  std::size_t last = 0;
  for (std::size_t frame = 0; frame < world_.frames; ++frame) {
    while (last + 1 < frames.size() && frames[last + 1] <= frame) {
      ++last;
    }
    Vec3 axis = axes[last];
    if (frame > frames[last] && last + 1 < frames.size()) {
      const double share = static_cast<double>(frame - frames[last]) /
                           static_cast<double>(frames[last + 1] - frames[last]);
      axis += (axes[last + 1] - axes[last]) * share;
    }
    hinge_[frame] = unit(axis);
  }
}

// The angle at the knee that leaves the end at a distance from the hip.
double LimbReach::opening(std::size_t frame, double distance) const {
  const Vec3 knee = world_.places(limb_.knee)[frame];
  const double upper = glm::length(knee - world_.places(limb_.hip)[frame]);
  const double lower = glm::length(world_.places(limb_.end)[frame] - knee);
  const double cosine =
      (upper * upper + lower * lower - distance * distance) / std::max(2.0 * upper * lower, 1e-9);
  return std::acos(std::clamp(cosine, -1.0, 1.0));
}

void LimbReach::reach(Motion& motion, std::span<const Vec3> goals) const {
  constexpr double AlmostStraight = 0.97;
  const Rig& rig = figure_.rig;
  for (std::size_t frame = 0; frame < goals.size(); ++frame) {
    const Vec3 hip = world_.places(limb_.hip)[frame];
    const Vec3 knee = world_.places(limb_.knee)[frame];
    const Vec3 end = world_.places(limb_.end)[frame];
    const double upper = glm::length(knee - hip);
    const double lower = glm::length(end - knee);
    const double before = glm::length(end - hip);
    const double shortest = std::abs(upper - lower) * 1.02 + 1e-6;
    const double longest = std::max({(upper + lower) * AlmostStraight, before, 1e-6});
    const double distance = std::min(std::max(glm::length(goals[frame] - hip), shortest), longest);
    const Quat fold = turnBy(hinge_[frame] * (opening(frame, distance) - opening(frame, before)));
    const Quat aim = turnBetween(knee + fold * (end - knee) - hip, goals[frame] - hip);
    const Quat hipTurn = aim * world_.turns(limb_.hip)[frame];
    const Quat kneeTurn = aim * fold * world_.turns(limb_.knee)[frame];
    const Quat toKnee = hipTurn * linkOf(rig, motion, limb_.hip, limb_.knee, frame);
    const Quat toEnd = kneeTurn * linkOf(rig, motion, limb_.knee, limb_.end, frame);
    motion.turns(limb_.hip)[frame] =
        glm::conjugate(rig.parentTurn(world_, limb_.hip, frame)) * hipTurn;
    motion.turns(limb_.knee)[frame] = glm::conjugate(toKnee) * kneeTurn;
    motion.turns(limb_.end)[frame] = glm::conjugate(toEnd) * turned_[frame];
  }
}

} // namespace dwe::polish
