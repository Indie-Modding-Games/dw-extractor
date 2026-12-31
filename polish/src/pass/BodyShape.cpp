#include "pass/BodyShape.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "pass/ClipKinds.hpp"

namespace dwe::polish {

namespace {

using Matrix3 = glm::dmat3;

// The spread of the points round their middle.
Matrix3 spreadOf(const std::vector<Vec3>& points) {
  const Vec3 middle = meanOf(points);
  Matrix3 out{0.0};
  for (const Vec3 point : points) {
    out += glm::outerProduct(point - middle, point - middle);
  }
  // The first corner weighs four times: the parts of the reviewed bodies were told apart that way.
  const Vec3 first = points.front() - middle;
  out += glm::outerProduct(first, first) * 3.0;
  return out;
}

// One Jacobi step: clears the largest number out of the diagonal. False when there is none.
bool rotateOnce(Matrix3& m) {
  std::pair<glm::length_t, glm::length_t> worst{0, 1};
  for (const auto& [a, b] : {std::pair<glm::length_t, glm::length_t>{0, 2}, {1, 2}}) {
    if (std::abs(m[a][b]) > std::abs(m[worst.first][worst.second])) {
      worst = {a, b};
    }
  }
  const auto [p, q] = worst;
  if (std::abs(m[p][q]) < 1e-300) {
    return false;
  }
  const double slope = (m[q][q] - m[p][p]) / (2.0 * m[p][q]);
  const double tangent = (slope < 0.0 ? -1.0 : 1.0) / (std::abs(slope) + std::hypot(slope, 1.0));
  const double cosine = 1.0 / std::hypot(tangent, 1.0);
  Matrix3 turn{1.0};
  turn[p][p] = cosine;
  turn[q][q] = cosine;
  turn[q][p] = tangent * cosine;
  turn[p][q] = -tangent * cosine;
  m = glm::transpose(turn) * m * turn;
  return true;
}

} // namespace

bool isAside(const Body& body, std::size_t joint) {
  const auto& cloud = body.at[joint].cloud;
  if (cloud.empty()) {
    return false;
  }
  const Box box{cloud};
  return std::abs(meanOf(cloud).x) > 0.045 * body.size &&
         std::abs(box.low.x + box.high.x) > 0.25 * box.span().x;
}

bool isUnder(const Body& body, std::size_t top, std::size_t joint) {
  return std::ranges::contains(body.at[top].below, joint);
}

double flatness(const std::vector<Vec3>& points) {
  constexpr int MaxSteps = 60;
  Matrix3 spread = spreadOf(points);
  for (int step = 0; step < MaxSteps && rotateOnce(spread); ++step) {
  }
  std::array<double, 3> widths{spread[0][0], spread[1][1], spread[2][2]};
  std::ranges::sort(widths);
  const double count = std::max(std::sqrt(static_cast<double>(points.size())), 1.0);
  const auto width = [&](double value) { return std::sqrt(std::max(value, 0.0)) / count; };
  return width(widths[0]) / std::max(width(widths[1]), 1e-9);
}

std::vector<glm::dmat4> matricesAt(const Rig& rig, const Motion& motion, std::size_t tick) {
  std::vector<glm::dmat4> out(motion.joints);
  for (const std::size_t joint : rig.order) {
    glm::dmat4 own = glm::translate(glm::dmat4{1.0}, motion.places(joint)[tick]);
    own = glm::scale(own * glm::mat4_cast(motion.turns(joint)[tick]), rig.restScales[joint]);
    out[joint] = rig.parents[joint] == NoJoint ? own : out[rig.parents[joint]] * own;
  }
  return out;
}

LowPoints::LowPoints(const Rig& rig, const Body& body, const Motion& resting) : body_(body) {
  add(rig, resting);
  if (rig.has(clips::Walk)) {
    add(rig, ticksOf(rig, *rig.clips.at(clips::Walk)));
  }
}

void LowPoints::add(const Rig& rig, const Motion& motion) {
  ByJoint lows(motion.joints);
  for (std::size_t tick = 0; tick < motion.frames; tick += 2) {
    const auto matrices = matricesAt(rig, motion, tick);
    for (const std::size_t joint : body_.carriers) {
      double low = Huge;
      for (const Vec3 corner : body_.at[joint].own) {
        low = std::min(low, (matrices[joint] * glm::dvec4{corner, 1.0}).y);
      }
      lows[joint].push_back(low);
    }
  }
  clips_.push_back(std::move(lows));
}

double LowPoints::of(std::size_t joint) const {
  constexpr double MostOfTheTime = 35.0;
  double best = Huge;
  for (const ByJoint& lows : clips_) {
    Line line;
    for (const std::size_t other : body_.at[joint].below) {
      line.resize(std::max(line.size(), lows[other].size()), Huge);
      std::ranges::transform(lows[other], line, line.begin(),
                             [](double a, double b) { return std::min(a, b); });
    }
    best = std::min(best, line.empty() ? Huge : percentile(line, MostOfTheTime));
  }
  return best - body_.floor;
}

} // namespace dwe::polish
