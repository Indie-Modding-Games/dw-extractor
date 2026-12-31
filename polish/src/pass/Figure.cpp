#include "pass/Figure.hpp"

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <optional>
#include <span>
#include <vector>

#include "pass/FigureParts.hpp"

namespace dwe::polish {

namespace {

bool isPart(Part part, std::initializer_list<Part> of) {
  return std::ranges::find(of, part) != of.end();
}

// The joint right under the one that moves the entity, or the first one.
std::size_t moverOf(const Rig& rig, const Body& body) {
  if (rig.root == NoJoint) {
    return body.joints.front();
  }
  const auto found = std::ranges::find_if(
      body.joints, [&](std::size_t joint) { return rig.parents[joint] == rig.root; });
  return found == body.joints.end() ? NoJoint : *found;
}

std::vector<std::size_t> depthsOf(const Rig& rig, const Body& body) {
  std::vector<std::size_t> out(body.at.size(), 0);
  for (const auto* limbs : {&body.arms, &body.ears, &body.wings, &body.legs}) {
    for (const std::size_t limb : *limbs) {
      for (const std::size_t joint : body.at[limb].below) {
        out[joint] = joint == limb ? 0 : out[rig.parents[joint]] + 1;
      }
    }
  }
  return out;
}

// Tails, wings and the like bend away from the floor: the body does not rise for them.
void findHanging(Figure& figure) {
  const Body& body = figure.body;
  std::vector<bool> hangs(body.at.size(), false);
  for (const std::size_t joint : body.joints) {
    hangs[joint] = isPart(body.at[joint].part, {Part::Tail, Part::Ear, Part::Wing});
  }
  for (const Loose& loose : figure.loose) {
    hangs[loose.joint] = true;
  }
  for (const std::size_t joint : body.joints) {
    const std::size_t parent = figure.rig.parents[joint];
    if (hangs[joint] && parent != NoJoint && !hangs[parent]) {
      figure.hanging.push_back(joint);
    }
  }
  std::size_t firm = 0;
  for (const Corner& point : figure.points) {
    figure.every.push_back(true);
    figure.solid.push_back(
        !isPart(body.at[point.joint].part, {Part::Wing, Part::Ear, Part::Crest}));
    figure.firm.push_back(!hangs[point.joint]);
    firm += hangs[point.joint] ? 0 : 1;
  }
  constexpr std::size_t FewestFirm = 8;
  if (firm < FewestFirm) {
    figure.firm = figure.every;
    figure.hanging.clear();
  }
}

} // namespace

std::optional<Figure> Figure::of(const assets::ModelData& model) {
  constexpr std::size_t ManyLimbs = 6;
  Rig rig{model};
  if (!model.skin || rig.clips.empty() || cornersOf(model).empty()) {
    return std::nullopt;
  }
  Body body = bodyOf(model, rig);
  const std::size_t mover = moverOf(rig, body);
  if (mover == NoJoint) {
    return std::nullopt;
  }
  Figure out{.rig = std::move(rig), .body = std::move(body)};
  out.height = out.body.height;
  out.mover = mover;
  for (const Corner& corner : out.body.extremes) {
    out.points.push_back({corner.joint, corner.at * out.rig.scales[corner.joint]});
  }
  out.depth = depthsOf(out.rig, out.body);
  out.loose = looseParts(out);
  out.manyLimbs = out.body.arms.size() + out.body.legs.size() >= ManyLimbs;
  out.limbs = standingLimbs(out);
  findHanging(out);
  return out;
}

Vec3 cornerAt(const Motion& world, const Corner& corner, std::size_t frame) {
  return world.places(corner.joint)[frame] + world.turns(corner.joint)[frame] * corner.at;
}

std::vector<Vec3> shapeOf(const Figure& figure, const Motion& motion, std::size_t frame) {
  const Motion world = worldOf(figure.rig, poseAt(motion, frame));
  const std::size_t root = figure.rig.root;
  std::vector<Vec3> out;
  for (const Corner& point : figure.points) {
    out.push_back(cornerAt(world, point, 0));
  }
  Vec3 middle = meanOf(out);
  middle.y = root == NoJoint ? 0.0 : motion.places(root)[frame].y;
  for (Vec3& point : out) {
    point -= middle;
  }
  return out;
}

double gapOf(const Figure& figure, std::span<const Vec3> a, std::span<const Vec3> b) {
  double sum = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    sum += glm::length(a[i] - b[i]);
  }
  return sum / static_cast<double>(a.size()) / figure.height;
}

double reachOf(const Figure& figure, const Motion& motion, std::size_t frame) {
  constexpr double AlmostHighest = 97.0;
  const auto shape = shapeOf(figure, motion, frame);
  Line heights;
  for (std::size_t i = 0; i < shape.size(); ++i) {
    if (figure.solid[i]) {
      heights.push_back(shape[i].y);
    }
  }
  return percentile(heights, AlmostHighest);
}

Line bottomOf(const Figure& figure, const Motion& world, const PointSet& set) {
  Line out(world.frames, Huge);
  for (std::size_t i = 0; i < figure.points.size(); ++i) {
    if (!set[i]) {
      continue;
    }
    for (std::size_t frame = 0; frame < world.frames; ++frame) {
      out[frame] = std::min(out[frame], cornerAt(world, figure.points[i], frame).y);
    }
  }
  return out;
}

} // namespace dwe::polish
