#include "pass/Body.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <ranges>
#include <tuple>
#include <utility>
#include <vector>

#include "pass/BodyShape.hpp"
#include "pass/ClipKinds.hpp"

namespace dwe::polish {

namespace {

void addExtremes(Body& body, std::size_t joint, const std::vector<Vec3>& corners) {
  std::vector<std::size_t> picked;
  for (glm::length_t axis = 0; axis < 3; ++axis) {
    const auto less = [axis](Vec3 a, Vec3 b) { return a[axis] < b[axis]; };
    const auto [low, high] =
        std::pair{std::ranges::min_element(corners, less), std::ranges::max_element(corners, less)};
    picked.push_back(static_cast<std::size_t>(low - corners.begin()));
    picked.push_back(static_cast<std::size_t>(high - corners.begin()));
  }
  std::ranges::sort(picked);
  const auto repeated = std::ranges::unique(picked);
  picked.erase(repeated.begin(), repeated.end());
  for (const std::size_t index : picked) {
    body.extremes.push_back({joint, corners[index]});
  }
}

void readCorners(Body& body, const assets::ModelData& model) {
  std::vector<std::vector<Vec3>> all(body.at.size());
  for (auto& [joint, corners] : cornersOf(model)) {
    if (all[joint].empty()) {
      body.carriers.push_back(joint);
    }
    all[joint].insert(all[joint].end(), corners.begin(), corners.end());
    std::ranges::sort(corners, {}, [](Vec3 v) { return std::tuple{v.x, v.y, v.z}; });
    const auto repeated = std::ranges::unique(corners);
    corners.erase(repeated.begin(), repeated.end());
    std::vector<Vec3>& own = body.at[joint].own;
    own.insert(own.end(), corners.begin(), corners.end());
  }
  for (const std::size_t joint : body.carriers) {
    addExtremes(body, joint, all[joint]);
  }
}

void readTree(Body& body, const Rig& rig) {
  std::vector<bool> carries(body.at.size(), false);
  for (const std::size_t carrier : body.carriers) {
    for (std::size_t joint = carrier; joint != NoJoint; joint = rig.parents[joint]) {
      carries[joint] = true;
    }
  }
  for (const std::size_t joint : rig.order) {
    if (!carries[joint]) {
      continue;
    }
    body.joints.push_back(joint);
    if (rig.parents[joint] != NoJoint) {
      body.at[rig.parents[joint]].children.push_back(joint);
    }
  }
  // From the tips to the top, each joint takes what its children gathered.
  for (const std::size_t joint : std::views::reverse(body.joints)) {
    BodyJoint& own = body.at[joint];
    own.below.push_back(joint);
    for (const std::size_t child : own.children) {
      const auto& more = body.at[child].below;
      own.below.insert(own.below.end(), more.begin(), more.end());
    }
  }
}

void measure(Body& body) {
  std::vector<Vec3> all;
  for (const std::size_t joint : body.carriers) {
    BodyJoint& own = body.at[joint];
    for (const Vec3 corner : own.own) {
      own.placed.emplace_back(own.stand * glm::dvec4{corner, 1.0});
    }
    all.insert(all.end(), own.placed.begin(), own.placed.end());
  }
  const Box box{all};
  body.height = std::max(box.span().y, 1e-6);
  body.width = std::max(box.span().x, 1e-6);
  body.depth = box.span().z;
  body.size = std::max({body.height, 0.5 * body.width, 0.5 * body.depth});
  body.floor = box.low.y;
  body.lift = body.floor / body.height;
  const Vec3 thinnest{0.02 * body.size};
  for (const std::size_t joint : body.joints) {
    BodyJoint& own = body.at[joint];
    for (const std::size_t other : own.below) {
      const auto& placed = body.at[other].placed;
      own.cloud.insert(own.cloud.end(), placed.begin(), placed.end());
    }
    if (!own.placed.empty()) {
      const Vec3 span = glm::max(Box{own.placed}.span(), thinnest);
      own.volume = span.x * span.y * span.z;
    }
  }
}

// The biggest piece in the middle, or the biggest of all.
std::size_t trunkOf(const Body& body) {
  const auto volume = [&](std::size_t joint) { return body.at[joint].volume; };
  const std::size_t biggest = *std::ranges::max_element(body.carriers, {}, volume);
  std::vector<std::size_t> central;
  for (const std::size_t joint : body.carriers) {
    const Box box{body.at[joint].placed};
    const double offset = std::abs(box.low.x + box.high.x);
    if (offset < 0.3 * std::max(box.span().x, 0.05 * body.size) &&
        volume(joint) > 0.1 * volume(biggest)) {
      central.push_back(joint);
    }
  }
  return central.empty() ? biggest : *std::ranges::max_element(central, {}, volume);
}

void findFeet(Body& body) {
  for (const std::size_t joint : body.joints) {
    double lowest = Huge;
    for (const std::size_t other : body.at[joint].below) {
      if (body.at[other].placed.empty()) {
        continue;
      }
      const double low = Box{body.at[other].placed}.low.y;
      if (low < lowest) {
        lowest = low;
        body.at[joint].foot = other;
      }
    }
  }
}

} // namespace

Box::Box(const std::vector<Vec3>& points) {
  for (const Vec3 point : points) {
    low = glm::min(low, point);
    high = glm::max(high, point);
  }
}

Vec3 meanOf(const std::vector<Vec3>& points) {
  Vec3 sum{0.0};
  for (const Vec3 point : points) {
    sum += point;
  }
  return sum * (1.0 / static_cast<double>(points.size()));
}

Body bodyOf(const assets::ModelData& model, const Rig& rig) {
  Body body;
  body.at.resize(rig.parents.size());
  std::uint32_t standing = rig.clips.begin()->first;
  for (const std::uint32_t clip : {clips::TiredIdle, clips::Guard, clips::Idle}) {
    standing = rig.has(clip) ? clip : standing;
  }
  const Motion resting = ticksOf(rig, *rig.clips.at(standing));
  const auto stand = matricesAt(rig, resting, 0);
  for (std::size_t joint = 0; joint < stand.size(); ++joint) {
    body.at[joint].stand = stand[joint];
  }
  readCorners(body, model);
  readTree(body, rig);
  measure(body);
  body.trunk = trunkOf(body);
  nameParts(body, rig, LowPoints{rig, body, resting});
  findFeet(body);
  return body;
}

} // namespace dwe::polish
