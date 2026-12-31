#include "pass/FigureParts.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <numbers>
#include <optional>
#include <vector>

namespace dwe::polish {

namespace {

struct Spring {
  double turnsPerSecond = 0.0;
  double damping = 0.0;
  double share = 0.0;
  double limit = 0.0; // degrees
};

std::optional<Spring> springOf(Build build, Part part) {
  switch (part) {
  case Part::Tail:
    return Spring{2.0, 0.42, 0.55, 20.0};
  case Part::Ear:
    return Spring{3.2, 0.4, 0.55, 12.0};
  case Part::Crest:
    return Spring{3.4, 0.45, 0.45, 8.0};
  case Part::Wing:
    return Spring{2.6, 0.5, 0.4, 10.0};
  case Part::Arm:
    if (build == Build::Snake) {
      return Spring{2.4, 0.5, 0.35, 10.0};
    }
    if (build == Build::Flyer) {
      return Spring{2.2, 0.5, 0.35, 8.0};
    }
    return std::nullopt;
  default:
    return std::nullopt;
  }
}

// How deep in its limb a joint has to be to hang from a spring.
std::size_t firstLoose(Part part) {
  return part == Part::Wing ? 1 : part == Part::Arm ? 2 : 0;
}

// The joints of a limb from its start, down the branch that carries the most.
std::vector<std::size_t> chainOf(const Body& body, std::size_t start) {
  constexpr std::size_t Bones = 3;
  std::vector<std::size_t> out{start};
  while (out.size() < Bones && !body.at[out.back()].children.empty()) {
    out.push_back(*std::ranges::max_element(
        body.at[out.back()].children, {}, [&](std::size_t c) { return body.at[c].below.size(); }));
  }
  return out.size() == Bones ? out : std::vector<std::size_t>{};
}

std::optional<Limb> limbOf(const Figure& figure, std::size_t start) {
  const Body& body = figure.body;
  const std::size_t foot = body.at[start].foot;
  const BodyJoint& own = body.at[foot];
  const double floor = Box{own.placed}.low.y;
  const auto chain = chainOf(body, start);
  if (floor - body.floor > 0.06 * figure.height || chain.empty() ||
      !std::ranges::contains(body.at[chain[2]].below, foot)) {
    return std::nullopt;
  }
  Limb out{
      .hip = chain[0], .knee = chain[1], .end = chain[2], .foot = foot, .anchor = {}, .sole = {}};
  const Vec3 scale = figure.rig.scales[foot];
  double count = 0.0;
  for (std::size_t i = 0; i < own.own.size(); ++i) {
    if (own.placed[i].y <= floor + 0.03 * figure.height) {
      out.anchor += own.own[i];
      ++count;
    }
    out.sole.push_back(own.own[i] * scale);
  }
  out.anchor = out.anchor * (1.0 / count) * scale;
  return out;
}

} // namespace

std::vector<Loose> looseParts(const Figure& figure) {
  const Body& body = figure.body;
  std::vector<std::size_t> joints;
  std::map<Part, double> count;
  for (const std::size_t joint : body.joints) {
    const Part part = body.at[joint].part;
    const bool fixed = joint == figure.rig.root || joint == figure.mover || joint == body.trunk ||
                       joint == body.head || body.at[joint].own.empty();
    if (!fixed && springOf(body.build, part) && figure.depth[joint] >= firstLoose(part)) {
      joints.push_back(joint);
      ++count[part];
    }
  }
  // Small bodies swing faster, and a long chain shares its swing out.
  const double pace = std::clamp(std::sqrt(300.0 / std::max(body.size, 1.0)), 0.6, 1.5);
  std::vector<Loose> out;
  for (const std::size_t joint : joints) {
    const Part part = body.at[joint].part;
    const Spring spring = springOf(body.build, part).value_or(Spring{});
    out.push_back({
        .joint = joint,
        .middle = meanOf(body.at[joint].own) * figure.rig.scales[joint],
        .pace = 2.0 * std::numbers::pi * spring.turnsPerSecond * pace,
        .damping = spring.damping,
        .share = spring.share / std::max(count[part] / 2.0, 1.0),
        .limit = glm::radians(spring.limit / std::max(count[part] / 3.0, 1.0)),
    });
  }
  return out;
}

std::vector<Limb> standingLimbs(const Figure& figure) {
  auto starts = figure.body.legs;
  if (figure.manyLimbs) {
    starts.insert(starts.end(), figure.body.arms.begin(), figure.body.arms.end());
  }
  std::vector<Limb> out;
  for (const std::size_t start : starts) {
    if (auto limb = limbOf(figure, start)) {
      out.push_back(std::move(*limb));
    }
  }
  return out;
}

} // namespace dwe::polish
