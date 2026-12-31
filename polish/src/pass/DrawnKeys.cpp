#include "pass/DrawnKeys.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace dwe::polish {

namespace {

// What drawing between two keys may miss.
struct Tolerance {
  double degrees = 0.25;
  double length = 0.0012; // of the height
};
constexpr Tolerance Fine{.degrees = 0.12, .length = 0.0006};
// A track that changes less than this stands still.
constexpr float Still = 1e-5F;

// The keys of a track, one per frame, as they are drawn between two of them.
class DenseTrack {
public:
  DenseTrack(std::span<const float> values, std::size_t numbers)
      : values_(values), numbers_(numbers) {}

  [[nodiscard]] std::size_t count() const { return values_.size() / numbers_; }
  [[nodiscard]] double at(std::size_t key, std::size_t number) const {
    return static_cast<double>(values_[key * numbers_ + number]);
  }
  // Whether every key between two is drawn close enough without it.
  [[nodiscard]] bool fits(std::size_t from, std::size_t to, double error) const;
  [[nodiscard]] bool isStill() const;

private:
  std::span<const float> values_;
  std::size_t numbers_;
};

bool DenseTrack::isStill() const {
  for (std::size_t number = 0; number < numbers_; ++number) {
    float low = values_[number];
    float high = low;
    for (std::size_t i = number; i < values_.size(); i += numbers_) {
      low = std::min(low, values_[i]);
      high = std::max(high, values_[i]);
    }
    if (high - low >= Still) {
      return false;
    }
  }
  return true;
}

bool DenseTrack::fits(std::size_t from, std::size_t to, double error) const {
  constexpr std::size_t TurnNumbers = 4;
  double cosine = numbers_ == TurnNumbers ? 0.0 : 1.0;
  for (std::size_t i = 0; numbers_ == TurnNumbers && i < numbers_; ++i) {
    cosine += at(from, i) * at(to, i);
  }
  // Turns go round at an even speed, places in a straight line.
  const double angle = std::acos(std::clamp(cosine, -1.0, 1.0));
  const double sine = angle > 1e-3 ? std::sin(angle) : 0.0;
  for (std::size_t key = from + 1; key < to; ++key) {
    const double share = static_cast<double>(key - from) / static_cast<double>(to - from);
    const double a = sine > 0.0 ? std::sin((1.0 - share) * angle) / sine : 1.0 - share;
    const double b = sine > 0.0 ? std::sin(share * angle) / sine : share;
    double miss = 0.0;
    for (std::size_t i = 0; i < numbers_; ++i) {
      const double off = at(from, i) * a + at(to, i) * b - at(key, i);
      miss += off * off;
    }
    if (miss > error * error) {
      return false;
    }
  }
  return true;
}

std::vector<std::size_t> neededKeys(const DenseTrack& track, double error) {
  const std::size_t last = track.count() - 1;
  if (track.isStill()) {
    return {0, last};
  }
  std::vector<std::size_t> out{0};
  while (out.back() < last) {
    std::size_t next = out.back() + 1;
    while (next < last && track.fits(out.back(), next + 1, error)) {
      ++next;
    }
    out.push_back(next);
  }
  return out;
}

void addTrack(std::vector<DrawnTrack>& out, std::size_t joint, assets::ChannelPath path,
              const std::vector<float>& values, double error) {
  const std::size_t numbers = numbersOf(path);
  DrawnTrack track{
      .node = static_cast<std::uint32_t>(joint), .path = path, .frames = {}, .values = {}};
  for (const std::size_t key : neededKeys(DenseTrack{values, numbers}, error)) {
    const auto from = std::span{values}.subspan(key * numbers, numbers);
    track.frames.push_back(static_cast<std::uint16_t>(key));
    track.values.insert(track.values.end(), from.begin(), from.end());
  }
  out.push_back(std::move(track));
}

std::vector<float> numbersIn(std::span<const Quat> turns) {
  std::vector<float> out;
  Quat last = turns.front();
  for (const Quat turn : turns) {
    last = near(turn, last);
    for (const double number : {last.x, last.y, last.z, last.w}) {
      out.push_back(static_cast<float>(number));
    }
  }
  return out;
}

std::vector<float> numbersIn(std::span<const Vec3> places) {
  std::vector<float> out;
  for (const Vec3 place : places) {
    for (const double number : {place.x, place.y, place.z}) {
      out.push_back(static_cast<float>(number));
    }
  }
  return out;
}

} // namespace

std::vector<DrawnTrack> drawnKeys(const Take& take, double height, bool fine) {
  const Tolerance most = fine ? Fine : Tolerance{};
  std::vector<DrawnTrack> out;
  for (std::size_t joint = 0; joint < take.motion.joints; ++joint) {
    if (take.turned[joint]) {
      addTrack(out, joint, assets::ChannelPath::Rotation, numbersIn(take.motion.turns(joint)),
               std::sin(glm::radians(most.degrees) / 2.0));
    }
    if (take.moved[joint]) {
      addTrack(out, joint, assets::ChannelPath::Translation, numbersIn(take.motion.places(joint)),
               most.length * height);
    }
  }
  return out;
}

} // namespace dwe::polish
