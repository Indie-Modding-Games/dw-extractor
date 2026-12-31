#pragma once

#include <algorithm>
#include <cstdint>
#include <initializer_list>

// What the original's animation ids are, as far as the pass needs to know.
namespace dwe::polish::clips {

inline constexpr std::uint32_t Idle = 0;
inline constexpr std::uint32_t TiredIdle = 1;
inline constexpr std::uint32_t Walk = 2;
inline constexpr std::uint32_t Sleep = 9;
inline constexpr std::uint32_t Guard = 33;
inline constexpr std::uint32_t TiredGuard = 34;
inline constexpr std::uint32_t Block = 37;
inline constexpr std::uint32_t HitFront = 40;
inline constexpr std::uint32_t HitBack = 41;
inline constexpr std::uint32_t Fall = 43;
inline constexpr std::uint32_t GetUp = 44;

constexpr bool isAny(std::uint32_t clip, std::initializer_list<std::uint32_t> of) {
  return std::ranges::find(of, clip) != of.end();
}
constexpr bool walks(std::uint32_t clip) {
  return isAny(clip, {2, 3, 4, 35, 36});
}
constexpr bool lies(std::uint32_t clip) {
  return clip == Sleep || clip == Fall;
}
constexpr bool isHit(std::uint32_t clip) {
  return clip == HitFront || clip == HitBack;
}
constexpr bool idles(std::uint32_t clip) {
  return isAny(clip, {Idle, TiredIdle, Guard, TiredGuard});
}
constexpr bool attacks(std::uint32_t clip) {
  return clip >= 46 && clip <= 61;
}
// The clips of the partner's care, which start from standing still.
constexpr bool cares(std::uint32_t clip) {
  return isAny(clip, {5, 7, 8, 9, 10, 11, 12, 13, 15, 16, 17, 19, 22, 25});
}
// The clips of a fight that are no attack, which start from the guard.
constexpr bool fights(std::uint32_t clip) {
  return isAny(clip, {37, 40, 41, 42, 43});
}
// The clips after which the game goes back to standing.
constexpr bool goesBack(std::uint32_t clip) {
  return isAny(clip, {5, 7, 8, 10, 11, 12, 13, 22, 28, 37, 40, 41, 42, 44}) || attacks(clip);
}

} // namespace dwe::polish::clips
