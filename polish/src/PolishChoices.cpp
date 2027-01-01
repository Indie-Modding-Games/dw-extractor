#include <PolishedClips.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iterator>

namespace dwe::polish {

namespace {

struct Choice {
  std::uint16_t species = 0;
  std::initializer_list<std::uint8_t> keep;
  std::initializer_list<std::uint8_t> fine = {};
};

// The clips the pass makes worse, by its own score and by eye, in order of species.
constexpr Choice Choices[] = {
    {1, {37, 43, 44}},
    {2, {37}},
    {3, {2, 4, 35, 37}},
    {5, {2, 16, 19, 35, 46, 49}},
    {6, {9}},
    {7, {2, 3, 4, 7, 9, 10, 12, 19, 25, 27, 28, 35, 36, 40, 41, 52, 53, 54, 55}},
    {8, {3, 4, 11, 28, 36, 37}},
    {9, {36}},
    {10, {2,  4,  5,  8,  11, 12, 21, 27, 35, 36, 37, 40, 41,
          42, 43, 44, 46, 47, 48, 50, 52, 53, 54, 55, 57}},
    {12, {2, 4, 7, 35, 36, 37}},
    {13, {4, 10, 36, 50}},
    {15, {43, 44}},
    {16, {9}},
    {17, {4, 27, 36, 37, 46}},
    {18, {37}},
    {19, {37, 50}},
    {21, {11, 29, 31, 37}},
    {22, {49}},
    {23, {2, 7, 35}},
    {24, {2, 8, 35, 37, 47, 55}},
    {25, {3, 19, 43, 44}},
    {26, {2, 3, 11, 27, 35, 37, 42, 49, 55, 57, 58}},
    {27, {4, 32}},
    {28, {19, 37, 42, 55}},
    {29, {37}},
    {30, {37}},
    {31, {22, 23}},
    {32, {3}},
    {33, {33, 37, 40, 41, 43, 44, 47}},
    {34, {4, 12, 36, 52}},
    {35, {21, 23, 37, 43, 44}},
    {36, {9, 21, 37, 43, 44}},
    {37, {37, 43, 44, 46}},
    {38, {37, 42, 50}, {5}},
    {39, {12}},
    {40, {11, 42, 52}},
    {41, {7, 13, 37, 50}},
    {43, {7, 12, 37}},
    {44, {13, 37}},
    {45, {4, 36}},
    {46, {2, 35}},
    {47, {9, 10, 13, 37, 43, 44, 50, 53}},
    {48, {43, 44}},
    {49, {2, 4, 5, 23, 35, 36, 37, 40, 41, 46, 52, 55}},
    {50, {3, 4, 36, 47}},
    {51, {37, 42}},
    {52, {2, 4, 36, 37}},
    {53, {9, 37, 43, 44}},
    {54, {4, 12, 27, 36, 37, 49}},
    {56, {4, 36, 37, 42}},
    {57, {8, 22, 27, 37}},
    {58, {2, 3, 4, 8, 35, 36, 43, 44, 52}},
    {59, {9, 23, 37}},
    {60, {37}},
    {61, {2, 4, 5, 12, 21, 27, 35, 36, 37, 40, 41, 42, 43, 44, 46, 47, 50, 51, 53, 55, 57}},
    {63, {43, 44}},
    {64, {4, 12, 27, 36, 37, 49}},
    {66, {2, 35}},
    {67, {37, 43, 44, 47, 48, 49, 50}},
    {68, {37}},
    {69, {4, 19, 37, 40, 41, 42}},
    {71, {2, 4, 35, 37}},
    {72, {50}},
    {75, {33, 37, 40, 41, 43, 44, 47}},
    {76, {37}},
    {77, {19, 43, 44}},
    {78, {2, 4, 36, 37}},
    {79, {37, 42}},
    {80, {48}},
    {81, {2, 35}},
    {82, {4, 36, 37}},
    {84, {4, 36, 37}},
    {86, {2, 35}},
    {88, {37, 49, 52}},
    {89, {4, 36}},
    {90, {37}},
    {91, {37}},
    {92, {2, 35, 37}},
    {93, {37}},
    {94, {37}},
    {95, {4, 36}},
    {97, {48}},
    {98, {4, 36, 37}},
    {99, {19, 43, 44}},
    {101, {4, 19, 37, 40, 41, 42}},
    {102, {37, 43, 44, 46, 47, 48}},
    {104, {36}},
    {105, {46, 48}},
    {106, {37}},
    {107, {37, 43, 44}},
    {108, {2, 4, 35, 36}},
    {109, {30, 37}},
    {110, {37}},
    {111, {2, 35}},
    {112, {2, 4, 35, 36, 37, 40, 41, 42, 43, 44, 46, 48}},
    {113, {37}},
    {115, {37}},
    {119, {0}},
    {129, {2, 19, 35}},
    {131, {2, 4, 19, 28, 35, 36, 40, 41, 47, 48}},
    {132, {4, 11, 28, 36, 37}},
    {133, {36}},
    {134, {}, {30, 32}},
    {136, {2, 4, 35, 36, 37}},
    {137, {4, 36, 47}},
    {139, {4, 36, 37}},
    {141, {37}},
    {143, {29, 31, 37}},
    {144, {19, 47}},
    {145, {2}},
    {148, {2, 35, 37, 42, 50}},
    {149, {4, 32}},
    {151, {28}},
    {154, {4, 12, 28, 30, 36}},
    {158, {37, 42}},
    {159, {12}},
    {160, {11}},
    {161, {37}},
    {163, {4}},
    {164, {2, 35}},
    {167, {2, 4}},
    {168, {4, 36}},
    {172, {4, 12, 36, 37}},
    {174, {4, 36, 37, 42}},
    {175, {2, 4, 35, 36, 43, 44}},
    {178, {19}},
};

struct OwnGestures {
  std::uint16_t species = 0;
  std::initializer_list<GestureChoice> gestures;
};

// The attacks that were another attack of the species at another pace, in order of species.
constexpr OwnGestures Gestures[] = {
    {3, {{46, Gesture::Toss, 11}, {50, Gesture::Blow, 22}}},
    {4, {{47, Gesture::Rear, 10}}},
    {5, {{49, Gesture::Toss, 10}, {51, Gesture::Blow, 22}, {52, Gesture::Hop, 17}}},
    {6, {{52, Gesture::Push, 17}, {57, Gesture::Raise, 16}}},
    {7, {{51, Gesture::Roar, 10}}},
    {8, {{46, Gesture::Toss, 11}, {48, Gesture::Blow, 22}}},
    {10, {{53, Gesture::Toss, 13}}},
    {11, {{52, Gesture::Blow, 26}}},
    {12, {{51, Gesture::Hop, 20}, {52, Gesture::Raise, 19}}},
    {13, {{53, Gesture::Roar, 14}, {58, Gesture::Hop, 16}}},
    {14, {{54, Gesture::Lunge, 11}, {56, Gesture::Raise, 10}}},
    {23, {{55, Gesture::Raise, 10}}},
    {24, {{51, Gesture::Toss, 20}}},
    {25, {{49, Gesture::Sweep, 20}}},
    {27, {{53, Gesture::Roar, 14}}},
    {33, {{54, Gesture::Rear, 14}}},
    {35, {{51, Gesture::Toss, 20}}},
    {39, {{48, Gesture::Throw, 12}}},
    {40, {{52, Gesture::Raise, 19}, {54, Gesture::Push, 20}}},
    {42, {{54, Gesture::Push, 17}}},
    {46, {{52, Gesture::Raise, 10}}},
    {51, {{55, Gesture::Raise, 12}}},
    {54, {{51, Gesture::Raise, 19}, {53, Gesture::Push, 20}}},
    {56, {{52, Gesture::Spin, 14}, {54, Gesture::Rear, 17}}},
    {58, {{55, Gesture::Spin, 12}}},
    {60, {{59, Gesture::Raise, 12}}},
    {64, {{51, Gesture::Raise, 19}, {53, Gesture::Push, 20}}},
    {65, {{54, Gesture::Push, 17}}},
    {80, {{51, Gesture::Push, 27}}},
    {81, {{50, Gesture::Raise, 10}}},
    {83, {{47, Gesture::Rear, 10}}},
    {84, {{46, Gesture::Toss, 11}, {50, Gesture::Blow, 22}}},
    {98, {{46, Gesture::Toss, 11}, {50, Gesture::Blow, 22}}},
    {101, {{49, Gesture::Blow, 27}, {51, Gesture::Roar, 11}}},
    {103, {{49, Gesture::Push, 27}}},
    {104, {{51, Gesture::Push, 27}, {53, Gesture::Raise, 16}}},
    {128, {{47, Gesture::Rear, 10}}},
    {129, {{47, Gesture::Blow, 22}}},
    {130, {{49, Gesture::Push, 17}, {52, Gesture::Raise, 16}}},
};

// The row of a species, or an empty one.
template <typename Row, std::size_t Count>
Row rowOf(const Row (&rows)[Count], std::uint32_t species) {
  const auto* found = std::ranges::lower_bound(rows, species, {}, &Row::species);
  return found == std::end(rows) || found->species != species ? Row{} : *found;
}

} // namespace

ClipChoices choicesFor(std::uint32_t species) {
  const auto choice = rowOf(Choices, species);
  const auto own = rowOf(Gestures, species);
  return {.keep = {choice.keep.begin(), choice.keep.size()},
          .fine = {choice.fine.begin(), choice.fine.size()},
          .gestures = {own.gestures.begin(), own.gestures.size()}};
}

} // namespace dwe::polish
