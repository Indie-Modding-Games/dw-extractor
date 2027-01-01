#include <PolishedClips.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "pass/DrawnKeys.hpp"
#include "pass/Figure.hpp"
#include "pass/PolishPass.hpp"

namespace dwe::polish {

std::vector<DrawnClip> polishedClips(const assets::ModelData& model, const ClipChoices& choices) {
  std::vector<DrawnClip> out;
  const auto figure = Figure::of(model);
  if (!figure) {
    return out;
  }
  ClipLibrary library{*figure};
  for (const std::uint32_t id : polishOrder(figure->rig)) {
    const auto own = std::ranges::find(choices.gestures, id, &GestureChoice::clip);
    const GestureChoice* gesture = own == choices.gestures.end() ? nullptr : &*own;
    if (gesture == nullptr && std::ranges::contains(choices.keep, id)) {
      continue;
    }
    if (const auto take = polishClip(library, id, gesture)) {
      const bool fine = std::ranges::contains(choices.fine, id);
      out.push_back({id, drawnKeys(*take, figure->height, fine)});
    }
  }
  std::ranges::sort(out, {}, &DrawnClip::id);
  return out;
}

} // namespace dwe::polish
