#pragma once

#include <filesystem>

namespace dwe::dwx {

// dwx polish <content folder> -o <file.pak>: writes the drawn clips of the base pack of a content
// folder (base/ or base.pak), or of the pack itself, and says how many species and how long.
int polishCommand(const std::filesystem::path& content, const std::filesystem::path& archive,
                  bool progress);

} // namespace dwe::dwx
