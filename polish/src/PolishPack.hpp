#pragma once

#include <AssetsPak.hpp>
#include <CoreError.hpp>
#include <DrawnClips.hpp>

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

namespace dwe::polish {

// The manifest of the pack of drawn clips that belongs to the base pack at `root`: it names the
// models it is made from (their bytes) and PolishVersion, so a pack with another one is stale.
core::Result<std::string> polishManifest(const assets::FileSystem& files,
                                         const std::filesystem::path& root);
core::Result<std::string> polishManifest(const assets::PakFileSystem& base);

// Whether the archive is there, opens, and has this manifest.
[[nodiscard]] bool isPolishCurrent(const std::filesystem::path& archive, std::string_view manifest);

// Polishes every species of the base pack at `root` and writes their drawn clips as an archive, on
// as many threads as the machine has. It writes beside the archive and takes its name at the end,
// so a run that is cut short leaves no archive. Returns how many species it holds.
core::Result<std::size_t> writePolishPack(const assets::FileSystem& files,
                                          const std::filesystem::path& root,
                                          const std::string& manifest,
                                          const std::filesystem::path& archive,
                                          const assets::PakProgress& progress = {});

// The drawn clips of a species, by the name of its folder in the base pack; an error for one that
// the pack lacks or that is damaged.
core::Result<std::vector<DrawnClip>> drawnClipsOf(const assets::PakFileSystem& pack,
                                                  std::string_view species);

} // namespace dwe::polish
