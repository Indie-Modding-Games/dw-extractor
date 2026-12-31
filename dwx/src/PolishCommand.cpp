#include "PolishCommand.hpp"

#include <AssetsPak.hpp>
#include <FileSystem.hpp>
#include <PolishPack.hpp>

#include <chrono>
#include <cstdio>
#include <print>

#include "dwx.hpp"

namespace dwe::dwx {

namespace {

core::Result<std::size_t> polishBase(const std::filesystem::path& content,
                                     const std::filesystem::path& archive,
                                     const assets::PakProgress& progress) {
  const std::filesystem::path base = content / "base.pak";
  if (std::filesystem::is_regular_file(base)) {
    return assets::PakFileSystem::open(base).and_then([&](const auto& pack) {
      return polish::polishManifest(*pack).and_then([&](const std::string& manifest) {
        return polish::writePolishPack(*pack, base, manifest, archive, progress);
      });
    });
  }
  const assets::DiskFileSystem disk;
  const std::filesystem::path folder =
      std::filesystem::is_directory(content / "base") ? content / "base" : content;
  return polish::polishManifest(disk, folder).and_then([&](const std::string& manifest) {
    return polish::writePolishPack(disk, folder, manifest, archive, progress);
  });
}

} // namespace

int polishCommand(const std::filesystem::path& content, const std::filesystem::path& archive,
                  bool progress) {
  int lastPercent = -1;
  const assets::PakProgress print = [&](std::size_t written, std::size_t total) {
    printProgress(lastPercent, written, total, "polish");
  };
  const auto start = std::chrono::steady_clock::now();
  const auto species = polishBase(content, archive, progress ? print : assets::PakProgress{});
  if (!species) {
    std::println(stderr, "dwx: {}", species.error().message);
    return ExitFailed;
  }
  const std::chrono::duration<double> seconds = std::chrono::steady_clock::now() - start;
  std::println("Polished: {} species in {:.1f} s, {} bytes in {}", *species, seconds.count(),
               std::filesystem::file_size(archive), archive.string());
  return ExitOk;
}

} // namespace dwe::dwx
