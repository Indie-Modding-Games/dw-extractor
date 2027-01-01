#include <PolishPack.hpp>
#include <PolishedClips.hpp>
#include <TempFolder.hpp>

#include <doctest/doctest.h>

#include <format>
#include <fstream>
#include <string>
#include <vector>

#include "Puppet.hpp"

using namespace dwe::polish;
using dwe::assets::MemoryFileSystem;
using dwe::assets::PakFileSystem;
using dwe::test_support::TempFolder;

namespace {

const std::filesystem::path Root{"base"};

void addBase(MemoryFileSystem& files) {
  files.addFile(Root / "pack.yaml", "id: base\nversion: 1.0.0\nlayer: base\n");
  files.addFile(Root / "digimon/puppet/model.glb", dwe::polish::testing::puppetFile());
  files.addFile(Root / "digimon/puppet/species.yaml", "original:\n  index: 900\n");
  files.addFile(Root / "digimon/broken/model.glb", "not a model");
  files.addFile(Root / "model/prop/model.glb", "no species");
}

std::string readAll(const std::filesystem::path& file) {
  std::ifstream stream{file, std::ios::binary};
  return {std::istreambuf_iterator<char>{stream}, {}};
}

} // namespace

TEST_CASE("the pack holds the polished clips of every species of the base") {
  const TempFolder folder;
  MemoryFileSystem base;
  addBase(base);
  const auto archive = folder.path() / "cache" / "polish.pak";
  const auto manifest = polishManifest(base, Root);
  REQUIRE(manifest.has_value());
  CHECK_FALSE(isPolishCurrent(archive, *manifest));
  const auto species = writePolishPack(base, Root, *manifest, archive);
  REQUIRE(species.has_value());
  CHECK(*species == 2);
  CHECK(isPolishCurrent(archive, *manifest));
  CHECK_FALSE(std::filesystem::exists(folder.path() / "cache" / "polish.pak.partial"));

  const auto pack = PakFileSystem::open(archive);
  REQUIRE(pack.has_value());
  const auto drawn = drawnClipsOf(**pack, "puppet");
  REQUIRE(drawn.has_value());
  CHECK(*drawn == polishedClips(dwe::polish::testing::puppet(), {}));
  CHECK(drawnClipsOf(**pack, "broken")->empty());
  CHECK_FALSE(drawnClipsOf(**pack, "nobody").has_value());
}

TEST_CASE("the person the player moves keeps its own clips") {
  const TempFolder folder;
  MemoryFileSystem base;
  addBase(base);
  base.addFile(Root / "digimon/puppet/species.yaml", "original:\n  index: 0\n");
  const auto archive = folder.path() / "polish.pak";
  REQUIRE(writePolishPack(base, Root, polishManifest(base, Root).value(), archive).has_value());
  const auto pack = PakFileSystem::open(archive);
  REQUIRE(pack.has_value());
  CHECK(drawnClipsOf(**pack, "puppet")->empty());
}

TEST_CASE("the same base gives the same pack, and another base another manifest") {
  const TempFolder folder;
  MemoryFileSystem base;
  addBase(base);
  const std::string manifest = polishManifest(base, Root).value();
  REQUIRE(writePolishPack(base, Root, manifest, folder.path() / "one.pak").has_value());
  REQUIRE(writePolishPack(base, Root, manifest, folder.path() / "two.pak").has_value());
  CHECK(readAll(folder.path() / "one.pak") == readAll(folder.path() / "two.pak"));
  base.addFile(Root / "digimon/puppet/species.yaml", "original:\n  index: 901\n");
  CHECK(polishManifest(base, Root).value() == manifest);
  base.addFile(Root / "digimon/broken/model.glb", "another one");
  CHECK(polishManifest(base, Root).value() != manifest);
}

TEST_CASE("a base archive has the manifest of its folder") {
  const TempFolder folder;
  MemoryFileSystem base;
  addBase(base);
  const auto archive = folder.path() / "base.pak";
  REQUIRE(dwe::assets::writePak(base, Root, archive).has_value());
  const auto pack = PakFileSystem::open(archive);
  REQUIRE(pack.has_value());
  CHECK(polishManifest(**pack).value() == polishManifest(base, Root).value());
}

TEST_CASE("a pack of another version is made again over what a cut-off run left") {
  const TempFolder folder;
  MemoryFileSystem base;
  addBase(base);
  const auto archive = folder.path() / "polish.pak";
  const std::string manifest = polishManifest(base, Root).value();
  std::string older = manifest;
  const std::string version = std::format("version: {}.", PolishVersion);
  REQUIRE(older.contains(version));
  older.replace(older.find(version), version.size(), "version: 0.");
  REQUIRE(writePolishPack(base, Root, older, archive).has_value());
  CHECK_FALSE(isPolishCurrent(archive, manifest));
  const auto partial = folder.path() / "polish.pak.partial";
  std::ofstream{partial, std::ios::binary} << readAll(archive).substr(0, 100);
  REQUIRE(writePolishPack(base, Root, manifest, archive).has_value());
  CHECK(isPolishCurrent(archive, manifest));
  CHECK_FALSE(std::filesystem::exists(partial));
}

TEST_CASE("a damaged pack is not current or gives no clips") {
  const TempFolder folder;
  MemoryFileSystem base;
  addBase(base);
  const auto archive = folder.path() / "polish.pak";
  const std::string manifest = polishManifest(base, Root).value();
  REQUIRE(writePolishPack(base, Root, manifest, archive).has_value());
  const std::string whole = readAll(archive);
  std::ofstream{archive, std::ios::binary} << whole.substr(0, whole.size() / 2);
  CHECK_FALSE(isPolishCurrent(archive, manifest));
  std::string changed = whole;
  changed[changed.size() / 2] = static_cast<char>(changed[changed.size() / 2] ^ 0x55);
  std::ofstream{archive, std::ios::binary} << changed;
  const auto pack = PakFileSystem::open(archive);
  REQUIRE(pack.has_value());
  CHECK_FALSE(drawnClipsOf(**pack, "puppet").has_value());
}

TEST_CASE("a pack that cannot be written leaves nothing behind") {
  const TempFolder folder;
  MemoryFileSystem base;
  addBase(base);
  const auto archive = folder.path() / "polish.pak";
  std::filesystem::create_directories(archive / "in_the_way");
  CHECK_FALSE(writePolishPack(base, Root, polishManifest(base, Root).value(), archive).has_value());
  CHECK_FALSE(std::filesystem::exists(folder.path() / "polish.pak.partial"));
}
