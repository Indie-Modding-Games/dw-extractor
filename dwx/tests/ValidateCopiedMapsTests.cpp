#include <FileSystem.hpp>
#include <TempFolder.hpp>
#include <TestSupportUserAssets.hpp>

#include <doctest/doctest.h>

#include <array>
#include <cstddef>
#include <filesystem>
#include <optional>

#include "ValidationFixtures.hpp"
#include "validate.hpp"

using namespace dwe::dwx;
using namespace dwe::dwx::testing;
using dwe::test_support::TempFolder;

// Runs only when DWE_CONTENT names a content folder (packages/tooling/dev.sh mounts it).
TEST_CASE(
    "the user's disc, extracted: a mod with copies of every original map's data passes dwx validate") {
  const std::optional<std::filesystem::path> content = dwe::test_support::userContent();
  if (!content) {
    MESSAGE("DWE_CONTENT is not set: skipping the copied maps' validation");
    return;
  }
  // A mod that edits the original's maps in place: each map's data copied as it is, as an editor
  // saves it.
  const TempFolder folder;
  folder.write("copies/pack.yaml", R"(id: copies
version: 1.0.0
layer: mods
api: "1.x"
name: Copies
dependencies:
  - id: base
    min_version: 0.1.0
schemas:
  map: ["map/*/data"]
)");
  std::size_t copied = 0;
  for (const auto& map : std::filesystem::directory_iterator{*content / "base" / "map"}) {
    const std::filesystem::path data = map.path() / "data.yaml";
    if (!std::filesystem::exists(data)) {
      continue;
    }
    const std::filesystem::path target = folder.path() / "copies" / "map" / map.path().filename();
    std::filesystem::create_directories(target);
    std::filesystem::copy_file(data, target / "data.yaml");
    ++copied;
  }
  REQUIRE(copied > 0);
  const std::array<std::filesystem::path, 1> with{*content / "base"};
  const auto report =
      validatePacks(dwe::assets::DiskFileSystem{}, folder.path() / "copies", DWE_SCHEMA_DIR, with);
  REQUIRE_MESSAGE(report.has_value(), errorOf(report));
  CHECK_MESSAGE(report->problems.empty(), textOf(*report));
  // Every copy was checked against the map schema, and so had its warps resolved as a mod's.
  CHECK(report->documents >= copied);
  MESSAGE(copied, " maps copied, ", report->documents, " documents, ", report->problems.size(),
          " problems");
}
