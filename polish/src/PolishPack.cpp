#include <CoreSha1.hpp>
#include <CoreYaml.hpp>
#include <PolishPack.hpp>
#include <PolishedClips.hpp>

#include <algorithm>
#include <format>
#include <span>
#include <system_error>
#include <utility>

namespace dwe::polish {

namespace {

constexpr std::string_view SpeciesFolder = "digimon/";
constexpr std::string_view ModelFile = "/model.glb";
constexpr std::string_view DrawnFile = "/drawn.clips";
constexpr std::string_view ManifestFile = "pack.yaml";

std::string_view textOf(std::span<const std::byte> bytes) {
  return {reinterpret_cast<const char*>(bytes.data()), bytes.size()};
}

// The name of a species' folder, or nothing when the path is not its model.
std::string_view speciesOf(std::string_view path) {
  if (!path.starts_with(SpeciesFolder) || !path.ends_with(ModelFile) ||
      path.size() <= SpeciesFolder.size() + ModelFile.size()) {
    return {};
  }
  path.remove_prefix(SpeciesFolder.size());
  path.remove_suffix(ModelFile.size());
  return path.contains('/') ? std::string_view{} : path;
}

std::string manifestFor(const core::Sha1Digest& models) {
  return std::format("id: polish\nversion: {}.0.0\nlayer: base\nname: \"Polish\"\n"
                     "description: \"{}\"\n",
                     PolishVersion, core::toHex(models));
}

// The person the player moves is number 0 among the species, with other clips under the same ids:
// polished as a species', one of them would lie down.
constexpr std::uint32_t PersonNumber = 0;

// The number the original gives a species, which the choices go by.
std::uint32_t numberOf(const assets::FileSystem& files, const std::filesystem::path& folder) {
  constexpr std::uint32_t NoChoices = 0xFFFFFFFF;
  const auto bytes = files.readFile(folder / "species.yaml");
  if (!bytes) {
    return NoChoices;
  }
  const auto document = core::parseYaml(textOf(*bytes));
  const core::YamlNode* original =
      document && document->isMapping() ? document->find("original") : nullptr;
  const core::YamlNode* index =
      original != nullptr && original->isMapping() ? original->find("index") : nullptr;
  return index == nullptr ? NoChoices
                          : core::scalarNumber<std::uint32_t>(*index).value_or(NoChoices);
}

// A pack that makes each of its files when it is read, so that writePak polishes the species on its
// threads.
class DrawnPack final : public assets::FileSystem {
public:
  DrawnPack(const assets::FileSystem& base, std::filesystem::path root, std::string manifest)
      : base_(base), root_(std::move(root)), manifest_(std::move(manifest)) {}

  [[nodiscard]] core::Result<std::vector<std::string>>
  listFiles(const std::filesystem::path& folder) const override {
    auto files = base_.listFiles(folder);
    if (!files) {
      return files;
    }
    std::vector<std::string> out{std::string{ManifestFile}};
    for (const std::string& file : *files) {
      if (const auto species = speciesOf(file); !species.empty()) {
        out.push_back(std::format("{}{}{}", SpeciesFolder, species, DrawnFile));
      }
    }
    return out;
  }

  [[nodiscard]] core::Result<std::vector<std::byte>>
  readFile(const std::filesystem::path& file) const override {
    if (file == root_ / ManifestFile) {
      const auto bytes = std::as_bytes(std::span{manifest_});
      return std::vector<std::byte>{bytes.begin(), bytes.end()};
    }
    const std::filesystem::path folder = file.parent_path();
    const std::uint32_t number = numberOf(base_, folder);
    if (number == PersonNumber) {
      return writeDrawnClips({});
    }
    const auto bytes = base_.readFile(folder / ModelFile.substr(1));
    if (!bytes) {
      return bytes;
    }
    // A model that does not load has no clips to draw; the game says what is wrong with it.
    const auto model = assets::parseModel(*bytes);
    return writeDrawnClips(model ? polishedClips(*model, choicesFor(number))
                                 : std::vector<DrawnClip>{});
  }

  [[nodiscard]] core::Result<std::uint64_t>
  fileSize(const std::filesystem::path& file) const override {
    return readFile(file).transform([](const auto& bytes) { return bytes.size(); });
  }

private:
  const assets::FileSystem& base_;
  std::filesystem::path root_;
  std::string manifest_;
};

} // namespace

core::Result<std::string> polishManifest(const assets::FileSystem& files,
                                         const std::filesystem::path& root) {
  auto paths = files.listFiles(root);
  if (!paths) {
    return std::unexpected{paths.error()};
  }
  std::ranges::sort(*paths);
  core::Sha1 models;
  for (const std::string& path : *paths) {
    if (speciesOf(path).empty()) {
      continue;
    }
    const auto bytes = files.readFile(root / path);
    if (!bytes) {
      return std::unexpected{bytes.error()};
    }
    models.update(std::as_bytes(std::span{path}));
    models.update(core::sha1(*bytes));
  }
  return manifestFor(models.finish());
}

core::Result<std::string> polishManifest(const assets::PakFileSystem& base) {
  core::Sha1 models;
  for (const assets::PakEntry& entry : base.entries()) {
    if (!speciesOf(entry.path).empty()) {
      models.update(std::as_bytes(std::span{entry.path}));
      models.update(entry.sha1);
    }
  }
  return manifestFor(models.finish());
}

bool isPolishCurrent(const std::filesystem::path& archive, std::string_view manifest) {
  const auto pack = assets::PakFileSystem::open(archive);
  if (!pack) {
    return false;
  }
  const auto bytes = (*pack)->readFile(archive / ManifestFile);
  return bytes && textOf(*bytes) == manifest;
}

core::Result<std::size_t> writePolishPack(const assets::FileSystem& files,
                                          const std::filesystem::path& root,
                                          const std::string& manifest,
                                          const std::filesystem::path& archive,
                                          const assets::PakProgress& progress) {
  std::error_code error;
  if (archive.has_parent_path()) {
    std::filesystem::create_directories(archive.parent_path(), error);
  }
  std::filesystem::path partial = archive;
  partial += ".partial";
  const auto written = assets::writePak(DrawnPack{files, root, manifest}, root, partial, progress);
  if (written) {
    std::filesystem::rename(partial, archive, error);
  }
  if (!written || error) {
    std::error_code ignored;
    std::filesystem::remove(partial, ignored);
    return written
               ? core::fail(std::format("cannot write '{}': {}", archive.string(), error.message()))
               : std::unexpected{written.error()};
  }
  return written->size();
}

core::Result<std::vector<DrawnClip>> drawnClipsOf(const assets::PakFileSystem& pack,
                                                  std::string_view species) {
  const auto bytes =
      pack.readFile(pack.archive() / std::format("{}{}{}", SpeciesFolder, species, DrawnFile));
  if (!bytes) {
    return std::unexpected{bytes.error()};
  }
  return readDrawnClips(*bytes);
}

} // namespace dwe::polish
