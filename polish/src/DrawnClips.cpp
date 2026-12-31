#include <CoreBytes.hpp>
#include <DrawnClips.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <functional>
#include <span>
#include <utility>
#include <vector>

namespace dwe::polish {

namespace {

constexpr std::uint32_t Magic = 0x504C4344; // "DCLP"
constexpr std::uint32_t Format = 1;

class Writer {
public:
  template <typename T>
  void put(T value) {
    const std::size_t at = bytes_.size();
    bytes_.resize(at + sizeof(T));
    core::storeLittleEndian(std::span{bytes_}, at, value);
  }
  void putCount(std::size_t count) { put(static_cast<std::uint32_t>(count)); }
  std::vector<std::byte> take() { return std::move(bytes_); }

private:
  std::vector<std::byte> bytes_;
};

// Past the end every number is 0 and the reader stops being good.
class Reader {
public:
  explicit Reader(std::span<const std::byte> bytes) : bytes_(bytes) {}

  template <typename T>
  T get() {
    if (!hasRoomFor(1, sizeof(T))) {
      good_ = false;
      return 0;
    }
    const T value = core::littleEndianAt<T>(bytes_, 0);
    bytes_ = bytes_.subspan(sizeof(T));
    return value;
  }
  // A count of things of at least this many bytes, 0 when they do not fit in what is left.
  std::size_t getCount(std::size_t bytesEach) {
    const std::size_t count = get<std::uint32_t>();
    good_ = good_ && hasRoomFor(count, bytesEach);
    return good_ ? count : 0;
  }
  void refuse() { good_ = false; }
  [[nodiscard]] bool isDone() const { return good_ && bytes_.empty(); }

private:
  [[nodiscard]] bool hasRoomFor(std::size_t count, std::size_t bytesEach) const {
    return count <= bytes_.size() / bytesEach;
  }

  std::span<const std::byte> bytes_;
  bool good_ = true;
};

DrawnTrack readTrack(Reader& reader) {
  DrawnTrack out;
  out.node = reader.get<std::uint16_t>();
  const auto path = reader.get<std::uint16_t>();
  if (path != static_cast<std::uint16_t>(assets::ChannelPath::Rotation) &&
      path != static_cast<std::uint16_t>(assets::ChannelPath::Translation)) {
    reader.refuse();
    return out;
  }
  out.path = static_cast<assets::ChannelPath>(path);
  const std::size_t numbers = numbersOf(out.path);
  const std::size_t keys = reader.getCount(sizeof(std::uint16_t) + numbers * sizeof(std::uint32_t));
  for (std::size_t i = 0; i < keys; ++i) {
    out.frames.push_back(reader.get<std::uint16_t>());
  }
  for (std::size_t i = 0; i < keys * numbers; ++i) {
    out.values.push_back(std::bit_cast<float>(reader.get<std::uint32_t>()));
  }
  const bool rises = std::ranges::is_sorted(out.frames, std::ranges::less_equal{});
  if (keys == 0 || !rises ||
      !std::ranges::all_of(out.values, [](float value) { return std::isfinite(value); })) {
    reader.refuse();
  }
  return out;
}

assets::AnimationChannel channelOf(const DrawnTrack& track, std::uint32_t ticksPerSecond) {
  assets::AnimationChannel out{.node = track.node, .path = track.path, .times = {}, .values = {}};
  const auto rate = static_cast<float>(ticksPerSecond * DrawnFramesPerTick);
  const std::size_t numbers = numbersOf(track.path);
  for (std::size_t key = 0; key < track.frames.size(); ++key) {
    glm::vec4 value{0.0F};
    for (std::size_t i = 0; i < numbers; ++i) {
      value[static_cast<glm::length_t>(i)] = track.values[key * numbers + i];
    }
    out.times.push_back(static_cast<float>(track.frames[key]) / rate);
    out.values.push_back(value);
  }
  return out;
}

} // namespace

std::vector<std::byte> writeDrawnClips(std::span<const DrawnClip> clips) {
  Writer writer;
  writer.put(Magic);
  writer.put(Format);
  writer.putCount(clips.size());
  for (const DrawnClip& clip : clips) {
    writer.put(clip.id);
    writer.putCount(clip.tracks.size());
    for (const DrawnTrack& track : clip.tracks) {
      writer.put(static_cast<std::uint16_t>(track.node));
      writer.put(static_cast<std::uint16_t>(track.path));
      writer.putCount(track.frames.size());
      std::ranges::for_each(track.frames, [&](std::uint16_t frame) { writer.put(frame); });
      std::ranges::for_each(track.values,
                            [&](float value) { writer.put(std::bit_cast<std::uint32_t>(value)); });
    }
  }
  return writer.take();
}

core::Result<std::vector<DrawnClip>> readDrawnClips(std::span<const std::byte> bytes) {
  constexpr std::size_t SmallestRecord = 2 * sizeof(std::uint32_t);
  Reader reader{bytes};
  if (reader.get<std::uint32_t>() != Magic || reader.get<std::uint32_t>() != Format) {
    return core::fail("not a file of drawn clips of this version");
  }
  std::vector<DrawnClip> out(reader.getCount(SmallestRecord));
  for (DrawnClip& clip : out) {
    clip.id = reader.get<std::uint32_t>();
    const std::size_t tracks = reader.getCount(SmallestRecord);
    for (std::size_t i = 0; i < tracks; ++i) {
      clip.tracks.push_back(readTrack(reader));
    }
  }
  if (!reader.isDone()) {
    return core::fail("the drawn clips are damaged");
  }
  return out;
}

core::Result<assets::AnimationClip> withDrawnTracks(const assets::ModelData& model,
                                                    const assets::AnimationClip& clip,
                                                    const DrawnClip& drawn) {
  const std::uint32_t last = clip.tickCount > 0 ? (clip.tickCount - 1) * DrawnFramesPerTick : 0;
  assets::AnimationClip out = clip;
  for (const DrawnTrack& track : drawn.tracks) {
    if (track.node >= model.nodes.size() || track.frames.back() > last ||
        clip.ticksPerSecond == 0) {
      return core::fail(std::format("the drawn clip {} is of another model", drawn.id));
    }
    std::erase_if(out.channels, [&](const assets::AnimationChannel& channel) {
      return channel.node == track.node && channel.path == track.path;
    });
    out.channels.push_back(channelOf(track, clip.ticksPerSecond));
  }
  return out;
}

} // namespace dwe::polish
