#include "codec/clip_codec.h"

#include "codec/bytes.h"
#include "codec/container.h"
#include "codec/error_metric.h"
#include "codec/quantize.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace chaos {
namespace {

constexpr FourCC kSkel = fourcc("SKEL");
constexpr FourCC kTrak = fourcc("TRAK");
constexpr FourCC kSegm = fourcc("SEGM");
constexpr FourCC kCntc = fourcc("CNTC");
constexpr FourCC kMeta = fourcc("META");
constexpr FourCC kConf = fourcc("CONF");
constexpr std::uint16_t kSkelLayout = 1;
constexpr std::uint16_t kTrakLayout = 1;
constexpr std::size_t kSegmentFrames = 16;
constexpr std::size_t kMaxBones = 1024;
constexpr std::size_t kMaxSamples = std::size_t{1} << 24;  // frames × bones
constexpr int kMaxRate = 15;                               // kBitRates[15] = 23 bits, clip range only
constexpr int kConstantBits = 16;                          // rate 0: one value per segment, in the clip range
constexpr float kClassifyShare = 0.1f;                     // share of the error budget a held track may use
enum TrackClass : std::uint8_t { kDefault = 0, kConstant = 1, kAnimated = 2 };

std::unexpected<Error> fail(Errc code, std::string message) {
  return std::unexpected(make_error(code, ".chaos v1: " + std::move(message)));
}

float& at(Vec3& v, int i) { return i == 0 ? v.x : i == 1 ? v.y : v.z; }
float get(const Vec3& v, int i) { return i == 0 ? v.x : i == 1 ? v.y : v.z; }

Vec3 xyz(Quat q) {  // the sign with w ≥ 0, w dropped
  return q.w < 0 ? Vec3{-q.x, -q.y, -q.z} : Vec3{q.x, q.y, q.z};
}

Quat to_quat(Vec3 v) {
  const float w2 = 1 - (v.x * v.x + v.y * v.y + v.z * v.z);
  return normalize(Quat{std::sqrt(std::max(0.0f, w2)), v.x, v.y, v.z});
}

// Track t < bones is bone t's rotation as x, y, z; track `bones` is the root translation.
Vec3 sample(const Clip& c, std::size_t t, std::size_t f) {
  const std::size_t bones = c.parents.size();
  return t < bones ? xyz(c.rotations[f * bones + t]) : c.root[f];
}

struct Track {
  TrackClass cls = kDefault;
  Vec3 constant{};
  std::array<Range, 3> range{};  // animated only
};

// One animated track in one segment, as stored. Shared by the encoder and the decoder so both rebuild the same
// values.
struct TrackSeg {
  int rate = kMaxRate;
  std::array<std::uint16_t, 3> value{};          // rate 0
  std::array<std::uint8_t, 3> min_q{}, ext_q{};  // rates 1..14
  std::vector<std::uint32_t> q;                  // rates ≥ 1: frame-major, x y z
};

Range component_range(const TrackSeg& s, const std::array<Range, 3>& clip, int i) {
  return s.rate == kMaxRate ? clip[static_cast<std::size_t>(i)]
                            : segment_range(s.min_q[static_cast<std::size_t>(i)], s.ext_q[static_cast<std::size_t>(i)],
                                            clip[static_cast<std::size_t>(i)]);
}

TrackSeg quantize_seg(std::span<const Vec3> v, const std::array<Range, 3>& clip, int rate) {
  TrackSeg s;
  s.rate = rate;
  for (int i = 0; i < 3; ++i) {
    const auto [lo, hi] = std::minmax_element(v.begin(), v.end(), [i](Vec3 a, Vec3 b) { return get(a, i) < get(b, i); });
    const auto ci = static_cast<std::size_t>(i);
    if (rate == 0) {
      s.value[ci] = static_cast<std::uint16_t>(quantize((get(*lo, i) + get(*hi, i)) / 2, clip[ci], kConstantBits));
    } else if (rate < kMaxRate) {
      s.min_q[ci] = quantize_range_min(get(*lo, i), clip[ci]);
      s.ext_q[ci] = quantize_range_extent(get(*hi, i), s.min_q[ci], clip[ci]);
    }
  }
  if (rate == 0) return s;
  const int bits = kBitRates[static_cast<std::size_t>(rate)];
  s.q.resize(v.size() * 3);
  for (std::size_t f = 0; f < v.size(); ++f)
    for (int i = 0; i < 3; ++i) s.q[f * 3 + static_cast<std::size_t>(i)] = quantize(get(v[f], i), component_range(s, clip, i), bits);
  return s;
}

void dequantize_seg(const TrackSeg& s, const std::array<Range, 3>& clip, std::span<Vec3> out) {
  const int bits = kBitRates[static_cast<std::size_t>(s.rate)];
  for (int i = 0; i < 3; ++i) {
    const auto ci = static_cast<std::size_t>(i);
    if (s.rate == 0) {
      const float v = dequantize(s.value[ci], clip[ci], kConstantBits);
      for (Vec3& o : out) at(o, i) = v;
      continue;
    }
    const Range r = component_range(s, clip, i);
    for (std::size_t f = 0; f < out.size(); ++f) at(out[f], i) = dequantize(s.q[f * 3 + ci], r, bits);
  }
}

std::size_t header_bytes(int rate) { return rate == kMaxRate ? 0 : 6; }

// Per track: default, constant or animated, judged on the error the hold would cause at the track's reach.
std::vector<Track> classify(const Clip& c, const CodecSettings& s) {
  const std::size_t bones = c.parents.size(), frames = c.frames();
  const auto reach = bone_reach(c.parents, c.offsets, s.shell_m);
  const float budget = kClassifyShare * s.max_error_m;
  std::vector<Track> tracks(bones + 1);
  for (std::size_t t = 0; t <= bones; ++t) {
    if (frames == 0) continue;  // default
    const bool rotation = t < bones;
    const float r = rotation ? reach[t] : 1.0f;
    const auto dev = [&](std::size_t f) {
      return rotation ? angle_between(c.rotations[f * bones + t], c.rotations[t]) : length(c.root[f] - c.root[0]);
    };
    bool constant = true;
    for (std::size_t f = 1; f < frames && constant; ++f) constant = dev(f) * r <= budget;
    Track& tr = tracks[t];
    if (constant) {
      const float off = rotation ? angle_between(c.rotations[t], Quat{}) : length(c.root[0]);
      tr.cls = off * r <= budget ? kDefault : kConstant;
      tr.constant = sample(c, t, 0);
      continue;
    }
    tr.cls = kAnimated;
    for (int i = 0; i < 3; ++i) {
      float lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
      for (std::size_t f = 0; f < frames; ++f) {
        lo = std::min(lo, get(sample(c, t, f), i));
        hi = std::max(hi, get(sample(c, t, f), i));
      }
      float extent = hi - lo;
      while (lo + extent < hi) extent = std::nextafter(extent, std::numeric_limits<float>::infinity());
      tr.range[static_cast<std::size_t>(i)] = {lo, extent};
    }
  }
  return tracks;
}

void put(ByteWriter& w, Vec3 v) {
  w.put(v.x);
  w.put(v.y);
  w.put(v.z);
}

Vec3 get_vec3(ByteReader& r) {
  const float x = r.get<float>(), y = r.get<float>(), z = r.get<float>();
  return {x, y, z};
}

std::vector<std::byte> write_skel(const Clip& c) {
  ByteWriter w;
  w.put(kSkelLayout);
  w.put(static_cast<std::uint16_t>(c.parents.size()));
  for (std::size_t b = 0; b < c.parents.size(); ++b) {
    w.put(static_cast<std::uint16_t>(c.bone_names[b].size()));
    w.put_bytes(c.bone_names[b]);
    w.put(c.parents[b]);
    put(w, c.offsets[b]);
  }
  return w.take();
}

std::vector<std::byte> write_trak(const std::vector<Track>& tracks) {
  ByteWriter w;
  w.put(kTrakLayout);
  w.put(static_cast<std::uint16_t>(tracks.size() - 1));
  for (const Track& t : tracks) {
    w.put(static_cast<std::uint8_t>(t.cls));
    if (t.cls == kConstant) put(w, t.constant);
  }
  return w.take();
}

// rates[k][a]: segment k, animated track a.
std::vector<std::byte> write_segm(const Clip& c, const std::vector<Track>& tracks, const std::vector<std::size_t>& animated,
                                  const std::vector<std::vector<int>>& rates) {
  const std::size_t frames = c.frames(), segments = rates.size();
  ByteWriter head;
  head.put(kSegmCodecV1);
  head.put(static_cast<std::uint32_t>(frames));
  head.put(c.rate_hz);
  head.put(c.start_s);
  head.put(static_cast<std::uint16_t>(animated.size()));
  head.put(static_cast<std::uint32_t>(segments));
  for (std::size_t t : animated)
    for (const Range& r : tracks[t].range) {
      head.put(r.min);
      head.put(r.extent);
    }
  std::vector<std::byte> data;
  std::vector<std::uint32_t> offsets;
  std::vector<Vec3> v;
  for (std::size_t k = 0; k < segments; ++k) {
    offsets.push_back(static_cast<std::uint32_t>(data.size()));
    const std::size_t first = k * kSegmentFrames, n = std::min(kSegmentFrames, frames - first);
    ByteWriter seg;
    for (std::size_t a = 0; a < animated.size(); a += 2)
      seg.put(static_cast<std::uint8_t>(rates[k][a] | (a + 1 < animated.size() ? rates[k][a + 1] << 4 : 0)));
    std::vector<TrackSeg> quantized;
    for (std::size_t a = 0; a < animated.size(); ++a) {
      v.resize(n);
      for (std::size_t f = 0; f < n; ++f) v[f] = sample(c, animated[a], first + f);
      quantized.push_back(quantize_seg(v, tracks[animated[a]].range, rates[k][a]));
      const TrackSeg& s = quantized.back();
      if (s.rate == 0)
        for (auto x : s.value) seg.put(x);
      else if (s.rate < kMaxRate) {
        for (auto x : s.min_q) seg.put(x);
        for (auto x : s.ext_q) seg.put(x);
      }
    }
    BitWriter bits;
    for (const TrackSeg& s : quantized)
      for (std::uint32_t q : s.q) bits.put(q, kBitRates[static_cast<std::size_t>(s.rate)]);
    const auto h = seg.take(), b = bits.take();
    data.insert(data.end(), h.begin(), h.end());
    data.insert(data.end(), b.begin(), b.end());
  }
  for (std::uint32_t o : offsets) head.put(o);
  auto out = head.take();
  out.insert(out.end(), data.begin(), data.end());
  return out;
}

std::vector<std::byte> write_conf(const Clip& c) {
  ByteWriter w;
  w.put(static_cast<std::uint32_t>(c.frames()));
  w.put(static_cast<std::uint16_t>(c.parents.size()));
  for (float v : c.confidence) w.put(static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.0f, 1.0f) * 255)));
  return w.take();
}


// Reads SEGM (codec already checked) into c.root / c.rotations, sized from the header. Fills tracks' clip ranges.
Result<void> read_samples(std::span<const std::byte> payload, std::vector<Track>& tracks, const std::vector<std::size_t>& animated,
                          std::size_t bones, Clip& c) {
  ByteReader g(payload);
  g.get<std::uint16_t>();  // codec
  const std::uint32_t frames = g.get<std::uint32_t>();
  c.rate_hz = g.get<double>();
  c.start_s = g.get<double>();
  const std::uint16_t count = g.get<std::uint16_t>();
  const std::uint32_t segments = g.get<std::uint32_t>();
  if (!g.ok()) return fail(Errc::out_of_range, "SEGM header too short");
  if (std::uint64_t{frames} * bones > kMaxSamples) return fail(Errc::out_of_range, "frames × bones exceeds 2^24");
  if (count != animated.size()) return fail(Errc::invalid_argument, "SEGM track count differs from TRAK");
  if (segments != (std::uint64_t{frames} + kSegmentFrames - 1) / kSegmentFrames)
    return fail(Errc::invalid_argument, "SEGM segment count does not match the frame count");
  if (!g.has(std::uint64_t{count} * 24 + std::uint64_t{segments} * 4))
    return fail(Errc::out_of_range, "SEGM ranges and offsets exceed the payload");
  for (std::size_t t : animated)
    for (Range& rg : tracks[t].range) {
      rg.min = g.get<float>();
      rg.extent = g.get<float>();
      if (!std::isfinite(rg.min) || !std::isfinite(rg.extent) || rg.extent < 0)
        return fail(Errc::invalid_argument, "bad clip range");
    }
  std::vector<std::uint32_t> offsets(segments);
  for (auto& o : offsets) o = g.get<std::uint32_t>();
  const std::size_t data_at = 2 + 4 + 8 + 8 + 2 + 4 + std::size_t{count} * 24 + std::size_t{segments} * 4;
  if (data_at > payload.size()) return fail(Errc::out_of_range, "SEGM header too short");
  const auto data = payload.subspan(data_at);
  for (std::size_t k = 0; k < segments; ++k)
    if (offsets[k] > data.size() || (k > 0 && offsets[k] < offsets[k - 1]))
      return fail(Errc::out_of_range, "segment offset outside SEGM");

  c.root.assign(frames, Vec3{});
  c.rotations.assign(std::size_t{frames} * bones, Quat{});
  for (std::size_t t = 0; t < tracks.size(); ++t) {
    if (tracks[t].cls == kAnimated) continue;
    const Vec3 v = tracks[t].constant;  // zero for default tracks
    for (std::size_t f = 0; f < frames; ++f)
      if (t < bones) c.rotations[f * bones + t] = tracks[t].cls == kDefault ? Quat{} : to_quat(v);
      else c.root[f] = v;
  }
  std::vector<Vec3> v;
  for (std::size_t k = 0; k < segments; ++k) {
    const std::size_t end = k + 1 < segments ? offsets[k + 1] : data.size();
    const auto seg = data.subspan(offsets[k], end - offsets[k]);
    const std::size_t first = k * kSegmentFrames, n = std::min<std::size_t>(kSegmentFrames, frames - first);
    ByteReader sr(seg);
    std::vector<TrackSeg> ts(animated.size());
    for (std::size_t a = 0; a < animated.size(); a += 2) {
      const auto byte = sr.get<std::uint8_t>();
      ts[a].rate = byte & 0x0F;
      if (a + 1 < animated.size()) ts[a + 1].rate = byte >> 4;
    }
    std::size_t header = (animated.size() + 1) / 2;
    for (TrackSeg& s : ts) {
      header += header_bytes(s.rate);
      if (s.rate == 0)
        for (auto& x : s.value) x = sr.get<std::uint16_t>();
      else if (s.rate < kMaxRate) {
        for (auto& x : s.min_q) x = sr.get<std::uint8_t>();
        for (auto& x : s.ext_q) x = sr.get<std::uint8_t>();
      }
    }
    if (!sr.ok()) return fail(Errc::out_of_range, "segment header cut short");
    BitReader bits(seg.subspan(header));
    for (TrackSeg& s : ts) {
      if (s.rate == 0) continue;
      s.q.resize(n * 3);
      for (auto& q : s.q) {
        const auto got = bits.get(kBitRates[static_cast<std::size_t>(s.rate)]);
        if (!got) return fail(Errc::out_of_range, "segment samples cut short");
        q = *got;
      }
    }
    for (std::size_t a = 0; a < animated.size(); ++a) {
      v.assign(n, Vec3{});
      dequantize_seg(ts[a], tracks[animated[a]].range, v);
      const std::size_t t = animated[a];
      for (std::size_t f = 0; f < n; ++f)
        if (t < bones) c.rotations[(first + f) * bones + t] = to_quat(v[f]);
        else c.root[first + f] = v[f];
    }
  }

  return {};
}

// What a reader will decode from this SEGM; used by the encoder's final check.
Clip decode_segm_samples(const Clip& c, std::vector<Track> tracks, const std::vector<std::size_t>& animated,
                         std::span<const std::byte> segm) {
  Clip out;
  (void)read_samples(segm, tracks, animated, c.parents.size(), out);  // the encoder's own output parses
  return out;
}

// Lossy values of every track over one segment, as the decoder will rebuild them.
class SegmentModel {
 public:
  SegmentModel(const Clip& c, const std::vector<Track>& tracks, const std::vector<std::size_t>& animated, std::size_t first,
               std::size_t n, const CodecSettings& s)
      : c_(c), tracks_(tracks), animated_(animated), first_(first), n_(n), s_(s), bones_(c.parents.size()),
        cache_(animated.size()) {
    raw_.bone_names = c.bone_names;
    raw_.parents = c.parents;
    raw_.offsets = c.offsets;
    raw_.root.assign(c.root.begin() + static_cast<std::ptrdiff_t>(first), c.root.begin() + static_cast<std::ptrdiff_t>(first + n));
    raw_.rotations.assign(c.rotations.begin() + static_cast<std::ptrdiff_t>(first * bones_),
                          c.rotations.begin() + static_cast<std::ptrdiff_t>((first + n) * bones_));
    root_ = raw_.root;
    rot_ = raw_.rotations;
    for (std::size_t t = 0; t < tracks.size(); ++t) {
      if (tracks[t].cls == kAnimated) continue;
      for (std::size_t f = 0; f < n; ++f) {
        if (t < bones_) rot_[f * bones_ + t] = tracks[t].cls == kDefault ? Quat{} : to_quat(tracks[t].constant);
        else root_[f] = tracks[t].constant;
      }
    }
    errors_.resize(bones_);
  }

  void set(std::size_t a, int rate) {  // rate < 0: raw
    const std::size_t t = animated_[a];
    const std::vector<Vec3>* v = rate < 0 ? nullptr : &lossy(a, rate);
    for (std::size_t f = 0; f < n_; ++f) {
      const std::size_t raw_f = first_ + f;
      if (t < bones_) rot_[f * bones_ + t] = v ? to_quat((*v)[f]) : c_.rotations[raw_f * bones_ + t];
      else root_[f] = v ? (*v)[f] : c_.root[raw_f];
    }
  }

  const std::vector<float>& errors() {
    bone_errors(raw_, root_, rot_, 0, n_, s_.shell_m, errors_);
    return errors_;
  }

 private:
  const std::vector<Vec3>& lossy(std::size_t a, int rate) {
    auto& slot = cache_[a][static_cast<std::size_t>(rate)];
    if (slot.empty()) {
      std::vector<Vec3> v(n_);
      for (std::size_t f = 0; f < n_; ++f) v[f] = sample(c_, animated_[a], first_ + f);
      slot.resize(n_);
      dequantize_seg(quantize_seg(v, tracks_[animated_[a]].range, rate), tracks_[animated_[a]].range, slot);
    }
    return slot;
  }

  const Clip& c_;
  const std::vector<Track>& tracks_;
  const std::vector<std::size_t>& animated_;
  std::size_t first_, n_;
  const CodecSettings& s_;
  std::size_t bones_;
  Clip raw_;
  std::vector<Vec3> root_;
  std::vector<Quat> rot_;
  std::vector<float> errors_;
  std::vector<std::array<std::vector<Vec3>, kBitRates.size()>> cache_;
};

// Greedy rates for one segment (spec §10.3): each track at its lowest rate that is accurate alone, then bones
// leaves-to-root bump the chain track whose step lowers that bone's error most until it is within max_error_m.
std::vector<int> choose_rates(const Clip& c, const std::vector<Track>& tracks, const std::vector<std::size_t>& animated,
                              std::size_t first, std::size_t n, const CodecSettings& s) {
  const std::size_t bones = c.parents.size();
  SegmentModel m(c, tracks, animated, first, n, s);
  const auto worst = [](const std::vector<float>& e) { return *std::max_element(e.begin(), e.end()); };
  std::vector<int> rates(animated.size(), kMaxRate);
  for (std::size_t a = 0; a < animated.size(); ++a) {
    for (int r = 0; r < kMaxRate; ++r) {
      m.set(a, r);
      if (worst(m.errors()) <= s.max_error_m) {
        rates[a] = r;
        break;
      }
    }
    m.set(a, -1);
  }
  for (std::size_t a = 0; a < animated.size(); ++a) m.set(a, rates[a]);

  std::vector<int> slot(bones + 1, -1);  // track → animated index
  for (std::size_t a = 0; a < animated.size(); ++a) slot[animated[a]] = static_cast<int>(a);
  // A bump can undo error cancellation another bone relied on, so sweep until a sweep bumps nothing.
  for (bool bumped = true; bumped;) {
  bumped = false;
  for (std::size_t b = bones; b-- > 0;) {
    std::vector<std::size_t> chain;  // nearest first, root translation last
    for (int k = static_cast<int>(b); k >= 0; k = c.parents[static_cast<std::size_t>(k)])
      if (slot[static_cast<std::size_t>(k)] >= 0) chain.push_back(static_cast<std::size_t>(slot[static_cast<std::size_t>(k)]));
    if (slot[bones] >= 0) chain.push_back(static_cast<std::size_t>(slot[bones]));
    float err = m.errors()[b];
    while (err > s.max_error_m) {
      int best = -1;
      float best_err = err;
      for (std::size_t a : chain) {
        if (rates[a] == kMaxRate) continue;
        m.set(a, rates[a] + 1);
        const float e = m.errors()[b];
        m.set(a, rates[a]);
        if (best < 0 || e < best_err) {
          best = static_cast<int>(a);
          best_err = e;
        }
      }
      if (best < 0) break;
      m.set(static_cast<std::size_t>(best), ++rates[static_cast<std::size_t>(best)]);
      err = best_err;
      bumped = true;
    }
  }
  }
  return rates;
}

}  // namespace

Result<std::vector<std::byte>> encode_clip(const Clip& c, const CodecSettings& s) {
  if (auto ok = validate_clip(c); !ok) return std::unexpected(ok.error());
  const std::size_t bones = c.parents.size(), frames = c.frames();
  if (bones > kMaxBones || frames * bones > kMaxSamples)
    return fail(Errc::invalid_argument, "clip exceeds 1024 bones or 2^24 frames × bones");
  for (const auto& name : c.bone_names)
    if (name.size() > 0xFFFF) return fail(Errc::invalid_argument, "bone name longer than 65535 bytes");

  const std::vector<Track> tracks = classify(c, s);
  std::vector<std::size_t> animated;
  for (std::size_t t = 0; t < tracks.size(); ++t)
    if (tracks[t].cls == kAnimated) animated.push_back(t);
  const std::size_t segments = (frames + kSegmentFrames - 1) / kSegmentFrames;
  std::vector<std::vector<int>> rates(segments, std::vector<int>(animated.size(), kMaxRate));
  if (!s.force_max_bits)
    for (std::size_t k = 0; k < segments; ++k)
      rates[k] = choose_rates(c, tracks, animated, k * kSegmentFrames, std::min(kSegmentFrames, frames - k * kSegmentFrames), s);
  std::vector<std::byte> segm = write_segm(c, tracks, animated, rates);
  // Final check on what a reader will decode: a segment still over the bound gets its failing chains at 23 bits.
  // Each unclean pass raises at least one track below 23 bits to 23, so this ends.
  for (std::size_t pass = 0;; ++pass) {
    const auto lossy = decode_segm_samples(c, tracks, animated, segm);
    bool clean = true;
    std::vector<float> err(bones);
    for (std::size_t k = 0; k < segments; ++k) {
      const std::size_t first = k * kSegmentFrames;
      bone_errors(c, lossy.root, lossy.rotations, first, std::min(kSegmentFrames, frames - first), s.shell_m, err);
      for (std::size_t b = 0; b < bones; ++b) {
        if (err[b] <= s.max_error_m) continue;
        clean = false;
        for (std::size_t a = 0; a < animated.size(); ++a) {
          bool on_chain = animated[a] == bones;
          for (int j = static_cast<int>(b); j >= 0 && !on_chain; j = c.parents[static_cast<std::size_t>(j)])
            on_chain = animated[a] == static_cast<std::size_t>(j);
          if (on_chain) rates[k][a] = kMaxRate;
        }
      }
    }
    if (clean) break;
    if (pass > segments * animated.size()) return fail(Errc::invalid_argument, "cannot meet the error bound even at 23 bits");
    segm = write_segm(c, tracks, animated, rates);
  }

  const auto skel = write_skel(c), trak = write_trak(tracks);
  ByteWriter cntc;
  cntc.put(static_cast<std::uint32_t>(frames));
  for (std::uint8_t v : c.contacts) cntc.put(v);
  const auto contacts = cntc.take(), conf = write_conf(c);
  std::span<const std::byte> meta(reinterpret_cast<const std::byte*>(c.meta.data()), c.meta.size());
  const std::array<ChunkIn, 6> chunks{{{kSkel, kChunkCritical, skel},
                                       {kTrak, kChunkCritical, trak},
                                       {kSegm, kChunkCritical, segm},
                                       {kConf, 0, conf},
                                       {kCntc, 0, contacts},
                                       {kMeta, 0, meta}}};
  return write_container(chunks);
}

Result<Clip> decode_clip(std::span<const std::byte> file) {
  const std::array<FourCC, 6> known{kSkel, kTrak, kSegm, kConf, kCntc, kMeta};
  auto container = parse_container(file, known);
  if (!container) return std::unexpected(container.error());
  const Chunk* skel = container->find(kSkel);
  const Chunk* segm = container->find(kSegm);
  if (!skel || !segm) return fail(Errc::missing_chunk, "SKEL and SEGM are required");

  ByteReader g(segm->payload);
  const std::uint16_t codec = g.get<std::uint16_t>();
  if (!g.ok()) return fail(Errc::out_of_range, "SEGM payload too short");
  if (codec == 0) return fail(Errc::unsupported_version, "codec v0 is development-only; re-bake the clip from its project");
  if (codec != kSegmCodecV1) return fail(Errc::unsupported_version, "unknown codec version");

  Clip c;
  ByteReader r(skel->payload);
  if (r.get<std::uint16_t>() != kSkelLayout) return fail(Errc::unsupported_version, "unknown SKEL layout");
  const std::uint16_t bones = r.get<std::uint16_t>();
  if (bones == 0 || bones > kMaxBones) return fail(Errc::invalid_argument, "SKEL bone count must be 1..1024");
  if (!r.has(std::uint64_t{bones} * 16)) return fail(Errc::out_of_range, "bone count exceeds SKEL payload");
  for (std::uint16_t b = 0; b < bones && r.ok(); ++b) {
    c.bone_names.push_back(r.get_string(r.get<std::uint16_t>()));
    c.parents.push_back(r.get<std::int16_t>());
    c.offsets.push_back(get_vec3(r));
  }
  if (!r.ok()) return fail(Errc::out_of_range, "SKEL payload too short");

  const Chunk* trak = container->find(kTrak);
  if (!trak) return fail(Errc::missing_chunk, "TRAK is required");
  ByteReader tr(trak->payload);
  if (tr.get<std::uint16_t>() != kTrakLayout) return fail(Errc::unsupported_version, "unknown TRAK layout");
  if (tr.get<std::uint16_t>() != bones) return fail(Errc::invalid_argument, "TRAK bone count differs from SKEL");
  std::vector<Track> tracks(std::size_t{bones} + 1);
  std::vector<std::size_t> animated;
  for (std::size_t t = 0; t < tracks.size(); ++t) {
    const auto cls = tr.get<std::uint8_t>();
    if (cls > kAnimated) return fail(Errc::invalid_argument, "unknown track class");
    tracks[t].cls = static_cast<TrackClass>(cls);
    if (cls == kConstant) tracks[t].constant = get_vec3(tr);
    if (cls == kAnimated) animated.push_back(t);
  }
  if (!tr.ok()) return fail(Errc::out_of_range, "TRAK payload too short");
  if (auto ok = read_samples(segm->payload, tracks, animated, bones, c); !ok) return std::unexpected(ok.error());
  const std::size_t frames = c.root.size();
  c.confidence.assign(std::size_t{frames} * bones, 1.0f);
  if (const Chunk* conf = container->find(kConf)) {
    ByteReader k(conf->payload);
    if (k.get<std::uint32_t>() != frames || k.get<std::uint16_t>() != bones)
      return fail(Errc::invalid_argument, "CONF size differs from SEGM");
    if (!k.has(c.confidence.size())) return fail(Errc::out_of_range, "CONF payload too short");
    for (float& x : c.confidence) x = static_cast<float>(k.get<std::uint8_t>()) / 255;
  }
  c.contacts.assign(frames, 0);
  if (const Chunk* cntc = container->find(kCntc)) {
    ByteReader k(cntc->payload);
    if (k.get<std::uint32_t>() != frames || !k.has(frames)) return fail(Errc::invalid_argument, "CNTC frame count differs from SEGM");
    for (auto& x : c.contacts) x = k.get<std::uint8_t>();
  }
  if (const Chunk* meta = container->find(kMeta))
    c.meta.assign(reinterpret_cast<const char*>(meta->payload.data()), meta->payload.size());
  if (auto ok = validate_clip(c); !ok) return std::unexpected(ok.error());
  return c;
}

}  // namespace chaos
