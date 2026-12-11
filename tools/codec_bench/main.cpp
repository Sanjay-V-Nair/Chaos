// Codec bench (spec §10.3, phase 3 gate): compresses each clip with codec v1 and with ACL at the same error
// settings (0.01 cm at 3 cm virtual vertices, metres), and prints sizes and worst object-space errors.
// Inputs: CMU .amc files (the subject .asf beside them), .bvh files, or project directories (baked like the app
// does).
// Exit code 1 if any codec v1 error exceeds 0.01 cm.

#include "asf_amc.h"
#include "bvh.h"
#include "codec/clip_codec.h"
#include "codec/container.h"
#include "codec/error_metric.h"
#include "project/analyze.h"
#include "project/project.h"

#include <acl/compression/compress.h>
#include <acl/compression/track_array.h>
#include <acl/compression/transform_error_metrics.h>
#include <acl/core/ansi_allocator.h>
#include <acl/decompression/decompress.h>

#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace chaos;

namespace {

constexpr float kMaxErrorM = 0.0001f, kShellM = 0.03f;

struct Lossy {
  std::vector<Vec3> root;
  std::vector<Quat> rotations;
  std::size_t bytes = 0;
};

float worst(const Clip& raw, const Lossy& l) {
  std::vector<float> err(raw.parents.size());
  bone_errors(raw, l.root, l.rotations, 0, raw.frames(), kShellM, err);
  float w = 0;
  for (float e : err) w = std::max(w, e);
  return w;
}

Result<Lossy> run_chaos(const Clip& c) {
  auto bytes = encode_clip(c);
  if (!bytes) return std::unexpected(bytes.error());
  auto back = decode_clip(*bytes);
  if (!back) return std::unexpected(back.error());
  const std::array<FourCC, 6> known{fourcc("SKEL"), fourcc("TRAK"), fourcc("SEGM"), fourcc("CONF"), fourcc("CNTC"), fourcc("META")};
  const auto parsed = parse_container(*bytes, known);
  if (!parsed) return std::unexpected(parsed.error());
  return Lossy{back->root, back->rotations, parsed->find(fourcc("TRAK"))->payload.size() + parsed->find(fourcc("SEGM"))->payload.size()};
}

struct Writer : acl::track_writer {
  Lossy* out;
  std::size_t frame, bones;
  void RTM_SIMD_CALL write_rotation(uint32_t i, rtm::quatf_arg0 q) {
    out->rotations[frame * bones + i] = {rtm::quat_get_w(q), rtm::quat_get_x(q), rtm::quat_get_y(q), rtm::quat_get_z(q)};
  }
  void RTM_SIMD_CALL write_translation(uint32_t i, rtm::vector4f_arg0 t) {
    if (i == 0) out->root[frame] = {rtm::vector_get_x(t), rtm::vector_get_y(t), rtm::vector_get_z(t)};
  }
  void RTM_SIMD_CALL write_scale(uint32_t, rtm::vector4f_arg0) {}
};

Result<Lossy> run_acl(const Clip& c) {
  acl::ansi_allocator alloc;
  const std::size_t bones = c.parents.size(), frames = c.frames();
  const float rate = static_cast<float>(c.rate_hz);
  acl::track_array_qvvf tracks(alloc, static_cast<uint32_t>(bones));
  for (std::size_t b = 0; b < bones; ++b) {
    acl::track_desc_transformf desc;
    desc.output_index = static_cast<uint32_t>(b);
    desc.parent_index = c.parents[b] < 0 ? acl::k_invalid_track_index : static_cast<uint32_t>(c.parents[b]);
    desc.precision = kMaxErrorM;
    desc.shell_distance = kShellM;
    auto track = acl::track_qvvf::make_reserve(desc, alloc, static_cast<uint32_t>(frames), rate);
    for (std::size_t f = 0; f < frames; ++f) {
      const Quat q = c.rotations[f * bones + b];
      const Vec3 t = b == 0 ? c.root[f] : c.offsets[b];
      track[static_cast<uint32_t>(f)] = rtm::qvv_set(rtm::quat_set(q.x, q.y, q.z, q.w), rtm::vector_set(t.x, t.y, t.z),
                                                     rtm::vector_set(1.0f));
    }
    tracks[static_cast<uint32_t>(b)] = std::move(track);
  }
  acl::compression_settings settings = acl::get_default_compression_settings();
  acl::qvvf_transform_error_metric metric;
  settings.error_metric = &metric;
  acl::output_stats stats;
  acl::compressed_tracks* compressed = nullptr;
  if (const acl::error_result r = acl::compress_track_list(alloc, tracks, settings, compressed, stats); r.any())
    return std::unexpected(make_error(Errc::invalid_argument, std::string("ACL: ") + r.c_str()));
  Lossy out{std::vector<Vec3>(frames), std::vector<Quat>(frames * bones), compressed->get_size()};
  acl::decompression_context<acl::default_transform_decompression_settings> ctx;
  ctx.initialize(*compressed);
  Writer w;
  w.out = &out;
  w.bones = bones;
  for (std::size_t f = 0; f < frames; ++f) {
    w.frame = f;
    ctx.seek(static_cast<float>(f) / rate, acl::sample_rounding_policy::nearest);
    ctx.decompress_tracks(w);
  }
  alloc.deallocate(compressed, compressed->get_size());
  return out;
}

// CMU ASF lengths are in units of 0.45 inch; BVH conversions usually use centimetres.
constexpr float kAmcUnitToM = 0.0254f / 0.45f;
constexpr double kCmuRateHz = 120;

Result<Clip> load(const fs::path& in, std::optional<float> unit_to_m) {
  if (in.extension() == ".bvh") return load_bvh(in, unit_to_m.value_or(0.01f));
  if (in.extension() == ".amc") return load_amc(in, unit_to_m.value_or(kAmcUnitToM), kCmuRateHz);
  auto p = Project::open(in);
  if (!p) return std::unexpected(p.error());
  if (!(*p)->detections()) return std::unexpected(make_error(Errc::invalid_argument, "project has no analysis"));
  return bake_clip(*(*p)->detections(), (*p)->session());
}

float height_m(const Clip& c) {  // vertical extent of the bind pose
  float lo = 0, hi = 0;
  std::vector<Vec3> pos(c.parents.size());
  for (std::size_t b = 0; b < pos.size(); ++b) {
    pos[b] = c.parents[b] < 0 ? c.offsets[b] : pos[static_cast<std::size_t>(c.parents[b])] + c.offsets[b];
    lo = std::min(lo, pos[b].y);
    hi = std::max(hi, pos[b].y);
  }
  return hi - lo;
}

}  // namespace

int main(int argc, char** argv) {
  std::optional<float> unit_to_m;
  std::vector<fs::path> inputs;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--unit-to-m" && i + 1 < argc) unit_to_m = std::stof(argv[++i]);
    else inputs.emplace_back(a);
  }
  if (inputs.empty()) {
    std::fprintf(stderr, "usage: chaos_codec_bench [--unit-to-m m] <file.amc | file.bvh | project_dir>...\n");
    return 2;
  }
  std::printf("| clip | frames | bones | height_m | raw_bytes | chaos_bytes | acl_bytes | chaos/acl | chaos_max_err_cm | acl_max_err_cm |\n");
  std::printf("|---|---|---|---|---|---|---|---|---|---|\n");
  bool ok = true;
  for (const fs::path& in : inputs) {
    auto clip = load(in, unit_to_m);
    if (!clip) {
      std::fprintf(stderr, "%s: %s\n", in.string().c_str(), clip.error().message.c_str());
      ok = false;
      continue;
    }
    const Clip& c = *clip;
    auto ours = run_chaos(c);
    auto acl = run_acl(c);
    if (!ours || !acl) {
      std::fprintf(stderr, "%s: %s\n", in.string().c_str(), (!ours ? ours.error() : acl.error()).message.c_str());
      ok = false;
      continue;
    }
    const float e_ours = worst(c, *ours) * 100, e_acl = worst(c, *acl) * 100;
    ok = ok && e_ours <= 0.01f;
    std::printf("| %s | %zu | %zu | %.2f | %zu | %zu | %zu | %.2f | %.4f | %.4f |\n", in.filename().string().c_str(), c.frames(),
                c.parents.size(), height_m(c), c.frames() * (12 + 16 * c.parents.size()), ours->bytes, acl->bytes,
                static_cast<double>(ours->bytes) / static_cast<double>(acl->bytes), e_ours, e_acl);
  }
  return ok ? 0 : 1;
}
