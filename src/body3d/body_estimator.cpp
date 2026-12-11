#include "body3d/body_estimator.h"

#include "body3d/gguf.h"
#include "core/file_io.h"
#include "mhr_lbs.h"
#include "sam3db_decode.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace chaos {
namespace {

constexpr int kCrop = fsb::CROP_SIZE;  // 512
constexpr int kFeat = fsb::FEAT_HW;    // 32
constexpr int kTokenDim = 1024;
constexpr int kPoseDim = 519;
constexpr int kMhrJoints = 127;
// Offsets into the 519-float MHR head output (meta_json of pipeline.gguf).
constexpr int kBody = 6, kShape = 266, kScale = 311, kHand = 339, kFace = 447;

// Linear(in, hid) + ReLU + Linear(hid, out). GGUF weights are [out][in] row-major (dims = {in, out}).
struct Ffn {
  std::vector<float> w0, b0, w1, b1;
  int in = 0, hid = 0, out = 0;

  std::vector<float> run(const float* x) const {
    std::vector<float> h(hid), y(out);
    for (int o = 0; o < hid; ++o) {
      float s = b0[o];
      const float* w = w0.data() + static_cast<size_t>(o) * in;
      for (int i = 0; i < in; ++i) s += w[i] * x[i];
      h[o] = std::max(0.0f, s);
    }
    for (int o = 0; o < out; ++o) {
      float s = b1[o];
      const float* w = w1.data() + static_cast<size_t>(o) * hid;
      for (int i = 0; i < hid; ++i) s += w[i] * h[i];
      y[o] = s;
    }
    return y;
  }
};

Result<Ffn> load_ffn(const GgufTensors& t, const std::string& prefix) {
  const auto get = [&](const char* s) -> const GgufTensor* {
    auto it = t.find(prefix + s);
    return it == t.end() ? nullptr : &it->second;
  };
  const GgufTensor *w0 = get(".fc0.weight"), *b0 = get(".fc0.bias"), *w1 = get(".fc1.weight"), *b1 = get(".fc1.bias");
  if (!w0 || !b0 || !w1 || !b1 || w0->dims.size() != 2 || w1->dims.size() != 2)
    return std::unexpected(make_error(Errc::invalid_argument, "pipeline.gguf lacks head " + prefix));
  Ffn f{w0->data, b0->data, w1->data, b1->data, static_cast<int>(w0->dims[0]), static_cast<int>(w0->dims[1]),
        static_cast<int>(w1->dims[1])};
  if (w1->dims[0] != f.hid || static_cast<int>(f.b0.size()) != f.hid || static_cast<int>(f.b1.size()) != f.out)
    return std::unexpected(make_error(Errc::invalid_argument, "pipeline.gguf head shape mismatch: " + prefix));
  return f;
}

struct KpEntry {
  uint32_t row, col;
  float val;
};

Result<std::vector<KpEntry>> load_kp_mapping(const std::filesystem::path& path, uint32_t n_cols) {
  auto file = read_file(path);
  if (!file) return std::unexpected(file.error());
  if (file->size() < 12) return std::unexpected(make_error(Errc::truncated, "keypoint_mapping.bin truncated"));
  uint32_t head[3];
  std::memcpy(head, file->data(), 12);
  if (head[0] != kMhrKeypoints || head[1] != n_cols || file->size() != 12 + static_cast<size_t>(head[2]) * 12)
    return std::unexpected(make_error(Errc::invalid_argument, "keypoint_mapping.bin does not match the body model"));
  std::vector<KpEntry> out(head[2]);
  std::memcpy(out.data(), file->data() + 12, out.size() * 12);
  for (const auto& e : out)
    if (e.row >= kMhrKeypoints || e.col >= n_cols)
      return std::unexpected(make_error(Errc::out_of_range, "keypoint_mapping.bin entry out of range"));
  return out;
}

// Square crop of side round(fixed_aspect_bbox_size) centred on the box, bilinear resize to 512 (half-pixel
// centres, like cv::resize INTER_LINEAR), black outside the image, ImageNet-normalised RGB, CHW.
std::vector<float> crop_rgb(ImageView img, float cx, float cy, float side) {
  const int x1 = static_cast<int>(std::round(cx - side * 0.5f));
  const int y1 = static_cast<int>(std::round(cy - side * 0.5f));
  const int s = std::max(1, static_cast<int>(std::round(side)));
  const float k = static_cast<float>(s) / kCrop;
  const auto px = [&](int x, int y, int c) -> float {
    if (x < 0 || y < 0 || x >= img.width || y >= img.height) return 0.0f;
    return img.rgb[(static_cast<size_t>(y) * img.width + x) * 3 + c];
  };
  std::vector<float> out(3 * kCrop * kCrop);
  for (int v = 0; v < kCrop; ++v) {
    const float sy = std::clamp((v + 0.5f) * k - 0.5f, 0.0f, static_cast<float>(s - 1));
    const int y0 = static_cast<int>(sy);
    const int y1b = std::min(y0 + 1, s - 1);
    const float fy = sy - y0;
    for (int u = 0; u < kCrop; ++u) {
      const float sx = std::clamp((u + 0.5f) * k - 0.5f, 0.0f, static_cast<float>(s - 1));
      const int x0 = static_cast<int>(sx);
      const int x1b = std::min(x0 + 1, s - 1);
      const float fx = sx - x0;
      for (int c = 0; c < 3; ++c) {
        const float a = px(x1 + x0, y1 + y0, c) * (1 - fx) + px(x1 + x1b, y1 + y0, c) * fx;
        const float b = px(x1 + x0, y1 + y1b, c) * (1 - fx) + px(x1 + x1b, y1 + y1b, c) * fx;
        const float val = std::round(a * (1 - fy) + b * fy);  // cv::resize keeps uint8
        out[(static_cast<size_t>(c) * kCrop + v) * kCrop + u] = (val / 255.0f - fsb::IMAGE_MEAN[c]) / fsb::IMAGE_STD[c];
      }
    }
  }
  return out;
}

}  // namespace

struct BodyEstimator::Impl {
  Ort::Env env{ORT_LOGGING_LEVEL_ERROR, "chaos-body3d"};
  Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  std::unique_ptr<Ort::Session> backbone, decoder;
  Ffn mhr_head, cam_head;
  MHR_LBS_Data* lbs = nullptr;
  std::vector<KpEntry> kp_map;

  ~Impl() {
    if (lbs) mhr_lbs_free(lbs);
  }
};

BodyEstimator::~BodyEstimator() = default;

Result<std::unique_ptr<BodyEstimator>> BodyEstimator::create(const std::filesystem::path& dir) {
  for (const char* f : {"backbone_fp32.onnx", "backbone_fp32.onnx.data", "decoder_fp16.onnx", "decoder_fp16.onnx.data",
                        "pipeline.gguf", "body_model.lbs", "keypoint_mapping.bin"}) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(dir / f, ec))
      return std::unexpected(make_error(Errc::io, "SAM 3D Body file missing: '" + (dir / f).string() + "'"));
  }
  std::unique_ptr<BodyEstimator> est(new BodyEstimator());
  est->impl_ = std::make_unique<Impl>();
  Impl& m = *est->impl_;

  auto heads = read_gguf(dir / "pipeline.gguf");
  if (!heads) return std::unexpected(heads.error());
  auto mhr = load_ffn(*heads, "mhr_proj");
  auto cam = load_ffn(*heads, "cam_proj");
  if (!mhr) return std::unexpected(mhr.error());
  if (!cam) return std::unexpected(cam.error());
  if (mhr->in != kTokenDim || mhr->out != kPoseDim || cam->in != kTokenDim || cam->out != 3)
    return std::unexpected(make_error(Errc::invalid_argument, "pipeline.gguf heads have unexpected sizes"));
  m.mhr_head = std::move(*mhr);
  m.cam_head = std::move(*cam);

  m.lbs = mhr_lbs_load((dir / "body_model.lbs").c_str());
  if (!m.lbs || m.lbs->n_joints != kMhrJoints)
    return std::unexpected(make_error(Errc::invalid_argument, "cannot load body_model.lbs"));
  auto kp = load_kp_mapping(dir / "keypoint_mapping.bin", static_cast<uint32_t>(m.lbs->n_verts + m.lbs->n_joints));
  if (!kp) return std::unexpected(kp.error());
  m.kp_map = std::move(*kp);

  try {
    Ort::SessionOptions so;
    so.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    so.SetInterOpNumThreads(1);
    m.backbone = std::make_unique<Ort::Session>(m.env, (dir / "backbone_fp32.onnx").c_str(), so);
    m.decoder = std::make_unique<Ort::Session>(m.env, (dir / "decoder_fp16.onnx").c_str(), so);
  } catch (const std::exception& e) {
    return std::unexpected(make_error(Errc::invalid_argument, std::string("cannot load SAM 3D Body: ") + e.what()));
  }
  return est;
}

Result<Body3D> BodyEstimator::estimate(ImageView img, const std::array<float, 4>& box) {
  if (!img.rgb || img.width <= 0 || img.height <= 0)
    return std::unexpected(make_error(Errc::invalid_argument, "empty image"));
  for (float v : box)
    if (!std::isfinite(v)) return std::unexpected(make_error(Errc::invalid_argument, "box not finite"));
  Impl& m = *impl_;

  const float focal = std::sqrt(static_cast<float>(img.width) * img.width + static_cast<float>(img.height) * img.height);
  const float ccx = img.width * 0.5f, ccy = img.height * 0.5f;
  const float bcx = (box[0] + box[2]) * 0.5f, bcy = (box[1] + box[3]) * 0.5f;
  const float side = std::max(1.0f, fsb::fixed_aspect_bbox_size(box[2] - box[0], box[3] - box[1]));

  std::vector<float> crop = crop_rgb(img, bcx, bcy, side);
  std::vector<float> cond(3), ray(2 * kFeat * kFeat);
  fsb::compute_condition_info(bcx, bcy, side, focal, focal, ccx, ccy, cond.data());
  fsb::compute_ray_cond(bcx, bcy, side, focal, focal, ccx, ccy, ray.data());

  std::vector<float> token(kTokenDim);
  try {
    const std::array<int64_t, 4> img_shape{1, 3, kCrop, kCrop};
    Ort::Value in = Ort::Value::CreateTensor<float>(m.mem, crop.data(), crop.size(), img_shape.data(), 4);
    const char* bb_in[] = {"image"};
    const char* bb_out[] = {"features"};
    auto feat = m.backbone->Run(Ort::RunOptions{nullptr}, bb_in, &in, 1, bb_out, 1);

    const std::array<int64_t, 2> cond_shape{1, 3};
    const std::array<int64_t, 4> ray_shape{1, 2, kFeat, kFeat};
    Ort::Value dec_in[] = {std::move(feat[0]),
                           Ort::Value::CreateTensor<float>(m.mem, cond.data(), cond.size(), cond_shape.data(), 2),
                           Ort::Value::CreateTensor<float>(m.mem, ray.data(), ray.size(), ray_shape.data(), 4)};
    const char* dec_in_names[] = {"features", "condition_info", "ray_cond"};
    const char* dec_out[] = {"pose_token"};
    auto tok = m.decoder->Run(Ort::RunOptions{nullptr}, dec_in_names, dec_in, 3, dec_out, 1);
    std::memcpy(token.data(), tok[0].GetTensorData<float>(), token.size() * sizeof(float));
  } catch (const std::exception& e) {
    return std::unexpected(make_error(Errc::invalid_argument, std::string("SAM 3D Body inference failed: ") + e.what()));
  }

  const std::vector<float> raw = m.mhr_head.run(token.data());
  const std::vector<float> cam = m.cam_head.run(token.data());

  // Head output → MHR model parameters (as upstream's plain path, fast_sam_3dbody.cpp run_body_model).
  float g_rot[3];
  fsb::rot6d_to_euler(raw.data(), g_rot);
  float body_euler[133] = {};
  fsb::compact_cont_to_body_params(raw.data() + kBody, body_euler);
  fsb::ModelParams204 mp = fsb::build_model_params(g_rot, body_euler);
  fsb::apply_hand_pose(mp.data, raw.data() + kHand, m.lbs->hand_pose_mean, m.lbs->hand_pose_comps,
                       m.lbs->hand_joint_idxs_left, m.lbs->hand_joint_idxs_right);
  if (m.lbs->scale_mean && m.lbs->scale_comps) {
    const int ns = m.lbs->n_scale_out, npc = m.lbs->n_scale_pc;
    for (int j = 0; j < ns; ++j) mp.data[136 + j] = m.lbs->scale_mean[j];
    for (int k = 0; k < npc; ++k)
      for (int j = 0; j < ns; ++j) mp.data[136 + j] += raw[kScale + k] * m.lbs->scale_comps[k * ns + j];
  }

  std::vector<float> verts(static_cast<size_t>(m.lbs->n_verts) * 3), joints(static_cast<size_t>(kMhrJoints) * 3);
  if (!mhr_lbs_compute(m.lbs, mp.data, raw.data() + kShape, raw.data() + kFace, verts.data(), joints.data(), nullptr))
    return std::unexpected(make_error(Errc::invalid_argument, "MHR body model failed"));

  // Camera head [s, tx, ty] → translation (upstream body_cam_t).
  const float s = -cam[0] * side + 1e-8f;
  const Vec3 cam_t{cam[1] + 2 * (bcx - ccx) / s, -cam[2] + 2 * (bcy - ccy) / s, 2 * focal / s};

  Body3D out{};
  out.cam_t = cam_t;
  out.focal_px = focal;
  const int nv = m.lbs->n_verts;
  for (const auto& e : m.kp_map) {
    const float* src = static_cast<int>(e.col) < nv ? &verts[e.col * 3] : &joints[(e.col - nv) * 3];
    out.kp[e.row].x += src[0] * e.val;
    out.kp[e.row].y += src[1] * e.val;
    out.kp[e.row].z += src[2] * e.val;
  }
  for (auto& k : out.kp) k = {k.x + cam_t.x, k.y + cam_t.y, k.z + cam_t.z};
  for (const auto& k : out.kp)
    if (!std::isfinite(k.x) || !std::isfinite(k.y) || !std::isfinite(k.z))
      return std::unexpected(make_error(Errc::invalid_argument, "SAM 3D Body produced non-finite keypoints"));
  return out;
}

}  // namespace chaos
