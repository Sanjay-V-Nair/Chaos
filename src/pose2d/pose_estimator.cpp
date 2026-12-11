#include "pose2d/pose_estimator.h"

#include "core/log.h"
#include "pose2d/preprocess.h"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>

namespace chaos {
namespace {

std::unexpected<Error> ort_fail(const std::string& what, const std::exception& e) {
  return std::unexpected(make_error(Errc::invalid_argument, what + ": " + e.what()));
}

Ort::Value tensor(const Ort::MemoryInfo& mem, std::vector<float>& data, const std::array<int64_t, 4>& shape) {
  return Ort::Value::CreateTensor<float>(mem, data.data(), data.size(), shape.data(), shape.size());
}

// Reads element i of an integer or float tensor as a number.
double element(const Ort::Value& v, size_t i) {
  switch (v.GetTensorTypeAndShapeInfo().GetElementType()) {
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_INT64: return static_cast<double>(v.GetTensorData<int64_t>()[i]);
    case ONNX_TENSOR_ELEMENT_DATA_TYPE_INT32: return v.GetTensorData<int32_t>()[i];
    default: return v.GetTensorData<float>()[i];
  }
}

}  // namespace

struct PoseEstimator::Impl {
  Ort::Env env{ORT_LOGGING_LEVEL_ERROR, "chaos"};
  Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  std::unique_ptr<Ort::Session> detector;
  std::unique_ptr<Ort::Session> pose;
};

PoseEstimator::~PoseEstimator() = default;

Result<bool> load_with_cpu_fallback(bool want_coreml, const std::function<void(bool coreml)>& load) {
  if (want_coreml) {
    try {
      load(true);
      return true;
    } catch (const std::exception& e) {
      log(LogLevel::warn, std::string("CoreML failed, running pose models on CPU: ") + e.what());
    }
  }
  try {
    load(false);
    return false;
  } catch (const std::exception& e) {
    return std::unexpected(make_error(Errc::invalid_argument, e.what()));
  }
}

Result<std::unique_ptr<PoseEstimator>> PoseEstimator::create(const PoseModelPaths& paths, PoseOptions opt) {
  for (const auto& p : {paths.detector, paths.pose}) {
    std::error_code ec;
    if (!std::filesystem::is_regular_file(p, ec))
      return std::unexpected(make_error(Errc::io, "model file missing: '" + p.string() + "'"));
  }

  std::unique_ptr<PoseEstimator> est(new PoseEstimator());
  est->opt_ = opt;
  auto used = load_with_cpu_fallback(opt.coreml, [&](bool coreml) {
    if (!est->impl_) est->impl_ = std::make_unique<Impl>();  // Ort::Env can throw too
    Impl& m = *est->impl_;
    Ort::SessionOptions so;
    so.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    so.SetIntraOpNumThreads(coreml ? 0 : 1);  // 1 thread on CPU: bit-identical runs
    so.SetInterOpNumThreads(1);
    if (coreml) so.AppendExecutionProvider("CoreML", {{"ModelFormat", "MLProgram"}});
    m.detector = std::make_unique<Ort::Session>(m.env, paths.detector.c_str(), so);
    m.pose = std::make_unique<Ort::Session>(m.env, paths.pose.c_str(), so);
  });
  if (!used) return std::unexpected(make_error(Errc::invalid_argument, "cannot load pose models: " + used.error().message));
  est->coreml_ = *used;
  return est;
}

Result<FrameDetections> PoseEstimator::detect(ImageView img) {
  if (!img.rgb || img.width <= 0 || img.height <= 0)
    return std::unexpected(make_error(Errc::invalid_argument, "empty image"));
  FrameDetections out;
  try {
    Impl& m = *impl_;
    const char* in_name[] = {"input"};

    Letterbox lb = letterbox_bgr(img);
    Ort::Value det_in = tensor(m.mem, lb.chw, {1, 3, kDetectorSize, kDetectorSize});
    const char* det_out_names[] = {"dets", "labels"};
    auto det_out = m.detector->Run(Ort::RunOptions{nullptr}, in_name, &det_in, 1, det_out_names, 2);
    const auto shape = det_out[0].GetTensorTypeAndShapeInfo().GetShape();  // [1, N, 5]
    const size_t n = shape.size() == 3 ? static_cast<size_t>(shape[1]) : 0;
    const float* dets = det_out[0].GetTensorData<float>();

    for (size_t i = 0; i < n; ++i) {
      const float* d = dets + i * 5;
      if (element(det_out[1], i) != 0 || d[4] < opt_.min_box_score) continue;  // label 0 = person
      auto p = pose_in_box(img, {d[0] / lb.ratio, d[1] / lb.ratio, d[2] / lb.ratio, d[3] / lb.ratio});
      if (!p) return std::unexpected(p.error());
      p->box_score = d[4];
      out.push_back(*p);
    }
  } catch (const std::exception& e) {
    return ort_fail("pose inference failed", e);
  }
  std::stable_sort(out.begin(), out.end(), [](const Pose2D& a, const Pose2D& b) { return a.box_score > b.box_score; });
  return out;
}

Result<Pose2D> PoseEstimator::pose_in_box(ImageView img, const std::array<float, 4>& b) {
  if (!img.rgb || img.width <= 0 || img.height <= 0)
    return std::unexpected(make_error(Errc::invalid_argument, "empty image"));
  Pose2D p{};
  p.box = b;
  try {
    Impl& m = *impl_;
    const char* in_name[] = {"input"};
    const char* pose_out_names[] = {"simcc_x", "simcc_y"};
    const CropBox box = crop_box(p.box);
    std::vector<float> crop = affine_crop_rgb(img, box);
    Ort::Value pose_in = tensor(m.mem, crop, {1, 3, kPoseHeight, kPoseWidth});
    auto pose_out = m.pose->Run(Ort::RunOptions{nullptr}, in_name, &pose_in, 1, pose_out_names, 2);
    std::span<const float> sx(pose_out[0].GetTensorData<float>(), static_cast<size_t>(kHalpeCount) * kSimccX);
    std::span<const float> sy(pose_out[1].GetTensorData<float>(), static_cast<size_t>(kHalpeCount) * kSimccY);
    p.kp = decode_simcc(sx, sy, box);
  } catch (const std::exception& e) {
    return ort_fail("pose inference failed", e);
  }
  return p;
}

}  // namespace chaos
