#include "solve/camera.h"

#include <algorithm>
#include <cmath>

namespace chaos {
namespace {

constexpr float kFitScore = 0.6f;
constexpr int kMinPoints = 50;
constexpr double kMinDepth = 0.2;  // metres

using Row = std::array<double, 4>;

// Gauss–Jordan on a 3×3 positive definite system with its right-hand side in column 3.
void solve3(std::array<Row, 3>& m) {
  for (int i = 0; i < 3; ++i) {
    const double d = m[i][i];
    for (double& x : m[i]) x /= d;
    for (int r = 0; r < 3; ++r) {
      if (r == i) continue;
      const double g = m[r][i];
      for (int c = 0; c < 4; ++c) m[r][c] -= g * m[i][c];
    }
  }
}

// Depth from how large the seen joints look against how far apart they are; x and y put their centre in place.
std::array<double, 3> first_guess(const Camera& cam, std::span<const Vec3, kBoneCount> joints, const FrameView& view) {
  double n = 0, x = 0, y = 0, z = 0, u = 0, v = 0;
  for (size_t i = 0; i < view.joints.size(); ++i) {
    if (view.joints[i].score <= 0) continue;
    const Vec3 p = joints[kScoredBones[i]];
    n += 1, x += p.x, y -= p.y, z -= p.z, u += view.joints[i].u, v += view.joints[i].v;
  }
  x /= n, y /= n, z /= n, u /= n, v /= n;
  double world = 0, image = 0;
  for (size_t i = 0; i < view.joints.size(); ++i) {
    if (view.joints[i].score <= 0) continue;
    const Vec3 p = joints[kScoredBones[i]];
    world += (p.x - x) * (p.x - x) + (-p.y - y) * (-p.y - y);
    image += (view.joints[i].u - u) * (view.joints[i].u - u) + (view.joints[i].v - v) * (view.joints[i].v - v);
  }
  const double depth = image > 1e-9 ? std::clamp(cam.f * std::sqrt(world / image), 0.5, 100.0) : 3.0;
  return {(u - cam.cx) * depth / cam.f - x, (v - cam.cy) * depth / cam.f - y, depth - z};
}

}  // namespace

Result<Camera> fit_camera(std::span<const std::optional<Pose2D>> track) {
  struct Pair {
    double a, b, u, v;  // x/z, y/z, pixel
  };
  std::vector<Pair> pairs;
  Pair mean{};
  for (const auto& p : track) {
    if (!p || !p->has_3d) continue;
    for (int j = 0; j < kHalpeCount; ++j) {
      if (kHalpeToMhr[j] < 0 || p->kp[j].score < kFitScore) continue;
      const Vec3 q = p->kp3d[kHalpeToMhr[j]];
      if (!(q.z > kMinDepth)) continue;
      pairs.push_back({q.x / q.z, q.y / q.z, p->kp[j].x, p->kp[j].y});
      mean.a += pairs.back().a, mean.b += pairs.back().b, mean.u += pairs.back().u, mean.v += pairs.back().v;
    }
  }
  const auto fail = [] { return std::unexpected(make_error(Errc::invalid_argument, "too few points to find the camera")); };
  if (pairs.size() < static_cast<size_t>(kMinPoints)) return fail();
  const double n = static_cast<double>(pairs.size());
  mean = {mean.a / n, mean.b / n, mean.u / n, mean.v / n};
  double num = 0, den = 0;
  for (const Pair& p : pairs) {
    num += (p.a - mean.a) * (p.u - mean.u) + (p.b - mean.b) * (p.v - mean.v);
    den += (p.a - mean.a) * (p.a - mean.a) + (p.b - mean.b) * (p.b - mean.b);
  }
  const double f = num / den;
  if (!std::isfinite(f) || f <= 0) return fail();
  return Camera{f, mean.u - f * mean.a, mean.v - f * mean.b};
}

std::array<double, 2> project(const Camera& cam, Vec3 w, Vec3 t) {
  const double z = std::max(kMinDepth, static_cast<double>(t.z) - w.z);
  return {cam.f * (static_cast<double>(w.x) + t.x) / z + cam.cx, cam.f * (static_cast<double>(t.y) - w.y) / z + cam.cy};
}

std::optional<Vec3> fit_translation(const Camera& cam, std::span<const Vec3, kBoneCount> joints, const FrameView& view) {
  if (std::ranges::count_if(view.joints, [](const SeenJoint& s) { return s.score > 0; }) < 4) return std::nullopt;
  std::array<double, 3> t = first_guess(cam, joints, view);
  for (int it = 0; it < 30; ++it) {
    std::array<Row, 3> h{};
    for (size_t i = 0; i < view.joints.size(); ++i) {
      const SeenJoint& s = view.joints[i];
      if (s.score <= 0) continue;
      const Vec3 p = joints[kScoredBones[i]];
      const double x = p.x + t[0], y = t[1] - p.y, z = std::max(kMinDepth, t[2] - p.z);
      const std::array<double, 2> e{cam.f * x / z + cam.cx - s.u, cam.f * y / z + cam.cy - s.v};
      const double jac[2][3] = {{cam.f / z, 0, -cam.f * x / (z * z)}, {0, cam.f / z, -cam.f * y / (z * z)}};
      for (int r = 0; r < 2; ++r)
        for (int a = 0; a < 3; ++a) {
          for (int b = 0; b < 3; ++b) h[a][b] += s.score * jac[r][a] * jac[r][b];
          h[a][3] -= s.score * jac[r][a] * e[r];
        }
    }
    for (int a = 0; a < 3; ++a) h[a][a] = h[a][a] * 1.0001 + 1e-9;
    solve3(h);
    double step = 0;
    for (int a = 0; a < 3; ++a) t[a] += h[a][3], step = std::max(step, std::fabs(h[a][3]));
    t[2] = std::max(t[2], kMinDepth);
    if (step < 1e-7) break;
  }
  if (!std::isfinite(t[0] + t[1] + t[2])) return std::nullopt;
  return Vec3{static_cast<float>(t[0]), static_cast<float>(t[1]), static_cast<float>(t[2])};
}

}  // namespace chaos
