#include "solve/refine.h"

#include "solve/kinematics.h"

#include <ceres/ceres.h>
#include <ceres/rotation.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>

namespace chaos {
namespace {

constexpr double kDeg = std::numbers::pi / 180;

// What one unit of each residual means (from the design trial).
constexpr double kPixelUnit = 0.015;  // of the box side
constexpr double kCauchy = 1.5;       // in pixel units: farther 2D joints count as outliers
constexpr double kPullRot = 8 * kDeg, kPullRoot = 0.05;
constexpr double kSmoothRot = 1 * kDeg, kSmoothRoot = 0.005, kSmoothCam = 0.02;  // second differences, per frame²
constexpr double kPlant = 0.01;
constexpr int kMaxIterations = 30;
constexpr double kMinDepth = 0.1;

// Unknowns of one frame: a rotation change per bone (rotation vector, applied after the local rotation), then a root offset.
constexpr int kRootAt = 3 * kBoneCount;
constexpr int kUnknowns = kRootAt + 3;
using Change = std::array<double, kUnknowns>;
using Offset3 = std::array<double, 3>;

double unit_of(int i, double rot, double root) { return i < kRootAt ? rot : root; }

template <class T>
using Heads = std::array<std::array<T, 3>, kBoneCount>;

// Joint positions of frame f after the change d.
template <class T>
Heads<T> changed_joints(const BodyAnim& a, std::size_t f, const T* d) {
  Heads<T> p;
  std::array<std::array<T, 4>, kBoneCount> world;
  for (int b = 0; b < kBoneCount; ++b) {
    const Quat q = a.local[f][b];
    const T base[4] = {T(q.w), T(q.x), T(q.y), T(q.z)};
    T turn[4], local[4];
    ceres::AngleAxisToQuaternion(d + 3 * b, turn);
    ceres::QuaternionProduct(base, turn, local);
    const int parent = kBoneParents[b];
    if (parent < 0) {
      std::copy_n(local, 4, world[b].begin());
      p[b] = {T(a.root[f].x) + d[kRootAt], T(a.root[f].y) + d[kRootAt + 1], T(a.root[f].z) + d[kRootAt + 2]};
      continue;
    }
    ceres::QuaternionProduct(world[parent].data(), local, world[b].data());
    const Vec3 o = a.skel.offsets[b];
    const T offset[3] = {T(o.x), T(o.y), T(o.z)};
    T moved[3];
    ceres::UnitQuaternionRotatePoint(world[parent].data(), offset, moved);
    for (int i = 0; i < 3; ++i) p[b][i] = p[parent][i] + moved[i];
  }
  return p;
}

// A seen 2D joint against the projected one.
struct SeenResidual {
  const BodyAnim& anim;
  std::size_t frame;
  Camera cam;
  int bone;
  SeenJoint seen;
  double unit_px;

  template <class T>
  bool operator()(const T* d, const T* t, T* r) const {
    const auto p = changed_joints(anim, frame, d)[bone];
    const T z = t[2] - p[2];
    if (z < T(kMinDepth)) return false;
    const double w = seen.score / unit_px;
    r[0] = (cam.f * (p[0] + t[0]) / z + cam.cx - static_cast<double>(seen.u)) * w;
    r[1] = (cam.f * (t[1] - p[1]) / z + cam.cy - static_cast<double>(seen.v)) * w;
    return true;
  }
};

// A planted ankle stays where foot lock put it.
struct PlantResidual {
  const BodyAnim& anim;
  std::size_t frame;
  int bone;
  Vec3 at;

  template <class T>
  bool operator()(const T* d, T* r) const {
    const auto p = changed_joints(anim, frame, d)[bone];
    const double to[3] = {at.x, at.y, at.z};
    for (int i = 0; i < 3; ++i) r[i] = (p[i] - to[i]) / kPlant;
    return true;
  }
};

struct PullResidual {
  template <class T>
  bool operator()(const T* d, T* r) const {
    for (int i = 0; i < kUnknowns; ++i) r[i] = d[i] / unit_of(i, kPullRot, kPullRoot);
    return true;
  }
};

// The change itself is smooth, so real fast motion is kept.
struct SmoothResidual {
  template <class T>
  bool operator()(const T* a, const T* b, const T* c, T* r) const {
    for (int i = 0; i < kUnknowns; ++i) r[i] = (a[i] - 2.0 * b[i] + c[i]) / unit_of(i, kSmoothRot, kSmoothRoot);
    return true;
  }
};

struct SmoothCamera {
  template <class T>
  bool operator()(const T* a, const T* b, const T* c, T* r) const {
    for (int i = 0; i < 3; ++i) r[i] = (a[i] - 2.0 * b[i] + c[i]) / kSmoothCam;
    return true;
  }
};

class HookCallback : public ceres::IterationCallback {
 public:
  explicit HookCallback(const SolveHooks& h) : h_(h) {}
  ceres::CallbackReturnType operator()(const ceres::IterationSummary& s) override {
    if (h_.cancel && *h_.cancel) return ceres::SOLVER_ABORT;
    if (h_.fraction) *h_.fraction = h_.from + (h_.to - h_.from) * static_cast<float>(s.iteration) / (kMaxIterations + 1);
    return ceres::SOLVER_CONTINUE;
  }

 private:
  const SolveHooks& h_;
};

// One piece's unknowns, by position in the piece.
struct Unknowns {
  std::vector<Change> change;
  std::vector<Offset3> cam;
};

// Camera offsets of the current pose; frames where it cannot be found take their neighbour's. False when none can.
bool start_camera(const BodyAnim& a, const Camera& cam, std::span<const FrameView> views, FrameRange r, std::vector<Offset3>& out) {
  std::optional<Offset3> last;
  std::size_t waiting = 0;  // leading frames with no offset yet
  for (std::size_t f = r.first; f <= r.last; ++f) {
    if (views[f].box_side > 0)
      if (const auto t = fit_translation(cam, forward_kinematics(a.skel, a.root[f], a.local[f]), views[f])) {
        if (!last) waiting = f - r.first;
        last = Offset3{t->x, t->y, t->z};
      }
    out.push_back(last.value_or(Offset3{}));
  }
  if (!last) return false;
  std::fill_n(out.begin(), waiting, out[waiting]);
  return true;
}

void add_seen(ceres::Problem& p, const BodyAnim& a, const Camera& cam, const FrameView& v, std::size_t f, Change& d, Offset3& t) {
  if (!(v.box_side > 0)) return;
  for (std::size_t i = 0; i < v.joints.size(); ++i)
    if (v.joints[i].score > 0)
      p.AddResidualBlock(new ceres::AutoDiffCostFunction<SeenResidual, 2, kUnknowns, 3>(
                             new SeenResidual{a, f, cam, kScoredBones[i], v.joints[i], kPixelUnit * v.box_side}),
                         new ceres::CauchyLoss(kCauchy), d.data(), t.data());
}

void add_plants(ceres::Problem& p, const BodyAnim& a, std::uint8_t planted, std::size_t f, Change& d) {
  if (!planted) return;
  const auto joints = forward_kinematics(a.skel, a.root[f], a.local[f]);
  for (int s = 0; s < 2; ++s) {
    const int bone = s ? RightFoot : LeftFoot;
    if (planted & (1u << s))
      p.AddResidualBlock(new ceres::AutoDiffCostFunction<PlantResidual, 3, kUnknowns>(new PlantResidual{a, f, bone, joints[bone]}),
                         nullptr, d.data());
  }
}

void add_smoothness(ceres::Problem& p, Unknowns& x) {
  for (std::size_t k = 2; k < x.change.size(); ++k) {
    p.AddResidualBlock(new ceres::AutoDiffCostFunction<SmoothResidual, kUnknowns, kUnknowns, kUnknowns, kUnknowns>(new SmoothResidual),
                       nullptr, x.change[k - 2].data(), x.change[k - 1].data(), x.change[k].data());
    p.AddResidualBlock(new ceres::AutoDiffCostFunction<SmoothCamera, 3, 3, 3, 3>(new SmoothCamera), nullptr, x.cam[k - 2].data(),
                       x.cam[k - 1].data(), x.cam[k].data());
  }
}

Result<void> run(ceres::Problem& problem, const SolveHooks& hooks) {
  HookCallback callback(hooks);
  ceres::Solver::Options o;
  o.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  o.sparse_linear_algebra_library_type = ceres::EIGEN_SPARSE;
  o.num_threads = 1;  // threads change the order of sums, and so the last bits
  o.max_num_iterations = kMaxIterations;
  o.logging_type = ceres::SILENT;
  o.callbacks.push_back(&callback);
  ceres::Solver::Summary s;
  ceres::Solve(o, &problem, &s);
  if (hooks.cancel && *hooks.cancel) return std::unexpected(make_error(Errc::cancelled, "bake cancelled"));
  if (!s.IsSolutionUsable()) return std::unexpected(make_error(Errc::invalid_argument, "the solver failed: " + s.message));
  return {};
}

BodyAnim changed_frames(const BodyAnim& a, FrameRange r, const std::vector<Change>& change) {
  BodyAnim out;
  out.rate_hz = a.rate_hz;
  out.skel = a.skel;
  for (std::size_t f = r.first; f <= r.last; ++f) {
    const Change& d = change[f - r.first];
    auto local = a.local[f];
    for (int b = 0; b < kBoneCount; ++b) {
      double q[4];
      ceres::AngleAxisToQuaternion(&d[3 * static_cast<std::size_t>(b)], q);
      local[b] = normalize(local[b] * Quat{static_cast<float>(q[0]), static_cast<float>(q[1]), static_cast<float>(q[2]), static_cast<float>(q[3])});
    }
    out.local.push_back(local);
    out.confidence.push_back(a.confidence[f]);
    out.root.push_back(a.root[f] + Vec3{static_cast<float>(d[kRootAt]), static_cast<float>(d[kRootAt + 1]), static_cast<float>(d[kRootAt + 2])});
  }
  return out;
}

Result<BodyAnim> refine_piece(const BodyAnim& a, const Contacts& contacts, const Camera& cam, std::span<const FrameView> views,
                              FrameRange r, const SolveHooks& hooks) {
  Unknowns x;
  x.change.resize(r.size());
  if (!start_camera(a, cam, views, r, x.cam)) return changed_frames(a, r, x.change);  // nobody here: nothing to move to
  ceres::Problem problem;
  for (std::size_t f = r.first; f <= r.last; ++f) {
    Change& d = x.change[f - r.first];
    add_seen(problem, a, cam, views[f], f, d, x.cam[f - r.first]);
    add_plants(problem, a, contacts[f], f, d);
    problem.AddResidualBlock(new ceres::AutoDiffCostFunction<PullResidual, kUnknowns, kUnknowns>(new PullResidual), nullptr, d.data());
  }
  add_smoothness(problem, x);
  if (auto ok = run(problem, hooks); !ok) return std::unexpected(ok.error());
  return changed_frames(a, r, x.change);
}

Quat mix(Quat a, Quat b, float u) {
  if (a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z < 0) b = {-b.w, -b.x, -b.y, -b.z};
  return normalize(Quat{a.w + (b.w - a.w) * u, a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u, a.z + (b.z - a.z) * u});
}

// Appends `next`, whose first `overlap` frames are the last ones of `out`, fading from one to the other.
void append_blended(BodyAnim& out, const BodyAnim& next, std::size_t overlap) {
  const std::size_t base = out.local.size() - overlap;
  for (std::size_t i = 0; i < overlap; ++i) {
    const float u = static_cast<float>(i + 1) / static_cast<float>(overlap + 1);
    for (int b = 0; b < kBoneCount; ++b) out.local[base + i][b] = mix(out.local[base + i][b], next.local[i][b], u);
    out.root[base + i] = out.root[base + i] * (1 - u) + next.root[i] * u;
  }
  const auto from = static_cast<std::ptrdiff_t>(overlap);
  out.local.insert(out.local.end(), next.local.begin() + from, next.local.end());
  out.root.insert(out.root.end(), next.root.begin() + from, next.root.end());
  out.confidence.insert(out.confidence.end(), next.confidence.begin() + from, next.confidence.end());
}

}  // namespace

std::vector<FrameRange> refine_pieces(FrameRange shot) {
  std::vector<FrameRange> out;
  for (std::size_t first = shot.first;; first += kPieceFrames - kPieceOverlap) {
    out.push_back({first, std::min(first + kPieceFrames - 1, shot.last)});
    if (out.back().last == shot.last) return out;
  }
}

Result<BodyAnim> refine_shot(const BodyAnim& anim, const Contacts& contacts, const Camera& cam,
                             std::span<const FrameView> views, FrameRange shot, const SolveHooks& hooks) {
  if (hooks.cancel && *hooks.cancel) return std::unexpected(make_error(Errc::cancelled, "bake cancelled"));
  if (shot.last < shot.first || shot.last >= anim.local.size() || views.size() != anim.local.size() || contacts.size() != anim.local.size())
    return std::unexpected(make_error(Errc::invalid_argument, "refine: the shot is outside the clip"));
  if (std::none_of(views.begin() + static_cast<std::ptrdiff_t>(shot.first), views.begin() + static_cast<std::ptrdiff_t>(shot.last) + 1,
                   [](const FrameView& v) { return v.box_side > 0; }))
    return std::unexpected(make_error(Errc::invalid_argument, "the subject is not seen"));
  const auto pieces = refine_pieces(shot);
  std::optional<BodyAnim> out;
  for (std::size_t i = 0; i < pieces.size(); ++i) {
    SolveHooks share = hooks;
    share.from = hooks.from + (hooks.to - hooks.from) * static_cast<float>(i) / static_cast<float>(pieces.size());
    share.to = hooks.from + (hooks.to - hooks.from) * static_cast<float>(i + 1) / static_cast<float>(pieces.size());
    auto piece = refine_piece(anim, contacts, cam, views, pieces[i], share);
    if (!piece) return std::unexpected(piece.error());
    if (out) append_blended(*out, *piece, kPieceOverlap);
    else out = std::move(*piece);
  }
  if (hooks.fraction) *hooks.fraction = hooks.to;
  clamp_to_limits(*out);
  return std::move(*out);
}

}  // namespace chaos
