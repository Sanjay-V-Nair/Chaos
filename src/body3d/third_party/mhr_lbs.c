// Vendored from AmmarkoV/SAM3DBody-cpp @ 873367622bc37da3ad57371758401c9ce1010287 (MIT, (c) 2026 Ammar Qammaz).
// Only the MHR body-model parts are kept; see LICENSE.SAM3DBody-cpp in this folder.
#include "mhr_lbs.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* ============================================================================
 * MHR Linear Blend Skinning — native C implementation
 *
 * Replicates body_model.pt forward pass:
 *   blend_shape → parameter_transform → local_skeleton → FK → LBS
 *
 * All quaternions stored XYZW throughout.
 * ============================================================================ */

#define MHR_LBS_MAGIC   0x4C425300u  /* 'LBS\0' */
#define MHR_LBS_VERSION 3u  /* v3 appends hand_pose_mean[54] + hand_pose_comps[54×54]
                                + hand_joint_idxs_left[27] + hand_joint_idxs_right[27] */
#define MHR_LN2         0.693147180559945f

/* ── static quaternion / vector helpers ──────────────────────────────────── */

/* Hamilton product r = a * b  (XYZW storage: [x, y, z, w]).
 *
 * Rotation semantics: when you rotate a vector v with quaternion q,
 * the result is q*v*q^{-1}.  For a composed quaternion r = a*b:
 *   r*v*r^{-1} = a*(b*v*b^{-1})*a^{-1}
 * meaning b's rotation is applied FIRST to v, then a's.
 * Equivalently, the rotation matrix for r is R_a @ R_b.
 *
 * Usage patterns:
 *   mhr_qmul(g_q, parent_q, child_q)  →  R_global = R_parent @ R_child  (FK)
 *   mhr_qmul(q_local, pre_q, euler_q) →  R_local  = R_pre    @ R_euler  (Step 3)
 *   mhr_qmul(skin_q,  g_q,   ib_q)   →  R_skin   = R_global @ R_inv_bind (Step 5)
 */
static void mhr_qmul(float *r, const float *a, const float *b)
{
    r[0] = b[0]*a[3] + b[3]*a[0] + b[2]*a[1] - b[1]*a[2];
    r[1] = b[1]*a[3] - b[2]*a[0] + b[3]*a[1] + b[0]*a[2];
    r[2] = b[2]*a[3] + b[1]*a[0] - b[0]*a[1] + b[3]*a[2];
    r[3] = b[3]*a[3] - b[0]*a[0] - b[1]*a[1] - b[2]*a[2];
}

/* Rotate vector v by unit quaternion q (XYZW): computes q*v*q^{-1}. */
static void mhr_qrot(float *out, const float *q, const float *v)
{
    float qx=q[0], qy=q[1], qz=q[2], qw=q[3];
    float vx=v[0], vy=v[1], vz=v[2];
    float tx = 2.f*(qy*vz - qz*vy);
    float ty = 2.f*(qz*vx - qx*vz);
    float tz = 2.f*(qx*vy - qy*vx);
    out[0] = vx + qw*tx + (qy*tz - qz*ty);
    out[1] = vy + qw*ty + (qz*tx - qx*tz);
    out[2] = vz + qw*tz + (qx*ty - qy*tx);
}

/* Intrinsic XYZ Euler angles (radians) → unit quaternion (XYZW).
 *
 * PyMomentum local_skeleton convention: given joint euler params [ex, ey, ez],
 * the joint rotation matrix is R = Rz(ez) * Ry(ey) * Rx(ex)  — i.e., X applied
 * first to vectors, then Y, then Z.  This is "intrinsic XYZ" = "extrinsic ZYX".
 * See pymomentum/trs.py  rotmat_from_euler_xyz("xyz", angles).
 *
 * Quaternion form: q = qz * qy * qx
 *   because mhr_qmul(r,a,b) gives R_a @ R_b, so
 *   mhr_qmul(tmp, qz, qy)  → R_tmp = R_z @ R_y
 *   mhr_qmul(q,   tmp, qx) → R_q   = R_z @ R_y @ R_x  ✓
 *
 * The Euler angles (ex,ey,ez) arriving here are extracted by rot6d_to_euler
 * (preprocess.hpp) using the ZYX decomposition: ex=rx, ey=ry, ez=rz such that
 * R_original = Rz(rz)*Ry(ry)*Rx(rx).  They match what PyMomentum stores in
 * joint_params[3:6] after the parameter transform.
 */
static void mhr_euler_xyz_to_quat(float ex, float ey, float ez, float *q)
{
    float hx=ex*0.5f, hy=ey*0.5f, hz=ez*0.5f;
    float qx[4]={sinf(hx),0.f,     0.f,     cosf(hx)};
    float qy[4]={0.f,     sinf(hy),0.f,     cosf(hy)};
    float qz[4]={0.f,     0.f,     sinf(hz),cosf(hz)};
    float tmp[4];
    mhr_qmul(tmp, qz, qy);   /* R_tmp = Rz @ Ry */
    mhr_qmul(q,   tmp, qx);  /* R_q   = Rz @ Ry @ Rx  (PyMomentum XYZ intrinsic) */
}

/* ── loader / free ────────────────────────────────────────────────────────── */

struct MHR_LBS_Data *mhr_lbs_load(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { fprintf(stderr,"mhr_lbs_load: cannot open %s\n", path); return NULL; }

    unsigned int hdr[8];
    if (fread(hdr, sizeof(unsigned int), 8, f) != 8) {
        fprintf(stderr,"mhr_lbs_load: short header\n"); fclose(f); return NULL;
    }
    if (hdr[0] != MHR_LBS_MAGIC || (hdr[1] != 1u && hdr[1] != 2u && hdr[1] != MHR_LBS_VERSION)) {
        fprintf(stderr,"mhr_lbs_load: bad magic/version (got %u, expected 1, 2 or %u)\n",
                hdr[1], MHR_LBS_VERSION);
        fclose(f); return NULL;
    }
    unsigned int file_version = hdr[1];

    struct MHR_LBS_Data *d = (struct MHR_LBS_Data*)calloc(1, sizeof(*d));
    if (!d) { fclose(f); return NULL; }

    d->n_joints   = (int)hdr[2];
    d->n_skin     = (int)hdr[3];
    d->n_verts    = (int)hdr[4];
    d->n_shape_pc = (int)hdr[5];
    d->n_face_pc  = (int)hdr[6];
    d->pt_cols    = (int)hdr[7];
    d->pt_rows    = d->n_joints * 7;

    fprintf(stderr,"mhr_lbs: joints=%d skin=%d verts=%d shape_pc=%d face_pc=%d\n",
            d->n_joints, d->n_skin, d->n_verts, d->n_shape_pc, d->n_face_pc);

#define LBS_ALLOC_F(field, n) \
    d->field = (float*)malloc((size_t)(n)*sizeof(float)); if (!d->field) goto oom;
#define LBS_ALLOC_I(field, n) \
    d->field = (int*)malloc((size_t)(n)*sizeof(int));   if (!d->field) goto oom;
#define LBS_READ_F(field, n) \
    if (fread(d->field, sizeof(float), (size_t)(n), f) != (size_t)(n)) goto io_err;
#define LBS_READ_I(field, n) \
    if (fread(d->field, sizeof(int),   (size_t)(n), f) != (size_t)(n)) goto io_err;

    LBS_ALLOC_F(PT,                 (size_t)d->pt_rows * d->pt_cols)
    LBS_ALLOC_F(joint_offsets,      d->n_joints * 3)
    LBS_ALLOC_F(joint_prerotations, d->n_joints * 4)
    LBS_ALLOC_I(joint_parents,      d->n_joints)
    LBS_ALLOC_F(inv_bind_pose,      d->n_joints * 8)
    LBS_ALLOC_I(skin_joint_idx,     d->n_skin)
    LBS_ALLOC_F(skin_weights,       d->n_skin)
    LBS_ALLOC_I(skin_vert_idx,      d->n_skin)
    LBS_ALLOC_F(base_shape,         d->n_verts * 3)
    LBS_ALLOC_F(shape_vectors,      (size_t)d->n_shape_pc * d->n_verts * 3)
    LBS_ALLOC_F(face_vectors,       (size_t)d->n_face_pc  * d->n_verts * 3)

    LBS_READ_F(PT,                 (size_t)d->pt_rows * d->pt_cols)
    LBS_READ_F(joint_offsets,      d->n_joints * 3)
    LBS_READ_F(joint_prerotations, d->n_joints * 4)
    LBS_READ_I(joint_parents,      d->n_joints)
    LBS_READ_F(inv_bind_pose,      d->n_joints * 8)
    LBS_READ_I(skin_joint_idx,     d->n_skin)
    LBS_READ_F(skin_weights,       d->n_skin)
    LBS_READ_I(skin_vert_idx,      d->n_skin)
    LBS_READ_F(base_shape,         d->n_verts * 3)
    LBS_READ_F(shape_vectors,      (size_t)d->n_shape_pc * d->n_verts * 3)
    LBS_READ_F(face_vectors,       (size_t)d->n_face_pc  * d->n_verts * 3)

    /* version 2: scale PCA data (scale_mean [68], scale_comps [28×68]) */
    if (file_version >= 2u) {
        d->n_scale_pc  = 28;
        d->n_scale_out = 68;
        LBS_ALLOC_F(scale_mean,  d->n_scale_out)
        LBS_ALLOC_F(scale_comps, d->n_scale_pc * d->n_scale_out)
        LBS_READ_F(scale_mean,  d->n_scale_out)
        LBS_READ_F(scale_comps, d->n_scale_pc * d->n_scale_out)
        fprintf(stderr,"mhr_lbs: loaded scale PCA (mean[%d], comps[%dx%d])\n",
                d->n_scale_out, d->n_scale_pc, d->n_scale_out);
    }

    /* version 3: hand pose PCA + per-hand joint indices */
    if (file_version >= 3u) {
        d->n_hand_pca = 54;
        d->n_hand_out = 27;
        LBS_ALLOC_F(hand_pose_mean,  d->n_hand_pca)
        LBS_ALLOC_F(hand_pose_comps, d->n_hand_pca * d->n_hand_pca)
        LBS_ALLOC_I(hand_joint_idxs_left,  d->n_hand_out)
        LBS_ALLOC_I(hand_joint_idxs_right, d->n_hand_out)
        LBS_READ_F(hand_pose_mean,  d->n_hand_pca)
        LBS_READ_F(hand_pose_comps, d->n_hand_pca * d->n_hand_pca)
        LBS_READ_I(hand_joint_idxs_left,  d->n_hand_out)
        LBS_READ_I(hand_joint_idxs_right, d->n_hand_out)
        fprintf(stderr,"mhr_lbs: loaded hand PCA (mean[%d], comps[%dx%d]) + joint idxs L/R[%d]\n",
                d->n_hand_pca, d->n_hand_pca, d->n_hand_pca, d->n_hand_out);
    }

#undef LBS_ALLOC_F
#undef LBS_ALLOC_I
#undef LBS_READ_F
#undef LBS_READ_I

    fclose(f);
    fprintf(stderr,"mhr_lbs: loaded %s OK (version %u)\n", path, file_version);
    return d;

oom:
    fprintf(stderr,"mhr_lbs_load: out of memory\n");
    fclose(f); mhr_lbs_free(d); return NULL;
io_err:
    fprintf(stderr,"mhr_lbs_load: short read on %s\n", path);
    fclose(f); mhr_lbs_free(d); return NULL;
}

void mhr_lbs_free(struct MHR_LBS_Data *d)
{
    if (!d) return;
    free(d->PT);               free(d->joint_offsets);
    free(d->joint_prerotations); free(d->joint_parents);
    free(d->inv_bind_pose);    free(d->skin_joint_idx);
    free(d->skin_weights);     free(d->skin_vert_idx);
    free(d->base_shape);       free(d->shape_vectors);
    free(d->face_vectors);     free(d->scale_mean);
    free(d->scale_comps);
    free(d->hand_pose_mean);   free(d->hand_pose_comps);
    free(d->hand_joint_idxs_left); free(d->hand_joint_idxs_right);
    free(d->corr_sp1_row); free(d->corr_sp1_col); free(d->corr_sp1_val);
    free(d->corr_sp2_row); free(d->corr_sp2_col); free(d->corr_sp2_val);
    free(d->corr_sp2_rowptr);
    free(d);
}

/* ── correctives loader ──────────────────────────────────────────────────────
 *
 * correctives.bin format (all little-endian):
 *   uint32  magic    = 0x43524543
 *   uint32  version  = 1
 *   int32   n_joints, n_verts, n_feat, n_hidden, n_out, nnz1, nnz2
 *   int32   sp1_row[nnz1], sp1_col[nnz1], float sp1_val[nnz1]
 *   int32   sp2_row[nnz2], sp2_col[nnz2], float sp2_val[nnz2]
 */
#define MHR_CORR_MAGIC 0x43524543u

int mhr_correctives_load(struct MHR_LBS_Data *d, const char *path)
{
    if (!d || !path) return 0;
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "[corr] correctives.bin not found: %s\n", path);
        return 0;
    }

    unsigned int magic, ver;
    if (fread(&magic, 4, 1, f) != 1 || fread(&ver, 4, 1, f) != 1 ||
        magic != MHR_CORR_MAGIC || ver != 1u) {
        fprintf(stderr, "[corr] bad magic/version in %s\n", path);
        fclose(f); return 0;
    }

    int nj, nv, nfeat, nhid, nout, nnz1, nnz2;
    int hdr[7];
    if (fread(hdr, 4, 7, f) != 7) { fclose(f); return 0; }
    nj = hdr[0]; nv = hdr[1]; nfeat = hdr[2];
    nhid = hdr[3]; nout = hdr[4]; nnz1 = hdr[5]; nnz2 = hdr[6];

    if (nj != d->n_joints || nv != d->n_verts) {
        fprintf(stderr, "[corr] mismatch: file says nj=%d nv=%d, lbs has nj=%d nv=%d\n",
                nj, nv, d->n_joints, d->n_verts);
        fclose(f); return 0;
    }

#define CORR_ALLOC_I(field, n) \
    d->field = (int*)malloc((size_t)(n)*sizeof(int)); if (!d->field) goto oom;
#define CORR_ALLOC_F(field, n) \
    d->field = (float*)malloc((size_t)(n)*sizeof(float)); if (!d->field) goto oom;

    CORR_ALLOC_I(corr_sp1_row, nnz1) CORR_ALLOC_I(corr_sp1_col, nnz1)
    CORR_ALLOC_F(corr_sp1_val, nnz1)
    CORR_ALLOC_I(corr_sp2_row, nnz2) CORR_ALLOC_I(corr_sp2_col, nnz2)
    CORR_ALLOC_F(corr_sp2_val, nnz2)
#undef CORR_ALLOC_I
#undef CORR_ALLOC_F

    if (fread(d->corr_sp1_row, 4, nnz1, f) != (size_t)nnz1) goto read_err;
    if (fread(d->corr_sp1_col, 4, nnz1, f) != (size_t)nnz1) goto read_err;
    if (fread(d->corr_sp1_val, 4, nnz1, f) != (size_t)nnz1) goto read_err;
    if (fread(d->corr_sp2_row, 4, nnz2, f) != (size_t)nnz2) goto read_err;
    if (fread(d->corr_sp2_col, 4, nnz2, f) != (size_t)nnz2) goto read_err;
    if (fread(d->corr_sp2_val, 4, nnz2, f) != (size_t)nnz2) goto read_err;

    d->corr_n_feat   = nfeat;
    d->corr_n_hidden = nhid;
    d->corr_n_out    = nout;
    d->corr_nnz1     = nnz1;
    d->corr_nnz2     = nnz2;
    fclose(f);

    /* Build CSR row pointers for layer 2 — only valid if the entries are already
     * grouped by row (they are, as exported); otherwise leave it NULL and the
     * per-frame path keeps using the COO loop. */
    d->corr_sp2_rowptr = NULL;
    {
        int sorted = 1, k;
        for (k = 1; k < nnz2; k++)
            if (d->corr_sp2_row[k] < d->corr_sp2_row[k-1]) { sorted = 0; break; }
        if (sorted) {
            int *rp = (int*)calloc((size_t)nout + 1, sizeof(int));
            if (rp) {
                for (k = 0; k < nnz2; k++) rp[d->corr_sp2_row[k] + 1]++;
                for (k = 0; k < nout; k++) rp[k+1] += rp[k];
                d->corr_sp2_rowptr = rp;
            }
        }
    }
    fprintf(stderr, "[corr] loaded %s  nnz1=%d nnz2=%d\n", path, nnz1, nnz2);
    return 1;

read_err:
    fprintf(stderr, "[corr] read error in %s\n", path);
oom:
    free(d->corr_sp1_row); free(d->corr_sp1_col); free(d->corr_sp1_val);
    free(d->corr_sp2_row); free(d->corr_sp2_col); free(d->corr_sp2_val);
    free(d->corr_sp2_rowptr);
    d->corr_sp1_row = d->corr_sp1_col = NULL; d->corr_sp1_val = NULL;
    d->corr_sp2_row = d->corr_sp2_col = NULL; d->corr_sp2_val = NULL;
    d->corr_sp2_rowptr = NULL;
    fclose(f); return 0;
}

/* Compute pose-corrective 6D features from joint_params.
 * joint_params: [n_joints*7] (output of parameter transform)
 * Joints 2..n_joints-1 contribute; joints 0,1 are skipped (matches Python).
 * out_feat: [(n_joints-2)*6]
 * R = Rz(ez) @ Ry(ey) @ Rx(ex), 6D = first 2 columns, then subtract identity. */
static void mhr_compute_pose_features(const float *joint_params, int n_joints, float *out_feat)
{
    int feat_idx = 0;
    for (int j = 2; j < n_joints; j++) {
        float ex = joint_params[j*7 + 3];  /* rx */
        float ey = joint_params[j*7 + 4];  /* ry */
        float ez = joint_params[j*7 + 5];  /* rz */
        float cx = cosf(ex), sx = sinf(ex);
        float cy = cosf(ey), sy = sinf(ey);
        float cz = cosf(ez), sz = sinf(ez);
        /* col0 of R = Rz @ Ry @ Rx */
        out_feat[feat_idx + 0] = cz*cy       - 1.f;  /* R[0,0] − 1 */
        out_feat[feat_idx + 1] = sz*cy;               /* R[1,0]     */
        out_feat[feat_idx + 2] = -sy;                  /* R[2,0]     */
        /* col1 of R */
        out_feat[feat_idx + 3] = -sz*cx + cz*sy*sx;  /* R[0,1]     */
        out_feat[feat_idx + 4] = cz*cx + sz*sy*sx - 1.f; /* R[1,1] − 1 */
        out_feat[feat_idx + 5] = cy*sx;               /* R[2,1]     */
        feat_idx += 6;
    }
}

/* Sparse matrix-vector product: y += A(sparse COO) * x, then clip negatives (ReLU).
 * Accumulates into y (caller must zero-init). */
static void mhr_spmv_relu(const int *rows, const int *cols, const float *vals,
                           int nnz, const float *x, float *y)
{
    for (int k = 0; k < nnz; k++)
        y[rows[k]] += vals[k] * x[cols[k]];
    /* ReLU is applied outside since layer2 does NOT use it */
}

/* Apply pose correctives: adds corrective vertex offsets to unposed[nv*3] in-place.
 * Returns 0 if correctives not loaded (no-op). */
static int mhr_apply_correctives(const struct MHR_LBS_Data *d,
                                  const float *joint_params,
                                  float *unposed)
{
    if (!d->corr_sp1_row) return 0;  /* not loaded */

    int nfeat  = d->corr_n_feat;
    int nhid   = d->corr_n_hidden;
    int nout   = d->corr_n_out;
    int nnz1   = d->corr_nnz1;
    int nnz2   = d->corr_nnz2;

    float *feat   = (float*)calloc((size_t)nfeat, sizeof(float));
    float *hidden = (float*)calloc((size_t)nhid,  sizeof(float));
    float *out    = (float*)calloc((size_t)nout,  sizeof(float));
    if (!feat || !hidden || !out) { free(feat); free(hidden); free(out); return 0; }

    /* Feature extraction: euler angles of joints 2..N-1 → 6D centered */
    mhr_compute_pose_features(joint_params, d->n_joints, feat);

    /* Layer 1: sparse matmul → [nhid], then ReLU */
    mhr_spmv_relu(d->corr_sp1_row, d->corr_sp1_col, d->corr_sp1_val, nnz1, feat, hidden);
    for (int i = 0; i < nhid; i++) if (hidden[i] < 0.f) hidden[i] = 0.f;

    /* Layer 2: sparse matmul → [nout], no ReLU (linear output).  The CSR form
     * accumulates each row in a register, so the compiler can vectorise the
     * gather-multiply-add; the COO form's out[row[k]] += ... is a serial
     * read-modify-write it cannot.  Same arithmetic, same order within a row. */
    if (d->corr_sp2_rowptr) {
        const int   *rp  = d->corr_sp2_rowptr;
        const int   *col = d->corr_sp2_col;
        const float *val = d->corr_sp2_val;
        for (int i = 0; i < nout; i++) {
            float a = 0.f;
            for (int k = rp[i]; k < rp[i+1]; k++) a += val[k] * hidden[col[k]];
            unposed[i] += a;               /* fold the add into the same pass */
        }
    } else {
        mhr_spmv_relu(d->corr_sp2_row, d->corr_sp2_col, d->corr_sp2_val, nnz2, hidden, out);
        for (int i = 0; i < nout; i++) unposed[i] += out[i];
    }

    free(feat); free(hidden); free(out);
    return 1;
}

/* ── main per-frame compute ───────────────────────────────────────────────── */

/* Steps 2-5 of the LBS pipeline: the joint-only half (127 joints, no per-vertex
 * work).  Shared verbatim by mhr_lbs_compute() and mhr_lbs_compute_subset() so
 * the two cannot drift apart numerically.  All outputs are caller-allocated:
 *   joint_params [pt_rows]   g_t/skin_t [nj*3]   g_q/skin_q [nj*4]   g_s/skin_s [nj]
 * The caller applies the pose correctives with the returned joint_params. */
static int mhr_lbs_skeleton(const struct MHR_LBS_Data *d,
                            const float *model_params,
                            float *joint_params,
                            float *g_t, float *g_q, float *g_s,
                            float *skin_t, float *skin_q, float *skin_s)
{
    int nj  = d->n_joints;
    int npc = d->pt_cols;
    int npr = d->pt_rows;

    /* Step 2 — joint_params = PT [npr×npc] @ concat(model_params[204], zeros) */
    float *input_vec = (float*)calloc((size_t)npc, sizeof(float));
    if (!input_vec) return 0;
    memcpy(input_vec, model_params, (size_t)(npc < 204 ? npc : 204) * sizeof(float));

    for (int j = 0; j < npr; j++) {
        float acc = 0.f;
        const float *row = d->PT + (size_t)j * npc;
        for (int k = 0; k < npc; k++) acc += row[k] * input_vec[k];
        joint_params[j] = acc;
    }
    free(input_vec);

    /* Step 3 — local skeleton state per joint: (t_local, q_local, s_local)
     *
     * joint_params row j: [tx, ty, tz, rx, ry, rz, log2_scale]
     *   tx,ty,tz  are ADDITIVE offsets relative to joint_offsets[j] (rest-pose position).
     *   rx,ry,rz  are ZYX Euler angles (PyMomentum XYZ intrinsic: R = Rz(rz)*Ry(ry)*Rx(rx)).
     *   log2_scale is decoded as exp2(val) = 2^val.
     *
     * q_local[j] = joint_prerotations[j] * euler_to_quat(rx,ry,rz)
     *   joint_prerotations establishes each joint's rest-pose orientation.
     *   The pose quaternion (from Euler) is applied ON TOP via right-multiplication.
     *   R_local = R_pre @ R_euler  (pre-rotation first, then the driven pose).
     */
    float *t_local  = (float*)malloc((size_t)nj * 3 * sizeof(float));
    float *q_local  = (float*)malloc((size_t)nj * 4 * sizeof(float));
    float *s_local  = (float*)malloc((size_t)nj * sizeof(float));
    if (!t_local || !q_local || !s_local) { free(t_local); free(q_local); free(s_local); return 0; }

    for (int j = 0; j < nj; j++) {
        const float *jp  = joint_params + j * 7;
        const float *off = d->joint_offsets      + j * 3;
        const float *pre = d->joint_prerotations + j * 4;  /* XYZW */

        /* rest-pose offset + driven translation */
        t_local[j*3+0] = off[0] + jp[0];
        t_local[j*3+1] = off[1] + jp[1];
        t_local[j*3+2] = off[2] + jp[2];

        /* jp[3]=rx jp[4]=ry jp[5]=rz  →  q representing Rz(rz)*Ry(ry)*Rx(rx)
         * Then compose: q_local = pre * q_euler  so R_local = R_pre @ R_euler. */
        float q_euler[4];
        mhr_euler_xyz_to_quat(jp[3], jp[4], jp[5], q_euler);
        mhr_qmul(q_local + j*4, pre, q_euler);  /* R_local = R_pre @ R_euler */

        s_local[j] = expf(jp[6] * MHR_LN2);  /* exp2(log2_scale) */
    }

    /* Step 4 — FK chain: accumulate global TRS from root to leaves.
     *
     * joint_parents is sorted so that parent index < child index, meaning a
     * single forward pass is sufficient (no dependency ordering needed).
     *
     * For joint j with parent p:
     *   g_q[j] = g_q[p] * q_local[j]     → R_global[j] = R_global[p] @ R_local[j]
     *   g_t[j] = g_t[p] + g_s[p] * R_global[p] @ t_local[j]   (offset rotated by parent)
     *   g_s[j] = g_s[p] * s_local[j]
     *
     * For the root joint (parent < 0), global = local directly.
     */


    /* Check for NaN/Inf in local transforms */
    { int bad = 0;
      for(int j=0;j<nj;j++) {
          for(int c=0;c<4;c++) { if(!isfinite(q_local[j*4+c])) bad++; }
          if(!isfinite(s_local[j])) bad++;
      }
      if(bad) fprintf(stderr,"[LBS] WARNING: %d NaN/Inf in local transforms\n", bad);
    }

    for (int j = 0; j < nj; j++) {
        int p = d->joint_parents[j];
        if (p < 0) {
            /* root: global == local */
            memcpy(g_t + j*3, t_local + j*3, 3*sizeof(float));
            memcpy(g_q + j*4, q_local + j*4, 4*sizeof(float));
            g_s[j] = s_local[j];
        } else {
            g_s[j] = g_s[p] * s_local[j];
            /* g_q[j] = g_q[p] * q_local[j]  →  R_global[j] = R_parent @ R_local[j] */
            mhr_qmul(g_q + j*4, g_q + p*4, q_local + j*4);
            /* child offset rotated by parent global rotation, then scaled and added */
            float rt[3];
            mhr_qrot(rt, g_q + p*4, t_local + j*3);
            g_t[j*3+0] = g_t[p*3+0] + g_s[p] * rt[0];
            g_t[j*3+1] = g_t[p*3+1] + g_s[p] * rt[1];
            g_t[j*3+2] = g_t[p*3+2] + g_s[p] * rt[2];
        }
    }


    /* Step 5 — skin TRS = global(j) ∘ inv_bind(j)
     *
     * inv_bind_pose[j] is the inverse of the joint's bind-pose transform.
     * Composing global(j) with inv_bind(j) gives the net deformation applied
     * to a vertex skinned to joint j when it moves from rest to the current pose.
     *
     * inv_bind layout per joint (8 floats): [tx, ty, tz, qx, qy, qz, qw, scale]
     *
     * Composition (TRS concatenation):
     *   skin_q = g_q @ ib_q    → R_skin = R_global @ R_inv_bind
     *   skin_t = g_t + g_s * rotate(g_q, ib_t)
     *   skin_s = g_s * ib_scale
     */

    for (int j = 0; j < nj; j++) {
        const float *ib  = d->inv_bind_pose + j * 8;  /* [tx,ty,tz, qx,qy,qz,qw, scale] */
        float        ibs = ib[7];

        skin_s[j] = g_s[j] * ibs;
        mhr_qmul(skin_q + j*4, g_q + j*4, ib + 3);  /* R_skin = R_global @ R_inv_bind */
        float rt[3];
        mhr_qrot(rt, g_q + j*4, ib);   /* rotate inv_bind translation by global orientation */
        skin_t[j*3+0] = g_t[j*3+0] + g_s[j] * rt[0];
        skin_t[j*3+1] = g_t[j*3+1] + g_s[j] * rt[1];
        skin_t[j*3+2] = g_t[j*3+2] + g_s[j] * rt[2];
    }

    { int bad2 = 0;
      for(int j=0;j<nj;j++) {
          for(int c=0;c<4;c++) { if(!isfinite(skin_q[j*4+c])) bad2++; }
          if(!isfinite(skin_s[j])) bad2++;
      }
      if(bad2) fprintf(stderr,"[LBS] WARNING: %d NaN/Inf in skin transforms\n", bad2);
    }

    free(t_local); free(q_local); free(s_local);
    return 1;
}

/* mhr_lbs_compute — full LBS forward pass, replicating body_model.pt:
 *
 *  model_params [204] layout (see build_model_params in preprocess.hpp):
 *    [0:3]    global_trans × 10  (zeroed for single-view)
 *    [3:6]    global_rot   Euler ZYX (rx, ry, rz) extracted from the 6D head output
 *    [6:136]  body_pose_params [130 of 133]  Euler ZYX per DOF (hands zeroed)
 *    [136:204] scales
 *
 *  Pipeline stages:
 *    1. unposed = base_shape + Σ shape_coeff[i]*shape_vec[i] + Σ face_coeff[i]*face_vec[i]
 *    2. joint_params [n_joints×7] = PT [n_joints×7, pt_cols] @ model_params[:pt_cols]
 *       Each joint row: [tx, ty, tz, rx, ry, rz, log2_scale]
 *       rx,ry,rz are in PyMomentum XYZ intrinsic convention: R = Rz(rz)*Ry(ry)*Rx(rx).
 *    3. local TRS per joint:
 *         t_local[j] = joint_offsets[j] + jp[j][0:3]
 *         q_local[j] = joint_prerotations[j] * euler_to_quat(jp[j][3:6])
 *                      (pre-rotation establishes rest-frame; euler applied on top)
 *         s_local[j] = exp2(jp[j][6])
 *    4. FK (parent index < child index guaranteed by sorted order):
 *         g_q[j] = g_q[parent] * q_local[j]   ← global = parent_global ∘ local
 *         g_t[j] = g_t[parent] + g_s[parent] * rotate(g_q[parent], t_local[j])
 *         g_s[j] = g_s[parent] * s_local[j]
 *    5. skin TRS = global(j) ∘ inv_bind(j):
 *         skin_q[j] = g_q[j] * ib_q[j]
 *         skin_t[j] = g_t[j] + g_s[j] * rotate(g_q[j], ib_t[j])
 *         skin_s[j] = g_s[j] * ib_s[j]
 *    6. LBS: out_vert[vi] += Σ_j w[j,vi] * (skin_t[j] + skin_s[j]*rotate(skin_q[j], unposed[vi]))
 *
 *  On first call, model_params and key intermediate values are written to
 *  /tmp/mhr_lbs_dump.bin for comparison with the Python dumper:
 *    dump_joint_transforms.py --lbs body_model.lbs --dump /tmp/mhr_lbs_dump.bin
 */
int mhr_lbs_compute(const struct MHR_LBS_Data *d,
                    const float *model_params,  /* [204]        */
                    const float *shape_coeffs,  /* [n_shape_pc] */
                    const float *face_coeffs,   /* [n_face_pc]  */
                    float       *out_verts,     /* [n_verts*3], caller-alloc */
                    float       *out_joints,    /* [n_joints*3], optional */
                    float       *out_joint_quats) /* [n_joints*4] XYZW, optional */
{
    if (!d || !model_params || !shape_coeffs || !face_coeffs || !out_verts)
        return 0;

    int nj  = d->n_joints;
    int ns  = d->n_skin;
    int nv  = d->n_verts;
    int npr = d->pt_rows;
    int npc = d->pt_cols;

    /* First-frame dump: write model_params [204 floats] to /tmp/mhr_lbs_dump.bin
     * so dump_joint_transforms.py can reproduce and verify every stage offline.
     * Opt-in only — set FSB_LBS_DUMP=1 to enable (off by default). */
    { static int dumped = 0;
      if (!dumped && getenv("FSB_LBS_DUMP")) {
          dumped = 1;
          FILE *fp = fopen("/tmp/mhr_lbs_dump.bin","wb");
          if (fp) {
              /* header: n_joints, pt_cols so Python can replicate Step 2 */
              int hdr[2] = {nj, npc};
              fwrite(hdr, sizeof(int), 2, fp);
              fwrite(model_params,  sizeof(float), 204,               fp);
              fwrite(shape_coeffs,  sizeof(float), (size_t)d->n_shape_pc, fp);
              fwrite(face_coeffs,   sizeof(float), (size_t)d->n_face_pc,  fp);
              fclose(fp);
              fprintf(stderr,"[LBS] wrote first-frame dump to /tmp/mhr_lbs_dump.bin\n");
          }
      }
    }

    /* Step 1 — unposed vertices: base_shape + shape_bs + face_bs */
    float *unposed = (float*)malloc((size_t)nv * 3 * sizeof(float));
    if (!unposed) return 0;
    memcpy(unposed, d->base_shape, (size_t)nv * 3 * sizeof(float));


    for (int i = 0; i < d->n_shape_pc; i++) {
        float c = shape_coeffs[i];
        if (c == 0.f) continue;
        const float *sv = d->shape_vectors + (size_t)i * nv * 3;
        for (int k = 0; k < nv*3; k++) unposed[k] += c * sv[k];
    }
    for (int i = 0; i < d->n_face_pc; i++) {
        float c = face_coeffs[i];
        if (c == 0.f) continue;
        const float *fv = d->face_vectors + (size_t)i * nv * 3;
        for (int k = 0; k < nv*3; k++) unposed[k] += c * fv[k];
    }



    /* Steps 2-5 — joint pipeline (shared with mhr_lbs_compute_subset) */
    float *joint_params = (float*)malloc((size_t)npr * sizeof(float));
    float *g_t    = (float*)malloc((size_t)nj * 3 * sizeof(float));
    float *g_q    = (float*)malloc((size_t)nj * 4 * sizeof(float));
    float *g_s    = (float*)malloc((size_t)nj * sizeof(float));
    float *skin_t = (float*)malloc((size_t)nj * 3 * sizeof(float));
    float *skin_q = (float*)malloc((size_t)nj * 4 * sizeof(float));
    float *skin_s = (float*)malloc((size_t)nj * sizeof(float));
    if (!joint_params || !g_t || !g_q || !g_s || !skin_t || !skin_q || !skin_s ||
        !mhr_lbs_skeleton(d, model_params, joint_params, g_t, g_q, g_s, skin_t, skin_q, skin_s))
    {
        free(joint_params); free(g_t); free(g_q); free(g_s);
        free(skin_t); free(skin_q); free(skin_s); free(unposed);
        return 0;
    }

    /* Step 2b — pose correctives: add corrective offsets to unposed (before LBS). */
    mhr_apply_correctives(d, joint_params, unposed);
    free(joint_params);

    /* Step 6 — LBS: sparse weighted accumulation */
    memset(out_verts, 0, (size_t)nv * 3 * sizeof(float));


    for (int k = 0; k < ns; k++) {
        int   ji = d->skin_joint_idx[k];
        int   vi = d->skin_vert_idx[k];
        float w  = d->skin_weights[k];
        float sx = skin_s[ji];

        const float *vr = unposed + vi * 3;
        float pv[3];
        mhr_qrot(pv, skin_q + ji*4, vr);
        out_verts[vi*3+0] += w * (skin_t[ji*3+0] + sx * pv[0]);
        out_verts[vi*3+1] += w * (skin_t[ji*3+1] + sx * pv[1]);
        out_verts[vi*3+2] += w * (skin_t[ji*3+2] + sx * pv[2]);
    }

    free(unposed);

    /* Step 7 — coordinate flip + cm→m.
     * Body model data is stored in cm; Python mhr_forward divides by 100 to get metres.
     * Apply the same conversion here so C output matches Python mhr_forward output. */
    for (int v = 0; v < nv; v++) {
        out_verts[v*3+0] *=  0.01f;
        out_verts[v*3+1] *= -0.01f;   /* Y flip + cm→m */
        out_verts[v*3+2] *= -0.01f;   /* Z flip + cm→m */
    }


    /* Step 8 — output joint world positions with Y,Z flip + cm→m. */
    if (out_joints) {
        for (int j = 0; j < nj; j++) {
            out_joints[j*3+0] =  g_t[j*3+0] * 0.01f;
            out_joints[j*3+1] = -g_t[j*3+1] * 0.01f;
            out_joints[j*3+2] = -g_t[j*3+2] * 0.01f;
        }
    }

    /* Step 8b — output joint global rotations (g_q), UNFLIPPED — matches
     * Python's joint_global_rots convention (see header comment). */
    if (out_joint_quats) {
        memcpy(out_joint_quats, g_q, (size_t)nj * 4 * sizeof(float));
    }


    free(g_t); free(g_q); free(g_s);
    free(skin_t); free(skin_q); free(skin_s);
    return 1;
}

/* ── Joint-only forward pass ───────────────────────────────────────────────── */
/* The hand-crop wrist gate needs one joint quaternion and nothing else, but was
 * calling mhr_lbs_compute() — which blends 18439 vertices, applies the sparse
 * pose correctives and runs the full LBS scatter, then discards all of it.
 *
 * out_joints / out_joint_quats are bit-identical to what mhr_lbs_compute() writes
 * into the same arrays: both come straight out of mhr_lbs_skeleton(), and the
 * skeleton depends only on model_params (the shape/face blend, the correctives
 * and the scatter all feed vertices, never g_t/g_q).  So this is the same answer
 * with the per-vertex half of the pipeline removed, not an approximation. */
int mhr_lbs_compute_joints(const struct MHR_LBS_Data *d,
                           const float *model_params,
                           float       *out_joints,      /* [n_joints*3], optional */
                           float       *out_joint_quats) /* [n_joints*4] XYZW, optional */
{
    if (!d || !model_params) return 0;

    int nj  = d->n_joints;
    int npr = d->pt_rows;

    float *joint_params = (float*)malloc((size_t)npr * sizeof(float));
    float *g_t    = (float*)malloc((size_t)nj * 3 * sizeof(float));
    float *g_q    = (float*)malloc((size_t)nj * 4 * sizeof(float));
    float *g_s    = (float*)malloc((size_t)nj * sizeof(float));
    float *skin_t = (float*)malloc((size_t)nj * 3 * sizeof(float));
    float *skin_q = (float*)malloc((size_t)nj * 4 * sizeof(float));
    float *skin_s = (float*)malloc((size_t)nj * sizeof(float));
    int ok = joint_params && g_t && g_q && g_s && skin_t && skin_q && skin_s &&
             mhr_lbs_skeleton(d, model_params, joint_params,
                              g_t, g_q, g_s, skin_t, skin_q, skin_s);

    if (ok) {
        /* Same Y,Z flip + cm->m as mhr_lbs_compute()'s Step 8. */
        if (out_joints) {
            for (int j = 0; j < nj; j++) {
                out_joints[j*3+0] =  g_t[j*3+0] * 0.01f;
                out_joints[j*3+1] = -g_t[j*3+1] * 0.01f;
                out_joints[j*3+2] = -g_t[j*3+2] * 0.01f;
            }
        }
        /* Step 8b — UNFLIPPED, matching Python's joint_global_rots. */
        if (out_joint_quats)
            memcpy(out_joint_quats, g_q, (size_t)nj * 4 * sizeof(float));
    }

    free(joint_params);
    free(g_t); free(g_q); free(g_s);
    free(skin_t); free(skin_q); free(skin_s);
    return ok;
}

/* ── Keypoint-subset LBS ───────────────────────────────────────────────────── */
/* The refined-pose loop evaluates the body model five times per person purely to
 * read 70 keypoints back out of it.  Those keypoints touch 468 of the 18439
 * vertices, but mhr_lbs_compute() blends and skins the whole mesh: 9.9 MB of
 * shape_vectors plus 33.6 MB of pose correctives streamed per call.  The subset
 * built here packs the basis rows for just the requested vertices, so the same
 * math runs over ~2.5% of the data. */

struct MHR_LBS_Subset {
    int    n_vert;
    int   *vert_idx;        /* [n_vert]               original vertex ids       */
    float *base_shape;      /* [n_vert*3]             packed                    */
    float *shape_vectors;   /* [n_shape_pc][n_vert*3] packed                    */
    float *face_vectors;    /* [n_face_pc ][n_vert*3] packed, NULL if none      */
    int    n_skin;
    int   *skin_joint_idx;  /* [n_skin]                                         */
    int   *skin_vert_idx;   /* [n_skin]               subset-local              */
    float *skin_weights;    /* [n_skin]                                         */
    int    corr_nnz2;       /* 0 when correctives are not loaded                */
    int   *corr_row;        /* [corr_nnz2]            subset-local component id */
    int   *corr_col;
    float *corr_val;
};

void mhr_lbs_subset_free(struct MHR_LBS_Subset *s)
{
    if (!s) return;
    free(s->vert_idx); free(s->base_shape); free(s->shape_vectors); free(s->face_vectors);
    free(s->skin_joint_idx); free(s->skin_vert_idx); free(s->skin_weights);
    free(s->corr_row); free(s->corr_col); free(s->corr_val);
    free(s);
}

struct MHR_LBS_Subset *mhr_lbs_subset_build(const struct MHR_LBS_Data *d,
                                            const int *vert_idx, int n_vert)
{
    if (!d || !vert_idx || n_vert <= 0) return NULL;

    struct MHR_LBS_Subset *s = (struct MHR_LBS_Subset*)calloc(1, sizeof(*s));
    int *slot = (int*)malloc((size_t)d->n_verts * sizeof(int));
    if (!s || !slot) { free(slot); mhr_lbs_subset_free(s); return NULL; }
    for (int v = 0; v < d->n_verts; v++) slot[v] = -1;

    size_t nk = (size_t)n_vert * 3;
    s->n_vert   = n_vert;
    s->vert_idx = (int*)malloc((size_t)n_vert * sizeof(int));
    if (!s->vert_idx) goto fail;
    for (int k = 0; k < n_vert; k++) {
        int v = vert_idx[k];
        if (v < 0 || v >= d->n_verts) goto fail;
        s->vert_idx[k] = v;
        slot[v] = k;
    }

    /* Packed shape basis: base + shape PCs + face PCs, each [n_vert*3] */
    s->base_shape = (float*)malloc(nk * sizeof(float));
    if (!s->base_shape) goto fail;
    for (int k = 0; k < n_vert; k++)
        memcpy(s->base_shape + (size_t)k*3,
               d->base_shape + (size_t)s->vert_idx[k]*3, 3*sizeof(float));

    if (d->n_shape_pc > 0) {
        s->shape_vectors = (float*)malloc((size_t)d->n_shape_pc * nk * sizeof(float));
        if (!s->shape_vectors) goto fail;
        for (int p = 0; p < d->n_shape_pc; p++)
            for (int k = 0; k < n_vert; k++)
                memcpy(s->shape_vectors + (size_t)p*nk + (size_t)k*3,
                       d->shape_vectors + ((size_t)p*d->n_verts + s->vert_idx[k])*3,
                       3*sizeof(float));
    }
    if (d->n_face_pc > 0) {
        s->face_vectors = (float*)malloc((size_t)d->n_face_pc * nk * sizeof(float));
        if (!s->face_vectors) goto fail;
        for (int p = 0; p < d->n_face_pc; p++)
            for (int k = 0; k < n_vert; k++)
                memcpy(s->face_vectors + (size_t)p*nk + (size_t)k*3,
                       d->face_vectors + ((size_t)p*d->n_verts + s->vert_idx[k])*3,
                       3*sizeof(float));
    }

    /* Skin entries landing on a subset vertex, with the vertex index remapped */
    for (int k = 0; k < d->n_skin; k++)
        if (slot[d->skin_vert_idx[k]] >= 0) s->n_skin++;
    if (s->n_skin > 0) {
        s->skin_joint_idx = (int*)malloc((size_t)s->n_skin * sizeof(int));
        s->skin_vert_idx  = (int*)malloc((size_t)s->n_skin * sizeof(int));
        s->skin_weights   = (float*)malloc((size_t)s->n_skin * sizeof(float));
        if (!s->skin_joint_idx || !s->skin_vert_idx || !s->skin_weights) goto fail;
        int n = 0;
        for (int k = 0; k < d->n_skin; k++) {
            int sv = slot[d->skin_vert_idx[k]];
            if (sv < 0) continue;
            s->skin_joint_idx[n] = d->skin_joint_idx[k];
            s->skin_vert_idx[n]  = sv;
            s->skin_weights[n]   = d->skin_weights[k];
            n++;
        }
    }

    /* Corrective layer-2 entries whose output row belongs to the subset.
     * Rows are vertex-component ids (vertex*3 + component). */
    if (d->corr_sp2_row) {
        for (int k = 0; k < d->corr_nnz2; k++)
            if (slot[d->corr_sp2_row[k] / 3] >= 0) s->corr_nnz2++;
        if (s->corr_nnz2 > 0) {
            s->corr_row = (int*)malloc((size_t)s->corr_nnz2 * sizeof(int));
            s->corr_col = (int*)malloc((size_t)s->corr_nnz2 * sizeof(int));
            s->corr_val = (float*)malloc((size_t)s->corr_nnz2 * sizeof(float));
            if (!s->corr_row || !s->corr_col || !s->corr_val) goto fail;
            int n = 0;
            for (int k = 0; k < d->corr_nnz2; k++) {
                int row = d->corr_sp2_row[k];
                int sv  = slot[row / 3];
                if (sv < 0) continue;
                s->corr_row[n] = sv*3 + (row % 3);
                s->corr_col[n] = d->corr_sp2_col[k];
                s->corr_val[n] = d->corr_sp2_val[k];
                n++;
            }
        }
    }

    free(slot);
    return s;

fail:
    free(slot);
    mhr_lbs_subset_free(s);
    return NULL;
}

int mhr_lbs_compute_subset(const struct MHR_LBS_Data *d,
                           const struct MHR_LBS_Subset *s,
                           const float *model_params,
                           const float *shape_coeffs,
                           const float *face_coeffs,
                           float       *out_verts,
                           float       *out_joints)
{
    if (!d || !s || !model_params || !shape_coeffs || !face_coeffs || !out_verts)
        return 0;

    int    nj = d->n_joints;
    size_t nk = (size_t)s->n_vert * 3;

    /* Step 1 — unposed subset vertices (same blend, packed basis) */
    float *unposed = (float*)malloc(nk * sizeof(float));
    if (!unposed) return 0;
    memcpy(unposed, s->base_shape, nk * sizeof(float));
    for (int i = 0; i < d->n_shape_pc; i++) {
        float c = shape_coeffs[i];
        if (c == 0.f) continue;
        const float *sv = s->shape_vectors + (size_t)i * nk;
        for (size_t k = 0; k < nk; k++) unposed[k] += c * sv[k];
    }
    for (int i = 0; i < d->n_face_pc; i++) {
        float c = face_coeffs[i];
        if (c == 0.f) continue;
        const float *fv = s->face_vectors + (size_t)i * nk;
        for (size_t k = 0; k < nk; k++) unposed[k] += c * fv[k];
    }

    /* Steps 2-5 — joint pipeline (identical code path as mhr_lbs_compute) */
    float *joint_params = (float*)malloc((size_t)d->pt_rows * sizeof(float));
    float *g_t    = (float*)malloc((size_t)nj * 3 * sizeof(float));
    float *g_q    = (float*)malloc((size_t)nj * 4 * sizeof(float));
    float *g_s    = (float*)malloc((size_t)nj * sizeof(float));
    float *skin_t = (float*)malloc((size_t)nj * 3 * sizeof(float));
    float *skin_q = (float*)malloc((size_t)nj * 4 * sizeof(float));
    float *skin_s = (float*)malloc((size_t)nj * sizeof(float));
    if (!joint_params || !g_t || !g_q || !g_s || !skin_t || !skin_q || !skin_s ||
        !mhr_lbs_skeleton(d, model_params, joint_params, g_t, g_q, g_s, skin_t, skin_q, skin_s))
    {
        free(joint_params); free(g_t); free(g_q); free(g_s);
        free(skin_t); free(skin_q); free(skin_s); free(unposed);
        return 0;
    }

    /* Step 2b — pose correctives restricted to the subset rows.  Layer 1 runs in
     * full (53k nnz, joint-driven); only layer 2 (2.8 M nnz) is filtered. */
    if (s->corr_nnz2 > 0 && d->corr_sp1_row) {
        float *feat   = (float*)calloc((size_t)d->corr_n_feat,   sizeof(float));
        float *hidden = (float*)calloc((size_t)d->corr_n_hidden, sizeof(float));
        float *out    = (float*)calloc(nk, sizeof(float));
        if (feat && hidden && out) {
            mhr_compute_pose_features(joint_params, nj, feat);
            mhr_spmv_relu(d->corr_sp1_row, d->corr_sp1_col, d->corr_sp1_val,
                          d->corr_nnz1, feat, hidden);
            for (int i = 0; i < d->corr_n_hidden; i++) if (hidden[i] < 0.f) hidden[i] = 0.f;
            for (int k = 0; k < s->corr_nnz2; k++)
                out[s->corr_row[k]] += s->corr_val[k] * hidden[s->corr_col[k]];
            for (size_t k = 0; k < nk; k++) unposed[k] += out[k];
        }
        free(feat); free(hidden); free(out);
    }
    free(joint_params);

    /* Step 6 — LBS scatter over the subset's skin entries */
    memset(out_verts, 0, nk * sizeof(float));
    for (int k = 0; k < s->n_skin; k++) {
        int   ji = s->skin_joint_idx[k];
        int   vi = s->skin_vert_idx[k];
        float w  = s->skin_weights[k];
        float sx = skin_s[ji];

        const float *vr = unposed + vi * 3;
        float pv[3];
        mhr_qrot(pv, skin_q + ji*4, vr);
        out_verts[vi*3+0] += w * (skin_t[ji*3+0] + sx * pv[0]);
        out_verts[vi*3+1] += w * (skin_t[ji*3+1] + sx * pv[1]);
        out_verts[vi*3+2] += w * (skin_t[ji*3+2] + sx * pv[2]);
    }
    free(unposed);

    /* Step 7 — coordinate flip + cm→m */
    for (int v = 0; v < s->n_vert; v++) {
        out_verts[v*3+0] *=  0.01f;
        out_verts[v*3+1] *= -0.01f;
        out_verts[v*3+2] *= -0.01f;
    }

    /* Step 8 — joint world positions (full skeleton, same flip) */
    if (out_joints) {
        for (int j = 0; j < nj; j++) {
            out_joints[j*3+0] =  g_t[j*3+0] * 0.01f;
            out_joints[j*3+1] = -g_t[j*3+1] * 0.01f;
            out_joints[j*3+2] = -g_t[j*3+2] * 0.01f;
        }
    }

    free(g_t); free(g_q); free(g_s);
    free(skin_t); free(skin_q); free(skin_s);
    return 1;
}
