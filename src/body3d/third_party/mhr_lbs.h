// Vendored from AmmarkoV/SAM3DBody-cpp @ 873367622bc37da3ad57371758401c9ce1010287 (MIT, (c) 2026 Ammar Qammaz).
// Only the MHR body-model parts are kept; see LICENSE.SAM3DBody-cpp in this folder.
#pragma once
#ifdef __cplusplus
extern "C" {
#endif
struct MHR_LBS_Data {
    int n_joints;       /* 127  */
    int n_skin;         /* 51337 */
    int n_verts;        /* 18439 */
    int n_shape_pc;     /* 45   */
    int n_face_pc;      /* 72   */
    int pt_rows;        /* 889 = n_joints * 7 */
    int pt_cols;        /* 249  */
    int n_scale_pc;     /* 28   (0 if not loaded) */
    int n_scale_out;    /* 68   (0 if not loaded) */
    int n_hand_pca;     /* 54   (0 if not loaded; v3+) */
    int n_hand_out;     /* 27   per-hand model_params dim (v3+) */

    float *PT;                  /* [pt_rows × pt_cols]          */
    float *joint_offsets;       /* [n_joints × 3]               */
    float *joint_prerotations;  /* [n_joints × 4]  XYZW         */
    int   *joint_parents;       /* [n_joints]  -1 = root        */
    float *inv_bind_pose;       /* [n_joints × 8]  tx,ty,tz,qx,qy,qz,qw,scale */
    int   *skin_joint_idx;      /* [n_skin]                     */
    float *skin_weights;        /* [n_skin]                     */
    int   *skin_vert_idx;       /* [n_skin]                     */
    float *base_shape;          /* [n_verts × 3]                */
    float *shape_vectors;       /* [n_shape_pc × n_verts × 3]  */
    float *face_vectors;        /* [n_face_pc  × n_verts × 3]  */
    float *scale_mean;          /* [n_scale_out]  NULL if not loaded */
    float *scale_comps;         /* [n_scale_pc × n_scale_out]  NULL if not loaded */
    /* v3: hand pose PCA + per-hand joint index tables */
    float *hand_pose_mean;      /* [n_hand_pca]                  NULL if not loaded */
    float *hand_pose_comps;     /* [n_hand_pca × n_hand_pca]     NULL if not loaded */
    int   *hand_joint_idxs_left;/* [n_hand_out]                  NULL if not loaded */
    int   *hand_joint_idxs_right;/*[n_hand_out]                  NULL if not loaded */

    /* Pose correctives: sparse 2-layer network applied to unposed mesh before LBS.
     * Loaded from correctives.bin via mhr_correctives_load().
     * NULL when not loaded. */
    int    corr_n_feat;         /* (n_joints-2)*6 = 750          */
    int    corr_n_hidden;       /* 3000                          */
    int    corr_n_out;          /* n_verts*3 = 55317             */
    int    corr_nnz1;           /* nnz in sparse layer 1         */
    int    corr_nnz2;           /* nnz in sparse layer 2 (dense but pruned) */
    int   *corr_sp1_row;        /* [corr_nnz1]  row idx, layer 1 */
    int   *corr_sp1_col;        /* [corr_nnz1]  col idx, layer 1 */
    float *corr_sp1_val;        /* [corr_nnz1]  values,  layer 1 */
    int   *corr_sp2_row;        /* [corr_nnz2]  row idx, layer 2 */
    int   *corr_sp2_col;        /* [corr_nnz2]  col idx, layer 2 */
    float *corr_sp2_val;        /* [corr_nnz2]  values,  layer 2 */
    /* CSR row pointers for layer 2, built at load time when corr_sp2_row is
     * already row-sorted (it is, as exported).  Lets the per-frame layer-2
     * product accumulate into a register per row instead of read-modify-writing
     * out[] through an indirection the compiler cannot vectorise, and drops the
     * 11 MB corr_sp2_row stream from the inner loop.  NULL => fall back to the
     * COO form. */
    int   *corr_sp2_rowptr;     /* [corr_n_out + 1]  NULL if rows unsorted */
};

/* Load body_model.lbs produced by tools/extract_lbs_data.py.
 * Returns NULL on failure. Caller must call mhr_lbs_free(). */
struct MHR_LBS_Data *mhr_lbs_load(const char *path);

/* Load correctives.bin produced by tools/export_correctives.py and attach to d.
 * Safe to call on d returned by mhr_lbs_load(); skipped if file not found.
 * Returns 1 on success, 0 if file missing/incompatible (non-fatal). */
int mhr_correctives_load(struct MHR_LBS_Data *d, const char *path);

/* Free all buffers allocated by mhr_lbs_load(). */
void mhr_lbs_free(struct MHR_LBS_Data *d);

/* Run the full LBS forward pass for one person per frame.
 *   model_params  [204]        from MHRResult.mhr_model_params
 *   shape_coeffs  [n_shape_pc] from MHRResult.shape
 *   face_coeffs   [n_face_pc]  from MHRResult.face_params
 *   out_verts     [n_verts*3]  caller-allocated output (float[18439*3])
 *   out_joints    [n_joints*3] caller-allocated output (float[127*3]), may be NULL
 *   out_joint_quats [n_joints*4] caller-allocated output (float[127*4], XYZW),
 *                 may be NULL. Global joint ROTATION (g_q from the FK step),
 *                 in the model's own unflipped frame — matches Python
 *                 mhr_forward(..., return_joint_rotations=True)'s
 *                 joint_global_rots directly (no Y/Z flip applied, unlike
 *                 out_joints/out_verts). Needed for the refined-pose wrist-IK
 *                 fusion (see PLAN.md, issue #15) — the position-only output
 *                 doesn't carry enough information to solve for a joint's
 *                 local rotation given a desired global rotation.
 * Applies pose correctives from d if mhr_correctives_load() was called.
 * Returns 1 on success, 0 on failure. */
int mhr_lbs_compute(const struct MHR_LBS_Data *d,
                    const float *model_params,
                    const float *shape_coeffs,
                    const float *face_coeffs,
                    float       *out_verts,
                    float       *out_joints,
                    float       *out_joint_quats);

/* ── Keypoint-subset LBS ────────────────────────────────────────────────────
 * mhr_lbs_compute() blends and skins all 18439 vertices.  Callers that only
 * need a handful of them (the refined-pose loop reads 70 keypoints, which touch
 * 468 vertices) can build a subset once and then run the same pipeline over the
 * packed basis rows instead — same joint math, ~2.5% of the per-vertex work. */
struct MHR_LBS_Subset;

/* vert_idx[n_vert] are original vertex ids; the subset keeps its own copy.
 * Returns NULL on failure.  Free with mhr_lbs_subset_free(). */
struct MHR_LBS_Subset *mhr_lbs_subset_build(const struct MHR_LBS_Data *d,
                                            const int *vert_idx, int n_vert);
void mhr_lbs_subset_free(struct MHR_LBS_Subset *s);

/* Same arguments as mhr_lbs_compute(), except:
 *   out_verts  [n_vert*3]   in subset order (slot k = vert_idx[k])
 *   out_joints [n_joints*3] full skeleton as usual, may be NULL
 * Returns 1 on success, 0 on failure. */
int mhr_lbs_compute_subset(const struct MHR_LBS_Data *d,
                           const struct MHR_LBS_Subset *s,
                           const float *model_params,
                           const float *shape_coeffs,
                           const float *face_coeffs,
                           float       *out_verts,
                           float       *out_joints);

/* Joint-only forward pass: the global skeleton (positions and/or quaternions)
 * with no per-vertex work at all.  Both outputs are bit-identical to the
 * corresponding mhr_lbs_compute() outputs — the skeleton depends only on
 * model_params, so the shape/face blend, the pose correctives and the LBS
 * scatter are all skippable when the caller wants nothing but joints.
 * Either output may be NULL.  Returns 1 on success, 0 on failure. */
int mhr_lbs_compute_joints(const struct MHR_LBS_Data *d,
                           const float *model_params,
                           float       *out_joints,
                           float       *out_joint_quats);

#ifdef __cplusplus
}
#endif
