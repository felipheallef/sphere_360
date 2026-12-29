#ifndef SPHERE_360_CORE_H
#define SPHERE_360_CORE_H

#include <stdint.h>

/**
 * C API used from Dart. After changing this file, regenerate the bindings with
 * `dart run tool/ffigen.dart`.
 */
#if defined(_WIN32)
#define SPHERE_API __declspec(dllexport)
#else
#define SPHERE_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Opaque handle for streaming 5-level spherical Multi-Band Laplacian Blending
 * (Burt & Adelson 1983 + Normalized Convolution, Knutsson & Westin 1993 +
 * polar cross-reflection boundary conditions).
 */
typedef struct SphereMultiBandHandle SphereMultiBandHandle;

/**
 * Graph-Cut α-expansion Seam Finder (Boykov & Kolmogorov 2004; Kwatra et al. 2003)
 * with Dinic Min-Cut/Max-Flow and 360° horizontal wrap.
 *
 * All frame arrays are flattened as [frame * (width * height) + y * width + x].
 * `labels` (size width * height) is modified in-place.
 */
SPHERE_API void sphere_graph_cut_seams(
    int32_t num_frames,
    int32_t width,
    int32_t height,
    const uint32_t* pixels_argb,
    const uint8_t* valid,
    const float* score,
    const float* gradients,
    int32_t* labels,
    int32_t cycles);

/**
 * IRLS Huber radial vignette calibration (Goldman, IEEE TPAMI 2010):
 *   V(r) = 1 + c1 * r^2 + c2 * r^4
 * Returns 1 if non-neutral vignette was estimated, 0 if neutral fallback.
 */
SPHERE_API int32_t sphere_estimate_vignette(
    int32_t num_samples,
    const double* log_ratio_corrected,
    const double* r2_first,
    const double* r2_second,
    double* out_c1,
    double* out_c2);

/** Creates a streaming Multi-Band blender handle for low-res equirectangular blending. */
SPHERE_API SphereMultiBandHandle* sphere_mb_create(int32_t width, int32_t height, int32_t levels);

/** Feeds one projected frame (linear RGB [0,1], valid mask 0/1, seam weight [0,1]). */
SPHERE_API void sphere_mb_feed(
    SphereMultiBandHandle* handle,
    const float* lin_r,
    const float* lin_g,
    const float* lin_b,
    const uint8_t* valid,
    const float* seam_weight);

/** Reconstructs the blended linear RGB equirectangular image into out_r, out_g, out_b. */
SPHERE_API void sphere_mb_blend(
    SphereMultiBandHandle* handle,
    float* out_r,
    float* out_g,
    float* out_b);

/** Releases all memory owned by the Multi-Band handle. */
SPHERE_API void sphere_mb_destroy(SphereMultiBandHandle* handle);

/**
 * Gnomonic planar tangent disk (192x192) harmonic diffusion (SOR) in linear space
 * for uncovered nadir pixels only. Modifies `pixels_argb` and `covered` in-place.
 * Returns the number of patched pixels.
 */
SPHERE_API int32_t sphere_patch_nadir(
    uint32_t* pixels_argb,
    uint8_t* covered,
    int32_t width,
    int32_t height,
    double* out_patch_degrees);

/**
 * Fills isolated uncovered micro-triangles above the nadir (y < 0.85 * height).
 * Returns the number of filled pixels.
 */
SPHERE_API int32_t sphere_fill_micro_holes(
    uint32_t* pixels_argb,
    uint8_t* covered,
    int32_t width,
    int32_t height);

/**
 * 2-Point RANSAC in SO(3) (TRIAD closed-form + angle-preservation pre-filter)
 * followed by exact 4x4 Jacobi Horn/Davenport refinement on all inliers.
 *
 * `from_xyz` and `to_xyz` are flattened unit bearing vectors [num_pairs * 3].
 * `out_quat_wxyz` receives [w, x, y, z].
 * `out_inlier_mask` (size num_pairs, optional) receives 1 for inliers, 0 otherwise.
 * Returns the number of inliers, or 0 on failure.
 */
SPHERE_API int32_t sphere_ransac_2pt_rotation(
    int32_t num_pairs,
    const double* from_xyz,
    const double* to_xyz,
    double threshold_deg,
    int32_t min_inliers,
    int32_t seed,
    double* out_quat_wxyz,
    uint8_t* out_inlier_mask);

/**
 * Joint Bundle Adjustment in SO(3) x R_+ (Brown & Lowe, IJCV 2007):
 * Optimizes all camera rotations R_i and shared focal length scale f' = f * exp(s)
 * via Levenberg-Marquardt + Huber loss + exact Cholesky + anisotropic gravity prior
 * + IMU bridge edges for textureless frames + optional global horizon leveling.
 *
 * `original_quats_wxyz` and `initial_quats_wxyz`: [num_frames * 4].
 * `obs_from`, `obs_to`: [num_obs].
 * `obs_a_xyz`, `obs_b_xyz`: [num_obs * 3] unit bearings.
 * `out_quats_wxyz`: [num_frames * 4].
 * `out_focal_scale`: scalar focal multiplier (1.0 if optimize_focal == 0).
 */
SPHERE_API void sphere_bundle_adjust_joint(
    int32_t num_frames,
    const double* original_quats_wxyz,
    const double* initial_quats_wxyz,
    int32_t num_obs,
    const int32_t* obs_from,
    const int32_t* obs_to,
    const double* obs_a_xyz,
    const double* obs_b_xyz,
    int32_t optimize_focal,
    int32_t apply_leveling,
    double* out_quats_wxyz,
    double* out_focal_scale);

/**
 * Forward Brown-Conrady radial/tangential distortion (Brown 1966; Zhang 2000):
 * maps undistorted normalized camera coordinates (xu, yu) -> distorted (xd, yd).
 */
SPHERE_API void sphere_distort_point(
    double xu, double yu,
    double k1, double k2, double k3, double p1, double p2,
    double* out_xd, double* out_yd);

/**
 * Inverse Brown-Conrady undistortion via fixed-point iteration:
 * maps distorted normalized camera coordinates (xd, yd) -> undistorted (xu, yu).
 */
SPHERE_API void sphere_undistort_point(
    double xd, double yd,
    double k1, double k2, double k3, double p1, double p2,
    double* out_xu, double* out_yu);

/**
 * Multi-scale FAST-9 + Harris + rotated BRIEF (rBRIEF, Rublee et al. ICCV 2011)
 * feature extractor with 8x8 Spatial Grid Bucketing.
 *
 * `gray`: grayscale image [width * height].
 * `out_xy`: [max_features * 2] keypoint pixel coordinates (x, y).
 * `out_desc_32b`: [max_features * 32] 256-bit binary descriptors.
 * Returns the number of extracted features (<= max_features).
 */
SPHERE_API int32_t sphere_extract_features(
    const uint8_t* gray,
    int32_t width,
    int32_t height,
    int32_t max_features,
    int32_t grid_buckets,
    float* out_xy,
    uint8_t* out_desc_32b);

/**
 * Mutual best descriptor matches between features whose world directions
 * (`dir_*_xyz`, Z up) are at most `max_elevation_deg` apart in elevation and
 * `max_azimuth_deg` apart along the horizontal circle. The ratio test ignores
 * other detections of the best match itself.
 * `out_idx_a` and `out_idx_b` must have capacity >= count_a.
 * Returns the number of accepted matches.
 */
SPHERE_API int32_t sphere_match_in_window(
    int32_t count_a,
    const uint8_t* desc_a_32b,
    const double* dir_a_xyz,
    int32_t count_b,
    const uint8_t* desc_b_32b,
    const double* dir_b_xyz,
    double max_elevation_deg,
    double max_azimuth_deg,
    float ratio_test,
    int32_t max_hamming,
    int32_t* out_idx_a,
    int32_t* out_idx_b);

/**
 * Pyramidal iterative Lucas-Kanade optical flow (Bouguet 2001) restricted to
 * the seam band (`in_band`), with 360° horizontal wrap, magnitude clamp, and C1
 * smoothing. Maps secondary(x + dx, y + dy) ≈ primary(x, y).
 * Returns the number of active flow pixels.
 */
SPHERE_API int32_t sphere_estimate_seam_flow(
    const uint8_t* primary_luma,
    const uint8_t* secondary_luma,
    const uint8_t* in_band,
    int32_t width,
    int32_t height,
    float max_flow_px,
    float* out_dx,
    float* out_dy,
    float* out_mean_mag);

/** Returns a static version identifier for runtime verification of the C++17 core. */
SPHERE_API const char* sphere_core_version(void);

/* -------------------------------------------------------------------------- */
/* Photos                                                                     */
/* -------------------------------------------------------------------------- */

/** Decoded, upright RGB photo. */
typedef struct SphereImage SphereImage;

/**
 * Decodes a JPEG and applies its EXIF orientation (1-8). Photos are halved
 * while their long edge stays at or above `min_long_edge`. Returns NULL if the
 * data is not a readable JPEG or memory runs out.
 */
SPHERE_API SphereImage* sphere_image_decode_jpeg(
    const uint8_t* data,
    int32_t length,
    int32_t exif_orientation,
    int32_t min_long_edge);

SPHERE_API int32_t sphere_image_width(const SphereImage* image);
SPHERE_API int32_t sphere_image_height(const SphereImage* image);
SPHERE_API void sphere_image_free(SphereImage* image);

/**
 * `sphere_extract_features` on a grayscale copy limited to `long_edge` pixels.
 * `out_xy` is returned in pixels of `image`.
 */
SPHERE_API int32_t sphere_image_extract_features(
    const SphereImage* image,
    int32_t long_edge,
    int32_t max_features,
    int32_t grid_buckets,
    float* out_xy,
    uint8_t* out_desc_32b);

/* -------------------------------------------------------------------------- */
/* Stitching                                                                  */
/* -------------------------------------------------------------------------- */

/** Camera-to-world rotation (optical axis -Z), intrinsics and Brown-Conrady. */
typedef struct SphereCamera {
    double qw, qx, qy, qz;
    double fx, fy, cx, cy;
    double k1, k2, k3, p1, p2;
} SphereCamera;

typedef struct SphereStitchStats {
    double vignette_c1;
    double vignette_c2;
    /** Photographic coverage in percent, measured before the nadir patch. */
    double coverage_percent;
    double nadir_patch_degrees;
    int32_t seam_flow_active_pixels;
    int32_t micro_holes_filled;
    int32_t nadir_patched_pixels;
} SphereStitchStats;

/**
 * Equirectangular stitcher. Photos are passed in one at a time so that only one
 * is ever decoded. Call order:
 *   create, project (every frame), solve_seams, compose (every frame), blend,
 *   fill (while needs_fill), finish, encode_jpeg, free.
 * Functions returning int32_t return 1, or 0 when memory runs out or the call
 * is out of order.
 */
typedef struct SphereStitcher SphereStitcher;

SPHERE_API SphereStitcher* sphere_stitcher_create(
    int32_t num_frames,
    int32_t low_width,
    int32_t low_height,
    int32_t width,
    int32_t height);

SPHERE_API void sphere_stitcher_free(SphereStitcher* stitcher);

/** Projects a photo to the low-resolution panorama used to plan the seams. */
SPHERE_API int32_t sphere_stitcher_project(
    SphereStitcher* stitcher,
    int32_t frame,
    const SphereCamera* camera,
    const SphereImage* image);

/** Chooses seams, exposure gains, vignette, seam flow and low frequencies. */
SPHERE_API int32_t sphere_stitcher_solve_seams(
    SphereStitcher* stitcher,
    int32_t seam_radius);

/** Green-channel exposure gain of a frame, available after solve_seams. */
SPHERE_API double sphere_stitcher_exposure_gain(
    const SphereStitcher* stitcher,
    int32_t frame);

/** Renders at full resolution the regions owned by a photo. */
SPHERE_API int32_t sphere_stitcher_compose(
    SphereStitcher* stitcher,
    int32_t frame,
    const SphereImage* image);

/** Feathers the seams, once every photo has been composed. */
SPHERE_API int32_t sphere_stitcher_blend(SphereStitcher* stitcher);

/** Whether pixels with a seam label are still empty. */
SPHERE_API int32_t sphere_stitcher_needs_fill(const SphereStitcher* stitcher);

/** Fills empty pixels with any pixel available in this photo. */
SPHERE_API int32_t sphere_stitcher_fill(
    SphereStitcher* stitcher,
    int32_t frame,
    const SphereImage* image);

/** Applies low-frequency correction and fills micro holes and the nadir. */
SPHERE_API int32_t sphere_stitcher_finish(
    SphereStitcher* stitcher,
    SphereStitchStats* out_stats);

/** Encodes the panorama. Release the result with `sphere_buffer_free`. */
SPHERE_API uint8_t* sphere_stitcher_encode_jpeg(
    const SphereStitcher* stitcher,
    int32_t quality,
    int32_t* out_length);

SPHERE_API void sphere_buffer_free(uint8_t* buffer);

#ifdef __cplusplus
}
#endif

#endif /* SPHERE_360_CORE_H */
