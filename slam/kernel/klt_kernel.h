// M7-6 own float32 KLT optical flow + photometric invariance kernel (replaces OpenCV
// buildOpticalFlowPyramid + calcOpticalFlowPyrLK). Zero OpenCV dependency.
//
// Pyramid layout follows vio_test core/src/sparse_align.cpp (commit 7c6288e):
//   - Level 0 copies the base grayscale uint8 image; levels 1..L downsample 2x via 2x2 box
//     average (r0[2x] + r0[2x+1] + r1[2x] + r1[2x+1] + 2) >> 2 into one contiguous buffer.
//   - Level coordinates: uv_l = (uv_0 + 0.5) * 2^-l - 0.5 (pixel-center aligned).
//
// Tracking: coarse-to-fine Inverse Compositional LK (float32) with 3 photometric modes:
//   - KltPhoto::None:     standard intensity residual r = I_cur(p) - g * I_ref(p0)
//   - KltPhoto::MeanNorm: Basalt-style patch mean-normalized residual (exact multiplicative
//                         gain invariance with ~0 extra ops, no pyramid rebuild needed)
//   - KltPhoto::Affine:   Jin-Favaro-Soatto joint 4-DoF (du, dv, da, db) affine brightness
#ifndef LIGHT_SLAM_KERNEL_KLT_KERNEL_H
#define LIGHT_SLAM_KERNEL_KLT_KERNEL_H

#include <cstddef>
#include <cstdint>
#include <vector>

namespace ls {
namespace kern {

constexpr int kKltMaxLevels = 6;

struct KltLevel {
    const uint8_t *data = nullptr;
    int w = 0, h = 0, stride = 0;
};

struct KltPyr {
    std::vector<uint8_t> buf;  // single contiguous backing store (reused across frames)
    int n_levels = 0;
    int w[kKltMaxLevels] = {};
    int h[kKltMaxLevels] = {};
    size_t off[kKltMaxLevels] = {};

    bool empty() const { return n_levels <= 0; }
    void clear() { n_levels = 0; }
    KltLevel level(int l) const { return {buf.data() + off[l], w[l], h[l], w[l]}; }
};

enum class KltPhoto {
    None = 0,      // plain intensity (optional global scalar gain g applied on ref patch)
    MeanNorm = 1,  // Basalt-style patch mean normalization: I_cur / mean_cur - I_ref / mean_ref
    Affine = 2     // Jin-Favaro-Soatto per-patch affine (du, dv, da, db)
};

struct KltOptions {
    int win = 11;             // odd patch width (9, 11, 15, 21; clamped to [5, 21])
    int max_level = 3;        // pyramid levels 0..max_level
    int max_iters = 30;       // max IC-LK iterations per level
    float eps = 0.01f;        // step convergence threshold (px)
    float min_eig = 1e-4f;    // minimum normalized Hessian eigenvalue (OpenCV-like)
    float max_err = 0.0f;     // optional max mean-abs residual (0 = off)
    float gain = 1.0f;        // optional scalar gain on ref patch (used when photo == None)
    KltPhoto photo = KltPhoto::None;
    bool count_ops = false;   // record ops into g_ops[PH_KLT_PYR / PH_KLT_TRACK]
};

struct KltPt {
    float x = 0.0f, y = 0.0f;
};

// Build pyramid with levels 0..max_level (stops early if w < 16 or h < 16).
void klt_build_pyr(const uint8_t *img, int w, int h, int stride, int max_level, KltPyr *out, bool count_ops = false);

// Track pts0 (in prev) -> pts1 (in cur).
// If use_init is true, pts1[i] is used as initial guess; otherwise initialized to pts0[i].
// status[i] is set to 1 on success, 0 on failure (out of bounds, low texture, divergence).
void klt_track_points(const KltPyr &prev, const KltPyr &cur, const KltPt *pts0, KltPt *pts1, uint8_t *status, int n, bool use_init,
                      const KltOptions &opt);

// Forward + optional backward (FB) tracking convenience wrapper.
// If fb_thresh > 0, runs backward track from cur->prev (with fb_levels, or opt.max_level if < 0)
// and clears status[i] when ||p0_back - pts0|| > fb_thresh.
void klt_track_fb(const KltPyr &prev, const KltPyr &cur, const KltPt *pts0, KltPt *pts1, uint8_t *status, int n, bool use_init,
                  const KltOptions &opt, float fb_thresh, int fb_levels = -1);

}  // namespace kern
}  // namespace ls
#endif
