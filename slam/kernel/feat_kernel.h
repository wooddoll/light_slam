// M7-7 own float32/Arena GFTT (Shi-Tomasi) + upright 256-bit BRIEF kernel.
// Replaces OpenCV goodFeaturesToTrack + ORB::compute (and skips building unused octaves).
// Zero OpenCV dependency. Clean-room BRIEF-G II 256-bit pattern (Calonder et al. 2010).
#ifndef LIGHT_SLAM_KERNEL_FEAT_KERNEL_H
#define LIGHT_SLAM_KERNEL_FEAT_KERNEL_H

#include <cstdint>
#include <vector>

namespace ls {
namespace kern {

struct FeatOptions {
    int n = 800;             // target total features
    float min_dist = 8.0f;   // minimum spacing at detection level (px)
    float quality = 0.005f;  // fraction of max lambda_min
    int levels = 3;          // number of active detection levels
    int level_step = 2;      // octave stride (e.g. 2 -> octaves 0, 2, 4)
    float scale = 1.2f;      // octave scale factor (1.2^oct)
    int border = 18;         // border margin at detection level (15 BRIEF half + 2 blur + 1)
    bool count_ops = false;  // record ops into g_ops[PH_FEAT_DETECT / PH_FEAT_DESC]
    float grid_valid_roi = 0.0f;  // fraction selected with per-cell caps in the valid-circle bounding box
    float brief_angle = 0.0f;  // BRIEF patch rotation angle (rad, 0 = upright; gravity-aligned when non-zero)
    bool kb4_patch = false;     // sample BRIEF pairs on a rectified pinhole patch
    bool kb4_spherical_patch = false;  // angular BRIEF with density-adjusted sampling octave
    bool kb4_match = false;  // same interpolation, identity warp for the control
    float cam_fx = 0.0f, cam_fy = 0.0f, cam_cx = 0.0f, cam_cy = 0.0f;
    float cam_d[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float mask_cx = 0.0f, mask_cy = 0.0f, mask_r = 0.0f;  // circular lens mask at level 0 (mask_r <= 0 = off)
    bool use_harris = false;  // true: branchless Harris (det - 0.04*tr^2), false: Shi-Tomasi lambda_min
    int blur_size = 5;        // BRIEF pre-blur: 5 (5x5 binomial, default) | 3 (3x3 binomial) | 0 (skip blur)
    int fast_th = 0;          // >0: FAST-9 pre-filter threshold + Shi-Tomasi scoring at candidates only
    int det_ds = 0;           // >0: 2x downsampled corner detection + full-res 3x3 peak snap (1=oct0, 2=all)
};

struct FeatTrack {
    float x = 0.0f, y = 0.0f;
};

struct FeatKp {
    float x = 0.0f, y = 0.0f;  // level-0 pixel coordinates
    float size = 31.0f;        // 31 * scale^octave
    float response = 0.0f;     // Shi-Tomasi lambda_min
    int octave = 0;
    int track_id = -1;         // index into input tracks, or -1 for newly detected
    uint8_t desc[32] = {};     // upright 256-bit BRIEF descriptor
};

// Detect GFTT corners across active octaves {l * level_step} and compute upright 256-bit BRIEF
// descriptors for both surviving tracks (at octave 0) and new corners.
void feat_extract_gftt_brief(const uint8_t *img, int w, int h, int stride, const FeatOptions &opt,
                             const FeatTrack *tracks, int n_tracks, std::vector<FeatKp> *out);

}  // namespace kern
}  // namespace ls
#endif
