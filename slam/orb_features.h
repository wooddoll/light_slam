// ORB features of one image: extraction with grid bucketing, undistorted keypoints, and a cell
// grid for radius queries. Shared (read-only) between a Frame and the KeyFrame made from it.
#ifndef LIGHT_SLAM_ORB_FEATURES_H
#define LIGHT_SLAM_ORB_FEATURES_H

#include <cstdint>
#include <memory>
#include <vector>

#include <opencv2/core.hpp>

#include "camera.h"

namespace ls {

struct OrbParams {
    int n_features = 1000;
    double scale = 1.2;
    int levels = 8;
    int fast_th = 20, fast_min = 7;
    int cell_px = 40;  // bucketing cell (level-0 pixels)
};

// Unified detector (dev_plan M2 design b): GFTT corners, upright BRIEF (ORB descriptor with angle
// 0) at level 0. Existing KLT tracks are kept as keypoints and new corners fill the free space.
struct GfttParams {
    int n = 400;              // keypoints per keyframe image (tracks + new corners)
    double min_dist = 12.0;   // minimum corner distance, also the free radius around tracks (px)
    double quality = 0.01;    // relative minimum eigenvalue
    int block = 3;            // eigenvalue block size
    int levels = 1;           // detection levels; > 1: octaves 0, step, 2 step, ... of the ORB pyramid
    int level_step = 2;       // (keypoints then behave like ORB octaves: not single-level)
    double scale = 1.2;       // ORB pyramid factor (set from orb.scale)
    int fast = 0;             // > 0: FAST candidates (this threshold) ranked by the Shi-Tomasi score at the
                              // candidate only, instead of the full-image eigenvalue image of goodFeaturesToTrack
    double grid_valid_roi = 0.0;  // fraction of new corners selected with adaptive caps in the valid-circle box
    std::string kernel = "opencv";  // M7-7: opencv | own (float32/Arena GFTT + upright 256-bit BRIEF)
    bool count_ops = false;         // M7-7: record PH_FEAT_DETECT / PH_FEAT_DESC opcounts
    float brief_angle = 0.0f;       // BRIEF pattern rotation (rad, 0 = upright; gravity-aligned when non-zero)
    bool kb4_patch = false;          // rectified-pin-hole BRIEF sampling for KB4 fisheye
    bool kb4_spherical_patch = false;  // angular BRIEF with density-adjusted sampling octave
    bool kb4_match = false;  // raw grid and subpixel BRIEF control
    bool use_harris = false;         // feat_kernel=own: Harris (no sqrt) instead of Shi-Tomasi
    int blur_size = 5;               // feat_kernel=own: BRIEF pre-blur size (5 | 3 | 0)
    int det_ds = 0;                  // feat_kernel=own: 2x downsampled detection (0=off, 1=oct0, 2=all)
};

// Scale pyramid factors shared by extraction, matching and optimization.
struct Pyramid {
    std::vector<double> s, s2, inv_s2;  // scale^l, scale^2l, 1/scale^2l
    double log_scale = 0;
    void init(double scale, int levels);
};

struct Features {
    std::vector<cv::KeyPoint> kps;  // raw image, octave in .octave
    std::vector<Vec2> kpu;          // undistorted pixels
    cv::Mat desc;                   // N x 32 bytes
    // radius query grid over the undistorted bounds
    static constexpr int GW = 64, GH = 48;
    double gx0 = 0, gy0 = 0, ginv_w = 0, ginv_h = 0;
    std::vector<std::vector<int>> grid;
    // single-level keypoints (unified detector): level filters of in_area are ignored and map
    // points take a scale range around their observed distance (no octave)
    bool single_level = false;
    // Per-keypoint depth from stereo or a hardware depth sensor: cam0 z (m), <= 0 for missing.
    // kpr: the stereo right observation on the cam0 pinhole (cam0 K x right normalized coordinates)
    std::vector<float> depth;
    std::vector<Vec2> kpr;
    std::vector<float> depth_sigma; // HW depth standard deviation (m), empty for sparse stereo

    bool raw_grid = false;
    Vec2 grid_point(int i) const { return raw_grid ? Vec2(kps[i].pt.x, kps[i].pt.y) : kpu[i]; }
    double search_error2(int i, const SearchProjection &q) const
    {
        const Vec2 e = grid_point(i) - q.center;
        return raw_grid ? (q.inverse * e).squaredNorm() : e.squaredNorm();
    }
    void in_projection(const SearchProjection &q, double r, std::vector<int> *out,
                       int min_level = -1, int max_level = -1) const;
    size_t size() const { return kps.size(); }
    bool has_depth(int i) const { return !depth.empty() && depth[i] > 0.0f; }
    const uint8_t *d(int i) const { return desc.ptr<uint8_t>(i); }
    std::vector<int> in_area(double x, double y, double r, int min_level = -1, int max_level = -1) const;
    void in_area(double x, double y, double r, std::vector<int> *out, int min_level = -1, int max_level = -1) const;
};

std::shared_ptr<Features> extract_orb(const cv::Mat &img, const PinholeCamera &cam, const OrbParams &p);
// tracks: KLT positions in img; *track_idx[i] = keypoint of track i, or -1 (dropped at the border)
std::shared_ptr<Features> extract_gftt(const cv::Mat &img, const PinholeCamera &cam, const GfttParams &p,
                                       const std::vector<cv::Point2f> &tracks, std::vector<int> *track_idx);

int hamming(const uint8_t *a, const uint8_t *b);  // 256-bit descriptors
void build_features_grid(Features *f, const PinholeCamera &cam);

}  // namespace ls
#endif
