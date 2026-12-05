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

    size_t size() const { return kps.size(); }
    const uint8_t *d(int i) const { return desc.ptr<uint8_t>(i); }
    std::vector<int> in_area(double x, double y, double r, int min_level = -1, int max_level = -1) const;
};

std::shared_ptr<Features> extract_orb(const cv::Mat &img, const PinholeCamera &cam, const OrbParams &p);

int hamming(const uint8_t *a, const uint8_t *b);  // 256-bit descriptors

}  // namespace ls
#endif
