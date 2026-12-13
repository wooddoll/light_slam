// Camera for the SLAM front end: keypoints are undistorted once and all geometry runs on an
// ideal pinhole with the original intrinsics (ORB-SLAM style). Radtan (EuRoC) uses
// cv::undistortPoints, KB4 (OpenLORIS fisheye) cv::fisheye::undistortPoints.
#ifndef LIGHT_SLAM_CAMERA_H
#define LIGHT_SLAM_CAMERA_H

#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "dataset.h"
#include "geometry.h"

namespace ls {

class PinholeCamera {
public:
    void init(const Camera &c, const std::string &kernel = "opencv", bool kb4_lut = false);
    std::vector<Vec2> undistort(const std::vector<cv::KeyPoint> &kps) const;

    Vec2 project(const Vec3 &Xc) const { return Vec2(fx * Xc.x() / Xc.z() + cx, fy * Xc.y() / Xc.z() + cy); }
    Vec2 project_distorted(const Vec3 &Xc) const;
    Vec2 normalize(const Vec2 &u) const { return Vec2((u.x() - cx) / fx, (u.y() - cy) / fy); }
    bool in_bounds(const Vec2 &u) const { return u.x() >= min_x && u.x() < max_x && u.y() >= min_y && u.y() < max_y; }

    double fx = 0, fy = 0, cx = 0, cy = 0;
    double min_x = 0, max_x = 0, min_y = 0, max_y = 0;  // undistorted image bounds
    int width = 0, height = 0;
    SE3 T_bc;  // camera -> body

private:
    CamModel model_ = CamModel::Radtan;
    std::string kernel_ = "opencv";  // M7-8: opencv | own (pure cmath RADTAN/KB4 Newton)
    bool kb4_lut_on_ = false;        // 1D 1024-entry float32 LUT + 1-step Newton polish (4 KB)
    double kb4_td_max_ = 0.0;
    double kb4_inv_step_ = 0.0;
    std::vector<float> kb4_lut_;
    double d_[4] = {0, 0, 0, 0};
    cv::Mat K_, D_;
};

}  // namespace ls
#endif
