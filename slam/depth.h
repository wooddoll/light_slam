#ifndef LIGHT_SLAM_DEPTH_H
#define LIGHT_SLAM_DEPTH_H

#include "orb_features.h"

namespace ls {

struct DepthParams {
    DepthInputOptions input;
    double min_m = 0.3, max_m = 3.5;
    int patch = 3;
    double edge_rel = 0.06;
    double virtual_b = 0.08;
    double sigma_0 = 0.01, sigma_z = 0.01, sigma_z2 = 0.005;
    bool ba = true, ba_sigma = true, gyro_comp = true, zbuffer = false;
    int init_min = 60, new_max = 0, new_bal = 2;
    double lost_bridge_s = 0.0;
    bool klt_gate = false;
};

// Samples optical-axis depth for cam0 keypoints. The depth and confidence images must
// outlive the sampler; confidence is an optional CV_8UC1 mask (0 = invalid).
class DepthSampler {
public:
    DepthSampler(const DepthParams &p, const PinholeCamera &cam, const PinholeCamera &depth_cam,
                 const DepthCamera &sensor, const SE3 &T_cam0_depth, const cv::Mat &image,
                 const cv::Mat &confidence = cv::Mat(), const cv::Mat &depth_rays = cv::Mat());
    float sample(const cv::Point2f &raw, const Vec2 &undistorted) const;
    int inject(Features *f) const;

private:
    double pixel_depth(int x, int y) const;
    double patch_depth(const Vec2 &uv) const;
    double march(const Vec3 &ray) const;
    void make_zbuffer(const cv::Mat &depth_rays);

    const DepthParams &p_;
    const PinholeCamera &cam_, &depth_cam_;
    const SE3 T_cam0_depth_, T_depth_cam0_;
    const double unit_;
    const bool aligned_;
    cv::Mat image_, confidence_, zbuffer_;
};

// Rotation taking a cam0 ray at depth_t into cam0 at cam_t.
bool depth_camera_rotation(const std::vector<ImuSample> &imu, double cam_t, double depth_t,
                           const Mat3 &R_bc, const Vec3 &bias, Mat3 *R);

}  // namespace ls
#endif
