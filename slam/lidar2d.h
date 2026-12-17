// 2D LiDAR loader, local voxel map, and point-to-line ICP with Hessian information matrix
// (dev_plan 2.7: 30 Hz camera + 10 Hz 2D LiDAR heterogeneous fusion).
#ifndef LIGHT_SLAM_LIDAR2D_H
#define LIGHT_SLAM_LIDAR2D_H

#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry.h"

namespace ls {

struct Lidar2DScan {
    double t = 0.0;
    float angle_min = 0.0f;
    float angle_inc = 0.0f;
    float time_inc = 0.0f;
    float range_min = 0.05f;
    float range_max = 30.0f;
    std::vector<float> ranges;
};

class Lidar2DLog {
public:
    bool load(const std::string &path, std::string *err);
    bool empty() const { return scans_.empty(); }
    size_t size() const { return scans_.size(); }
    const SE3 &T_imu_laser() const { return T_il_; }
    const std::vector<Lidar2DScan> &scans() const { return scans_; }

private:
    SE3 T_il_;
    std::vector<Lidar2DScan> scans_;
};

struct Lidar2DIcpResult {
    bool ok = false;
    SE3 T_wb;                                // refined body pose (roll/pitch from init, x/y/yaw from ICP)
    Mat3 Lambda = Mat3::Zero();              // 3x3 Hessian information matrix in world (x, y, yaw)
    double inlier_ratio = 0.0;
    double rmse = 0.0;
    double min_eig_xy = 0.0;                 // smaller translation eigenvalue (corridor degeneracy indicator)
    int n_inliers = 0;
};

class Lidar2DIcp {
public:
    void reset();
    bool empty() const { return grid_.empty(); }
    size_t map_points() const { return n_pts_; }

    // Convert raw scan into 3D body-frame points (stride >= 1, optional yaw-rate deskewing).
    static std::vector<Vec3> scan_to_body(const Lidar2DScan &scan, const SE3 &T_il,
                                          int stride = 2, double max_range = 15.0, double wz = 0.0);

    // Add body-frame scan points into the local 2D voxel map at body pose T_wb.
    void add_scan(const std::vector<Vec3> &pts_body, const SE3 &T_wb, int max_scans = 30);

    // Point-to-line 2D ICP (x, y, yaw) keeping roll/pitch of T_wb_init fixed.
    Lidar2DIcpResult align(const std::vector<Vec3> &pts_body, const SE3 &T_wb_init,
                           double max_corr_m = 0.35, double sigma_m = 0.05, int max_iters = 10) const;

private:
    static int64_t cell_key(int gx, int gy)
    {
        return (static_cast<int64_t>(gx) << 32) ^ static_cast<uint32_t>(gy);
    }

    static constexpr double kCellM = 0.15;
    static constexpr double kVoxelM = 0.05;
    std::unordered_map<int64_t, std::vector<Vec2>> grid_;
    std::deque<std::vector<Vec2>> history_;
    size_t n_pts_ = 0;
};

}  // namespace ls
#endif
