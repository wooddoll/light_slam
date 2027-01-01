// Sequence input in ASL layout (EuRoC, and OpenLORIS converted to ASL) for the deterministic
// offline runner (dev_plan M0).
//
// Adapted from vio_test pipeline/dataset.{h,cpp} (commit 3b15642, own code): calibration and GT
// readers for OpenLORIS added, camera struct made local.
//
// Layouts (auto-detected):
//   EuRoC      <dir>/mav0/{cam0,cam1,imu0}, cam0/sensor.yaml, <dir>/gt_openvins.csv (OpenVINS
//              re-estimated GT; the original state_groundtruth_estimate0 is never used)
//   OpenLORIS  <dir>/mav0/{cam0,cam1,imu0,odom0}, <dir>/calib.yaml, <dir>/gt_imu.csv (IMU pose,
//              written by vio_test scripts/convert_openloris.sh)
//   CID-SIMS   the OpenLORIS layout with "dataset: cidsims" and "imu_td: [s]" in calib.yaml
//              (tools/cidsims_to_asl.py); imu_td is the default camera-IMU offset
//
// The whole sequence index is read up front; next() hands out one frame at a time with the IMU
// samples since the previous delivered frame. Nothing depends on wall-clock time.
//
// Perturbations (dev_plan 1.3, stability set):
//   start_offset  skip images before first_image + offset (s); IMU from 1 s before kept
//   drop_seed     drop each image with probability drop_prob (IMU kept), seeded
//   gap_t, gap_d  drop images and IMU in [first + gap_t, first + gap_t + gap_d) (kidnap, M6)
//   blackouts     blank images (zeros) in [first + t, first + t + d) while keeping IMU/odom (M6)
#ifndef LIGHT_SLAM_DATASET_H
#define LIGHT_SLAM_DATASET_H

#include <limits>
#include <string>
#include <vector>

#include "geometry.h"

namespace ls {

enum class CamModel { Radtan, KB4, None };

struct Camera {
    CamModel model = CamModel::Radtan;
    int width = 0, height = 0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double d[4] = {0, 0, 0, 0};  // radtan: k1 k2 p1 p2; kb4: k1..k4
    double T_bc[16] = {0};       // camera -> body (IMU), row-major 4x4
};

struct DepthCamera : Camera {
    double depth_factor = 1000.0;  // stored units per meter of optical-axis depth
    SE3 T_cam0_depth;
    bool is_aligned = false;
    void check_alignment(const Camera &cam0);
};

struct DepthInputOptions {
    bool enable = false;
    double max_dt_s = 0.025, rate_hz = 0.0;
    double time_offset_s = 0.0;
    std::vector<std::pair<double, double>> blackouts;  // (start relative to first cam0, duration)
};

struct ImuSample {
    double t;
    double acc[3], gyr[3];  // m/s^2, rad/s, IMU frame
};

struct OdomSample {
    double t;
    double vx, wz;  // m/s, rad/s, base_link planar twist
};

struct GtPose {
    double t;
    double q[4];  // R_wb, w x y z
    double p[3];
    double v[3] = {0, 0, 0};             // world velocity, when the GT has it
    double bg[3] = {0, 0, 0}, ba[3] = {0, 0, 0};
};

struct Perturb {
    // IMU time = camera time + imu_td: IMU stamps are shifted by -imu_td into the camera clock.
    // NaN = per-dataset default (EuRoC 0, OpenLORIS t265 +7.1 ms from tools/td_check.py).
    double imu_td = std::numeric_limits<double>::quiet_NaN();
    double start_offset = 0.0;
    unsigned drop_seed = 0;
    double drop_prob = 0.0;
    double gap_t = -1.0, gap_d = 0.0;
    std::vector<std::pair<double, double>> blackouts;  // (t_rel, dur) image-only blackout (M6)
    DepthInputOptions depth;
};

struct InputFrame {
    double t;
    std::string path, path1;        // cam0 image, cam1 image (empty if none at this stamp)
    std::vector<ImuSample> imu;     // samples in (t_prev, t]
    std::vector<OdomSample> odom;   // wheel odom samples in (t_prev, t]
    bool after_gap = false;         // first frame after a perturbation gap
    bool blackout = false;          // image-only blackout frame (IMU/odom intact, M6)
    std::string depth_path;
    double depth_t = -1.0;
    std::vector<ImuSample> depth_imu; // samples bracketing cam0 and depth0, including look-ahead
};

class Sequence {
public:
    bool open(const std::string &dir, const Perturb &pt, std::string *err);
    bool open_concat(const std::vector<std::string> &dirs, const Perturb &pt, std::string *err);

    const std::string &name() const { return name_; }
    const std::string &kind() const { return kind_; }  // "euroc" | "openloris" | "cidsims" | "uzhfpv"
    const Camera &cam0() const { return cam_[0]; }
    const Camera &cam1() const { return cam_[1]; }
    bool has_cam1() const { return has_cam1_; }
    bool has_depth() const { return has_depth_; }
    const DepthCamera &depth_camera() const { return depth_camera_; }
    bool has_odom() const { return has_odom_; }
    const double *T_base_imu() const { return T_base_imu_; }
    const std::vector<GtPose> &gt() const { return gt_; }
    double imu_rate() const { return imu_rate_; }
    double imu_td() const { return imu_td_; }  // applied shift (s)
    size_t n_frames() const { return img_.size(); }

    bool next(InputFrame *f);

    // GT body pose at t (position linear, rotation slerp); false outside the GT or across a GT
    // gap longer than max_gap s.
    bool gt_at(double t, GtPose *out, double max_gap = 0.06) const;

private:
    bool open_single(const std::string &dir, const Perturb &pt, std::string *err);
    bool read_depth(const std::string &dir, const Perturb &pt, double first_t, std::string *err);
    Camera cam_[2];
    bool has_cam1_ = false;
    bool has_odom_ = false;
    double T_base_imu_[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<std::pair<double, std::string>> img_, img1_;
    struct DepthMatch {
        std::string path;
        double t = -1.0;
    };
    bool has_depth_ = false;
    DepthCamera depth_camera_;
    std::vector<DepthMatch> depth_matches_;
    std::vector<ImuSample> imu_;
    std::vector<OdomSample> odom_;
    std::vector<GtPose> gt_;
    std::string name_, kind_;
    double imu_rate_ = 0.0;
    double imu_td_ = 0.0;
    size_t ii_ = 0, ki_ = 0, k1_ = 0, oi_ = 0;
    bool gap_pending_ = false;
    std::vector<std::pair<double, double>> blackouts_;  // absolute [t0, t1) windows
};

}  // namespace ls
#endif
