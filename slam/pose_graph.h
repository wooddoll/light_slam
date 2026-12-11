// 4-DoF Pose Graph (x, y, z, yaw around world +z) for loop closure (dev_plan 2.6, M4).
//
// Formulation adapted from vio_test pipeline/posegraph.{h,cpp} (commit 7c6288e):
//   - Nodes are metric z-up keyframe body poses T_wb = T_cw^-1 * T_bc^-1, keeping raw VIO
//     roll/pitch fixed and optimizing (th, p).
//   - Edge residuals are expressed in node i's yaw frame; loop edges use Huber IRLS.
//   - Solved via sparse Gauss-Newton with Eigen::SimplicialLDLT.
#ifndef LIGHT_SLAM_POSE_GRAPH_H
#define LIGHT_SLAM_POSE_GRAPH_H

#include <cmath>
#include <unordered_map>
#include <vector>

#include "geometry.h"

namespace ls {

struct PoseGraphParams {
    int nseq = 2;               // sequential edges per new node
    double sp_per_m = 0.02;     // sequential position sigma per meter
    double sp_min = 0.005;      // minimum sequential position sigma (m)
    double sth_per_m_deg = 0.1; // sequential yaw sigma per meter (deg/m, dev_plan M4)
    double sth_min_deg = 0.05;  // minimum sequential yaw sigma (deg)
    double loop_sp = 0.05;      // loop edge position sigma (m)
    double loop_sth_deg = 3.0;  // loop edge yaw sigma (deg, dev_plan M4)
    double huber = 3.0;         // Huber threshold (sigma) on loop edges
    int gn_iters = 10;          // max Gauss-Newton iterations
};

class PoseGraph {
public:
    struct Node {
        long kf_id = -1;
        double t = 0.0;
        double th0 = 0.0;                // raw odom yaw (rad)
        Vec3 p0 = Vec3::Zero();          // raw odom body position (m)
        Mat3 R_rp0 = Mat3::Identity();   // R_z(-th0) * R_wb0 (roll/pitch preserved)
        double th = 0.0;                 // optimized yaw (rad)
        Vec3 p = Vec3::Zero();           // optimized body position (m)
    };

    struct Edge {
        int i = 0, j = 0;
        Vec3 dp = Vec3::Zero();
        double dth = 0.0;
        double inv_sp2 = 1.0;
        double inv_sth2 = 1.0;
        bool is_loop = false;
    };

    static double wrap_angle(double a) { return std::remainder(a, 2.0 * M_PI); }
    // Singularity-free world-+z twist yaw (= 2 * atan2(q_z, q_w)): equivariant under left Rz(a),
    // identical to atan2(R(1,0), R(0,0)) for planar poses, and free of the pitch=+-90 deg gimbal
    // lock that affects EuRoC (where the IMU body +x axis points nearly vertical).
    static double yaw_of_R(const Mat3 &R) { return std::atan2(R(1, 0) - R(0, 1), R(0, 0) + R(1, 1)); }
    static Mat3 Rz(double th)
    {
        const double c = std::cos(th), s = std::sin(th);
        Mat3 R;
        R << c, -s, 0.0,
             s,  c, 0.0,
             0.0, 0.0, 1.0;
        return R;
    }

    void clear();
    size_t size() const { return nodes_.size(); }
    size_t n_loops() const { return n_loops_; }
    bool empty() const { return nodes_.empty(); }

    int find_node(long kf_id) const;
    int add_node(long kf_id, double t, const SE3 &T_wb, const PoseGraphParams &opt, bool seq_break = false);
    bool add_loop_edge(int i, int j, const Vec3 &dp, double dth, const PoseGraphParams &opt);
    bool optimize(const PoseGraphParams &opt);

    const Node &node(int idx) const { return nodes_[idx]; }
    SE3 pose_wb(int idx) const { return SE3(Rz(nodes_[idx].th) * nodes_[idx].R_rp0, nodes_[idx].p); }
    // Compute 4-DoF map -> odom correction at node idx: p_map = R_z(yaw) * p_odom + t.
    void map_to_odom(int idx, Vec3 *t_mo, double *yaw_mo) const;

    // Evaluate total weighted cost (exposed for numerical verification tests).
    double total_cost(double huber = 0.0) const;

private:
    std::vector<Node> nodes_;
    std::vector<Edge> edges_;
    std::unordered_map<long, int> kf_to_node_;
    size_t n_loops_ = 0;
    int seq_start_ = 0;  // do not add sequential edges across a submap/reloc discontinuity
};

}  // namespace ls
#endif
