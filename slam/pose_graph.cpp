#include "pose_graph.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

namespace ls {

void PoseGraph::clear()
{
    nodes_.clear();
    edges_.clear();
    kf_to_node_.clear();
    n_loops_ = 0;
    seq_start_ = 0;
}

int PoseGraph::find_node(long kf_id) const
{
    auto it = kf_to_node_.find(kf_id);
    return it == kf_to_node_.end() ? -1 : it->second;
}

int PoseGraph::add_node(long kf_id, double t, const SE3 &T_wb, const PoseGraphParams &opt, bool seq_break)
{
    auto it = kf_to_node_.find(kf_id);
    if (it != kf_to_node_.end()) return it->second;

    const int idx = (int)nodes_.size();
    if (seq_break) seq_start_ = idx;
    Node n;
    n.kf_id = kf_id;
    n.t = t;
    n.th0 = yaw_of_R(T_wb.R);
    n.p0 = T_wb.t;
    n.R_rp0 = Rz(-n.th0) * T_wb.R;

    if (idx == 0 || seq_break) {
        n.th = n.th0;
        n.p = n.p0;
    } else {
        // Propagate the previous node's correction onto the raw odom delta.
        const Node &q = nodes_.back();
        const double dy = wrap_angle(q.th - q.th0);
        n.th = wrap_angle(n.th0 + dy);
        n.p = q.p + Rz(dy) * (n.p0 - q.p0);
    }

    nodes_.push_back(n);
    kf_to_node_[kf_id] = idx;

    const int q0 = std::max(seq_start_, idx - std::max(1, opt.nseq));
    for (int q = q0; q < idx; q++) {
        const Node &nq = nodes_[q];
        const Vec3 dp = Rz(-nq.th0) * (n.p0 - nq.p0);
        const double dth = wrap_angle(n.th0 - nq.th0);
        const double dist = dp.norm();
        const double sp = std::max(opt.sp_min, opt.sp_per_m * dist);
        const double sth = std::max(opt.sth_min_deg, opt.sth_per_m_deg * dist) * M_PI / 180.0;
        Edge e;
        e.i = q;
        e.j = idx;
        e.dp = dp;
        e.dth = dth;
        e.inv_sp2 = 1.0 / (sp * sp);
        e.inv_sth2 = 1.0 / (sth * sth);
        e.is_loop = false;
        edges_.push_back(e);
    }
    return idx;
}

bool PoseGraph::add_loop_edge(int i, int j, const Vec3 &dp, double dth, const PoseGraphParams &opt)
{
    if (i < 0 || j < 0 || i >= (int)nodes_.size() || j >= (int)nodes_.size() || i == j) return false;
    if (!dp.allFinite() || !std::isfinite(dth)) return false;
    const double sp = std::max(1e-4, opt.loop_sp);
    const double sth = std::max(1e-4, opt.loop_sth_deg * M_PI / 180.0);
    Edge e;
    e.i = i;
    e.j = j;
    e.dp = dp;
    e.dth = wrap_angle(dth);
    e.inv_sp2 = 1.0 / (sp * sp);
    e.inv_sth2 = 1.0 / (sth * sth);
    e.is_loop = true;
    edges_.push_back(e);
    n_loops_++;
    return true;
}

void PoseGraph::map_to_odom(int idx, Vec3 *t_mo, double *yaw_mo) const
{
    const Node &n = nodes_[idx];
    const double dy = wrap_angle(n.th - n.th0);
    *yaw_mo = dy;
    *t_mo = n.p - Rz(dy) * n.p0;
}

double PoseGraph::total_cost(double huber) const
{
    double cost = 0.0;
    for (const Edge &e : edges_) {
        const Node &ni = nodes_[e.i];
        const Node &nj = nodes_[e.j];
        const Vec3 rp = Rz(-ni.th) * (nj.p - ni.p) - e.dp;
        const double rth = wrap_angle(nj.th - ni.th - e.dth);
        const double e2 = e.inv_sp2 * rp.squaredNorm() + e.inv_sth2 * rth * rth;
        if (e.is_loop && huber > 0.0) {
            const double m = std::sqrt(e2);
            if (m > huber)
                cost += huber * (2.0 * m - huber) * 0.5;
            else
                cost += 0.5 * e2;
        } else {
            cost += 0.5 * e2;
        }
    }
    return cost;
}

bool PoseGraph::optimize(const PoseGraphParams &opt)
{
    const int N = (int)nodes_.size();
    if (N < 2 || n_loops_ == 0) return true;

    const int dim = 4 * N;
    std::vector<Eigen::Triplet<double>> triplets;
    triplets.reserve(edges_.size() * 64 + dim);
    Eigen::VectorXd g(dim);

    // Save initial state to guard against numerical divergence.
    std::vector<double> th_bak(N);
    std::vector<Vec3> p_bak(N);
    for (int i = 0; i < N; i++) th_bak[i] = nodes_[i].th, p_bak[i] = nodes_[i].p;

    for (int it = 0; it < opt.gn_iters; it++) {
        triplets.clear();
        g.setZero();

        // Fix gauge at node 0 and add tiny diagonal regularization for SPD safety.
        for (int d = 0; d < 4; d++) triplets.emplace_back(d, d, 1e10);
        for (int d = 4; d < dim; d++) triplets.emplace_back(d, d, 1e-9);

        for (const Edge &e : edges_) {
            const Node &ni = nodes_[e.i];
            const Node &nj = nodes_[e.j];
            const Mat3 Rti = Rz(-ni.th);
            const Vec3 v = Rti * (nj.p - ni.p);
            const Vec3 rp = v - e.dp;
            const double rth = wrap_angle(nj.th - ni.th - e.dth);

            double w_rob = 1.0;
            if (e.is_loop && opt.huber > 0.0) {
                const double m = std::sqrt(e.inv_sp2 * rp.squaredNorm() + e.inv_sth2 * rth * rth);
                if (m > opt.huber) w_rob = opt.huber / m;
            }
            const double wp = w_rob * e.inv_sp2;
            const double wth = w_rob * e.inv_sth2;

            // Residual vector r = [rp(3); rth(1)].
            // State ordering per node: [th, px, py, pz].
            // Ji (4x4): d(rp)/d(th_i) = [v.y, -v.x, 0]^T, d(rp)/d(p_i) = -Rti, d(rth)/d(th_i) = -1.
            // Jj (4x4): d(rp)/d(th_j) = 0,               d(rp)/d(p_j) =  Rti, d(rth)/d(th_j) = +1.
            Eigen::Matrix4d Ji = Eigen::Matrix4d::Zero();
            Ji(0, 0) = v.y();
            Ji(1, 0) = -v.x();
            Ji.block<3, 3>(0, 1) = -Rti;
            Ji(3, 0) = -1.0;

            Eigen::Matrix4d Jj = Eigen::Matrix4d::Zero();
            Jj.block<3, 3>(0, 1) = Rti;
            Jj(3, 0) = 1.0;

            Eigen::Vector4d r;
            r << rp.x(), rp.y(), rp.z(), rth;

            Eigen::Vector4d W;
            W << wp, wp, wp, wth;

            const Eigen::Matrix4d WJi = W.asDiagonal() * Ji;
            const Eigen::Matrix4d WJj = W.asDiagonal() * Jj;
            const Eigen::Matrix4d Hii = Ji.transpose() * WJi;
            const Eigen::Matrix4d Hij = Ji.transpose() * WJj;
            const Eigen::Matrix4d Hjj = Jj.transpose() * WJj;
            const Eigen::Vector4d gi = Ji.transpose() * (W.asDiagonal() * r);
            const Eigen::Vector4d gj = Jj.transpose() * (W.asDiagonal() * r);

            const int bi = 4 * e.i;
            const int bj = 4 * e.j;
            g.segment<4>(bi) += gi;
            g.segment<4>(bj) += gj;

            // Fill lower triangular part for Eigen::SimplicialLDLT (default Lower).
            for (int r0 = 0; r0 < 4; r0++) {
                for (int c0 = 0; c0 <= r0; c0++) {
                    triplets.emplace_back(bi + r0, bi + c0, Hii(r0, c0));
                    triplets.emplace_back(bj + r0, bj + c0, Hjj(r0, c0));
                }
            }
            if (bi > bj) {
                for (int r0 = 0; r0 < 4; r0++)
                    for (int c0 = 0; c0 < 4; c0++) triplets.emplace_back(bi + r0, bj + c0, Hij(r0, c0));
            } else {
                for (int r0 = 0; r0 < 4; r0++)
                    for (int c0 = 0; c0 < 4; c0++) triplets.emplace_back(bj + r0, bi + c0, Hij(c0, r0));
            }
        }

        Eigen::SparseMatrix<double> H(dim, dim);
        H.setFromTriplets(triplets.begin(), triplets.end());
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
        solver.compute(H);
        if (solver.info() != Eigen::Success) {
            for (int i = 0; i < N; i++) nodes_[i].th = th_bak[i], nodes_[i].p = p_bak[i];
            return false;
        }
        const Eigen::VectorXd dx = solver.solve(-g);
        if (solver.info() != Eigen::Success || !dx.allFinite()) {
            for (int i = 0; i < N; i++) nodes_[i].th = th_bak[i], nodes_[i].p = p_bak[i];
            return false;
        }

        double max_step = 0.0;
        for (int i = 0; i < N; i++) {
            const double dth = dx(4 * i);
            const Vec3 dp = dx.segment<3>(4 * i + 1);
            nodes_[i].th = wrap_angle(nodes_[i].th + dth);
            nodes_[i].p += dp;
            max_step = std::max(max_step, std::abs(dth));
            max_step = std::max(max_step, dp.lpNorm<Eigen::Infinity>());
        }
        if (max_step < 1e-6) break;
    }
    return true;
}

}  // namespace ls
