#include "lidar2d.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "pose_graph.h"

namespace ls {

bool Lidar2DLog::load(const std::string &path, std::string *err)
{
    scans_.clear();
    std::FILE *f = std::fopen(path.c_str(), "rb");
    if (!f) {
        if (err) *err = "cannot open lidar2d file " + path;
        return false;
    }
    char magic[8] = {};
    if (std::fread(magic, 1, 8, f) != 8 || std::memcmp(magic, "L2D001", 6) != 0) {
        std::fclose(f);
        if (err) *err = "bad magic in lidar2d file " + path;
        return false;
    }
    double M[16] = {};
    uint32_t n_scans = 0;
    if (std::fread(M, sizeof(double), 16, f) != 16 || std::fread(&n_scans, sizeof(uint32_t), 1, f) != 1) {
        std::fclose(f);
        if (err) *err = "truncated header in lidar2d file " + path;
        return false;
    }
    Mat3 R;
    Vec3 t;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) R(r, c) = M[4 * r + c];
        t[r] = M[4 * r + 3];
    }
    T_il_ = SE3(R, t);
    T_il_.orthonormalize();

    scans_.reserve(n_scans);
    for (uint32_t i = 0; i < n_scans; i++) {
        Lidar2DScan s;
        float hdr[5] = {};
        uint32_t nr = 0;
        if (std::fread(&s.t, sizeof(double), 1, f) != 1 ||
            std::fread(hdr, sizeof(float), 5, f) != 5 ||
            std::fread(&nr, sizeof(uint32_t), 1, f) != 1 || nr > 100000) {
            std::fclose(f);
            if (err) *err = "truncated scan in lidar2d file " + path;
            return false;
        }
        s.angle_min = hdr[0];
        s.angle_inc = hdr[1];
        s.time_inc = hdr[2];
        s.range_min = hdr[3];
        s.range_max = hdr[4];
        s.ranges.resize(nr);
        if (nr > 0 && std::fread(s.ranges.data(), sizeof(float), nr, f) != nr) {
            std::fclose(f);
            if (err) *err = "truncated ranges in lidar2d file " + path;
            return false;
        }
        scans_.push_back(std::move(s));
    }
    std::fclose(f);
    return true;
}

void Lidar2DIcp::reset()
{
    grid_.clear();
    history_.clear();
    n_pts_ = 0;
}

std::vector<Vec3> Lidar2DIcp::scan_to_body(const Lidar2DScan &scan, const SE3 &T_il,
                                           int stride, double max_range, double wz)
{
    std::vector<Vec3> pts;
    const int nr = (int)scan.ranges.size();
    const int st = std::max(1, stride);
    pts.reserve(nr / st + 1);
    const double rmin = std::max(0.15, (double)scan.range_min);
    const double rmax = std::min(max_range, (double)scan.range_max);
    for (int i = 0; i < nr; i += st) {
        const float r = scan.ranges[i];
        if (!std::isfinite(r) || r < rmin || r > rmax) continue;
        // Deskew yaw rotation over the scan sweep relative to scan start timestamp
        const double ang = (double)scan.angle_min + i * (double)scan.angle_inc + wz * (i * (double)scan.time_inc);
        const Vec3 pl((double)r * std::cos(ang), (double)r * std::sin(ang), 0.0);
        pts.push_back(T_il * pl);
    }
    return pts;
}

void Lidar2DIcp::add_scan(const std::vector<Vec3> &pts_body, const SE3 &T_wb, int max_scans)
{
    std::vector<Vec2> added;
    added.reserve(pts_body.size());
    for (const Vec3 &pb : pts_body) {
        const Vec3 pw = T_wb * pb;
        const Vec2 q(pw.x(), pw.y());
        const int gx = (int)std::floor(q.x() / kCellM);
        const int gy = (int)std::floor(q.y() / kCellM);
        auto &cell = grid_[cell_key(gx, gy)];
        bool dup = false;
        for (const Vec2 &e : cell) {
            if ((e - q).squaredNorm() < kVoxelM * kVoxelM) {
                dup = true;
                break;
            }
        }
        if (!dup && cell.size() < 12) {
            cell.push_back(q);
            added.push_back(q);
            n_pts_++;
        }
    }
    history_.push_back(std::move(added));
    if ((int)history_.size() > max_scans) {
        // Rebuild cleanly from the sliding window of recent scans
        history_.pop_front();
        grid_.clear();
        n_pts_ = 0;
        for (const auto &sc : history_) {
            for (const Vec2 &q : sc) {
                const int gx = (int)std::floor(q.x() / kCellM);
                const int gy = (int)std::floor(q.y() / kCellM);
                auto &cell = grid_[cell_key(gx, gy)];
                if (cell.size() < 12) {
                    cell.push_back(q);
                    n_pts_++;
                }
            }
        }
    }
}

Lidar2DIcpResult Lidar2DIcp::align(const std::vector<Vec3> &pts_body, const SE3 &T_wb_init,
                                   double max_corr_m, double sigma_m, int max_iters) const
{
    Lidar2DIcpResult res;
    res.T_wb = T_wb_init;
    if (grid_.empty() || pts_body.size() < 20) return res;

    double yaw = PoseGraph::yaw_of_R(T_wb_init.R);
    const Mat3 R_rp = PoseGraph::Rz(-yaw) * T_wb_init.R;  // preserve VIO roll/pitch
    Vec3 tw = T_wb_init.t;

    const double max_d2 = max_corr_m * max_corr_m;
    const double huber = 0.15;
    const int rad_cells = std::max(1, (int)std::ceil(max_corr_m / kCellM));
    const double inv_s2 = 1.0 / (sigma_m * sigma_m);

    Mat3 H_final = Mat3::Zero();
    int n_inl = 0;
    double sum_e2 = 0.0;

    for (int it = 0; it < max_iters; it++) {
        const Mat3 Rwb = PoseGraph::Rz(yaw) * R_rp;
        Mat3 H = Mat3::Zero();
        Vec3 g = Vec3::Zero();
        n_inl = 0;
        sum_e2 = 0.0;

        for (const Vec3 &pb : pts_body) {
            const Vec3 r3 = Rwb * pb;
            const Vec2 pw(r3.x() + tw.x(), r3.y() + tw.y());
            const int gx = (int)std::floor(pw.x() / kCellM);
            const int gy = (int)std::floor(pw.y() / kCellM);

            // Find 2 nearest neighbors in the local grid
            double d1 = max_d2, d2 = max_d2;
            Vec2 q1 = Vec2::Zero(), q2 = Vec2::Zero();
            bool has1 = false, has2 = false;
            for (int dx = -rad_cells; dx <= rad_cells; dx++) {
                for (int dy = -rad_cells; dy <= rad_cells; dy++) {
                    auto itc = grid_.find(cell_key(gx + dx, gy + dy));
                    if (itc == grid_.end()) continue;
                    for (const Vec2 &q : itc->second) {
                        const double d = (q - pw).squaredNorm();
                        if (d < d1) {
                            d2 = d1; q2 = q1; has2 = has1;
                            d1 = d;  q1 = q;  has1 = true;
                        } else if (d < d2) {
                            d2 = d;  q2 = q;  has2 = true;
                        }
                    }
                }
            }
            if (!has1) continue;

            // Point-to-line normal from (q2 - q1), fallback to point-to-point if degenerate
            Vec2 n_vec;
            if (has2) {
                const Vec2 seg = q2 - q1;
                const double sl = seg.norm();
                if (sl > 0.02 && sl < 0.5) {
                    n_vec = Vec2(-seg.y() / sl, seg.x() / sl);
                } else {
                    const Vec2 diff = pw - q1;
                    const double dl = diff.norm();
                    if (dl < 1e-6) continue;
                    n_vec = diff / dl;
                }
            } else {
                const Vec2 diff = pw - q1;
                const double dl = diff.norm();
                if (dl < 1e-6) continue;
                n_vec = diff / dl;
            }

            const double e = n_vec.dot(pw - q1);
            const double ae = std::abs(e);
            const double w = (ae <= huber ? 1.0 : huber / ae) * inv_s2;
            // d(pw)/d(tx, ty, dyaw) = [I2, (-r3.y, r3.x)^T]
            const Vec3 J(n_vec.x(), n_vec.y(), -n_vec.x() * r3.y() + n_vec.y() * r3.x());
            H += w * (J * J.transpose());
            g -= w * e * J;
            n_inl++;
            sum_e2 += e * e;
        }

        H_final = H;
        if (n_inl < 15) return res;
        // Damped 3x3 solve
        Mat3 Hd = H;
        Hd.diagonal() += Vec3(1e-3, 1e-3, 1e-3);
        const Vec3 dx = Hd.ldlt().solve(g);
        if (!dx.allFinite()) return res;
        tw.x() += dx.x();
        tw.y() += dx.y();
        yaw = PoseGraph::wrap_angle(yaw + dx.z());
        if (dx.head<2>().norm() < 1e-4 && std::abs(dx.z()) < 1e-4) break;
    }

    // Check translation degeneracy eigenvalues of 2x2 symmetric H_final(0:2, 0:2)
    const double ha = H_final(0, 0), hb = H_final(0, 1), hc = H_final(1, 1);
    res.min_eig_xy = 0.5 * ((ha + hc) - std::hypot(ha - hc, 2.0 * hb));
    res.n_inliers = n_inl;
    res.inlier_ratio = (double)n_inl / (double)pts_body.size();
    res.rmse = n_inl > 0 ? std::sqrt(sum_e2 / n_inl) : 1e9;
    res.T_wb = SE3(PoseGraph::Rz(yaw) * R_rp, tw);
    res.Lambda = H_final;
    res.ok = (n_inl >= 20 && res.inlier_ratio >= 0.35 && res.rmse < 0.15);
    return res;
}

}  // namespace ls
