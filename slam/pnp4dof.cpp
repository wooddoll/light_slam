#include "pnp4dof.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "frame.h"
#include "optimizer.h"

namespace ls {

namespace {

// Deterministic PRNG (splitmix64) so RANSAC never touches global RNG state.
struct Rng64 {
    uint64_t s;
    explicit Rng64(uint64_t seed) : s(seed ? seed : 0x9e3779b97f4a7c15ULL) {}
    uint64_t next()
    {
        uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    int uniform(int n) { return (int)(next() % (uint64_t)n); }
};

// Build orthonormal basis R_t (camera <- gravity-aligned) with R_t * e_z = up_c.
Mat3 tilt_basis(const Vec3 &up_c_in)
{
    const Vec3 u = up_c_in.normalized();
    const Vec3 ref = std::abs(u.x()) < 0.9 ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
    const Vec3 ex = (ref - ref.dot(u) * u).normalized();
    const Vec3 ey = u.cross(ex);
    Mat3 Rt;
    Rt.col(0) = ex;
    Rt.col(1) = ey;
    Rt.col(2) = u;
    return Rt;
}

// Two unit vectors perpendicular to unit bearing g.
void perp_basis(const Vec3 &g, Vec3 *u0, Vec3 *u1)
{
    const Vec3 ref = std::abs(g.x()) < 0.9 ? Vec3(1, 0, 0) : Vec3(0, 1, 0);
    *u0 = (ref - ref.dot(g) * g).normalized();
    *u1 = g.cross(*u0);
}

// Bearing squared-sine error: 1 - (Xc . f)^2 / ||Xc||^2, or -1 if behind camera / negative depth.
inline double bearing_err2(const SE3 &T_cw, const Vec3 &X, const Vec3 &f)
{
    const Vec3 Xc = T_cw * X;
    if (Xc.z() <= 0.05) return -1.0;
    const double d = Xc.dot(f);
    if (d <= 0.0) return -1.0;
    const double n2 = Xc.squaredNorm();
    if (n2 <= 1e-12) return -1.0;
    const double e2 = 1.0 - (d * d) / n2;
    return e2 < 0.0 ? 0.0 : e2;
}

inline bool poses_distinct(const SE3 &A, const SE3 &B, double cos_rot_thr, double dist2_thr)
{
    const double tr = (A.R.transpose() * B.R).trace();
    const double cos_ang = 0.5 * (tr - 1.0);
    if (cos_ang < cos_rot_thr) return true;
    const Vec3 dc = A.center() - B.center();
    return dc.squaredNorm() > dist2_thr;
}

inline int ransac_needed(double ratio, int k, double log1mp, int cap)
{
    if (ratio <= 0.0) return cap;
    if (ratio >= 1.0) return 1;
    const double p_good = std::pow(ratio, k);
    if (p_good >= 1.0 - 1e-12) return 1;
    const double denom = std::log(1.0 - p_good);
    if (denom >= -1e-12) return cap;
    const double need = log1mp / denom;
    if (need >= (double)cap) return cap;
    return std::max(1, (int)std::ceil(need));
}

struct Hyp {
    SE3 T_cw;
    double cost = 1e30;
    int support = 0;
};

}  // namespace

int solve_p2p_up(const Vec3 &f0, const Vec3 &X0, const Vec3 &f1, const Vec3 &X1,
                 const Vec3 &up_c, SE3 out[2])
{
    if (!up_c.allFinite() || up_c.norm() < 0.5) return 0;
    const Mat3 Rt = tilt_basis(up_c);
    const Vec3 g[2] = {(Rt.transpose() * f0).normalized(), (Rt.transpose() * f1).normalized()};
    const Vec3 X[2] = {X0, X1};

    // Equations for i in {0, 1}, k in {0, 1}:
    //   u_{ik}^T (R_z(yaw) X_i + t') = 0
    // where R_z(yaw) X_i = [x c - y s, x s + y c, z]^T.
    // Write as a_r * c + b_r * s + U_r . t' = rhs_r  (r = 0..3).
    double a[4], b[4], rhs[4];
    Eigen::Matrix<double, 4, 3> U;
    for (int i = 0; i < 2; i++) {
        Vec3 u0, u1;
        perp_basis(g[i], &u0, &u1);
        const Vec3 uv[2] = {u0, u1};
        const double x = X[i].x(), y = X[i].y(), z = X[i].z();
        for (int k = 0; k < 2; k++) {
            const int r = 2 * i + k;
            const Vec3 &u = uv[k];
            a[r] = u.x() * x + u.y() * y;
            b[r] = -u.x() * y + u.y() * x;
            U.row(r) = u.transpose();
            rhs[r] = -u.z() * z;
        }
    }

    // Left null vector nv of 4x3 matrix U via signed 3x3 minors (nv^T U = 0).
    double nv[4];
    for (int r = 0; r < 4; r++) {
        Mat3 M;
        int mr = 0;
        for (int j = 0; j < 4; j++) {
            if (j == r) continue;
            M.row(mr++) = U.row(j);
        }
        nv[r] = ((r & 1) ? -1.0 : 1.0) * M.determinant();
    }
    const double nv_norm = std::sqrt(nv[0] * nv[0] + nv[1] * nv[1] + nv[2] * nv[2] + nv[3] * nv[3]);
    if (nv_norm < 1e-12) return 0;

    double al = 0.0, be = 0.0, ga = 0.0;
    for (int r = 0; r < 4; r++) {
        al += nv[r] * a[r];
        be += nv[r] * b[r];
        ga += nv[r] * rhs[r];
    }
    const double r2 = al * al + be * be;
    if (r2 < 1e-18) return 0;

    // Intersect al * c + be * s = ga with c^2 + s^2 = 1.
    const double disc = r2 - ga * ga;
    if (disc < -1e-3 * r2) return 0;
    const double sq = disc > 0.0 ? std::sqrt(disc) : 0.0;
    const int n_cand = sq > 1e-9 * std::sqrt(r2) ? 2 : 1;

    // Normal equations matrix for t': (U^T U) t' = U^T (rhs - a c - b s).
    const Mat3 UtU = U.transpose() * U;
    Eigen::LDLT<Mat3> ldlt(UtU);
    if (ldlt.info() != Eigen::Success) return 0;

    int n_sol = 0;
    for (int si = 0; si < n_cand; si++) {
        const double sign = si == 0 ? 1.0 : -1.0;
        const double c = (al * ga + sign * be * sq) / r2;
        const double s = (be * ga - sign * al * sq) / r2;
        Eigen::Vector4d v;
        for (int r = 0; r < 4; r++) v(r) = rhs[r] - a[r] * c - b[r] * s;
        const Vec3 tp = ldlt.solve(U.transpose() * v);
        if (!tp.allFinite()) continue;

        Mat3 Rz;
        Rz << c, -s, 0.0,
              s,  c, 0.0,
              0.0, 0.0, 1.0;
        const Mat3 R_cw = Rt * Rz;
        const Vec3 t_cw = Rt * tp;
        const SE3 T(R_cw, t_cw);

        // Positive depth and positive bearing alignment on both minimal points.
        const Vec3 Xc0 = T * X0;
        const Vec3 Xc1 = T * X1;
        if (Xc0.z() <= 0.05 || Xc1.z() <= 0.05) continue;
        if (Xc0.dot(f0) <= 0.0 || Xc1.dot(f1) <= 0.0) continue;
        out[n_sol++] = T;
    }
    return n_sol;
}

Pnp4Result solve_pnp_4dof(const Features &f, const std::vector<std::pair<int, MapPoint *>> &matches,
                          const PinholeCamera &cam, const Pyramid &pyr, const Vec3 &up_c_in,
                          const Pnp4Options &opt, uint64_t rng_seed)
{
    Pnp4Result res;
    const int N = (int)matches.size();
    if (N < std::max(3, opt.min_inliers) || !up_c_in.allFinite() || up_c_in.norm() < 0.5) {
        res.reject_reason = 1;
        return res;
    }

    const Vec3 up_c = up_c_in.normalized();
    const double focal = 0.5 * (cam.fx + cam.fy);
    const double thr = opt.reproj_px / std::max(1.0, focal);
    const double thr2 = thr * thr;
    const double tilt_rad = opt.tilt_sigma_deg * M_PI / 180.0;
    const double thr2h = thr2 + (2.0 * tilt_rad) * (2.0 * tilt_rad);
    const double cos_sep = 1.0 - 0.5 * (5.0 * thr) * (5.0 * thr);
    const double cos_rival_rot = std::cos(opt.rival_rot_deg * M_PI / 180.0);
    const double rival_dist2 = opt.rival_dist * opt.rival_dist;
    const double log1mp = std::log(1.0 - std::min(0.999999, std::max(0.5, opt.confidence)));

    std::vector<Vec3> bearings(N), pts(N);
    for (int i = 0; i < N; i++) {
        const Vec2 xn = cam.normalize(f.kpu[matches[i].first]);
        bearings[i] = Vec3(xn.x(), xn.y(), 1.0).normalized();
        pts[i] = matches[i].second->X;
    }

    constexpr int kList = 8;
    std::vector<Hyp> hyps;
    hyps.reserve(kList);

    auto record_hyp = [&](const SE3 &T, double cost, int sup) {
        for (auto &h : hyps) {
            if (!poses_distinct(h.T_cw, T, cos_rival_rot, rival_dist2)) {
                if (cost < h.cost) h = {T, cost, sup};
                return;
            }
        }
        if ((int)hyps.size() < kList) {
            hyps.push_back({T, cost, sup});
        } else {
            int worst = 0;
            for (int i = 1; i < (int)hyps.size(); i++)
                if (hyps[i].cost > hyps[worst].cost) worst = i;
            if (cost < hyps[worst].cost) hyps[worst] = {T, cost, sup};
        }
    };

    auto eval_hyp = [&](const SE3 &T, double *cost_out, int *sup_out) {
        double cost = 0.0;
        int sup = 0;
        for (int i = 0; i < N; i++) {
            const double e2 = bearing_err2(T, pts[i], bearings[i]);
            if (e2 >= 0.0 && e2 < thr2h) {
                cost += e2;
                sup++;
            } else {
                cost += thr2h;
            }
        }
        *cost_out = cost;
        *sup_out = sup;
    };

    Rng64 rng(rng_seed);
    int best_sup = 0;
    double best_cost = 1e30;
    int max_it = opt.max_iter;

    // 1. Main RANSAC loop (2-point solver + 1 check point, K = 3).
    for (int it = 0; it < max_it; it++) {
        const int i0 = rng.uniform(N);
        int i1 = rng.uniform(N - 1);
        if (i1 >= i0) i1++;
        int i2 = rng.uniform(N - 2);
        if (i2 >= std::min(i0, i1)) i2++;
        if (i2 >= std::max(i0, i1)) i2++;

        if (bearings[i0].dot(bearings[i1]) > cos_sep) continue;

        SE3 sols[2];
        const int ns = solve_p2p_up(bearings[i0], pts[i0], bearings[i1], pts[i1], up_c, sols);
        for (int s = 0; s < ns; s++) {
            const double e2_chk = bearing_err2(sols[s], pts[i2], bearings[i2]);
            if (e2_chk < 0.0 || e2_chk >= thr2h) continue;
            double cost = 0.0;
            int sup = 0;
            eval_hyp(sols[s], &cost, &sup);
            if (sup < 3) continue;
            record_hyp(sols[s], cost, sup);
            if (cost < best_cost) {
                best_cost = cost;
                if (sup > best_sup) {
                    best_sup = sup;
                    const int need = ransac_needed((double)best_sup / N, 3, log1mp, opt.max_iter);
                    max_it = std::max(opt.min_iter, std::min(max_it, need));
                }
            }
        }
    }

    if (hyps.empty()) {
        res.reject_reason = 1;
        return res;
    }

    // Pick lowest-cost primary hypothesis.
    int best_idx = 0;
    for (int i = 1; i < (int)hyps.size(); i++)
        if (hyps[i].cost < hyps[best_idx].cost) best_idx = i;
    const Hyp best_h = hyps[best_idx];

    // 2. Competitive hypothesis (rival) search on outliers of the best hypothesis.
    if (opt.rival_iter > 0 && opt.rival_ratio > 0.0) {
        std::vector<int> out_idx;
        out_idx.reserve(N);
        for (int i = 0; i < N; i++) {
            const double e2 = bearing_err2(best_h.T_cw, pts[i], bearings[i]);
            if (e2 < 0.0 || e2 >= thr2h) out_idx.push_back(i);
        }
        const int nout = (int)out_idx.size();
        const double target = (double)best_h.support / opt.rival_ratio;
        if (nout >= 3 && target <= (double)nout) {
            const int nr = std::clamp(ransac_needed(target / nout, 3, log1mp, opt.rival_iter), 10, opt.rival_iter);
            for (int it = 0; it < nr; it++) {
                const int a0 = rng.uniform(nout);
                int a1 = rng.uniform(nout - 1);
                if (a1 >= a0) a1++;
                int a2 = rng.uniform(nout - 2);
                if (a2 >= std::min(a0, a1)) a2++;
                if (a2 >= std::max(a0, a1)) a2++;
                const int i0 = out_idx[a0], i1 = out_idx[a1], i2 = out_idx[a2];
                if (bearings[i0].dot(bearings[i1]) > cos_sep) continue;
                SE3 sols[2];
                const int ns = solve_p2p_up(bearings[i0], pts[i0], bearings[i1], pts[i1], up_c, sols);
                for (int s = 0; s < ns; s++) {
                    const double e2_chk = bearing_err2(sols[s], pts[i2], bearings[i2]);
                    if (e2_chk < 0.0 || e2_chk >= thr2h) continue;
                    double cost = 0.0;
                    int sup = 0;
                    eval_hyp(sols[s], &cost, &sup);
                    if (sup < 3) continue;
                    record_hyp(sols[s], cost, sup);
                }
            }
        }
    }

    // Re-identify best and best distinct rival after rival search.
    best_idx = 0;
    for (int i = 1; i < (int)hyps.size(); i++)
        if (hyps[i].cost < hyps[best_idx].cost) best_idx = i;

    int rival_idx = -1;
    for (int i = 0; i < (int)hyps.size(); i++) {
        if (i == best_idx) continue;
        if (!poses_distinct(hyps[best_idx].T_cw, hyps[i].T_cw, cos_rival_rot, rival_dist2)) continue;
        if (rival_idx < 0 || hyps[i].support > hyps[rival_idx].support ||
            (hyps[i].support == hyps[rival_idx].support && hyps[i].cost < hyps[rival_idx].cost))
            rival_idx = i;
    }

    auto refine_and_collect = [&](const SE3 &T_init, SE3 *T_out,
                                  std::vector<std::pair<int, MapPoint *>> *inl_out) -> bool {
        inl_out->clear();
        SE3 T_cur = T_init;
        if (opt.refine) {
            Frame tmp;
            tmp.id = 0;
            tmp.t = 0;
            tmp.f = std::shared_ptr<const Features>(&f, [](const Features *) {});
            tmp.T_cw = T_init;
            tmp.reset_matches();
            int n_seed = 0;
            for (int i = 0; i < N; i++) {
                const double e2 = bearing_err2(T_init, pts[i], bearings[i]);
                if (e2 >= 0.0 && e2 < thr2h) {
                    tmp.mps[matches[i].first] = matches[i].second;
                    n_seed++;
                }
            }
            if (n_seed < 4) return false;
            const int n_opt = optimize_pose(tmp, cam, pyr, 5.991, nullptr);
            if (n_opt < 4 || !tmp.T_cw.R.allFinite() || !tmp.T_cw.t.allFinite()) return false;
            T_cur = tmp.T_cw;
        }
        *T_out = T_cur;
        for (int i = 0; i < N; i++) {
            const double e2 = bearing_err2(T_cur, pts[i], bearings[i]);
            if (e2 >= 0.0 && e2 <= thr2) inl_out->push_back(matches[i]);
        }
        return true;
    };

    // 3. Refine primary hypothesis and collect strict inliers.
    SE3 T_best;
    std::vector<std::pair<int, MapPoint *>> inl_best;
    if (!refine_and_collect(hyps[best_idx].T_cw, &T_best, &inl_best)) {
        res.reject_reason = 4;
        return res;
    }
    res.T_cw = T_best;
    res.inliers = std::move(inl_best);
    res.best_support = (int)res.inliers.size();

    // Tilt gate against up_c.
    const double cos_tilt = std::clamp(T_best.R.col(2).dot(up_c), -1.0, 1.0);
    res.tilt_err_deg = std::acos(cos_tilt) * 180.0 / M_PI;
    if (opt.max_tilt_deg > 0.0 && res.tilt_err_deg > opt.max_tilt_deg) {
        res.reject_reason = 5;
        return res;
    }

    // Inlier count and ratio gates.
    if ((int)res.inliers.size() < opt.min_inliers) {
        res.reject_reason = 1;
        return res;
    }
    if ((double)res.inliers.size() < opt.min_ratio * N) {
        res.reject_reason = 2;
        return res;
    }

    // 4. Refine best rival hypothesis (if any) and re-check distinctness & ratio.
    int rival_inl = 0;
    if (rival_idx >= 0) {
        SE3 T_riv;
        std::vector<std::pair<int, MapPoint *>> inl_riv;
        if (refine_and_collect(hyps[rival_idx].T_cw, &T_riv, &inl_riv)) {
            if (poses_distinct(T_best, T_riv, cos_rival_rot, rival_dist2)) rival_inl = (int)inl_riv.size();
        } else {
            // Unrefinable rival: fall back to its RANSAC support if distinct.
            if (poses_distinct(T_best, hyps[rival_idx].T_cw, cos_rival_rot, rival_dist2))
                rival_inl = hyps[rival_idx].support;
        }
    }
    res.rival_inliers = rival_inl;
    if (opt.rival_ratio > 0.0 && rival_inl > 0 && (double)rival_inl * opt.rival_ratio > (double)res.inliers.size()) {
        res.reject_reason = 3;
        return res;
    }

    // 5. Optional 2D spatial spread gate (sqrt(var_u + var_v) in pixels).
    if (!res.inliers.empty()) {
        Vec2 mean = Vec2::Zero();
        for (const auto &m : res.inliers) mean += f.kpu[m.first];
        mean /= (double)res.inliers.size();
        double v2 = 0.0;
        for (const auto &m : res.inliers) v2 += (f.kpu[m.first] - mean).squaredNorm();
        res.spread_px = std::sqrt(v2 / (double)res.inliers.size());
    }
    if (opt.min_spread_px > 0.0 && res.spread_px < opt.min_spread_px) {
        res.reject_reason = 6;
        return res;
    }

    res.ok = true;
    res.reject_reason = 0;
    return res;
}

}  // namespace ls
