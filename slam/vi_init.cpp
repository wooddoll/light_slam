#include "vi_init.h"

#include <cmath>

#include <Eigen/Dense>

namespace ls {

namespace {

// tangent basis of a unit vector
Eigen::Matrix<double, 3, 2> tangent(const Vec3 &g)
{
    const Vec3 a = std::abs(g.x()) < 0.9 ? Vec3::UnitX() : Vec3::UnitY();
    const Vec3 b1 = (a - g * g.dot(a)).normalized(), b2 = g.cross(b1);
    Eigen::Matrix<double, 3, 2> B;
    B << b1, b2;
    return B;
}

}  // namespace

ViInitResult vi_init_align(const std::vector<ViInitKf> &kfs, const SE3 &T_bc, const std::vector<ImuSample> &imu,
                           const ViInitOptions &o)
{
    ViInitResult res;
    const int n = (int)kfs.size();
    if (n < 3) return res;
    const Mat3 R_cb = T_bc.R.transpose();
    const Vec3 p_cb = -R_cb * T_bc.t;  // body origin in the camera frame
    std::vector<Mat3> Rb(n);           // R_wb (visual world)
    std::vector<Vec3> c(n), a(n);      // camera centre (visual scale), lever arm R_wc p_cb (metric)
    for (int k = 0; k < n; k++) {
        const Mat3 R_wc = kfs[k].T_cw.R.transpose();
        Rb[k] = R_wc * R_cb;
        c[k] = kfs[k].T_cw.center();
        a[k] = R_wc * p_cb;
    }
    std::vector<ImuPreint> pre(n - 1);
    auto integrate_all = [&](const Vec3 &bg) {
        for (int k = 0; k + 1 < n; k++)
            if (!preintegrate(imu, kfs[k].t, kfs[k + 1].t, Vec3::Zero(), bg, o.noise, &pre[k])) return false;
        return true;
    };
    // 1. gyro bias
    Vec3 bg = (o.bg_known || o.bg_prior_sigma > 0.0) ? o.bg0 : Vec3::Zero();
    if (!integrate_all(bg)) return res;
    for (int it = 0; it < (o.bg_known ? 0 : o.bg_iters); it++) {
        Mat3 A = Mat3::Zero();
        Vec3 b = Vec3::Zero();
        for (int k = 0; k + 1 < n; k++) {
            const Vec3 r = so3_log(pre[k].dR.transpose() * Rb[k].transpose() * Rb[k + 1]);
            const Mat3 &J = pre[k].J_R_bg;  // r(bg + d) ~ r - J d
            A += J.transpose() * J;
            b += J.transpose() * r;
        }
        if (o.bg_prior_sigma > 0.0) {
            const double w2 = 1.0 / (o.bg_prior_sigma * o.bg_prior_sigma);
            A += w2 * Mat3::Identity();
            b -= w2 * (bg - o.bg0);
        }
        const Vec3 d = A.ldlt().solve(b);
        if (!d.allFinite()) return res.status = -2, res;
        bg += d;
        if (!integrate_all(bg)) return res;
    }
    res.bg = bg;
    {
        double se = 0;
        for (int k = 0; k + 1 < n; k++) se += so3_log(pre[k].dR.transpose() * Rb[k].transpose() * Rb[k + 1]).squaredNorm();
        res.rot_rms_deg = std::sqrt(se / (n - 1)) * 180.0 / M_PI;
    }
    if (bg.norm() > o.max_bg) return res.status = -4, res;

    // 2./3. velocities, gravity (3 free, then 2-DoF tangent), scale
    const int nv = 3 * n;
    double s_sig = 0.0;  // scale standard deviation of the last solve (residual variance x (M^T M)^-1)
    auto solve = [&](bool refine, const Vec3 &gdir, Eigen::VectorXd *x, double *cond, double *dv_rms, double *dp_rms, bool gfix = false) {
        const bool wba = refine && o.estimate_ba;
        const int ng = gfix ? 0 : refine ? 2 : 3;
        const int ns = o.scale_known ? 0 : 1;
        const int is = nv + ng, iba = is + ns, N = iba + (wba ? 3 : 0);
        const int n_prior = (wba && o.ba_prior_sigma > 0) ? 3 : 0;
        const Eigen::Matrix<double, 3, 2> B = tangent(gdir);
        Eigen::MatrixXd M = Eigen::MatrixXd::Zero(6 * (n - 1) + n_prior, N);
        Eigen::VectorXd y = Eigen::VectorXd::Zero(6 * (n - 1) + n_prior);
        for (int k = 0; k + 1 < n; k++) {
            const double dt = pre[k].dt;
            const Mat3 Rit = Rb[k].transpose();
            const int r0 = 6 * k;
            // dv: R_i^T (v_j - v_i + G dt) = dv
            M.block<3, 3>(r0, 3 * k) = -Rit;
            M.block<3, 3>(r0, 3 * (k + 1)) = Rit;
            Mat3 MG = Rit * dt;
            y.segment<3>(r0) = pre[k].dv;
            if (wba) M.block<3, 3>(r0, iba) = -pre[k].J_v_ba;  // dv + J_v_ba b_a
            if (gfix) {
                y.segment<3>(r0) -= MG * gdir * o.g_norm;
            } else if (refine) {
                M.block<3, 2>(r0, nv) = MG * B;
                y.segment<3>(r0) -= MG * gdir * o.g_norm;
            } else {
                M.block<3, 3>(r0, nv) = MG;
            }
            // dp: R_i^T (s (c_j - c_i) + (a_j - a_i) - v_i dt + G dt^2 / 2) = dp
            M.block<3, 3>(r0 + 3, 3 * k) = -Rit * dt;
            MG = Rit * (0.5 * dt * dt);
            if (o.scale_known) {
                y.segment<3>(r0 + 3) = pre[k].dp - Rit * (a[k + 1] - a[k]) - Rit * (o.scale0 * (c[k + 1] - c[k]));
            } else {
                M.block<3, 1>(r0 + 3, is) = Rit * (c[k + 1] - c[k]);
                y.segment<3>(r0 + 3) = pre[k].dp - Rit * (a[k + 1] - a[k]);
            }
            if (wba) M.block<3, 3>(r0 + 3, iba) = -pre[k].J_p_ba;
            if (gfix) {
                y.segment<3>(r0 + 3) -= MG * gdir * o.g_norm;
            } else if (refine) {
                M.block<3, 2>(r0 + 3, nv) = MG * B;
                y.segment<3>(r0 + 3) -= MG * gdir * o.g_norm;
            } else {
                M.block<3, 3>(r0 + 3, nv) = MG;
            }
        }
        // unweighted, as VINS-Mono: whitening by the preintegration covariance alone let the dp
        // rows of short keyframe gaps (cov ~ dt^3) dominate and ignored the visual pose error
        // (scale error p50 up to 76 % on V2_03, results/M3/vi_init.md)
        if (n_prior > 0) M.block<3, 3>(6 * (n - 1), iba) = (1.0 / o.ba_prior_sigma) * Mat3::Identity();
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(M, Eigen::ComputeThinU | Eigen::ComputeThinV);
        const auto &sv = svd.singularValues();
        *cond = sv[sv.size() - 1] > 0 ? sv[0] / sv[sv.size() - 1] : 1e30;
        *x = svd.solve(y);
        const Eigen::VectorXd e = M * *x - y;
        double sv2 = 0, sp2 = 0;
        for (int k = 0; k + 1 < n; k++) sv2 += e.segment<3>(6 * k).squaredNorm(), sp2 += e.segment<3>(6 * k + 3).squaredNorm();
        *dv_rms = std::sqrt(sv2 / (n - 1)), *dp_rms = std::sqrt(sp2 / (n - 1));
        s_sig = 0.0;
        if (ns && M.rows() > N && sv[sv.size() - 1] > 0) {
            const double s2 = e.squaredNorm() / double(M.rows() - N);
            const auto &V = svd.matrixV();
            double q = 0.0;
            for (int k = 0; k < (int)sv.size(); k++) q += V(is, k) * V(is, k) / (sv[k] * sv[k]);
            s_sig = std::sqrt(s2 * q);
        }
        return x->allFinite();
    };
    Eigen::VectorXd x;
    double cond, dvr, dpr;
    if (o.g_known) {
        const Vec3 gdir = o.G_known.normalized();
        if (!solve(true, gdir, &x, &cond, &dvr, &dpr, true)) return res.status = -2, res;
        res.g_ratio = 1.0;
        res.G = gdir * o.g_norm;
        res.scale = o.scale_known ? o.scale0 : x[nv];
        if (o.estimate_ba) res.ba = x.segment<3>(nv + (o.scale_known ? 0 : 1));
        res.cond = cond, res.dv_rms = dvr, res.dp_rms = dpr, res.scale_sig = s_sig;
        res.v.resize(n);
        for (int k = 0; k < n; k++) res.v[k] = x.segment<3>(3 * k);
        res.R_gw = Eigen::Quaterniond::FromTwoVectors(gdir, Vec3::UnitZ()).toRotationMatrix();
        res.status = res.scale > 0 ? 0 : -5;
        return res;
    }
    if (!solve(false, Vec3::UnitZ(), &x, &cond, &dvr, &dpr)) return res.status = -2, res;
    Vec3 G = x.segment<3>(nv);
    res.g_ratio = G.norm() / o.g_norm;
    if (std::abs(res.g_ratio - 1.0) > o.max_g_ratio_err) return res.status = -3, res;
    Vec3 gdir = G.normalized();
    for (int it = 0; it < o.g_refine_iters; it++) {
        if (!solve(true, gdir, &x, &cond, &dvr, &dpr)) return res.status = -2, res;
        gdir = (gdir * o.g_norm + tangent(gdir) * x.segment<2>(nv)).normalized();
    }
    res.G = gdir * o.g_norm;
    res.scale = o.scale_known ? o.scale0 : x[nv + 2];
    if (o.estimate_ba) res.ba = x.segment<3>(nv + 2 + (o.scale_known ? 0 : 1));
    res.cond = cond, res.dv_rms = dvr, res.dp_rms = dpr, res.scale_sig = s_sig;
    res.v.resize(n);
    for (int k = 0; k < n; k++) res.v[k] = x.segment<3>(3 * k);
    res.R_gw = Eigen::Quaterniond::FromTwoVectors(gdir, Vec3::UnitZ()).toRotationMatrix();
    if (!(res.scale > 0)) return res.status = -5, res;
    res.status = 0;

    // Optional ORB-SLAM3-style inertial-only MAP refinement over (v_0..v_{n-1}, dg_2d, log_s, ba, bg)
    // with preintegration covariance + visual pose-error floor and weak Gaussian bias priors.
    if (o.map_refine && !o.scale_known && !o.g_known && !o.bg_known && n >= 4 &&
        (o.map_min_cond <= 0.0 || res.cond >= o.map_min_cond)) {
        constexpr double kVisRotVar = 0.005 * 0.005;  // ~0.3 deg visual pose floor
        constexpr double kVisVelVar = 0.01 * 0.01;    // 1 cm/s floor
        constexpr double kVisPosVar = 0.01 * 0.01;    // 1 cm visual position floor
        const double sig_ba = o.map_ba_sigma > 0.0 ? o.map_ba_sigma : 0.15;
        const double sig_bg = o.bg_prior_sigma > 0.0 ? o.bg_prior_sigma : 0.02;
        const double w_ba2 = 1.0 / (sig_ba * sig_ba);
        const double w_bg2 = 1.0 / (sig_bg * sig_bg);
        const Vec3 bg_prior = o.bg_prior_sigma > 0.0 ? o.bg0 : res.bg;

        const int ig = nv, is = nv + 2, iba = nv + 3, ibg = nv + 6, Np = nv + 9;
        std::vector<Vec3> v = res.v;
        Vec3 gd = gdir, ba = Vec3::Zero(), bg_m = bg;
        double sc = res.scale;
        std::vector<ImuPreint> pre_m(n - 1);

        auto preint_m = [&](const Vec3 &ba_v, const Vec3 &bg_v, std::vector<ImuPreint> *out) {
            for (int k = 0; k + 1 < n; k++)
                if (!preintegrate(imu, kfs[k].t, kfs[k + 1].t, ba_v, bg_v, o.noise, &(*out)[k])) return false;
            return true;
        };

        auto eval_system = [&](const std::vector<Vec3> &vv, const Vec3 &gv, double sv, const Vec3 &bav, const Vec3 &bgv,
                               const std::vector<ImuPreint> &pv, Eigen::MatrixXd *H_out, Eigen::VectorXd *g_out,
                               double *cost_out) -> bool {
            const Eigen::Matrix<double, 3, 2> B = tangent(gv);
            const Vec3 Gv = gv * o.g_norm;
            if (H_out) H_out->setZero(Np, Np);
            if (g_out) g_out->setZero(Np);
            double cost = 0.0;
            for (int k = 0; k + 1 < n; k++) {
                Mat9 cov = pv[k].cov;
                for (int d = 0; d < 3; d++) {
                    cov(d, d) += kVisRotVar;
                    cov(3 + d, 3 + d) += kVisVelVar;
                    cov(6 + d, 6 + d) += kVisPosVar;
                }
                Eigen::LLT<Mat9> llt(cov);
                if (llt.info() != Eigen::Success) return false;
                const Mat9 Linv = llt.matrixL().solve(Mat9::Identity());
                const double dt = pv[k].dt;
                const Mat3 Rit = Rb[k].transpose();
                Vec9 r;
                r.segment<3>(0) = so3_log(pv[k].dR.transpose() * Rit * Rb[k + 1]);
                r.segment<3>(3) = Rit * (vv[k + 1] - vv[k] + Gv * dt) - pv[k].dv;
                r.segment<3>(6) = Rit * (sv * (c[k + 1] - c[k]) + (a[k + 1] - a[k]) - vv[k] * dt + 0.5 * Gv * dt * dt) - pv[k].dp;
                const Vec9 rw = Linv * r;
                cost += rw.squaredNorm();
                if (!H_out || !g_out) continue;

                Eigen::MatrixXd J = Eigen::MatrixXd::Zero(9, Np);
                // r_R
                J.block<3, 3>(0, ibg) = -pv[k].J_R_bg;
                // r_v
                J.block<3, 3>(3, 3 * k) = -Rit;
                J.block<3, 3>(3, 3 * (k + 1)) = Rit;
                J.block<3, 2>(3, ig) = Rit * B * (o.g_norm * dt);
                if (!o.map_fix_ba) J.block<3, 3>(3, iba) = -pv[k].J_v_ba;
                J.block<3, 3>(3, ibg) = -pv[k].J_v_bg;
                // r_p
                J.block<3, 3>(6, 3 * k) = -Rit * dt;
                J.block<3, 2>(6, ig) = Rit * B * (0.5 * o.g_norm * dt * dt);
                J.block<3, 1>(6, is) = Rit * (sv * (c[k + 1] - c[k]));
                if (!o.map_fix_ba) J.block<3, 3>(6, iba) = -pv[k].J_p_ba;
                J.block<3, 3>(6, ibg) = -pv[k].J_p_bg;

                const Eigen::MatrixXd Jw = Linv * J;
                H_out->noalias() += Jw.transpose() * Jw;
                g_out->noalias() += Jw.transpose() * rw;
            }
            // Weak MAP priors on ba (centered at 0) and bg (centered at bg_prior)
            const Vec3 dbg = bgv - bg_prior;
            cost += w_ba2 * bav.squaredNorm() + w_bg2 * dbg.squaredNorm();
            if (H_out && g_out) {
                H_out->block<3, 3>(iba, iba).diagonal().array() += w_ba2;
                g_out->segment<3>(iba) += w_ba2 * bav;
                H_out->block<3, 3>(ibg, ibg).diagonal().array() += w_bg2;
                g_out->segment<3>(ibg) += w_bg2 * dbg;
            }
            *cost_out = cost;
            return std::isfinite(cost);
        };

        if (preint_m(ba, bg_m, &pre_m)) {
            double cost = 0.0;
            Eigen::MatrixXd H;
            Eigen::VectorXd gvec;
            if (eval_system(v, gd, sc, ba, bg_m, pre_m, &H, &gvec, &cost)) {
                double lam = 1e-3;
                for (int it = 0; it < o.map_iters; it++) {
                    bool accepted = false;
                    for (int tr = 0; tr < 4; tr++) {
                        Eigen::MatrixXd Hd = H;
                        for (int d = 0; d < Np; d++) Hd(d, d) += lam * std::max(1.0, Hd(d, d));
                        const Eigen::VectorXd dx = Hd.ldlt().solve(-gvec);
                        if (!dx.allFinite()) break;
                        const double dls = std::max(-0.3, std::min(0.3, dx[is]));
                        const double sc_n = sc * std::exp(dls);
                        const Vec3 gd_n = (gd + tangent(gd) * dx.segment<2>(ig)).normalized();
                        const Vec3 ba_n = o.map_fix_ba ? Vec3(Vec3::Zero()) : Vec3(ba + dx.segment<3>(iba));
                        const Vec3 bg_n = bg_m + dx.segment<3>(ibg);
                        if (!(sc_n > 0.0) || !gd_n.allFinite() || bg_n.norm() > o.max_bg || ba_n.norm() > 0.8) {
                            lam *= 10.0;
                            continue;
                        }
                        std::vector<Vec3> v_n(n);
                        for (int k = 0; k < n; k++) v_n[k] = v[k] + dx.segment<3>(3 * k);
                        std::vector<ImuPreint> pre_n(n - 1);
                        if (!preint_m(ba_n, bg_n, &pre_n)) {
                            lam *= 10.0;
                            continue;
                        }
                        double cost_n = 0.0;
                        if (eval_system(v_n, gd_n, sc_n, ba_n, bg_n, pre_n, nullptr, nullptr, &cost_n) && cost_n < cost) {
                            const bool conv = (cost - cost_n) <= 1e-4 * std::max(1.0, cost);
                            v.swap(v_n), gd = gd_n, sc = sc_n, ba = ba_n, bg_m = bg_n, pre_m.swap(pre_n);
                            cost = cost_n;
                            lam = std::max(1e-7, lam * 0.3);
                            accepted = true;
                            if (!conv && it + 1 < o.map_iters) eval_system(v, gd, sc, ba, bg_m, pre_m, &H, &gvec, &cost);
                            if (conv) it = o.map_iters;
                            break;
                        }
                        lam *= 5.0;
                    }
                    if (!accepted) break;
                }
                if (sc > 0.0 && std::abs(std::log(sc / res.scale)) < 0.4 && bg_m.norm() <= o.max_bg && ba.norm() <= 0.8) {
                    res.scale = sc;
                    res.G = gd * o.g_norm;
                    res.v = v;
                    res.ba = ba;
                    res.bg = bg_m;
                    res.R_gw = Eigen::Quaterniond::FromTwoVectors(gd, Vec3::UnitZ()).toRotationMatrix();
                }
            }
        }
    }
    return res;
}

}  // namespace ls
