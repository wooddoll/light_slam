#include "eskf.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

namespace ls {

namespace {

inline bool finite_mat(const Mat15 &M) { return M.allFinite(); }

inline void symmetrize_clamp(Mat15 &P)
{
    P = 0.5 * (P + P.transpose());
    for (int i = 0; i < 15; i++) {
        if (P(i, i) < 1e-12) P(i, i) = 1e-12;
    }
}

inline Vec3 interp_vec3(const double a[3], const double b[3], double s)
{
    return Vec3(a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]), a[2] + s * (b[2] - a[2]));
}

inline bool sample_imu_at(const std::vector<ImuSample> &imu, double tq, Vec3 *acc, Vec3 *gyr)
{
    if (imu.empty()) return false;
    auto it = std::lower_bound(imu.begin(), imu.end(), tq, [](const ImuSample &a, double x) { return a.t < x; });
    if (it == imu.begin()) {
        if (it->t - tq > 0.05) return false;
        *acc = Vec3(it->acc[0], it->acc[1], it->acc[2]);
        *gyr = Vec3(it->gyr[0], it->gyr[1], it->gyr[2]);
        return true;
    }
    if (it == imu.end()) {
        const ImuSample &b = imu.back();
        if (tq - b.t > 0.05) return false;
        *acc = Vec3(b.acc[0], b.acc[1], b.acc[2]);
        *gyr = Vec3(b.gyr[0], b.gyr[1], b.gyr[2]);
        return true;
    }
    const ImuSample &b = *it, &a = *(it - 1);
    const double dt = b.t - a.t;
    if (dt > 0.1) return false;
    const double s = dt > 1e-12 ? (tq - a.t) / dt : 0.0;
    *acc = interp_vec3(a.acc, b.acc, s);
    *gyr = interp_vec3(a.gyr, b.gyr, s);
    return true;
}

inline bool sample_odom_at(const std::deque<OdomSample> &odom, double tq, double *vx, double *wz)
{
    if (odom.empty()) return false;
    if (tq < odom.front().t - 0.15 || tq > odom.back().t + 0.15) return false;
    auto it = std::lower_bound(odom.begin(), odom.end(), tq, [](const OdomSample &a, double x) { return a.t < x; });
    if (it == odom.begin()) {
        *vx = it->vx;
        *wz = it->wz;
        return std::abs(it->t - tq) <= 0.15;
    }
    if (it == odom.end()) {
        *vx = odom.back().vx;
        *wz = odom.back().wz;
        return std::abs(odom.back().t - tq) <= 0.15;
    }
    const OdomSample &b = *it, &a = *(it - 1);
    if (b.t - a.t > 0.3) return false;
    const double s = b.t > a.t ? (tq - a.t) / (b.t - a.t) : 0.0;
    *vx = a.vx + s * (b.vx - a.vx);
    *wz = a.wz + s * (b.wz - a.wz);
    return true;
}

}  // namespace

void Eskf::reset()
{
    valid = false;
    t = 0.0;
    last_wheel_t = -1e18;
    R = Mat3::Identity();
    p.setZero();
    v.setZero();
    ba.setZero();
    bg.setZero();
    P = Mat15::Identity();
}

void Eskf::init(double t0, const SE3 &T_wb, const Vec3 &v0, const Vec3 &ba0, const Vec3 &bg0, const EskfParams &ep)
{
    if (!T_wb.R.allFinite() || !T_wb.t.allFinite() || !v0.allFinite() || !ba0.allFinite() || !bg0.allFinite()) {
        valid = false;
        return;
    }
    t = t0;
    last_wheel_t = -1e18;
    R = T_wb.R;
    p = T_wb.t;
    v = v0;
    ba = ba0;
    bg = bg0;
    P.setZero();
    P.block<3, 3>(0, 0) = Mat3::Identity() * (ep.init_sig_r * ep.init_sig_r);
    P.block<3, 3>(3, 3) = Mat3::Identity() * (ep.init_sig_p * ep.init_sig_p);
    P.block<3, 3>(6, 6) = Mat3::Identity() * (ep.init_sig_v * ep.init_sig_v);
    P.block<3, 3>(9, 9) = Mat3::Identity() * (ep.init_sig_ba * ep.init_sig_ba);
    P.block<3, 3>(12, 12) = Mat3::Identity() * (ep.init_sig_bg * ep.init_sig_bg);
    valid = true;
}

void Eskf::inject(const Vec15d &dx)
{
    const Vec3 dth = dx.segment<3>(0);
    R = R * so3_exp(dth);
    // Re-orthonormalize R cheaply if needed via SVD only on drift; polar step is exact for small drift.
    p += dx.segment<3>(3);
    v += dx.segment<3>(6);
    ba += dx.segment<3>(9);
    bg += dx.segment<3>(12);
    // Safety clamp on online biases to prevent numerical runaway during prolonged blind coasting
    const double ba_n = ba.norm();
    if (ba_n > 5.0) ba *= (5.0 / ba_n);
    const double bg_n = bg.norm();
    if (bg_n > 0.5) bg *= (0.5 / bg_n);
    // SO(3) error-state reset Jacobian on the orientation block: G = I - 0.5 [dth]_x
    if (dth.squaredNorm() > 1e-10) {
        const Mat3 G = Mat3::Identity() - 0.5 * skew(dth);
        P.block<3, 15>(0, 0) = G * P.block<3, 15>(0, 0);
        P.block<15, 3>(0, 0) = P.block<15, 3>(0, 0) * G.transpose();
    }
    symmetrize_clamp(P);
}

bool Eskf::propagate_step(const Vec3 &acc0, const Vec3 &gyr0, const Vec3 &acc1, const Vec3 &gyr1, double dt,
                          const ImuNoise &noise, const EskfParams &ep)
{
    if (!valid || !(dt > 0.0) || dt > 0.2) return false;
    static const Vec3 G_down(0.0, 0.0, -9.81);

    const Vec3 w = 0.5 * (gyr0 + gyr1) - bg;
    const Vec3 a = 0.5 * (acc0 + acc1) - ba;
    const Vec3 wdt = w * dt;
    const Mat3 dR = so3_exp(wdt);
    const Mat3 R_mid = R * so3_exp(0.5 * wdt);
    const Vec3 a_w = R_mid * a + G_down;

    // Nominal state update (midpoint)
    p += v * dt + 0.5 * a_w * (dt * dt);
    v += a_w * dt;
    R = R * dR;

    // Error-state transition matrix F (15x15)
    Mat15 F = Mat15::Identity();
    const Mat3 Rax = R_mid * skew(a);
    F.block<3, 3>(0, 0) = dR.transpose();
    F.block<3, 3>(0, 12) = -Mat3::Identity() * dt;
    F.block<3, 3>(3, 0) = -0.5 * Rax * (dt * dt);
    F.block<3, 3>(3, 6) = Mat3::Identity() * dt;
    F.block<3, 3>(3, 9) = -0.5 * R_mid * (dt * dt);
    F.block<3, 3>(6, 0) = -Rax * dt;
    F.block<3, 3>(6, 9) = -R_mid * dt;

    // Discrete process noise Q (15x15)
    const double an = noise.acc_n * ep.acc_n_scale;
    const double gn = noise.gyr_n * ep.gyr_n_scale;
    const double qa = an * an;
    const double qg = gn * gn;
    const double qba = noise.acc_w * noise.acc_w;
    const double qbg = noise.gyr_w * noise.gyr_w;

    P = F * P * F.transpose();
    P.block<3, 3>(0, 0).diagonal().array() += qg * dt;
    P.block<3, 3>(3, 3).diagonal().array() += qa * (dt * dt * dt / 3.0);
    P.block<3, 3>(3, 6).diagonal().array() += qa * (0.5 * dt * dt);
    P.block<3, 3>(6, 3).diagonal().array() += qa * (0.5 * dt * dt);
    P.block<3, 3>(6, 6).diagonal().array() += qa * dt;
    P.block<3, 3>(9, 9).diagonal().array() += qba * dt;
    P.block<3, 3>(12, 12).diagonal().array() += qbg * dt;
    symmetrize_clamp(P);

    if (!R.allFinite() || !p.allFinite() || !v.allFinite() || !finite_mat(P)) {
        valid = false;
        return false;
    }
    t += dt;
    n_prop++;
    return true;
}

bool Eskf::update_wheel(double vx, double wz, const Vec3 &gyr_meas, const SE3 &T_bi, double wscale, const EskfParams &ep)
{
    if (!valid) return false;
    if (ep.slip_w > 0.0) {
        const double w_imu_z = (T_bi.R * (gyr_meas - bg)).z();
        if (std::abs(wz - w_imu_z) > ep.slip_w) {
            n_wheel_rej++;
            return false;
        }
    }
    // Measurement in base_link frame: v_base_meas = [wscale*vx - wz*t_y, wz*t_x, 0]
    const Vec3 v_meas(wscale * vx - wz * T_bi.t.y(), wz * T_bi.t.x(), 0.0);
    const Vec3 v_imu = R.transpose() * v;
    const Vec3 v_pred = T_bi.R * v_imu;
    const Vec3 y = v_meas - v_pred;

    // h(x) = R_bi * R_wb^T * v_wb => dh/ddtheta = R_bi * [R_wb^T * v_wb]_x, dh/ddv = R_bi * R_wb^T
    Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
    H.block<3, 3>(0, 0) = T_bi.R * skew(v_imu);
    H.block<3, 3>(0, 6) = T_bi.R * R.transpose();

    Mat3 Rm = Mat3::Zero();
    Rm(0, 0) = ep.wheel_sigma_v * ep.wheel_sigma_v;
    Rm(1, 1) = ep.wheel_sigma_nh * ep.wheel_sigma_nh;
    Rm(2, 2) = ep.wheel_sigma_nh * ep.wheel_sigma_nh;

    const Eigen::Matrix<double, 15, 3> PHt = P * H.transpose();
    const Mat3 S = H * PHt + Rm;
    const Eigen::LLT<Mat3> llt(S);
    if (llt.info() != Eigen::Success) return false;

    const Vec3 Sinv_y = llt.solve(y);
    const double d2 = y.dot(Sinv_y);
    if (!std::isfinite(d2) || (ep.chi2_wheel > 0.0 && d2 > ep.chi2_wheel)) {
        n_wheel_rej++;
        return false;
    }

    const Eigen::Matrix<double, 15, 3> K = llt.solve(PHt.transpose()).transpose();
    const Vec15d dx = K * y;
    if (!dx.allFinite()) return false;

    const Mat15 I_KH = Mat15::Identity() - K * H;
    P = I_KH * P * I_KH.transpose() + K * Rm * K.transpose();
    inject(dx);
    n_wheel_ok++;
    return true;
}

bool Eskf::update_zupt(const EskfParams &ep)
{
    if (!valid || !(ep.zupt_sigma > 0.0)) return false;
    const Vec3 y = -v;
    Eigen::Matrix<double, 3, 15> H = Eigen::Matrix<double, 3, 15>::Zero();
    H.block<3, 3>(0, 6) = Mat3::Identity();

    const Mat3 Rm = Mat3::Identity() * (ep.zupt_sigma * ep.zupt_sigma);
    const Eigen::Matrix<double, 15, 3> PHt = P.block<15, 3>(0, 6);
    const Mat3 S = P.block<3, 3>(6, 6) + Rm;
    const Eigen::LLT<Mat3> llt(S);
    if (llt.info() != Eigen::Success) return false;

    const double d2 = y.dot(llt.solve(y));
    if (!std::isfinite(d2) || (ep.chi2_zupt > 0.0 && d2 > ep.chi2_zupt)) return false;

    const Eigen::Matrix<double, 15, 3> K = llt.solve(PHt.transpose()).transpose();
    const Vec15d dx = K * y;
    if (!dx.allFinite()) return false;

    const Mat15 I_KH = Mat15::Identity() - K * H;
    P = I_KH * P * I_KH.transpose() + K * Rm * K.transpose();
    inject(dx);
    n_zupt_ok++;
    return true;
}

bool Eskf::update_pose(const SE3 &T_wb_meas, double sigma_r_rad, double sigma_p_m, double chi2_gate)
{
    if (!valid || !(sigma_r_rad > 0.0) || !(sigma_p_m > 0.0)) return false;
    if (!T_wb_meas.R.allFinite() || !T_wb_meas.t.allFinite()) return false;

    using Vec6d = Eigen::Matrix<double, 6, 1>;
    using Mat6d = Eigen::Matrix<double, 6, 6>;
    Vec6d y;
    y.head<3>() = so3_log(R.transpose() * T_wb_meas.R);
    y.tail<3>() = T_wb_meas.t - p;

    Eigen::Matrix<double, 6, 15> H = Eigen::Matrix<double, 6, 15>::Zero();
    H.block<6, 6>(0, 0) = Mat6d::Identity();

    Mat6d Rm = Mat6d::Zero();
    Rm.topLeftCorner<3, 3>() = Mat3::Identity() * (sigma_r_rad * sigma_r_rad);
    Rm.bottomRightCorner<3, 3>() = Mat3::Identity() * (sigma_p_m * sigma_p_m);

    const Eigen::Matrix<double, 15, 6> PHt = P.block<15, 6>(0, 0);
    const Mat6d S = P.block<6, 6>(0, 0) + Rm;
    const Eigen::LLT<Mat6d> llt(S);
    if (llt.info() != Eigen::Success) return false;

    const double d2 = y.dot(llt.solve(y));
    if (!std::isfinite(d2) || (chi2_gate > 0.0 && d2 > chi2_gate)) {
        n_vis_rej++;
        return false;
    }

    const Eigen::Matrix<double, 15, 6> K = llt.solve(PHt.transpose()).transpose();
    const Vec15d dx = K * y;
    if (!dx.allFinite()) return false;

    const Mat15 I_KH = Mat15::Identity() - K * H;
    P = I_KH * P * I_KH.transpose() + K * Rm * K.transpose();
    inject(dx);
    n_vis_ok++;
    return true;
}

bool Eskf::propagate_to(double t_to, const std::vector<ImuSample> &imu, const ImuNoise &noise, const EskfParams &ep,
                        const std::deque<OdomSample> *odom, bool use_wheel, const SE3 &T_bi, double wscale)
{
    if (!valid || imu.size() < 2) return false;
    if (t_to <= t + 1e-9) return true;
    if (t_to - t > 10.0) return false;

    // Collect IMU time knots inside (t, t_to)
    std::vector<double> ts;
    ts.reserve(64);
    ts.push_back(t);
    auto it = std::upper_bound(imu.begin(), imu.end(), t, [](double x, const ImuSample &a) { return x < a.t; });
    for (; it != imu.end() && it->t < t_to - 1e-9; ++it) ts.push_back(it->t);
    ts.push_back(t_to);

    Vec3 acc_prev, gyr_prev;
    if (!sample_imu_at(imu, ts[0], &acc_prev, &gyr_prev)) return false;

    // Pointer into odom samples if interleaving wheel updates
    size_t oi = 0;
    const bool do_wheel = use_wheel && odom && !odom->empty();
    if (do_wheel) {
        auto oit = std::upper_bound(odom->begin(), odom->end(), std::max(t, last_wheel_t),
                                    [](double x, const OdomSample &a) { return x < a.t; });
        oi = (size_t)(oit - odom->begin());
    }

    for (size_t k = 1; k < ts.size(); k++) {
        Vec3 acc_cur, gyr_cur;
        if (!sample_imu_at(imu, ts[k], &acc_cur, &gyr_cur)) return false;
        const double dt = ts[k] - ts[k - 1];
        if (!propagate_step(acc_prev, gyr_prev, acc_cur, gyr_cur, dt, noise, ep)) return false;
        acc_prev = acc_cur;
        gyr_prev = gyr_cur;

        // Apply any wheel measurement that arrived up to ts[k]
        if (do_wheel) {
            while (oi < odom->size() && (*odom)[oi].t <= ts[k] + 1e-6) {
                const OdomSample &os = (*odom)[oi++];
                if (os.t > last_wheel_t + 1e-6) {
                    update_wheel(os.vx, os.wz, gyr_cur, T_bi, wscale, ep);
                    last_wheel_t = os.t;
                }
            }
        }
    }

    // If no raw odom timestamp fell inside (t_start, t_to], still apply an interpolated wheel update at t_to
    // (covers lower-rate odom streams where camera frames sit between odom samples)
    if (do_wheel && t_to - last_wheel_t >= 0.015) {
        double vx = 0.0, wz = 0.0;
        if (sample_odom_at(*odom, t_to, &vx, &wz)) {
            update_wheel(vx, wz, gyr_prev, T_bi, wscale, ep);
            last_wheel_t = t_to;
        }
    }
    return true;
}

}  // namespace ls
