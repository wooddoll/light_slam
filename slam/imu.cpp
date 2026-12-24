// Ported from vio_test core/include/vio/imu_impl.h (commit 7c6288e); see imu.h.
#include "imu.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

namespace ls {

namespace {

// Exp(w) = I + a [w] + b [w]^2, Jr = I - b [w] + c [w]^2, Jr^-1 = I + [w]/2 + d [w]^2
void so3_coeffs(const Vec3 &w, double &a, double &b, double &c, double &d)
{
    const double t2 = w.squaredNorm();
    if (t2 < 1e-8) {  // series
        a = 1.0 - t2 / 6.0;
        b = 0.5 - t2 / 24.0;
        c = 1.0 / 6.0 - t2 / 120.0;
        d = 1.0 / 12.0 + t2 / 720.0;
        return;
    }
    const double t = std::sqrt(t2), s = std::sin(t), co = std::cos(t), sh = std::sin(0.5 * t);
    a = s / t;
    b = 2.0 * sh * sh / t2;
    c = (t - s) / (t2 * t);
    d = 1.0 / t2 - (1.0 + co) / (2.0 * t * s);
}

Mat3 so3_poly(const Vec3 &w, double p, double q)
{
    const Mat3 W = skew(w);
    return Mat3::Identity() + p * W + q * W * W;
}

}  // namespace

Mat3 so3_exp(const Vec3 &w)
{
    double a, b, c, d;
    so3_coeffs(w, a, b, c, d);
    return so3_poly(w, a, b);
}

Mat3 so3_jr(const Vec3 &w)
{
    double a, b, c, d;
    so3_coeffs(w, a, b, c, d);
    return so3_poly(w, -b, c);
}

Mat3 so3_jr_inv(const Vec3 &w)
{
    double a, b, c, d;
    so3_coeffs(w, a, b, c, d);
    return so3_poly(w, 0.5, d);
}

Vec3 so3_log(const Mat3 &R)
{
    const Vec3 v(0.5 * (R(2, 1) - R(1, 2)), 0.5 * (R(0, 2) - R(2, 0)), 0.5 * (R(1, 0) - R(0, 1)));
    const double s2 = v.squaredNorm(), co = 0.5 * (R.trace() - 1.0);
    double k = 1.0 + s2 / 6.0;  // t / sin t, small angles
    if (s2 >= 1e-8) {
        const double s = std::sqrt(s2);
        k = std::atan2(s, co) / s;
    }
    return k * v;
}

void ImuPreint::reset(const Vec3 &ba_, const Vec3 &bg_, const ImuNoise &n, const Vec3 &acc0, const Vec3 &gyr0)
{
    *this = ImuPreint();
    ba = ba_, bg = bg_, noise = n, acc_prev = acc0, gyr_prev = gyr0;
}

void ImuPreint::add(const Vec3 &acc, const Vec3 &gyr, double h_dt)
{
    const double h = 0.5, t = h_dt, t2 = t * t;
    const Vec3 w = h * (gyr_prev + gyr) - bg, a = h * (acc_prev + acc) - ba;
    const Vec3 wdt = w * t;
    // rotation at the middle of the interval rotates the averaged acceleration (O(dt^2) step)
    const Mat3 E = so3_exp(wdt), Jr1 = so3_jr(wdt), Eh = so3_exp(h * wdt), Jrh = so3_jr(h * wdt);
    const Mat3 Rm = dR * Eh;
    const Vec3 Ra = Rm * a;
    const Mat3 RAx = Rm * skew(a);
    // bias Jacobians from the old values
    const Mat3 Jm = Eh.transpose() * J_R_bg - Jrh * h * t;  // d R_m / d b_g
    const Mat3 M = RAx * Jm;
    J_p_ba += J_v_ba * t - h * Rm * t2;
    J_p_bg += J_v_bg * t - h * M * t2;
    J_v_ba -= Rm * t;
    J_v_bg -= M * t;
    J_R_bg = E.transpose() * J_R_bg - Jr1 * t;
    // covariance: A = [E^T 0 0; Mv I 0; h dt Mv, dt I, I], Mv = -R_m [a]x Eh^T dt
    Mat9 A = Mat9::Identity();
    const Mat3 Mv = -RAx * Eh.transpose() * t;
    A.block<3, 3>(0, 0) = E.transpose();
    A.block<3, 3>(3, 0) = Mv;
    A.block<3, 3>(6, 0) = h * t * Mv;
    A.block<3, 3>(6, 3) = Mat3::Identity() * t;
    const double qg = noise.gyr_n * noise.gyr_n * t, qa = noise.acc_n * noise.acc_n * t;
    Mat9 Q = Mat9::Zero();
    Q.block<3, 3>(0, 0) = Jr1 * Jr1.transpose() * qg;
    Q.block<3, 3>(3, 3) = Mat3::Identity() * qa;
    Q.block<3, 3>(3, 6) = Q.block<3, 3>(6, 3) = Mat3::Identity() * (h * t * qa);
    Q.block<3, 3>(6, 6) = Mat3::Identity() * (0.25 * t2 * qa);
    cov = A * cov * A.transpose() + Q;
    cov = 0.5 * (cov + cov.transpose());
    // state
    dp += dv * t + h * Ra * t2;
    dv += Ra * t;
    dR = dR * E;
    dt += t;
    acc_prev = acc, gyr_prev = gyr;
    num_samples++;
    finalized = false;
}

bool ImuPreint::finalize()
{
    if (num_samples < 1) return false;
    Eigen::LLT<Mat9> llt(cov);
    if (llt.info() != Eigen::Success) return false;
    const Mat9 L = llt.matrixL();
    Linv = L.triangularView<Eigen::Lower>().solve(Mat9::Identity());
    finalized = true;
    return true;
}

namespace {

ImuSample lerp(const ImuSample &a, const ImuSample &b, double t)
{
    const double u = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
    ImuSample s;
    s.t = t;
    for (int i = 0; i < 3; i++) {
        s.acc[i] = a.acc[i] + u * (b.acc[i] - a.acc[i]);
        s.gyr[i] = a.gyr[i] + u * (b.gyr[i] - a.gyr[i]);
    }
    return s;
}

Vec3 v3(const double *x) { return Vec3(x[0], x[1], x[2]); }

}  // namespace

bool imu_samples_cover(const std::vector<ImuSample> &imu, double t0, double t1, double max_sample_dt)
{
    if (imu.size() < 2 || !(imu.front().t <= t0 && t0 < t1 && t1 <= imu.back().t && max_sample_dt > 0)) return false;
    auto b = std::upper_bound(imu.begin(), imu.end(), t0, [](double t, const ImuSample &s) { return t < s.t; });
    for (auto a = b - 1; b != imu.end(); ++a, ++b) {
        const double dt = b->t - a->t;
        if (!(dt > 0 && dt <= max_sample_dt)) return false;
        if (b->t >= t1) return true;
    }
    return false;
}

bool preintegrate(const std::vector<ImuSample> &imu, double t0, double t1, const Vec3 &ba, const Vec3 &bg,
                  const ImuNoise &n, ImuPreint *out)
{
    if (imu.size() < 2 || t1 <= t0 || imu.front().t > t0 || imu.back().t < t1) return false;
    auto by_t = [](const ImuSample &s, double t) { return s.t < t; };
    // first sample at or after t0
    size_t k = std::lower_bound(imu.begin(), imu.end(), t0, by_t) - imu.begin();
    const ImuSample s0 = k > 0 ? lerp(imu[k - 1], imu[k], t0) : imu[k];
    out->reset(ba, bg, n, v3(s0.acc), v3(s0.gyr));
    double tp = t0;
    for (; k < imu.size() && imu[k].t < t1; k++) {
        if (imu[k].t > tp) out->add(v3(imu[k].acc), v3(imu[k].gyr), imu[k].t - tp), tp = imu[k].t;
    }
    if (k >= imu.size()) return false;
    const ImuSample s1 = lerp(imu[k - 1], imu[k], t1);
    if (t1 > tp) out->add(v3(s1.acc), v3(s1.gyr), t1 - tp);
    return out->finalize();
}

void imu_residual(const ImuPreint &pre, const ImuState &si, const ImuState &sj, const Vec3 &G, Vec15 *r, Mat15x30 *J)
{
    const double dt = pre.dt;
    const Vec3 dba = si.ba - pre.ba, dbg = si.bg - pre.bg;
    // corrected preintegration
    const Vec3 phi = pre.J_R_bg * dbg;
    const Mat3 dRc = pre.dR * so3_exp(phi);
    const Vec3 dvc = pre.dv + pre.J_v_ba * dba + pre.J_v_bg * dbg;
    const Vec3 dpc = pre.dp + pre.J_p_ba * dba + pre.J_p_bg * dbg;
    // unwhitened [theta, v, p, ba, bg]
    Vec15 e;
    const Mat3 RiRj = si.R.transpose() * sj.R;
    const Vec3 th = so3_log(dRc.transpose() * RiRj);
    const Vec3 Ria_v = si.R.transpose() * (sj.v - si.v + G * dt);
    const Vec3 Ria_p = si.R.transpose() * (sj.p - si.p - si.v * dt + 0.5 * G * dt * dt);
    e.segment<3>(0) = th;
    e.segment<3>(3) = Ria_v - dvc;
    e.segment<3>(6) = Ria_p - dpc;
    e.segment<3>(9) = sj.ba - si.ba;
    e.segment<3>(12) = sj.bg - si.bg;
    const double wa = 1.0 / (pre.noise.acc_w * std::sqrt(dt)), wg = 1.0 / (pre.noise.gyr_w * std::sqrt(dt));
    r->segment<9>(0) = pre.Linv * e.segment<9>(0);
    r->segment<3>(9) = wa * e.segment<3>(9);
    r->segment<3>(12) = wg * e.segment<3>(12);
    if (!J) return;

    Mat15x30 Jb = Mat15x30::Zero();
    const Mat3 Jri = so3_jr_inv(th), Rit = si.R.transpose();
    Jb.block<3, 3>(0, 0) = -Jri * sj.R.transpose() * si.R;  // dtheta / dphi_i
    Jb.block<3, 3>(0, 15) = Jri;                           // dtheta / dphi_j
    Jb.block<3, 3>(0, 12) = -Jri * so3_exp(th).transpose() * so3_jr(phi) * pre.J_R_bg;  // dtheta / dbg_i
    Jb.block<3, 3>(3, 0) = skew(Ria_v);
    Jb.block<3, 3>(3, 6) = -Rit;
    Jb.block<3, 3>(3, 21) = Rit;
    Jb.block<3, 3>(3, 9) = -pre.J_v_ba;
    Jb.block<3, 3>(3, 12) = -pre.J_v_bg;
    Jb.block<3, 3>(6, 0) = skew(Ria_p);
    Jb.block<3, 3>(6, 3) = -Rit;
    Jb.block<3, 3>(6, 18) = Rit;
    Jb.block<3, 3>(6, 6) = -Rit * dt;
    Jb.block<3, 3>(6, 9) = -pre.J_p_ba;
    Jb.block<3, 3>(6, 12) = -pre.J_p_bg;
    Jb.block<3, 3>(9, 9) = -Mat3::Identity();
    Jb.block<3, 3>(9, 24) = Mat3::Identity();
    Jb.block<3, 3>(12, 12) = -Mat3::Identity();
    Jb.block<3, 3>(12, 27) = Mat3::Identity();
    J->topRows<9>() = pre.Linv * Jb.topRows<9>();
    J->middleRows<3>(9) = wa * Jb.middleRows<3>(9);
    J->middleRows<3>(12) = wg * Jb.middleRows<3>(12);
}

}  // namespace ls
