#include "kernel/svo_align.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace ls {
namespace kern {

namespace {

constexpr int kHalf = 2;
constexpr int kPatch = 4;
constexpr int kPix = kPatch * kPatch;  // 16

inline bool sample_bilinear(const KltLevel &lvl, float x, float y, float *val)
{
    const int x0 = (int)std::floor(x);
    const int y0 = (int)std::floor(y);
    if (x0 < 0 || y0 < 0 || x0 + 1 >= lvl.w || y0 + 1 >= lvl.h) return false;
    const float fx = x - (float)x0;
    const float fy = y - (float)y0;
    const uint8_t *r0 = lvl.data + y0 * lvl.stride + x0;
    const uint8_t *r1 = r0 + lvl.stride;
    const float v0 = (1.0f - fx) * (float)r0[0] + fx * (float)r0[1];
    const float v1 = (1.0f - fx) * (float)r1[0] + fx * (float)r1[1];
    *val = (1.0f - fy) * v0 + fy * v1;
    return true;
}

inline bool sample_bilinear_grad(const KltLevel &lvl, float x, float y, float *val, float *gx, float *gy)
{
    const int x0 = (int)std::floor(x);
    const int y0 = (int)std::floor(y);
    if (x0 < 1 || y0 < 1 || x0 + 2 >= lvl.w || y0 + 2 >= lvl.h) return false;
    const float fx = x - (float)x0;
    const float fy = y - (float)y0;
    const float w00 = (1.0f - fx) * (1.0f - fy);
    const float w10 = fx * (1.0f - fy);
    const float w01 = (1.0f - fx) * fy;
    const float w11 = fx * fy;
    auto at = [&](int dx, int dy) -> float {
        const uint8_t *r0 = lvl.data + (y0 + dy) * lvl.stride + (x0 + dx);
        const uint8_t *r1 = r0 + lvl.stride;
        return w00 * r0[0] + w10 * r0[1] + w01 * r1[0] + w11 * r1[1];
    };
    *val = at(0, 0);
    *gx = 0.5f * (at(1, 0) - at(-1, 0));
    *gy = 0.5f * (at(0, 1) - at(0, -1));
    return true;
}

// Solve 6x6 symmetric positive definite system H * x = b via Cholesky/LDLT (double precision for stability)
bool solve_6x6(const double H[36], const double b[6], double x[6])
{
    double L[36] = {};
    double D[6] = {};
    for (int i = 0; i < 6; i++) {
        double s = H[6 * i + i];
        for (int k = 0; k < i; k++) s -= L[6 * i + k] * L[6 * i + k] * D[k];
        if (!(s > 1e-12) || !std::isfinite(s)) return false;
        D[i] = s;
        L[6 * i + i] = 1.0;
        for (int j = i + 1; j < 6; j++) {
            double sj = H[6 * j + i];
            for (int k = 0; k < i; k++) sj -= L[6 * j + k] * L[6 * i + k] * D[k];
            L[6 * j + i] = sj / D[i];
        }
    }
    double y[6] = {};
    for (int i = 0; i < 6; i++) {
        double s = b[i];
        for (int k = 0; k < i; k++) s -= L[6 * i + k] * y[k];
        y[i] = s;
    }
    for (int i = 5; i >= 0; i--) {
        double s = y[i] / D[i];
        for (int k = i + 1; k < 6; k++) s -= L[6 * k + i] * x[k];
        if (!std::isfinite(s)) return false;
        x[i] = s;
    }
    return true;
}

// Rodrigues exp(w^) -> 3x3 row-major rotation matrix
void so3_exp(const double w[3], double R[9])
{
    const double th2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
    const double th = std::sqrt(th2);
    double A, B;
    if (th < 1e-6) {
        A = 1.0 - th2 / 6.0;
        B = 0.5 - th2 / 24.0;
    } else {
        A = std::sin(th) / th;
        B = (1.0 - std::cos(th)) / th2;
    }
    const double wx = w[0], wy = w[1], wz = w[2];
    const double K[9] = {0, -wz, wy, wz, 0, -wx, -wy, wx, 0};
    double K2[9];
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            K2[3 * r + c] = K[3 * r] * K[c] + K[3 * r + 1] * K[3 + c] + K[3 * r + 2] * K[6 + c];
    for (int i = 0; i < 9; i++) R[i] = (i % 4 == 0 ? 1.0 : 0.0) + A * K[i] + B * K2[i];
}

// SO(3) log map: log(R) -> w[3]
void so3_log(const double R[9], double w[3])
{
    const double tr = R[0] + R[4] + R[8];
    const double c = std::max(-1.0, std::min(1.0, 0.5 * (tr - 1.0)));
    const double th = std::acos(c);
    double s = 0.5;
    if (th > 1e-5) s = th / (2.0 * std::sin(th));
    w[0] = s * (R[7] - R[5]);
    w[1] = s * (R[2] - R[6]);
    w[2] = s * (R[3] - R[1]);
}

// Right-multiply T_cr <- T_cr * exp(-xi^), where xi = [dt(3), dth(3)] in ref camera frame:
// X_ref' = X_ref + dt + dth x X_ref => T_delta = (exp(dth^), dt), T_delta^{-1} = (exp(-dth^), -exp(-dth^) * dt)
void compose_inv_delta(const double R[9], const double t[3], const double xi[6], double Rn[9], double tn[3])
{
    const double nw[3] = {-xi[3], -xi[4], -xi[5]};
    double Rd[9];
    so3_exp(nw, Rd);  // exp(-dth^)
    // Rn = R * Rd
    for (int r = 0; r < 3; r++)
        for (int c = 0; c < 3; c++)
            Rn[3 * r + c] = R[3 * r] * Rd[c] + R[3 * r + 1] * Rd[3 + c] + R[3 * r + 2] * Rd[6 + c];
    // td = -Rd * dt; tn = R * td + t = -Rn * dt + t
    for (int r = 0; r < 3; r++)
        tn[r] = t[r] - (Rn[3 * r] * xi[0] + Rn[3 * r + 1] * xi[1] + Rn[3 * r + 2] * xi[2]);
}

struct CachedPatch {
    int idx = -1;
    float ref_norm[kPix];
    float J[kPix * 6];  // row-major 16 x 6: d(I_ref_norm) / d(dt, dth)
};

}  // namespace

SvoAlignResult svo_align_pose(const KltPyr &ref_pyr, const KltPyr &cur_pyr, const SvoPoint *pts, int n_pts,
                              SvoProjFn proj_fn, const void *proj_ctx, double R_cr[9], double t_cr[3],
                              const SvoAlignOptions &opt)
{
    SvoAlignResult res;
    if (!pts || n_pts < opt.min_valid_pts || !proj_fn || ref_pyr.empty() || cur_pyr.empty()) return res;

    const int top_lvl = std::min(opt.max_level, std::min(ref_pyr.n_levels, cur_pyr.n_levels) - 1);
    const int bot_lvl = std::max(0, std::min(opt.min_level, top_lvl));

    double R[9], t[3];
    for (int k = 0; k < 9; k++) R[k] = R_cr[k];
    for (int k = 0; k < 3; k++) t[k] = t_cr[k];

    std::vector<CachedPatch> cache;
    cache.reserve((size_t)n_pts);

    bool any_level_ok = false;
    float first_rmse = -1.0f;
    float last_rmse = 0.0f;
    int last_valid = 0;

    for (int lvl = top_lvl; lvl >= bot_lvl; lvl--) {
        const KltLevel r_img = ref_pyr.level(lvl);
        const KltLevel c_img = cur_pyr.level(lvl);
        const float scale = 1.0f / (float)(1 << lvl);

        // 1. Precompute reference patches and IC Jacobians once for this level
        cache.clear();
        for (int i = 0; i < n_pts; i++) {
            const SvoPoint &p = pts[i];
            if (!(p.Xr[2] > 1e-3f)) continue;
            const float url = (p.ur + 0.5f) * scale - 0.5f;
            const float vrl = (p.vr + 0.5f) * scale - 0.5f;

            float raw[kPix], gx[kPix], gy[kPix];
            float sum = 0.0f;
            bool ok = true;
            int k = 0;
            for (int dy = -kHalf; dy < kHalf; dy++) {
                for (int dx = -kHalf; dx < kHalf; dx++, k++) {
                    if (!sample_bilinear_grad(r_img, url + (float)dx + 0.5f, vrl + (float)dy + 0.5f,
                                              &raw[k], &gx[k], &gy[k])) {
                        ok = false;
                        break;
                    }
                    sum += raw[k];
                }
                if (!ok) break;
            }
            if (!ok) continue;
            const float mean = sum / (float)kPix;
            if (!(mean >= opt.min_mean)) continue;
            const float inv_mean = 1.0f / mean;

            // J_proj(Xr) * d(Xr)/d(dt, dth) in normalized coordinates:
            // d(x/z)/d(dt, dth) = [ 1/z, 0, -x/z^2,  -x*y/z^2, 1 + x^2/z^2, -y/z ]
            // d(y/z)/d(dt, dth) = [ 0, 1/z, -y/z^2, -(1 + y^2/z^2), x*y/z^2, x/z ]
            const float iz = 1.0f / p.Xr[2];
            const float xn = p.Xr[0] * iz;
            const float yn = p.Xr[1] * iz;
            const float Jnx[6] = {iz, 0.0f, -xn * iz, -xn * yn, 1.0f + xn * xn, -yn};
            const float Jny[6] = {0.0f, iz, -yn * iz, -(1.0f + yn * yn), xn * yn, xn};

            // Chain rule with distortion Jacobian Jd (2x2) and pyramid scale
            float Ju[6], Jv[6];
            for (int c = 0; c < 6; c++) {
                Ju[c] = scale * (p.Jd[0] * Jnx[c] + p.Jd[1] * Jny[c]);
                Jv[c] = scale * (p.Jd[2] * Jnx[c] + p.Jd[3] * Jny[c]);
            }

            CachedPatch cp;
            cp.idx = i;
            for (int m = 0; m < kPix; m++) {
                cp.ref_norm[m] = raw[m] * inv_mean;
                const float gxm = gx[m] * inv_mean;
                const float gym = gy[m] * inv_mean;
                for (int c = 0; c < 6; c++) cp.J[6 * m + c] = gxm * Ju[c] + gym * Jv[c];
            }
            cache.push_back(cp);
        }
        if ((int)cache.size() < opt.min_valid_pts) continue;

        // 2. LM-damped Inverse Compositional Gauss-Newton iterations
        auto eval_cost = [&](const double R_[9], const double t_[3], double *cost_out, int *n_valid_out,
                             double H_out[36], double b_out[6]) -> bool {
            if (H_out)
                for (int k = 0; k < 36; k++) H_out[k] = 0.0;
            if (b_out)
                for (int k = 0; k < 6; k++) b_out[k] = 0.0;
            double sum_rho = 0.0;
            int n_val = 0;
            const float hub = opt.huber;

            for (const auto &cp : cache) {
                const SvoPoint &p = pts[cp.idx];
                const float Xc[3] = {
                    (float)(R_[0] * p.Xr[0] + R_[1] * p.Xr[1] + R_[2] * p.Xr[2] + t_[0]),
                    (float)(R_[3] * p.Xr[0] + R_[4] * p.Xr[1] + R_[5] * p.Xr[2] + t_[1]),
                    (float)(R_[6] * p.Xr[0] + R_[7] * p.Xr[1] + R_[8] * p.Xr[2] + t_[2])
                };
                if (!(Xc[2] > 1e-3f)) continue;
                float u0 = 0, v0 = 0;
                proj_fn(proj_ctx, Xc, &u0, &v0);
                const float ucl = (u0 + 0.5f) * scale - 0.5f;
                const float vcl = (v0 + 0.5f) * scale - 0.5f;

                float cur_raw[kPix];
                float sum_c = 0.0f;
                bool ok = true;
                int k = 0;
                for (int dy = -kHalf; dy < kHalf; dy++) {
                    for (int dx = -kHalf; dx < kHalf; dx++, k++) {
                        if (!sample_bilinear(c_img, ucl + (float)dx + 0.5f, vcl + (float)dy + 0.5f, &cur_raw[k])) {
                            ok = false;
                            break;
                        }
                        sum_c += cur_raw[k];
                    }
                    if (!ok) break;
                }
                if (!ok) continue;
                const float mean_c = sum_c / (float)kPix;
                if (!(mean_c >= opt.min_mean)) continue;
                const float inv_mc = 1.0f / mean_c;

                n_val++;
                for (int m = 0; m < kPix; m++) {
                    const float r = cur_raw[m] * inv_mc - cp.ref_norm[m];
                    const float ar = std::abs(r);
                    float w = 1.0f;
                    if (ar <= hub) {
                        sum_rho += 0.5 * (double)(r * r);
                    } else {
                        w = hub / ar;
                        sum_rho += (double)(hub * (ar - 0.5f * hub));
                    }
                    if (H_out && b_out) {
                        const float *Jm = cp.J + 6 * m;
                        const double wr = (double)(w * r);
                        for (int a = 0; a < 6; a++) {
                            const double wja = (double)(w * Jm[a]);
                            // IC update: I_ref(exp(xi^) X_ref) = I_cur(T_cr X_ref) => J * xi = I_cur - I_ref = r
                            b_out[a] += (double)Jm[a] * wr;
                            for (int c = a; c < 6; c++) H_out[6 * a + c] += wja * (double)Jm[c];
                        }
                    }
                }
            }
            if (opt.use_prior && n_val >= opt.min_valid_pts) {
                const double wt2 = (double)opt.prior_wt * (double)opt.prior_wt;
                const double wr2 = (double)opt.prior_wr * (double)opt.prior_wr;
                const double dt[3] = {t_[0] - opt.t_prior[0], t_[1] - opt.t_prior[1], t_[2] - opt.t_prior[2]};
                // dR = R_prior^T * R_
                double dR[9];
                for (int r = 0; r < 3; r++)
                    for (int c = 0; c < 3; c++)
                        dR[3 * r + c] = opt.R_prior[r] * R_[c] + opt.R_prior[3 + r] * R_[3 + c] + opt.R_prior[6 + r] * R_[6 + c];
                double er[3];
                so3_log(dR, er);
                sum_rho += 0.5 * wt2 * (dt[0] * dt[0] + dt[1] * dt[1] + dt[2] * dt[2])
                         + 0.5 * wr2 * (er[0] * er[0] + er[1] * er[1] + er[2] * er[2]);
                if (H_out && b_out) {
                    // t_new = t_ - R_ * xi_t => H_tt += wt2 * I, b_t += wt2 * R_^T * dt
                    // R_new = R_ * exp(-xi_r^) => H_rr += wr2 * I, b_r += wr2 * er
                    for (int a = 0; a < 3; a++) {
                        H_out[7 * a] += wt2;
                        b_out[a] += wt2 * (R_[a] * dt[0] + R_[3 + a] * dt[1] + R_[6 + a] * dt[2]);
                        H_out[7 * (3 + a)] += wr2;
                        b_out[3 + a] += wr2 * er[a];
                    }
                }
            }
            if (H_out)
                for (int a = 0; a < 6; a++)
                    for (int c = 0; c < a; c++) H_out[6 * a + c] = H_out[6 * c + a];
            *cost_out = sum_rho;
            *n_valid_out = n_val;
            return n_val >= opt.min_valid_pts;
        };

        double cost = 0.0, H[36], b[6];
        int n_val = 0;
        if (!eval_cost(R, t, &cost, &n_val, H, b)) continue;
        if (first_rmse < 0.0f) first_rmse = (float)std::sqrt(2.0 * cost / (double)(n_val * kPix));

        double lambda = 1e-3;
        for (int it = 0; it < opt.max_iters; it++) {
            res.iters++;
            double Hd[36];
            for (int k = 0; k < 36; k++) Hd[k] = H[k];
            for (int a = 0; a < 6; a++) Hd[7 * a] += lambda * std::max(1e-4, H[7 * a]);
            double xi[6];
            if (!solve_6x6(Hd, b, xi)) {
                lambda *= 10.0;
                if (lambda > 1e6) break;
                continue;
            }
            double step2 = 0.0;
            for (int a = 0; a < 6; a++) step2 += xi[a] * xi[a];
            if (std::sqrt(step2) < (double)opt.eps) break;

            double Rn[9], tn[3], new_cost = 0.0;
            int new_val = 0;
            compose_inv_delta(R, t, xi, Rn, tn);
            if (eval_cost(Rn, tn, &new_cost, &new_val, nullptr, nullptr) && new_cost < cost) {
                for (int k = 0; k < 9; k++) R[k] = Rn[k];
                for (int k = 0; k < 3; k++) t[k] = tn[k];
                cost = new_cost;
                n_val = new_val;
                lambda = std::max(1e-6, lambda * 0.3);
                eval_cost(R, t, &cost, &n_val, H, b);
            } else {
                lambda *= 5.0;
                if (lambda > 1e6) break;
            }
        }
        any_level_ok = true;
        last_valid = n_val;
        last_rmse = (float)std::sqrt(2.0 * cost / (double)(std::max(1, n_val) * kPix));
    }

    if (!any_level_ok || last_valid < opt.min_valid_pts) return res;
    for (int k = 0; k < 9; k++) R_cr[k] = R[k];
    for (int k = 0; k < 3; k++) t_cr[k] = t[k];
    res.ok = true;
    res.valid_pts = last_valid;
    res.rmse0 = first_rmse >= 0.0f ? first_rmse : last_rmse;
    res.rmse1 = last_rmse;
    return res;
}

}  // namespace kern
}  // namespace ls
