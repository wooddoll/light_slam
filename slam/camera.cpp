#include "camera.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <opencv2/calib3d.hpp>

namespace ls {

void PinholeCamera::init(const Camera &c, const std::string &kernel, bool kb4_lut, double kb4_max_r, double kb4_max_fov_deg,
                         double kb4_obs_weight)
{
    model_ = c.model;
    kernel_ = kernel;
    kb4_lut_on_ = (kb4_lut && model_ == CamModel::KB4);
    kb4_obs_weight_ = model_ == CamModel::KB4 ? std::clamp(kb4_obs_weight, 0.0, 1.0) : 0.0;
    kb4_lut_.clear();
    width = c.width, height = c.height;
    fx = c.fx, fy = c.fy, cx = c.cx, cy = c.cy;
    for (int i = 0; i < 4; i++) d_[i] = c.d[i];
    valid_r_px_ = 0.0;
    if (model_ == CamModel::KB4) {
        double td_lim = 0.0;
        if (kb4_max_fov_deg > 0.0) {
            const double t = 0.5 * kb4_max_fov_deg * (M_PI / 180.0);
            const double t2 = t * t, t4 = t2 * t2;
            td_lim = t * (1.0 + d_[0] * t2 + d_[1] * t4 + d_[2] * t4 * t2 + d_[3] * t4 * t4);
        }
        if (kb4_max_r > 0.0) td_lim = (td_lim > 0.0) ? std::min(td_lim, kb4_max_r) : kb4_max_r;
        if (td_lim > 0.0) valid_r_px_ = td_lim * 0.5 * (fx + fy);
    }
    if (kb4_lut_on_) {
        // 1D 1024-entry float32 LUT for smooth theta(td) (4 KB total; avoids tan() pole curvature)
        constexpr int kLutN = 1024;
        const double inv_fx = 1.0 / fx, inv_fy = 1.0 / fy;
        double td_max = 0.0;
        for (int cy_i = 0; cy_i <= 1; cy_i++)
            for (int cx_i = 0; cx_i <= 1; cx_i++) {
                const double mx = ((cx_i ? width - 1 : 0) - cx) * inv_fx;
                const double my = ((cy_i ? height - 1 : 0) - cy) * inv_fy;
                td_max = std::max(td_max, std::hypot(mx, my));
            }
        kb4_td_max_ = std::max(1.0, td_max * 1.15);
        kb4_inv_step_ = (kLutN - 1) / kb4_td_max_;
        kb4_lut_.resize(kLutN);
        const double tol = 1e-10;
        kb4_lut_[0] = 0.0f;
        for (int i = 1; i < kLutN; i++) {
            const double td = kb4_td_max_ * i / (kLutN - 1);
            double t = td;
            bool ok = false;
            for (int it = 0; it < 20; it++) {
                const double t2 = t * t, t4 = t2 * t2;
                const double f = t * (1.0 + d_[0] * t2 + d_[1] * t4 + d_[2] * t4 * t2 + d_[3] * t4 * t4) - td;
                const double df = 1.0 + t2 * (3.0 * d_[0] + t2 * (5.0 * d_[1] + t2 * (7.0 * d_[2] + t2 * 9.0 * d_[3])));
                if (!(df > 1e-6)) break;
                const double step = f / df;
                t -= step;
                if (t < 0.0) t = 0.0;
                if (std::abs(step) < tol) {
                    ok = true;
                    break;
                }
            }
            kb4_lut_[i] = (float)std::min(ok ? t : td, 1.569);
        }
    }
    K_ = (cv::Mat_<double>(3, 3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
    D_ = (cv::Mat_<double>(1, 4) << c.d[0], c.d[1], c.d[2], c.d[3]);
    T_bc = SE3::from_rowmajor(c.T_bc);
    // bounds: undistort points along the image border
    std::vector<cv::KeyPoint> border;
    for (int i = 0; i <= 20; i++) {
        const float a = (float)i / 20;
        border.emplace_back(a * (width - 1), 0.f, 1.f);
        border.emplace_back(a * (width - 1), (float)(height - 1), 1.f);
        border.emplace_back(0.f, a * (height - 1), 1.f);
        border.emplace_back((float)(width - 1), a * (height - 1), 1.f);
    }
    const auto u = undistort(border);
    min_x = min_y = 1e9, max_x = max_y = -1e9;
    for (const auto &p : u) {
        if (!p.allFinite()) continue;
        min_x = std::min(min_x, p.x()), max_x = std::max(max_x, p.x());
        min_y = std::min(min_y, p.y()), max_y = std::max(max_y, p.y());
    }
    min_x = std::max(min_x, -1.0 * width), max_x = std::min(max_x, 2.0 * width);
    min_y = std::max(min_y, -1.0 * height), max_y = std::min(max_y, 2.0 * height);
}

double PinholeCamera::obs_sigma_scale(double raw_x, double raw_y) const
{
    if (kb4_obs_weight_ <= 0.0) return 1.0;
    const double mx = (raw_x - cx) / fx, my = (raw_y - cy) / fy;
    const double td = std::hypot(mx, my);
    if (td < 1e-8) return 1.0;

    double theta = td;
    for (int i = 0; i < 20; i++) {
        const double t2 = theta * theta, t4 = t2 * t2;
        const double f = theta * (1.0 + d_[0] * t2 + d_[1] * t4 + d_[2] * t4 * t2 + d_[3] * t4 * t4) - td;
        const double df = 1.0 + t2 * (3.0 * d_[0] + t2 * (5.0 * d_[1] + t2 * (7.0 * d_[2] + t2 * 9.0 * d_[3])));
        if (!(df > 1e-6)) return 1.0;
        const double step = f / df;
        theta = std::clamp(theta - step, 0.0, 1.569);
        if (std::abs(step) < 1e-10) break;
    }

    const double t2 = theta * theta, t4 = t2 * t2;
    const double dtd = 1.0 + t2 * (3.0 * d_[0] + t2 * (5.0 * d_[1] + t2 * (7.0 * d_[2] + t2 * 9.0 * d_[3])));
    if (!(dtd > 1e-6)) return 1.0;
    const double radial = 1.0 / (std::cos(theta) * std::cos(theta) * dtd);
    const double tangential = std::tan(theta) / td;
    const double ex = mx / td, ey = my / td, delta = radial - tangential;
    const double j00 = tangential + delta * ex * ex;
    const double j01 = (fx / fy) * delta * ex * ey;
    const double j10 = (fy / fx) * delta * ex * ey;
    const double j11 = tangential + delta * ey * ey;
    const double gain = std::sqrt(0.5 * (j00 * j00 + j01 * j01 + j10 * j10 + j11 * j11));
    if (!std::isfinite(gain)) return 1.0;
    return 1.0 + kb4_obs_weight_ * (std::max(1.0, gain) - 1.0);
}

std::vector<Vec2> PinholeCamera::undistort(const std::vector<cv::KeyPoint> &kps) const
{
    std::vector<Vec2> out(kps.size());
    if (kps.empty()) return out;
    if (kb4_lut_on_ && model_ == CamModel::KB4 && !kb4_lut_.empty()) {
        const double inv_fx = 1.0 / fx, inv_fy = 1.0 / fy;
        const int n_lut = (int)kb4_lut_.size();
        const float *lut = kb4_lut_.data();
        for (size_t i = 0; i < kps.size(); i++) {
            const double mx = (kps[i].pt.x - cx) * inv_fx;
            const double my = (kps[i].pt.y - cy) * inv_fy;
            const double td = std::hypot(mx, my);
            if (td < 1e-10) {
                out[i] = Vec2(cx, cy);
                continue;
            }
            const double fidx = td * kb4_inv_step_;
            double t;
            if (fidx < n_lut - 1) {
                const int idx = (int)fidx;
                const double a = fidx - idx;
                t = (1.0 - a) * (double)lut[idx] + a * (double)lut[idx + 1];
            } else {
                t = (double)lut[n_lut - 1];
            }
            // 1 branchless Newton polish step: squares LUT error (~1e-6 rad -> ~1e-12 rad)
            const double t2 = t * t, t4 = t2 * t2;
            const double f = t * (1.0 + d_[0] * t2 + d_[1] * t4 + d_[2] * t4 * t2 + d_[3] * t4 * t4) - td;
            const double df = 1.0 + t2 * (3.0 * d_[0] + t2 * (5.0 * d_[1] + t2 * (7.0 * d_[2] + t2 * 9.0 * d_[3])));
            if (df > 1e-6) t = std::max(0.0, t - f / df);
            const double tc = std::min(t, 1.569);
            const double s = std::tan(tc) / td;
            out[i] = Vec2(fx * mx * s + cx, fy * my * s + cy);
        }
        return out;
    }
    if (kernel_ == "own") {
        // M7-8 pure cmath iterative unprojection (ported from vio_test core/src/camera.cpp, commit 7c6288e)
        const double inv_fx = 1.0 / fx, inv_fy = 1.0 / fy;
        const double tol = 1e-4 / std::max(fx, fy);  // 1e-4 px accuracy in normalized plane
        if (model_ == CamModel::KB4) {
            for (size_t i = 0; i < kps.size(); i++) {
                const double mx = (kps[i].pt.x - cx) * inv_fx;
                const double my = (kps[i].pt.y - cy) * inv_fy;
                const double td = std::hypot(mx, my);
                if (td < 1e-10) {
                    out[i] = Vec2(cx, cy);
                    continue;
                }
                double t = td;
                bool ok = false;
                for (int it = 0; it < 15; it++) {
                    const double t2 = t * t, t4 = t2 * t2;
                    const double f = t * (1.0 + d_[0] * t2 + d_[1] * t4 + d_[2] * t4 * t2 + d_[3] * t4 * t4) - td;
                    const double df = 1.0 + t2 * (3.0 * d_[0] + t2 * (5.0 * d_[1] + t2 * (7.0 * d_[2] + t2 * 9.0 * d_[3])));
                    if (!(df > 1e-6)) break;
                    const double step = f / df;
                    t -= step;
                    if (t < 0.0) t = 0.0;
                    if (std::abs(step) < tol) {
                        ok = true;
                        break;
                    }
                }
                const double tc = std::min(ok ? t : td, 1.569);
                const double s = std::tan(tc) / td;
                out[i] = Vec2(fx * mx * s + cx, fy * my * s + cy);
            }
        } else {
            // Radtan 2x2 analytic Newton-Raphson
            for (size_t i = 0; i < kps.size(); i++) {
                const double mx = (kps[i].pt.x - cx) * inv_fx;
                const double my = (kps[i].pt.y - cy) * inv_fy;
                double x = mx, y = my;
                for (int it = 0; it < 20; it++) {
                    const double r2 = x * x + y * y;
                    const double rad = 1.0 + d_[0] * r2 + d_[1] * r2 * r2;
                    const double xd = x * rad + 2.0 * d_[2] * x * y + d_[3] * (r2 + 2.0 * x * x);
                    const double yd = y * rad + d_[2] * (r2 + 2.0 * y * y) + 2.0 * d_[3] * x * y;
                    const double ex = xd - mx, ey = yd - my;
                    if (std::abs(ex) < tol && std::abs(ey) < tol) break;
                    const double dr = d_[0] + 2.0 * d_[1] * r2;
                    const double j00 = rad + 2.0 * x * x * dr + 2.0 * d_[2] * y + 6.0 * d_[3] * x;
                    const double j01 = 2.0 * x * y * dr + 2.0 * d_[2] * x + 2.0 * d_[3] * y;
                    const double j11 = rad + 2.0 * y * y * dr + 6.0 * d_[2] * y + 2.0 * d_[3] * x;
                    const double det = j00 * j11 - j01 * j01;
                    if (std::abs(det) < 1e-12) break;
                    const double idet = 1.0 / det;
                    x -= (j11 * ex - j01 * ey) * idet;
                    y -= (-j01 * ex + j00 * ey) * idet;
                }
                out[i] = Vec2(fx * x + cx, fy * y + cy);
            }
        }
        return out;
    }
    std::vector<cv::Point2f> in(kps.size()), und;
    for (size_t i = 0; i < kps.size(); i++) in[i] = kps[i].pt;
    if (model_ == CamModel::KB4) cv::fisheye::undistortPoints(in, und, K_, D_, cv::noArray(), K_);
    else cv::undistortPoints(in, und, K_, D_, cv::noArray(), K_);
    for (size_t i = 0; i < kps.size(); i++) out[i] = Vec2(und[i].x, und[i].y);
    return out;
}

Vec2 PinholeCamera::project_distorted(const Vec3 &Xc) const
{
    const double x = Xc.x() / Xc.z(), y = Xc.y() / Xc.z();
    const double r2 = x * x + y * y;
    if (model_ == CamModel::KB4) {
        const double r = std::sqrt(r2);
        const double t = std::atan(r);
        const double t2 = t * t, t4 = t2 * t2;
        const double td = t * (1.0 + d_[0] * t2 + d_[1] * t4 + d_[2] * t4 * t2 + d_[3] * t4 * t4);
        const double s = r > 1e-8 ? td / r : 1.0;
        return Vec2(fx * x * s + cx, fy * y * s + cy);
    }
    const double rad = 1.0 + d_[0] * r2 + d_[1] * r2 * r2;
    const double xd = x * rad + 2.0 * d_[2] * x * y + d_[3] * (r2 + 2.0 * x * x);
    const double yd = y * rad + d_[2] * (r2 + 2.0 * y * y) + 2.0 * d_[3] * x * y;
    return Vec2(fx * xd + cx, fy * yd + cy);
}

}  // namespace ls
