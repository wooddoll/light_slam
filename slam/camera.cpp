#include "camera.h"

#include <algorithm>
#include <cmath>

#include <opencv2/calib3d.hpp>

namespace ls {

void PinholeCamera::init(const Camera &c)
{
    model_ = c.model;
    width = c.width, height = c.height;
    fx = c.fx, fy = c.fy, cx = c.cx, cy = c.cy;
    for (int i = 0; i < 4; i++) d_[i] = c.d[i];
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

std::vector<Vec2> PinholeCamera::undistort(const std::vector<cv::KeyPoint> &kps) const
{
    std::vector<Vec2> out(kps.size());
    if (kps.empty()) return out;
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
