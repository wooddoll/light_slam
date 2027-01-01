#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ls {
namespace {

template <class Samples>
bool integrate_depth_gyro(const Samples &imu, double cam_t, double depth_t, const Mat3 &R_bc, const Vec3 &bias,
                          double extrapolation, Mat3 *R)
{
    const double t0 = std::min(cam_t, depth_t), t1 = std::max(cam_t, depth_t);
    if (imu.size() < 2 || imu.front().t > t0 || imu.back().t + extrapolation < t1 || t1 <= t0) return false;
    auto next = std::upper_bound(imu.begin(), imu.end(), t0, [](double t, const ImuSample &s) { return t < s.t; });
    const auto gyro = [](const ImuSample &s) { return Vec3(s.gyr[0], s.gyr[1], s.gyr[2]); };
    Mat3 dR = Mat3::Identity();
    for (double t = t0; t < t1;) {
        const auto &a = *(next - 1);
        double end = t1;
        Vec3 w = gyro(a);
        if (next != imu.end()) {
            if (next->t - a.t > 0.04) return false;
            end = std::min(t1, next->t);
            const double s = (t - a.t + (end - t) * 0.5) / (next->t - a.t);
            w += s * (gyro(*next) - w);
            ++next;
        }
        if (!w.allFinite()) return false;
        dR = dR * so3_exp((w - bias) * (end - t));
        t = end;
    }
    if (depth_t < cam_t) dR.transposeInPlace();
    *R = R_bc.transpose() * dR * R_bc;
    return true;
}

bool pixel(const Vec2 &uv, const cv::Mat &img, int *x, int *y)
{
    if (!(uv.x() >= -0.5 && uv.y() >= -0.5 && uv.x() < img.cols - 0.5 && uv.y() < img.rows - 0.5))
        return false;
    *x = (int)(uv.x() + 0.5), *y = (int)(uv.y() + 0.5);
    return true;
}

}  // namespace

bool depth_camera_rotation(const std::vector<ImuSample> &imu, double cam_t, double depth_t,
                           const Mat3 &R_bc, const Vec3 &bias, Mat3 *R)
{
    return integrate_depth_gyro(imu, cam_t, depth_t, R_bc, bias, 0.0, R);
}

DepthSampler::DepthSampler(const DepthParams &p, const PinholeCamera &cam, const PinholeCamera &depth_cam,
                           const DepthCamera &sensor, const SE3 &T_cam0_depth, const cv::Mat &image,
                           const cv::Mat &confidence, const cv::Mat &depth_rays)
    : p_(p), cam_(cam), depth_cam_(depth_cam), T_cam0_depth_(T_cam0_depth), T_depth_cam0_(T_cam0_depth.inv()),
      unit_(1.0 / sensor.depth_factor),
      aligned_(sensor.is_aligned && (T_cam0_depth.R - sensor.T_cam0_depth.R).squaredNorm() < 1e-16)
{
    if (image.type() != CV_16UC1 || image.cols != sensor.width || image.rows != sensor.height) return;
    if (!confidence.empty() && (confidence.type() != CV_8UC1 || confidence.size() != image.size())) return;
    image_ = image;
    confidence_ = confidence;
    if (p_.zbuffer && !aligned_ && depth_rays.type() == CV_32FC2 &&
        depth_rays.cols == (image.cols + 1) / 2 && depth_rays.rows == (image.rows + 1) / 2)
        make_zbuffer(depth_rays);
}

double DepthSampler::pixel_depth(int x, int y) const
{
    if (!confidence_.empty() && !confidence_.ptr<uint8_t>(y)[x]) return 0;
    const double z = image_.ptr<uint16_t>(y)[x] * unit_;
    return z >= p_.min_m && z <= p_.max_m ? z : 0;
}

double DepthSampler::patch_depth(const Vec2 &uv) const
{
    int x, y;
    if (!pixel(uv, image_, &x, &y)) return 0;
    if (!confidence_.empty() && !confidence_.ptr<uint8_t>(y)[x]) return 0;
    if (p_.patch == 1) return pixel_depth(x, y);
    const int r = p_.patch / 2;
    if (x < r || x >= image_.cols - r || y < r || y >= image_.rows - r) return 0;
    std::array<double, 25> values;
    int n = 0;
    double lo = p_.max_m, hi = p_.min_m;
    for (int v = y - r; v <= y + r; v++) {
        for (int u = x - r; u <= x + r; u++) {
            const double z = pixel_depth(u, v);
            if (z <= 0) continue;
            values[n++] = z;
            lo = std::min(lo, z);
            hi = std::max(hi, z);
        }
    }
    if (9 * n < 5 * p_.patch * p_.patch) return 0;
    const auto median = values.begin() + n / 2;
    std::nth_element(values.begin(), median, values.begin() + n);
    return p_.edge_rel > 0 && hi - lo > p_.edge_rel * *median ? 0 : *median;
}

double DepthSampler::march(const Vec3 &ray) const
{
    const Vec3 a = T_depth_cam0_.R * ray;
    const Vec3 &b = T_depth_cam0_.t;
    if (a.z() <= 1e-6) return 0;
    const double near = std::max(p_.min_m, (p_.min_m - b.z()) / a.z());
    const double far = std::min(p_.max_m, (p_.max_m - b.z()) / a.z());
    if (far < near) return 0;
    const Vec3 first = a * near + b, last = a * far + b;
    const Vec2 uv0 = depth_cam_.project_distorted(first), uv1 = depth_cam_.project_distorted(last);
    // Inverse sensor z spaces samples along the epipolar segment in a pinhole camera.
    const double span = (uv1 - uv0).cwiseAbs().maxCoeff();
    if (!std::isfinite(span)) return 0;
    if (span < 1e-6) {
        const double z = patch_depth(uv0);
        return z > 0 ? (z - b.z()) / a.z() : 0;
    }
    const int steps = std::max(2, (int)std::ceil(std::min(48.0, span)));
    const double id0 = 1.0 / first.z(), id1 = 1.0 / last.z(), step = (id0 - id1) / steps;
    const Vec3 slope = b - a * (b.z() / a.z());
    const Vec3 intercept = a / a.z();
    const bool linear_projection = !depth_cam_.is_kb4() && depth_cam_.distortion(0) == 0 &&
                                   depth_cam_.distortion(1) == 0 && depth_cam_.distortion(2) == 0 &&
                                   depth_cam_.distortion(3) == 0;
    if (linear_projection &&
        (std::max(uv0.x(), uv1.x()) < -0.5 || std::max(uv0.y(), uv1.y()) < -0.5 ||
         std::min(uv0.x(), uv1.x()) >= image_.cols - 0.5 ||
         std::min(uv0.y(), uv1.y()) >= image_.rows - 0.5)) return 0;
    const Vec2 pixel_step = (uv1 - uv0) / steps;
    for (int i = 0; i <= steps; i++) {
        const double id = id0 - (double)i * step;
        Vec2 uv;
        if (linear_projection) uv = uv0 + i * pixel_step;
        else uv = depth_cam_.project_distorted(intercept + slope * id);
        int x, y;
        if (!pixel(uv, image_, &x, &y)) continue;
        const double measured = pixel_depth(x, y);
        if (measured <= 0 || std::abs(1.0 / measured - id) > step + unit_ * id * id) continue;
        // Reproject at the measured depth before accepting it. A rejected foreground edge
        // must not turn into a valid background measurement along the same ray.
        const Vec2 refined = depth_cam_.project_distorted(intercept + slope / measured);
        const double median = patch_depth(refined);
        if (median <= 0) return 0;
        const Vec2 checked = depth_cam_.project_distorted(intercept + slope / median);
        if ((checked - refined).cwiseAbs().maxCoeff() <= 0.75) return (median - b.z()) / a.z();
        return 0;
    }
    return 0;
}

void DepthSampler::make_zbuffer(const cv::Mat &depth_rays)
{
    zbuffer_ = cv::Mat::zeros((cam_.height + 1) / 2, (cam_.width + 1) / 2, CV_16UC1);
    for (int y = 0; y < image_.rows; y += 2) {
        const auto *rays = depth_rays.ptr<cv::Vec2f>(y / 2);
        for (int x = 0; x < image_.cols; x += 2) {
            const double z = pixel_depth(x, y);
            if (z <= 0) continue;
            const auto &ray = rays[x / 2];
            const Vec3 X = T_cam0_depth_ * (Vec3(ray[0], ray[1], 1) * z);
            if (!(X.z() >= p_.min_m && X.z() <= std::min(p_.max_m, 65.535))) continue;
            int u, v;
            if (!pixel(cam_.project_distorted(X) * 0.5, zbuffer_, &u, &v)) continue;
            auto &out = zbuffer_.ptr<uint16_t>(v)[u];
            const auto mm = (uint16_t)std::lround(X.z() * 1000);
            if (out == 0 || mm < out) out = mm;
        }
    }
}

float DepthSampler::sample(const cv::Point2f &raw, const Vec2 &undistorted) const
{
    if (image_.empty()) return 0;
    double z = 0;
    if (aligned_) {
        z = patch_depth(Vec2(raw.x, raw.y));
    } else if (!zbuffer_.empty()) {
        int x, y;
        if (pixel(Vec2(raw.x, raw.y) * 0.5, zbuffer_, &x, &y)) z = zbuffer_.ptr<uint16_t>(y)[x] * 0.001;
    } else {
        const Vec2 u = cam_.normalize(undistorted);
        z = march(Vec3(u.x(), u.y(), 1.0));
    }
    return z >= p_.min_m - 1e-8 && z <= p_.max_m + 1e-8 ? (float)z : 0;
}

int DepthSampler::inject(Features *f) const
{
    if (image_.empty() || f->size() == 0) {
        f->depth.clear();
        f->kpr.clear();
        f->depth_sigma.clear();
        return 0;
    }
    f->depth.assign(f->size(), 0);
    f->kpr.assign(f->size(), Vec2::Zero());
    f->depth_sigma.assign(f->size(), 0);
    int count = 0;
    for (size_t i = 0; i < f->size(); i++) {
        const double z = sample(f->kps[i].pt, f->kpu[i]);
        if (z <= 0) continue;
        f->depth[i] = z;
        f->kpr[i] = f->kpu[i] - Vec2(cam_.fx * p_.virtual_b / z, 0);
        if (p_.ba_sigma) f->depth_sigma[i] = p_.sigma_0 + z * (p_.sigma_z + z * p_.sigma_z2);
        count++;
    }
    return count;
}

void System::set_depth_sensor(const DepthCamera &sensor)
{
    if (!p_.depth.input.enable || p_.stereo) return;
    depth_sensor_ = sensor;
    Camera left;
    left.model = cam_.is_kb4() ? CamModel::KB4 : CamModel::Radtan;
    left.width = cam_.width, left.height = cam_.height;
    left.fx = cam_.fx, left.fy = cam_.fy, left.cx = cam_.cx, left.cy = cam_.cy;
    for (int i = 0; i < 4; i++) left.d[i] = cam_.distortion(i);
    depth_sensor_.check_alignment(left);
    depth_cam_.init(sensor);
    depth_on_ = true;
    T_rl_ = SE3(Mat3::Identity(), Vec3(-p_.depth.virtual_b, 0, 0));
    set_stereo(p_.depth.ba, T_rl_);
    set_stereo_ba_max_depth(0);
    set_stereo_ba_weight_depth(0);
    if (p_.depth.zbuffer) {
        const int w = (sensor.width + 1) / 2, h = (sensor.height + 1) / 2;
        std::vector<cv::KeyPoint> pixels;
        pixels.reserve((size_t)w * h);
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++) pixels.emplace_back(2 * x, 2 * y, 1.f);
        const auto undistorted = depth_cam_.undistort(pixels);
        depth_rays_.create(h, w, CV_32FC2);
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++) {
                const Vec2 ray = depth_cam_.normalize(undistorted[y * w + x]);
                depth_rays_.at<cv::Vec2f>(y, x) = cv::Vec2f(ray.x(), ray.y());
            }
    }
    if (out_) out_->event("depth: %s %dx%d %s, %.2f-%.2f m, virtual baseline %.3f m, ba %d, edge %.3f, sigma %.4g %.4g %.4g\n",
                          p_.hw_depth.c_str(), sensor.width, sensor.height, depth_sensor_.is_aligned ? "aligned" : "unaligned",
                          p_.depth.min_m, p_.depth.max_m, p_.depth.virtual_b, (int)p_.depth.ba, p_.depth.edge_rel,
                          p_.depth.sigma_0, p_.depth.sigma_z, p_.depth.sigma_z2);
}

void System::set_depth(const cv::Mat &img, double t, const cv::Mat &confidence, const std::vector<ImuSample> &sync_imu)
{
    if (!depth_on_) return;
    pending_depth_ = {};
    if (img.type() != CV_16UC1 || img.cols != depth_sensor_.width || img.rows != depth_sensor_.height || !std::isfinite(t)) return;
    if (!confidence.empty() && (confidence.type() != CV_8UC1 || confidence.size() != img.size())) return;
    pending_depth_ = {img, confidence, t, sync_imu};
}

bool System::depth_ready() const
{
    return depth_on_ && !depth_frame_.image.empty() &&
           std::abs(depth_frame_.t - cur_.t) <= p_.depth.input.max_dt_s + 1e-6;
}

SE3 System::depth_transform() const
{
    Mat3 R;
    const double t = depth_frame_.t;
    if (p_.depth.gyro_comp && std::abs(cur_.t - t) > 0.001 &&
        (depth_camera_rotation(depth_frame_.imu, cur_.t, t, cam_.T_bc.R, gyro_bias_, &R) ||
         integrate_depth_gyro(imu_buf_, cur_.t, t, cam_.T_bc.R, gyro_bias_, 0.01, &R)))
        return SE3(R, Vec3::Zero()) * depth_sensor_.T_cam0_depth;
    return depth_sensor_.T_cam0_depth;
}

int System::inject_depth(Features *f)
{
    if (!depth_ready()) return 0;
    const auto start = std::chrono::steady_clock::now();
    const DepthSampler sampler(p_.depth, cam_, depth_cam_, depth_sensor_, depth_transform(),
                               depth_frame_.image, depth_frame_.confidence, depth_rays_);
    const int n = sampler.inject(f);
    depth_ms_ += ms_since(start);
    out_->value("depth_ms", depth_ms_);
    out_->value("n_depth", n);
    return n;
}

void System::inject_reloc_depth(const std::shared_ptr<Features> &f, bool target_metric)
{
    if (!depth_on_) return;
    if (!target_metric) {
        if (cur_.f && !cur_.f->depth_sigma.empty()) {
            auto features = std::make_shared<Features>(*cur_.f);
            features->depth.clear();
            features->kpr.clear();
            features->depth_sigma.clear();
            cur_.f = std::move(features);
        }
        return;
    }
    if (!depth_ready()) return;
    if (f) {
        inject_depth(f.get());
    } else if (cur_.f && cur_.f->depth.empty()) {
        auto features = std::make_shared<Features>(*cur_.f);
        inject_depth(features.get());
        cur_.f = std::move(features);
    }
}

void System::depth_klt_gate(const SE3 &Tp, double max_px, double max_rel_id)
{
    if (!depth_ready()) return;
    const DepthSampler sampler(p_.depth, cam_, depth_cam_, depth_sensor_, depth_transform(),
                               depth_frame_.image, depth_frame_.confidence, depth_rays_);
    const double max_px2 = max_px * max_px;
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        auto *mp = cur_.mps[i];
        if (!mp || mp->bad || mp->bearing_only) continue;
        const Vec3 X = Tp * mp->X;
        const Vec2 &u = cur_.f->kpu[i];
        if (X.z() <= 0 || (cam_.project(X) - u).squaredNorm() <= max_px2) continue;
        const double z = sampler.sample(cur_.f->kps[i].pt, u);
        if (z <= 0) continue;
        n_depth_gate_checked_++;
        if (std::abs(X.z() / z - 1) > max_rel_id) {
            cur_.mps[i] = nullptr;
            n_depth_gate_dropped_++;
        }
    }
}

int System::create_depth_points(KeyFrame *kf)
{
    if (!metric_depth_on() || kf->f->depth.empty()) return 0;
    const int new_max = metric_depth_new_max();
    const int balance = stereo_on_ ? p_.stereo_new_bal : p_.depth.new_bal;
    std::vector<std::pair<float, int>> cand;
    for (int i = 0; i < (int)kf->f->size(); i++) {
        if (!kf->f->has_depth(i) || (kf->mps[i] && !kf->mps[i]->bad)) continue;
        if (p_.track_dyn_mask && (bg_ctx_ ? bg_dyn_grid_ : dyn_grid_)[dyn_cell(kf->f->kps[i].pt)] > 0) continue;
        cand.push_back({kf->f->depth[i], i});
    }
    std::sort(cand.begin(), cand.end());
    if (new_max > 0 && (int)cand.size() > new_max) {
        if (balance > 0) {
            // 8x6 spatial grid selection: 1 = nearest round-robin, 2 = depth-balanced (mid/far/close) round-robin
            constexpr int GX = 8, GY = 6, NC = GX * GY;
            std::vector<std::pair<float, int>> cells[NC];
            const float cw = (float)cam_.width / GX, ch = (float)cam_.height / GY;
            for (const auto &c : cand) {
                const cv::Point2f &pt = kf->f->kps[c.second].pt;
                const int gx = std::max(0, std::min(GX - 1, (int)(pt.x / cw)));
                const int gy = std::max(0, std::min(GY - 1, (int)(pt.y / ch)));
                cells[gy * GX + gx].push_back(c);
            }
            if (balance >= 2) {
                // Within each cell (sorted near->far), reorder to interleave middle, far, close
                for (int cid = 0; cid < NC; cid++) {
                    auto &v = cells[cid];
                    const size_t m = v.size();
                    if (m < 3) continue;
                    const size_t i1 = m / 3, i2 = (2 * m) / 3;
                    std::vector<std::pair<float, int>> reord;
                    reord.reserve(m);
                    size_t pm = i1, pf = i2, pc = 0;
                    while (reord.size() < m) {
                        if (pm < i2) reord.push_back(v[pm++]);
                        if (pf < m) reord.push_back(v[pf++]);
                        if (pc < i1) reord.push_back(v[pc++]);
                    }
                    v.swap(reord);
                }
            }
            std::vector<std::pair<float, int>> sel;
            sel.reserve(new_max);
            size_t pos[NC] = {};
            while ((int)sel.size() < new_max) {
                bool added = false;
                for (int cid = 0; cid < NC && (int)sel.size() < new_max; cid++) {
                    if (pos[cid] < cells[cid].size()) {
                        sel.push_back(cells[cid][pos[cid]++]);
                        added = true;
                    }
                }
                if (!added) break;
            }
            cand.swap(sel);
        } else {
            cand.resize(new_max);
        }
    }
    const SE3 T_wc = kf->T_cw.inv();
    const double floor_hc = (vi_done_ && p_.floor_filter) ? effective_floor_height() : 0.0;
    int n_created = 0;
    for (const auto &c : cand) {
        const int i = c.second;
        const Vec2 x = cam_.normalize(kf->f->kpu[i]);
        const Vec3 X = T_wc * Vec3(Vec3(x.x(), x.y(), 1.0) * (double)c.first);
        if (floor_hc > 0.0 && is_below_floor(X, T_wc.t, floor_hc)) continue;
        MapPoint *mp = map_.new_point(X, kf);
        map_.add_obs(mp, kf, i);
        map_.add_descriptor(mp, kf, i, pyr_);
        map_.update_normal_depth(mp, pyr_);
        recent_mps_.push_back(mp);
        if (p_.diag_points && !kf->f->depth_sigma.empty()) {
            if (std::FILE *f = out_->aux("points.csv"))
                std::fprintf(f, "d,%d,%ld,%.9f,%.6f\n", map_no_, mp->id, kf->t, (double)c.first);
        }
        n_created++;
    }
    return n_created;
}

void System::initialize_metric_depth()
{
    std::shared_ptr<Features> hw;
    if (depth_on_) {
        if (cur_.t < depth_init_cooldown_until_) return;
        if (!depth_ready() || cur_.f->size() < (size_t)metric_depth_init_min()) return;
        hw = std::make_shared<Features>(*cur_.f);
        if (inject_depth(hw.get()) < metric_depth_init_min()) return;
    }
    const Features &cf = hw ? *hw : *cur_.f;
    int n = 0;
    double su = 0.0, sv = 0.0, su2 = 0.0, sv2 = 0.0;
    for (int i = 0; i < (int)cf.size(); i++) {
        if (hw && p_.track_dyn_mask && dyn_grid_[dyn_cell(cf.kps[i].pt)] > 0) continue;
        if (!cf.has_depth(i)) continue;
        if (hw) {
            const double u = cf.kps[i].pt.x, v = cf.kps[i].pt.y;
            su += u, sv += v, su2 += u * u, sv2 += v * v;
        }
        n++;
    }
    if (n < metric_depth_init_min()) return;
    if (hw) {
        const double spread = n > 1 ? std::sqrt(std::max(0.0, su2 / n - (su / n) * (su / n)) +
                                                std::max(0.0, sv2 / n - (sv / n) * (sv / n))) : 0.0;
        if (spread < 0.125 * std::min(cam_.width, cam_.height)) return;
    }
    if (hw) {
        cur_.f = std::move(hw);
        depth_metric_map_ = true;
    }
    KeyFrame *k0 = map_.new_keyframe();
    k0->frame_id = cur_.id, k0->t = cur_.t, k0->T_cw = SE3(), k0->f = cur_.f, k0->mps.assign(cf.size(), nullptr);
    const int n_pts = create_depth_points(k0);
    map_.update_covis(k0);
    cur_.T_cw = SE3();
    for (int j = 0; j < (int)cf.size(); j++) cur_.mps[j] = k0->mps[j];
    cur_.ref = k0;
    ref_kf_ = k0;
    last_kf_ = k0;
    last_kf_frame_ = cur_.id;
    local_kfs_ = {k0};
    init_buf_.clear();
    state_ = State::Ok;
    have_vel_ = false;
    have_init_ref_ = false;
    out_->event("%s init at %.6f: %d keypoints with depth of %zu, %d points, median depth %.3f\n",
                stereo_on_ ? "stereo" : "depth", cur_.t, n, cf.size(), n_pts,
                k0->median_depth());
}

}  // namespace ls
