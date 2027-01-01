#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <stdexcept>
#include <utility>

#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ls {

std::vector<std::string> System::timing_columns(bool depth)
{
    std::vector<std::string> cols = {"orb_ms", "track_ms", "lm_ms", "tri_ms", "fuse_ms", "ba_ms", "kfcull_ms", "n_kp", "n_inliers", "n_local_kf", "n_local_mp", "n_new_mp", "ba_free", "ba_fixed",
            "ba_pts", "ba_obs", "ba_outliers", "ba_reject", "ba_scale", "new_depth_ratio", "new_near_frac", "n_kfs", "track_path", "lkf_age_med", "lkf_age_max", "ref_age", "tri_starved", "suspect", "gyro_err_deg", "gyro_bias_dps", "klt_gain", "klt", "klt_ms", "n_klt", "n_klt_inl", "n_seed", "n_seed_m", "lk_ms", "pyr_ms", "n_carry", "n_klt_all", "vi_ms", "ba_imu", "flow_med", "flow_p90", "still", "loop_ms", "pg_ms", "ba_iters", "ba_dim", "ba_arena_kb", "ba_idm_kb", "pose_iters", "pose_calls", "ops_pose", "ops_ba_lin", "ops_ba_schur", "ops_ba_solve", "ops_ba_backsub", "ops_ba_eval", "ops_ba_imu", "ops_klt_pyr", "ops_klt_track", "ops_feat_det", "ops_feat_desc", "n_stereo", "stereo_ms", "vi_pred_dp", "klt_retry", "coast_wheel", "cst_kp", "cst_pts", "cst_n", "cst_inl", "cst_nw", "cst_dpw", "cst_lm", "cst_inlw", "cst_lmw", "klt_gate", "klt_lost"};
    if (depth) cols.insert(cols.end(), {"depth_ms", "n_depth"});
    return cols;
}

void System::kernel_report()
{
    if (p_.ba.kernel == "ceres" && p_.pose_kernel == "ceres" && p_.klt_kernel == "opencv" && p_.gftt_p.kernel == "opencv") return;
    KernelStats &ks = kernel_stats();
    out_->value("ba_iters", (double)ks.ba_iters);
    out_->value("ba_dim", ks.ba_dim);
    out_->value("ba_arena_kb", ks.ba_arena / 1024.0);
    out_->value("ba_idm_kb", ks.ba_idm / 1024.0);
    out_->value("pose_iters", (double)ks.pose_iters);
    out_->value("pose_calls", (double)ks.pose_calls);
    ks = KernelStats();
    if (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c") {
        using namespace kern;
        const char *cols[PH_COUNT] = {nullptr, "ops_pose", "ops_ba_lin", "ops_ba_schur", "ops_ba_solve", "ops_ba_backsub", "ops_ba_eval", "ops_ba_imu", "ops_klt_pyr", "ops_klt_track", "ops_feat_det", "ops_feat_desc"};
        for (int ph = 1; ph < PH_COUNT; ph++) out_->value(cols[ph], (double)g_ops[ph].total());
        opcount_reset();
    }
}

System::System(const Camera &cam, const SystemParams &p, Output *out) : p_(p), matcher_(cam_, pyr_, p.match), out_(out)
{
    cam_.init(cam, p_.cam_kernel, p_.cam_kb4_lut, p_.cam_kb4_max_r, p_.cam_kb4_max_fov_deg,
              p_.cam_kb4_spherical_residual);
    cam_.raw_search = cam_.is_kb4() && (p.gftt_p.kb4_spherical_patch || p.gftt_p.kb4_match);
    pyr_.init(p.orb.scale, p.orb.levels);
    set_pose_kernel(p_.pose_kernel);
    set_kb4_radial_weight(p_.ba.kb4_radial_weight);
    if (p_.sys_async && p_.sys_async_sim_ms <= 0) bg_thread_ = std::thread(&System::bg_worker_loop, this);
    if (gba_use_thread()) gba_thread_ = std::thread(&System::gba_worker_loop, this);
    map_.params = p.map;
    prev_map_.params = p.map;
    if (!p_.map_load.empty()) {
        MapMeta meta;
        std::string merr;
        if (p_.submap_max_count > 0) {
            std::unique_ptr<Submap> sm(new Submap());
            sm->map.params = p.map;
            if (sm->map.load(p_.map_load, cam_, (int)pyr_.s.size(), &meta, &merr)) {
                sm->id = active_submap_id_;
                active_submap_id_ = next_submap_id_++;
                sm->map_no = 0;
                sm->vi_done = meta.vi_done;
                sm->has_bias = meta.has_bias;
                sm->ba = meta.ba;
                sm->bg = meta.bg;
                if (meta.has_bias) gyro_bias_ = meta.bg;
                sm->mih.set_chunk_bits(p_.loop_mih_bits);
                sm->mih.set_max_desc_per_pt(p_.loop_mih_rep_desc > 0 ? 1 : 0);
                sm->mih.build(sm->map);
                if (out_)
                    out_->event("map loaded into submap %d from %s (%zu kfs, %zu pts, vi=%d)\n", sm->id, p_.map_load.c_str(),
                                sm->map.n_keyframes(), sm->map.points().size(), (int)meta.vi_done);
                submaps_.push_back(std::move(sm));
            } else if (out_) {
                out_->event("map load failed (%s): %s\n", p_.map_load.c_str(), merr.c_str());
            }
        } else if (prev_map_.load(p_.map_load, cam_, (int)pyr_.s.size(), &meta, &merr)) {
            prev_vi_done_ = meta.vi_done;
            prev_has_bias_ = meta.has_bias;
            prev_ba_ = meta.ba;
            prev_bg_ = meta.bg;
            if (meta.has_bias) gyro_bias_ = meta.bg;
            prev_map_no_ = 0;
            prev_mih_.set_chunk_bits(p_.loop_mih_bits);
            prev_mih_.build(prev_map_);
            if (p_.reloc_prev == 0) p_.reloc_prev = 1;
            if (out_)
                out_->event("map loaded from %s (%zu kfs, %zu pts, vi=%d)\n", p_.map_load.c_str(), prev_map_.n_keyframes(),
                            prev_map_.points().size(), (int)meta.vi_done);
        } else if (out_) {
            out_->event("map load failed (%s): %s\n", p_.map_load.c_str(), merr.c_str());
        }
    }
}

void System::set_wheel_extrinsics(const double T_base_imu[16])
{
    Mat3 R;
    Vec3 t;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) R(r, c) = T_base_imu[4 * r + c];
        t[r] = T_base_imu[4 * r + 3];
    }
    T_bi_ = SE3(R, t);
    has_wheel_ = true;
}

void System::set_lidar2d_extrinsics(const SE3 &T_il)
{
    T_il_ = T_il;
    has_lidar2d_ = true;
}

void System::set_lidar2d_scan(const Lidar2DScan *scan)
{
    cur_lidar_scan_ = scan;
}

bool System::wheel_at(double t, double *vx, double *wz) const
{
    if (odom_buf_.empty()) return false;
    if (t < odom_buf_.front().t - 0.15 || t > odom_buf_.back().t + 0.15) return false;
    auto it = std::lower_bound(odom_buf_.begin(), odom_buf_.end(), t, [](const OdomSample &a, double x) { return a.t < x; });
    if (it == odom_buf_.begin()) {
        *vx = it->vx, *wz = it->wz;
        return std::abs(it->t - t) <= 0.15;
    }
    if (it == odom_buf_.end()) {
        *vx = odom_buf_.back().vx, *wz = odom_buf_.back().wz;
        return std::abs(odom_buf_.back().t - t) <= 0.15;
    }
    const OdomSample &b = *it, &a = *(it - 1);
    if (b.t - a.t > 0.3) return false;
    const double s = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
    *vx = a.vx + s * (b.vx - a.vx);
    *wz = a.wz + s * (b.wz - a.wz);
    return true;
}

bool System::track(double t, const cv::Mat &img, const std::vector<ImuSample> &imu, const std::vector<OdomSample> &odom, SE3 *T_wb)
{
    if (p_.wheel_enable && has_wheel_) {
        std::lock_guard<std::mutex> ilk(imu_mtx_);  // sys.async: vi_step reads odom_buf_
        for (const auto &o : odom)
            if (odom_buf_.empty() || o.t > odom_buf_.back().t) odom_buf_.push_back(o);
        const double keep_from = t - std::max(20.0, p_.vi_imu_keep_s + 2.0);
        while (odom_buf_.size() > 2 && odom_buf_[1].t < keep_from) odom_buf_.pop_front();
    }
    return track(t, img, imu, T_wb);
}

bool System::track(double t, const cv::Mat &img, const std::vector<ImuSample> &imu, SE3 *T_wb)
{
    for (const auto &s : imu)
        if (imu_buf_.empty() || s.t > imu_buf_.back().t) imu_buf_.push_back(s);
    // keep what the motion model may still need (last tracked frame), at most a few seconds
    // (before initialization: from the init reference frame, for the two-view gyro check)
    const double keep_from = std::max(have_last_ ? last_.t - 0.05 : have_init_ref_ ? init_ref_.t - 0.05 : t - 0.05, t - 5.0);
    while (imu_buf_.size() > 2 && imu_buf_[1].t < keep_from) imu_buf_.pop_front();
    if (p_.vi_init) {
        std::lock_guard<std::mutex> ilk(imu_mtx_);
        for (const auto &s : imu)
            if (vi_imu_.empty() || s.t > vi_imu_.back().t) vi_imu_.push_back(s);
        if (!bg_pending_) {
            // from the oldest keyframe the next alignment may use (before a map: the init reference)
            const auto kfs = map_.keyframes();
            double from = have_init_ref_ ? std::min(init_ref_.t, t - 1.0)
                        : !sfm_win_.empty() ? std::min(sfm_win_.front().t, t - 1.0)
                                            : t - 1.0;
            if (p_.vi_static && !sfm_win_.empty() && vi_static_ref_ > 0.0)
                from = std::min(from, std::max(vi_static_ref_, t - std::max(20.0, p_.vi_imu_keep_s + 2.0)));
            if (!kfs.empty()) from = vi_done_ ? std::max(kfs.front()->t, t - std::max(p_.vi_check_window, p_.vi_imu_keep_s) - 1.0) : kfs.front()->t;
            if (!kfs.empty() && vi_done_ && vi_prov_) from = std::min(from, std::max(kfs.front()->t, vi_prov_t0_));
            while (vi_imu_.size() > 2 && vi_imu_[1].t < from - 0.1) vi_imu_.pop_front();
        }
    }
    return track(t, img, T_wb);
}

bool System::gyro_delta(double t0, double t1, Mat3 *dR) const
{
    if (imu_buf_.size() < 2 || imu_buf_.front().t > t0 || imu_buf_.back().t < t1 || t1 <= t0) return false;
    auto w_at = [&](double t) -> Vec3 {  // explicit type: "Vec3(...) - b" would dangle
        size_t j = 1;
        while (j + 1 < imu_buf_.size() && imu_buf_[j].t < t) j++;
        const ImuSample &a = imu_buf_[j - 1], &b = imu_buf_[j];
        const double s = b.t > a.t ? std::min(1.0, std::max(0.0, (t - a.t) / (b.t - a.t))) : 0.0;
        return Vec3((1 - s) * a.gyr[0] + s * b.gyr[0], (1 - s) * a.gyr[1] + s * b.gyr[1], (1 - s) * a.gyr[2] + s * b.gyr[2]) - gyro_bias_;
    };
    // midpoint integration over the sample boundaries inside [t0, t1]
    std::vector<double> ts{t0};
    for (const auto &s : imu_buf_)
        if (s.t > t0 && s.t < t1) ts.push_back(s.t);
    ts.push_back(t1);
    Mat3 R = Mat3::Identity();
    for (size_t k = 1; k < ts.size(); k++) {
        const double dt = ts[k] - ts[k - 1];
        if (dt <= 0) continue;
        const Vec3 th = w_at(0.5 * (ts[k] + ts[k - 1])) * dt;
        const double a = th.norm();
        if (a > 1e-12) R = R * Eigen::AngleAxisd(a, th / a).toRotationMatrix();
    }
    *dR = R;
    return true;
}

Mat3 System::gyro_cam_delta(const Mat3 &dRb) const
{
    // R_wb(t1) = R_wb(t0) dRb, R_wc = R_wb R_bc  =>  R_{c1 c0} = R_cb dRb^T R_bc
    const Mat3 &R_bc = cam_.T_bc.R;
    return R_bc.transpose() * dRb.transpose() * R_bc;
}

// img.eq 2 follows vio_test core/src/frontend.cpp vio_histlut_apply / build_lut (e8ebcb9)
static void build_lut(const float *hist, uint8_t *lut)
{
    float total = 0.0f;
    for (int i = 0; i < 256; i++) total += hist[i];
    if (!(total > 0.0f)) {
        for (int i = 0; i < 256; i++) lut[i] = (uint8_t)i;
        return;
    }
    float cdf = 0.0f;
    for (int i = 0; i < 256; i++) {
        cdf += hist[i];
        const float v = 255.0f * cdf / total + 0.5f;
        lut[i] = (uint8_t)(v > 255.0f ? 255.0f : v);
    }
}

cv::Mat System::normalize_brightness(const cv::Mat &in)
{
    if (p_.img_eq == 0 || in.type() != CV_8UC1) return in;
    cv::Mat out(in.size(), CV_8UC1);
    if (p_.img_eq == 1) {
        cv::equalizeHist(in, out);
        return out;
    }
    float h[256] = {};
    if (eq_frames_ == 0) {  // bootstrap: this frame's own subsampled histogram
        for (int y = 0; y < in.rows; y += 4)
            for (int x = 0; x < in.cols; x += 4) h[in.ptr<uint8_t>(y)[x]] += 1.0f;
        std::copy(h, h + 256, eq_hist_);
        build_lut(eq_hist_, eq_lut_);
        std::fill(h, h + 256, 0.0f);
    }
    // one pass: map with the previous frames' LUT, accumulate the 4x4-subsampled histogram
    for (int y = 0; y < in.rows; y++) {
        const uint8_t *src = in.ptr<uint8_t>(y);
        uint8_t *dst = out.ptr<uint8_t>(y);
        for (int x = 0; x < in.cols; x++) dst[x] = eq_lut_[src[x]];
        if ((y & 3) == 0)
            for (int x = 0; x < in.cols; x += 4) h[src[x]] += 1.0f;
    }
    const float ema = (float)p_.img_eq_ema;
    if (eq_frames_ > 0)
        for (int i = 0; i < 256; i++) eq_hist_[i] = ema * eq_hist_[i] + (1.0f - ema) * h[i];
    build_lut(eq_hist_, eq_lut_);
    eq_frames_++;
    return out;
}

bool System::track(double t, const cv::Mat &img_in, SE3 *T_wb)
{
    if (state_ != State::NotInit && have_last_ && t - last_.t > 10.0) {
        wait_bg();
        reset("session gap");
    }
    if (bg_pending_ && !bg_running(t)) bg_handover(t);
    const cv::Mat img = normalize_brightness(img_in);
    cur_ = Frame();
    cur_.id = frame_id_++;
    cur_.t = t;
    if (depth_on_) {
        depth_frame_ = std::exchange(pending_depth_, DepthFrame{});
        depth_ms_ = 0.0;
    }
    if (have_last_) {
        const double dt_f = cur_.t - last_.t;
        if (dt_f > 0.005 && dt_f < 0.2) fg_dt_ema_ = fg_dt_ema_ <= 0.0 ? dt_f : (0.9 * fg_dt_ema_ + 0.1 * dt_f);
    }
    vi_frame_predict();
    // 2D LiDAR 10 Hz scan-to-localmap ICP (non-blocking: only runs on frames that carry a scan)
    lidar_prior_ok_ = false;
    std::vector<Vec3> cur_lidar_pts;
    const Lidar2DScan *lscan = (p_.lidar2d_enable && has_lidar2d_) ? cur_lidar_scan_ : nullptr;
    cur_lidar_scan_ = nullptr;
    if (lscan) {
        n_lidar_scans_++;
        bool lidar_skip_zupt = false;
        bool lidar_skip_tilt = false;
        if (p_.lidar2d_zupt_gate) {
            if (zupt_still_) {
                lidar_skip_zupt = true;
            } else if (p_.wheel_enable && has_wheel_) {
                double vx_w = 0.0, wz_w = 0.0;
                if (wheel_at(t, &vx_w, &wz_w) && std::abs(vx_w) < 0.015 && std::abs(wz_w) < 0.03)
                    lidar_skip_zupt = true;
            }
        }
        if (p_.lidar2d_max_tilt_dps > 0.0 && !imu_buf_.empty()) {
            const Vec3 bg = fr_ok_ ? fr_bg_ : gyro_bias_;
            double max_pr = 0.0;
            for (auto it = imu_buf_.rbegin(); it != imu_buf_.rend(); ++it) {
                if (t - it->t > 0.12) break;
                const Vec3 g_b = T_bi_.R * (Vec3(it->gyr[0], it->gyr[1], it->gyr[2]) - bg);
                max_pr = std::max(max_pr, std::hypot(g_b.x(), g_b.y()) * 180.0 / M_PI);
            }
            if (max_pr > p_.lidar2d_max_tilt_dps) lidar_skip_tilt = true;
        }
        if (lidar_skip_zupt) n_lidar_gated_zupt_++;
        if (lidar_skip_tilt) n_lidar_gated_tilt_++;
        double wz = 0.0;
        if (!imu_buf_.empty()) wz = imu_buf_.back().gyr[2] - gyro_bias_.z();
        if (!lidar_skip_tilt) cur_lidar_pts = Lidar2DIcp::scan_to_body(*lscan, T_il_, 2, 15.0, wz);
        if (!vi_done_fg() && p_.lidar2d_init_scale && cur_lidar_pts.size() >= 20) {
            // Metric path accumulator before vi_init (independent of visual scale)
            if (!lidar_init_has_T_) {
                lidar_init_T_ = SE3();
                lidar_init_icp_.add_scan(cur_lidar_pts, lidar_init_T_, 20);
                lidar_init_has_T_ = true;
                {
                    std::lock_guard<std::mutex> ilk(imu_mtx_);
                    lidar_init_path_.push_back({t, 0.0});
                }
            } else if (!lidar_skip_zupt) {
                SE3 Tpred = lidar_init_T_;
                Mat3 dRb;
                if (have_last_ && gyro_delta(last_.t, t, &dRb)) Tpred.R = lidar_init_T_.R * dRb;
                const Lidar2DIcpResult r = lidar_init_icp_.align(cur_lidar_pts, Tpred);
                if (r.ok) {
                    const double step = (r.T_wb.t - lidar_init_T_.t).head<2>().norm();
                    lidar_init_T_ = r.T_wb;
                    lidar_init_icp_.add_scan(cur_lidar_pts, lidar_init_T_, 20);
                    std::lock_guard<std::mutex> ilk(imu_mtx_);
                    const double prev_d = lidar_init_path_.empty() ? 0.0 : lidar_init_path_.back().second;
                    lidar_init_path_.push_back({t, prev_d + (step < 1.0 ? step : 0.0)});
                }
            }
        } else if (!lidar_skip_zupt && vi_done_fg() && state_ == State::Ok && have_last_ && !lidar_icp_.empty() && cur_lidar_pts.size() >= 20) {
            const SE3 Tp = have_vel_ ? predict() : last_.T_cw;
            const SE3 T_wb_pred = Tp.inv() * cam_.T_bc.inv();
            const Lidar2DIcpResult r = lidar_icp_.align(cur_lidar_pts, T_wb_pred);
            if (r.ok && r.min_eig_xy > 10.0) {
                n_lidar_icp_ok_++;
                lidar_prior_.T_cw = (r.T_wb * cam_.T_bc).inv();
                lidar_prior_.sigma_p = p_.lidar2d_prior_p;
                lidar_prior_.sigma_r = p_.lidar2d_prior_r * M_PI / 180.0;
                lidar_prior_ok_ = true;
                last_lidar_ok_ = true;
                const double step = (t > last_lidar_t_ && t - last_lidar_t_ < 0.5)
                                        ? (r.T_wb.t - last_lidar_Twb_icp_.t).head<2>().norm()
                                        : 0.0;
                {
                    std::lock_guard<std::mutex> ilk(imu_mtx_);
                    const double prev_d = lidar_path_.empty() ? 0.0 : lidar_path_.back().second;
                    lidar_path_.push_back({t, prev_d + (step < 1.0 ? step : 0.0)});
                    while (lidar_path_.size() > 250) lidar_path_.pop_front();
                }
                last_lidar_t_ = t;
                last_lidar_Twb_icp_ = r.T_wb;
                last_lidar_Lambda_ = r.Lambda;
                last_lidar_n_inl_ = r.n_inliers;
                last_lidar_pts_kf_.clear();
                for (size_t k = 0; k < cur_lidar_pts.size(); k += 2) last_lidar_pts_kf_.push_back(cur_lidar_pts[k]);
            }
        }
    }
    int klt = 0;  // 0: no KLT pose, 1: KLT pose but a keyframe frame is due, 2: KLT frame
    bool force_keep = false;  // klt.keep_fallback: this extraction keeps the KLT tracks as keypoints
    std::shared_ptr<Features> prefetched_f;
    double prefetched_ms = 0.0;
    auto extract = [&]() {
        const auto te = std::chrono::steady_clock::now();
        if (p_.gftt) {
            // KLT tracks stay keypoints (their map points too when the KLT pose holds)
            std::vector<cv::Point2f> tp;
            std::vector<MapPoint *> tm;
            if (klt > 0 && (p_.gftt_keep || force_keep))
                for (size_t i = 0; i < cur_.f->size(); i++) {
                    tp.push_back(cur_.f->kps[i].pt);
                    tm.push_back(klt == 1 && cur_.mps[i] && !cur_.outlier[i] ? cur_.mps[i] : nullptr);
                }
            std::vector<int> ti;
            std::shared_ptr<Features> nf;
            double extra_ms = 0.0;
            if (prefetched_f && tp.empty()) {
                nf = std::move(prefetched_f);
                extra_ms = prefetched_ms;
                prefetched_ms = 0.0;
            } else {
                GfttParams gp = p_.gftt_p;
                if (p_.front_grav_brief) gp.brief_angle = grav_brief_angle();
                nf = extract_gftt(img, cam_, gp, tp, &ti);
            }
            if (stereo_on_ && !(p_.stereo_skip_lost && state_ == State::Lost))
                stereo_depth(nf.get(), img, (klt == 1 && p_.stereo_klt_init_tp > 0) ? &cur_ : nullptr);
            if (state_ != State::NotInit && depth_map_usable()) inject_depth(nf.get());
            cur_.f = nf;
            cur_.reset_matches();
            for (size_t i = 0; i < ti.size(); i++)
                if (ti[i] >= 0 && tm[i]) cur_.mps[ti[i]] = tm[i];
            out_->value("orb_ms", extra_ms + ms_since(te));
        } else {
            std::shared_ptr<Features> nf = extract_orb(img, cam_, p_.orb);
            if (stereo_on_ && !(p_.stereo_skip_lost && state_ == State::Lost))
                stereo_depth(nf.get(), img, (klt == 1 && p_.stereo_klt_init_tp > 0) ? &cur_ : nullptr);
            if (state_ != State::NotInit && depth_map_usable()) inject_depth(nf.get());
            cur_.f = nf;
            cur_.reset_matches();
            out_->value("orb_ms", ms_since(te));
        }
        out_->value("n_kp", (double)cur_.f->size());
    };
    // KLT bridge: a frame between keyframes is tracked from the last frame without ORB
    std::vector<cv::Mat> pyr;
    std::vector<MapPoint *> seeds;
    if (p_.klt) {
        const auto tp = std::chrono::steady_clock::now();
        if (p_.klt_kernel == "own") {
            const bool count_ops = (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c");
            const int pyr_lvls = std::max(p_.klt_levels, p_.klt_hi_levels);
            kern::klt_build_pyr(img.data, img.cols, img.rows, (int)img.step, pyr_lvls, &klt_cur_own_pyr_, count_ops);
        } else {
            cv::buildOpticalFlowPyramid(img, pyr, cv::Size(p_.klt_win, p_.klt_win), p_.klt_levels);
        }
        klt_cur_img_ = img;
        out_->value("pyr_ms", ms_since(tp));
        if (state_ == State::Ok && !klt_pts_.empty() && have_last_) klt = klt_track(pyr);
        else if (state_ == State::Lost && p_.klt_lost_keep > 0 && !klt_pts_.empty() && have_last_ && fr_ok_ && cur_.t > last_.t) {
            // lost frame: tracks from the last good image; a pose that agrees with the wheel motion recovers the frame
            n_klt_lost_try_++;
            out_->value("klt_lost", 1.0);
            if (klt_track(pyr, true) == 2 &&
                (!p_.klt_lost_gate || coast_wheel_gate_ok(cur_.T_cw, fr_t_, SE3(fr_Rwb_, fr_p_), fr_bg_))) {
                klt = 2;
                klt_lost_rec_ = true;
                state_ = State::Ok;
                n_klt_lost_rec_++;
                out_->value("klt_lost", 2.0);
            }
        }
        klt_carry_pts_.clear(), klt_carry_kpu_.clear(), klt_carry_mps_.clear();
        klt_obs_pref_.clear();
        // fast rotation blurs the keyframe image: keep the KLT pose and try the next frame
        Mat3 dRb;
        if (klt == 1 && p_.klt_blur_dps > 0 && gyro_delta(last_.t, cur_.t, &dRb)) {
            const double a = Eigen::AngleAxisd(dRb).angle() * 180.0 / M_PI / std::max(1e-3, cur_.t - last_.t);
            if (a > p_.klt_blur_dps) klt = 2;
        }
        // kf.dc_blur_ratio: wake up deferred blurry keyframe as soon as sharpness recovers or max defer is hit
        if (p_.kf_decouple && p_.kf_dc_blur_ratio > 0.0 && dc_blur_pending_ && klt == 2 && state_ == State::Ok && vi_done_fg()) {
            const double sh = fast_lap_var(img);
            if (sh > dc_blur_last_sharp_ * 1.05 || dc_blur_defer_n_ >= p_.kf_dc_blur_max) {
                klt = 1;
                dc_blur_pending_ = false;
            } else {
                dc_blur_defer_n_++;
            }
        }
        // sys.async_defer: a busy backend delays the keyframe while the KLT pose still holds
        if (klt == 1 && p_.sys_async_defer > 0 && bg_running(cur_.t) && bg_defer_n_ < p_.sys_async_defer && n_inliers_ >= p_.klt_min) {
            bool defer_ok = true;
            if (p_.sys_async_defer_adapt) {
                const int min_inl = std::max(p_.klt_min, (int)std::ceil(p_.sys_async_defer_ratio * klt_seed_n_));
                const bool check_flow = p_.sys_async_defer_flow_px >= 0.0;
                const double flow_lim = p_.sys_async_defer_flow_px > 0.0
                                            ? p_.sys_async_defer_flow_px
                                            : (p_.klt_hi_flow_px > 0.0 ? p_.klt_hi_flow_px : 12.0);
                const double dt_lim = (p_.sys_async_defer_dt_k > 0.0 && fg_dt_ema_ > 0.0)
                                          ? std::max(0.06, p_.sys_async_defer_dt_k * fg_dt_ema_)
                                          : 0.08;
                defer_ok = n_inliers_ >= min_inl && have_last_ && (cur_.t - last_.t) < dt_lim &&
                           (!check_flow || last_flow_p90_ < flow_lim);
                if (defer_ok && p_.sys_async_defer_dps > 0.0) {
                    Mat3 dRb_d;
                    if (gyro_delta(last_.t, cur_.t, &dRb_d)) {
                        const double dps = Eigen::AngleAxisd(dRb_d).angle() * 180.0 / M_PI / std::max(1e-3, cur_.t - last_.t);
                        if (dps >= p_.sys_async_defer_dps) defer_ok = false;
                    }
                }
            }
            if (defer_ok) {
                klt = 2;
                bg_defer_n_++;
                n_bg_defer_++;
            }
        }
        out_->value("klt", klt);
    }
    if (klt != 2) {
        bg_defer_n_ = 0;
        // Overlap pure feature extraction with a still-running async backend before blocking in bg_sync().
        if (p_.sys_async && bg_pending_ && bg_running(cur_.t) && p_.gftt && !p_.gftt_keep && !p_.front_grav_brief) {
            const auto te = std::chrono::steady_clock::now();
            std::vector<int> dummy_ti;
            prefetched_f = extract_gftt(img, cam_, p_.gftt_p, {}, &dummy_ti);
            prefetched_ms = ms_since(te);
        }
        bg_sync();  // the keyframe frame works on the backend's map
        if (klt == 1) {
            // Collect seeds after bg_sync() so Map::replace chains resolved in bg_handover() survive into track_seeded().
            for (size_t i = 0; i < cur_.mps.size(); i++) {
                if (!cur_.mps[i] || cur_.outlier[i]) continue;
                if (!p_.gftt || !p_.gftt_keep) {
                    seeds.push_back(cur_.mps[i]);
                    if (p_.klt_obs_prefer > 0.0)
                        klt_obs_pref_[cur_.mps[i]] = {cur_.f->kps[i].pt, cur_.f->kpu[i]};
                }
                if (!p_.gftt) {
                    klt_carry_pts_.push_back(cur_.f->kps[i].pt);
                    klt_carry_kpu_.push_back(cur_.f->kpu[i]);
                    klt_carry_mps_.push_back(cur_.mps[i]);
                }
            }
        }
    }
    // the KLT result, restored if the keyframe frame fails (klt.fallback)
    Frame klt_frame;
    int klt_inl = 0;
    if (klt == 1 && (p_.klt_fallback || p_.klt_keep_fallback || p_.klt_seed_local)) klt_frame = cur_, klt_inl = n_inliers_;
    if (klt != 2) extract();

    auto t1 = std::chrono::steady_clock::now();
    bool ok = false;
    if (state_ == State::NotInit) {
        if (p_.submap_max_count > 0 && !submaps_.empty() && try_reloc_submap(&img)) {
            out_->value("track_ms", ms_since(t1));
            finish_reloc_prev(pyr, img, T_wb);
            if (p_.out_state) {
                Mat6 cov;
                Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
                if (compute_pose_cov(cur_, cam_, pyr_, nullptr, &cov)) {
                    last_cov_wb_ = cov;
                    have_cov_ = true;
                    sp = cov.diagonal().head<3>().cwiseSqrt();
                    sr = cov.diagonal().tail<3>().cwiseSqrt();
                }
                write_state_row(TrackStatus::Reloc, 0.0, T_wb, &sp, &sr);
            }
            if (viz_) viz_emit_frame(true, true, *T_wb);
            return true;
        }
        if (p_.reloc_prev > 0 && !prev_mih_.empty() && try_reloc_prev(false, &img)) {
            out_->value("track_ms", ms_since(t1));
            finish_reloc_prev(pyr, img, T_wb);
            if (p_.out_state) {
                Mat6 cov;
                Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
                if (compute_pose_cov(cur_, cam_, pyr_, nullptr, &cov)) {
                    last_cov_wb_ = cov;
                    have_cov_ = true;
                    sp = cov.diagonal().head<3>().cwiseSqrt();
                    sr = cov.diagonal().tail<3>().cwiseSqrt();
                }
                write_state_row(TrackStatus::Reloc, 0.0, T_wb, &sp, &sr);
            }
            if (viz_) viz_emit_frame(true, true, *T_wb);
            return true;
        }
        if (metric_depth_on()) initialize_metric_depth();
        if (!stereo_on_ && !(depth_on_ && cur_.t < depth_init_cooldown_until_) && state_ != State::Ok) {
            if (p_.init_sfm) initialize_sfm(pyr, img);
            else initialize();
        }
        ok = state_ == State::Ok;
        out_->value("track_ms", ms_since(t1));
        if (ok) {
            *T_wb = (p_.track_eskf > 0 && p_.track_eskf_output && eskf_.valid) ? eskf_.pose_wb() : (cur_.T_cw.inv() * cam_.T_bc.inv());
            last_ = cur_, have_last_ = true;
            if (p_.klt) {
        if (p_.klt_kernel == "own") std::swap(klt_own_pyr_, klt_cur_own_pyr_);
        else klt_pyr_ = pyr;
        klt_img_ = img, klt_seed(true);
    }
        }
        if (p_.out_state) {
            if (ok) {
                Mat6 cov;
                Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
                if (compute_pose_cov(cur_, cam_, pyr_, nullptr, &cov)) {
                    last_cov_wb_ = cov;
                    have_cov_ = true;
                    sp = cov.diagonal().head<3>().cwiseSqrt();
                    sr = cov.diagonal().tail<3>().cwiseSqrt();
                }
                write_state_row(TrackStatus::Ok, 0.0, T_wb, &sp, &sr);
            } else {
                write_state_row(TrackStatus::NotInit, 0.0, nullptr, nullptr, nullptr);
            }
        }
        if (viz_) viz_emit_frame(ok, false, ok ? *T_wb : SE3());
        return ok;
    }
    if (p_.submap_reloc_unaligned && p_.submap_max_count > 0 && state_ == State::Ok && !vi_done_ && klt != 2 &&
        !submaps_.empty() && try_reloc_submap(&img, true)) {
        out_->value("track_ms", ms_since(t1));
        finish_reloc_prev(pyr, img, T_wb);
        if (p_.out_state) {
            Mat6 cov;
            Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
            if (compute_pose_cov(cur_, cam_, pyr_, nullptr, &cov)) {
                last_cov_wb_ = cov;
                have_cov_ = true;
                sp = cov.diagonal().head<3>().cwiseSqrt();
                sr = cov.diagonal().tail<3>().cwiseSqrt();
            }
            write_state_row(TrackStatus::Reloc, 0.0, T_wb, &sp, &sr);
        }
        if (viz_) viz_emit_frame(true, true, *T_wb);
        return true;
    }
    if (p_.reloc_prev >= 2 && state_ == State::Ok && !vi_done_ && klt != 2 && !prev_mih_.empty() && try_reloc_prev(true)) {
        out_->value("track_ms", ms_since(t1));
        finish_reloc_prev(pyr, img, T_wb);
        if (viz_) viz_emit_frame(true, true, *T_wb);
        return true;
    }
    bool tracked = false;
    bool coast_rec = klt_lost_rec_;
    klt_lost_rec_ = false;
    bool seeded_ok = false;  // kf.decouple: the KLT-due frame re-found its map points directly
    bool wb_pose_ok = false;
    bool wb_bootstrapped_frame = false;
    bool hw_depth_bridge = false;
    SE3 wb_Twb_cur;
    double wb_dt_cur = 0.0;
    double wb_dist_cur = 0.0;
    if (state_ == State::Ok && klt == 2) {
        tracked = true;  // pose and n_inliers_ from klt_track
        out_->value("track_path", 5);
    } else if (state_ == State::Ok && klt == 1 && p_.gftt && p_.gftt_keep) {
        tracked = track_local_map();  // map points of the tracks already attached, KLT pose
        out_->value("track_path", tracked ? 4 : 2);
        if (!tracked) tracked = track_reference() && track_local_map();
    } else if (state_ == State::Ok && klt == 1) {
        tracked = track_seeded(seeds);
        seeded_ok = tracked;
        out_->value("track_path", tracked ? 4 : 2);
        // fast motion right after a KLT stretch (typically the first keyframe frame after init):
        // fresh corners no longer sit where KLT tracked, so the KLT positions become the keypoints
        if (!tracked && p_.gftt && p_.klt_keep_fallback && klt_inl >= p_.klt_min) {
            cur_ = klt_frame;
            force_keep = true;
            extract();
            tracked = track_local_map();
            if (tracked) out_->value("track_path", 7);
        }
        if (!tracked && p_.klt_seed_local && klt_inl >= p_.min_inliers) {
            // fresh keypoints: the last keyframe's neighbourhood (a young map: all of it) is searched
            // around the KLT pose, then the local map as usual
            std::vector<MapPoint *> pts;
            if (last_kf_ && !last_kf_->bad) {
                std::vector<KeyFrame *> kfs = last_kf_->best_covis(10);
                kfs.push_back(last_kf_);
                for (KeyFrame *k : kfs)
                    if (!k->bad)
                        for (MapPoint *p : k->mps)
                            if (p && !p->bad) pts.push_back(p);
            }
            tracked = track_projection(klt_frame.T_cw, pts, {2.0, 4.0}) && track_local_map();
            if (tracked) out_->value("track_path", 8);
        }
        if (!tracked) tracked = track_reference() && track_local_map();
    } else if (state_ == State::Ok) {
        // the projection search needs ORB keypoints in the last frame (a KLT frame has none)
        tracked = have_vel_ && !last_.f->desc.empty() ? track_motion() : false;
        if (!tracked && (have_vel_ || (p_.track_vi_motion_map && pred_ok_)) && last_.f->desc.empty() && p_.klt_motion_map)
            tracked = track_motion_map();
        out_->value("track_path", tracked ? 1 : 2);
        if (!tracked) tracked = track_reference();
        if (tracked) tracked = track_local_map();
    } else {
        // with relocalization on, re-acquiring after a loss needs the stricter inlier count too
        const int need = p_.reloc_kfs > 0 ? p_.reloc_min_inliers : p_.min_inliers;
        const double cks = p_.track_coast_th_scale;
        if (p_.track_vi_coast_s > 0 && pred_ok_ && cur_.t - fr_t_ <= p_.track_vi_coast_s && last_kf_ && !last_kf_->bad) {
            std::vector<MapPoint *> pts;
            std::vector<KeyFrame *> kfs = last_kf_->best_covis(15);
            kfs.push_back(last_kf_);
            for (KeyFrame *k : kfs)
                if (!k->bad)
                    for (MapPoint *p : k->mps)
                        if (p && !p->bad) pts.push_back(p);
            if (!pts.empty()) {
                tracked = track_projection(pred_prior_.T_cw, pts, {4.0 * cks, 8.0 * cks});
                out_->value("cst_kp", (double)cur_.f->desc.rows);
                out_->value("cst_pts", (double)pts.size());
                out_->value("cst_n", (double)proj_n_);
                out_->value("cst_inl", (double)proj_inl_);
                if (tracked) {
                    const bool lm_ok = track_local_map();
                    const bool cond_ok = !lm_ok && p_.track_coast_min_inl > 0 && n_inliers_ >= p_.track_coast_min_inl &&
                                         coast_wheel_gate_ok(cur_.T_cw, fr_t_, SE3(fr_Rwb_, fr_p_), fr_bg_);
                    tracked = (lm_ok && n_inliers_ >= need) || cond_ok;
                    out_->value("cst_lm", (double)n_inliers_);
                }
                if (!tracked && p_.track_coast_min_inl > 0 && p_.wheel_enable && has_wheel_ && vi_done_fg() && fr_ok_ && cur_.t > fr_t_) {
                    Mat3 dRw;
                    Vec3 dpw;
                    double dist = 0.0, mdw = 0.0, sdw = 0.0;
                    if (wheel_gyro_delta(imu_buf_, odom_buf_, fr_t_, cur_.t, fr_bg_, T_bi_, wheel_scale_, &dRw, &dpw, &dist, &mdw, &sdw) &&
                        !(p_.wheel_slip_w > 0.0 && (mdw > p_.wheel_slip_w || sdw > 0.5 * std::max(0.2, p_.wheel_slip_w)))) {
                        const SE3 T_wb_w(fr_Rwb_ * dRw, fr_p_ + fr_Rwb_ * dpw);
                        const SE3 T_cw_w = (T_wb_w * cam_.T_bc).inv();
                        if (track_projection(T_cw_w, pts, {4.0 * cks, 8.0 * cks})) {
                            const bool lm_ok = track_local_map();
                            const bool cond_ok = !lm_ok && n_inliers_ >= p_.track_coast_min_inl &&
                                                 coast_wheel_gate_ok(cur_.T_cw, fr_t_, SE3(fr_Rwb_, fr_p_), fr_bg_);
                            tracked = (lm_ok && n_inliers_ >= need) || cond_ok;
                        }
                    }
                }
                if (!tracked && p_.track_coast_wheel) {
                    SE3 T_wheel;
                    if (!wheel_predict(&T_wheel, true)) {
                        out_->value("coast_wheel", -1.0);
                    } else if ((out_->value("cst_dpw", (T_wheel.center() - pred_prior_.T_cw.center()).norm()), true) &&
                               track_projection(T_wheel, pts, {4.0 * cks, 8.0 * cks}) && (out_->value("cst_nw", (double)proj_n_), out_->value("cst_inlw", (double)proj_inl_), true) &&
                               (track_local_map(), out_->value("cst_lmw", (double)n_inliers_), n_inliers_ >= need)) {
                        tracked = true;
                        out_->value("coast_wheel", 1.0);
                    } else {
                        out_->value("coast_wheel", 0.5);
                    }
                }
                if (tracked) {
                    coast_rec = true;
                    n_coast_rec_++;
                    out_->value("track_path", 9);
                }
            }
        }
        if (!tracked) {
            tracked = track_reference() && track_local_map() && n_inliers_ >= need;
            if (!tracked && p_.reloc_kfs > 0) tracked = relocalize();
            if (!tracked && p_.reloc_lost && (p_.reloc_lost != 2 || vi_done_fg()) && (int)map_.n_keyframes() >= p_.reloc_prev_min_kfs) tracked = try_reloc_lost(&img);
        }
        // Recover from IMU coast with a well-spread set of new metric points in one frame.
        const double bridge_s = stereo_on_ ? p_.stereo_lost_bridge_s : p_.depth.lost_bridge_s;
        if (!tracked && metric_depth_on() && bridge_s > 0.0 && vi_done_ && !bg_pending_ && pred_ok_ &&
            lost_count_ >= 2 && cur_.t > fr_t_ && (cur_.t - fr_t_) <= bridge_s &&
            (cur_.t - st_last_bridge_t_) >= 2.0 && cur_.f &&
            (int)cur_.f->size() >= (stereo_on_ ? 100 : metric_depth_init_min()) &&
            (stereo_on_ ? !right_img_.empty() : depth_ready())) {
            std::shared_ptr<Features> nf;
            const Features *fp = cur_.f.get();
            if (cur_.f->depth.empty()) {
                nf = std::make_shared<Features>(*cur_.f);
                if (stereo_on_) stereo_depth(nf.get(), img);
                else inject_depth(nf.get());
                fp = nf.get();
            }
            int n_st = 0;
            double su = 0.0, sv = 0.0, su2 = 0.0, sv2 = 0.0;
            for (size_t i = 0; i < fp->size(); i++) {
                if (!fp->has_depth((int)i)) continue;
                const double u = fp->kps[i].pt.x, v = fp->kps[i].pt.y;
                su += u, sv += v, su2 += u * u, sv2 += v * v;
                n_st++;
            }
            const double spread = n_st > 1 ? std::sqrt(std::max(0.0, su2 / n_st - (su / n_st) * (su / n_st)) +
                                                       std::max(0.0, sv2 / n_st - (sv / n_st) * (sv / n_st))) : 0.0;
            const int min_points = stereo_on_ ? std::max(80, metric_depth_init_min()) : metric_depth_init_min();
            const double min_spread = stereo_on_ ? 60.0 : 0.125 * std::min(cam_.width, cam_.height);
            if (n_st >= min_points && spread >= min_spread) {
                if (nf) cur_.f = nf;
                cur_.T_cw = pred_prior_.T_cw;
                cur_.reset_matches();
                const int max_points = metric_depth_new_max();
                n_inliers_ = max_points > 0 ? std::min(n_st, max_points) : n_st;
                tracked = true;
                coast_rec = true;
                st_last_bridge_t_ = cur_.t;
                n_st_bridge_++;
                hw_depth_bridge = depth_on_;
                out_->event("%s lost bridge at %.6f: gap %.2fs n_st %d spread %.1f\n",
                            stereo_on_ ? "stereo" : "depth", cur_.t, cur_.t - fr_t_, n_st, spread);
                out_->value("track_path", 9);
            }
        }
        // UGV slip-free wheel+gyro kinematic bridge (track.wheel_bridge_s):
        // Avoids resetting the VI metric map during prolonged close-wall blur / blank-wall turns.
        if (!tracked && p_.track_wheel_bridge_s > 0.0 && wb_active_ && p_.wheel_enable && has_wheel_ && vi_done_ && cur_.t > wb_t0_) {
            const double wb_dt = cur_.t - wb_t0_;
            Mat3 dRw;
            Vec3 dpw;
            double dist = 0.0, mdw = 0.0, sdw = 0.0;
            const double slip_lim = p_.wheel_slip_w > 0.0 ? p_.wheel_slip_w : 0.3;
            if (wb_dt <= p_.track_wheel_bridge_s &&
                wheel_gyro_delta(imu_buf_, odom_buf_, wb_t0_, cur_.t, wb_bg_, T_bi_, wheel_scale_, &dRw, &dpw, &dist, &mdw, &sdw) &&
                dist <= 3.0 && !(mdw > slip_lim || sdw > 0.5 * std::max(0.2, slip_lim))) {
                wb_pose_ok = true;
                wb_dt_cur = wb_dt;
                wb_dist_cur = dist;
                wb_Twb_cur = SE3(wb_Twb0_.R * dRw, wb_Twb0_.t + wb_Twb0_.R * dpw);
                const SE3 T_cw_w = (wb_Twb_cur * cam_.T_bc).inv();
                const Vec3 cam_c = T_cw_w.center();
                const Vec3 cam_z = T_cw_w.R.row(2).transpose();
                // Tier 1: re-attach to spatially nearby active-map KFs around wheel-predicted pose
                std::vector<std::pair<double, KeyFrame *>> near_kfs;
                for (KeyFrame *k : map_.keyframes()) {
                    if (!k || k->bad) continue;
                    const double d = (k->T_cw.center() - cam_c).norm();
                    if (d > 1.5) continue;
                    const double cos_v = cam_z.dot(k->T_cw.R.row(2).transpose());
                    if (cos_v < 0.5) continue;  // > 60 deg viewing difference
                    near_kfs.push_back({d, k});
                }
                std::sort(near_kfs.begin(), near_kfs.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
                std::vector<MapPoint *> pts;
                std::unordered_set<MapPoint *> seen_pts;
                for (size_t ki = 0; ki < near_kfs.size() && ki < 12; ki++) {
                    for (MapPoint *mp : near_kfs[ki].second->mps) {
                        if (mp && !mp->bad && seen_pts.insert(mp).second) pts.push_back(mp);
                    }
                }
                if (!pts.empty() && track_projection(T_cw_w, pts, {4.0, 8.0}) && track_local_map() && n_inliers_ >= need) {
                    tracked = true;
                    coast_rec = true;
                    n_wheel_bridge_reattach_++;
                    out_->event("wheel bridge reattach at %.6f: gap %.2fs dist %.2fm inl %d\n", cur_.t, wb_dt, dist, n_inliers_);
                    out_->value("track_path", 9);
                }
                // Tier 2: if still no overlap on a sharp frame after normal coast window (wb_dt >= 0.45 s)
                // and outside cooldown (>= 3.0 s since last bridge), 2-frame wheel-metric triangulation bridge
                if (!tracked && wb_dt >= 0.45 && (cur_.t - wb_last_bridge_t_ >= 3.0) &&
                    p_.track_wheel_bridge_lap < 1e6 && cur_.f && cur_.f->size() >= 150 &&
                    !img.empty() && img.rows >= 16 && img.cols >= 16) {
                    double sum = 0.0, sum2 = 0.0;
                    int cnt = 0;
                    for (int y = 2; y < img.rows - 2; y += 4) {
                        const uint8_t *rm = img.ptr<uint8_t>(y - 1);
                        const uint8_t *rc = img.ptr<uint8_t>(y);
                        const uint8_t *rp = img.ptr<uint8_t>(y + 1);
                        for (int x = 2; x < img.cols - 2; x += 4) {
                            const double lap = 4.0 * rc[x] - rc[x - 1] - rc[x + 1] - rm[x] - rp[x];
                            sum += lap;
                            sum2 += lap * lap;
                            cnt++;
                        }
                    }
                    const double lap_var = cnt >= 100 ? (sum2 / cnt - (sum / cnt) * (sum / cnt)) : 0.0;
                    if (lap_var >= p_.track_wheel_bridge_lap) {
                        if (!wb_seed_valid_ || cur_.t - wb_seed_t_ > 1.0) {
                            wb_seed_t_ = cur_.t;
                            wb_seed_Tcw_ = T_cw_w;
                            wb_seed_Twb_ = wb_Twb_cur;
                            wb_seed_f_ = cur_.f;
                            wb_seed_valid_ = true;
                        } else {
                            const double base_m = (cam_c - wb_seed_Tcw_.center()).norm();
                            if (base_m >= p_.track_wheel_bridge_base) {
                                KeyFrame tmp1, tmp2;
                                tmp1.t = wb_seed_t_, tmp1.T_cw = wb_seed_Tcw_, tmp1.f = wb_seed_f_;
                                tmp1.mps.assign(wb_seed_f_->size(), nullptr);
                                tmp2.t = cur_.t, tmp2.T_cw = T_cw_w, tmp2.f = cur_.f;
                                tmp2.mps.assign(cur_.f->size(), nullptr);
                                std::vector<std::pair<int, int>> matches;
                                matcher_.search_triangulation(tmp1, tmp2, &matches);
                                const double cos_min = std::cos(p_.track_wheel_bridge_par * M_PI / 180.0);
                                const Vec3 O1 = tmp1.T_cw.center(), O2 = tmp2.T_cw.center();
                                struct BridgeTri {
                                    int i1, i2;
                                    Vec3 X;
                                };
                                std::vector<BridgeTri> tris;
                                tris.reserve(matches.size());
                                double su = 0.0, sv = 0.0, su2 = 0.0, sv2 = 0.0;
                                for (const auto &pr : matches) {
                                    const int i1 = pr.first, i2 = pr.second;
                                    const Vec2 x1 = cam_.normalize(tmp1.f->kpu[i1]), x2 = cam_.normalize(tmp2.f->kpu[i2]);
                                    const Vec3 r1 = tmp1.T_cw.R.transpose() * Vec3(x1.x(), x1.y(), 1.0);
                                    const Vec3 r2 = tmp2.T_cw.R.transpose() * Vec3(x2.x(), x2.y(), 1.0);
                                    if (r1.dot(r2) / (r1.norm() * r2.norm()) > cos_min) continue;
                                    Vec3 X;
                                    if (!triangulate(x1, tmp1.T_cw, x2, tmp2.T_cw, &X)) continue;
                                    const Vec3 X1 = tmp1.T_cw * X, X2 = tmp2.T_cw * X;
                                    if (X1.z() < 0.20 || X1.z() > p_.track_wheel_bridge_zmax || X2.z() < 0.20 || X2.z() > p_.track_wheel_bridge_zmax) continue;
                                    const int o1 = tmp1.f->kps[i1].octave, o2 = tmp2.f->kps[i2].octave;
                                    if ((cam_.project(X1) - tmp1.f->kpu[i1]).squaredNorm() * pyr_.inv_s2[o1] > 2.25) continue;
                                    if ((cam_.project(X2) - tmp2.f->kpu[i2]).squaredNorm() * pyr_.inv_s2[o2] > 2.25) continue;
                                    const double d1 = (X - O1).norm(), d2 = (X - O2).norm();
                                    const double rd = d2 / d1, ro = pyr_.s[o1] / pyr_.s[o2], rf = 1.5 * p_.orb.scale;
                                    if (rd * rf < ro || rd > ro * rf) continue;
                                    tris.push_back({i1, i2, X});
                                    const double u = tmp2.f->kps[i2].pt.x, v = tmp2.f->kps[i2].pt.y;
                                    su += u, sv += v, su2 += u * u, sv2 += v * v;
                                }
                                const int n_tri = (int)tris.size();
                                const double spread = n_tri > 1
                                    ? std::sqrt(std::max(0.0, su2 / n_tri - (su / n_tri) * (su / n_tri) +
                                                              sv2 / n_tri - (sv / n_tri) * (sv / n_tri)))
                                    : 0.0;
                                if (n_tri >= p_.track_wheel_bridge_tri && spread >= 40.0) {
                                    KeyFrame *kf1 = map_.new_keyframe();
                                    kf1->frame_id = cur_.id - 1;
                                    kf1->t = wb_seed_t_;
                                    kf1->T_cw = wb_seed_Tcw_;
                                    kf1->f = wb_seed_f_;
                                    kf1->lineage = ref_kf_ ? ref_kf_->lineage : 0;
                                    kf1->mps.assign(wb_seed_f_->size(), nullptr);
                                    kf1->imu_break = true;
                                    kf1->wb_bootstrap = true;
                                    kf1->loop_skip = p_.track_wheel_bridge_noloop_s > 0.0;
                                    if (p_.track_wheel_bridge_noloop_s > 0.0) wb_noloop_until_ = cur_.t + p_.track_wheel_bridge_noloop_s;
                                    kf1->has_imu = true;
                                    kf1->ba = wb_ba_;
                                    kf1->bg = wb_bg_;
                                    double vx1 = 0.0, wz1 = 0.0;
                                    if (wheel_at(kf1->t, &vx1, &wz1)) {
                                        kf1->has_wheel = true;
                                        kf1->wheel_vx = vx1;
                                        kf1->wheel_wz = wz1;
                                        const Vec3 vb1(wheel_scale_ * vx1 - wz1 * T_bi_.t.y(), wz1 * T_bi_.t.x(), 0.0);
                                        kf1->v = wb_seed_Twb_.R * (T_bi_.R.transpose() * vb1);
                                    } else {
                                        kf1->v.setZero();
                                    }
                                    cur_.reset_matches();
                                    for (const auto &tr : tris) {
                                        MapPoint *mp = map_.new_point(tr.X, kf1);
                                        map_.add_obs(mp, kf1, tr.i1);
                                        map_.add_descriptor(mp, kf1, tr.i1, pyr_);
                                        map_.update_normal_depth(mp, pyr_);
                                        recent_mps_.push_back(mp);
                                        cur_.mps[tr.i2] = mp;
                                        cur_.outlier[tr.i2] = false;
                                    }
                                    if (p_.loop_enable) {
                                        if (pg_.empty()) loop_init_from_map();
                                        if (!pg_.empty()) {
                                            const int idx1 = pg_.add_node(kf1->id, kf1->t, wb_seed_Twb_, pg_params());
                                            loop_pending_kfs_.push_back({idx1, kf1});
                                        }
                                    }
                                    cur_.T_cw = T_cw_w;
                                    cur_.ref = kf1;
                                    ref_kf_ = kf1;
                                    last_kf_ = kf1;
                                    n_inliers_ = n_tri;
                                    vi_check_after_t_ = kf1->t;
                                    vi_next_check_ = std::max(vi_next_check_, cur_.t + std::max(p_.vi_check_s, p_.vi_init_s));
                                    vi_prev_check_ = 0.0;
                                    vi_last_check_ = 0.0;
                                    vi_last_wcheck_ = 0.0;
                                    vi_nonpos_streak_ = 0;
                                    wb_last_bridge_t_ = cur_.t;
                                    tracked = true;
                                    coast_rec = true;
                                    wb_bootstrapped_frame = true;
                                    n_wheel_bridge_++;
                                    out_->event("wheel bridge at %.6f: gap %.2fs dist %.2fm base %.3fm tri %d spread %.1f lap %.1f\n",
                                                cur_.t, wb_dt, dist, base_m, n_tri, spread, lap_var);
                                    out_->value("track_path", 9);
                                }
                            }
                        }
                    }
                }
            } else {
                wb_active_ = false;
                wb_seed_valid_ = false;
            }
        }
        if (tracked && !lost_mih_.empty()) {
            lost_mih_.clear();
            lost_reloc_streak_ = 0;
        }
    }
    bool svo_bridged = false;
    if (!tracked && state_ == State::Ok && p_.track_svo_align > 0) {
        if (try_svo_align(&svo_bridged)) {
            tracked = true;
            if (svo_bridged) klt = 2;
        }
    }
    if (!tracked && klt == 1 && p_.klt_fallback && klt_inl >= (p_.klt_fallback_min > 0 ? p_.klt_fallback_min : p_.klt_min)) {
        cur_ = klt_frame, n_inliers_ = klt_inl, klt = 2, tracked = true;
        out_->value("track_path", 6);
    }
    if (!tracked && state_ == State::Ok && lidar_prior_ok_) {
        cur_.T_cw = lidar_prior_.T_cw;
        tracked = true;
        klt = 2;
        n_lidar_lost_rec_++;
        out_->value("track_path", 7);
    }
    out_->value("track_ms", ms_since(t1));
    out_->value("n_inliers", n_inliers_);

    // a pose far beyond the motion model under weak tracking starts the V1_02 collapse (M1 report
    // 5.6): such a frame makes no keyframe and does not become the motion-model reference
    bool suspect = false;
    if (tracked && state_ == State::Ok && p_.jump_ratio > 0 && have_vel_ && have_last_ && ref_kf_ && !bg_pending_) {
        const Vec3 c_last = last_.T_cw.center();
        const double step = (cur_.T_cw.center() - c_last).norm();
        const double pred = (predict().center() - c_last).norm();
        suspect = step > p_.jump_ratio * pred && step > p_.jump_floor * ref_kf_->median_depth() && n_suspect_ < p_.jump_max;
    }
    // gyro consistency (independent of vision): the tracked rotation since the last frame
    Mat3 dRb;
    const bool have_dRb = tracked && state_ == State::Ok && have_last_ && gyro_delta(last_.t, cur_.t, &dRb);
    if (p_.gyro_bias_ema > 0 && !have_dRb) gb_valid_ = false;  // the gyro chain since the last keyframe frame broke
    if (have_dRb) {
        const Mat3 E = gyro_cam_delta(dRb).transpose() * (cur_.T_cw.R * last_.T_cw.R.transpose());
        const double err = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (E.trace() - 1.0)))) * 180.0 / M_PI;
        out_->value("gyro_err_deg", err);
        // online bias, accumulated between keyframe frames (their poses come from descriptor
        // matching, less tied to the gyro-predicted KLT start than KLT frames)
        if (p_.gyro_bias_ema > 0 && !suspect) gb_acc_ = gb_acc_ * dRb;
        out_->value("gyro_bias_dps", gyro_bias_.norm() * 180.0 / M_PI);
        if (p_.gyro_gate_deg > 0 && err > p_.gyro_gate_deg && n_suspect_ < p_.jump_max) suspect = true;
    }
    if (tracked && state_ == State::Ok && pred_ok_) out_->value("vi_pred_dp", (cur_.T_cw.center() - pred_prior_.T_cw.center()).norm());
    n_suspect_ = suspect ? n_suspect_ + 1 : 0;
    out_->value("suspect", suspect ? 1 : 0);
    if (tracked && !svo_bridged) vi_frame_update(false, nullptr);
    if (tracked && suspect) {
        lost_count_ = 0;
        for (size_t i = 0; i < cur_.mps.size(); i++)
            if (cur_.outlier[i]) cur_.mps[i] = nullptr;
        *T_wb = (p_.track_eskf > 0 && p_.track_eskf_output && eskf_.valid) ? eskf_.pose_wb() : (cur_.T_cw.inv() * cam_.T_bc.inv());
        out_->value("n_kfs", (double)(bg_pending_ ? bg_n_kfs0_ : map_.n_keyframes()));
        if (p_.out_state) {
            Vec3 sp = have_cov_ ? last_cov_wb_.diagonal().head<3>().cwiseSqrt() : Vec3(-1, -1, -1);
            Vec3 sr = have_cov_ ? last_cov_wb_.diagonal().tail<3>().cwiseSqrt() : Vec3(-1, -1, -1);
            write_state_row(TrackStatus::Ok, 0.0, T_wb, &sp, &sr);
        }
        return true;
    }
    const bool was_reloc = lost_reloc_hit_;
    if (tracked) {
        if (p_.health_max_dp > 0 && vi_done_fg() && (bg_pending_ ? fg_reset_.empty() : vi_reset_.empty()) && have_last_ && !coast_rec && !lost_reloc_hit_ && cur_.t - last_.t < 0.5) {
            const double dp = (cur_.T_cw.center() - last_.T_cw.center()).norm();
            if (dp > p_.health_max_dp) {
                char why[96];
                std::snprintf(why, sizeof why, "health pos jump %.2f m", dp);
                (bg_pending_ ? fg_reset_ : vi_reset_) = why;
            }
        }
        state_ = State::Ok;
        lost_count_ = 0;
        wb_active_ = false;
        wb_seed_valid_ = false;
        if (!svo_bridged) {
            svo_bridge_streak_ = 0;
            svo_anchor_valid_ = false;
        }
        if (!svo_bridged) {
            have_vel_ = have_last_ && !coast_rec && !lost_reloc_hit_;
            if (have_vel_) vel_ = cur_.T_cw * last_.T_cw.inv(), vel_dt_ = cur_.t - last_.t;
        }
        // KLT bridge: every tracked ORB frame is a keyframe frame (KLT asked for it or was lost)
        bool did_async_kf = false;
        bool want_kf = p_.klt ? klt != 2 : need_keyframe();
        if (want_kf && p_.kf_decouple && klt == 1 && seeded_ok && !lost_reloc_hit_ && vi_done_fg()) {
            const bool use_sharp = (p_.kf_dc_blur_ratio > 0.0 || p_.kf_dc_sharp_pre > 0.0);
            double cur_sharp = 0.0;
            double sharp_scale = 1.0;
            if (use_sharp) {
                cur_sharp = fast_lap_var(img);
                if (dc_sharp_ema_ <= 0.0) dc_sharp_ema_ = cur_sharp;
                else dc_sharp_ema_ = 0.9 * dc_sharp_ema_ + 0.1 * cur_sharp;
                if (p_.kf_dc_sharp_pre > 0.0 && cur_sharp >= dc_sharp_ema_) sharp_scale = p_.kf_dc_sharp_pre;
            }
            bool dc_loop_confirm = false;
            if (p_.loop_dc_confirm && p_.loop_enable && p_.loop_consist > 1 &&
                loop_confirm_pending_.load(std::memory_order_relaxed) != 0) {
                const double ct = loop_confirm_t_.load(std::memory_order_relaxed);
                const double dt_c = cur_.t - ct;
                if (dt_c > p_.loop_consist_s) {
                    loop_confirm_pending_.store(0, std::memory_order_relaxed);
                } else if (dt_c >= 0.08 && (!last_kf_ || last_kf_->bad || (cur_.t - last_kf_->t) >= 0.08)) {
                    if (loop_confirm_pending_.exchange(0, std::memory_order_relaxed) != 0) {
                        dc_loop_confirm = true;
                        n_dc_loop_confirm_++;
                    }
                }
            }
            if (!dc_loop_confirm && !need_keyframe_dc(sharp_scale)) {
                want_kf = false;
                n_dc_skip_++;
            } else if (!dc_loop_confirm && p_.kf_dc_blur_ratio > 0.0 && dc_sharp_ema_ > 0.0 && cur_sharp < p_.kf_dc_blur_ratio * dc_sharp_ema_) {
                const double dt_kf = (last_kf_ && !last_kf_->bad) ? (cur_.t - last_kf_->t) : 1e9;
                const double dt_cap = p_.kf_dc_max_s > 0.0 ? std::min(0.8, std::max(0.5, 1.5 * p_.kf_dc_max_s)) : 0.6;
                if (dc_blur_defer_n_ < p_.kf_dc_blur_max && n_inliers_ >= std::max(p_.klt_min, 40) && dt_kf < dt_cap) {
                    want_kf = false;
                    n_dc_skip_++;
                    n_dc_blur_defer_++;
                    dc_blur_defer_n_++;
                    dc_blur_pending_ = true;
                    dc_blur_last_sharp_ = cur_sharp;
                }
            }
        }
        if (klt == 1 && seeded_ok && !lost_reloc_hit_ && vi_done_fg()) {
            const bool new_want = oracle_kf_hook(img, want_kf);
            if (want_kf && !new_want) n_dc_skip_++;
            want_kf = new_want;
        }
        if (want_kf || hw_depth_bridge) {
            dc_blur_defer_n_ = 0;
            dc_blur_pending_ = false;
            auto t2 = std::chrono::steady_clock::now();
            KeyFrame *prev_kf = last_kf_;
            KeyFrame *kf = create_keyframe();
            if (wb_bootstrapped_frame) kf->wb_bootstrap = true;
            if (p_.lidar2d_enable && p_.lidar2d_ba && last_lidar_ok_ && (kf->t - last_lidar_t_) >= 0.0 && (kf->t - last_lidar_t_) <= 0.15) {
                const SE3 T_wb_kf = kf->T_cw.inv() * cam_.T_bc.inv();
                // Propagate the 10 Hz ICP pose to this 30 Hz KF timestamp using the short odom delta
                const SE3 rel_odom = (kf->t == last_lidar_t_) ? SE3() : (last_lidar_Twb_odom_.inv() * T_wb_kf);
                kf->has_lidar2d = true;
                kf->T_wb_lidar = last_lidar_Twb_icp_ * rel_odom;
                kf->lidar_Lambda = last_lidar_Lambda_;
                kf->lidar_n_inl = last_lidar_n_inl_;
                if (p_.lidar2d_loop) kf->lidar_pts = last_lidar_pts_kf_;
            }
            if (lost_reloc_hit_) {
                kf->imu_break = true;
                if (vi_done_ && p_.vi_ba) {
                    const std::vector<KeyFrame *> all_kfs = map_.keyframes();
                    for (int i = (int)all_kfs.size() - 1; i >= 0; i--) {
                        if (all_kfs[i] != kf && all_kfs[i]->has_imu && all_kfs[i]->ba.allFinite() && all_kfs[i]->bg.allFinite()) {
                            kf->ba = all_kfs[i]->ba;
                            kf->bg = all_kfs[i]->bg;
                            kf->v = lost_reloc_v_;
                            kf->has_imu = true;
                            break;
                        }
                    }
                }
                vi_prev_check_ = 0;
                vi_nonpos_streak_ = 0;
                vi_last_check_ = 0;
    vi_last_wcheck_ = 0;
    vi_last_realign_t_ = -1e18;
    vi_realign_count_ = 0;
    vi_last_realign_ls_ = 0.0;
    last_flow_p90_ = 0.0;
    klt_inl_prev1_ = -1;
    klt_inl_prev2_ = -1;
    fg_dt_ema_ = 0.0;
    klt_pre_sync_n_ = -1;
                vi_check_after_t_ = cur_.t;
                vi_next_check_ = cur_.t + std::max(p_.vi_check_s, p_.vi_init_s);
                trigger_vi_gap_rec(kf->t, "reloc_lost");
                lost_reloc_hit_ = false;
            } else if (vi_done_ && p_.vi_ba) {
                vi_propagate(prev_kf, kf);
            }
            if (p_.vi_zupt && zupt_still_) {
                kf->still = true;
                if (kf->has_imu) kf->v.setZero();
            }
            if (p_.wheel_enable && has_wheel_) {
                double vx = 0, wz = 0;
                if (wheel_at(kf->t, &vx, &wz)) {
                    Vec3 gm = Vec3::Zero();
                    int ng = 0;
                    for (const auto &s : imu_buf_) {
                        if (s.t >= kf->t - 0.1 && s.t <= kf->t + 0.05) {
                            gm += Vec3(s.gyr[0], s.gyr[1], s.gyr[2]);
                            ng++;
                        }
                    }
                    bool slip = false;
                    if (ng > 0 && p_.wheel_slip_w > 0) {
                        const Vec3 bg = kf->has_imu ? kf->bg : gyro_bias_;
                        const double w_imu_z = (T_bi_.R * (gm / ng - bg)).z();
                        if (std::abs(wz - w_imu_z) > p_.wheel_slip_w) slip = true;
                    }
                    if (!slip && kf->has_imu && p_.wheel_slip_v > 0) {
                        const double v_est_x = (T_bi_.R * cam_.T_bc.R * kf->T_cw.R * kf->v).x();
                        const double v_pred_x = wheel_scale_ * vx - wz * T_bi_.t.y();
                        if (std::abs(v_est_x - v_pred_x) > p_.wheel_slip_v) slip = true;
                    }
                    if (!slip) {
                        kf->has_wheel = true;
                        kf->wheel_vx = vx;
                        kf->wheel_wz = wz;
                        n_wheel_used_++;
                    } else {
                        n_wheel_slip_++;
                    }
                }
            }
            const bool sync_vi = (p_.sys_async_sync_vi > 0 &&
                (!vi_done_ || (p_.sys_async_sync_vi >= 2 && p_.vi_init && p_.vi_check_s > 0.0 && kf->t >= vi_next_check_))) ||
                ((p_.track_wheel_bridge_fix & 2) != 0 && wb_bootstrapped_frame);
            if (p_.sys_async && !sync_vi) {
                for (size_t i = 0; i < cur_.mps.size(); i++)
                    if (cur_.outlier[i]) cur_.mps[i] = nullptr;
                last_ = cur_, have_last_ = true;
                if (p_.klt) {
                    if (p_.klt_kernel == "own") std::swap(klt_own_pyr_, klt_cur_own_pyr_);
                    else klt_pyr_ = pyr;
                    klt_img_ = img, klt_seed(true);
                    if (!svo_bridged) update_svo_sharp_anchor();
                }
                launch_bg(kf);
                did_async_kf = true;
                out_->value("lm_ms", ms_since(t2));
            } else {
                if (p_.kf_sync_mps == 2) {
                    int pre_n = 0;
                    for (size_t i = 0; i < cur_.mps.size(); i++)
                        if (cur_.mps[i] && !cur_.mps[i]->bad && !cur_.outlier[i]) pre_n++;
                    klt_pre_sync_n_ = pre_n;
                }
                run_kf_backend(kf);
                out_->value("lm_ms", ms_since(t2));
                // Default (off) is deliberate: points triangulated in this keyframe enter the KLT seeds
                // only after the next keyframe's local-map search finds them again, which screens
                // short-baseline points before pose-only tracking relies on them. Syncing here
                // collapsed V2_03 in 7/10 perturbed runs (reports/M2.md 6.3).
                if (p_.kf_sync_mps > 0)  // same Features: indices agree
                    for (size_t i = 0; i < cur_.mps.size(); i++) {
                        MapPoint *p = kf->mps[i];
                        cur_.mps[i] = p && !p->bad ? p : nullptr;
                        cur_.outlier[i] = false;
                    }
            }
        }
        if (!did_async_kf) {
            // drop outliers before this frame becomes the last one
            for (size_t i = 0; i < cur_.mps.size(); i++)
                if (cur_.outlier[i]) cur_.mps[i] = nullptr;
            last_ = cur_, have_last_ = true;
            if (p_.klt) {
                if (p_.klt_kernel == "own") std::swap(klt_own_pyr_, klt_cur_own_pyr_);
                else klt_pyr_ = pyr;
                klt_img_ = img, klt_seed(klt != 2);
                if (!svo_bridged) update_svo_sharp_anchor();
            }
        }
        *T_wb = (p_.track_eskf > 0 && p_.track_eskf_output && eskf_.valid) ? eskf_.pose_wb() : (cur_.T_cw.inv() * cam_.T_bc.inv());
        if (last_lidar_ok_ && last_lidar_t_ == t) last_lidar_Twb_odom_ = *T_wb;
        if (!cur_lidar_pts.empty() && vi_done_fg()) lidar_icp_.add_scan(cur_lidar_pts, *T_wb, 30);
        ok = true;
    } else {
        const bool entering_lost = (state_ == State::Ok);
        state_ = State::Lost;
        have_vel_ = false;
        svo_bridge_streak_ = 0;
        svo_anchor_valid_ = false;
        if (!(p_.klt_lost_keep > 0 && lost_count_ < p_.klt_lost_keep)) klt_pts_.clear(), klt_mps_.clear(), klt_kpu_.clear();
        if (entering_lost && p_.track_wheel_bridge_s > 0.0 && p_.wheel_enable && has_wheel_ && vi_done_ && have_last_ && map_.n_keyframes() > 5) {
            wb_active_ = true;
            wb_t0_ = last_.t;
            wb_Twb0_ = last_.T_cw.inv() * cam_.T_bc.inv();
            wb_bg_ = fr_ok_ ? fr_bg_ : (last_kf_ && last_kf_->has_imu ? last_kf_->bg : gyro_bias_);
            wb_ba_ = fr_ok_ ? fr_ba_ : (last_kf_ && last_kf_->has_imu ? last_kf_->ba : Vec3::Zero());
            wb_seed_valid_ = false;
        }
        lost_count_++;
        const bool wb_hold = wb_active_ && (entering_lost || wb_pose_ok);
        if (map_.n_keyframes() <= 5 || (!wb_hold && lost_count_ > p_.lost_frames)) reset("tracking lost");
        const double coast_dt = (state_ == State::Lost && vi_done_ && fr_ok_ && pred_ok_) ? (cur_.t - fr_t_) : -1.0;
        const SE3 T_wb_c_check = (coast_dt > 0.0) ? (pred_prior_.T_cw.inv() * cam_.T_bc.inv()) : SE3();
        const bool coast_vel_ok = !(p_.health_max_vel > 0.0 && fr_v_.norm() > p_.health_max_vel) &&
                                  !(p_.health_max_dp > 0.0 && coast_dt > 0.0 && (T_wb_c_check.t - fr_p_).norm() > p_.health_max_dp);
        const bool coasting = p_.track_vi_coast_s > 0 && coast_dt > 0.0 && coast_dt <= p_.track_vi_coast_s && coast_vel_ok;
        if (state_ == State::Lost && wb_pose_ok && (p_.track_coast_output || p_.out_state)) {
            const double sp_w = 0.02 + 0.05 * wb_dist_cur;
            const double sr_w = 0.01 + 0.02 * wb_dt_cur;
            const Vec3 sp(sp_w, sp_w, sp_w), sr(sr_w, sr_w, sr_w);
            if (p_.track_coast_output) {
                *T_wb = wb_Twb_cur;
                ok = true;
                n_coast_out_++;
            }
            if (p_.out_state) write_state_row(TrackStatus::Coast, wb_dt_cur, &wb_Twb_cur, &sp, &sr);
        } else if (coasting && (p_.track_coast_output || p_.out_state)) {
            const SE3 T_wb_c = (p_.track_eskf == 3 && eskf_.valid) ? eskf_.pose_wb() : (pred_prior_.T_cw.inv() * cam_.T_bc.inv());
            Vec3 sp, sr;
            if (p_.track_eskf > 0 && eskf_.valid) {
                sp = eskf_.sigma_p_vec();
                sr = eskf_.sigma_r_vec();
            } else {
                const Mat3 cov_p = (have_cov_ ? Mat3(last_cov_wb_.topLeftCorner<3, 3>()) : Mat3(Mat3::Identity() * 1e-4)) +
                                   fr_Rwb_ * pred_pre_.cov.block<3, 3>(6, 6) * fr_Rwb_.transpose();
                const Mat3 cov_r = (have_cov_ ? Mat3(last_cov_wb_.bottomRightCorner<3, 3>()) : Mat3(Mat3::Identity() * 1e-4)) +
                                   fr_Rwb_ * pred_pre_.cov.block<3, 3>(0, 0) * fr_Rwb_.transpose();
                sp = cov_p.diagonal().cwiseMax(0.0).cwiseSqrt();
                sr = cov_r.diagonal().cwiseMax(0.0).cwiseSqrt();
            }
            if (p_.track_coast_output) {
                *T_wb = T_wb_c;
                ok = true;
                n_coast_out_++;
            }
            if (p_.out_state) write_state_row(TrackStatus::Coast, coast_dt, &T_wb_c, &sp, &sr);
        } else if (p_.out_state) {
            write_state_row(state_ == State::NotInit ? TrackStatus::NotInit : TrackStatus::Lost, 0.0, nullptr, nullptr, nullptr);
        }
    }
    if (!fg_reset_.empty()) {
        bg_sync();
        if (vi_reset_.empty()) vi_reset_.swap(fg_reset_);
        fg_reset_.clear();
    }
    if (!bg_pending_ && !vi_reset_.empty()) {
        // the frame's pose comes from the map the gate rejected: not reported
        n_health_resets_++;
        reset(vi_reset_);
        vi_reset_.clear();
        ok = false;
        if (p_.out_state) write_state_row(TrackStatus::Lost, 0.0, nullptr, nullptr, nullptr);
    } else if (tracked && p_.out_state) {
        Mat6 cov;
        Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
        if (bg_pending_) {  // the map points are the backend's: the last covariance stands
            if (have_cov_) sp = last_cov_wb_.diagonal().head<3>().cwiseSqrt(), sr = last_cov_wb_.diagonal().tail<3>().cwiseSqrt();
        } else if (compute_pose_cov(cur_, cam_, pyr_, vi_prior(), &cov)) {
            last_cov_wb_ = cov;
            have_cov_ = true;
            sp = cov.diagonal().head<3>().cwiseSqrt();
            sr = cov.diagonal().tail<3>().cwiseSqrt();
        }
        write_state_row(was_reloc ? TrackStatus::Reloc : TrackStatus::Ok, 0.0, T_wb, &sp, &sr);
    }
    out_->value("n_kfs", (double)(bg_pending_ ? bg_n_kfs0_ : map_.n_keyframes()));
    if (viz_) viz_emit_frame(ok, was_reloc, ok ? *T_wb : SE3());
    return ok;
}

void System::viz_emit_frame(bool ok, bool was_reloc, const SE3 &T_wb)
{
    VizFrame vf;
    vf.t = cur_.t;
    vf.frame_id = static_cast<uint32_t>(cur_.id);
    if (state_ == State::NotInit) vf.track_status = 0;
    else if (ok && was_reloc) vf.track_status = 3;
    else if (ok && state_ == State::Lost) vf.track_status = 2;  // Coast
    else if (ok) vf.track_status = 1;
    else vf.track_status = 4;
    vf.zupt_still = zupt_still_;
    vf.vi_done = vi_done_;
    vf.T_wb = T_wb;
    if (!pg_.empty()) {
        pg_.map_to_odom(static_cast<int>(pg_.size()) - 1, &vf.mo_t, &vf.mo_yaw);
    }
    if (fr_ok_) {
        vf.vel = fr_v_;
        vf.ba = fr_ba_;
        vf.bg = fr_bg_;
    } else if (last_kf_ && last_kf_->has_imu) {
        vf.vel = last_kf_->v;
        vf.ba = last_kf_->ba;
        vf.bg = last_kf_->bg;
    }
    // Extract 2D features with age (obs count) & importance (maturity + reliability + multi-desc)
    auto fill_mp_score = [](const MapPoint *mp, VizKp *kp) {
        if (!mp || mp->bad) {
            kp->age_obs = 0;
            kp->importance = 20;
            return;
        }
        const int obs = static_cast<int>(mp->obs.size());
        const int nd = static_cast<int>(mp->descs.size());
        const double fr = mp->n_visible > 0 ? std::min(1.0, static_cast<double>(mp->n_found) / mp->n_visible) : 0.5;
        kp->age_obs = static_cast<uint8_t>(std::min(255, obs));
        // Score in [0, 255]: obs maturity (up to 140) + found_ratio stability (up to 65) + multi-desc (up to 50)
        double sc = std::min(140.0, obs * 11.5) + fr * 65.0 + std::min(50.0, (nd - 1) * 18.0);
        if (mp->bearing_only) sc *= 0.6;
        kp->importance = static_cast<uint8_t>(std::max(0.0, std::min(255.0, sc)));
    };
    if (cur_.f && !cur_.f->kps.empty()) {
        const bool have_flow = (viz_klt_prev_.size() == cur_.f->size());
        vf.kps.reserve(cur_.f->size());
        for (size_t i = 0; i < cur_.f->size(); i++) {
            VizKp kp;
            kp.u = cur_.f->kps[i].pt.x;
            kp.v = cur_.f->kps[i].pt.y;
            kp.prev_u = have_flow ? viz_klt_prev_[i].x : kp.u;
            kp.prev_v = have_flow ? viz_klt_prev_[i].y : kp.v;
            const bool is_out = (i < cur_.outlier.size() && cur_.outlier[i]);
            const MapPoint *mp = (i < cur_.mps.size()) ? cur_.mps[i] : nullptr;
            if (is_out) kp.type = 3;
            else if (have_flow && mp) kp.type = 2;
            else if (mp) kp.type = 1;
            else kp.type = 0;
            fill_mp_score(mp, &kp);
            vf.kps.push_back(kp);
        }
    } else if (!klt_pts_.empty()) {
        vf.kps.reserve(klt_pts_.size());
        for (size_t i = 0; i < klt_pts_.size(); i++) {
            VizKp kp;
            kp.u = klt_pts_[i].x;
            kp.v = klt_pts_[i].y;
            kp.prev_u = kp.u;
            kp.prev_v = kp.v;
            const MapPoint *mp = (i < klt_mps_.size()) ? klt_mps_[i] : nullptr;
            kp.type = mp ? 2 : 0;
            fill_mp_score(mp, &kp);
            vf.kps.push_back(kp);
        }
    }
    viz_klt_prev_.clear();
    const bool new_kf = (last_kf_ && last_kf_->id != viz_last_kf_id_);
    vf.is_kf = new_kf;
    vf.n_total_kfs = bg_pending_ ? viz_n_kfs_ : static_cast<uint32_t>(map_.n_keyframes());
    vf.n_total_mps = viz_n_mps_;
    vf.n_loops = static_cast<uint32_t>(n_loop_accepted_);
    vf.bg_last_ms = static_cast<float>(bg_last_ms_);
    vf.gba_running = gba_running_;
    vf.gba_last_ms = static_cast<float>(gba_res_ms_);
    viz_->on_frame(vf);

    // Emit relocalization revisit highlight
    if (ok && was_reloc) {
        VizRevisitEvent re;
        re.t = cur_.t;
        re.cur_kf_id = last_kf_ ? static_cast<uint32_t>(last_kf_->id) : 0;
        re.mih_votes = static_cast<uint32_t>(n_inliers_);
        re.is_reloc = true;
        if (ref_kf_) re.match_kfs.push_back(static_cast<uint32_t>(ref_kf_->id));
        viz_->on_revisit(re);
    }

    if (new_kf && !bg_pending_) viz_emit_map();
}

void System::viz_emit_map()
{
    if (!viz_ || bg_pending_ || !last_kf_ || last_kf_->bad) return;
    viz_last_kf_id_ = last_kf_->id;

    // Check passive revisit: current KF observing >= 15 mature landmarks from older KFs (gap >= 20)
    if (cur_.t - viz_last_revisit_t_ >= 3.0) {
        std::map<uint32_t, int> old_kf_hits;
        std::vector<uint32_t> old_mps;
        for (MapPoint *mp : last_kf_->mps) {
            if (!mp || mp->bad) continue;
            if (last_kf_->id - mp->first_kf >= 20) {
                old_kf_hits[static_cast<uint32_t>(mp->first_kf)]++;
                if (old_mps.size() < 48) old_mps.push_back(static_cast<uint32_t>(mp->id));
            }
        }
        if (old_mps.size() >= 15) {
            viz_last_revisit_t_ = cur_.t;
            VizRevisitEvent re;
            re.t = cur_.t;
            re.cur_kf_id = static_cast<uint32_t>(last_kf_->id);
            re.mih_votes = static_cast<uint32_t>(old_mps.size());
            re.is_reloc = false;
            for (const auto &kv : old_kf_hits) {
                if (kv.second >= 3 && re.match_kfs.size() < 6) re.match_kfs.push_back(kv.first);
            }
            re.match_mps = std::move(old_mps);
            viz_->on_revisit(re);
        }
    }

    VizMap vm;
    vm.map_epoch = static_cast<uint32_t>(map_no_);
    const auto kfs = map_.keyframes();
    vm.kfs.reserve(kfs.size());
    const long cur_id = ref_kf_ ? ref_kf_->id : last_kf_->id;
    const long ba_tag = last_kf_->id;
    for (KeyFrame *k : kfs) {
        if (!k || k->bad) continue;
        VizKf vk;
        vk.id = static_cast<uint32_t>(k->id);
        vk.T_wb = k->T_cw.inv() * cam_.T_bc.inv();
        if (k->id == cur_id) vk.role = 3;
        else if (k->id == ba_tag) vk.role = 4;
        else if (k->local_ba_for == ba_tag) vk.role = 1;
        else if (k->fixed_ba_for == ba_tag) vk.role = 2;
        else vk.role = 0;
        vm.kfs.push_back(vk);
    }

    // Current live covisibility cluster around last_kf_ (top-12 neighbors, <= 27 edges)
    const std::vector<KeyFrame *> top = last_kf_->best_covis(12);
    {
        std::unordered_set<long> top6;
        for (size_t i = 0; i < top.size(); i++) {
            KeyFrame *nb = top[i];
            if (!nb || nb->bad) continue;
            auto it = last_kf_->covis.find(nb);
            if (it == last_kf_->covis.end() || it->second < 15) continue;
            vm.covis.push_back({static_cast<uint32_t>(last_kf_->id), static_cast<uint32_t>(nb->id),
                                static_cast<uint32_t>(it->second)});
            if (i < 6) top6.insert(nb->id);
        }
        for (size_t i = 0; i < std::min<size_t>(6, top.size()); i++) {
            KeyFrame *ka = top[i];
            if (!ka || ka->bad) continue;
            for (const auto &cv : ka->covis) {
                if (!cv.first || cv.first->bad || cv.second < 15) continue;
                if (cv.first->id > ka->id && top6.count(cv.first->id)) {
                    vm.covis.push_back({static_cast<uint32_t>(ka->id), static_cast<uint32_t>(cv.first->id),
                                        static_cast<uint32_t>(cv.second)});
                }
            }
        }
    }

    // Incremental MapDelta: keep ALL living landmarks (!mp->bad) on screen, remove ONLY culled ones!
    std::unordered_set<const MapPoint *> active_set;
    active_set.reserve(512);
    for (const MapPoint *mp : cur_.mps)
        if (mp && !mp->bad) active_set.insert(mp);
    for (const MapPoint *mp : klt_mps_)
        if (mp && !mp->bad) active_set.insert(mp);

    const bool do_full = viz_force_full_map_ || ((viz_map_seq_++ % 25) == 0);
    viz_force_full_map_ = false;
    std::unordered_set<const MapPoint *> emitted;
    auto push_mp = [&](MapPoint *mp) {
        if (!mp || mp->bad || !emitted.insert(mp).second) return;
        VizMp vmp;
        vmp.id = static_cast<uint32_t>(mp->id);
        vmp.x = static_cast<float>(mp->X.x());
        vmp.y = static_cast<float>(mp->X.y());
        vmp.z = static_cast<float>(mp->X.z());
        vmp.n_desc = static_cast<uint8_t>(std::min<size_t>(255, mp->descs.size()));
        vmp.n_obs = static_cast<uint8_t>(std::min<size_t>(255, mp->obs.size()));
        vmp.flags = (active_set.count(mp) ? 1u : 0u) | (mp->bearing_only ? 2u : 0u);
        const double fr = mp->n_visible > 0 ? std::min(1.0, static_cast<double>(mp->n_found) / mp->n_visible) : 0.5;
        double sc = std::min(140.0, static_cast<double>(mp->obs.size()) * 11.5) + fr * 65.0 +
                    std::min(50.0, std::max(0, static_cast<int>(mp->descs.size()) - 1) * 18.0);
        if (mp->bearing_only) sc *= 0.6;
        vmp.importance = static_cast<uint8_t>(std::max(0.0, std::min(255.0, sc)));
        vm.mps.push_back(vmp);
        viz_live_mps_[mp->id] = mp;
    };

    if (do_full) {
        viz_live_mps_.clear();
        const auto pts = map_.points();
        vm.mps.reserve(pts.size());
        for (MapPoint *mp : pts) push_mp(mp);
    } else {
        vm.mps.reserve(1500);
        for (MapPoint *mp : cur_.mps) push_mp(mp);
        for (MapPoint *mp : klt_mps_) push_mp(mp);
        for (MapPoint *mp : last_kf_->mps) push_mp(mp);
        for (KeyFrame *nb : top) {
            if (!nb || nb->bad) continue;
            for (MapPoint *mp : nb->mps) push_mp(mp);
        }
        // Remove ONLY landmarks that were genuinely culled (mp->bad)
        for (auto it = viz_live_mps_.begin(); it != viz_live_mps_.end();) {
            if (!it->second || it->second->bad) {
                vm.mp_remove.push_back(static_cast<uint32_t>(it->first));
                it = viz_live_mps_.erase(it);
            } else {
                ++it;
            }
        }
    }

    viz_n_kfs_ = static_cast<uint32_t>(vm.kfs.size());
    viz_n_mps_ = static_cast<uint32_t>(viz_live_mps_.size());
    viz_->on_map(vm, do_full);
}

void System::reset(const std::string &reason)
{
    wait_bg();
    bg_pending_ = false;  // the result belongs to the map being dropped
    bg_ho_kf_ = nullptr;
    bg_seed_mps_.clear();
    bg_defer_n_ = 0;
    dc_blur_defer_n_ = 0;
    dc_blur_pending_ = false;
    dc_sharp_ema_ = 0.0;
    dc_blur_last_sharp_ = 0.0;
    fg_reset_.clear();
    lost_mih_.clear();
    lost_reloc_streak_ = 0;
    lost_reloc_hit_ = false;
    loop_mih_.clear();
    loop_pending_kfs_.clear();
    pg_.clear();
    loop_cand_valid_ = false;
    loop_cand_streak_ = 0;
    loop_confirm_pending_.store(0, std::memory_order_relaxed);
    loop_confirm_t_.store(-1.0, std::memory_order_relaxed);
    out_->reset(cur_.t, reason + ", " + std::to_string(map_.n_keyframes()) + " keyframes");
    if (depth_on_ && depth_metric_map_) {
        if (map_.n_keyframes() <= 5) {
            depth_rapid_resets_++;
            const double wait_s = std::min(2.0, 0.25 * (1 << std::min(depth_rapid_resets_ - 1, 3)));
            depth_init_cooldown_until_ = cur_.t + wait_s;
        } else {
            depth_rapid_resets_ = 0;
            depth_init_cooldown_until_ = -1e9;
        }
    }
    const bool gate_reset = !vi_reset_.empty();
    if (p_.vi_reset_carry && vi_done_ && !gate_reset) {
        const std::vector<KeyFrame *> kfs = map_.keyframes();
        for (int i = (int)kfs.size() - 1; i >= 0; i--) {
            if (kfs[i]->has_imu && kfs[i]->bg.allFinite()) {
                std::lock_guard<std::mutex> ilk(imu_mtx_);
                carry_valid_ = true;
                carry_t_ = kfs[i]->t;
                carry_bg_ = kfs[i]->bg;
                break;
            }
        }
    }
    ba_reject_streak_ = 0;
    have_cov_ = false;
    merge_cand_streak_ = 0;
    merge_cand_submap_id_ = -1;
    if (p_.submap_max_count > 0) {
        const bool freeze = !gate_reset && (int)map_.n_keyframes() >= p_.reloc_prev_min_kfs && (!p_.vi_init || vi_done_);
        if (freeze) {
            std::unique_ptr<Submap> sm(new Submap());
            sm->id = active_submap_id_;
            sm->map_no = map_no_;
            sm->vi_done = vi_done_;
            sm->depth_metric = depth_metric_map_;
            sm->last_t = cur_.t;
            sm->map.params = p_.map;
            const std::vector<KeyFrame *> kfs = map_.keyframes();
            for (int i = (int)kfs.size() - 1; i >= 0; i--) {
                if (kfs[i]->has_imu && kfs[i]->ba.allFinite() && kfs[i]->bg.allFinite()) {
                    sm->ba = kfs[i]->ba;
                    sm->bg = kfs[i]->bg;
                    sm->has_bias = true;
                    break;
                }
            }
            std::swap(sm->map, map_);
            sm->mih.set_chunk_bits(p_.loop_mih_bits);
            sm->mih.set_max_desc_per_pt(p_.loop_mih_rep_desc > 0 ? 1 : 0);
            sm->mih.build(sm->map);
            const size_t sm_kfs = sm->map.n_keyframes(), sm_pts = sm->mih.n_points();
            const int sm_id = sm->id;
            submaps_.push_back(std::move(sm));
            // Enforce Atlas memory budget (count and total inactive KF cap).
            auto total_inactive_kfs = [&]() {
                size_t n = 0;
                for (const auto &s : submaps_) n += s->map.n_keyframes();
                return n;
            };
            while ((int)submaps_.size() > p_.submap_max_count ||
                   (p_.submap_max_kfs > 0 && (int)total_inactive_kfs() > p_.submap_max_kfs && submaps_.size() > 1)) {
                out_->event("submap evicted at %.6f: id=%d (%zu kfs)\n", cur_.t, submaps_.front()->id, submaps_.front()->map.n_keyframes());
                discard_submap(submaps_.front().get());
                submaps_.erase(submaps_.begin());
            }
            prev_reloc_streak_ = 0;
            prev_reloc_submap_id_ = -1;
            out_->event("submap frozen at %.6f: id=%d, %zu kfs, %zu pts (atlas %zu submaps, %zu kfs)\n",
                        cur_.t, sm_id, sm_kfs, sm_pts, submaps_.size(), total_inactive_kfs());
        } else {
            dump_keyframes();
            dump_points();
            dump_map();
            map_.clear();
        }
        active_submap_id_ = next_submap_id_++;
    } else {
        const bool freeze = p_.reloc_prev > 0 && !gate_reset && (int)map_.n_keyframes() >= p_.reloc_prev_min_kfs && (!p_.vi_init || vi_done_);
        if (freeze) {
            discard_prev_map();
            prev_has_bias_ = false;
            const std::vector<KeyFrame *> kfs = map_.keyframes();
            for (int i = (int)kfs.size() - 1; i >= 0; i--) {
                if (kfs[i]->has_imu && kfs[i]->ba.allFinite() && kfs[i]->bg.allFinite()) {
                    prev_ba_ = kfs[i]->ba;
                    prev_bg_ = kfs[i]->bg;
                    prev_has_bias_ = true;
                    break;
                }
            }
            std::swap(prev_map_, map_);
            prev_vi_done_ = vi_done_;
            prev_depth_metric_map_ = depth_metric_map_;
            prev_map_no_ = map_no_;
            prev_mih_.set_chunk_bits(p_.loop_mih_bits);
            prev_mih_.build(prev_map_);
            prev_reloc_streak_ = 0;
            out_->event("prev map frozen at %.6f: %zu kfs, %zu pts (%zu buckets)\n", cur_.t, prev_map_.n_keyframes(), prev_mih_.n_points(), prev_mih_.n_buckets());
        } else {
            dump_keyframes();
            dump_points();
            dump_map();
            map_.clear();
        }
    }
    map_no_++;
    viz_last_kf_id_ = -1;
    viz_force_full_map_ = true;
    viz_live_mps_.clear();
    if (viz_) viz_->on_reset(static_cast<uint32_t>(map_no_));
    if (gba_pending_) {
        gba_pending_ = false;
        n_gba_discarded_++;
    }
    if (gba_use_thread()) {
        std::lock_guard<std::mutex> glk(gba_mtx_);
        if (gba_result_ready_) {
            gba_total_ms_ += gba_res_ms_;
            if (gba_res_stats_.rejected) n_gba_rejected_++;
            else n_gba_discarded_++;
            gba_result_ready_ = false;
            gba_res_flag_.store(false, std::memory_order_release);
        }
    }
    gba_last_launch_t_ = -1e9;
    gba_commit_pg_loops_ = 0;
    state_ = State::NotInit;
    depth_metric_map_ = false;
    have_last_ = have_vel_ = have_init_ref_ = false;
    ref_kf_ = nullptr;
    last_kf_ = nullptr;
    local_kfs_.clear();
    local_mps_.clear();
    recent_mps_.clear();
    cands_.clear();
    svo_anchor_valid_ = false;
    svo_sharp_valid_ = false;
    svo_bridge_streak_ = 0;
    wb_active_ = false;
    wb_seed_valid_ = false;
    wb_last_bridge_t_ = -1e18;
    st_last_bridge_t_ = -1e18;
    st_pyr_r_frame_id_ = -1;
    st_pyr_r_levels_ = -1;
    lost_count_ = 0;
    n_suspect_ = 0;
    vi_done_ = false;
    vi_init_t_ = 0.0;
    vi_gap_rec_until_ = 0.0;
    vi_gap_rec_since_ = 0.0;
    vi_gap_rec_stable_ = 0;
    vi_gap_rec_has_prev_ = false;
    vi_gap_rec_rot_deg_ = 0.0;
    vi_gap_rec_dv_ = 0.0;
    vi_gap_rec_ba_hist_.clear();
    vi_prov_ = false;
    vi_scale_ok_ = false;
    vi_check_after_t_ = 0;
    zupt_since_ = -1, zupt_still_ = false;
    fr_ok_ = pred_ok_ = false;
    eskf_.reset();
    vi_prev_check_ = 0;
    vi_nonpos_streak_ = 0;
    vi_last_check_ = 0;
    vi_last_wcheck_ = 0;
    vi_last_realign_t_ = -1e18;
    vi_realign_count_ = 0;
    vi_last_realign_ls_ = 0.0;
    vi_last_ok_t_ = -1.0;
    last_flow_p90_ = 0.0;
    klt_inl_prev1_ = -1;
    klt_inl_prev2_ = -1;
    fg_dt_ema_ = 0.0;
    klt_pre_sync_n_ = -1;
    // init.reuse_s: the recent keyframe frames (and this one, which was extracted) restart the
    // initialization at once; a reference too far away fails its match count and restarts as usual
    init_buf_.clear();
    init_disp_.clear();
    sfm_clear();
    if (p_.init_multi > 0 && p_.init_reuse_s > 0 && !recent_kff_.empty()) {
        if (cur_.f && cur_.t > recent_kff_.back().t) {
            Frame f;
            f.id = cur_.id, f.t = cur_.t, f.f = cur_.f;
            recent_kff_.push_back(f);
        }
        while (!recent_kff_.empty() && (recent_kff_.front().t < cur_.t - p_.init_reuse_s || (int)recent_kff_.front().f->size() <= p_.init_min_kps))
            recent_kff_.pop_front();
        if (!recent_kff_.empty()) {
            init_ref_ = recent_kff_.front(), have_init_ref_ = true;
            for (size_t i = 1; i < recent_kff_.size(); i++) {
                init_buf_.push_back(recent_kff_[i]);
                init_disp_.push_back(0.0);
            }
            out_->event("init reuse at %.6f: reference %.6f, %zu candidates\n", cur_.t, init_ref_.t, init_buf_.size());
        }
    }
    recent_kff_.clear();
    std::memset(dyn_grid_, 0, sizeof dyn_grid_);
    last_ = Frame();
    klt_pts_.clear(), klt_mps_.clear(), klt_kpu_.clear(), klt_pyr_.clear(), klt_own_pyr_.clear(), klt_cur_own_pyr_.clear(), klt_img_.release();
    klt_kf_own_pyr_.clear(), klt_kf_pyr_.clear(), klt_kf_pts_.clear(), klt_kf_mps_.clear(), klt_kf_X_.clear(), klt_kf_bo_.clear();
    lidar_icp_.reset(), lidar_init_icp_.reset(), lidar_init_has_T_ = false, lidar_init_path_.clear(), lidar_prior_ok_ = false, last_lidar_ok_ = false;
    lidar_path_.clear(), last_lidar_pts_kf_.clear(), lidar_realigned_ = false, last_lidar_loop_t_ = -1e9;
}

void System::finish()
{
    stop_bg();
    stop_gba();
    if (!p_.map_save.empty()) {
        const Map *m = &map_;
        MapMeta meta;
        meta.vi_done = vi_done_;
        const auto kfs = map_.keyframes();
        for (auto it = kfs.rbegin(); it != kfs.rend(); ++it) {
            if (!(*it)->has_imu) continue;
            meta.has_bias = true;
            meta.ba = (*it)->ba;
            meta.bg = (*it)->bg;
            break;
        }
        if ((int)map_.n_keyframes() < p_.reloc_prev_min_kfs && (int)prev_map_.n_keyframes() >= p_.reloc_prev_min_kfs &&
            (!p_.vi_init || prev_vi_done_)) {
            m = &prev_map_;
            meta.vi_done = prev_vi_done_;
            meta.has_bias = prev_has_bias_;
            meta.ba = prev_ba_;
            meta.bg = prev_bg_;
        }
        std::string merr;
        if (m->save(p_.map_save, meta, &merr))
            out_->event("map saved to %s (%zu kfs, %zu pts, vi=%d)\n", p_.map_save.c_str(), m->n_keyframes(),
                        m->points().size(), (int)meta.vi_done);
        else
            out_->event("map save failed (%s): %s\n", p_.map_save.c_str(), merr.c_str());
    }
    for (auto &sm : submaps_) discard_submap(sm.get());
    submaps_.clear();
    discard_prev_map();
    dump_keyframes();
    dump_points();
    dump_map();
    if (p_.reloc_prev > 0 || p_.submap_max_count > 0) out_->event("reloc prev: %d restored (%d tries)\n", n_prev_reloc_, n_prev_reloc_tries_);
    if (p_.submap_max_count > 0) out_->event("submap: %d merged\n", n_submap_merges_);
    if (p_.track_coast_output) out_->event("coast output: %d frames\n", n_coast_out_);
    if (n_health_resets_ > 0) out_->event("health gate resets: %d\n", n_health_resets_);
    if (p_.reloc_lost) out_->event("reloc lost: %d recovered\n", n_lost_reloc_);
    if (p_.loop_enable) {
        if (p_.loop_scale_gate > 0.0)
            out_->event("loop: %d accepted (%d pnp_ok / %d tries, reject rival=%d yaw=%d spread=%d scale=%d)\n",
                        n_loop_accepted_, n_loop_pnp_ok_, n_loop_tries_, n_loop_reject_rival_,
                        n_loop_reject_yaw_, n_loop_reject_spread_, n_loop_reject_scale_);
        else
            out_->event("loop: %d accepted (%d pnp_ok / %d tries, reject rival=%d yaw=%d spread=%d)\n",
                        n_loop_accepted_, n_loop_pnp_ok_, n_loop_tries_, n_loop_reject_rival_,
                        n_loop_reject_yaw_, n_loop_reject_spread_);
        out_->event("loop diag: mih_hit=%d match_ok=%d pnp_rej(inl=%d tilt=%d ref=%d) rej_dp=%d consist(start=%d brk_pos=%d brk_yaw=%d) pend_cull=%d dc_cfm=%d\n",
                    n_loop_mih_hit_, n_loop_match_ok_, n_loop_pnp_rej_inl_, n_loop_pnp_rej_tilt_,
                    n_loop_pnp_rej_ref_, n_loop_rej_dp_, n_loop_consist_start_,
                    n_loop_consist_break_pos_, n_loop_consist_break_yaw_, n_loop_pending_culled_,
                    n_dc_loop_confirm_);
    }
    if (p_.loop_gba > 0)
        out_->event("loop gba: %d launched, %d committed, %d rejected, %d discarded (total %.1f ms, sim %.0f ms, thread %d)\n",
                    n_gba_launched_, n_gba_committed_, n_gba_rejected_, n_gba_discarded_,
                    gba_total_ms_, p_.loop_gba_sim_ms, gba_use_thread() ? 1 : 0);
    if (p_.track_vi_coast_s > 0) out_->event("vi coast recovered %d lost frames\n", n_coast_rec_);
    if (p_.klt_lost_keep > 0) out_->event("klt lost keep: %ld recovered / %ld tries\n", n_klt_lost_rec_, n_klt_lost_try_);
    if (p_.kf_decouple) out_->event("kf decouple: %d re-find frames without keyframe\n", n_dc_skip_);
    if (p_.kf_decouple && p_.kf_dc_blur_ratio > 0.0) out_->event("kf decouple blur defer: %d frames\n", n_dc_blur_defer_);
    if (p_.sys_async)
        out_->event("async: %d launched, %d handed over, %d waits (%.1f ms), %d deferred frames, %d seed_cull, %d mp_rep (sim %.1f ms)\n",
                    n_bg_launch_, n_bg_handover_, n_bg_wait_, bg_wait_ms_, n_bg_defer_, n_bg_seed_cull_, n_bg_mp_rep_,
                    p_.sys_async_sim_ms);
    if (p_.track_vi_prior_weak > 0) out_->event("vi prior used on %d weak pose solves\n", n_prior_used_);
    if (p_.wheel_enable && has_wheel_)
        out_->event("wheel: %d used, %d slip-rejected, final scale %.4f\n", n_wheel_used_, n_wheel_slip_, wheel_scale_);
    if (n_cell_culled_ > 0) out_->event("area kf budget: %d culled (cell %.2fm x %.0fdeg, max %d)\n", n_cell_culled_, p_.kf_cell_m, p_.kf_cell_yaw_deg, p_.kf_cell_max);
    if (!cell_kept_dt_ids_.empty() || n_red_kept_dt_ > 0)
        out_->event("kf cull keep_dt: %zu distinct KFs kept from area culls, %d redundancy culls skipped (gap > %.2fs)\n",
                    cell_kept_dt_ids_.size(), n_red_kept_dt_, p_.kf_cell_keep_dt);
    if (n_red_kept_active_ > 0)
        out_->event("kf cull active_keep_dt: %d redundancy culls skipped (dt > %.2fs)\n",
                    n_red_kept_active_, p_.kf_active_keep_dt);
    if (vi_done_) {
        std::vector<KeyFrame *> live;
        for (KeyFrame *k : map_.keyframes())
            if (!k->bad) live.push_back(k);
        std::sort(live.begin(), live.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->t < b->t; });
        int n_gap = 0;
        double max_gap = 0.0;
        for (size_t i = 1; i < live.size(); i++) {
            if (live[i]->imu_break) continue;
            const double g = live[i]->t - live[i - 1]->t;
            if (g > p_.vi_ba_max_dt) n_gap++;
            max_gap = std::max(max_gap, g);
        }
        out_->event("kf gaps: %d live gaps > %.2fs (max %.2fs) over %zu KFs; culls opening a gap: %d redundancy (recent<=%d:%d old:%d age<5s:%d >=5s:%d), %d area; local BA IMU factors dropped by gap: %ld (chain:%ld recent<=5s:%ld old>5s:%ld) | old_fac:%ld bnd:%ld (old>5s:%ld)\n",
                    n_gap, p_.vi_ba_max_dt, max_gap, live.size(), n_cull_gap_red_, p_.ba.max_free,
                    n_cull_gap_red_recent_, n_cull_gap_red_old_, n_cull_gap_red_age5_, n_cull_gap_red_agege5_,
                    n_cull_gap_cell_, n_ba_imu_gap_, n_ba_imu_gap_chain_, n_ba_imu_gap_recent_, n_ba_imu_gap_old_,
                    n_ba_imu_old_fac_, n_ba_imu_bnd_, n_ba_imu_bnd_old_);
    }
    if (p_.vi_reset_carry) out_->event("vi reset carry: %ld vi inits carried\n", n_carry_used_);
    if (p_.vi_ba_cull_bridge_s > 0)
        out_->event("vi BA cull bridges: %ld factors, %ld skipped for raw IMU coverage\n",
                    n_ba_imu_cull_bridge_, n_ba_imu_cull_uncovered_);
    if (p_.tri_bearing_only) out_->event("bearing-only: %d created, %d promoted\n", n_bo_created_, n_bo_promoted_);
    if (p_.map_two_tier)
        out_->event("two-tier: %d created, %d promoted (%.1f%%), %d dropped, total_alloc_mps %zu\n",
                    n_tier_created_, n_tier_promoted_,
                    n_tier_created_ > 0 ? 100.0 * n_tier_promoted_ / n_tier_created_ : 0.0,
                    n_tier_dropped_, map_.total_allocated_points());
    if (p_.track_svo_align > 0)
        out_->event("svo align: %d tries, %d feat_rec, %d bridged\n", n_svo_tries_, n_svo_feat_rec_, n_svo_bridged_);
    if (p_.klt_revive > 0)
        out_->event("klt revive: %ld revived / %ld tries (%.1f%%)\n", n_klt_revived_, n_klt_revive_tries_,
                    n_klt_revive_tries_ > 0 ? 100.0 * n_klt_revived_ / n_klt_revive_tries_ : 0.0);
    if (p_.stereo_klt_gate > 0 && stereo_on_)
        out_->event("stereo klt gate: %ld checked, %ld dropped, %ld ransac_recoveries\n",
                    n_st_gate_checked_, n_st_gate_dropped_, n_st_gate_ransac_);
    if (p_.stereo_lost_bridge_s > 0.0 && stereo_on_)
        out_->event("stereo lost bridge: %d bridged\n", n_st_bridge_);
    if (p_.depth.lost_bridge_s > 0.0 && depth_on_)
        out_->event("depth lost bridge: %d bridged\n", n_st_bridge_);
    if (p_.depth.klt_gate && depth_on_)
        out_->event("depth KLT gate: %ld checked, %ld dropped\n", n_depth_gate_checked_, n_depth_gate_dropped_);
    if (p_.track_wheel_bridge_s > 0.0)
        out_->event("wheel bridge: %d bootstrapped, %d reattached\n", n_wheel_bridge_, n_wheel_bridge_reattach_);
    if (p_.track_eskf > 0)
        out_->event("eskf: %d prop, wheel %d ok / %d rej, vis %d ok / %d rej, zupt %d ok\n",
                    eskf_.n_prop, eskf_.n_wheel_ok, eskf_.n_wheel_rej, eskf_.n_vis_ok, eskf_.n_vis_rej, eskf_.n_zupt_ok);
    if (p_.lidar2d_enable && has_lidar2d_)
        out_->event("lidar2d: %ld scans, %ld icp_ok, %ld prior_used, %ld lost_rec, %ld pg_loops, %ld gated_zupt, %ld gated_tilt\n",
                    n_lidar_scans_, n_lidar_icp_ok_, n_lidar_prior_used_, n_lidar_lost_rec_, n_lidar_loops_,
                    n_lidar_gated_zupt_, n_lidar_gated_tilt_);
    out_->event("finish: %zu keyframes, %zu points\n", map_.n_keyframes(), map_.points().size());
}

}  // namespace ls
