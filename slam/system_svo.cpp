#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <stdexcept>

#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ls {

void System::update_svo_sharp_anchor()
{
    if (!p_.track_svo_sharp_anchor || p_.track_svo_align <= 0 || p_.klt_kernel != "own") return;
    if (bg_pending_ || klt_own_pyr_.empty() || !have_last_) return;
    if (n_inliers_ < 60 || last_flow_p90_ >= 10.0) return;
    // Fast 4x4-subsampled Laplacian variance on level 0 to screen motion-blurred frames
    const kern::KltLevel lvl = klt_own_pyr_.level(0);
    if (lvl.w < 16 || lvl.h < 16) return;
    double sum = 0.0, sum2 = 0.0;
    int cnt = 0;
    for (int y = 2; y < lvl.h - 2; y += 4) {
        const uint8_t *rm = lvl.data + (size_t)(y - 1) * lvl.stride;
        const uint8_t *rc = lvl.data + (size_t)y * lvl.stride;
        const uint8_t *rp = lvl.data + (size_t)(y + 1) * lvl.stride;
        for (int x = 2; x < lvl.w - 2; x += 4) {
            const double lap = 4.0 * (double)rc[x] - (double)rc[x - 1] - (double)rc[x + 1] - (double)rm[x] - (double)rp[x];
            sum += lap;
            sum2 += lap * lap;
            cnt++;
        }
    }
    if (cnt < 100) return;
    const double mean = sum / cnt;
    const double var = sum2 / cnt - mean * mean;
    if (var < 60.0) return;

    svo_sharp_kps_.clear();
    svo_sharp_mps_.clear();
    svo_sharp_kps_.reserve(200);
    svo_sharp_mps_.reserve(200);
    for (size_t i = 0; i < klt_mps_.size() && svo_sharp_mps_.size() < 200; i++) {
        MapPoint *mp = klt_mps_[i];
        if (!mp || mp->bad || mp->bearing_only) continue;
        svo_sharp_kps_.push_back(klt_pts_[i]);
        svo_sharp_mps_.push_back(mp);
    }
    if ((int)svo_sharp_mps_.size() < 25) return;
    svo_sharp_pyr_ = klt_own_pyr_;
    svo_sharp_T_ = last_.T_cw;
    svo_sharp_t_ = last_.t;
    svo_sharp_valid_ = true;
}

bool System::try_svo_align(bool *bridged)
{
    *bridged = false;
    if (p_.klt_kernel != "own" || klt_own_pyr_.empty() || klt_cur_own_pyr_.empty() || !have_last_) return false;

    const bool use_anchor = (svo_bridge_streak_ > 0 && svo_anchor_valid_ && !svo_anchor_pyr_.empty() && svo_anchor_pts_.size() >= 15);
    const bool use_sharp = (!use_anchor && p_.track_svo_sharp_anchor && svo_sharp_valid_ && !svo_sharp_pyr_.empty() &&
                            cur_.t > svo_sharp_t_ && cur_.t - svo_sharp_t_ <= 1.2 && svo_sharp_mps_.size() >= 15);
    std::vector<kern::SvoPoint> local_spts;
    std::vector<MapPoint *> local_smps;
    const kern::KltPyr *ref_pyr = &klt_own_pyr_;
    SE3 T_ref = last_.T_cw;
    double ref_t = last_.t;
    const std::vector<kern::SvoPoint> *spts_ptr = &local_spts;
    const std::vector<MapPoint *> *smps_ptr = &local_smps;

    if (use_anchor) {
        ref_pyr = &svo_anchor_pyr_;
        T_ref = svo_anchor_T_;
        ref_t = svo_anchor_t_;
        spts_ptr = &svo_anchor_pts_;
        smps_ptr = &svo_anchor_mps_;
    } else {
        const std::vector<cv::Point2f> &src_kps = use_sharp ? svo_sharp_kps_ : klt_pts_;
        const std::vector<MapPoint *> &src_mps = use_sharp ? svo_sharp_mps_ : klt_mps_;
        if (use_sharp) {
            ref_pyr = &svo_sharp_pyr_;
            T_ref = svo_sharp_T_;
            ref_t = svo_sharp_t_;
        }
        local_spts.reserve(200);
        local_smps.reserve(200);
        const double eps = 1e-4;
        for (size_t i = 0; i < src_mps.size() && local_spts.size() < 200; i++) {
            MapPoint *mp = src_mps[i];
            if (!mp || mp->bad || mp->bearing_only) continue;
            const Vec3 Xr = T_ref * mp->X;
            if (Xr.z() <= 0.05) continue;
            const double xn = Xr.x() / Xr.z(), yn = Xr.y() / Xr.z();
            const Vec2 ux_p = cam_.project_distorted(Vec3(xn + eps, yn, 1.0));
            const Vec2 ux_m = cam_.project_distorted(Vec3(xn - eps, yn, 1.0));
            const Vec2 uy_p = cam_.project_distorted(Vec3(xn, yn + eps, 1.0));
            const Vec2 uy_m = cam_.project_distorted(Vec3(xn, yn - eps, 1.0));
            if (!ux_p.allFinite() || !ux_m.allFinite() || !uy_p.allFinite() || !uy_m.allFinite()) continue;
            kern::SvoPoint sp;
            sp.Xr[0] = (float)Xr.x();
            sp.Xr[1] = (float)Xr.y();
            sp.Xr[2] = (float)Xr.z();
            sp.ur = src_kps[i].x;
            sp.vr = src_kps[i].y;
            const double inv2e = 0.5 / eps;
            sp.Jd[0] = (float)((ux_p.x() - ux_m.x()) * inv2e);
            sp.Jd[1] = (float)((uy_p.x() - uy_m.x()) * inv2e);
            sp.Jd[2] = (float)((ux_p.y() - ux_m.y()) * inv2e);
            sp.Jd[3] = (float)((uy_p.y() - uy_m.y()) * inv2e);
            local_spts.push_back(sp);
            local_smps.push_back(mp);
        }
        if ((int)local_spts.size() < 15) return false;
    }
    n_svo_tries_++;

    SE3 Tp = pred_ok_ ? pred_prior_.T_cw : predict();
    bool wheel_prior = false;
    if (p_.track_svo_sharp_anchor && p_.wheel_enable && has_wheel_ && vi_done_fg() && cur_.t > ref_t) {
        Mat3 dRw;
        Vec3 dpw;
        double dist = 0.0, mdw = 0.0, sdw = 0.0;
        if (wheel_gyro_delta(imu_buf_, odom_buf_, ref_t, cur_.t, gyro_bias_, T_bi_, wheel_scale_, &dRw, &dpw, &dist, &mdw, &sdw) &&
            !(p_.wheel_slip_w > 0.0 && (mdw > p_.wheel_slip_w || sdw > 0.5 * std::max(0.2, p_.wheel_slip_w)))) {
            const SE3 T_wb_ref = T_ref.inv() * cam_.T_bc.inv();
            const SE3 T_wb_w(T_wb_ref.R * dRw, T_wb_ref.t + T_wb_ref.R * dpw);
            Tp = (T_wb_w * cam_.T_bc).inv();
            wheel_prior = true;
        }
    }
    const SE3 T_cr0 = Tp * T_ref.inv();
    double R_cr[9], t_cr[3];
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) R_cr[3 * r + c] = T_cr0.R(r, c);
        t_cr[r] = T_cr0.t[r];
    }
    auto proj_cb = [](const void *ctx, const float Xc[3], float *u, float *v) {
        const PinholeCamera *cam = static_cast<const PinholeCamera *>(ctx);
        const Vec2 uv = cam->project_distorted(Vec3((double)Xc[0], (double)Xc[1], (double)Xc[2]));
        *u = (float)uv.x();
        *v = (float)uv.y();
    };
    kern::SvoAlignOptions opt;
    opt.max_level = std::min(3, p_.klt_levels);
    opt.min_level = p_.track_svo_min_level;
    opt.max_iters = 10;
    if (wheel_prior || pred_ok_ || have_vel_) {
        opt.use_prior = true;
        for (int k = 0; k < 9; k++) opt.R_prior[k] = R_cr[k];
        for (int k = 0; k < 3; k++) opt.t_prior[k] = t_cr[k];
        opt.prior_wt = wheel_prior ? 25.0f : (pred_ok_ ? 20.0f : 10.0f);
        opt.prior_wr = wheel_prior ? 30.0f : (pred_ok_ ? 20.0f : 10.0f);
    }
    const kern::SvoAlignResult res = kern::svo_align_pose(*ref_pyr, klt_cur_own_pyr_, spts_ptr->data(), (int)spts_ptr->size(),
                                                          proj_cb, &cam_, R_cr, t_cr, opt);
    if (!res.ok) return false;

    Mat3 R;
    Vec3 t;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) R(r, c) = R_cr[3 * r + c];
        t[r] = t_cr[r];
    }
    if (!R.allFinite() || !t.allFinite()) return false;
    SE3 T_cr(R, t);
    T_cr.orthonormalize();
    const SE3 T_svo = T_cr * T_ref;

    // Sanity guard against divergence from predicted pose
    const SE3 dT = T_svo * Tp.inv();
    const double rot_deg = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (dT.R.trace() - 1.0)))) * 180.0 / M_PI;
    const double dpos = (T_svo.center() - Tp.center()).norm();
    const double max_dp = ref_kf_ ? std::max(0.5, 0.5 * ref_kf_->median_depth()) : 0.5;
    if (rot_deg > 20.0 || dpos > max_dp) return false;

    // 1. Feature-verified recovery around SVO-aligned pose (BRIEF returns!)
    std::vector<MapPoint *> pts;
    if (last_kf_ && !last_kf_->bad) {
        std::vector<KeyFrame *> kfs = last_kf_->best_covis(10);
        kfs.push_back(last_kf_);
        for (KeyFrame *k : kfs)
            if (!k->bad)
                for (MapPoint *mp : k->mps)
                    if (mp && !mp->bad) pts.push_back(mp);
    }
    if (!pts.empty() && track_projection(T_svo, pts, {4.0, 8.0})) {
        const bool lm_ok = track_local_map();
        const bool cond_ok = !lm_ok && p_.track_coast_min_inl > 0 && n_inliers_ >= p_.track_coast_min_inl &&
                             coast_wheel_gate_ok(cur_.T_cw, ref_t, T_ref.inv() * cam_.T_bc.inv(), gyro_bias_);
        if (lm_ok || cond_ok) {
            n_svo_feat_rec_++;
            svo_bridge_streak_ = 0;
            svo_anchor_valid_ = false;
            out_->value("track_path", 10);
            return true;
        }
    }

    // 2. Direct blur-bridging (mode >= 2): freeze sharp anchor and hold up to svo_max_streak frames until BRIEF returns
    if (p_.track_svo_align >= 2 && svo_bridge_streak_ < p_.track_svo_max_streak && res.valid_pts >= 25 && res.rmse1 < 0.12f) {
        if (!use_anchor) {
            svo_anchor_pyr_ = *ref_pyr;
            svo_anchor_T_ = T_ref;
            svo_anchor_t_ = ref_t;
            svo_anchor_pts_ = local_spts;
            svo_anchor_mps_ = local_smps;
            svo_anchor_valid_ = true;
        }
        auto f = std::make_shared<Features>();
        f->single_level = true;
        std::vector<MapPoint *> kept_mps;
        for (MapPoint *mp : *smps_ptr) {
            if (!mp || mp->bad) continue;
            const Vec3 Xc = T_svo * mp->X;
            if (Xc.z() <= 0.05) continue;
            const Vec2 ud = cam_.project_distorted(Xc);
            const Vec2 uu = cam_.project(Xc);
            if (ud.x() < 2.0 || ud.x() >= cam_.width - 2.0 || ud.y() < 2.0 || ud.y() >= cam_.height - 2.0) continue;
            cv::KeyPoint kp;
            kp.pt = cv::Point2f((float)ud.x(), (float)ud.y());
            kp.octave = 0;
            f->kps.push_back(kp);
            f->kpu.push_back(uu);
            kept_mps.push_back(mp);
        }
        if ((int)kept_mps.size() >= 15) {
            f->grid.assign(Features::GW * Features::GH, {});
            cur_.f = f;
            cur_.mps = std::move(kept_mps);
            cur_.outlier.assign(cur_.mps.size(), false);
            cur_.T_cw = T_svo;
            n_inliers_ = res.valid_pts;
            svo_bridge_streak_++;
            n_svo_bridged_++;
            *bridged = true;
            out_->value("track_path", 11);
            return true;
        }
    }
    return false;
}

}  // namespace ls
