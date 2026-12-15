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

bool System::try_svo_align(bool *bridged)
{
    *bridged = false;
    if (p_.klt_kernel != "own" || klt_own_pyr_.empty() || klt_cur_own_pyr_.empty() || !have_last_) return false;

    const bool use_anchor = (svo_bridge_streak_ > 0 && svo_anchor_valid_ && !svo_anchor_pyr_.empty() && svo_anchor_pts_.size() >= 15);
    std::vector<kern::SvoPoint> local_spts;
    std::vector<MapPoint *> local_smps;
    const kern::KltPyr *ref_pyr = &klt_own_pyr_;
    SE3 T_ref = last_.T_cw;
    const std::vector<kern::SvoPoint> *spts_ptr = &local_spts;
    const std::vector<MapPoint *> *smps_ptr = &local_smps;

    if (use_anchor) {
        ref_pyr = &svo_anchor_pyr_;
        T_ref = svo_anchor_T_;
        spts_ptr = &svo_anchor_pts_;
        smps_ptr = &svo_anchor_mps_;
    } else {
        local_spts.reserve(200);
        local_smps.reserve(200);
        const double eps = 1e-4;
        for (size_t i = 0; i < klt_mps_.size() && local_spts.size() < 200; i++) {
            MapPoint *mp = klt_mps_[i];
            if (!mp || mp->bad || mp->bearing_only) continue;
            const Vec3 Xr = last_.T_cw * mp->X;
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
            sp.ur = klt_pts_[i].x;
            sp.vr = klt_pts_[i].y;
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

    const SE3 Tp = pred_ok_ ? pred_prior_.T_cw : predict();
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
    opt.min_level = 1;
    opt.max_iters = 10;
    if (pred_ok_ || have_vel_) {
        opt.use_prior = true;
        for (int k = 0; k < 9; k++) opt.R_prior[k] = R_cr[k];
        for (int k = 0; k < 3; k++) opt.t_prior[k] = t_cr[k];
        opt.prior_wt = pred_ok_ ? 20.0f : 10.0f;
        opt.prior_wr = pred_ok_ ? 20.0f : 10.0f;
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
    if (!pts.empty() && track_projection(T_svo, pts, {4.0, 8.0}) && track_local_map()) {
        n_svo_feat_rec_++;
        svo_bridge_streak_ = 0;
        svo_anchor_valid_ = false;
        out_->value("track_path", 10);
        return true;
    }

    // 2. Direct blur-bridging (mode >= 2): freeze sharp anchor and hold up to 8 frames until BRIEF returns
    if (p_.track_svo_align >= 2 && svo_bridge_streak_ < 8 && res.valid_pts >= 25 && res.rmse1 < 0.12f) {
        if (!use_anchor) {
            svo_anchor_pyr_ = klt_own_pyr_;
            svo_anchor_T_ = last_.T_cw;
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
