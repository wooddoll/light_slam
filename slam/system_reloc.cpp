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

bool System::raw_imu_up_c(Vec3 *up_c) const
{
    if (imu_buf_.empty()) return false;
    Vec3 am = Vec3::Zero();
    int n = 0;
    const double t_min = cur_.t - 0.15;
    for (auto it = imu_buf_.rbegin(); it != imu_buf_.rend(); ++it) {
        if (it->t > cur_.t + 0.02) continue;
        if (it->t < t_min && n >= 5) break;
        am += Vec3(it->acc[0], it->acc[1], it->acc[2]);
        n++;
        if (n >= 40) break;
    }
    if (n < 2) return false;
    am /= n;
    const double a = am.norm();
    if (!std::isfinite(a) || a < 6.0 || a > 14.0) return false;
    // Specific force in body frame points along world +z (up); T_bc maps cam -> body so R_cb = T_bc.R^T.
    *up_c = (cam_.T_bc.R.transpose() * (am / a)).normalized();
    return up_c->allFinite();
}

void System::discard_submap(Submap *sm)
{
    if (!sm) return;
    if (sm->map.n_keyframes() > 0) {
        dump_keyframes(sm->map);
        dump_points(sm->map, sm->map_no);
        dump_map(sm->map, sm->map_no);
    }
    sm->map.clear();
    sm->mih.clear();
}

void System::discard_prev_map()
{
    if (prev_map_.n_keyframes() > 0) {
        dump_keyframes(prev_map_);
        dump_points(prev_map_, prev_map_no_);
        dump_map(prev_map_, prev_map_no_);
    }
    prev_map_.clear();
    prev_mih_.clear();
    prev_vi_done_ = false;
    prev_depth_metric_map_ = false;
    prev_map_no_ = -1;
    prev_has_bias_ = false;
    prev_reloc_streak_ = 0;
}

std::shared_ptr<Features> System::extract_reloc_query(const cv::Mat &img) const
{
    const int levels = std::max(1, std::min(p_.reloc_query_levels, (int)pyr_.s.size()));
    std::shared_ptr<Features> nf;
    if (p_.gftt) {
        GfttParams gp = p_.gftt_p;
        gp.levels = levels;
        gp.level_step = 1;
        if (p_.front_grav_brief) gp.brief_angle = grav_brief_angle();
        std::vector<int> ti;
        nf = extract_gftt(img, cam_, gp, {}, &ti);
    } else {
        OrbParams op = p_.orb;
        op.levels = levels;
        nf = extract_orb(img, cam_, op);
    }
    return nf;
}

bool System::try_reloc_prev(bool from_uninit_map, const cv::Mat *img)
{
    if (prev_mih_.empty() || !cur_.f || cur_.f->desc.empty()) return false;
    if (prev_reloc_streak_ > 0 && cur_.t - prev_reloc_t_ > p_.reloc_prev_max_dt) prev_reloc_streak_ = 0;

    std::shared_ptr<Features> qf_mut =
        (!from_uninit_map && p_.reloc_query_levels > 0 && img && !img->empty()) ? extract_reloc_query(*img) : nullptr;
    std::shared_ptr<const Features> qf = qf_mut ? std::shared_ptr<const Features>(qf_mut) : cur_.f;
    if (!qf || qf->desc.empty()) return false;

    n_prev_reloc_tries_++;
    MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
    mp.stop_bucket = p_.reloc_mih_stop;
    mp.min_votes = p_.reloc_mih_votes;
    int best_votes = 0;
    const std::vector<KeyFrame *> cands = prev_mih_.query(*qf, mp, &best_votes);
    if (cands.empty()) {
        prev_reloc_streak_ = 0;
        return false;
    }

    for (KeyFrame *kb : cands) {
        std::vector<std::pair<int, MapPoint *>> matches;
        MihIndex::match_neighborhood(*qf, kb, mp, &matches);
        if ((int)matches.size() < p_.reloc_prev_min_inl) continue;

        SE3 T_pnp;
        std::vector<std::pair<int, MapPoint *>> pnp_inl;
        const uint64_t seed = (uint64_t)cur_.id * 2654435761ULL + (uint64_t)kb->id * 17ULL + 7ULL;
        bool pnp_ok = false;
        Vec3 up_c;
        if (p_.reloc_pnp4 && prev_vi_done_ && raw_imu_up_c(&up_c)) {
            Pnp4Options po;
            po.reproj_px = mp.pnp_reproj_px;
            po.min_inliers = p_.reloc_prev_min_inl;
            po.rival_ratio = p_.loop_rival_ratio;
            po.max_tilt_deg = p_.reloc_pnp4_tilt_deg;
            po.tilt_sigma_deg = std::max(1.5, p_.reloc_pnp4_tilt_deg * 0.5);
            const Pnp4Result pr = solve_pnp_4dof(*qf, matches, cam_, pyr_, up_c, po, seed);
            if (pr.ok) {
                T_pnp = pr.T_cw;
                pnp_inl = pr.inliers;
                pnp_ok = true;
            }
        } else {
            pnp_ok = MihIndex::solve_pnp(*qf, matches, cam_, mp, p_.reloc_prev_min_inl, seed, &T_pnp, &pnp_inl);
        }
        if (!pnp_ok) continue;

        Frame tmp;
        tmp.id = cur_.id;
        tmp.t = cur_.t;
        tmp.f = qf;
        tmp.T_cw = T_pnp;
        tmp.reset_matches();
        for (const auto &m : pnp_inl) tmp.mps[m.first] = m.second;
        const int inl = optimize_pose(tmp, cam_, pyr_);
        if (inl < p_.reloc_prev_min_inl) continue;

        // Consecutive consistency check (reports/M4.md 3)
        const SE3 old_T_cw = prev_reloc_T_cw_;
        const double old_t = prev_reloc_t_;
        if (p_.reloc_prev_consist <= 1) {
            prev_reloc_streak_ = 1;
        } else if (prev_reloc_streak_ > 0) {
            const double dt = std::max(0.0, cur_.t - old_t);
            const double dp = (tmp.T_cw.center() - old_T_cw.center()).norm();
            const double pos_lim = std::max(p_.reloc_prev_pos, 3.0 * dt);
            Mat3 dRb;
            const bool have_g = gyro_delta(old_t, cur_.t, &dRb);
            const Mat3 R_ref = have_g ? gyro_cam_delta(dRb) * old_T_cw.R : old_T_cw.R;
            const Mat3 E = R_ref.transpose() * tmp.T_cw.R;
            const double rot_deg = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (E.trace() - 1.0)))) * 180.0 / M_PI;
            const double rot_lim = have_g ? p_.reloc_prev_deg : std::max(p_.reloc_prev_deg, 90.0 * dt);
            if (dp <= pos_lim && rot_deg <= rot_lim)
                prev_reloc_streak_++;
            else
                prev_reloc_streak_ = 1;
        } else {
            prev_reloc_streak_ = 1;
        }
        prev_reloc_T_cw_ = tmp.T_cw;
        prev_reloc_t_ = cur_.t;

        if (prev_reloc_streak_ < p_.reloc_prev_consist) return false;

        // Accepted! Restore prev_map_ into map_.
        if (qf_mut) {
            if (stereo_on_ && img && !img->empty()) stereo_depth(qf_mut.get(), *img);
            cur_.f = qf;
        }
        inject_reloc_depth(qf_mut, prev_vi_done_ || prev_depth_metric_map_);
        map_.clear();
        std::swap(map_, prev_map_);
        prev_mih_.clear();
        vi_done_ = prev_vi_done_;
        depth_metric_map_ = prev_depth_metric_map_;
        prev_vi_done_ = prev_depth_metric_map_ = false;
        vi_prov_ = false;
        map_no_ = prev_map_no_;
        prev_map_no_ = -1;
        cur_.T_cw = tmp.T_cw;
        cur_.mps = tmp.mps;
        cur_.outlier = tmp.outlier;
        for (size_t i = 0; i < cur_.mps.size(); i++)
            if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;

        have_last_ = false;
        have_vel_ = false;
        have_init_ref_ = false;
        init_buf_.clear();
        init_disp_.clear();
        recent_kff_.clear();
    std::memset(dyn_grid_, 0, sizeof dyn_grid_);
        recent_mps_.clear();
    cands_.clear();
    svo_anchor_valid_ = false;
    svo_sharp_valid_ = false;
    svo_bridge_streak_ = 0;
        local_kfs_.clear();
        local_mps_.clear();
        ref_kf_ = kb;
        last_kf_ = kb;
        lost_count_ = 0;
        n_suspect_ = 0;
        fr_ok_ = pred_ok_ = false;
        eskf_.reset();
        vi_prev_check_ = 0;
        vi_last_check_ = 0;
        vi_last_wcheck_ = 0;
        vi_scale_ok_ = false;
        vi_last_ok_t_ = -1.0;
        if (vi_done_) {
            for (KeyFrame *mk : map_.keyframes())
                if (mk->t > vi_last_ok_t_) vi_last_ok_t_ = mk->t;
        }
        vi_check_after_t_ = cur_.t;
        vi_next_check_ = cur_.t + std::max(p_.vi_check_s, p_.vi_init_s);
        zupt_since_ = -1;
        zupt_still_ = false;

        // Enrich matches from the restored map's local neighborhood around the relocalized pose.
        track_local_map();

        // Estimate initial body velocity from the two consecutive relocalized poses for VI BA continuity.
        reloc_init_vi_ = vi_done_ && prev_has_bias_;
        reloc_init_v_.setZero();
        if (reloc_init_vi_ && p_.reloc_prev_consist >= 2 && cur_.t - old_t > 1e-3 && cur_.t - old_t < 0.5) {
            const Vec3 p1 = (old_T_cw.inv() * cam_.T_bc.inv()).t;
            const Vec3 p2 = (cur_.T_cw.inv() * cam_.T_bc.inv()).t;
            const Vec3 v = (p2 - p1) / (cur_.t - old_t);
            if (v.allFinite() && v.norm() <= 5.0) reloc_init_v_ = v;
        }
        state_ = State::Ok;
        prev_reloc_streak_ = 0;
        n_prev_reloc_++;
        out_->value("track_path", 10);
        if (from_uninit_map)
            out_->event("frame change at %.6f: reloc prev map (kf %ld, %d inliers, %zu kfs)\n", cur_.t, kb->id, n_inliers_, map_.n_keyframes());
        else
            out_->event("reloc prev at %.6f: restored map (kf %ld, %d inliers, %zu kfs)\n", cur_.t, kb->id, n_inliers_, map_.n_keyframes());
        return true;
    }

    prev_reloc_streak_ = 0;
    return false;
}

bool System::try_reloc_lost(const cv::Mat *img)
{
    if (!cur_.f || cur_.f->desc.empty()) return false;
    if (lost_mih_.empty()) {
        lost_mih_.set_chunk_bits(p_.loop_mih_bits);
        lost_mih_.build(map_);
    }
    if (lost_mih_.empty()) return false;
    if (lost_reloc_streak_ > 0 && cur_.t - lost_reloc_t_ > p_.reloc_prev_max_dt) lost_reloc_streak_ = 0;

    std::shared_ptr<Features> qf_mut =
        (p_.reloc_query_levels > 0 && img && !img->empty()) ? extract_reloc_query(*img) : nullptr;
    std::shared_ptr<const Features> qf = qf_mut ? std::shared_ptr<const Features>(qf_mut) : cur_.f;
    if (!qf || qf->desc.empty()) return false;

    MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
    mp.stop_bucket = p_.reloc_mih_stop;
    mp.min_votes = p_.reloc_mih_votes;
    int best_votes = 0;
    const std::vector<KeyFrame *> cands = lost_mih_.query(*qf, mp, &best_votes);
    if (cands.empty()) {
        lost_reloc_streak_ = 0;
        return false;
    }

    for (KeyFrame *kb : cands) {
        std::vector<std::pair<int, MapPoint *>> matches;
        MihIndex::match_neighborhood(*qf, kb, mp, &matches);
        if ((int)matches.size() < p_.reloc_prev_min_inl) continue;

        SE3 T_pnp;
        std::vector<std::pair<int, MapPoint *>> pnp_inl;
        const uint64_t seed = (uint64_t)cur_.id * 2654435761ULL + (uint64_t)kb->id * 17ULL + 13ULL;
        bool pnp_ok = false;
        Vec3 up_c;
        if (p_.reloc_pnp4 && vi_done_ && raw_imu_up_c(&up_c)) {
            Pnp4Options po;
            po.reproj_px = mp.pnp_reproj_px;
            po.min_inliers = p_.reloc_prev_min_inl;
            po.rival_ratio = p_.loop_rival_ratio;
            po.max_tilt_deg = p_.reloc_pnp4_tilt_deg;
            po.tilt_sigma_deg = std::max(1.5, p_.reloc_pnp4_tilt_deg * 0.5);
            const Pnp4Result pr = solve_pnp_4dof(*qf, matches, cam_, pyr_, up_c, po, seed);
            if (pr.ok) {
                T_pnp = pr.T_cw;
                pnp_inl = pr.inliers;
                pnp_ok = true;
            }
        } else {
            pnp_ok = MihIndex::solve_pnp(*qf, matches, cam_, mp, p_.reloc_prev_min_inl, seed, &T_pnp, &pnp_inl);
        }
        if (!pnp_ok) continue;

        Frame tmp;
        tmp.id = cur_.id;
        tmp.t = cur_.t;
        tmp.f = qf;
        tmp.T_cw = T_pnp;
        tmp.reset_matches();
        for (const auto &m : pnp_inl) tmp.mps[m.first] = m.second;
        const int inl = optimize_pose(tmp, cam_, pyr_);
        if (inl < p_.reloc_prev_min_inl) continue;

        const SE3 old_T_cw = lost_reloc_T_cw_;
        const double old_t = lost_reloc_t_;
        if (p_.reloc_prev_consist <= 1) {
            lost_reloc_streak_ = 1;
        } else if (lost_reloc_streak_ > 0) {
            const double dt = std::max(0.0, cur_.t - old_t);
            const double dp = (tmp.T_cw.center() - old_T_cw.center()).norm();
            const double pos_lim = std::max(p_.reloc_prev_pos, 3.0 * dt);
            Mat3 dRb;
            const bool have_g = gyro_delta(old_t, cur_.t, &dRb);
            const Mat3 R_ref = have_g ? gyro_cam_delta(dRb) * old_T_cw.R : old_T_cw.R;
            const Mat3 E = R_ref.transpose() * tmp.T_cw.R;
            const double rot_deg = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (E.trace() - 1.0)))) * 180.0 / M_PI;
            const double rot_lim = have_g ? p_.reloc_prev_deg : std::max(p_.reloc_prev_deg, 90.0 * dt);
            if (dp <= pos_lim && rot_deg <= rot_lim)
                lost_reloc_streak_++;
            else
                lost_reloc_streak_ = 1;
        } else {
            lost_reloc_streak_ = 1;
        }
        lost_reloc_T_cw_ = tmp.T_cw;
        lost_reloc_t_ = cur_.t;

        if (lost_reloc_streak_ < p_.reloc_prev_consist) return false;

        std::shared_ptr<const Features> orig_f = cur_.f;
        if (qf_mut) cur_.f = qf;
        cur_.T_cw = tmp.T_cw;
        cur_.mps = tmp.mps;
        cur_.outlier = tmp.outlier;
        for (size_t i = 0; i < cur_.mps.size(); i++)
            if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;
        ref_kf_ = kb;
        if (!track_local_map()) {
            if (qf_mut) cur_.f = orig_f, cur_.reset_matches();
            continue;
        }
        if (qf_mut && stereo_on_ && img && !img->empty()) stereo_depth(qf_mut.get(), *img);
        inject_reloc_depth(qf_mut, depth_map_usable());

        lost_reloc_v_.setZero();
        if (p_.reloc_prev_consist >= 2 && cur_.t - old_t > 1e-3 && cur_.t - old_t < 0.5) {
            const Vec3 p1 = (old_T_cw.inv() * cam_.T_bc.inv()).t;
            const Vec3 p2 = (cur_.T_cw.inv() * cam_.T_bc.inv()).t;
            const Vec3 v = (p2 - p1) / (cur_.t - old_t);
            if (v.allFinite() && v.norm() <= 5.0) lost_reloc_v_ = v;
        }
        lost_reloc_hit_ = true;
        lost_reloc_streak_ = 0;
        n_lost_reloc_++;
        out_->value("track_path", 11);
        out_->event("reloc lost at %.6f: kf %ld (%d inliers, %zu kfs)\n", cur_.t, kb->id, n_inliers_, map_.n_keyframes());
        return true;
    }

    lost_reloc_streak_ = 0;
    return false;
}

bool System::try_reloc_submap(const cv::Mat *img, bool from_uninit_map)
{
    if (submaps_.empty() || !cur_.f || cur_.f->desc.empty()) return false;
    if (prev_reloc_streak_ > 0 && cur_.t - prev_reloc_t_ > p_.reloc_prev_max_dt) {
        prev_reloc_streak_ = 0;
        prev_reloc_submap_id_ = -1;
    }
    std::shared_ptr<Features> qf_mut =
        (!from_uninit_map && p_.reloc_query_levels > 0 && img && !img->empty()) ? extract_reloc_query(*img) : nullptr;
    std::shared_ptr<const Features> qf = qf_mut ? std::shared_ptr<const Features>(qf_mut) : cur_.f;
    if (!qf || qf->desc.empty()) return false;
    const bool wide_q = (qf_mut != nullptr);

    n_prev_reloc_tries_++;
    MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
    mp.stop_bucket = p_.reloc_mih_stop;
    mp.min_votes = p_.reloc_mih_votes;
    if (!wide_q && p_.loop_mih_query_kps > 0) mp.max_query_kps = p_.loop_mih_query_kps;
    Vec3 up_c;
    const bool have_up = p_.reloc_pnp4 && raw_imu_up_c(&up_c);

    for (int si = (int)submaps_.size() - 1; si >= 0; si--) {
        Submap *sm = submaps_[si].get();
        if (sm->mih.empty()) continue;
        int best_votes = 0;
        const std::vector<KeyFrame *> cands = sm->mih.query(*qf, mp, &best_votes);
        for (KeyFrame *kb : cands) {
            std::vector<std::pair<int, MapPoint *>> matches;
            MihIndex::match_neighborhood(*qf, kb, mp, &matches);
            if ((int)matches.size() < p_.reloc_prev_min_inl) continue;

            SE3 T_pnp;
            std::vector<std::pair<int, MapPoint *>> pnp_inl;
            const uint64_t seed = (uint64_t)cur_.id * 2654435761ULL + (uint64_t)kb->id * 17ULL + (uint64_t)sm->id * 31ULL + 7ULL;
            bool pnp_ok = false;
            if (have_up && sm->vi_done) {
                Pnp4Options po;
                po.reproj_px = mp.pnp_reproj_px;
                po.min_inliers = p_.reloc_prev_min_inl;
                po.rival_ratio = p_.loop_rival_ratio;
                po.max_tilt_deg = p_.reloc_pnp4_tilt_deg;
                po.tilt_sigma_deg = std::max(1.5, p_.reloc_pnp4_tilt_deg * 0.5);
                const Pnp4Result pr = solve_pnp_4dof(*qf, matches, cam_, pyr_, up_c, po, seed);
                if (pr.ok) {
                    T_pnp = pr.T_cw;
                    pnp_inl = pr.inliers;
                    pnp_ok = true;
                }
            } else {
                pnp_ok = MihIndex::solve_pnp(*qf, matches, cam_, mp, p_.reloc_prev_min_inl, seed, &T_pnp, &pnp_inl);
            }
            if (!pnp_ok) continue;

            Frame tmp;
            tmp.id = cur_.id;
            tmp.t = cur_.t;
            tmp.f = qf;
            tmp.T_cw = T_pnp;
            tmp.reset_matches();
            for (const auto &m : pnp_inl) tmp.mps[m.first] = m.second;
            const int inl = optimize_pose(tmp, cam_, pyr_);
            if (inl < p_.reloc_prev_min_inl) continue;

            const SE3 old_T_cw = prev_reloc_T_cw_;
            const double old_t = prev_reloc_t_;
            if (p_.reloc_prev_consist <= 1) {
                prev_reloc_streak_ = 1;
            } else if (prev_reloc_streak_ > 0 && prev_reloc_submap_id_ == sm->id) {
                const double dt = std::max(0.0, cur_.t - old_t);
                const double dp = (tmp.T_cw.center() - old_T_cw.center()).norm();
                const double pos_lim = std::max(p_.reloc_prev_pos, 3.0 * dt);
                Mat3 dRb;
                const bool have_g = gyro_delta(old_t, cur_.t, &dRb);
                const Mat3 R_ref = have_g ? gyro_cam_delta(dRb) * old_T_cw.R : old_T_cw.R;
                const Mat3 E = R_ref.transpose() * tmp.T_cw.R;
                const double rot_deg = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (E.trace() - 1.0)))) * 180.0 / M_PI;
                const double rot_lim = have_g ? p_.reloc_prev_deg : std::max(p_.reloc_prev_deg, 90.0 * dt);
                if (dp <= pos_lim && rot_deg <= rot_lim)
                    prev_reloc_streak_++;
                else
                    prev_reloc_streak_ = 1;
            } else {
                prev_reloc_streak_ = 1;
            }
            prev_reloc_submap_id_ = sm->id;
            prev_reloc_T_cw_ = tmp.T_cw;
            prev_reloc_t_ = cur_.t;

            if (prev_reloc_streak_ < p_.reloc_prev_consist) return false;

            // Accepted! Restore submap sm into active map_.
            if (wide_q) {
                if (stereo_on_ && img && !img->empty()) stereo_depth(qf_mut.get(), *img);
                cur_.f = qf;
            }
            inject_reloc_depth(qf_mut, sm->vi_done || sm->depth_metric);
            map_.clear();
            std::swap(map_, sm->map);
            active_submap_id_ = sm->id;
            vi_done_ = sm->vi_done;
            depth_metric_map_ = sm->depth_metric;
            vi_prov_ = false;
            map_no_ = sm->map_no;
            prev_ba_ = sm->ba;
            prev_bg_ = sm->bg;
            prev_has_bias_ = sm->has_bias;
            submaps_.erase(submaps_.begin() + si);

            cur_.T_cw = tmp.T_cw;
            cur_.mps = tmp.mps;
            cur_.outlier = tmp.outlier;
            for (size_t i = 0; i < cur_.mps.size(); i++)
                if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;

            have_last_ = false;
            have_vel_ = false;
            have_init_ref_ = false;
            init_buf_.clear();
        init_disp_.clear();
            recent_kff_.clear();
    std::memset(dyn_grid_, 0, sizeof dyn_grid_);
            recent_mps_.clear();
    cands_.clear();
    svo_anchor_valid_ = false;
    svo_sharp_valid_ = false;
    svo_bridge_streak_ = 0;
            local_kfs_.clear();
            local_mps_.clear();
            ref_kf_ = kb;
            last_kf_ = kb;
            lost_count_ = 0;
            n_suspect_ = 0;
            fr_ok_ = pred_ok_ = false;
            eskf_.reset();
            vi_prev_check_ = 0;
            vi_last_check_ = 0;
        vi_last_wcheck_ = 0;
            vi_scale_ok_ = false;
            vi_last_ok_t_ = -1.0;
            if (vi_done_) {
                for (KeyFrame *mk : map_.keyframes())
                    if (mk->t > vi_last_ok_t_) vi_last_ok_t_ = mk->t;
            }
            vi_check_after_t_ = cur_.t;
            vi_next_check_ = cur_.t + std::max(p_.vi_check_s, p_.vi_init_s);
            zupt_since_ = -1;
            zupt_still_ = false;

            track_local_map();
            reloc_init_vi_ = vi_done_ && prev_has_bias_;
            reloc_init_v_.setZero();
            if (reloc_init_vi_ && p_.reloc_prev_consist >= 2 && cur_.t - old_t > 1e-3 && cur_.t - old_t < 0.5) {
                const Vec3 p1 = (old_T_cw.inv() * cam_.T_bc.inv()).t;
                const Vec3 p2 = (cur_.T_cw.inv() * cam_.T_bc.inv()).t;
                const Vec3 v = (p2 - p1) / (cur_.t - old_t);
                if (v.allFinite() && v.norm() <= 5.0) reloc_init_v_ = v;
            }
            state_ = State::Ok;
            prev_reloc_streak_ = 0;
            prev_reloc_submap_id_ = -1;
            n_prev_reloc_++;
            out_->value("track_path", 10);
            if (from_uninit_map)
                out_->event("frame change at %.6f: reloc submap %d (kf %ld, %d inliers, %zu kfs)\n", cur_.t, active_submap_id_, kb->id,
                            n_inliers_, map_.n_keyframes());
            else
                out_->event("reloc submap at %.6f: restored submap %d (kf %ld, %d inliers, %zu kfs)\n", cur_.t, active_submap_id_, kb->id,
                            n_inliers_, map_.n_keyframes());
            return true;
        }
    }
    prev_reloc_streak_ = 0;
    prev_reloc_submap_id_ = -1;
    return false;
}

void System::try_merge_submaps(KeyFrame *kf)
{
    if (!kf || kf->bad || !kf->f || kf->f->desc.empty() || !vi_done_ || submaps_.empty()) return;
    if ((int)map_.n_keyframes() < 5) return;
    if ((kf->id % p_.loop_every) != 0) return;

    MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
    mp.stop_bucket = p_.loop_mih_stop;
    mp.min_votes = p_.loop_mih_votes;
    mp.vote_ham = p_.loop_mih_vote_ham;
    mp.max_query_kps = p_.loop_mih_query_kps;
    mp.top_k = p_.loop_top_k;
    const Vec3 up_c = (kf->T_cw.R * Vec3::UnitZ()).normalized();

    for (int si = (int)submaps_.size() - 1; si >= 0; si--) {
        Submap *sm = submaps_[si].get();
        if (!sm->vi_done || sm->mih.empty()) continue;
        int best_votes = 0;
        const std::vector<KeyFrame *> cands = sm->mih.query(*kf->f, mp, &best_votes);
        for (KeyFrame *kb : cands) {
            std::vector<std::pair<int, MapPoint *>> matches;
            MihIndex::match_neighborhood(*kf->f, kb, mp, &matches);
            if ((int)matches.size() < p_.loop_min_inl) continue;

            Pnp4Options po;
            po.reproj_px = p_.loop_pnp_px;
            po.min_inliers = p_.loop_min_inl;
            po.rival_ratio = p_.loop_rival_ratio;
            po.max_tilt_deg = p_.loop_max_tilt_deg;
            po.min_spread_px = p_.loop_min_spread_px;
            const uint64_t seed = (uint64_t)kf->id * 2654435761ULL + (uint64_t)kb->id * 17ULL + (uint64_t)sm->id * 97ULL + 5ULL;
            const Pnp4Result pr = solve_pnp_4dof(*kf->f, matches, cam_, pyr_, up_c, po, seed);
            if (!pr.ok) continue;

            // 4-DoF (or 5-DoF Sim3-gravity) transform mapping inactive submap sm into active map frame (keeps live odom continuous).
            double s_no = 1.0;
            if (p_.submap_merge_sim3) {
                std::vector<double> ratios;
                ratios.reserve(pr.inliers.size());
                for (const auto &inl : pr.inliers) {
                    const int kpi = inl.first;
                    MapPoint *mp_old = inl.second;
                    if (!mp_old || mp_old->bad || mp_old->bearing_only) continue;
                    if (kpi < 0 || kpi >= (int)kf->mps.size()) continue;
                    MapPoint *mp_new = kf->mps[kpi];
                    if (!mp_new || mp_new->bad || mp_new->bearing_only) continue;
                    const double z_new = (kf->T_cw * mp_new->X).z();
                    const double z_old = (pr.T_cw * mp_old->X).z();
                    if (z_new > 0.1 && z_old > 0.1) ratios.push_back(z_new / z_old);
                }
                if ((int)ratios.size() < 10) continue;
                std::nth_element(ratios.begin(), ratios.begin() + ratios.size() / 2, ratios.end());
                s_no = ratios[ratios.size() / 2];
                if (s_no < 0.4 || s_no > 2.5) continue;
                std::vector<double> devs;
                devs.reserve(ratios.size());
                for (double r : ratios) devs.push_back(std::abs(std::log(r / s_no)));
                std::nth_element(devs.begin(), devs.begin() + devs.size() / 2, devs.end());
                if (devs[devs.size() / 2] > 0.25) continue;
            }
            const SE3 T_wc_new = kf->T_cw.inv();
            const SE3 T_wc_old = pr.T_cw.inv();
            const Mat3 R_raw = T_wc_new.R * T_wc_old.R.transpose();
            const double yaw_no = std::atan2(R_raw(1, 0) - R_raw(0, 1), R_raw(0, 0) + R_raw(1, 1));
            const Mat3 R_no = Eigen::AngleAxisd(yaw_no, Vec3::UnitZ()).toRotationMatrix();
            const Vec3 t_no = T_wc_new.t - s_no * (R_no * T_wc_old.t);
            const SE3 T_no(R_no, t_no);

            if (p_.loop_consist <= 1) {
                merge_cand_streak_ = 1;
            } else if (merge_cand_streak_ > 0 && merge_cand_submap_id_ == sm->id && kf->t - merge_cand_t_ <= p_.loop_consist_s) {
                const double dp = (T_no.t - merge_cand_T_no_.t).norm();
                const Mat3 dR = merge_cand_T_no_.R.transpose() * T_no.R;
                const double dyaw = std::abs(std::atan2(dR(1, 0) - dR(0, 1), dR(0, 0) + dR(1, 1))) * 180.0 / M_PI;
                const bool s_ok = !p_.submap_merge_sim3 || std::abs(std::log(s_no / merge_cand_s_)) <= 0.12;
                if (dp <= 0.25 && dyaw <= 3.0 && s_ok)
                    merge_cand_streak_++;
                else
                    merge_cand_streak_ = 1;
            } else {
                merge_cand_streak_ = 1;
            }
            merge_cand_submap_id_ = sm->id;
            merge_cand_t_ = kf->t;
            merge_cand_T_no_ = T_no;
            merge_cand_s_ = s_no;

            if (merge_cand_streak_ < p_.loop_consist) return;

            // Mark earliest KF of active map with imu_break so IMU chain does not bridge the gap.
            KeyFrame *first_active = nullptr;
            for (KeyFrame *ak : map_.keyframes()) {
                if (!first_active || ak->t < first_active->t) first_active = ak;
            }
            if (first_active) first_active->imu_break = true;

            const int old_id = sm->id;
            const size_t old_kfs = sm->map.n_keyframes();
            const size_t active_kfs = map_.n_keyframes();
            const bool into_old = p_.submap_merge_into_larger && old_kfs > active_kfs;
            double logged_scale = s_no;
            if (into_old) {
                const double s_on = 1.0 / s_no;
                const Mat3 R_on = T_no.R.transpose();
                const Vec3 t_on = -s_on * (R_on * T_no.t);
                const SE3 T_on(R_on, t_on);
                logged_scale = s_on;
                map_.transform_sim3(T_on, s_on);
                for (auto &c : cands_) {
                    c.X = s_on * (R_on * c.X) + t_on;
                    c.normal = R_on * c.normal;
                    c.min_dist *= s_on;
                    c.max_dist *= s_on;
                }
                if (bg_ctx_) {
                    bg_frame_s_ *= s_on;
                    bg_frame_R_ = R_on * bg_frame_R_;
                    bg_frame_t_ = s_on * (R_on * bg_frame_t_) + t_on;
                    bg_frame_change_ = true;
                    bg_frame_what_ = "submap merge";
                } else {
                    auto fix_pose = [&](SE3 &T) {
                        const Mat3 Rd = T.R * R_on.transpose();
                        T = SE3(Rd, s_on * T.t - Rd * t_on);
                    };
                    fix_pose(cur_.T_cw);
                    fix_pose(last_.T_cw);
                    vel_.t *= s_on;
                    gb_R_wb_ = R_on * gb_R_wb_;
                    fr_ok_ = false;
                    eskf_.reset();
                }
                map_.merge_from(sm->map, SE3(), 1.0);
                if (!bg_ctx_)
                    out_->event("frame change at %.6f: submap merge (active->%d), scale %.4f, %zu kfs -> %zu kfs\n",
                                kf->t, old_id, s_on, active_kfs, old_kfs);
            } else {
                map_.merge_from(sm->map, T_no, s_no);
            }
            if (p_.submap_merge_fuse) loop_fuse_junction(kf, kb, pr.inliers);
            submaps_.erase(submaps_.begin() + si);
            merge_cand_streak_ = 0;
            merge_cand_submap_id_ = -1;
            merge_cand_s_ = 1.0;
            vi_prev_check_ = 0;
            vi_last_check_ = 0;
        vi_last_wcheck_ = 0;
            vi_check_after_t_ = kf->t;
            vi_next_check_ = kf->t + std::max(p_.vi_check_s, p_.vi_init_s);
            if (p_.loop_enable) {
                loop_init_from_map();
                const int idx_b = pg_.find_node(kb->id);
                const int idx_k = pg_.find_node(kf->id);
                if (idx_b >= 0 && idx_k >= 0 && idx_b != idx_k) {
                    const SE3 T_wb_b = kb->T_cw.inv() * cam_.T_bc.inv();
                    const SE3 T_wb_k = kf->T_cw.inv() * cam_.T_bc.inv();
                    const double th_b = PoseGraph::yaw_of_R(T_wb_b.R);
                    const double th_k = PoseGraph::yaw_of_R(T_wb_k.R);
                    const Vec3 dp = PoseGraph::Rz(-th_b) * (T_wb_k.t - T_wb_b.t);
                    const double dth = PoseGraph::wrap_angle(th_k - th_b);
                    pg_.add_loop_edge(idx_b, idx_k, dp, dth, pg_params());
                }
            }
            n_submap_merges_++;
            if (p_.submap_merge_sim3)
                out_->event("submap merge at %.6f: merged submap %d (%zu kfs) into %d (%zu total kfs, inl=%zu, scale=%.3f%s)\n",
                            kf->t, old_id, old_kfs, active_submap_id_, map_.n_keyframes(), pr.inliers.size(), logged_scale,
                            into_old ? ", dir=active->old" : "");
            else
                out_->event("submap merge at %.6f: merged submap %d (%zu kfs) into %d (%zu total kfs, inl=%zu%s)\n",
                            kf->t, old_id, old_kfs, active_submap_id_, map_.n_keyframes(), pr.inliers.size(),
                            into_old ? ", dir=active->old" : "");
            return;
        }
    }
}

void System::finish_reloc_prev(const std::vector<cv::Mat> &pyr, const cv::Mat &img, SE3 *T_wb)
{
    sfm_clear();
    const auto t2 = std::chrono::steady_clock::now();
    KeyFrame *kf = create_keyframe();
    kf->imu_break = true;
    if (vi_done_ && p_.vi_ba && reloc_init_vi_) {
        kf->v = reloc_init_v_;
        kf->ba = prev_ba_;
        kf->bg = prev_bg_;
        kf->has_imu = true;
        if (p_.vi_ba_gap_rec_reloc) trigger_vi_gap_rec(kf->t, "reloc_prev");
    }
    reloc_init_vi_ = false;
    local_mapping(kf);
    if (p_.loop_enable && vi_done_ && !kf->bad) {
        loop_init_from_map();
        loop_step(kf);
    }
    vi_frame_update(true, kf);
    out_->value("lm_ms", ms_since(t2));
    for (size_t i = 0; i < cur_.mps.size(); i++)
        if (cur_.outlier[i]) cur_.mps[i] = nullptr;
    last_ = cur_, have_last_ = true;
    if (p_.klt) {
        if (p_.klt_kernel == "own") std::swap(klt_own_pyr_, klt_cur_own_pyr_);
        else klt_pyr_ = pyr;
        klt_img_ = img, klt_seed(true);
    }
    *T_wb = cur_.T_cw.inv() * cam_.T_bc.inv();
    out_->value("n_inliers", n_inliers_);
    out_->value("n_kfs", (double)map_.n_keyframes());
}

}  // namespace ls
