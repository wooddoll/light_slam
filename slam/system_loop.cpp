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

PoseGraphParams System::pg_params() const
{
    PoseGraphParams o;
    o.loop_sp = p_.loop_pg_loop_sp;
    o.loop_sth_deg = p_.loop_pg_loop_sth_deg;
    o.sth_per_m_deg = p_.loop_pg_seq_sth_deg;
    o.huber = p_.loop_pg_huber;
    return o;
}

void System::loop_init_from_map()
{
    const PoseGraphParams pg_p = pg_params();
    loop_mih_.clear();
    loop_mih_.set_chunk_bits(p_.loop_mih_bits);
    loop_mih_.set_max_desc_per_pt(p_.loop_mih_rep_desc > 0 ? 1 : 0);
    loop_pending_kfs_.clear();
    pg_.clear();
    loop_cand_valid_ = false;
    loop_cand_streak_ = 0;
    std::vector<KeyFrame *> kfs = map_.keyframes();
    if (p_.submap_max_count > 0)
        std::sort(kfs.begin(), kfs.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->t < b->t; });
    const double t_last = kfs.empty() ? 0.0 : kfs.back()->t;
    const int n_kfs = (int)kfs.size();
    for (int i = 0; i < n_kfs; i++) {
        KeyFrame *k = kfs[i];
        const SE3 T_wb = k->T_cw.inv() * cam_.T_bc.inv();
        const bool seq_brk = p_.submap_max_count > 0 && i > 0 && k->imu_break;
        const int idx = pg_.add_node(k->id, k->t, T_wb, pg_p, seq_brk);
        // Age-gate MIH indexing: only index keyframes already past min_kf_gap & min_time_gap
        // (avoids indexing ephemeral culled points and recent keyframes).
        if (n_kfs - 1 - idx >= p_.loop_min_kf_gap && t_last - k->t >= p_.loop_min_time_gap)
            loop_mih_.add_keyframe(k);
        else
            loop_pending_kfs_.push_back({idx, k});
    }
}

void System::loop_fuse_junction(KeyFrame *kf, KeyFrame *kb, const std::vector<std::pair<int, MapPoint *>> &inliers)
{
    if (!kf || kf->bad || !kb || kb->bad) return;
    int n_fused = 0;
    for (const auto &m : inliers) {
        const int kp_idx = m.first;
        MapPoint *old_mp = m.second;
        if (kp_idx < 0 || kp_idx >= (int)kf->mps.size() || !old_mp || old_mp->bad) continue;
        MapPoint *cur_mp = kf->mps[kp_idx];
        if (cur_mp == old_mp) continue;
        if (cur_mp && !cur_mp->bad) {
            map_.replace(cur_mp, old_mp, &pyr_);
            n_fused++;
        } else if (!old_mp->obs.count(kf)) {
            map_.add_obs(old_mp, kf, kp_idx);
            map_.add_descriptor(old_mp, kf, kp_idx, pyr_);
            n_fused++;
        }
    }
    if (n_fused > 0) {
        map_.update_covis(kf);
        map_.update_covis(kb);
    }
}

void System::loop_step(KeyFrame *kf)
{
    if (!kf || kf->bad || !kf->f || kf->f->desc.empty()) return;
    if (pg_.empty()) loop_init_from_map();

    const PoseGraphParams pg_p = pg_params();
    const SE3 T_wb_raw = kf->T_cw.inv() * cam_.T_bc.inv();
    const int cur_idx = pg_.add_node(kf->id, kf->t, T_wb_raw, pg_p);

    // Flush mature keyframes into the live MIH index once they pass min_kf_gap & min_time_gap
    // (after point culling and keyframe culling have removed ephemeral features).
    while (!loop_pending_kfs_.empty()) {
        const auto &front = loop_pending_kfs_.front();
        if (cur_idx - front.first < p_.loop_min_kf_gap) break;
        if (kf->t - front.second->t < p_.loop_min_time_gap) break;
        if (front.second && !front.second->bad) loop_mih_.add_keyframe(front.second);
        loop_pending_kfs_.pop_front();
    }

    // Search for loop candidates only if the MIH index has eligible old keyframes.
    const bool do_search = !loop_mih_.empty() && cur_idx >= p_.loop_min_kf_gap &&
                           (p_.loop_every <= 1 || loop_cand_streak_ > 0 ||
                            ((cur_idx - p_.loop_min_kf_gap) % p_.loop_every == 0));
    if (do_search) {
        const auto t_loop = std::chrono::steady_clock::now();

        // Build exclusion set: recent pose-graph nodes, time-close keyframes, and 1st-order covisible neighbors.
        std::unordered_set<long> exclude;
        exclude.insert(kf->id);
        const int recent_start = std::max(0, cur_idx - p_.loop_min_kf_gap + 1);
        for (int i = recent_start; i <= cur_idx; i++) exclude.insert(pg_.node(i).kf_id);
        for (int i = recent_start - 1; i >= 0; i--) {
            if (kf->t - pg_.node(i).t < p_.loop_min_time_gap)
                exclude.insert(pg_.node(i).kf_id);
            else
                break;
        }
        for (const auto &c1 : kf->covis) {
            if (!c1.first || c1.first->bad) continue;
            exclude.insert(c1.first->id);
        }

        MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
        mp.vote_ham = p_.loop_mih_vote_ham;
        mp.stop_bucket = p_.loop_mih_stop;
        mp.min_votes = p_.loop_mih_votes;
        mp.top_k = std::max(1, p_.loop_top_k);
        mp.covis_nbr = 6;
        mp.max_query_kps = p_.loop_mih_query_kps;
        mp.match_rep_only = p_.loop_mih_rep_desc >= 2;
        int best_votes = 0;
        n_loop_tries_++;
        const std::vector<KeyFrame *> cands = loop_mih_.query_excluding(*kf->f, mp, exclude, &best_votes);

        Pnp4Options pnp_opt;
        pnp_opt.reproj_px = p_.loop_pnp_px;
        pnp_opt.min_inliers = p_.loop_min_inl;
        pnp_opt.rival_ratio = p_.loop_rival_ratio;
        pnp_opt.max_tilt_deg = p_.loop_max_tilt_deg;
        pnp_opt.min_spread_px = p_.loop_min_spread_px;

        const Vec3 up_c = kf->T_cw.R.col(2);  // world +z in camera frame (metric z-up world)

        for (KeyFrame *kb : cands) {
            if (!kb || kb->bad) continue;
            const int old_idx = pg_.find_node(kb->id);
            if (old_idx < 0 || cur_idx - old_idx < p_.loop_min_kf_gap) continue;
            if (kf->t - kb->t < p_.loop_min_time_gap) continue;

            std::vector<std::pair<int, MapPoint *>> matches;
            MihIndex::match_neighborhood(*kf->f, kb, mp, &matches);
            if ((int)matches.size() < p_.loop_min_inl) continue;

            const uint64_t seed = (uint64_t)kf->id * 2654435761ULL + (uint64_t)kb->id * 31ULL + 7ULL;
            const Pnp4Result res = solve_pnp_4dof(*kf->f, matches, cam_, pyr_, up_c, pnp_opt, seed);
            if (!res.ok) {
                if (res.reject_reason == 3) n_loop_reject_rival_++;
                else if (res.reject_reason == 6) n_loop_reject_spread_++;
                continue;
            }
            n_loop_pnp_ok_++;

            // Pick the anchor old keyframe that observes the most PnP inlier points (and is
            // sufficiently separated in the pose graph), minimizing lever-arm / local-scale error.
            const SE3 T_wb_pnp = res.T_cw.inv() * cam_.T_bc.inv();
            KeyFrame *anchor = kb;
            int anchor_idx = old_idx;
            {
                std::map<long, int> obs_cnt;
                std::map<long, KeyFrame *> kf_ptr;
                for (const auto &m : res.inliers) {
                    for (const auto &o : m.second->obs) {
                        KeyFrame *ok = o.first;
                        if (!ok || ok->bad) continue;
                        const int oi = pg_.find_node(ok->id);
                        if (oi < 0 || cur_idx - oi < p_.loop_min_kf_gap) continue;
                        if (kf->t - ok->t < p_.loop_min_time_gap) continue;
                        obs_cnt[ok->id]++;
                        kf_ptr[ok->id] = ok;
                    }
                }
                int best_cnt = -1;
                double best_dist = 1e30;
                for (const auto &kv : obs_cnt) {
                    KeyFrame *ok = kf_ptr[kv.first];
                    const double dist = ((ok->T_cw.inv() * cam_.T_bc.inv()).t - T_wb_pnp.t).norm();
                    if (kv.second > best_cnt || (kv.second == best_cnt && dist < best_dist - 1e-6)) {
                        best_cnt = kv.second;
                        best_dist = dist;
                        anchor = ok;
                        anchor_idx = pg_.find_node(ok->id);
                    }
                }
            }

            // Relative 4-DoF measurement (anchor -> cur) in anchor node's body yaw frame.
            // Use the geodesic SO(2)_z yaw correction from T_wb_pnp * T_wb_raw^T so small PnP
            // tilt errors do not couple into yaw on steeply pitched poses (e.g. EuRoC body +x up).
            const SE3 T_wb_old = anchor->T_cw.inv() * cam_.T_bc.inv();
            const double th_old = PoseGraph::yaw_of_R(T_wb_old.R);
            const double th_raw = PoseGraph::yaw_of_R(T_wb_raw.R);
            const double yaw_mo = PoseGraph::yaw_of_R(T_wb_pnp.R * T_wb_raw.R.transpose());
            const double th_pnp = PoseGraph::wrap_angle(th_raw + yaw_mo);
            const Vec3 dp = PoseGraph::Rz(-th_old) * (T_wb_pnp.t - T_wb_old.t);
            const double dth = PoseGraph::wrap_angle(th_pnp - th_old);
            if (p_.loop_max_dp > 0.0 && dp.norm() > p_.loop_max_dp) continue;

            // Yaw consistency gate against current pose-graph estimate.
            if (p_.loop_yaw_gate_deg > 0.0) {
                const double dth_pg = PoseGraph::wrap_angle(pg_.node(cur_idx).th - pg_.node(anchor_idx).th);
                const double yaw_innov_deg = std::abs(PoseGraph::wrap_angle(dth - dth_pg)) * 180.0 / M_PI;
                if (yaw_innov_deg > p_.loop_yaw_gate_deg) {
                    n_loop_reject_yaw_++;
                    continue;
                }
            }

            // Implied map -> odom correction for 2-consecutive agreement check.
            const Vec3 t_mo = T_wb_pnp.t - PoseGraph::Rz(yaw_mo) * T_wb_raw.t;

            if (p_.loop_consist <= 1) {
                loop_cand_streak_ = 1;
            } else if (loop_cand_valid_ && (kf->t - loop_cand_t_) <= p_.loop_consist_s) {
                const double dpos = (t_mo - loop_cand_t_mo_).norm();
                const double dyaw_deg = std::abs(PoseGraph::wrap_angle(yaw_mo - loop_cand_yaw_mo_)) * 180.0 / M_PI;
                if (dpos <= p_.loop_consist_pos && dyaw_deg <= p_.loop_consist_yaw_deg)
                    loop_cand_streak_++;
                else
                    loop_cand_streak_ = 1;
            } else {
                loop_cand_streak_ = 1;
            }
            loop_cand_valid_ = true;
            loop_cand_t_ = kf->t;
            loop_cand_t_mo_ = t_mo;
            loop_cand_yaw_mo_ = yaw_mo;

            if (loop_cand_streak_ >= p_.loop_consist) {
                const auto t_pg = std::chrono::steady_clock::now();
                pg_.add_loop_edge(anchor_idx, cur_idx, dp, dth, pg_p);
                const bool pg_ok = pg_.optimize(pg_p);
                out_->value("pg_ms", ms_since(t_pg));
                if (pg_ok) {
                    Vec3 mo_t;
                    double mo_yaw = 0.0;
                    pg_.map_to_odom(cur_idx, &mo_t, &mo_yaw);
                    out_->map_odom(kf->t, mo_t.data(), mo_yaw);
                    out_->event("pgloop %.9f %.9f %.6f %.6f %.6f %.6f 1 %zu %d\n",
                                anchor->t, kf->t, dp.x(), dp.y(), dp.z(), dth,
                                res.inliers.size(), res.rival_inliers);
                    n_loop_accepted_++;
                    if (p_.loop_fuse) loop_fuse_junction(kf, anchor, res.inliers);
                }
                loop_cand_streak_ = 0;
                loop_cand_valid_ = false;
                break;
            }
            break;  // one valid PnP candidate processed per keyframe
        }
        out_->value("loop_ms", ms_since(t_loop));
    }

    // Queue this keyframe for age-gated MIH indexing once it passes min_kf_gap & min_time_gap.
    if (loop_pending_kfs_.empty() || loop_pending_kfs_.back().second != kf)
        loop_pending_kfs_.push_back({cur_idx, kf});
}

}  // namespace ls
