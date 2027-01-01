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
    gba_epoch_++;
    if (gba_pending_) {
        gba_pending_ = false;
        n_gba_discarded_++;
    }
    gba_commit_pg_loops_ = 0;
    loop_cand_valid_ = false;
    loop_cand_streak_ = 0;
    loop_confirm_pending_.store(0, std::memory_order_relaxed);
    loop_confirm_t_.store(-1.0, std::memory_order_relaxed);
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
        if (front.second && !front.second->bad && !front.second->loop_skip)
            loop_mih_.add_keyframe(front.second);
        else if (front.second && front.second->bad)
            n_loop_pending_culled_++;
        loop_pending_kfs_.pop_front();
    }

    // Search for loop candidates only if the MIH index has eligible old keyframes.
    const bool do_search = !kf->loop_skip && !loop_mih_.empty() && cur_idx >= p_.loop_min_kf_gap &&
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
        if (!cands.empty()) n_loop_mih_hit_++;

        Pnp4Options pnp_opt;
        pnp_opt.reproj_px = p_.loop_pnp_px;
        pnp_opt.min_inliers = p_.loop_min_inl;
        pnp_opt.rival_ratio = p_.loop_rival_ratio;
        pnp_opt.max_tilt_deg = p_.loop_max_tilt_deg;
        pnp_opt.min_spread_px = p_.loop_min_spread_px;

        const Vec3 up_c = kf->T_cw.R.col(2);  // world +z in camera frame (metric z-up world)
        bool vis_loop_accepted = false;

        for (KeyFrame *kb : cands) {
            if (!kb || kb->bad) continue;
            const int old_idx = pg_.find_node(kb->id);
            if (old_idx < 0 || cur_idx - old_idx < p_.loop_min_kf_gap) continue;
            if (kf->t - kb->t < p_.loop_min_time_gap) continue;

            std::vector<std::pair<int, MapPoint *>> matches;
            MihIndex::match_neighborhood(*kf->f, kb, mp, &matches);
            if ((int)matches.size() < p_.loop_min_inl) continue;
            n_loop_match_ok_++;

            const uint64_t seed = (uint64_t)kf->id * 2654435761ULL + (uint64_t)kb->id * 31ULL + 7ULL;
            const Pnp4Result res = solve_pnp_4dof(*kf->f, matches, cam_, pyr_, up_c, pnp_opt, seed);
            if (!res.ok) {
                if (res.reject_reason == 3) n_loop_reject_rival_++;
                else if (res.reject_reason == 6) n_loop_reject_spread_++;
                else if (res.reject_reason == 5) n_loop_pnp_rej_tilt_++;
                else if (res.reject_reason == 4) n_loop_pnp_rej_ref_++;
                else n_loop_pnp_rej_inl_++;
                continue;
            }
            n_loop_pnp_ok_++;
            if (p_.loop_scale_gate > 0.0) {
                std::vector<double> zratios;
                zratios.reserve(res.inliers.size());
                for (const auto &inl : res.inliers) {
                    const int kpi = inl.first;
                    MapPoint *mp_old = inl.second;
                    if (!mp_old || mp_old->bad || mp_old->bearing_only) continue;
                    if (kpi < 0 || kpi >= (int)kf->mps.size()) continue;
                    MapPoint *mp_cur = kf->mps[kpi];
                    if (!mp_cur || mp_cur->bad || mp_cur->bearing_only) continue;
                    const double z_cur = (kf->T_cw * mp_cur->X).z();
                    const double z_old = (res.T_cw * mp_old->X).z();
                    if (z_cur > 0.1 && z_old > 0.1) zratios.push_back(z_cur / z_old);
                }
                if ((int)zratios.size() >= 8) {
                    std::nth_element(zratios.begin(), zratios.begin() + zratios.size() / 2, zratios.end());
                    const double s_med = zratios[zratios.size() / 2];
                    if (s_med <= 0.0 || std::abs(std::log(s_med)) > p_.loop_scale_gate) {
                        n_loop_reject_scale_++;
                        continue;
                    }
                }
            }
            if (viz_) {
                VizRevisitEvent re;
                re.t = kf->t;
                re.cur_kf_id = static_cast<uint32_t>(kf->id);
                re.mih_votes = static_cast<uint32_t>(best_votes);
                re.is_reloc = false;
                re.match_kfs.push_back(static_cast<uint32_t>(kb->id));
                for (const auto &in : res.inliers)
                    if (in.second) re.match_mps.push_back(static_cast<uint32_t>(in.second->id));
                viz_->on_revisit(re);
            }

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
                if (p_.loop_anchor_near) {
                    int max_cnt = 0;
                    for (const auto &kv : obs_cnt)
                        if (kv.second > max_cnt) max_cnt = kv.second;
                    const int min_ok = std::max(p_.loop_min_inl / 2, (int)std::ceil(0.75 * max_cnt));
                    for (const auto &kv : obs_cnt) {
                        if (kv.second < min_ok) continue;
                        KeyFrame *ok = kf_ptr[kv.first];
                        const double dist = ((ok->T_cw.inv() * cam_.T_bc.inv()).t - T_wb_pnp.t).norm();
                        if (dist < best_dist - 1e-6 || (std::abs(dist - best_dist) <= 1e-6 && kv.second > best_cnt)) {
                            best_dist = dist;
                            best_cnt = kv.second;
                            anchor = ok;
                            anchor_idx = pg_.find_node(ok->id);
                        }
                    }
                } else {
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
            if (p_.loop_max_dp > 0.0 && dp.norm() > p_.loop_max_dp) {
                n_loop_rej_dp_++;
                continue;
            }

            // Yaw consistency gate against current pose-graph estimate (optionally drift-aware).
            if (p_.loop_yaw_gate_deg > 0.0) {
                const double dth_pg = PoseGraph::wrap_angle(pg_.node(cur_idx).th - pg_.node(anchor_idx).th);
                const double yaw_innov_deg = std::abs(PoseGraph::wrap_angle(dth - dth_pg)) * 180.0 / M_PI;
                const double dt_loop = std::max(0.0, kf->t - anchor->t);
                const double yaw_lim = p_.loop_yaw_gate_dps > 0.0
                                           ? std::min(15.0, p_.loop_yaw_gate_deg + p_.loop_yaw_gate_dps * dt_loop)
                                           : p_.loop_yaw_gate_deg;
                if (yaw_innov_deg > yaw_lim) {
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
                if (dpos <= p_.loop_consist_pos && dyaw_deg <= p_.loop_consist_yaw_deg) {
                    loop_cand_streak_++;
                } else {
                    if (dpos > p_.loop_consist_pos) n_loop_consist_break_pos_++;
                    if (dyaw_deg > p_.loop_consist_yaw_deg) n_loop_consist_break_yaw_++;
                    loop_cand_streak_ = 1;
                }
            } else {
                n_loop_consist_start_++;
                loop_cand_streak_ = 1;
            }
            loop_cand_valid_ = true;
            loop_cand_t_ = kf->t;
            loop_cand_t_mo_ = t_mo;
            loop_cand_yaw_mo_ = yaw_mo;
            if (loop_cand_streak_ < p_.loop_consist) {
                loop_confirm_t_.store(kf->t, std::memory_order_relaxed);
                loop_confirm_pending_.store(1, std::memory_order_relaxed);
            }

            if (loop_cand_streak_ >= p_.loop_consist) {
                loop_confirm_pending_.store(0, std::memory_order_relaxed);
                const auto t_pg = std::chrono::steady_clock::now();
                pg_.add_loop_edge(anchor_idx, cur_idx, dp, dth, pg_p);
                const bool pg_ok = pg_.optimize(pg_p);
                out_->value("pg_ms", ms_since(t_pg));
                if (pg_ok) {
                    anchor->loop_anchor = true;
                    kf->loop_anchor = true;
                    Vec3 mo_t;
                    double mo_yaw = 0.0;
                    pg_.map_to_odom(cur_idx, &mo_t, &mo_yaw);
                    out_->map_odom(kf->t, mo_t.data(), mo_yaw);
                    out_->event("pgloop %.9f %.9f %.6f %.6f %.6f %.6f 1 %zu %d\n",
                                anchor->t, kf->t, dp.x(), dp.y(), dp.z(), dth,
                                res.inliers.size(), res.rival_inliers);
                    n_loop_accepted_++;
                    vis_loop_accepted = true;
                    if (viz_) {
                        VizLoopEvent le;
                        le.t = kf->t;
                        le.kind = 0;
                        le.kf_cur = static_cast<uint32_t>(kf->id);
                        le.kf_match = static_cast<uint32_t>(anchor->id);
                        le.n_inliers = static_cast<uint32_t>(res.inliers.size());
                        le.dp_norm = static_cast<float>(dp.norm());
                        le.dyaw_deg = static_cast<float>(std::abs(dth) * 180.0 / M_PI);
                        le.kf_poses.reserve(pg_.size());
                        for (size_t pi = 0; pi < pg_.size(); pi++) {
                            le.kf_poses.push_back({static_cast<uint32_t>(pg_.node(static_cast<int>(pi)).kf_id),
                                                   pg_.pose_wb(static_cast<int>(pi))});
                        }
                        viz_->on_loop(le);
                    }
                    if (p_.loop_fuse) loop_fuse_junction(kf, anchor, res.inliers);
                    if (p_.loop_gba > 0) {
                        loop_launch_gba(kf, res.inliers);
                        if (!gba_use_thread() && p_.loop_gba_sim_ms <= 0.0) loop_try_commit_gba(kf);
                    }
                }
                loop_cand_streak_ = 0;
                loop_cand_valid_ = false;
                break;
            }
            break;  // one valid PnP candidate processed per keyframe
        }
        out_->value("loop_ms", ms_since(t_loop));

        // 2D LiDAR geometric loop closure fallback (dev_plan 2.7): complements visual MIH in dark / low-texture revisits
        if (!vis_loop_accepted && p_.lidar2d_enable && p_.lidar2d_loop && !kf->lidar_pts.empty() &&
            (kf->t - last_lidar_loop_t_) >= 3.0) {
            const Vec3 p_cur_pg = pg_.node(cur_idx).p;
            int best_old_idx = -1;
            double best_d2 = 2.0 * 2.0;  // 2.0 m planar search radius in PG frame
            for (int i = 0; i <= cur_idx - p_.loop_min_kf_gap; i++) {
                if (kf->t - pg_.node(i).t < p_.loop_min_time_gap) break;
                const Vec2 diff = (pg_.node(i).p - p_cur_pg).head<2>();
                const double d2 = diff.squaredNorm();
                if (d2 < best_d2) {
                    best_d2 = d2;
                    best_old_idx = i;
                }
            }
            if (best_old_idx >= 0) {
                std::unordered_map<long, KeyFrame *> kf_by_id;
                for (KeyFrame *k : map_.keyframes()) kf_by_id[k->id] = k;
                Lidar2DIcp sub_icp;
                const int lo = std::max(0, best_old_idx - 3);
                const int hi = std::min(cur_idx - p_.loop_min_kf_gap, best_old_idx + 3);
                KeyFrame *old_kf = nullptr;
                for (int i = lo; i <= hi; i++) {
                    auto it = kf_by_id.find(pg_.node(i).kf_id);
                    if (it == kf_by_id.end() || !it->second || it->second->bad || it->second->lidar_pts.empty()) continue;
                    KeyFrame *ok = it->second;
                    if (i == best_old_idx) old_kf = ok;
                    sub_icp.add_scan(ok->lidar_pts, ok->T_cw.inv() * cam_.T_bc.inv(), 10);
                }
                if (old_kf && !sub_icp.empty()) {
                    const SE3 T_wb_old = old_kf->T_cw.inv() * cam_.T_bc.inv();
                    const SE3 T_pg_rel = pg_.pose_wb(best_old_idx).inv() * pg_.pose_wb(cur_idx);
                    const SE3 T_wb_init = T_wb_old * T_pg_rel;
                    const Lidar2DIcpResult lr = sub_icp.align(kf->lidar_pts, T_wb_init, 0.45, 0.05, 12);
                    if (lr.ok && lr.inlier_ratio >= 0.60 && lr.rmse < 0.08 && lr.min_eig_xy > 30.0) {
                        const double th_old = PoseGraph::yaw_of_R(T_wb_old.R);
                        const double th_cur = PoseGraph::yaw_of_R(lr.T_wb.R);
                        const Vec3 dp = PoseGraph::Rz(-th_old) * (lr.T_wb.t - T_wb_old.t);
                        const double dth = PoseGraph::wrap_angle(th_cur - th_old);
                        const double dth_pg = PoseGraph::wrap_angle(pg_.node(cur_idx).th - pg_.node(best_old_idx).th);
                        const double yaw_innov_deg = std::abs(PoseGraph::wrap_angle(dth - dth_pg)) * 180.0 / M_PI;
                        if (dp.norm() <= 2.5 && yaw_innov_deg <= 10.0) {
                            pg_.add_loop_edge(best_old_idx, cur_idx, dp, dth, pg_p);
                            if (pg_.optimize(pg_p)) {
                                old_kf->loop_anchor = true;
                                kf->loop_anchor = true;
                                Vec3 mo_t;
                                double mo_yaw = 0.0;
                                pg_.map_to_odom(cur_idx, &mo_t, &mo_yaw);
                                out_->map_odom(kf->t, mo_t.data(), mo_yaw);
                                out_->event("lidar2d pgloop %.6f %.6f dp=%.3f dth=%.2f deg inl=%d rmse=%.3f\n",
                                            old_kf->t, kf->t, dp.norm(), dth * 180.0 / M_PI, lr.n_inliers, lr.rmse);
                                n_lidar_loops_++;
                                last_lidar_loop_t_ = kf->t;
                            }
                        }
                    }
                }
            }
        }
    }

    // Queue this keyframe for age-gated MIH indexing once it passes min_kf_gap & min_time_gap.
    if (loop_pending_kfs_.empty() || loop_pending_kfs_.back().second != kf)
        loop_pending_kfs_.push_back({cur_idx, kf});
}

void System::loop_launch_gba(KeyFrame *kf, const std::vector<std::pair<int, MapPoint *>> &inliers)
{
    if (!kf || kf->bad || gba_pending_) return;
    if (gba_use_thread()) {
        std::lock_guard<std::mutex> glk(gba_mtx_);
        if (gba_job_ready_ || gba_running_ || gba_result_ready_) return;
    }
    if (kf->t - gba_last_launch_t_ < p_.loop_gba_cooldown_s) return;

    const std::vector<KeyFrame *> kfs = map_.keyframes();
    if (kfs.size() < 5) return;

    GbaSnapshot snap;
    snap.map_no = map_no_;
    snap.epoch = gba_epoch_;
    snap.launch_t = kf->t;
    snap.ready_t = kf->t + std::max(0.0, p_.loop_gba_sim_ms) * 1e-3;
    snap.kfs.reserve(kfs.size());

    std::unordered_map<long, int> kf_idx;
    kf_idx.reserve(kfs.size() * 2);
    for (size_t i = 0; i < kfs.size(); i++) {
        KeyFrame *k = kfs[i];
        const int pidx = pg_.find_node(k->id);
        const SE3 T_cw_init = (pidx >= 0) ? (pg_.pose_wb(pidx) * cam_.T_bc).inv() : k->T_cw;
        GbaKf gk;
        gk.id = k->id;
        gk.t = k->t;
        gk.T_cw = T_cw_init;
        gk.T_cw_orig = k->T_cw;
        gk.median_depth = k->median_depth();
        gk.fixed = (i == 0);
        if (i == 0) snap.T_wb_kf0_pg = T_cw_init.inv() * cam_.T_bc.inv();
        kf_idx[k->id] = (int)snap.kfs.size();
        snap.kfs.push_back(gk);
    }

    const std::vector<MapPoint *> pts = map_.points();
    snap.pts.reserve(pts.size());
    std::unordered_map<long, int> pt_idx;
    pt_idx.reserve(pts.size() * 2);
    for (MapPoint *mp : pts) {
        if (!mp || mp->bad || mp->bearing_only) continue;
        if ((int)mp->obs.size() < p_.loop_gba_min_obs) continue;
        int ref_i = -1;
        if (mp->ref && !mp->ref->bad) {
            auto it = kf_idx.find(mp->ref->id);
            if (it != kf_idx.end()) ref_i = it->second;
        }
        if (ref_i < 0) {
            for (const auto &o : mp->obs) {
                if (!o.first || o.first->bad) continue;
                auto it = kf_idx.find(o.first->id);
                if (it != kf_idx.end()) {
                    ref_i = it->second;
                    break;
                }
            }
        }
        if (ref_i < 0) continue;
        // Initialize 3D point in the 4-DoF Pose Graph frame using its reference KF correction
        const Vec3 X_init = snap.kfs[ref_i].T_cw.inv() * (snap.kfs[ref_i].T_cw_orig * mp->X);
        if (!X_init.allFinite()) continue;

        const int pi = (int)snap.pts.size();
        int n_valid_obs = 0;
        for (const auto &o : mp->obs) {
            KeyFrame *ok = o.first;
            if (!ok || ok->bad || !ok->f || o.second < 0 || o.second >= (int)ok->f->size()) continue;
            auto it = kf_idx.find(ok->id);
            if (it == kf_idx.end()) continue;
            GbaObs go;
            go.kf_idx = it->second;
            go.pt_idx = pi;
            go.uv = ok->f->kpu[o.second];
            go.inv_s = 1.0 / pyr_.s[ok->f->kps[o.second].octave];
            snap.obs.push_back(go);
            n_valid_obs++;
        }
        if (n_valid_obs < 2) {
            snap.obs.resize(snap.obs.size() - n_valid_obs);
            continue;
        }
        GbaPt gp;
        gp.id = mp->id;
        gp.X = X_init;
        pt_idx[mp->id] = pi;
        snap.pts.push_back(gp);
    }

    // Add accepted loop junction inlier observations to tie the loop geometrically in GBA
    auto cur_it = kf_idx.find(kf->id);
    if (cur_it != kf_idx.end() && kf->f) {
        const int ci = cur_it->second;
        for (const auto &m : inliers) {
            const int kp_i = m.first;
            MapPoint *old_mp = m.second;
            if (!old_mp || old_mp->bad || kp_i < 0 || kp_i >= (int)kf->f->size()) continue;
            if (old_mp->obs.count(kf)) continue;
            auto pit = pt_idx.find(old_mp->id);
            if (pit == pt_idx.end()) continue;
            GbaObs go;
            go.kf_idx = ci;
            go.pt_idx = pit->second;
            go.uv = kf->f->kpu[kp_i];
            go.inv_s = 1.0 / pyr_.s[kf->f->kps[kp_i].octave];
            snap.obs.push_back(go);
        }
    }

    if (gba_use_thread()) {
        const size_t n_kfs = snap.kfs.size(), n_pts = snap.pts.size(), n_obs = snap.obs.size();
        {
            std::lock_guard<std::mutex> glk(gba_mtx_);
            gba_job_snap_ = std::move(snap);
            gba_job_ready_ = true;
            gba_running_ = true;
        }
        gba_cv_.notify_one();
        n_gba_launched_++;
        gba_last_launch_t_ = kf->t;
        out_->event("gba launched async at %.6f: %zu kfs, %zu pts, %zu obs\n", kf->t, n_kfs, n_pts, n_obs);
        return;
    }

    const auto t0 = std::chrono::steady_clock::now();
    const BaStats st = solve_snapshot_gba(&snap, cam_, p_.ba.huber2, p_.loop_gba_iters,
                                          p_.loop_gba_prior_r, p_.loop_gba_prior_p, p_.loop_gba_kernel, p_.loop_gba_dof);
    const double ms = ms_since(t0);
    if (viz_) viz_->on_timing(VizTimingLane::GlobalBA, static_cast<float>(ms));
    n_gba_launched_++;
    gba_last_launch_t_ = kf->t;
    gba_total_ms_ += ms;

    if (st.rejected) {
        n_gba_rejected_++;
        out_->event("gba rejected at %.6f (%.1f ms): %s\n", kf->t, ms, st.reject_reason.c_str());
        return;
    }
    gba_snap_ = std::move(snap);
    gba_pending_ = true;
    out_->event("gba solved at %.6f: %zu kfs, %zu pts, %d obs, cost %.1f->%.1f, scale %.4f (%.1f ms, ready %.6f)\n",
                kf->t, gba_snap_.kfs.size(), gba_snap_.pts.size(), st.n_obs, st.cost0, st.cost1, st.scale_ratio,
                ms, gba_snap_.ready_t);
}

void System::loop_try_commit_gba(KeyFrame *kf)
{
    if (!kf || kf->bad) return;
    if (gba_use_thread() && !gba_pending_ && gba_res_flag_.load(std::memory_order_acquire)) {
        GbaSnapshot snap;
        BaStats st;
        double ms = 0.0;
        bool got = false;
        {
            std::lock_guard<std::mutex> glk(gba_mtx_);
            if (gba_result_ready_) {
                snap = std::move(gba_res_snap_);
                st = gba_res_stats_;
                ms = gba_res_ms_;
                gba_result_ready_ = false;
                gba_res_flag_.store(false, std::memory_order_release);
                got = true;
            }
        }
        if (got) {
            gba_total_ms_ += ms;
            if (st.rejected) {
                n_gba_rejected_++;
                out_->event("gba rejected at %.6f (%.1f ms, async): %s\n", snap.launch_t, ms, st.reject_reason.c_str());
                return;
            }
            gba_snap_ = std::move(snap);
            gba_pending_ = true;
            out_->event("gba solved at %.6f (async): %zu kfs, %zu pts, %d obs, cost %.1f->%.1f, scale %.4f (%.1f ms)\n",
                        gba_snap_.launch_t, gba_snap_.kfs.size(), gba_snap_.pts.size(), st.n_obs, st.cost0, st.cost1,
                        st.scale_ratio, ms);
        }
    }
    if (!gba_pending_) return;
    if (gba_snap_.map_no != map_no_ || gba_snap_.epoch != gba_epoch_) {
        gba_pending_ = false;
        n_gba_discarded_++;
        return;
    }
    if (kf->t < gba_snap_.ready_t) return;

    std::unordered_map<long, KeyFrame *> kf_map;
    for (KeyFrame *k : map_.keyframes()) kf_map[k->id] = k;
    std::unordered_map<long, MapPoint *> mp_map;
    for (MapPoint *mp : map_.points()) mp_map[mp->id] = mp;

    // Anchor: latest still-alive KF from the snapshot (k_0), aligned in 4-DoF to its current odom pose
    KeyFrame *k0 = nullptr;
    SE3 k0_gba_Tcw;
    for (int i = (int)gba_snap_.kfs.size() - 1; i >= 0; i--) {
        auto it = kf_map.find(gba_snap_.kfs[i].id);
        if (it != kf_map.end() && it->second && !it->second->bad) {
            k0 = it->second;
            k0_gba_Tcw = gba_snap_.kfs[i].T_cw;
            break;
        }
    }
    if (!k0) {
        gba_pending_ = false;
        n_gba_discarded_++;
        return;
    }

    const SE3 T_wb_cur = k0->T_cw.inv() * cam_.T_bc.inv();
    const SE3 T_wb_gba = k0_gba_Tcw.inv() * cam_.T_bc.inv();
    const double dyaw = PoseGraph::yaw_of_R(T_wb_cur.R * T_wb_gba.R.transpose());
    const Mat3 Rz = PoseGraph::Rz(dyaw);
    const Vec3 dt = T_wb_cur.t - Rz * T_wb_gba.t;
    const SE3 T_align(Rz, dt);
    const SE3 T_align_inv = T_align.inv();

    int n_kf_upd = 0;
    for (const auto &gk : gba_snap_.kfs) {
        auto it = kf_map.find(gk.id);
        if (it == kf_map.end() || !it->second || it->second->bad) continue;
        KeyFrame *k = it->second;
        const SE3 T_wb_old = k->T_cw.inv() * cam_.T_bc.inv();
        k->T_cw = gk.T_cw * T_align_inv;
        const SE3 T_wb_new = k->T_cw.inv() * cam_.T_bc.inv();
        if (k->has_imu) k->v = (T_wb_new.R * T_wb_old.R.transpose()) * k->v;
        n_kf_upd++;
    }

    int n_mp_upd = 0;
    for (const auto &gp : gba_snap_.pts) {
        auto it = mp_map.find(gp.id);
        if (it == mp_map.end() || !it->second || it->second->bad) continue;
        MapPoint *mp = it->second;
        mp->X = T_align * gp.X;
        map_.update_normal_depth(mp, pyr_);
        n_mp_upd++;
    }

    // Update map -> odom so the origin (KF 0) stays anchored in the map frame while odom stays jump-free
    const SE3 T_wb_kf0_gba = gba_snap_.kfs[0].T_cw.inv() * cam_.T_bc.inv();
    const SE3 T_wb_kf0_new = T_align * T_wb_kf0_gba;
    const double mo_yaw = PoseGraph::yaw_of_R(gba_snap_.T_wb_kf0_pg.R * T_wb_kf0_new.R.transpose());
    const Vec3 mo_t = gba_snap_.T_wb_kf0_pg.t - PoseGraph::Rz(mo_yaw) * T_wb_kf0_new.t;
    out_->map_odom(kf->t, mo_t.data(), mo_yaw);

    gba_pending_ = false;
    n_gba_committed_++;
    gba_commit_pg_loops_ = pg_.n_loops();
    out_->event("gba commit at %.6f (anchor kf %ld, lag %.2f s): %d/%zu kfs, %d/%zu pts, dyaw %.2f deg, dt %.3f m\n",
                kf->t, k0->id, kf->t - gba_snap_.launch_t, n_kf_upd, gba_snap_.kfs.size(),
                n_mp_upd, gba_snap_.pts.size(), dyaw * 180.0 / M_PI, dt.norm());
    if (viz_) {
        VizLoopEvent le;
        le.t = kf->t;
        le.kind = 1;  // GBA commit
        le.kf_cur = static_cast<uint32_t>(kf->id);
        le.kf_match = static_cast<uint32_t>(k0->id);
        le.n_inliers = static_cast<uint32_t>(n_mp_upd);
        le.dp_norm = static_cast<float>(dt.norm());
        le.dyaw_deg = static_cast<float>(std::abs(dyaw) * 180.0 / M_PI);
        for (KeyFrame *k : map_.keyframes()) {
            if (k && !k->bad) le.kf_poses.push_back({static_cast<uint32_t>(k->id), k->T_cw.inv() * cam_.T_bc.inv()});
        }
        viz_force_full_map_ = true;
        viz_->on_loop(le);
    }
}

}  // namespace ls
