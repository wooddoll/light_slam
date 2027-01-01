#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_map>

#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ls {

namespace {
struct RecoveryReplay {
    bool enabled = false;
    double trigger = 0.0, at = 0.0;
    bool force_normal = false;
};

RecoveryReplay recovery_replay()
{
    RecoveryReplay replay;
    const char *spec = std::getenv("LS_RECOVERY_REPLAY");
    if (!spec || !*spec) return replay;
    char mode[8], extra;
    if (std::sscanf(spec, "%lf,%lf,%7[a-z]%c", &replay.trigger, &replay.at, mode, &extra) != 3 ||
        !std::isfinite(replay.trigger) || !std::isfinite(replay.at) || replay.at < replay.trigger ||
        (std::string(mode) != "keep" && std::string(mode) != "normal"))
        throw std::invalid_argument("LS_RECOVERY_REPLAY requires trigger_timestamp,switch_timestamp,keep|normal");
    replay.enabled = true;
    replay.force_normal = std::string(mode) == "normal";
    return replay;
}
}  // namespace

void System::local_mapping(KeyFrame *kf)
{
    cull_points(kf);
    if (p_.map_two_tier) promote_candidates(kf);
    auto ta = std::chrono::steady_clock::now();
    const int n_new = create_stereo_points(kf) + create_points(kf);
    out_->value("tri_ms", ms_since(ta));
    out_->value("n_new_mp", n_new);
    ta = std::chrono::steady_clock::now();
    fuse_neighbors(kf);
    out_->value("fuse_ms", ms_since(ta));
    if (p_.tri_bearing_only) {
        const double cos_min = std::cos(p_.tri_min_parallax_deg * M_PI / 180.0);
        const Vec3 O1 = kf->T_cw.center();
        for (size_t i = 0; i < kf->mps.size(); i++) {
            MapPoint *mp = kf->mps[i];
            if (!mp || mp->bad || !mp->bearing_only || mp->obs.size() < 2) continue;
            const Vec2 x1 = cam_.normalize(kf->f->kpu[i]);
            const Vec3 r1 = (kf->T_cw.R.transpose() * Vec3(x1.x(), x1.y(), 1.0)).normalized();
            KeyFrame *best_nb = nullptr;
            int best_j = -1;
            double best_cpar = cos_min;
            for (const auto &o : mp->obs) {
                KeyFrame *nb = o.first;
                if (!nb || nb->bad || nb == kf) continue;
                const Vec3 O2 = nb->T_cw.center();
                if ((O2 - O1).norm() / nb->median_depth() < p_.tri_min_baseline) continue;
                const Vec2 x2 = cam_.normalize(nb->f->kpu[o.second]);
                const Vec3 r2 = (nb->T_cw.R.transpose() * Vec3(x2.x(), x2.y(), 1.0)).normalized();
                const double cpar = r1.dot(r2);
                if (cpar < best_cpar) best_cpar = cpar, best_nb = nb, best_j = o.second;
            }
            if (!best_nb) continue;
            const Vec2 x2 = cam_.normalize(best_nb->f->kpu[best_j]);
            Vec3 X;
            if (!triangulate(x1, kf->T_cw, x2, best_nb->T_cw, &X)) continue;
            if (vi_done_ && p_.tri_floor_z > 0.0 && X.z() < O1.z() - p_.tri_floor_z) continue;
            if (vi_done_ && p_.floor_filter) {
                const double hc = effective_floor_height();
                if (hc > 0.0 && is_below_floor(X, O1, hc)) continue;
            }
            const Vec3 X1 = kf->T_cw * X, X2 = best_nb->T_cw * X;
            if (X1.z() <= 0 || X2.z() <= 0) continue;
            const int o1 = kf->f->kps[i].octave, o2 = best_nb->f->kps[best_j].octave;
            if ((cam_.project(X1) - kf->f->kpu[i]).squaredNorm() * pyr_.inv_s2[o1] > 5.991) continue;
            if ((cam_.project(X2) - best_nb->f->kpu[best_j]).squaredNorm() * pyr_.inv_s2[o2] > 5.991) continue;
            const double d1 = (X - O1).norm(), d2 = (X - best_nb->T_cw.center()).norm();
            if (d1 <= 0 || d2 <= 0) continue;
            const double rd = d2 / d1, ro = pyr_.s[o1] / pyr_.s[o2], rf = 1.5 * p_.orb.scale;
            if (rd * rf < ro || rd > ro * rf) continue;
            mp->bearing_only = false;
            mp->X = X;
            map_.update_normal_depth(mp, pyr_);
            n_bo_promoted_++;
        }
    }
    if (map_.n_keyframes() > 2) {
        auto t0 = std::chrono::steady_clock::now();
        ImuBa ib;
        std::vector<ImuSample> ibuf;
        std::vector<OdomSample> obuf;
        const bool use_imu = p_.vi_ba && vi_done_;
        if (use_imu) {
            ibuf = vi_imu_to(kf->t, p_.vi_ba_cull_bridge_s > 0 ? &ib.last_real_imu_t : nullptr);
            ib.imu = &ibuf;
            ib.chain = map_.keyframes();
            if (p_.submap_max_count > 0)
                std::sort(ib.chain.begin(), ib.chain.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->t < b->t; });
            ib.T_bc = cam_.T_bc;
            ib.noise = imu_noise_default();
            ib.noise.acc_n = 2.0e-3 * p_.vi_ba_acc_k, ib.noise.gyr_n = 1.6968e-4 * p_.vi_ba_gyr_k;
            bool gap_rec_active = p_.vi_ba_gap_rec_s <= 0.0 || (vi_gap_rec_until_ > 0.0 && kf->t <= vi_gap_rec_until_);
            static const RecoveryReplay replay = recovery_replay();
            if (replay.enabled) {
                if (p_.sys_async || p_.ba.kernel == "ceres" || p_.ba.point != "xyz" || p_.stereo ||
                    p_.vi_ba_gap_rec_s <= 0.0 || p_.vi_ba_gap_rec_stop_k != 0)
                    throw std::invalid_argument("LS_RECOVERY_REPLAY requires synchronous mono XYZ kernel BA and a fixed recovery timer");
                const bool target_gate = std::abs(vi_gap_rec_since_ - replay.trigger) < 1e-5;
                if (!recovery_replay_started_ && gap_rec_active && target_gate && kf->t + 1e-6 >= replay.at) {
                    recovery_replay_started_ = true;
                    out_->event("vi recovery replay at %.9f: trigger %.9f mode %s\n", kf->t, vi_gap_rec_since_,
                                replay.force_normal ? "normal" : "keep");
                    FILE *f = out_->aux("recovery_holdout.csv");
                    if (!f) throw std::runtime_error("cannot open recovery_holdout.csv");
                    std::fputs("t,n,rmse_px,within_3px,ba_rejected,imu_factors,boundary_factors,acc_w,bnd_wa_k\n", f);
                }
                if (recovery_replay_started_) {
                    ib.recovery_holdout = out_->aux("recovery_holdout.csv");
                    if (replay.force_normal && target_gate)
                        gap_rec_active = false;
                }
            }
            if (gap_rec_active && p_.vi_ba_acc_w_k > 1.0 &&
                (p_.vi_ba_acc_w_s <= 0.0 || (vi_init_t_ > 0.0 && kf->t - vi_init_t_ <= p_.vi_ba_acc_w_s)))
                ib.noise.acc_w *= p_.vi_ba_acc_w_k;
            ib.acc_dt_k = p_.vi_ba_acc_dt_k;
            ib.acc_gap_k = p_.vi_ba_acc_gap_k;
            ib.bnd_wa_k = gap_rec_active ? p_.vi_ba_bnd_wa_k : 1.0;
            ib.imu_huber = p_.vi_ba_imu_huber;
            ib.max_dt = p_.vi_ba_max_dt;
            ib.temporal_kfs = p_.vi_ba_temporal_kfs;
            ib.temporal_mode = p_.vi_ba_temporal_mode;
            ib.cull_bridge_s = p_.vi_ba_cull_bridge_s;
            ib.cull_bridge_imu_dt = p_.vi_ba_cull_bridge_imu_dt;
            ib.cull_bridge_rot_only = p_.vi_ba_cull_bridge_rot_only;
            ib.recovery_since = vi_gap_rec_since_;
            ib.recovery_until = vi_gap_rec_until_;
            ib.max_fixed = p_.vi_ba_fixed_max;
            if (p_.vi_zupt) {
                ib.zupt_sigma = p_.vi_zupt_sigma;
                ib.zupt_huber = p_.vi_zupt_huber;
            }
            if (p_.wheel_enable && has_wheel_) {
                ib.use_wheel = true;
                ib.T_bi = T_bi_;
                ib.wheel_sigma_v = p_.wheel_sigma_v;
                ib.wheel_sigma_nh = p_.wheel_sigma_nh;
                ib.wheel_huber = p_.wheel_huber;
                ib.wheel_scale = wheel_scale_;
                if (p_.wheel_rel) {
                    {
                        std::lock_guard<std::mutex> olk(imu_mtx_);  // the foreground appends odom_buf_
                        obuf.assign(odom_buf_.begin(), odom_buf_.end());
                    }
                    ib.odom = &obuf;
                    ib.wheel_rel = true;
                    ib.wheel_rel_sigma0 = p_.wheel_rel_sigma0;
                    ib.wheel_rel_sigma_k = p_.wheel_rel_sigma_k;
                    ib.wheel_rel_adapt = p_.wheel_rel_adapt;
                    ib.wheel_rel_rot_k = p_.wheel_rel_rot_k;
                    ib.wheel_slip_w = p_.wheel_slip_w;
                    ib.wheel_rel_span = p_.wheel_rel_span;
                    ib.wheel_rel_span_m = p_.wheel_rel_span_m;
                    ib.wheel_rel_span_max_rot = p_.wheel_rel_span_max_rot;
                    ib.wheel_rel_aniso_lat = p_.wheel_rel_aniso_lat;
                    ib.wheel_rel_aniso_z = p_.wheel_rel_aniso_z;
                    ib.wheel_rel_aniso_rot_k = p_.wheel_rel_aniso_rot_k;
                }
            }
            if (p_.lidar2d_enable && p_.lidar2d_ba && has_lidar2d_) {
                ib.use_lidar2d_ba = true;
                ib.lidar2d_ba_sigma = p_.lidar2d_ba_sigma;
                ib.lidar2d_ba_huber = p_.lidar2d_ba_huber;
                ib.lidar2d_ba_span_m = p_.lidar2d_ba_span_m;
                ib.lidar2d_ba_span_max_rot = p_.lidar2d_ba_span_max_rot;
            }
        }
        const BaStats st = local_ba(map_, kf, cam_, pyr_, p_.ba, use_imu ? &ib : nullptr);
        static const bool wheel_dbg = std::getenv("LS_WHEEL_DEBUG") != nullptr;
        if (wheel_dbg && use_imu && has_wheel_) {
            // wheel-gyro vs BA displacement from the time predecessor (stderr; offline GT comparison)
            KeyFrame *kp = nullptr;
            for (KeyFrame *k : map_.keyframes())
                if (!k->bad && k->t < kf->t && (!kp || k->t > kp->t)) kp = k;
            std::vector<OdomSample> od;
            {
                std::lock_guard<std::mutex> olk(imu_mtx_);
                od.assign(odom_buf_.begin(), odom_buf_.end());
            }
            Mat3 dRw;
            Vec3 dpw;
            double dist = 0, mdw = 0, sdw = 0;
            if (kp && wheel_gyro_delta(ibuf, od, kp->t, kf->t, kp->bg, T_bi_, wheel_scale_, &dRw, &dpw, &dist, &mdw, &sdw)) {
                const SE3 Ti = kp->T_cw.inv() * cam_.T_bc.inv(), Tj = kf->T_cw.inv() * cam_.T_bc.inv();
                const Vec3 dpb = Ti.R.transpose() * (Tj.t - Ti.t);
                std::fprintf(stderr, "wdbg %.6f %.6f %.4f %.4f %.4f %.4f %.4f %.4f %.4f %d\n", kp->t, kf->t, dist, dpw.norm(), dpb.norm(),
                             (dpb - dpw).norm(), mdw, sdw, wheel_scale_, st.rejected ? 1 : 0);
            }
        }
        if (use_imu && !st.rejected && p_.wheel_enable && p_.wheel_calib_scale && has_wheel_ && kf->has_wheel && kf->has_imu &&
            std::abs(kf->wheel_vx) > 0.1 && std::abs(kf->wheel_wz) < 0.2) {
            const double v_ba_x = (T_bi_.R * cam_.T_bc.R * kf->T_cw.R * kf->v).x() + kf->wheel_wz * T_bi_.t.y();
            const double ratio = v_ba_x / kf->wheel_vx;
            if (ratio > 0.5 && ratio < 1.5 && std::abs(ratio - wheel_scale_) < 0.15)
                wheel_scale_ = std::max(0.85, std::min(1.15, 0.995 * wheel_scale_ + 0.005 * ratio));
        }
        if (use_imu) out_->value("ba_imu", st.n_imu);
        if (use_imu) {
            n_ba_imu_gap_ += st.n_imu_gap;
            n_ba_imu_gap_chain_ += st.n_imu_gap_chain;
            n_ba_imu_gap_recent_ += st.n_imu_gap_recent;
            n_ba_imu_gap_old_ += st.n_imu_gap_old;
            n_ba_imu_old_fac_ += st.n_imu_old_fac;
            n_ba_imu_bnd_ += st.n_imu_bnd;
            n_ba_imu_bnd_old_ += st.n_imu_bnd_old;
            n_ba_imu_cull_bridge_ += st.n_imu_cull_bridge;
            n_ba_imu_cull_uncovered_ += st.n_imu_cull_uncovered;
            if (st.n_imu_cull_rot > 0)
                out_->event("vi BA rotation cull bridge at %.9f: %d (%s)\n", kf->t, st.n_imu_cull_rot,
                            st.rejected ? "rejected" : "accepted");
        }
        if (use_imu && p_.vi_ba_gap_rec_s > 0.0 && p_.vi_ba_gap_rec_stop_k > 0 &&
            vi_gap_rec_until_ > 0.0 && kf->t <= vi_gap_rec_until_ && !st.rejected && st.n_imu > 0 && kf->has_imu) {
            if (p_.vi_ba_gap_rec_stop_mode == 1) {
                const double age = kf->t - vi_gap_rec_since_;
                vi_gap_rec_ba_hist_.push_back({kf->t, kf->ba});
                const double history_t = kf->t - p_.vi_ba_gap_rec_drift_s;
                const auto hist = std::lower_bound(
                    vi_gap_rec_ba_hist_.begin(), vi_gap_rec_ba_hist_.end(), history_t,
                    [](const std::pair<double, Vec3> &x, double t) { return x.first < t; });
                double dba = std::numeric_limits<double>::infinity();
                if (hist != vi_gap_rec_ba_hist_.begin()) dba = (kf->ba - std::prev(hist)->second).norm();
                else if (hist != vi_gap_rec_ba_hist_.end() && std::abs(hist->first - history_t) < 1e-6)
                    dba = (kf->ba - hist->second).norm();
                const bool stable = age >= p_.vi_ba_gap_rec_min_s && st.ba_std >= 0.0 &&
                                    st.ba_std < p_.vi_ba_gap_rec_ba_std && std::isfinite(dba) &&
                                    dba < p_.vi_ba_gap_rec_dba3;
                if (stable) ++vi_gap_rec_stable_;
                else vi_gap_rec_stable_ = 0;
                if (vi_gap_rec_stable_ >= p_.vi_ba_gap_rec_stop_k) {
                    vi_gap_rec_until_ = 0.0;
                    vi_gap_rec_stable_ = 0;
                    vi_gap_rec_ba_hist_.clear();
                    if (out_)
                        out_->event("vi gap rec ba converged at %.3f (age %.2f s, ba_std %.5f, dba3 %.5f, k %d)\n",
                                    kf->t, age, st.ba_std, dba, p_.vi_ba_gap_rec_stop_k);
                }
            } else {
                const SE3 T_wb_j = kf->T_cw.inv() * cam_.T_bc.inv();
                if (vi_gap_rec_has_prev_) {
                    const double drot = Eigen::AngleAxisd(vi_gap_rec_last_R_.transpose() * T_wb_j.R).angle() * 180.0 / M_PI;
                    const double dvn = (kf->v - vi_gap_rec_last_v_).norm();
                    if (std::isfinite(drot)) vi_gap_rec_rot_deg_ += drot;
                    if (std::isfinite(dvn)) vi_gap_rec_dv_ += dvn;
                }
                vi_gap_rec_last_R_ = T_wb_j.R;
                vi_gap_rec_last_v_ = kf->v;
                vi_gap_rec_has_prev_ = true;

                // Observability gate: require both orientation change (>=15 deg) and velocity excitation (>=1.0 m/s)
                // before testing Visual-IMU consistency for recovery completion.
                if (vi_gap_rec_rot_deg_ >= 15.0 && vi_gap_rec_dv_ >= 1.0 && !kf->imu_break) {
                    KeyFrame *kp = nullptr;
                    for (KeyFrame *k : ib.chain)
                        if (k != kf && !k->bad && k->has_imu && k->t < kf->t && (!kp || k->t > kp->t)) kp = k;
                    if (kp && kf->t - kp->t > 1e-3 && kf->t - kp->t <= p_.vi_ba_max_dt) {
                        ImuPreint pre;
                        if (preintegrate(ibuf, kp->t, kf->t, kp->ba, kp->bg, imu_noise_default(), &pre)) {
                            const SE3 T_wb_i = kp->T_cw.inv() * cam_.T_bc.inv();
                            const Vec3 G(0, 0, -9.81);
                            const double dt = pre.dt;
                            const Vec3 p_imu = T_wb_i.t + kp->v * dt + 0.5 * G * dt * dt + T_wb_i.R * pre.dp;
                            const Vec3 v_imu = kp->v + G * dt + T_wb_i.R * pre.dv;
                            const double step = (T_wb_j.t - T_wb_i.t).norm();
                            const double rel_p = (T_wb_j.t - p_imu).norm() / std::max(step, 0.25);
                            const double err_v = (kf->v - v_imu).norm();
                            if (rel_p < p_.vi_ba_gap_rec_eps && err_v < 0.08) {
                                if (++vi_gap_rec_stable_ >= p_.vi_ba_gap_rec_stop_k) {
                                    vi_gap_rec_until_ = 0.0;
                                    vi_gap_rec_stable_ = 0;
                                    vi_gap_rec_has_prev_ = false;
                                    if (out_)
                                        out_->event("vi gap rec healthy at %.3f (rot %.1f deg, dv %.2f m/s, rel %.3f, dve %.3f)\n",
                                                    kf->t, vi_gap_rec_rot_deg_, vi_gap_rec_dv_, rel_p, err_v);
                                }
                            } else {
                                vi_gap_rec_stable_ = 0;
                            }
                        }
                    }
                }
            }
        }
        out_->value("ba_ms", ms_since(t0));
        out_->value("ba_free", st.n_free);
        out_->value("ba_fixed", st.n_fixed);
        out_->value("ba_pts", st.n_points);
        out_->value("ba_obs", st.n_obs);
        out_->value("ba_outliers", st.n_outliers);
        out_->value("ba_scale", st.scale_ratio);
        if (st.rejected) {
            out_->value("ba_reject", 1);
            out_->event("local BA rejected at %.6f (keyframe %ld): %s\n", kf->t, kf->id, st.reject_reason.c_str());
            ba_reject_streak_++;
            if (p_.health_max_ba_reject > 0 && ba_reject_streak_ >= p_.health_max_ba_reject && vi_reset_.empty()) {
                char why[96];
                std::snprintf(why, sizeof why, "health ba reject streak %d", ba_reject_streak_);
                vi_reset_ = why;
            }
        } else {
            ba_reject_streak_ = 0;
        }
        // the tracked frame pose follows its keyframe (async: at the hand-over)
        if (!bg_ctx_) cur_.T_cw = kf->T_cw;
    }
    if (p_.map_close_ratio > 0.0 || (vi_done_ && p_.map_close_m > 0.0)) {
        const double d_med = kf->median_depth();
        const double thr_rel = p_.map_close_ratio > 0.0 ? p_.map_close_ratio * d_med : 0.0;
        const double thr_abs = (vi_done_ && p_.map_close_m > 0.0) ? p_.map_close_m : 0.0;
        const double thr = std::max(thr_rel, thr_abs);
        for (MapPoint *mp : kf->mps) {
            if (!mp || mp->bad || mp->bearing_only) continue;
            const double z = (kf->T_cw * mp->X).z();
            if (z > 0.0 && z < thr) {
                mp->is_close = true;
                if (mp->descs.size() > 1) mp->descs.resize(1);
            }
        }
    }
    if (vi_done_ && p_.floor_filter) {
        const double hc = effective_floor_height();
        if (hc > 0.0) {
            const Vec3 O_cam = kf->T_cw.center();
            const double z_floor = O_cam.z() - hc;
            for (MapPoint *mp : kf->mps) {
                if (!mp || mp->bad || mp->bearing_only) continue;
                const double dz = mp->X.z() - z_floor;
                if ((p_.floor_tol > 0.0 && std::abs(dz) < p_.floor_tol) || is_below_floor(mp->X, O_cam, hc)) {
                    mp->is_floor = true;
                }
            }
        }
    }
    ta = std::chrono::steady_clock::now();
    cull_keyframes(kf);
    out_->value("kfcull_ms", ms_since(ta));
}

void System::cull_points(KeyFrame *kf)
{
    std::deque<MapPoint *> keep;
    for (auto *p : recent_mps_) {
        if (p->bad) continue;
        if (p->found_ratio() < p_.cull_found_ratio) {
            map_.set_bad(p);
            continue;
        }
        const long age = kf->id - p->first_kf;
        int n_obs = (int)p->obs.size();
        if (stereo_on_)  // a stereo observation counts twice (ORB-SLAM3)
            for (const auto &o : p->obs) n_obs += o.first->f->has_depth(o.second);
        if (age >= 2 && n_obs < p_.cull_min_obs) {
            map_.set_bad(p);
            continue;
        }
        if (age >= 3) continue;  // mature
        keep.push_back(p);
    }
    recent_mps_.swap(keep);
    if (p_.cull_max_miss > 0) {
        for (auto *p : local_mps_)
            if (p && !p->bad && p->n_consec_miss >= p_.cull_max_miss) map_.set_bad(p);
    }
}

void System::promote_candidates(KeyFrame *kf)
{
    if (cands_.empty()) return;
    const Vec3 Ow = kf->T_cw.center();
    const int th_low = p_.match.th_low;
    const int lw = p_.match.level_win;
    std::deque<PointCand> keep;
    for (auto &c : cands_) {
        // prune observations on culled KFs or keypoints already claimed by a permanent MapPoint
        std::vector<std::pair<KeyFrame *, int>> valid;
        valid.reserve(c.obs.size() + 1);
        for (const auto &o : c.obs) {
            if (!o.first || o.first->bad) continue;
            if (o.first->mps[o.second] != nullptr) continue;
            valid.push_back(o);
        }
        c.obs.swap(valid);
        if (c.obs.empty() || kf->id - c.first_kf > p_.map_tier_max_age) {
            n_tier_dropped_++;
            continue;
        }
        bool already_in_kf = false;
        for (const auto &o : c.obs)
            if (o.first == kf) { already_in_kf = true; break; }
        if (!already_in_kf) {
            const Vec3 Xc = kf->T_cw * c.X;
            if (Xc.z() > 0.0) {
                const auto q = cam_.search_projection(Xc);
                if (cam_.search_visible(q.center)) {
                    const Vec3 v = c.X - Ow;
                    const double dist = v.norm();
                    if (dist >= 0.8 * c.min_dist && dist <= 1.2 * c.max_dist && c.normal.dot(v) >= 0.5 * dist) {
                        int lvl = 0;
                        if (c.max_dist > 0 && dist > 0) {
                            const int l = (int)std::ceil(std::log(c.max_dist / dist) / pyr_.log_scale);
                            lvl = std::max(0, std::min((int)pyr_.s.size() - 1, l));
                        }
                        const double r = 3.0 * pyr_.s[kf->f->single_level ? 0 : lvl];
                        std::vector<int> cand;
                        kf->f->in_projection(q, r, &cand, lvl - lw, lvl + lw - 1);
                        int best = 256, bi = -1;
                        for (int j : cand) {
                            if (kf->mps[j] != nullptr) continue;
                            const int o = kf->f->kps[j].octave;
                            const double err2 = cam_.spherical_residual()
                                                    ? kf->f->search_error2(j, q)
                                                    : (kf->f->kpu[j] - cam_.project(Xc)).squaredNorm();
                            if (err2 * pyr_.inv_s2[o] > 5.991) continue;
                            const int d = hamming(c.desc, kf->f->d(j));
                            if (d < best) best = d, bi = j;
                        }
                        if (bi >= 0 && best <= th_low) c.obs.push_back({kf, bi});
                    }
                }
            }
        }
        if ((int)c.obs.size() >= p_.map_tier_min_obs) {
            bool all_ok = true;
            for (const auto &o : c.obs) {
                const Vec3 Xo = o.first->T_cw * c.X;
                const int oc = o.first->f->kps[o.second].octave;
                if (Xo.z() <= 0.0 || (cam_.project(Xo) - o.first->f->kpu[o.second]).squaredNorm() * pyr_.inv_s2[oc] > 5.991) {
                    all_ok = false;
                    break;
                }
            }
            if (all_ok) {
                MapPoint *mp = map_.new_point(c.X, c.obs.front().first);
                for (const auto &o : c.obs) {
                    map_.add_obs(mp, o.first, o.second);
                    map_.add_descriptor(mp, o.first, o.second, pyr_);
                }
                map_.update_normal_depth(mp, pyr_);
                recent_mps_.push_back(mp);
                n_tier_promoted_++;
                continue;
            }
        }
        keep.push_back(std::move(c));
    }
    cands_.swap(keep);
}

int System::create_points(KeyFrame *kf)
{
    int n_new = 0;
    // depth of the points this keyframe already tracks (reference for the new ones)
    std::vector<double> z_old, z_new;
    for (auto *p : kf->mps)
        if (p && !p->bad && !p->bearing_only) z_old.push_back((kf->T_cw * p->X).z());
    // short baselines give depth-biased points (scale shrink, M1 report); they are accepted only
    // when the map is running out of points, where losing tracking is the worse failure
    const bool starved = (int)z_old.size() < p_.tri_starve_points;
    const double min_baseline = starved ? std::min(p_.tri_min_baseline, p_.tri_min_baseline_starved) : p_.tri_min_baseline;
    out_->value("tri_starved", starved ? 1 : 0);
    const double cos_min = std::cos(p_.tri_min_parallax_deg * M_PI / 180.0);
    const Vec3 O1 = kf->T_cw.center();
    for (KeyFrame *nb : kf->best_covis(p_.tri_neighbors)) {
        if (nb->bad) continue;
        if ((p_.track_wheel_bridge_fix & 1) && kf->wb_bootstrap && nb->wb_bootstrap) continue;
        const Vec3 O2 = nb->T_cw.center();
        if ((O2 - O1).norm() / nb->median_depth() < min_baseline) continue;
        std::vector<std::pair<int, int>> m;
        matcher_.search_triangulation(*kf, *nb, &m);
        for (auto &pr : m) {
            const int i = pr.first, j = pr.second;
            if (kf->mps[i] || nb->mps[j]) continue;
            if (p_.track_dyn_mask && (bg_ctx_ ? bg_dyn_grid_ : dyn_grid_)[dyn_cell(kf->f->kps[i].pt)] > 0) continue;
            const Vec2 x1 = cam_.normalize(kf->f->kpu[i]), x2 = cam_.normalize(nb->f->kpu[j]);
            if (p_.tri_rot_comp_px > 0.0) {
                const Vec3 r_rot = kf->T_cw.R * (nb->T_cw.R.transpose() * Vec3(x2.x(), x2.y(), 1.0));
                if (r_rot.z() > 1e-6 && (kf->f->kpu[i] - cam_.project(r_rot)).norm() < p_.tri_rot_comp_px) continue;
            }
            const Vec3 r1 = kf->T_cw.R.transpose() * Vec3(x1.x(), x1.y(), 1.0), r2 = nb->T_cw.R.transpose() * Vec3(x2.x(), x2.y(), 1.0);
            const double cpar = r1.dot(r2) / (r1.norm() * r2.norm());
            if (cpar > cos_min) {
                if (p_.tri_bearing_only) {
                    const int o1 = kf->f->kps[i].octave, o2 = nb->f->kps[j].octave;
                    if (std::abs(o1 - o2) <= 1) {
                        const Vec3 dw = (r1.normalized() + r2.normalized()).normalized();
                        const Vec3 X1 = kf->T_cw.R * dw, X2 = nb->T_cw.R * dw;
                        if (X1.z() > 1e-6 && X2.z() > 1e-6 &&
                            (cam_.project(X1) - kf->f->kpu[i]).squaredNorm() * pyr_.inv_s2[o1] <= 5.991 &&
                            (cam_.project(X2) - nb->f->kpu[j]).squaredNorm() * pyr_.inv_s2[o2] <= 5.991) {
                            MapPoint *mp = map_.new_point(dw, kf);
                            mp->bearing_only = true;
                            map_.add_obs(mp, kf, i);
                            map_.add_obs(mp, nb, j);
                            map_.add_descriptor(mp, kf, i, pyr_);
                            map_.add_descriptor(mp, nb, j, pyr_);
                            map_.update_normal_depth(mp, pyr_);
                            recent_mps_.push_back(mp);
                            n_bo_created_++;
                        }
                    }
                }
                continue;
            }
            Vec3 X;
            if (!triangulate(x1, kf->T_cw, x2, nb->T_cw, &X)) continue;
            if (vi_done_ && p_.tri_floor_z > 0.0 && X.z() < O1.z() - p_.tri_floor_z) continue;
            if (vi_done_ && p_.floor_filter) {
                const double hc = effective_floor_height();
                if (hc > 0.0 && is_below_floor(X, O1, hc)) continue;
            }
            const Vec3 X1 = kf->T_cw * X, X2 = nb->T_cw * X;
            if (X1.z() <= 0 || X2.z() <= 0) continue;
            const int o1 = kf->f->kps[i].octave, o2 = nb->f->kps[j].octave;
            if ((cam_.project(X1) - kf->f->kpu[i]).squaredNorm() * pyr_.inv_s2[o1] > 5.991) continue;
            if ((cam_.project(X2) - nb->f->kpu[j]).squaredNorm() * pyr_.inv_s2[o2] > 5.991) continue;
            const double d1 = (X - O1).norm(), d2 = (X - O2).norm();
            if (d1 <= 0 || d2 <= 0) continue;
            const double rd = d2 / d1, ro = pyr_.s[o1] / pyr_.s[o2], rf = 1.5 * p_.orb.scale;
            if (rd * rf < ro || rd > ro * rf) continue;
            if (p_.map_two_tier && map_.n_keyframes() > 3) {
                PointCand pc;
                pc.X = X;
                pc.ref = kf;
                pc.first_kf = kf->id;
                pc.obs.push_back({kf, i});
                pc.obs.push_back({nb, j});
                std::memcpy(pc.desc, kf->f->d(i), 32);
                pc.ref_oct = o1;
                pc.normal = ((X - O1).normalized() + (X - O2).normalized()).normalized();
                const int lvl = kf->f->single_level ? (int)pyr_.s.size() / 2 : o1;
                pc.max_dist = d1 * pyr_.s[lvl];
                pc.min_dist = pc.max_dist / pyr_.s.back();
                cands_.push_back(std::move(pc));
                n_tier_created_++;
                z_new.push_back(X1.z());
                n_new++;
                continue;
            }
            MapPoint *mp = map_.new_point(X, kf);
            map_.add_obs(mp, kf, i);
            map_.add_obs(mp, nb, j);
            map_.add_descriptor(mp, kf, i, pyr_);
            map_.add_descriptor(mp, nb, j, pyr_);
            map_.update_normal_depth(mp, pyr_);
            recent_mps_.push_back(mp);
            z_new.push_back(X1.z());
            if (p_.diag_points)
                if (std::FILE *f = out_->aux("points.csv"))
                    std::fprintf(f, "n,%d,%ld,%.9f,%.9f,%.7f,%.7f,%.7f,%.7f,%.6f,%.6f,%.6f,%d,%d,%d\n", map_no_, mp->id, kf->t, nb->t,
                                 x1.x(), x1.y(), x2.x(), x2.y(), X1.z(), (O2 - O1).norm(), nb->median_depth(), starved ? 1 : 0, o1, o2);
            n_new++;
        }
    }
    // diagnosis: new points nearer than the tracked ones hint at the near-depth bias of false
    // matches (vio_test considerations 1); near = closer than half the tracked median
    if (!z_old.empty() && !z_new.empty()) {
        auto med = [](std::vector<double> v) {
            std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
            return v[v.size() / 2];
        };
        const double mo = med(z_old), mn = med(z_new);
        int near = 0;
        for (double z : z_new) near += z < 0.5 * mo;
        out_->value("new_depth_ratio", mn / mo);
        out_->value("new_near_frac", (double)near / z_new.size());
    }
    return n_new;
}

void System::fuse_neighbors(KeyFrame *kf)
{
    std::vector<KeyFrame *> targets;
    for (KeyFrame *k : kf->best_covis(p_.tri_neighbors)) {
        if (k->bad || k->fuse_for == kf->id) continue;
        k->fuse_for = kf->id;
        targets.push_back(k);
    }
    const size_t cap = p_.fuse_max_targets > 0 ? (size_t)p_.fuse_max_targets : SIZE_MAX;
    if (targets.size() > cap) targets.resize(cap);
    const size_t n1_used = targets.size();
    const Vec3 z_kf = kf->T_cw.R.row(2).transpose();
    if (p_.fuse_second_nbrs > 0) {
        for (size_t i = 0; i < n1_used; i++)
            for (KeyFrame *k2 : targets[i]->best_covis(p_.fuse_second_nbrs))
                if (targets.size() < cap && !k2->bad && k2 != kf && k2->fuse_for != kf->id) {
                    if (p_.fuse_min_cos > -1.0) {
                        const Vec3 z_k2 = k2->T_cw.R.row(2).transpose();
                        if (z_kf.dot(z_k2) < p_.fuse_min_cos) continue;
                    }
                    k2->fuse_for = kf->id;
                    targets.push_back(k2);
                }
    }
    std::vector<MapPoint *> kf_pts;
    kf_pts.reserve(kf->mps.size());
    for (MapPoint *p : kf->mps)
        if (p && !p->bad) kf_pts.push_back(p);
    const size_t dir1_n = p_.fuse_asym ? n1_used : targets.size();
    for (size_t i = 0; i < dir1_n; i++) matcher_.fuse(map_, targets[i], kf_pts, 3.0);
    for (MapPoint *p : kf->mps)
        if (p && !p->bad) p->fuse_for = kf->id;
    std::vector<MapPoint *> cand;
    for (KeyFrame *t : targets)
        for (MapPoint *p : t->mps)
            if (p && !p->bad && p->fuse_for != kf->id) {
                p->fuse_for = kf->id;
                cand.push_back(p);
            }
    std::sort(cand.begin(), cand.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });
    matcher_.fuse(map_, kf, cand, 3.0);
    for (MapPoint *p : kf->mps)
        if (p && !p->bad) map_.update_normal_depth(p, pyr_);
    std::vector<KeyFrame *> covis_kfs;
    covis_kfs.reserve(targets.size() + 1);
    covis_kfs.push_back(kf);
    for (KeyFrame *t : targets) covis_kfs.push_back(t);
    map_.update_covis_batch(covis_kfs);
}

double System::effective_floor_height() const
{
    if (p_.floor_cam_height > 0.0) return p_.floor_cam_height;
    if (has_wheel_) {
        const double hz = (T_bi_ * cam_.T_bc).t.z();
        if (hz > 0.0) return hz;
    }
    return 0.0;
}

bool System::is_below_floor(const Vec3 &X, const Vec3 &O_cam, double hc) const
{
    const double dx = X.x() - O_cam.x(), dy = X.y() - O_cam.y();
    const double r_horiz = std::sqrt(dx * dx + dy * dy);
    const double m_eff = std::max(p_.floor_margin, 0.35 * hc + 0.07 * r_horiz);
    return X.z() < O_cam.z() - (hc + m_eff);
}

void System::cull_keyframes(KeyFrame *kf)
{
    // Time-ordered live KFs after VI alignment: a cull that leaves its previous and next live KFs
    // more than vi.ba_max_dt apart drops their IMU factor (counted), and kfcull.cell_keep_dt > 0
    // skips culls that would open a gap above that value (ORB-SLAM3 inertial culling rule).
    std::vector<KeyFrame *> by_t;
    std::vector<int> t_pos;
    if (vi_done_) {
        long max_id = 0;
        for (KeyFrame *k : map_.keyframes())
            if (!k->bad) {
                by_t.push_back(k);
                if (k->id > max_id) max_id = k->id;
            }
        std::sort(by_t.begin(), by_t.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->t < b->t; });
        t_pos.assign((size_t)(max_id + 1), -1);
        for (size_t i = 0; i < by_t.size(); i++) t_pos[(size_t)by_t[i]->id] = (int)i;
    }
    auto get_tpos = [&](const KeyFrame *k) -> int {
        const size_t id = (size_t)k->id;
        return id < t_pos.size() ? t_pos[id] : -1;
    };
    auto temporal_neighbors = [&](const KeyFrame *k) -> std::pair<KeyFrame *, KeyFrame *> {
        const int pos = get_tpos(k);
        if (pos < 0) return {nullptr, nullptr};
        KeyFrame *pv = nullptr, *nx = nullptr;
        for (size_t j = (size_t)pos; j-- > 0;)
            if (!by_t[j]->bad) { pv = by_t[j]; break; }
        for (size_t j = (size_t)pos + 1; j < by_t.size(); j++)
            if (!by_t[j]->bad) { nx = by_t[j]; break; }
        return {pv, nx};
    };
    auto gap_if_culled = [](const KeyFrame *k, const KeyFrame *prev, const KeyFrame *next) {
        return prev && next && !k->imu_break && !next->imu_break ? next->t - prev->t : 0.0;
    };
    auto cull = [&](KeyFrame *k, const KeyFrame *prev, KeyFrame *next) {
        if (p_.vi_ba_cull_bridge_s > 0 && prev && next) next->compose_imu_link(*prev, *k);
        map_.set_bad(k);
    };
    const bool keep_dt = vi_done_ && p_.kf_cell_keep_dt > 0.0;
    const bool keep_active = vi_done_ && p_.kf_active_keep_dt > 0.0;
    const int active_kfs = p_.kf_active_kfs > 0 ? p_.kf_active_kfs
                         : (p_.vi_ba_temporal_kfs > 0 ? p_.vi_ba_temporal_kfs + 2 : p_.ba.max_free + 2);
    std::vector<KeyFrame *> red_cands(kf->ordered);
    if (p_.kf_red_oldest_first)
        std::sort(red_cands.begin(), red_cands.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->id < b->id; });
    for (KeyFrame *k : red_cands) {
        if (k->bad || k->id == 0 || k == kf) continue;
        int n = 0, non_red = 0;
        for (int i = 0; i < (int)k->mps.size(); i++) {
            MapPoint *p = k->mps[i];
            if (!p || p->bad) continue;
            n++;
            if ((int)p->obs.size() <= 3) non_red++;
        }
        if (n == 0) continue;
        const double red_thr = p_.kf_redundant * n;
        if ((n - non_red) <= red_thr) continue;
        for (int i = 0; i < (int)k->mps.size(); i++) {
            MapPoint *p = k->mps[i];
            if (!p || p->bad || (int)p->obs.size() <= 3) continue;
            const int oc = k->f->kps[i].octave;
            int others = 0;
            for (auto &o : p->obs) {
                if (o.first == k) continue;
                if (o.first->f->kps[o.second].octave <= oc + 1 && ++others >= 3) break;
            }
            if (others < 3) {
                non_red++;
                if ((n - non_red) <= red_thr) break;
            }
        }
        if ((n - non_red) > red_thr) {
            const auto [prev, next] = temporal_neighbors(k);
            const double g = gap_if_culled(k, prev, next);
            if (keep_dt && g > p_.kf_cell_keep_dt) {
                n_red_kept_dt_++;
                continue;
            }
            if (keep_active) {
                const int pos = get_tpos(k);
                int live_after = 0;
                if (pos >= 0) {
                    for (size_t j = (size_t)pos + 1; j < by_t.size(); j++)
                        if (!by_t[j]->bad && ++live_after > active_kfs) break;
                }
                const double g_active = prev && next && !next->imu_break ? next->t - prev->t : 0.0;
                if (live_after <= active_kfs && (g_active > p_.kf_active_keep_dt || k->imu_break)) {
                    n_red_kept_active_++;
                    continue;
                }
            }
            if (g > p_.vi_ba_max_dt) {
                n_cull_gap_red_++;
                const int pos = get_tpos(k);
                int live_after = 0;
                if (pos >= 0) {
                    for (size_t j = (size_t)pos + 1; j < by_t.size(); j++)
                        if (!by_t[j]->bad && ++live_after > p_.ba.max_free) break;
                }
                if (live_after <= p_.ba.max_free) n_cull_gap_red_recent_++;
                else n_cull_gap_red_old_++;
                if (kf->t - k->t < 5.0) n_cull_gap_red_age5_++;
                else n_cull_gap_red_agege5_++;
            }
            if (ref_kf_ == k) ref_kf_ = kf;
            cull(k, prev, next);
        }
    }
    // Area-based KF budget: cap KFs per (floor_x, floor_y, yaw) cell after VI alignment
    // so total map size scales O(Area) rather than O(Time) in repeated visits.
    if (vi_done_ && p_.kf_cell_m > 0.0 && p_.kf_cell_max > 0) {
        const std::vector<KeyFrame *> all = map_.keyframes();
        const int protect_recent = p_.ba.max_free + 5;
        if ((int)all.size() > protect_recent + 2) {
            const long min_protect_id = all[all.size() - (size_t)protect_recent]->id;
            const long first_id = all.front()->id;
            const int n_yaw = std::max(1, (int)std::lround(360.0 / p_.kf_cell_yaw_deg));
            std::map<std::tuple<int, int, int>, std::vector<KeyFrame *>> cells;
            for (KeyFrame *k : all) {
                if (k->bad) continue;
                const SE3 Twb = k->T_cw.inv() * cam_.T_bc.inv();
                const int gx = (int)std::floor(Twb.t.x() / p_.kf_cell_m);
                const int gy = (int)std::floor(Twb.t.y() / p_.kf_cell_m);
                double yaw_deg = std::atan2(Twb.R(1, 0) - Twb.R(0, 1), Twb.R(0, 0) + Twb.R(1, 1)) * 180.0 / M_PI;
                if (yaw_deg < 0.0) yaw_deg += 360.0;
                const int gyaw = std::min(n_yaw - 1, (int)(yaw_deg * n_yaw / 360.0));
                cells[{gx, gy, gyaw}].push_back(k);
            }
            for (auto &kv : cells) {
                auto &vec = kv.second;
                if ((int)vec.size() <= p_.kf_cell_max) continue;
                std::vector<std::pair<int, KeyFrame *>> cands;
                for (KeyFrame *k : vec) {
                    if (k->bad || k->id == 0 || k->id == first_id || k->id >= min_protect_id ||
                        k == kf || k == ref_kf_ || k == last_kf_)
                        continue;
                    if (p_.kf_cell_protect && (k->loop_anchor || kf->covis.count(k) > 0)) continue;
                    cands.push_back({k->n_tracked(2), k});
                }
                std::sort(cands.begin(), cands.end(), [](const auto &a, const auto &b) {
                    return a.first != b.first ? a.first < b.first : a.second->id < b.second->id;
                });
                int excess = (int)vec.size() - p_.kf_cell_max;
                for (size_t i = 0; i < cands.size() && excess > 0; i++) {
                    KeyFrame *k = cands[i].second;
                    const auto [prev, next] = temporal_neighbors(k);
                    const double g = gap_if_culled(k, prev, next);
                    if (keep_dt && g > p_.kf_cell_keep_dt) {
                        cell_kept_dt_ids_.insert(cands[i].second->id);
                        continue;
                    }
                    if (g > p_.vi_ba_max_dt) n_cull_gap_cell_++;
                    cull(k, prev, next);
                    n_cell_culled_++;
                    excess--;
                }
            }
        }
    }
}

}  // namespace ls
