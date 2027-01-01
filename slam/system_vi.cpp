#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <cstdio>
#include <map>
#include <stdexcept>

#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ls {

// vi.init (M3 step 3b): visual-inertial alignment of the current map's keyframes once the map is
// vi.init_s old (results/M3/vi_init.md: 4 s windows, gravity 1-2 deg, scale p50 ~4.5 %), then
// optional diagnostic re-alignments (vi.check_s) that only log the scale the IMU now sees.
void System::vi_step()
{
    const std::vector<KeyFrame *> all = map_.keyframes();
    if (all.empty()) return;
    double imu_t0 = 0.0;
    {
        std::lock_guard<std::mutex> ilk(imu_mtx_);
        if (vi_imu_.empty()) return;
        imu_t0 = vi_imu_.front().t;
    }
    const double t_now = bg_ctx_ ? bg_kf_t_ : cur_.t;
    const bool check = vi_done_;
    const bool st_fast_init = !check && metric_depth_scale_known() && p_.vi_stereo_init_s > 0.0;
    const double init_s_eff = st_fast_init ? p_.vi_stereo_init_s : p_.vi_init_s;
    const int min_kfs_eff = st_fast_init ? std::min(p_.vi_min_kfs, 5) : p_.vi_min_kfs;
    if (!check && (int)all.size() < min_kfs_eff) return;
    const bool sig_mode = !check && p_.vi_init_sig > 0;
    const double map_age = t_now - all.front()->t;
    if (!check && !p_.vi_init_excite && !sig_mode && map_age < init_s_eff) return;
    if (check && (p_.vi_check_s <= 0 || t_now < vi_next_check_)) return;
    std::vector<KeyFrame *> kfs;
    const double check_from = !check ? 0.0
                              : vi_prov_ ? std::max(vi_prov_t0_, vi_check_after_t_)
                                         : std::max(t_now - p_.vi_check_window, vi_check_after_t_);
    for (KeyFrame *k : all)
        if ((!check || k->t >= check_from) && k->t >= imu_t0) kfs.push_back(k);
    if (p_.submap_max_count > 0)
        std::sort(kfs.begin(), kfs.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->t < b->t; });
    if (check && vi_prov_ && (int)kfs.size() > p_.vi_scale_prov_kfs) {
        // cumulative window: evenly subsampled, first and last kept
        std::vector<KeyFrame *> sub;
        const int m = p_.vi_scale_prov_kfs;
        for (int i = 0; i < m; i++) sub.push_back(kfs[(size_t)((double)i * (kfs.size() - 1) / (m - 1) + 0.5)]);
        kfs.swap(sub);
    } else if (check && !vi_prov_ && p_.vi_check_max_kfs > 0 && (int)kfs.size() > p_.vi_check_max_kfs) {
        // cap dense JacobiSVD cost in high-KF-rate flights while preserving the full window span
        std::vector<KeyFrame *> sub;
        const int m = std::max(std::max(3, p_.vi_min_kfs), p_.vi_check_max_kfs);
        if ((int)kfs.size() > m) {
            sub.reserve((size_t)m);
            for (int i = 0; i < m; i++) sub.push_back(kfs[(size_t)((double)i * (kfs.size() - 1) / (m - 1) + 0.5)]);
            kfs.swap(sub);
        }
    }
    if ((int)kfs.size() < min_kfs_eff) return;
    const double eff_span = kfs.back()->t - kfs.front()->t;
    if (!check && p_.vi_init_guard && eff_span < init_s_eff) return;
    if (sig_mode && eff_span < p_.vi_init_sig_min_s) return;
    // vi.init_excite only opens an early attempt; from vi.init_s of map age on the default path runs
    // (no excitation gate, no rejection), so a never-excited or always-rejected window cannot stall
    const bool early = !check && !sig_mode && p_.vi_init_excite && map_age < init_s_eff;
    if (early && eff_span < p_.vi_init_excite_min_s) return;
    double ex_acc = 0.0, ex_par = 0.0;
    if (early) {
        // IMU: spread of the mean acceleration over keyframe intervals (VINS-Mono style); a still
        // or constant-velocity window has ~0 and leaves scale and gravity unobservable
        std::vector<Vec3> am;
        {
            std::lock_guard<std::mutex> ilk(imu_mtx_);
            size_t j = 0;
            for (size_t i = 1; i < kfs.size(); i++) {
                Vec3 s = Vec3::Zero();
                int n = 0;
                while (j < vi_imu_.size() && vi_imu_[j].t < kfs[i - 1]->t) j++;
                for (size_t q = j; q < vi_imu_.size() && vi_imu_[q].t < kfs[i]->t; q++)
                    s += Vec3(vi_imu_[q].acc[0], vi_imu_[q].acc[1], vi_imu_[q].acc[2]), n++;
                if (n > 0) am.push_back(s / n);
            }
        }
        if (am.size() >= 2) {
            Vec3 mean = Vec3::Zero();
            for (const Vec3 &a : am) mean += a;
            mean /= (double)am.size();
            double v = 0.0;
            for (const Vec3 &a : am) v += (a - mean).squaredNorm();
            ex_acc = std::sqrt(v / (double)(am.size() - 1));
        }
        // vision: median ray parallax of points shared by the first keyframe and a later one
        KeyFrame *k0 = kfs.front();
        const Vec3 c0 = k0->T_cw.center();
        std::vector<double> ang;
        for (size_t i = 1; i < kfs.size(); i++) {
            const Vec3 ci = kfs[i]->T_cw.center();
            ang.clear();
            for (MapPoint *p : k0->mps) {
                if (!p || p->bad || p->bearing_only || !p->obs.count(kfs[i])) continue;
                const Vec3 r0 = (p->X - c0).normalized(), ri = (p->X - ci).normalized();
                ang.push_back(std::acos(std::max(-1.0, std::min(1.0, r0.dot(ri)))));
            }
            if (ang.size() < 20) continue;
            std::nth_element(ang.begin(), ang.begin() + ang.size() / 2, ang.end());
            ex_par = std::max(ex_par, ang[ang.size() / 2] * 180.0 / M_PI);
        }
        if (ex_acc < p_.vi_init_min_acc || ex_par < p_.vi_init_min_par_deg) {
            if (t_now - vi_ex_log_t_ >= 1.0) {
                vi_ex_log_t_ = t_now;
                out_->event("vi init waiting at %.6f: %zu keyframes over %.1f s, acc std %.3f m/s2, parallax %.2f deg\n",
                            t_now, kfs.size(), eff_span, ex_acc, ex_par);
            }
            return;
        }
        out_->event("vi init excitation at %.6f: %zu keyframes over %.1f s, acc std %.3f m/s2, parallax %.2f deg\n",
                    t_now, kfs.size(), eff_span, ex_acc, ex_par);
    }
    std::vector<ViInitKf> in;
    for (KeyFrame *k : kfs) in.push_back({k->t, k->T_cw});
    ViInitOptions o;
    o.max_g_ratio_err = p_.vi_max_g_ratio_err;
    o.ba_prior_sigma = p_.vi_init_ba_prior;
    o.estimate_ba = check && p_.vi_check_ba;
    o.map_refine = !check && p_.vi_init_map_ba > 0;
    o.map_fix_ba = !check && (p_.vi_init_map_ba == 2);
    o.map_hybrid = !check && (p_.vi_init_map_ba == 3);
    o.map_min_cond = p_.vi_init_map_ba_min_cond;
    o.map_ba_sigma = p_.vi_init_map_ba_sigma;
    o.map_huber = p_.vi_init_map_huber;
    if (check && p_.vi_check_map_ba > 0) {
        o.check_map = true;
        o.map_fix_ba = !p_.vi_check_ba;
        // Median Local VI-BA biases over the check window as MAP prior center
        std::vector<double> bax, bay, baz, bgx, bgy, bgz;
        for (const KeyFrame *k : kfs) {
            if (!k->has_imu) continue;
            bax.push_back(k->ba.x()), bay.push_back(k->ba.y()), baz.push_back(k->ba.z());
            bgx.push_back(k->bg.x()), bgy.push_back(k->bg.y()), bgz.push_back(k->bg.z());
        }
        auto med_v = [](std::vector<double> &v) {
            if (v.empty()) return 0.0;
            std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
            return v[v.size() / 2];
        };
        if (p_.vi_check_map_ba == 1 && !bax.empty()) o.ba0 = Vec3(med_v(bax), med_v(bay), med_v(baz));
        else o.ba0 = Vec3::Zero();
        o.bg0 = !bgx.empty() ? Vec3(med_v(bgx), med_v(bgy), med_v(bgz)) : gyro_bias_;
    }
    if (metric_depth_scale_known()) o.scale_known = true, o.scale0 = 1.0;
    bool used_static = false;
    if (!check && p_.vi_static && vi_static_end_ - vi_static_ref_ >= p_.vi_static_min_s &&
        all.front()->t >= vi_static_ref_ - 1e-6 && all.front()->t <= vi_static_end_ + 1e-6) {
        Vec3 am = Vec3::Zero(), gm = Vec3::Zero();
        int m = 0;
        std::unique_lock<std::mutex> ilk(imu_mtx_);
        for (const auto &q : vi_imu_)
            if (q.t >= vi_static_ref_ && q.t <= vi_static_end_) am += Vec3(q.acc[0], q.acc[1], q.acc[2]), gm += Vec3(q.gyr[0], q.gyr[1], q.gyr[2]), m++;
        ilk.unlock();
        if (m > 20) {
            const Mat3 R_wb0 = (all.front()->T_cw.inv() * cam_.T_bc.inv()).R;  // reference keyframe = still pose
            o.g_known = o.bg_known = true;
            o.G_known = R_wb0 * (am / m);
            o.bg0 = gm / m;
            used_static = true;
        }
    }
    auto wheel_window_scale = [&](const std::vector<KeyFrame *> &wkfs, const Vec3 &bg_ref,
                                  int *n_pairs, double *sum_w, bool use_check_min = false) -> double {
        *n_pairs = 0;
        *sum_w = 0.0;
        if (!(p_.wheel_enable && has_wheel_) || wkfs.size() < 2) return 0.0;
        std::vector<OdomSample> obuf;
        std::vector<ImuSample> ibuf;
        {
            std::lock_guard<std::mutex> olk(imu_mtx_);
            obuf.assign(odom_buf_.begin(), odom_buf_.end());
            ibuf.assign(vi_imu_.begin(), vi_imu_.end());
        }
        if (ibuf.size() < 2 || obuf.size() < 2) return 0.0;
        std::vector<double> ratios;
        double sw = 0.0;
        const bool long_chord = use_check_min && p_.wheel_check_min_m > 0.0;
        const int max_step = long_chord ? 4 : 2;
        const double min_dw = long_chord ? p_.wheel_check_min_m : 0.03;
        for (int step = 1; step <= max_step; step++) {
            for (size_t i = 0; i + step < wkfs.size(); i++) {
                if (long_chord && wkfs[i + step]->t - wkfs[i]->t > 3.0) continue;
                Mat3 dRw;
                Vec3 dpw;
                double dist = 0.0, max_dw = 0.0, mean_dw = 0.0;
                const Vec3 bgi = wkfs[i]->has_imu ? wkfs[i]->bg : bg_ref;
                if (!wheel_gyro_delta(ibuf, obuf, wkfs[i]->t, wkfs[i + step]->t, bgi, T_bi_, wheel_scale_,
                                      &dRw, &dpw, &dist, &max_dw, &mean_dw))
                    continue;
                if (p_.wheel_slip_w > 0.0 && mean_dw > p_.wheel_slip_w) continue;
                const double dw_norm = dpw.norm();
                const Vec3 pi = (wkfs[i]->T_cw.inv() * cam_.T_bc.inv()).t;
                const Vec3 pj = (wkfs[i + step]->T_cw.inv() * cam_.T_bc.inv()).t;
                const double dv_norm = (pj - pi).norm();
                if (dv_norm < 1e-4) continue;
                if (step == 1 && dw_norm >= 0.03) sw += dw_norm;
                if (dw_norm < min_dw) continue;
                ratios.push_back(dw_norm / dv_norm);
            }
        }
        *n_pairs = (int)ratios.size();
        *sum_w = sw;
        if (ratios.empty()) return 0.0;
        std::nth_element(ratios.begin(), ratios.begin() + ratios.size() / 2, ratios.end());
        return ratios[ratios.size() / 2];
    };
    if (!check && !o.scale_known && p_.wheel_enable && p_.wheel_init && has_wheel_) {
        std::vector<OdomSample> obuf;
        {
            std::lock_guard<std::mutex> olk(imu_mtx_);  // the foreground appends odom_buf_
            obuf.assign(odom_buf_.begin(), odom_buf_.end());
        }
        const double t0_w = kfs.front()->t, t1_w = kfs.back()->t;
        const Vec3 p_bc = T_bi_.R * cam_.T_bc.t + T_bi_.t;  // camera position in base_link
        double l_wheel = 0.0;
        for (size_t i = 1; i < obuf.size(); i++) {
            const double ta = std::max(t0_w, obuf[i - 1].t), tb = std::min(t1_w, obuf[i].t);
            if (tb <= ta || tb - ta > 0.3) continue;
            const double vx = 0.5 * (obuf[i - 1].vx + obuf[i].vx);
            const double wz = 0.5 * (obuf[i - 1].wz + obuf[i].wz);
            const Vec3 vc(wheel_scale_ * vx - wz * p_bc.y(), wz * p_bc.x(), 0.0);
            l_wheel += vc.norm() * (tb - ta);
        }
        double l_vis = 0.0;
        for (size_t i = 1; i < kfs.size(); i++)
            l_vis += (kfs[i]->T_cw.center() - kfs[i - 1]->T_cw.center()).norm();
        const double s_legacy = (l_wheel >= 0.25 && l_vis > 1e-4) ? (l_wheel / l_vis) : 0.0;
        if (p_.wheel_init_robust) {
            const Vec3 bg0 = (p_.vi_reset_carry && carry_valid_) ? carry_bg_ : Vec3::Zero();
            int n_pairs = 0;
            double sum_w = 0.0;
            const double s_rob = wheel_window_scale(kfs, bg0, &n_pairs, &sum_w);
            if (n_pairs >= 2 && s_rob > 0.0 && (sum_w >= 0.25 || l_wheel >= 0.25)) {
                o.scale_known = true;
                o.scale0 = s_rob;
                out_->event("wheel init robust at %.6f: %d pairs, scale0 %.4f (legacy %.4f)\n",
                            t_now, n_pairs, o.scale0, s_legacy);
            }
        }
        if (!o.scale_known && s_legacy > 0.0) {
            o.scale_known = true;
            o.scale0 = s_legacy;
        }
    }
    if (!check && !o.scale_known && p_.lidar2d_enable && p_.lidar2d_init_scale && has_lidar2d_) {
        std::vector<std::pair<double, double>> lpath;
        {
            std::lock_guard<std::mutex> ilk(imu_mtx_);
            lpath = lidar_init_path_;
        }
        if (lpath.size() >= 2) {
            const double t0_l = kfs.front()->t, t1_l = kfs.back()->t;
            auto dist_at = [&](double tq) {
                auto it = std::lower_bound(lpath.begin(), lpath.end(), tq,
                                           [](const auto &a, double x) { return a.first < x; });
                if (it == lpath.begin()) return it->second;
                if (it == lpath.end()) return lpath.back().second;
                const auto &p0 = *(it - 1), &p1 = *it;
                const double dt = p1.first - p0.first;
                const double alpha = dt > 1e-6 ? (tq - p0.first) / dt : 0.0;
                return p0.second + alpha * (p1.second - p0.second);
            };
            const double l_lidar = dist_at(t1_l) - dist_at(t0_l);
            double l_vis = 0.0;
            for (size_t i = 1; i < kfs.size(); i++)
                l_vis += (kfs[i]->T_cw.center() - kfs[i - 1]->T_cw.center()).norm();
            if (l_lidar >= 0.25 && l_vis > 1e-4) {
                o.scale_known = true;
                o.scale0 = l_lidar / l_vis;
            }
        }
    }
    if (!check && p_.vi_init_guard && !used_static && !o.scale_known && kfs.size() >= 2 &&
        (kfs[1]->t - kfs[0]->t > 1.0) && (kfs.back()->t - kfs[1]->t < std::min(p_.vi_init_s, 2.0)))
        return;
    // Keep the original wheel/stereo timing and honor the HW metric map's short window.
    if (sig_mode && o.scale_known && map_age < (depth_metric_map_ ? init_s_eff : p_.vi_init_s)) return;
    const std::vector<ImuSample> imu = vi_imu_to(t_now);
    bool used_carry = false;
    double carry_age = 0.0;
    if (!check && !used_static && p_.vi_reset_carry && carry_valid_) {
        const double age = kfs.front()->t - carry_t_;
        if (age >= 0.0 && age <= p_.vi_reset_carry_max_s) {
            o.bg0 = carry_bg_;
            if (p_.vi_reset_carry_bg_sigma > 0.0) {
                o.bg_known = false;
                o.bg_prior_sigma = p_.vi_reset_carry_bg_sigma;
            } else {
                o.bg_known = true;
            }
            used_carry = true;
            carry_age = age;
        }
    }
    const auto t0 = std::chrono::steady_clock::now();
    const ViInitResult r = vi_init_align(in, cam_.T_bc, imu, o);
    out_->value("vi_ms", ms_since(t0));
    if (check) {
        vi_next_check_ = t_now + p_.vi_check_s;
        // gravity direction against the aligned world's +z
        const double dg = r.status == 0 ? std::acos(std::min(1.0, r.G.normalized().z())) * 180.0 / M_PI : -1.0;
        out_->event("vi check at %.6f: status %d, %zu keyframes over %.1f s, scale %.4f, gravity %.2f deg, g ratio %.3f, ba %.3f %.3f %.3f, scale sig %.4f%s\n",
                    t_now, r.status, kfs.size(), kfs.back()->t - kfs.front()->t, r.scale, dg, r.g_ratio, r.ba.x(), r.ba.y(), r.ba.z(),
                    r.scale > 0 ? r.scale_sig / r.scale : -1.0, vi_prov_ ? ", provisional" : "");
        // submap.merge_scale_ok: the map scale is confirmed once a check sees it (vi.realign_min in
        // log, gravity < vi.realign_grav); a re-alignment (vi_apply) clears it again; 2: the latest
        // check decides (one agreeing check among wandering ones is not a confirmation)
        {
            const bool ok = r.status == 0 && dg < p_.vi_realign_grav && r.scale > 0 && std::abs(std::log(r.scale)) < p_.vi_realign_min;
            if (ok || p_.submap_merge_scale_ok >= 2) vi_scale_ok_ = ok;
        }
        if (vi_prov_) {
            // vi.scale_prov: the cumulative alignment refines the scale; a jump is convergence, not a
            // failure. One check alone is not trusted (its sigma is optimistic): consecutive checks
            // must agree before the map is re-aligned or the scale confirmed
            const bool good = r.status == 0 && dg < p_.vi_realign_grav;
            const double abs_s = good ? vi_prov_acc_ * r.scale : 0.0;
            const bool agree = good && vi_prov_prev_ > 0 && std::abs(std::log(abs_s / vi_prov_prev_)) < p_.vi_scale_prov_agree;
            vi_prov_prev_ = abs_s;
            if (agree && std::abs(std::log(r.scale)) > p_.vi_scale_prov_agree) {
                vi_prov_acc_ *= r.scale;
                vi_apply(r, kfs, "vi prov realign");
            }
            const bool span_ok = kfs.back()->t - kfs.front()->t >= p_.vi_scale_prov_min_s;
            if ((agree && span_ok) || t_now - vi_prov_since_ > p_.vi_scale_prov_max_s) {
                vi_prov_ = false;
                out_->event("vi scale confirmed at %.6f: %s, scale %.4f of the initial\n", t_now, agree && span_ok ? "converged" : "timeout", vi_prov_acc_);
            }
            vi_last_check_ = 0, vi_prev_check_ = 0;
            return;
        }
        const double prev_raw = vi_last_check_;
        const double prev_w = vi_last_wcheck_;
        const bool sig_ra_ok = p_.vi_realign_max_sig <= 0.0 || (r.scale > 0.0 && r.scale_sig / r.scale <= p_.vi_realign_max_sig);
        const bool ba_ra_ok = p_.vi_realign_max_ba <= 0.0 || r.ba.norm() <= p_.vi_realign_max_ba;
        if (r.status == 0 && !sig_ra_ok)
            out_->event("vi realign low-obs ignored at %.6f (scale %.4f, rel_sig %.4f > %.4f)\n",
                        t_now, r.scale, r.scale > 0.0 ? r.scale_sig / r.scale : 1e9, p_.vi_realign_max_sig);
        vi_last_check_ = (r.status == 0 && dg < p_.vi_realign_grav && sig_ra_ok && ba_ra_ok) ? r.scale : 0;
        double w_scale_chk = 0.0;
        int w_pairs_chk = 0;
        double w_sum_chk = 0.0;
        if (p_.wheel_realign_mode > 0 && p_.wheel_enable && has_wheel_) {
            w_scale_chk = wheel_window_scale(kfs, gyro_bias_, &w_pairs_chk, &w_sum_chk, true);
            if (w_pairs_chk >= 4 && w_sum_chk >= 0.5 && w_scale_chk > 0.4 && w_scale_chk < 2.5) {
                vi_last_wcheck_ = w_scale_chk;
                out_->event("vi wheel check at %.6f: %d pairs, sum %.2f m, w_scale %.4f (vi %.4f)\n",
                            t_now, w_pairs_chk, w_sum_chk, w_scale_chk, r.scale);
            } else {
                vi_last_wcheck_ = 0.0;
            }
        }
        if (p_.vi_realign_local) {
            const double s_auth = (p_.wheel_realign_mode == 2 && p_.wheel_enable && has_wheel_) ? vi_last_wcheck_ : vi_last_check_;
            if (s_auth > 0.0 && std::abs(std::log(s_auth)) < p_.vi_realign_min) vi_last_ok_t_ = t_now;
        }
        if (p_.vi_gate) {
            // results/M3/vi_init.md (3c): the check scale follows the GT local scale (|log| p90 5 %),
            // its gravity does not (low excitation trades it against b_a), so gravity only screens
            char why[96] = "";
            const double rel_sig = r.scale > 0.0 ? r.scale_sig / r.scale : 1e9;
            const bool sig_ok = p_.vi_gate_max_sig <= 0.0 || (r.scale > 0.0 && rel_sig <= p_.vi_gate_max_sig);
            if (r.status == -5 && vi_prev_check_ > 0) {
                if (++vi_nonpos_streak_ >= p_.vi_gate_nonpos_consist)
                    std::snprintf(why, sizeof why, "vi scale non-positive");
                else
                    out_->event("vi gate non-positive ignored at %.6f (streak %d/%d, %zu keyframes)\n",
                                t_now, vi_nonpos_streak_, p_.vi_gate_nonpos_consist, kfs.size());
            } else {
                vi_nonpos_streak_ = 0;
                const bool wheel_chk_ok = p_.vi_gate_wheel_agree > 0.0 && vi_last_wcheck_ > 0.0 &&
                                          (p_.health_scale_hard <= 0.0 || std::abs(std::log(vi_last_wcheck_)) < p_.health_scale_hard);
                const bool wheel_ok = !wheel_chk_ok ||
                                      (r.scale > 0.0 && std::abs(std::log(r.scale / vi_last_wcheck_)) <= p_.vi_gate_wheel_agree);
                if (r.status == 0 && !sig_ok) {
                    out_->event("vi gate low-obs ignored at %.6f (scale %.4f, grav %.2f deg, rel_sig %.4f > %.4f)\n",
                                t_now, r.scale, dg, rel_sig, p_.vi_gate_max_sig);
                } else if (r.status == 0 && !wheel_ok) {
                    const double dlog = r.scale > 0.0 ? std::abs(std::log(r.scale / vi_last_wcheck_)) : 1e9;
                    out_->event("vi gate wheel-disagree ignored at %.6f (scale %.4f, w_scale %.4f, grav %.2f deg, dlog %.4f > %.4f)\n",
                                t_now, r.scale, vi_last_wcheck_, dg, dlog, p_.vi_gate_wheel_agree);
                } else if (r.status == 0 && dg < p_.vi_gate_grav) {
                    if (vi_prev_check_ > 0 && std::abs(std::log(r.scale / vi_prev_check_)) > p_.vi_gate_jump)
                        std::snprintf(why, sizeof why, "vi scale jump %.3f -> %.3f", vi_prev_check_, r.scale);
                    else if (p_.health_scale_hard > 0 && std::abs(std::log(r.scale)) > p_.health_scale_hard)
                        std::snprintf(why, sizeof why, "health scale drift %.3f", r.scale);
                    vi_prev_check_ = r.scale;
                } else if (p_.health_scale_hard > 0 && r.status == 0 && vi_prev_check_ > 0 &&
                           std::abs(std::log(r.scale / vi_prev_check_)) > p_.health_scale_hard) {
                    std::snprintf(why, sizeof why, "health hard scale jump %.3f -> %.3f", vi_prev_check_, r.scale);
                }
            }
            if (why[0]) vi_reset_ = why;
        }
        const bool realign_allowed =
            (p_.vi_realign_cool_s <= 0.0 || t_now - vi_last_realign_t_ >= p_.vi_realign_cool_s) &&
            (p_.vi_realign_max <= 0 || vi_realign_count_ < p_.vi_realign_max);
        const bool damp_on = p_.vi_realign_damp < 1.0 || p_.vi_realign_damp_rep < 1.0;
        auto damp_scale = [&](double s) -> double {
            if (!damp_on || s <= 0.0) return s;
            if (p_.vi_realign_damp_after > 0 && vi_realign_count_ < p_.vi_realign_damp_after) return s;
            double d = p_.vi_realign_damp;
            if (p_.vi_realign_damp_rep < d && vi_realign_count_ > 0 && vi_last_realign_ls_ * std::log(s) > 0.0)
                d = p_.vi_realign_damp_rep;
            return std::exp(d * std::log(s));
        };
        if (p_.vi_realign && realign_allowed && vi_reset_.empty() && p_.wheel_realign_mode == 2 && p_.wheel_enable && has_wheel_) {
            const double w_geo = (vi_last_wcheck_ > 0.0 && prev_w > 0.0) ? std::sqrt(vi_last_wcheck_ * prev_w) : 0.0;
            const bool w_min_ok = p_.vi_realign_both_min == 0 ? (vi_last_wcheck_ > 0.0 && std::abs(std::log(vi_last_wcheck_)) > p_.vi_realign_min)
                                : p_.vi_realign_both_min == 1 ? (w_geo > 0.0 && std::abs(std::log(w_geo)) > p_.vi_realign_min)
                                : (vi_last_wcheck_ > 0.0 && prev_w > 0.0 &&
                                   std::abs(std::log(vi_last_wcheck_)) > p_.vi_realign_min &&
                                   std::abs(std::log(prev_w)) > p_.vi_realign_min);
            if (vi_last_wcheck_ > 0.0 && prev_w > 0.0 &&
                std::abs(std::log(vi_last_wcheck_ / prev_w)) < p_.vi_realign_agree && w_min_ok) {
                const double w_use = p_.vi_realign_both_min > 0 ? w_geo : vi_last_wcheck_;
                const double lw = std::log(w_use);
                const double lv = vi_last_check_ > 0.0 ? std::log(vi_last_check_) : 0.0;
                const bool same_sign = (vi_last_check_ > 0.0) && (lw * lv > 0.0);
                // Allow when VI agrees within wheel.realign_agree, or both agree on a large (>= vi.realign_min) drift
                const bool vi_ok = (p_.wheel_realign_agree <= 0.0) ||
                    (same_sign && (std::abs(lw - lv) <= p_.wheel_realign_agree ||
                                   (std::abs(lw) > std::abs(lv) && std::abs(lv) >= p_.vi_realign_min)));
                if (!vi_ok) {
                    out_->event("vi wheel realign guarded at %.6f: w_scale %.4f vs vi %.4f\n",
                                t_now, w_use, vi_last_check_);
                } else {
                    ViInitOptions ow = o;
                    ow.check_map = false;
                    ow.scale_known = true, ow.scale0 = damp_scale(w_use);
                    ow.g_known = true, ow.G_known = Vec3::UnitZ();
                    const ViInitResult rw = vi_init_align(in, cam_.T_bc, imu, ow);
                    if (rw.status == 0) {
                        vi_apply(rw, kfs, "vi realign");
                        vi_last_realign_ls_ = std::log(w_use);
                        vi_last_realign_t_ = t_now, vi_realign_count_++;
                        vi_last_check_ = 0, vi_prev_check_ = 0, vi_last_wcheck_ = 0, vi_nonpos_streak_ = 0;
                    }
                }
            }
        } else if (p_.vi_realign && realign_allowed && vi_reset_.empty() && vi_last_check_ > 0 && prev_raw > 0 &&
            std::abs(std::log(vi_last_check_ / prev_raw)) < p_.vi_realign_agree &&
            (p_.vi_realign_both_min == 0 ? std::abs(std::log(r.scale)) > p_.vi_realign_min
             : p_.vi_realign_both_min == 1 ? std::abs(std::log(std::sqrt(vi_last_check_ * prev_raw))) > p_.vi_realign_min
             : (std::abs(std::log(vi_last_check_)) > p_.vi_realign_min && std::abs(std::log(prev_raw)) > p_.vi_realign_min))) {
            bool wheel_ok = true;
            if (p_.wheel_realign_mode == 1 && p_.wheel_enable && has_wheel_) {
                if (vi_last_wcheck_ <= 0.0 ||
                    std::log(r.scale) * std::log(vi_last_wcheck_) <= 0.0 ||
                    std::abs(std::log(r.scale / vi_last_wcheck_)) > p_.vi_realign_agree) {
                    wheel_ok = false;
                    out_->event("vi realign blocked by wheel at %.6f: vi %.4f vs w_scale %.4f\n",
                                t_now, r.scale, vi_last_wcheck_);
                }
            }
            bool applied = false;
            auto apply_damped = [&](ViInitResult res) {
                const double target_s = (p_.vi_realign_both_min > 0 && res.scale > 0.0)
                                            ? std::sqrt(res.scale * prev_raw)
                                            : res.scale;
                const double ls_raw = target_s > 0.0 ? std::log(target_s) : 0.0;
                const double s_eff = (damp_on && target_s > 0.0) ? damp_scale(target_s) : target_s;
                if (s_eff > 0.0 && res.scale > 0.0 && s_eff != res.scale) {
                    const double k = s_eff / res.scale;
                    res.scale = s_eff;
                    for (Vec3 &v : res.v) v *= k;
                }
                vi_apply(res, kfs, "vi realign");
                vi_last_realign_ls_ = ls_raw;
                vi_last_realign_t_ = t_now, vi_realign_count_++;
                applied = true;
            };
            if (!wheel_ok) {
                // skip spurious low-excitation IMU realign when wheel disagrees
            } else if (p_.vi_realign_keep_g) {
                // the check's scale follows the GT local scale, its gravity does not (3c): the
                // re-alignment keeps the current world gravity (+z) and solves velocities and scale
                ViInitOptions og = o;
                og.check_map = false;
                og.g_known = true, og.G_known = Vec3::UnitZ();
                const ViInitResult rg = vi_init_align(in, cam_.T_bc, imu, og);
                out_->event("vi realign keep gravity: status %d, scale %.4f (check %.4f)\n", rg.status, rg.scale, r.scale);
                // 2: the gravity-fixed scale must agree with the check scale (vi.realign_agree)
                const bool agree = p_.vi_realign_keep_g < 2 || (rg.scale > 0 && std::abs(std::log(rg.scale / r.scale)) < p_.vi_realign_agree);
                if (rg.status == 0 && agree) apply_damped(rg);
            } else {
                apply_damped(r);
            }
            if (applied) vi_last_check_ = 0, vi_prev_check_ = 0, vi_last_wcheck_ = 0, vi_nonpos_streak_ = 0;  // later checks are in the new frame
        } else if (vi_reset_.empty() && p_.lidar2d_enable && p_.lidar2d_init_scale && has_lidar2d_ && !lidar_realigned_) {
            // Delayed metric scale realignment from 2D LiDAR when initial vi_init had too little motion
            std::vector<std::pair<double, double>> lpath;
            {
                std::lock_guard<std::mutex> ilk(imu_mtx_);
                lpath.assign(lidar_path_.begin(), lidar_path_.end());
            }
            const double t0_l = kfs.front()->t, t1_l = kfs.back()->t;
            if (lpath.size() >= 10 && lpath.front().first <= t0_l + 0.5 && lpath.back().first >= t1_l - 0.5) {
                auto dist_at = [&](double tq) {
                    auto it = std::lower_bound(lpath.begin(), lpath.end(), tq,
                                               [](const auto &a, double x) { return a.first < x; });
                    if (it == lpath.begin()) return it->second;
                    if (it == lpath.end()) return lpath.back().second;
                    const auto &p0 = *(it - 1), &p1 = *it;
                    const double dt = p1.first - p0.first;
                    const double alpha = dt > 1e-6 ? (tq - p0.first) / dt : 0.0;
                    return p0.second + alpha * (p1.second - p0.second);
                };
                const double l_lidar = dist_at(t1_l) - dist_at(t0_l);
                double l_vis = 0.0;
                for (size_t i = 1; i < kfs.size(); i++)
                    l_vis += (kfs[i]->T_cw.center() - kfs[i - 1]->T_cw.center()).norm();
                if (l_lidar >= 0.5 && l_vis > 1e-4) {
                    const double s_l = l_lidar / l_vis;
                    if (s_l > 0.4 && s_l < 2.5 && std::abs(std::log(s_l)) > p_.vi_realign_min) {
                        ViInitResult rl = r;
                        rl.scale = s_l;
                        rl.R_gw = Mat3::Identity();
                        if (rl.v.size() != kfs.size()) {
                            rl.v.assign(kfs.size(), Vec3::Zero());
                            for (size_t i = 0; i < kfs.size(); i++) rl.v[i] = kfs[i]->has_imu ? kfs[i]->v : Vec3::Zero();
                            rl.ba = kfs.back()->has_imu ? kfs.back()->ba : Vec3::Zero();
                            rl.bg = kfs.back()->has_imu ? kfs.back()->bg : gyro_bias_;
                        }
                        lidar_realigned_ = true;
                        vi_last_check_ = 0, vi_prev_check_ = 0;
                        vi_apply(rl, kfs, "lidar2d realign");
                    }
                }
            }
        }
        return;
    }
    out_->event("vi init try at %.6f: status %d, %zu keyframes over %.1f s, scale %.4f, g ratio %.3f, bg %.4f %.4f %.4f, rot rms %.3f deg, cond %.3g, scale sig %.4f%s\n",
                t_now, r.status, kfs.size(), kfs.back()->t - kfs.front()->t, r.scale, r.g_ratio, r.bg.x(), r.bg.y(), r.bg.z(), r.rot_rms_deg, r.cond,
                r.scale > 0 ? r.scale_sig / r.scale : -1.0,
                p_.vi_static ? (std::string(used_static ? ", static used " : ", static not used ") + std::to_string(vi_static_end_ - vi_static_ref_).substr(0, 4) + " s from " + std::to_string(vi_static_ref_ - all.front()->t).substr(0, 5)).c_str() : "");
    if (r.status != 0) return;
    // vi.init_sig: accept once the scale is observed (relative sigma) instead of after a fixed map
    // age; vi.init_sig_max_s of map age bounds the wait
    if (sig_mode && !o.scale_known && map_age < p_.vi_init_sig_max_s &&
        (r.scale_sig / r.scale > p_.vi_init_sig || r.rot_rms_deg > 1.0)) {
        out_->event("vi init waiting at %.6f: scale sig %.4f > %.4f or rot_rms %.3f deg, map age %.1f s\n",
                    t_now, r.scale_sig / r.scale, p_.vi_init_sig, r.rot_rms_deg, map_age);
        return;
    }
    const double rel_sig = r.scale > 0 ? r.scale_sig / r.scale : 1e9;
    if (early && !used_static && !o.scale_known &&
        (r.rot_rms_deg > 1.0 || (p_.vi_init_excite_sig > 0 && rel_sig > p_.vi_init_excite_sig))) {
        out_->event("vi init rejected at %.6f: acc std %.3f m/s2, parallax %.2f deg, cond %.3g, rot_rms %.3f deg, scale sig %.4f\n",
                    t_now, ex_acc, ex_par, r.cond, r.rot_rms_deg, rel_sig);
        return;
    }
    // self-consistency: the window without its newest keyframe must give the same scale; a weakly
    // excited window lets the scale move freely with one keyframe more or less
    if (early && p_.vi_init_agree > 0 && !o.scale_known) {
        if (in.size() <= (size_t)p_.vi_min_kfs) return;  // the check needs vi.min_kfs keyframes without the newest
        const std::vector<ViInitKf> in2(in.begin(), in.end() - 1);
        const ViInitResult r2 = vi_init_align(in2, cam_.T_bc, imu, o);
        if (r2.status != 0 || r2.scale <= 0 || std::abs(std::log(r2.scale / r.scale)) > p_.vi_init_agree) {
            out_->event("vi init rejected at %.6f: scale %.4f vs %.4f without the newest keyframe (status %d)\n",
                        t_now, r.scale, r2.scale, r2.status);
            return;
        }
    }
    if (p_.vi_init_guard && !used_static && !o.scale_known && eff_span < 2.0 * p_.vi_init_s) {
        if ((p_.vi_init_max_cond > 0 && r.cond > p_.vi_init_max_cond) || r.rot_rms_deg > 1.0) {
            out_->event("vi init deferred at %.6f: span %.1f s, cond %.3g > %.3g or rot_rms %.3f deg\n",
                        t_now, eff_span, r.cond, p_.vi_init_max_cond, r.rot_rms_deg);
            return;
        }
    }
    vi_apply(r, kfs, "vi init");
    if (used_carry) {
        n_carry_used_++;
        out_->event("vi reset carry used at %.6f: age %.2f s, bg %.4f %.4f %.4f\n",
                    t_now, carry_age, r.bg.x(), r.bg.y(), r.bg.z());
    }
    if (p_.vi_reset_carry && carry_valid_) {
        std::lock_guard<std::mutex> ilk(imu_mtx_);
        carry_valid_ = false;
    }
    if (p_.vi_scale_prov && !o.scale_known && r.scale_sig / r.scale > p_.vi_scale_prov_sig) {
        vi_prov_ = true;
        vi_prov_t0_ = kfs.front()->t, vi_prov_since_ = t_now;
        vi_prov_acc_ = 1.0, vi_prov_prev_ = 0.0;
        out_->event("vi scale provisional at %.6f: sig %.4f\n", t_now, r.scale_sig / r.scale);
    }
}

// The frame's IMU samples end at or before its stamp. EuRoC samples at every image stamp; CID-SIMS
// and OpenLORIS do not (and the camera-IMU offset shifts them), so the newest keyframe would lie
// past the buffer and its preintegration fail. The last sample is held up to t (< 1 IMU period).
std::vector<ImuSample> System::vi_imu_to(double t, double *last_real_t) const
{
    std::vector<ImuSample> v;
    {
        std::lock_guard<std::mutex> ilk(imu_mtx_);
        v.assign(vi_imu_.begin(), vi_imu_.end());
    }
    if (last_real_t) *last_real_t = v.empty() ? -std::numeric_limits<double>::infinity() : v.back().t;
    if (!v.empty() && v.back().t < t && t - v.back().t < 0.02) {
        ImuSample s = v.back();
        s.t = t;
        v.push_back(s);
    }
    return v;
}

// pose-only solve of the current frame; with track.vi_prior_weak the IMU prior is added only
// when the visual solve alone is weak (M3 5b redesign, reports/M3.md 15)
int System::opt_pose()
{
    if (lidar_prior_ok_ && p_.lidar2d_prior_p > 0) {
        if (p_.lidar2d_prior_weak <= 0) {
            n_lidar_prior_used_++;
            return optimize_pose(cur_, cam_, pyr_, 5.991, &lidar_prior_, p_.track_pose_passes);
        }
        const SE3 T0 = cur_.T_cw;
        const int inl = optimize_pose(cur_, cam_, pyr_, 5.991, nullptr, p_.track_pose_passes);
        if (inl >= p_.lidar2d_prior_weak) return inl;
        cur_.T_cw = T0;
        n_lidar_prior_used_++;
        return optimize_pose(cur_, cam_, pyr_, 5.991, &lidar_prior_, p_.track_pose_passes);
    }
    const PosePrior *pr = vi_prior();
    if (!pr || p_.track_vi_prior_weak <= 0) return optimize_pose(cur_, cam_, pyr_, 5.991, pr, p_.track_pose_passes);
    const SE3 T0 = cur_.T_cw;
    const int inl = optimize_pose(cur_, cam_, pyr_, 5.991, nullptr, p_.track_pose_passes);
    if (inl >= p_.track_vi_prior_weak) return inl;
    cur_.T_cw = T0;
    n_prior_used_++;
    return optimize_pose(cur_, cam_, pyr_, 5.991, pr, p_.track_pose_passes);
}

EskfParams System::eskf_params() const
{
    EskfParams ep;
    ep.wheel_sigma_v = p_.wheel_sigma_v > 0.0 ? p_.wheel_sigma_v : 0.15;
    ep.wheel_sigma_nh = p_.wheel_sigma_nh > 0.0 ? p_.wheel_sigma_nh : 0.15;
    ep.slip_w = p_.wheel_slip_w;
    ep.chi2_wheel = p_.track_eskf_chi2_wheel;
    ep.chi2_vis = p_.track_eskf_chi2_vis;
    ep.zupt_sigma = p_.vi_zupt_sigma > 0.0 ? std::min(0.05, p_.vi_zupt_sigma) : 0.03;
    return ep;
}

// track.vi_pred (M3 5b): body pose at the current frame from the last frame's IMU state,
// R_j = R_i dR, p_j = p_i + v_i dt + G dt^2 / 2 + R_i dp (G = (0, 0, -9.81), aligned metric world)
void System::vi_frame_predict()
{
    pred_ok_ = false;
    eskf_pred_rel_ok_ = false;
    const bool need_pred = p_.track_vi_pred || p_.track_vi_coast_s > 0 || p_.track_vi_motion_map || p_.track_eskf > 0;
    if (!need_pred || !vi_done_fg() || !fr_ok_) return;
    if (p_.track_eskf == 1 || p_.track_eskf == 2) {
        if (!eskf_.valid) return;
        const double max_span = std::max(p_.vi_ba_max_dt, p_.track_vi_coast_s + 0.5);
        if (cur_.t <= eskf_.t || cur_.t - fr_t_ > max_span) return;
        const SE3 T_wb_prev = eskf_.pose_wb();
        const std::vector<ImuSample> imu = vi_imu_to(cur_.t);
        const EskfParams ep = eskf_params();
        const bool use_wheel = p_.track_eskf_wheel && p_.wheel_enable && has_wheel_;
        if (!eskf_.propagate_to(cur_.t, imu, imu_noise_default(), ep, use_wheel ? &odom_buf_ : nullptr, use_wheel, T_bi_, wheel_scale_))
            return;
        const SE3 T_wb_cur = eskf_.pose_wb();
        pred_prior_.T_cw = (T_wb_cur * cam_.T_bc).inv();
        if (state_ == State::Ok && have_last_) {
            const SE3 dT_wb = T_wb_prev.inv() * T_wb_cur;
            const SE3 T_wb_rel = (last_.T_cw.inv() * cam_.T_bc.inv()) * dT_wb;
            eskf_pred_rel_cw_ = (T_wb_rel * cam_.T_bc).inv();
        } else {
            eskf_pred_rel_cw_ = pred_prior_.T_cw;
        }
        eskf_pred_rel_ok_ = true;
        if (p_.track_eskf_prior_cov) {
            const double min_r = p_.track_vi_prior_r * M_PI / 180.0;
            const double min_p = p_.track_vi_prior_p;
            pred_prior_.sigma_r = std::max(min_r, std::min(5.0 * M_PI / 180.0, eskf_.sigma_r_rms()));
            pred_prior_.sigma_p = std::max(min_p, std::min(0.50, eskf_.sigma_p_rms()));
        } else {
            pred_prior_.sigma_r = p_.track_vi_prior_r * M_PI / 180.0;
            pred_prior_.sigma_p = p_.track_vi_prior_p;
        }
        pred_ok_ = true;
        return;
    }
    if (p_.track_eskf == 3 && eskf_.valid && cur_.t > eskf_.t) {
        const double max_span = std::max(p_.vi_ba_max_dt, p_.track_vi_coast_s + 0.5);
        if (cur_.t - fr_t_ <= max_span) {
            const std::vector<ImuSample> imu_e = vi_imu_to(cur_.t);
            const EskfParams ep = eskf_params();
            const bool use_wheel = p_.track_eskf_wheel && p_.wheel_enable && has_wheel_;
            eskf_.propagate_to(cur_.t, imu_e, imu_noise_default(), ep, use_wheel ? &odom_buf_ : nullptr, use_wheel, T_bi_, wheel_scale_);
        }
    }
    const double dt = cur_.t - fr_t_;
    if (dt <= 0 || dt > p_.vi_ba_max_dt) return;
    const std::vector<ImuSample> imu = vi_imu_to(cur_.t);
    if (!preintegrate(imu, fr_t_, cur_.t, fr_ba_, fr_bg_, imu_noise_default(), &pred_pre_)) return;
    const Vec3 G(0, 0, -9.81);
    const SE3 T_wb(fr_Rwb_ * pred_pre_.dR, fr_p_ + fr_v_ * dt + 0.5 * G * dt * dt + fr_Rwb_ * pred_pre_.dp);
    pred_prior_.T_cw = (T_wb * cam_.T_bc).inv();
    double prior_r = p_.track_vi_prior_r;
    double prior_p = p_.track_vi_prior_p;
    if (p_.sys_async && dt > 0.06) {
        const double k = dt / 0.05;
        prior_r *= k;
        prior_p *= k * k;
    }
    pred_prior_.sigma_r = prior_r * M_PI / 180.0;
    pred_prior_.sigma_p = prior_p;
    pred_ok_ = true;
}

// the frame state follows the tracked pose; the velocity is carried by the IMU from the last
// keyframe state (a new VI keyframe resets it to its BA / propagated estimate)
void System::vi_frame_update(bool from_kf, const KeyFrame *kf)
{
    if (!p_.track_vi_pred && p_.track_vi_coast_s <= 0 && !p_.track_vi_motion_map && p_.track_eskf <= 0) return;
    if (from_kf) {
        if (!vi_done_ || !kf || kf->bad || !kf->has_imu) {
            if (vi_done_ && p_.track_vi_pred_stale) {
                fr_ok_ = false;  // no keyframe state: the frame state would run open loop
                eskf_.reset();
            }
            return;
        }
        const SE3 T_wb = kf->T_cw.inv() * cam_.T_bc.inv();
        if (p_.track_eskf == 1 || p_.track_eskf == 2) {
            eskf_.init(kf->t, T_wb, kf->v, kf->ba, kf->bg, eskf_params());
            fr_Rwb_ = eskf_.R, fr_p_ = eskf_.p, fr_v_ = eskf_.v, fr_ba_ = eskf_.ba, fr_bg_ = eskf_.bg, fr_t_ = eskf_.t;
            fr_ok_ = eskf_.valid;
            return;
        }
        if (p_.track_eskf == 3) {
            eskf_.init(kf->t, T_wb, kf->v, kf->ba, kf->bg, eskf_params());
        }
        fr_Rwb_ = T_wb.R, fr_p_ = T_wb.t, fr_v_ = kf->v, fr_ba_ = kf->ba, fr_bg_ = kf->bg, fr_t_ = kf->t;
        fr_ok_ = fr_v_.allFinite();
        return;
    }
    if (p_.track_eskf == 1 || p_.track_eskf == 2) {
        if (!eskf_.valid || !pred_ok_) {
            fr_ok_ = false;
            eskf_.reset();
            return;
        }
        const SE3 T_wb = cur_.T_cw.inv() * cam_.T_bc.inv();
        const double k = std::sqrt(std::max(1.0, 60.0 / (double)std::max(15, n_inliers_)));
        const double sig_r = (p_.track_eskf_vis_r * M_PI / 180.0) * k;
        const double sig_p = p_.track_eskf_vis_p * k;
        const bool recovering = (state_ == State::Lost) || lost_reloc_hit_;
        const double gate = recovering ? 0.0 : p_.track_eskf_chi2_vis;
        if (!eskf_.update_pose(T_wb, sig_r, sig_p, gate) && n_inliers_ >= 50) {
            // Never permanently decouple from a strong visual track
            eskf_.update_pose(T_wb, 3.0 * sig_r, 3.0 * sig_p, 0.0);
        }
        if (p_.vi_zupt && zupt_still_) eskf_.update_zupt(eskf_params());
        fr_Rwb_ = eskf_.R, fr_p_ = eskf_.p, fr_v_ = eskf_.v, fr_ba_ = eskf_.ba, fr_bg_ = eskf_.bg, fr_t_ = eskf_.t;
        fr_ok_ = eskf_.valid;
        return;
    }
    if (p_.track_eskf == 3 && eskf_.valid) {
        const SE3 T_wb_e = cur_.T_cw.inv() * cam_.T_bc.inv();
        const double k = std::sqrt(std::max(1.0, 60.0 / (double)std::max(15, n_inliers_)));
        const double sig_r = (p_.track_eskf_vis_r * M_PI / 180.0) * k;
        const double sig_p = p_.track_eskf_vis_p * k;
        const bool recovering = (state_ == State::Lost) || lost_reloc_hit_;
        const double gate = recovering ? 0.0 : p_.track_eskf_chi2_vis;
        if (!eskf_.update_pose(T_wb_e, sig_r, sig_p, gate) && n_inliers_ >= 50)
            eskf_.update_pose(T_wb_e, 3.0 * sig_r, 3.0 * sig_p, 0.0);
        if (p_.vi_zupt && zupt_still_) eskf_.update_zupt(eskf_params());
    }
    if (!pred_ok_) {
        fr_ok_ = false;  // stale until the next VI keyframe
        return;
    }
    const SE3 T_wb = cur_.T_cw.inv() * cam_.T_bc.inv();
    fr_v_ = fr_v_ + Vec3(0, 0, -9.81) * pred_pre_.dt + fr_Rwb_ * pred_pre_.dv;
    fr_Rwb_ = T_wb.R, fr_p_ = T_wb.t, fr_t_ = cur_.t;
}

void System::vi_propagate(KeyFrame *prev, KeyFrame *kf)
{
    if (!prev || prev->bad || !prev->has_imu) return;
    // a keyframe gap beyond vi.ba_max_dt stops the IMU chain: every later keyframe lacks has_imu
    // and the VI BA stays off. vi.gap_propagate=1 keeps propagating (no IMU factor across the
    // gap) but hurt mono perturb (M7 8.27), so it is off by default
    const double dt = kf->t - prev->t;
    if (dt > p_.vi_ba_max_dt) {
        if (p_.vi_gap_propagate <= 0) {
            if (out_) out_->event("vi chain break at %.3f: dt %.2f s > vi.ba_max_dt %.2f s\n", kf->t, dt, p_.vi_ba_max_dt);
            return;
        }
        if (out_) out_->event("vi propagate gap at %.3f: %.2f s (mode %d)\n", kf->t, dt, p_.vi_gap_propagate);
        if (p_.vi_gap_propagate == 2 || p_.vi_gap_propagate == 3) {
            const SE3 T_prev = prev->T_cw.inv() * cam_.T_bc.inv();
            const SE3 T_cur = kf->T_cw.inv() * cam_.T_bc.inv();
            const Vec3 v = (T_cur.t - T_prev.t) / dt;
            if (!v.allFinite()) return;
            kf->v = v;
            kf->ba = prev->ba, kf->bg = prev->bg;
            kf->has_imu = true;
            kf->imu_gap = true;
            trigger_vi_gap_rec(kf->t, "gap");
            return;
        }
        kf->imu_gap = true;
        trigger_vi_gap_rec(kf->t, "gap");
    }
    const std::vector<ImuSample> imu = vi_imu_to(kf->t);
    ImuPreint pre;
    if (!preintegrate(imu, prev->t, kf->t, prev->ba, prev->bg, imu_noise_default(), &pre)) {
        if (out_) out_->event("vi chain break at %.3f: preintegrate failed (dt %.2f s)\n", kf->t, dt);
        return;
    }
    if (p_.vi_ba_cull_bridge_s > 0 && dt <= p_.vi_ba_max_dt && prev->lineage == kf->lineage && !kf->imu_break)
        kf->imu_link_from = prev->t;
    if (prev->imu_gap && dt <= p_.vi_ba_max_dt) {
        prev->imu_gap = false;
        kf->imu_after_gap = true;
        trigger_vi_gap_rec(kf->t, "post_gap");
        if (p_.vi_gap_propagate == 3 && pre.dt > 1e-3) {
            const SE3 T_prev = prev->T_cw.inv() * cam_.T_bc.inv();
            const SE3 T_cur = kf->T_cw.inv() * cam_.T_bc.inv();
            const Vec3 G(0, 0, -9.81);
            const Vec3 v_i = (T_cur.t - T_prev.t - 0.5 * G * pre.dt * pre.dt - T_prev.R * pre.dp) / pre.dt;
            const Vec3 v_j = v_i + G * pre.dt + T_prev.R * pre.dv;
            if (v_i.allFinite() && v_j.allFinite() && v_i.norm() < 20.0 && v_j.norm() < 20.0) {
                prev->v = v_i;
                kf->v = v_j;
                kf->ba = prev->ba, kf->bg = prev->bg;
                kf->has_imu = true;
                return;
            }
        }
    }
    const Mat3 R_wb = (prev->T_cw.inv() * cam_.T_bc.inv()).R;
    kf->v = prev->v - Vec3(0, 0, 9.81) * pre.dt + R_wb * pre.dv;
    kf->ba = prev->ba, kf->bg = prev->bg;
    kf->has_imu = true;
}

// world change X_g = s R_gw X_w: camera poses R' = R R_gw^T, t' = s t; points, viewing
// statistics, keyframe velocities and the tracker's frames follow. The odom output jumps here,
// so the event cuts the trajectory for evaluation like a reset ("frame change at").
void System::vi_apply(const ViInitResult &r, const std::vector<KeyFrame *> &kfs, const char *what)
{
    if (!bg_ctx_) {
        fr_ok_ = false;  // track.vi_pred: the frame state is set again from the next VI keyframe
        eskf_.reset();
    }
    vi_scale_ok_ = false;
    const double s = r.scale;
    const Mat3 Rg = r.R_gw;
    const double t_now = bg_ctx_ ? bg_kf_t_ : cur_.t;
    bool applied_local = false;
    const bool is_vi_realign = (std::string(what) == "vi realign");
    if (p_.vi_realign_local && vi_done_ && is_vi_realign && !kfs.empty()) {
        const int active_lin = kfs.back()->lineage;
        std::vector<KeyFrame *> all_kfs = map_.keyframes();
        std::vector<KeyFrame *> lin_kfs;
        bool has_other_lin = false;
        lin_kfs.reserve(all_kfs.size());
        for (KeyFrame *k : all_kfs) {
            if (k->lineage == active_lin) lin_kfs.push_back(k);
            else has_other_lin = true;
        }
        std::sort(lin_kfs.begin(), lin_kfs.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->t < b->t; });
        const double t_win0 = kfs.front()->t;
        const bool has_ok_past = (vi_last_ok_t_ > 0.0) && !lin_kfs.empty() && (lin_kfs.front()->t < t_win0 - 1e-3);
        if (!lin_kfs.empty() && (has_ok_past || has_other_lin)) {
            double t_act0 = lin_kfs.front()->t;
            if (has_ok_past) {
                t_act0 = t_win0;
                // Keep KFs recently covisible with the live frontier inside the uniform-scale active set.
                KeyFrame *kf_cur = kfs.back();
                for (const auto &cv : kf_cur->covis) {
                    KeyFrame *kn = cv.first;
                    if (kn && !kn->bad && kn->lineage == active_lin && cv.second >= 8 && (kf_cur->t - kn->t) < 25.0)
                        t_act0 = std::min(t_act0, kn->t);
                }
            }
            // Require >=20 frozen KFs so a tiny young stub is not frozen before scale settles.
            size_t i0 = 0;
            while (i0 < lin_kfs.size() && lin_kfs[i0]->t < t_act0 - 1e-6) i0++;
            const size_t n_other_kfs = all_kfs.size() - lin_kfs.size();
            if ((i0 + n_other_kfs) >= 20) {
                const Vec3 O = lin_kfs[i0 < lin_kfs.size() ? i0 : 0]->T_cw.center();
                const Vec3 dt_act = (1.0 - s) * (Rg * O);
                std::unordered_set<KeyFrame *> act_kfs;
                act_kfs.reserve(lin_kfs.size() * 2);
                for (size_t i = i0; i < lin_kfs.size(); i++) act_kfs.insert(lin_kfs[i]);
                const int n_frozen = (int)(all_kfs.size() - act_kfs.size());
                const int n_act = (int)act_kfs.size();
                for (KeyFrame *k : all_kfs) {
                    const Mat3 R_new = k->T_cw.R * Rg.transpose();
                    if (act_kfs.count(k)) {
                        k->T_cw = SE3(R_new, s * k->T_cw.t - R_new * dt_act);
                        if (k->has_imu) k->v = s * (Rg * k->v);
                    } else {
                        k->T_cw = SE3(R_new, k->T_cw.t);
                        if (k->has_imu) k->v = Rg * k->v;
                    }
                }
                viz_force_full_map_ = true;
                for (MapPoint *p : map_.points()) {
                    if (p->bearing_only) {
                        p->X = (Rg * p->X).normalized();
                        p->normal = Rg * p->normal;
                        for (auto &d : p->descs) d.n = Rg * d.n;
                        continue;
                    }
                    KeyFrame *ref = (p->ref && !p->ref->bad) ? p->ref : nullptr;
                    if (!ref) {
                        for (const auto &ob : p->obs) {
                            if (ob.first && !ob.first->bad && (!ref || ob.first->t < ref->t)) ref = ob.first;
                        }
                    }
                    const bool is_act_mp = ref ? (act_kfs.count(ref) > 0) : (p->lineage == active_lin);
                    if (is_act_mp) {
                        p->X = s * (Rg * p->X) + dt_act;
                        p->min_dist *= s;
                        p->max_dist *= s;
                        for (auto &d : p->descs) d.n = Rg * d.n, d.dist *= s;
                    } else {
                        p->X = Rg * p->X;
                        for (auto &d : p->descs) d.n = Rg * d.n;
                    }
                    p->normal = Rg * p->normal;
                }
                for (auto &c : cands_) {
                    c.X = s * (Rg * c.X) + dt_act;
                    c.normal = Rg * c.normal;
                    c.min_dist *= s;
                    c.max_dist *= s;
                }
                for (size_t i = 0; i < kfs.size(); i++) {
                    kfs[i]->has_imu = true;
                    kfs[i]->v = Rg * r.v[i];
                    kfs[i]->bg = r.bg, kfs[i]->ba = r.ba;
                }
                if (bg_ctx_) {
                    bg_frame_s_ *= s;
                    bg_frame_R_ = Rg * bg_frame_R_;
                    bg_frame_t_ = s * (Rg * bg_frame_t_) + dt_act;
                    bg_frame_change_ = true;
                } else {
                    auto pose_act = [&](SE3 &T) {
                        const Mat3 R = T.R * Rg.transpose();
                        T = SE3(R, s * T.t - R * dt_act);
                    };
                    pose_act(cur_.T_cw);
                    pose_act(last_.T_cw);
                    vel_.t *= s;
                    gb_R_wb_ = Rg * gb_R_wb_;
                }
                out_->event("vi realign local: %d frozen, %d active (act %.1f s, s %.4f)\n",
                            n_frozen, n_act, std::max(0.0, t_now - t_act0), s);
                applied_local = true;
            }
        }
    }
    if (!applied_local) {
    auto pose = [&](SE3 &T) { T = SE3(T.R * Rg.transpose(), s * T.t); };
    const bool scope_lin = p_.vi_realign_lineage && !kfs.empty();
    const int active_lin = scope_lin ? kfs.back()->lineage : 0;
    std::map<int, Vec3> lin_anchor;
    if (scope_lin) {
        const Vec3 ref_c = kfs.back()->T_cw.center();
        std::map<int, double> best_d2;
        for (KeyFrame *k : map_.keyframes()) {
            if (k->lineage == active_lin) continue;
            const Vec3 c = k->T_cw.center();
            const double d2 = (c - ref_c).squaredNorm();
            auto it = best_d2.find(k->lineage);
            if (it == best_d2.end() || d2 < it->second) best_d2[k->lineage] = d2, lin_anchor[k->lineage] = c;
        }
    }
    for (KeyFrame *k : map_.keyframes()) {
        if (scope_lin && k->lineage != active_lin) {
            const Vec3 Oa = lin_anchor.count(k->lineage) ? lin_anchor[k->lineage] : Vec3::Zero();
            k->T_cw = SE3(k->T_cw.R * Rg.transpose(), k->T_cw.t - (s - 1.0) * (k->T_cw.R * Oa));
        } else {
            pose(k->T_cw);
        }
    }
    viz_force_full_map_ = true;
    for (MapPoint *p : map_.points()) {
        if (scope_lin && p->lineage != active_lin) {
            const Vec3 Oa = lin_anchor.count(p->lineage) ? lin_anchor[p->lineage] : Vec3::Zero();
            p->X = p->bearing_only ? Vec3((Rg * p->X).normalized()) : Vec3(Rg * p->X + (s - 1.0) * (Rg * Oa));
            p->normal = Rg * p->normal;
            for (auto &d : p->descs) d.n = Rg * d.n;
        } else {
            p->X = p->bearing_only ? Vec3((Rg * p->X).normalized()) : Vec3(s * (Rg * p->X));
            p->normal = Rg * p->normal;
            if (!p->bearing_only) p->min_dist *= s, p->max_dist *= s;
            for (auto &d : p->descs) d.n = Rg * d.n, d.dist = p->bearing_only ? 1.0 : d.dist * s;
        }
    }
    for (auto &c : cands_) {
        c.X = s * (Rg * c.X);
        c.normal = Rg * c.normal;
        c.min_dist *= s;
        c.max_dist *= s;
    }
    for (KeyFrame *k : map_.keyframes()) {
        if (k->has_imu) {
            if (scope_lin && k->lineage != active_lin) k->v = Rg * k->v;
            else k->v = s * (Rg * k->v);  // re-alignment: keyframes outside the window
        }
    }
    for (size_t i = 0; i < kfs.size(); i++) {
        kfs[i]->has_imu = true;
        kfs[i]->v = Rg * r.v[i];
        kfs[i]->bg = r.bg, kfs[i]->ba = r.ba;
    }
    if (bg_ctx_) {
        // the foreground's frames follow at the hand-over
        bg_frame_s_ *= s;
        bg_frame_R_ = Rg * bg_frame_R_;
        bg_frame_t_ = s * (Rg * bg_frame_t_);
        bg_frame_change_ = true;
    } else {
        pose(cur_.T_cw);
        pose(last_.T_cw);
        vel_.t *= s;  // relative motion: rotation unchanged
        gb_R_wb_ = Rg * gb_R_wb_;
    }
    }
    if (!vi_done_) {
        vi_init_t_ = t_now;
        vi_last_ok_t_ = -1.0;
    } else if (p_.vi_realign_local && applied_local) {
        vi_last_ok_t_ = t_now;
    }
    vi_done_ = true;
    vi_next_check_ = t_now + p_.vi_check_s;
    if (std::string(what) == "vi init" && prev_map_.n_keyframes() > 0) discard_prev_map();
    if (p_.loop_enable) loop_init_from_map();
    if (p_.lidar2d_enable) {
        if (bg_ctx_) {
            bg_lidar_reset_ = true;
        } else {
            lidar_icp_.reset();
            lidar_init_icp_.reset();
            lidar_init_has_T_ = false;
            {
                std::lock_guard<std::mutex> ilk(imu_mtx_);
                lidar_init_path_.clear();
                lidar_path_.clear();
            }
            last_lidar_ok_ = false;
        }
        for (KeyFrame *k : map_.keyframes()) k->has_lidar2d = false;
    }
    if (bg_ctx_) {
        // eval cuts at "frame change at": stamped by the hand-over, where the output changes frame
        bg_frame_what_ = what;
        out_->event("backend %s at %.6f: scale %.4f, %zu keyframes (pending hand-over)\n", what, t_now, s, kfs.size());
    } else {
        out_->event("frame change at %.6f: %s, scale %.4f, %zu keyframes\n", t_now, what, s, kfs.size());
    }
}

}  // namespace ls
