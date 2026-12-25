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

void System::sfm_clear()
{
    sfm_win_.clear();
    sfm_tids_.clear();
    sfm_pts_.clear();
    sfm_prev_pyr_.clear();
    sfm_prev_own_pyr_.clear();
    next_sfm_tid_ = 1;
}

void System::initialize_sfm(const std::vector<cv::Mat> &pyr, const cv::Mat &img)
{
    const Features &cf = *cur_.f;
    constexpr int kMaxWin = 10;
    constexpr int kMaxTracks = 350;
    constexpr double kPromotePx = 12.0;
    constexpr double kPromoteDt = 0.25;

    std::vector<cv::Mat> local_pyr;
    const std::vector<cv::Mat> *cur_pyr = &pyr;
    if (p_.klt_kernel != "own" && cur_pyr->empty()) {
        cv::buildOpticalFlowPyramid(img, local_pyr, cv::Size(p_.klt_win, p_.klt_win), p_.klt_levels);
        cur_pyr = &local_pyr;
    }
    if (p_.klt_kernel == "own" && klt_cur_own_pyr_.empty()) {
        kern::klt_build_pyr(img.data, img.cols, img.rows, (int)img.step, p_.klt_levels, &klt_cur_own_pyr_, false);
    }

    auto save_prev_pyr = [&]() {
        if (p_.klt_kernel == "own") sfm_prev_own_pyr_ = klt_cur_own_pyr_;
        else sfm_prev_pyr_ = *cur_pyr;
    };

    auto replenish_tracks = [&](std::vector<int> &tids, std::vector<cv::Point2f> &pts, std::vector<int> &kidx) {
        if ((int)pts.size() >= kMaxTracks) return;
        std::vector<int> order(cf.size());
        for (int i = 0; i < (int)cf.size(); i++) order[i] = i;
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            if (cf.kps[a].octave != cf.kps[b].octave) return cf.kps[a].octave < cf.kps[b].octave;
            if (cf.kps[a].response != cf.kps[b].response) return cf.kps[a].response > cf.kps[b].response;
            return a < b;
        });
        constexpr float kMinDist2 = 14.0f * 14.0f;
        for (int i : order) {
            if ((int)pts.size() >= kMaxTracks) break;
            const cv::Point2f &q = cf.kps[i].pt;
            bool close = false;
            for (const auto &p : pts) {
                const float dx = p.x - q.x, dy = p.y - q.y;
                if (dx * dx + dy * dy < kMinDist2) {
                    close = true;
                    break;
                }
            }
            if (close) continue;
            tids.push_back(next_sfm_tid_++);
            pts.push_back(q);
            kidx.push_back(i);
        }
    };

    // 1. Seed initial window frame if empty
    if (sfm_win_.empty()) {
        if ((int)cf.size() <= p_.init_min_kps) return;
        std::vector<int> kidx;
        sfm_tids_.clear();
        sfm_pts_.clear();
        replenish_tracks(sfm_tids_, sfm_pts_, kidx);
        SfmFrame sf;
        sf.id = cur_.id, sf.t = cur_.t, sf.f = cur_.f;
        sf.obs.reserve(sfm_tids_.size());
        for (size_t i = 0; i < sfm_tids_.size(); i++)
            sf.obs.push_back({sfm_tids_[i], cf.kpu[kidx[i]], kidx[i]});
        sfm_win_.push_back(std::move(sf));
        if (p_.vi_static) vi_static_ref_ = vi_static_end_ = cur_.t;
        last_init_t_ = cur_.t;
        save_prev_pyr();
        return;
    }

    // 2. Track active KLT points from previous frame to current frame
    const int n_prev = (int)sfm_pts_.size();
    std::vector<cv::Point2f> p1(n_prev);
    std::vector<uint8_t> st(n_prev, 0);
    if (n_prev >= 10) {
        if (p_.klt_kernel == "own" && !sfm_prev_own_pyr_.empty()) {
            std::vector<kern::KltPt> k0(n_prev), k1(n_prev);
            for (int i = 0; i < n_prev; i++) k0[i] = {sfm_pts_[i].x, sfm_pts_[i].y};
            kern::KltOptions kopt;
            kopt.win = p_.klt_own_win;
            kopt.max_level = p_.klt_levels;
            kopt.max_iters = 30;
            kopt.eps = 0.01f;
            kopt.photo = (p_.klt_photo == "mean_norm") ? kern::KltPhoto::MeanNorm
                       : (p_.klt_photo == "affine")    ? kern::KltPhoto::Affine
                                                       : kern::KltPhoto::None;
            kern::klt_track_fb(sfm_prev_own_pyr_, klt_cur_own_pyr_, k0.data(), k1.data(), st.data(), n_prev, false,
                               kopt, (float)p_.klt_fb, p_.klt_fb_levels > 0 ? p_.klt_fb_levels : -1);
            for (int i = 0; i < n_prev; i++) p1[i] = cv::Point2f(k1[i].x, k1[i].y);
        } else if (!sfm_prev_pyr_.empty()) {
            std::vector<uchar> st1, st2;
            std::vector<float> err;
            const cv::Size win(p_.klt_win, p_.klt_win);
            const cv::TermCriteria crit(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
            cv::calcOpticalFlowPyrLK(sfm_prev_pyr_, *cur_pyr, sfm_pts_, p1, st1, err, win, p_.klt_levels, crit, 0);
            std::vector<cv::Point2f> p0 = sfm_pts_;
            if (p_.klt_fb > 0)
                cv::calcOpticalFlowPyrLK(*cur_pyr, sfm_prev_pyr_, p1, p0, st2, err, win, p_.klt_levels, crit, cv::OPTFLOW_USE_INITIAL_FLOW);
            else
                st2.assign(n_prev, 1);
            for (int i = 0; i < n_prev; i++) {
                if (!st1[i] || !st2[i]) continue;
                const float dx = p0[i].x - sfm_pts_[i].x, dy = p0[i].y - sfm_pts_[i].y;
                if (p_.klt_fb > 0 && dx * dx + dy * dy > p_.klt_fb * p_.klt_fb) continue;
                st[i] = 1;
            }
        }
    }

    const float W_img = (float)cam_.width, H_img = (float)cam_.height;
    std::vector<int> new_tids;
    std::vector<cv::Point2f> new_pts;
    new_tids.reserve(n_prev);
    new_pts.reserve(n_prev);
    for (int i = 0; i < n_prev; i++) {
        if (!st[i]) continue;
        if (p1[i].x < 1.f || p1[i].y < 1.f || p1[i].x >= W_img - 1.f || p1[i].y >= H_img - 1.f) continue;
        new_tids.push_back(sfm_tids_[i]);
        new_pts.push_back(p1[i]);
    }
    if ((int)new_pts.size() < 20) {
        sfm_clear();
        return;
    }

    std::vector<cv::KeyPoint> tmp_kps(new_pts.size());
    for (size_t i = 0; i < new_pts.size(); i++) tmp_kps[i].pt = new_pts[i];
    const std::vector<Vec2> new_kpu = cam_.undistort(tmp_kps);

    auto med_disp_vs = [&](const SfmFrame &ref) -> double {
        std::unordered_map<int, Vec2> rmap;
        rmap.reserve(ref.obs.size() * 2);
        for (const auto &o : ref.obs) rmap[o.tid] = o.u_undist;
        std::vector<double> d;
        for (size_t i = 0; i < new_tids.size(); i++) {
            auto it = rmap.find(new_tids[i]);
            if (it != rmap.end()) d.push_back((new_kpu[i] - it->second).norm());
        }
        if (d.size() < 10) return 1e9;
        std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
        return d[d.size() / 2];
    };
    auto wheel_lin_len = [&](double t0, double t1) -> double {
        if (!(p_.wheel_enable && has_wheel_) || !(t1 > t0)) return 0.0;
        std::lock_guard<std::mutex> olk(imu_mtx_);
        double d = 0.0;
        for (size_t i = 1; i < odom_buf_.size(); i++) {
            const double ta = std::max(t0, odom_buf_[i - 1].t), tb = std::min(t1, odom_buf_[i].t);
            if (tb <= ta || tb - ta > 0.3) continue;
            d += std::abs(0.5 * (odom_buf_[i - 1].vx + odom_buf_[i].vx)) * wheel_scale_ * (tb - ta);
        }
        return d;
    };

    const double disp_last = med_disp_vs(sfm_win_.back());
    if (p_.vi_static) {
        const double disp0 = med_disp_vs(sfm_win_.front());
        // Preserve vi_static_ref_/vi_static_end_ across sfm_win_.pop_front() AND once motion starts
        if (vi_static_ref_ <= 0.0) vi_static_ref_ = vi_static_end_ = sfm_win_.front().t;
        if (disp0 < p_.vi_static_px && vi_static_end_ >= last_init_t_) vi_static_end_ = cur_.t;
    }
    last_init_t_ = cur_.t;

    // 3. Promote to sliding window when parallax, time (or wheel distance), or track drop warrants a temporary KF
    const bool use_wheel_ds = (p_.wheel_enable && has_wheel_ && p_.init_sfm_wheel_ds > 0.0);
    const bool promote = use_wheel_ds
        ? ((wheel_lin_len(sfm_win_.back().t, cur_.t) >= p_.init_sfm_wheel_ds) || (disp_last >= 3.0 * kPromotePx) || ((int)new_pts.size() < 120))
        : ((disp_last >= kPromotePx) || (cur_.t - sfm_win_.back().t >= kPromoteDt) || ((int)new_pts.size() < 120));
    if (!promote) {
        sfm_tids_.swap(new_tids);
        sfm_pts_.swap(new_pts);
        save_prev_pyr();
        return;
    }

    // Snap surviving tracks to cur_.f keypoints (within 3.5 px, 1-to-1)
    std::vector<int> snap_kp(new_tids.size(), -1);
    std::vector<uint8_t> kp_used(cf.size(), 0);
    for (size_t i = 0; i < new_tids.size(); i++) {
        const auto cand = cf.in_area(new_pts[i].x, new_pts[i].y, 3.5);
        int best = -1;
        double bd2 = 3.5 * 3.5;
        for (int j : cand) {
            if (kp_used[j]) continue;
            const double dx = cf.kps[j].pt.x - new_pts[i].x, dy = cf.kps[j].pt.y - new_pts[i].y;
            const double d2 = dx * dx + dy * dy;
            if (d2 < bd2) bd2 = d2, best = j;
        }
        if (best >= 0) snap_kp[i] = best, kp_used[best] = 1;
    }
    const size_t n_surv = new_tids.size();
    replenish_tracks(new_tids, new_pts, snap_kp);

    SfmFrame sf;
    sf.id = cur_.id, sf.t = cur_.t, sf.f = cur_.f;
    sf.obs.reserve(new_tids.size());
    for (size_t i = 0; i < new_tids.size(); i++) {
        const Vec2 u = (i < n_surv) ? new_kpu[i] : cf.kpu[snap_kp[i]];
        sf.obs.push_back({new_tids[i], u, snap_kp[i]});
    }
    sfm_win_.push_back(std::move(sf));
    while ((int)sfm_win_.size() > kMaxWin) sfm_win_.pop_front();
    sfm_tids_.swap(new_tids);
    sfm_pts_.swap(new_pts);

    // 4. Attempt multi-view SfM once we have enough window frames
    const int N = (int)sfm_win_.size();
    if (N < p_.init_sfm_min_frames) {
        save_prev_pyr();
        return;
    }

    std::vector<std::unordered_map<int, int>> tmap(N);
    for (int i = 0; i < N; i++) {
        tmap[i].reserve(sfm_win_[i].obs.size() * 2);
        for (int k = 0; k < (int)sfm_win_[i].obs.size(); k++) tmap[i][sfm_win_[i].obs[k].tid] = k;
    }

    const cv::Mat K = (cv::Mat_<double>(3, 3) << cam_.fx, 0, cam_.cx, 0, cam_.fy, cam_.cy, 0, 0, 1);
    int anchor = -1;
    SE3 T_last_l;
    std::unordered_map<int, Vec3> pts3d;
    double best_p50 = 0.0;
    for (int l = 0; l <= N - 2; l++) {
        std::vector<int> shared_tids;
        std::vector<cv::Point2f> p1, p2;
        std::vector<double> disps;
        for (const auto &o : sfm_win_[l].obs) {
            auto it = tmap[N - 1].find(o.tid);
            if (it == tmap[N - 1].end()) continue;
            const Vec2 &u2 = sfm_win_[N - 1].obs[it->second].u_undist;
            shared_tids.push_back(o.tid);
            p1.emplace_back((float)o.u_undist.x(), (float)o.u_undist.y());
            p2.emplace_back((float)u2.x(), (float)u2.y());
            disps.push_back((u2 - o.u_undist).norm());
        }
        if ((int)shared_tids.size() < 40) continue;
        if (p_.wheel_enable && has_wheel_ && p_.init_sfm_wheel_min_m > 0.0 &&
            wheel_lin_len(sfm_win_[l].t, sfm_win_[N - 1].t) < p_.init_sfm_wheel_min_m)
            continue;
        std::nth_element(disps.begin(), disps.begin() + disps.size() / 2, disps.end());
        if (disps[disps.size() / 2] < p_.init_sfm_min_px) continue;

        cv::Mat mask, R, tv;
        cv::Mat E = cv::findEssentialMat(p1, p2, K, cv::RANSAC, 0.999, 1.0, mask);
        if (E.empty() || E.rows != 3) continue;
        cv::recoverPose(E, p1, p2, K, R, tv, mask);
        SE3 T21;
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) T21.R(r, c) = R.at<double>(r, c);
            T21.t[r] = tv.at<double>(r);
        }
        if (p_.init_gyro_gate_deg > 0) {
            Mat3 dRb;
            if (gyro_delta(sfm_win_[l].t, sfm_win_[N - 1].t, &dRb)) {
                const Mat3 Eg = gyro_cam_delta(dRb).transpose() * T21.R;
                const double gerr = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (Eg.trace() - 1.0)))) * 180.0 / M_PI;
                if (gerr > p_.init_gyro_gate_deg) continue;
            }
        }
        std::unordered_map<int, Vec3> cand_pts;
        std::vector<double> par;
        const SE3 T1;
        for (size_t k = 0; k < shared_tids.size(); k++) {
            if (!mask.at<uchar>((int)k)) continue;
            const Vec2 u1(p1[k].x, p1[k].y), u2(p2[k].x, p2[k].y);
            const Vec2 x1 = cam_.normalize(u1), x2 = cam_.normalize(u2);
            Vec3 Xw;
            if (!triangulate(x1, T1, x2, T21, &Xw)) continue;
            const Vec3 X2 = T21 * Xw;
            if (Xw.z() <= 0.05 || X2.z() <= 0.05) continue;
            if ((cam_.project(Xw) - u1).squaredNorm() > 9.0 || (cam_.project(X2) - u2).squaredNorm() > 9.0) continue;
            const Vec3 r1 = Xw.normalized(), r2 = (Xw - T21.center()).normalized();
            par.push_back(std::acos(std::min(1.0, r1.dot(r2))) * 180.0 / M_PI);
            cand_pts[shared_tids[k]] = Xw;
        }
        if ((int)par.size() < 40) continue;
        std::sort(par.begin(), par.end());
        const double p50 = par[par.size() / 2];
        if (p50 < p_.init_min_parallax_deg) continue;
        anchor = l;
        T_last_l = T21;
        pts3d.swap(cand_pts);
        best_p50 = p50;
        break;
    }
    if (anchor < 0) {
        save_prev_pyr();
        return;
    }

    // Step B: Register [anchor..N-1] forward and [anchor-1..0] backward via PnP + triangulate
    std::vector<SE3> poses(N);
    std::vector<uint8_t> reg(N, 0);
    poses[anchor] = SE3(), reg[anchor] = 1;
    poses[N - 1] = T_last_l, reg[N - 1] = 1;

    auto pnp_frame = [&](int fi) -> bool {
        std::vector<std::pair<Vec3, Vec2>> corr;
        for (const auto &o : sfm_win_[fi].obs) {
            auto it = pts3d.find(o.tid);
            if (it != pts3d.end()) corr.push_back({it->second, o.u_undist});
        }
        if ((int)corr.size() < 20) return false;
        SE3 T_cw;
        if (p_.pnp_kernel == "own") {
            const int n = (int)corr.size();
            std::vector<kern::PnpObs> pobs((size_t)n);
            for (int i = 0; i < n; i++) pobs[i] = {{corr[i].first.x(), corr[i].first.y(), corr[i].first.z()}, corr[i].second.x(), corr[i].second.y()};
            kern::PnpParams pp;
            pp.fx = cam_.fx, pp.fy = cam_.fy, pp.cx = cam_.cx, pp.cy = cam_.cy;
            pp.reproj_px = 3.0, pp.min_depth = 0.05, pp.max_iters = 100, pp.min_inliers = 15;
            pp.rng_seed = (uint64_t)cur_.id * 1000003ULL + (uint64_t)sfm_win_[fi].id + 7ULL;
            double R_cw[9], t_cw[3];
            std::vector<uint8_t> inl((size_t)n, 0);
            const int n_inl = kern::pnp_ransac_6dof(pobs.data(), n, pp, R_cw, t_cw, inl.data());
            if (n_inl < 15 || n_inl < 0.5 * n) return false;
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) T_cw.R(r, c) = R_cw[3 * r + c];
                T_cw.t[r] = t_cw[r];
            }
            if (!T_cw.R.allFinite() || !T_cw.t.allFinite()) return false;
            T_cw.orthonormalize();
        } else {
            std::vector<cv::Point3f> P3;
            std::vector<cv::Point2f> P2;
            P3.reserve(corr.size()), P2.reserve(corr.size());
            for (const auto &c : corr) {
                P3.emplace_back((float)c.first.x(), (float)c.first.y(), (float)c.first.z());
                P2.emplace_back((float)c.second.x(), (float)c.second.y());
            }
            cv::Mat rv, tv, inl;
            if (!cv::solvePnPRansac(P3, P2, K, cv::Mat(), rv, tv, false, 100, 3.0, 0.99, inl, cv::SOLVEPNP_EPNP)) return false;
            cv::Mat Rm;
            cv::Rodrigues(rv, Rm);
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) T_cw.R(r, c) = Rm.at<double>(r, c);
                T_cw.t[r] = tv.at<double>(r);
            }
            int pos_inl = 0;
            for (int r = 0; r < inl.rows; r++)
                if ((T_cw * corr[inl.at<int>(r)].first).z() > 0.05) pos_inl++;
            if (pos_inl < 15 || pos_inl < 0.5 * (int)corr.size()) return false;
        }
        poses[fi] = T_cw;
        reg[fi] = 1;
        return true;
    };

    auto tri_pair = [&](int f0, int f1) {
        const SE3 &T0 = poses[f0], &T1 = poses[f1];
        const Vec3 O0 = T0.center(), O1 = T1.center();
        for (const auto &o0 : sfm_win_[f0].obs) {
            if (pts3d.count(o0.tid)) continue;
            auto it = tmap[f1].find(o0.tid);
            if (it == tmap[f1].end()) continue;
            const Vec2 &u1 = sfm_win_[f1].obs[it->second].u_undist;
            Vec3 Xw;
            if (!triangulate(cam_.normalize(o0.u_undist), T0, cam_.normalize(u1), T1, &Xw)) continue;
            const Vec3 X0 = T0 * Xw, X1 = T1 * Xw;
            if (X0.z() <= 0.05 || X1.z() <= 0.05) continue;
            if ((cam_.project(X0) - o0.u_undist).squaredNorm() > 9.0 || (cam_.project(X1) - u1).squaredNorm() > 9.0) continue;
            const Vec3 r0 = (Xw - O0).normalized(), r1 = (Xw - O1).normalized();
            if (r0.dot(r1) > std::cos(0.5 * M_PI / 180.0)) continue;
            pts3d[o0.tid] = Xw;
        }
    };

    bool fwd_ok = true;
    for (int i = anchor + 1; i < N - 1; i++) {
        if (!pnp_frame(i)) {
            fwd_ok = false;
            break;
        }
        tri_pair(i, N - 1);
        tri_pair(anchor, i);
    }
    if (!fwd_ok) {
        save_prev_pyr();
        return;
    }
    for (int i = anchor - 1; i >= 0; i--) {
        if (!pnp_frame(i)) break;
        tri_pair(i, anchor);
    }

    std::vector<int> reg_ids;
    for (int i = 0; i < N; i++)
        if (reg[i]) reg_ids.push_back(i);
    if ((int)reg_ids.size() < std::min(3, p_.init_sfm_min_frames)) {
        save_prev_pyr();
        return;
    }

    // Step C: Promote up to init_sfm_max_kfs well-spaced registered frames to Map + Global BA
    std::vector<int> sel;
    if ((int)reg_ids.size() <= p_.init_sfm_max_kfs) {
        sel = reg_ids;
    } else {
        const int M = p_.init_sfm_max_kfs;
        for (int s = 0; s < M; s++) {
            const int idx = (int)std::lround((double)s * (reg_ids.size() - 1) / (M - 1));
            if (sel.empty() || sel.back() != reg_ids[idx]) sel.push_back(reg_ids[idx]);
        }
    }

    std::vector<KeyFrame *> init_kfs;
    init_kfs.reserve(sel.size());
    for (int wi : sel) {
        KeyFrame *k = map_.new_keyframe();
        k->frame_id = sfm_win_[wi].id;
        k->t = sfm_win_[wi].t;
        k->T_cw = poses[wi];
        k->f = sfm_win_[wi].f;
        k->mps.assign(k->f->size(), nullptr);
        init_kfs.push_back(k);
    }

    std::vector<int> tids_sorted;
    tids_sorted.reserve(pts3d.size());
    for (const auto &kv : pts3d) tids_sorted.push_back(kv.first);
    std::sort(tids_sorted.begin(), tids_sorted.end());
    int n_mps = 0;
    for (int tid : tids_sorted) {
        const Vec3 &Xw = pts3d[tid];
        std::vector<std::pair<int, int>> kobs;
        for (int s = 0; s < (int)sel.size(); s++) {
            const int wi = sel[s];
            auto it = tmap[wi].find(tid);
            if (it == tmap[wi].end()) continue;
            const int kp_idx = sfm_win_[wi].obs[it->second].kp_idx;
            if (kp_idx < 0 || init_kfs[s]->mps[kp_idx] != nullptr) continue;
            const Vec3 Xc = init_kfs[s]->T_cw * Xw;
            if (Xc.z() <= 0.05) continue;
            const int oc = init_kfs[s]->f->kps[kp_idx].octave;
            if ((cam_.project(Xc) - init_kfs[s]->f->kpu[kp_idx]).squaredNorm() * pyr_.inv_s2[oc] > 16.0) continue;
            kobs.push_back({s, kp_idx});
        }
        if ((int)kobs.size() < 2) continue;
        MapPoint *mp = map_.new_point(Xw, init_kfs[kobs.front().first]);
        for (const auto &ko : kobs) {
            map_.add_obs(mp, init_kfs[ko.first], ko.second);
            map_.add_descriptor(mp, init_kfs[ko.first], ko.second, pyr_);
        }
        map_.update_normal_depth(mp, pyr_);
        n_mps++;
    }

    // Also triangulate unmatched GFTT+BRIEF pairs between consecutive selected KFs using the SfM poses
    // (snapping KLT tracks to independently extracted GFTT corners loses ~50% of tracks across 2 views).
    const double cos_sfm_min = std::cos(0.5 * M_PI / 180.0);
    for (size_t s = 1; s < init_kfs.size(); s++) {
        KeyFrame *ka = init_kfs[s - 1], *kb = init_kfs[s];
        const Vec3 Oa = ka->T_cw.center(), Ob = kb->T_cw.center();
        std::vector<std::pair<int, int>> tm;
        matcher_.search_triangulation(*kb, *ka, &tm);
        for (const auto &pr : tm) {
            const int jb = pr.first, ja = pr.second;
            if (kb->mps[jb] || ka->mps[ja]) continue;
            const Vec2 xb = cam_.normalize(kb->f->kpu[jb]), xa = cam_.normalize(ka->f->kpu[ja]);
            const Vec3 rb = kb->T_cw.R.transpose() * Vec3(xb.x(), xb.y(), 1.0);
            const Vec3 ra = ka->T_cw.R.transpose() * Vec3(xa.x(), xa.y(), 1.0);
            if (rb.dot(ra) / (rb.norm() * ra.norm()) > cos_sfm_min) continue;
            Vec3 Xw;
            if (!triangulate(xb, kb->T_cw, xa, ka->T_cw, &Xw)) continue;
            const Vec3 Xb = kb->T_cw * Xw, Xa = ka->T_cw * Xw;
            if (Xb.z() <= 0.05 || Xa.z() <= 0.05) continue;
            const int ob = kb->f->kps[jb].octave, oa = ka->f->kps[ja].octave;
            if ((cam_.project(Xb) - kb->f->kpu[jb]).squaredNorm() * pyr_.inv_s2[ob] > 5.991) continue;
            if ((cam_.project(Xa) - ka->f->kpu[ja]).squaredNorm() * pyr_.inv_s2[oa] > 5.991) continue;
            const double db = (Xw - Ob).norm(), da = (Xw - Oa).norm();
            if (db <= 0 || da <= 0) continue;
            MapPoint *mp = map_.new_point(Xw, ka);
            map_.add_obs(mp, ka, ja);
            map_.add_obs(mp, kb, jb);
            map_.add_descriptor(mp, ka, ja, pyr_);
            map_.add_descriptor(mp, kb, jb, pyr_);
            map_.update_normal_depth(mp, pyr_);
            n_mps++;
        }
    }

    if (n_mps < p_.init_min_tri) {
        map_.clear();
        save_prev_pyr();
        return;
    }

    for (KeyFrame *k : init_kfs) map_.update_covis(k);
    global_ba(map_, init_kfs, cam_, pyr_, p_.ba, 20);
    KeyFrame *k0 = init_kfs.front();
    KeyFrame *k1 = init_kfs.back();
    const double md = k0->median_depth();
    if (md <= 0 || k1->n_tracked(1) < p_.init_min_tri) {
        out_->event("init sfm rejected at %.6f: median depth %.3f, tracked %d\n", cur_.t, md, k1->n_tracked(1));
        map_.clear();
        save_prev_pyr();
        return;
    }
    const double s = 1.0 / md;
    for (KeyFrame *k : init_kfs) k->T_cw.t *= s;
    for (auto *mp : map_.points()) {
        if (!mp->bearing_only) mp->X *= s;
        map_.update_normal_depth(mp, pyr_);
    }
    for (auto *mp : map_.points()) recent_mps_.push_back(mp);

    cur_.T_cw = k1->T_cw;
    for (int j = 0; j < (int)cf.size(); j++) cur_.mps[j] = k1->mps[j];
    cur_.ref = k1;
    ref_kf_ = k1;
    last_kf_ = k1;
    last_kf_frame_ = cur_.id;
    state_ = State::Ok;
    have_init_ref_ = false;
    init_buf_.clear();
    init_disp_.clear();
    out_->event("init sfm at %.6f: %zu kfs (win %d, anchor %d, span %.2f s), %d points, parallax p50 %.2f deg\n",
                cur_.t, init_kfs.size(), N, anchor, k1->t - k0->t, k1->n_tracked(1), best_p50);
    sfm_clear();
    if (p_.vi_init) vi_step();
}

void System::initialize()
{
    const Features &cf = *cur_.f;
    if (!have_init_ref_) {
        if ((int)cf.size() > p_.init_min_kps) init_ref_ = cur_, have_init_ref_ = true;
        init_buf_.clear();
        init_disp_.clear();
        return;
    }
    if ((int)cf.size() <= p_.init_min_kps) {
        have_init_ref_ = false;
        init_buf_.clear();
        init_disp_.clear();
        return;
    }
    std::vector<int> m12;
    const int nm = matcher_.search_init(*init_ref_.f, cf, p_.init_window, &m12);
    if (nm < p_.init_min_matches) {
        init_ref_ = cur_;  // restart from this frame
        init_buf_.clear();
        init_disp_.clear();
        return;
    }
    // init.multi: a failed attempt keeps the reference, and this frame joins the candidates
    // between the reference and later frames (bounded: halved by decimation when full)
    double cur_med_disp = 0.0;
    struct KeepFrame {
        System *s;
        const double *disp;
        bool on = true;
        ~KeepFrame()
        {
            if (!on || s->p_.init_multi <= 0) return;
            if (s->init_buf_.size() >= 40) {
                std::deque<Frame> d;
                std::deque<double> dd;
                for (size_t i = 0; i < s->init_buf_.size(); i += 2) {
                    d.push_back(s->init_buf_[i]);
                    dd.push_back(i < s->init_disp_.size() ? s->init_disp_[i] : 0.0);
                }
                s->init_buf_.swap(d);
                s->init_disp_.swap(dd);
            }
            Frame f;
            f.id = s->cur_.id, f.t = s->cur_.t, f.f = s->cur_.f;
            s->init_buf_.push_back(f);
            s->init_disp_.push_back(*disp);
        }
    } keep_frame{this, &cur_med_disp};
    std::vector<cv::Point2f> p1, p2;
    std::vector<int> i1;
    for (int i = 0; i < (int)m12.size(); i++)
        if (m12[i] >= 0) {
            p1.emplace_back((float)init_ref_.f->kpu[i].x(), (float)init_ref_.f->kpu[i].y());
            p2.emplace_back((float)cf.kpu[m12[i]].x(), (float)cf.kpu[m12[i]].y());
            i1.push_back(i);
        }
    if ((p_.vi_static || (p_.init_multi > 0 && p_.init_multi_parallax)) && !p1.empty()) {
        std::vector<float> d(p1.size());
        for (size_t k = 0; k < p1.size(); k++) d[k] = std::hypot(p2[k].x - p1[k].x, p2[k].y - p1[k].y);
        std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
        cur_med_disp = d[d.size() / 2];
        if (p_.vi_static) {  // still at the reference pose?
            if (vi_static_ref_ != init_ref_.t) vi_static_ref_ = init_ref_.t, vi_static_end_ = init_ref_.t;
            if (cur_med_disp < p_.vi_static_px && vi_static_end_ >= last_init_t_) vi_static_end_ = cur_.t;
        }
    }
    last_init_t_ = cur_.t;
    const cv::Mat K = (cv::Mat_<double>(3, 3) << cam_.fx, 0, cam_.cx, 0, cam_.fy, cam_.cy, 0, 0, 1);
    cv::Mat mask, R, tv;
    cv::Mat E = cv::findEssentialMat(p1, p2, K, cv::RANSAC, 0.999, 1.0, mask);
    if (E.empty() || E.rows != 3) return;
    cv::recoverPose(E, p1, p2, K, R, tv, mask);
    SE3 T21;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) T21.R(r, c) = R.at<double>(r, c);
        T21.t[r] = tv.at<double>(r);
    }
    // triangulate and check
    const SE3 T1;
    std::vector<Vec3> X(p1.size());
    std::vector<char> good(p1.size(), 0);
    std::vector<double> par;
    for (size_t k = 0; k < p1.size(); k++) {
        if (!mask.at<uchar>((int)k)) continue;
        const int i = i1[k], j = m12[i];
        const Vec2 x1 = cam_.normalize(init_ref_.f->kpu[i]), x2 = cam_.normalize(cf.kpu[j]);
        Vec3 Xw;
        if (!triangulate(x1, T1, x2, T21, &Xw)) continue;
        const Vec3 X2 = T21 * Xw;
        if (Xw.z() <= 0 || X2.z() <= 0) continue;
        const double e1 = (cam_.project(Xw) - init_ref_.f->kpu[i]).squaredNorm() * pyr_.inv_s2[init_ref_.f->kps[i].octave];
        const double e2 = (cam_.project(X2) - cf.kpu[j]).squaredNorm() * pyr_.inv_s2[cf.kps[j].octave];
        if (e1 > 5.991 || e2 > 5.991) continue;
        const Vec3 r1 = Xw.normalized(), r2 = (Xw - T21.center()).normalized();
        par.push_back(std::acos(std::min(1.0, r1.dot(r2))) * 180.0 / M_PI);
        X[k] = Xw, good[k] = 1;
    }
    if ((int)par.size() < p_.init_min_tri) return;
    std::sort(par.begin(), par.end());
    const double p50 = par[std::min<size_t>(50, par.size() - 1)];
    if (p50 < p_.init_min_parallax_deg) return;
    // the two-view rotation against the gyro (independent of vision): a wrong or degenerate
    // essential-matrix solution, or a blurred pair, shows up as a large disagreement
    double gyro_err = -1, rot_deg = Eigen::AngleAxisd(T21.R).angle() * 180.0 / M_PI;
    Mat3 dRb;
    if (gyro_delta(init_ref_.t, cur_.t, &dRb)) {
        const Mat3 Eg = gyro_cam_delta(dRb).transpose() * T21.R;
        gyro_err = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (Eg.trace() - 1.0)))) * 180.0 / M_PI;
    }
    if (p_.init_gyro_gate_deg > 0 && gyro_err > p_.init_gyro_gate_deg) {
        out_->event("init rejected at %.6f: gyro disagreement %.2f deg (rotation %.2f deg)\n", cur_.t, gyro_err, rot_deg);
        return;
    }

    // init.multi: intermediate frames by PnP on the two-view points; their consistency is the
    // quality check (a wrong or blurred pair does not explain the frames in between)
    struct Mid {
        const Frame *f;
        SE3 T;
        std::vector<std::pair<int, int>> obs;  // (point k, keypoint j)
    };
    std::vector<Mid> mids;
    if (p_.init_multi > 0) {
        const double span = cur_.t - init_ref_.t;
        std::vector<const Frame *> cand;
        if (p_.init_multi_parallax && cur_med_disp > 2.0 && init_disp_.size() == init_buf_.size()) {
            // Select intermediate frames spaced by median pixel parallax increment from init_ref_
            // so stationary-start frames are skipped automatically.
            double last_t = init_ref_.t;
            for (int m = 1; m <= p_.init_multi; m++) {
                const double td = cur_med_disp * m / (p_.init_multi + 1);
                const Frame *best = nullptr;
                double best_err = 1e18;
                for (size_t bi = 0; bi < init_buf_.size(); bi++) {
                    const Frame &f = init_buf_[bi];
                    const double dp = init_disp_[bi];
                    if (f.t <= last_t || f.t >= cur_.t) continue;
                    if (dp < std::max(1.5, 0.15 * cur_med_disp) || dp > 0.85 * cur_med_disp) continue;
                    const double err = std::abs(dp - td);
                    if (err < best_err) best_err = err, best = &f;
                }
                if (best) {
                    cand.push_back(best);
                    last_t = best->t;
                }
            }
        } else {
            for (int m = 1; m <= p_.init_multi; m++) {  // evenly spaced in time, nearest buffered frame
                const double tm = init_ref_.t + span * m / (p_.init_multi + 1);
                const Frame *best = nullptr;
                for (const Frame &f : init_buf_)
                    if (!best || std::abs(f.t - tm) < std::abs(best->t - tm)) best = &f;
                if (best && best->t > init_ref_.t + 0.15 * span && best->t < cur_.t - 0.15 * span &&
                    (cand.empty() || cand.back() != best))
                    cand.push_back(best);
            }
        }
        const cv::Mat K = (cv::Mat_<double>(3, 3) << cam_.fx, 0, cam_.cx, 0, cam_.fy, cam_.cy, 0, 0, 1);
        for (const Frame *f : cand) {
            std::vector<int> mf;
            matcher_.search_init(*init_ref_.f, *f->f, p_.init_window, &mf);
            std::vector<std::pair<int, int>> pk;
            for (size_t k = 0; k < p1.size(); k++) {
                if (!good[k]) continue;
                const int j = mf[i1[k]];
                if (j < 0) continue;
                pk.emplace_back((int)k, j);
            }
            if ((int)pk.size() < 30) continue;
            Mid md;
            md.f = f;
            if (p_.pnp_kernel == "own") {
                const int n = (int)pk.size();
                std::vector<kern::PnpObs> pobs((size_t)n);
                for (int r = 0; r < n; r++) {
                    const Vec3 &Xk = X[pk[r].first];
                    const Vec2 &uj = f->f->kpu[pk[r].second];
                    pobs[r] = {{Xk.x(), Xk.y(), Xk.z()}, uj.x(), uj.y()};
                }
                kern::PnpParams pp;
                pp.fx = cam_.fx, pp.fy = cam_.fy, pp.cx = cam_.cx, pp.cy = cam_.cy;
                pp.reproj_px = 2.0;
                pp.min_depth = 0.05;
                pp.max_iters = 100;
                pp.min_inliers = 30;
                pp.rng_seed = (uint64_t)cur_.id * 1000003ULL + (uint64_t)f->id + 1ULL;
                double R_cw[9], t_cw[3];
                std::vector<uint8_t> inl_m((size_t)n, 0);
                const int n_inl = kern::pnp_ransac_6dof(pobs.data(), n, pp, R_cw, t_cw, inl_m.data());
                if (n_inl < 30 || n_inl < 0.6 * n) continue;
                for (int r = 0; r < 3; r++) {
                    for (int c = 0; c < 3; c++) md.T.R(r, c) = R_cw[3 * r + c];
                    md.T.t[r] = t_cw[r];
                }
                if (!md.T.R.allFinite() || !md.T.t.allFinite()) continue;
                md.T.orthonormalize();
                for (int r = 0; r < n; r++)
                    if (inl_m[r]) md.obs.push_back(pk[r]);
            } else {
                std::vector<cv::Point3f> P3;
                std::vector<cv::Point2f> P2;
                P3.reserve(pk.size()), P2.reserve(pk.size());
                for (const auto &pr : pk) {
                    const Vec3 &Xk = X[pr.first];
                    const Vec2 &uj = f->f->kpu[pr.second];
                    P3.emplace_back((float)Xk.x(), (float)Xk.y(), (float)Xk.z());
                    P2.emplace_back((float)uj.x(), (float)uj.y());
                }
                cv::Mat rv, tv2, inl;
                if (!cv::solvePnPRansac(P3, P2, K, cv::Mat(), rv, tv2, false, 100, 2.0, 0.99, inl, cv::SOLVEPNP_EPNP)) continue;
                if (inl.rows < 30 || inl.rows < 0.6 * (int)P3.size()) continue;
                cv::Mat Rm;
                cv::Rodrigues(rv, Rm);
                for (int r = 0; r < 3; r++) {
                    for (int c = 0; c < 3; c++) md.T.R(r, c) = Rm.at<double>(r, c);
                    md.T.t[r] = tv2.at<double>(r);
                }
                for (int r = 0; r < inl.rows; r++) {
                    const auto pr = pk[inl.at<int>(r)];
                    if ((md.T * X[pr.first]).z() > 0.05) md.obs.push_back(pr);
                }
                if ((int)md.obs.size() < 30 || (int)md.obs.size() < 0.6 * (int)P3.size()) continue;
            }
            mids.push_back(md);
        }
        if ((int)mids.size() < std::min(p_.init_multi_min, (int)cand.size()) || (int)cand.size() < std::min(p_.init_multi_min, p_.init_multi)) {
            out_->event("init rejected at %.6f: %zu of %zu intermediate frames registered\n", cur_.t, mids.size(), cand.size());
            return;  // the reference stays: retried with the next frame
        }
    }

    // two keyframes (+ intermediate ones, in time order) and the map
    keep_frame.on = false;
    KeyFrame *k0 = map_.new_keyframe();
    std::vector<KeyFrame *> mkf;
    for (const Mid &md : mids) {
        KeyFrame *k = map_.new_keyframe();
        k->frame_id = md.f->id, k->t = md.f->t, k->T_cw = md.T, k->f = md.f->f, k->mps.assign(md.f->f->size(), nullptr);
        mkf.push_back(k);
    }
    KeyFrame *k1 = map_.new_keyframe();
    k0->frame_id = init_ref_.id, k0->t = init_ref_.t, k0->T_cw = SE3(), k0->f = init_ref_.f, k0->mps.assign(init_ref_.f->size(), nullptr);
    k1->frame_id = cur_.id, k1->t = cur_.t, k1->T_cw = T21, k1->f = cur_.f, k1->mps.assign(cf.size(), nullptr);
    std::vector<MapPoint *> pts_k(p1.size(), nullptr);
    for (size_t k = 0; k < p1.size(); k++) {
        if (!good[k]) continue;
        const int i = i1[k], j = m12[i];
        MapPoint *mp = map_.new_point(X[k], k0);
        map_.add_obs(mp, k0, i);
        map_.add_obs(mp, k1, j);
        map_.add_descriptor(mp, k0, i, pyr_);
        map_.add_descriptor(mp, k1, j, pyr_);
        pts_k[k] = mp;
    }
    for (size_t m = 0; m < mids.size(); m++)
        for (const auto &o : mids[m].obs)
            if (pts_k[o.first]) map_.add_obs(pts_k[o.first], mkf[m], o.second), map_.add_descriptor(pts_k[o.first], mkf[m], o.second, pyr_);
    for (MapPoint *mp : pts_k)
        if (mp) map_.update_normal_depth(mp, pyr_);
    std::vector<KeyFrame *> init_kfs{k0};
    for (KeyFrame *k : mkf) init_kfs.push_back(k);
    init_kfs.push_back(k1);
    for (KeyFrame *k : init_kfs) map_.update_covis(k);
    global_ba(map_, init_kfs, cam_, pyr_, p_.ba, 20);
    // scale: median depth of k0 = 1
    const double md = k0->median_depth();
    if (md <= 0 || k1->n_tracked(1) < p_.init_min_tri) {
        out_->event("init rejected at %.6f: median depth %.3f, tracked %d\n", cur_.t, md, k1->n_tracked(1));
        map_.clear();
        have_init_ref_ = false;
        init_buf_.clear();
        init_disp_.clear();
        return;
    }
    const double s = 1.0 / md;
    k1->T_cw.t *= s;
    for (KeyFrame *k : mkf) k->T_cw.t *= s;
    for (auto *mp : map_.points()) {
        if (!mp->bearing_only) mp->X *= s;
        map_.update_normal_depth(mp, pyr_);
    }
    if (!p_.init_multi_keep && !mkf.empty()) {
        // short-baseline keyframes would seed later triangulations; they only checked and refined the pair
        for (KeyFrame *k : mkf) map_.set_bad(k);
        for (auto *mp : map_.points()) map_.update_normal_depth(mp, pyr_);
        map_.update_covis(k0), map_.update_covis(k1);
        init_kfs = {k0, k1};
    }
    for (auto *mp : map_.points()) recent_mps_.push_back(mp);

    cur_.T_cw = k1->T_cw;
    for (int j = 0; j < (int)cf.size(); j++) cur_.mps[j] = k1->mps[j];
    cur_.ref = k1;
    ref_kf_ = k1;
    last_kf_ = k1;
    last_kf_frame_ = cur_.id;
    local_kfs_ = init_kfs;
    init_buf_.clear();
    state_ = State::Ok;
    have_vel_ = false;
    have_init_ref_ = false;
    if (mkf.empty())
        out_->event("init at %.6f: %d matches, %zu points, parallax p50 %.2f deg (ref frame %.6f), rotation %.2f deg, gyro err %.2f deg, E inliers %d\n",
                    cur_.t, nm, map_.points().size(), p50, init_ref_.t, rot_deg, gyro_err, cv::countNonZero(mask));
    else
        out_->event("init at %.6f: %d matches, %zu points, parallax p50 %.2f deg (ref frame %.6f), rotation %.2f deg, gyro err %.2f deg, E inliers %d, intermediate %zu\n",
                    cur_.t, nm, map_.points().size(), p50, init_ref_.t, rot_deg, gyro_err, cv::countNonZero(mask), mkf.size());
}

}  // namespace ls
