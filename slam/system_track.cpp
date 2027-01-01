#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <stdexcept>

#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ls {

SE3 System::predict() const
{
    if (p_.track_eskf == 2 && eskf_pred_rel_ok_) return eskf_pred_rel_cw_;  // track.eskf 2: relative ESKF motion delta on last_
    if (pred_ok_ && p_.track_vi_pred_mode == 1) return pred_prior_.T_cw;   // track.vi_pred 1: the IMU prediction is the motion model
    SE3 Tw;
    if (wheel_predict(&Tw)) return Tw;
    SE3 v = vel_;
    if (p_.vel_dt && vel_dt_ > 0) {
        const double k = (cur_.t - last_.t) / vel_dt_;
        const Eigen::AngleAxisd aa(vel_.R);
        v = SE3(Eigen::AngleAxisd(aa.angle() * k, aa.axis()).toRotationMatrix(), vel_.t * k);
    }
    Mat3 dRb;
    if (p_.gyro_pred && gyro_delta(last_.t, cur_.t, &dRb)) v.R = gyro_cam_delta(dRb);
    return v * last_.T_cw;
}

// track.wheel_pred: body motion from the gyro (frame bias) and the wheel speed, metric (after vi.init)
bool System::wheel_predict(SE3 *T_cw, bool force) const
{
    if ((!p_.track_wheel_pred && !force) || !has_wheel_ || !vi_done_fg()) return false;
    Mat3 dR;
    Vec3 dp;
    double dist;
    if (!wheel_gyro_delta(imu_buf_, odom_buf_, last_.t, cur_.t, gyro_bias_, T_bi_, wheel_scale_, &dR, &dp, &dist)) return false;
    *T_cw = cam_.T_bc.inv() * SE3(dR, dp).inv() * cam_.T_bc * last_.T_cw;
    return true;
}

bool System::coast_wheel_gate_ok(const SE3 &T_cand, double ref_t, const SE3 &T_wb_ref, const Vec3 &bg_ref, SE3 *T_cw_wheel_out) const
{
    if (!(p_.wheel_enable && has_wheel_ && vi_done_fg()) || cur_.t <= ref_t) return false;
    Mat3 dRw;
    Vec3 dpw;
    double dist = 0.0, mdw = 0.0, sdw = 0.0;
    if (!wheel_gyro_delta(imu_buf_, odom_buf_, ref_t, cur_.t, bg_ref, T_bi_, wheel_scale_, &dRw, &dpw, &dist, &mdw, &sdw))
        return false;
    if (p_.wheel_slip_w > 0.0 && (mdw > p_.wheel_slip_w || sdw > 0.5 * std::max(0.2, p_.wheel_slip_w)))
        return false;
    const SE3 T_wb_w(T_wb_ref.R * dRw, T_wb_ref.t + T_wb_ref.R * dpw);
    const SE3 T_cw_w = (T_wb_w * cam_.T_bc).inv();
    if (T_cw_wheel_out) *T_cw_wheel_out = T_cw_w;
    const SE3 dT = T_cand * T_cw_w.inv();
    const double rot_deg = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (dT.R.trace() - 1.0)))) * 180.0 / M_PI;
    if (rot_deg > 2.5) return false;
    const double dp = (T_cand.center() - T_cw_w.center()).norm();
    if (dp > std::max(0.05, 0.15 * dist)) return false;
    if (!cur_.f) return false;
    double su = 0.0, sv = 0.0, su2 = 0.0, sv2 = 0.0;
    int n = 0;
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        if (!cur_.mps[i] || cur_.outlier[i]) continue;
        const double u = cur_.f->kps[i].pt.x, v = cur_.f->kps[i].pt.y;
        su += u, sv += v, su2 += u * u, sv2 += v * v;
        n++;
    }
    if (n < std::max(10, p_.track_coast_min_inl)) return false;
    const double mu = su / n, mv = sv / n;
    const double spread = std::sqrt(std::max(0.0, su2 / n - mu * mu) + std::max(0.0, sv2 / n - mv * mv));
    return spread >= 30.0;
}

int System::klt_track(const std::vector<cv::Mat> &pyr, bool lost)
{
    const auto t0 = std::chrono::steady_clock::now();
    SE3 Tw;
    SE3 Tp;
    if (lost) {
        // lost frame: the tracks come from the last good image, the start pose from the wheel or the VI prediction
        const bool wheel_ok = wheel_predict(&Tw, true);
        if (p_.klt_lost_pred == 0) Tp = wheel_ok ? Tw : (pred_ok_ ? pred_prior_.T_cw : last_.T_cw);
        else Tp = pred_ok_ ? pred_prior_.T_cw : (wheel_ok ? Tw : last_.T_cw);
    } else {
        Tp = have_vel_ || (pred_ok_ && (p_.track_vi_pred_mode == 1 || p_.track_eskf == 2)) || wheel_predict(&Tw) ? predict() : last_.T_cw;
    }
    SE3 Tp_flow = Tp;
    bool flow_pred_ready = have_vel_ || lost || (pred_ok_ && p_.track_eskf == 2);
    if (p_.klt_hi_wheel_pred && p_.klt_hi_flow_px > 0.0 && last_flow_p90_ >= p_.klt_hi_flow_px) {
        SE3 Tw_hi;
        if (wheel_predict(&Tw_hi, true)) {
            Tp_flow = Tw_hi;
            flow_pred_ready = true;
        }
    }
    std::vector<cv::Point2f> p1 = klt_pts_;
    int flags = 0;
    if (p_.klt_predict && flow_pred_ready) {
        // shift by the predicted motion of the map point (distorted pixels when klt.pred_distort is on)
        const bool use_snap = bg_pending_ && klt_snap_X_.size() == p1.size();
        const Mat3 Rrel = Tp_flow.R * last_.T_cw.R.transpose();
        for (size_t i = 0; i < p1.size(); i++) {
            MapPoint *p = klt_mps_[i];
            if (!p || (use_snap ? klt_snap_bo_[i] != 0 : (p->bad || p->bearing_only))) {
                // no depth: rotation only (point at infinity)
                const Vec2 &u = klt_kpu_[i];
                const Vec3 r0((u.x() - cam_.cx) / cam_.fx, (u.y() - cam_.cy) / cam_.fy, 1.0);
                const Vec3 r = Rrel * r0;
                if (r.z() <= 0) continue;
                const Vec2 d = p_.klt_pred_distort ? (cam_.project_distorted(r) - cam_.project_distorted(r0))
                                                   : (cam_.project(r) - u);
                p1[i].x += (float)d.x(), p1[i].y += (float)d.y();
                continue;
            }
            const Vec3 &Xp = use_snap ? klt_snap_X_[i] : p->X;
            const Vec3 a = last_.T_cw * Xp, b = Tp_flow * Xp;
            if (a.z() <= 0 || b.z() <= 0) continue;
            const Vec2 d = p_.klt_pred_distort ? (cam_.project_distorted(b) - cam_.project_distorted(a))
                                               : (cam_.project(b) - cam_.project(a));
            p1[i].x += (float)d.x(), p1[i].y += (float)d.y();
        }
        flags = cv::OPTFLOW_USE_INITIAL_FLOW;
    }
    const cv::Size win(p_.klt_win, p_.klt_win);
    const cv::TermCriteria crit(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, p_.klt_iters, 0.01);
    std::vector<uchar> st, st2;
    std::vector<float> err;
    std::vector<cv::Point2f> p0 = klt_pts_;
    const int fbl = p_.klt_fb_levels >= 0 ? std::min(p_.klt_fb_levels, p_.klt_levels) : p_.klt_levels;
    if (p_.klt_kernel == "own") {
        kern::KltOptions ko;
        int use_win = p_.klt_own_win;
        if (p_.klt_own_win_hi > use_win && last_flow_p90_ >= p_.klt_hi_flow_px) use_win = p_.klt_own_win_hi;
        if (p_.klt_own_win_hi2 > use_win && last_flow_p90_ >= p_.klt_hi2_flow_px) use_win = p_.klt_own_win_hi2;
        ko.win = use_win;
        ko.max_level = (p_.klt_hi_levels > p_.klt_levels && last_flow_p90_ >= p_.klt_hi2_flow_px)
                           ? p_.klt_hi_levels : p_.klt_levels;
        ko.max_iters = p_.klt_iters;
        ko.count_ops = (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c");
        if (p_.klt_photo == "mean_norm") ko.photo = kern::KltPhoto::MeanNorm;
        else if (p_.klt_photo == "affine") ko.photo = kern::KltPhoto::Affine;
        else {
            ko.photo = kern::KltPhoto::None;
            if (p_.klt_gain && !klt_img_.empty() && klt_img_.type() == CV_8UC1 && klt_cur_img_.size() == klt_img_.size()) {
                double sp = 0, sc = 0;
                int n = 0;
                for (int y = 0; y < klt_img_.rows; y += 4)
                    for (int x = 0; x < klt_img_.cols; x += 4)
                        sp += klt_img_.ptr<uint8_t>(y)[x], sc += klt_cur_img_.ptr<uint8_t>(y)[x], n++;
                const double g = (n && sp > n) ? (sc / sp) : 1.0;
                out_->value("klt_gain", g);
                if (std::abs(g - 1.0) > 0.03 && g > 0.25 && g < 4.0 && (p_.klt_gain_max <= 0 || std::abs(g - 1.0) <= p_.klt_gain_max))
                    ko.gain = (float)g;
            }
        }
        const int np_k = (int)klt_pts_.size();
        std::vector<kern::KltPt> k0(np_k), k1(np_k);
        for (int i = 0; i < np_k; i++) k0[i] = {klt_pts_[i].x, klt_pts_[i].y}, k1[i] = {p1[i].x, p1[i].y};
        st.assign(np_k, 0);
        st2.assign(np_k, 1);
        if (p_.klt_pred_fast_lvl >= 0 && flags != 0 && !lost && p_.klt_pred_fast_lvl < ko.max_level) {
            kern::KltOptions kf = ko;
            kf.max_level = p_.klt_pred_fast_lvl;
            kern::klt_track_fb(klt_own_pyr_, klt_cur_own_pyr_, k0.data(), k1.data(), st.data(), np_k, true, kf, (float)p_.klt_fb, 0);
            std::vector<int> miss;
            std::vector<kern::KltPt> m0, m1;
            for (int i = 0; i < np_k; i++) {
                if (!st[i]) {
                    miss.push_back(i);
                    m0.push_back(k0[i]);
                    m1.push_back({p1[i].x, p1[i].y});
                }
            }
            if (!miss.empty()) {
                std::vector<uint8_t> ms(miss.size(), 0);
                kern::klt_track_fb(klt_own_pyr_, klt_cur_own_pyr_, m0.data(), m1.data(), ms.data(), (int)miss.size(), true, ko, (float)p_.klt_fb, fbl);
                for (size_t j = 0; j < miss.size(); j++) {
                    if (ms[j]) {
                        st[miss[j]] = 1;
                        k1[miss[j]] = m1[j];
                    }
                }
            }
        } else {
            kern::klt_track_fb(klt_own_pyr_, klt_cur_own_pyr_, k0.data(), k1.data(), st.data(), np_k, flags != 0, ko, (float)p_.klt_fb, fbl);
        }
        if (p_.klt_retry_min > 0 && ko.win < p_.klt_own_win_hi) {
            int n_raw = 0;
            for (int i = 0; i < np_k; i++) n_raw += st[i] != 0;
            if (n_raw < p_.klt_retry_min) {
                ko.win = p_.klt_own_win_hi;
                for (int i = 0; i < np_k; i++) k1[i] = {p1[i].x, p1[i].y};
                std::fill(st.begin(), st.end(), 0);
                kern::klt_track_fb(klt_own_pyr_, klt_cur_own_pyr_, k0.data(), k1.data(), st.data(), np_k, flags != 0, ko, (float)p_.klt_fb, fbl);
                out_->value("klt_retry", 1.0);
            }
        }
        for (int i = 0; i < np_k; i++) p1[i] = cv::Point2f(k1[i].x, k1[i].y);
    } else {
        // klt.gain: LK assumes constant brightness; an exposure step between the two frames is
        // removed by scaling the previous image to the current mean
        const std::vector<cv::Mat> *prev = &klt_pyr_;
        std::vector<cv::Mat> gain_pyr;
        if (p_.klt_gain && !klt_img_.empty() && klt_img_.type() == CV_8UC1 && klt_cur_img_.size() == klt_img_.size()) {
            auto mean4 = [](const cv::Mat &m) {
                double s = 0;
                int n = 0;
                for (int y = 0; y < m.rows; y += 4)
                    for (int x = 0; x < m.cols; x += 4) s += m.ptr<uint8_t>(y)[x], n++;
                return n ? s / n : 0.0;
            };
            const double mp = mean4(klt_img_), mc = mean4(klt_cur_img_);
            const double g = mp > 1.0 ? mc / mp : 1.0;
            out_->value("klt_gain", g);
            if (std::abs(g - 1.0) > 0.03 && g > 0.25 && g < 4.0 && (p_.klt_gain_max <= 0 || std::abs(g - 1.0) <= p_.klt_gain_max)) {
                cv::Mat sc;
                klt_img_.convertTo(sc, -1, g);
                cv::buildOpticalFlowPyramid(sc, gain_pyr, cv::Size(p_.klt_win, p_.klt_win), p_.klt_levels);
                prev = &gain_pyr;
            }
        }
        cv::calcOpticalFlowPyrLK(*prev, pyr, klt_pts_, p1, st, err, win, p_.klt_levels, crit, flags);
        // backward pass from the forward result (a 1-level check is cheap: the motion is undone already)
        if (p_.klt_fb > 0) cv::calcOpticalFlowPyrLK(pyr, *prev, p1, p0, st2, err, win, fbl, crit, cv::OPTFLOW_USE_INITIAL_FLOW);
        else st2.assign(p1.size(), 1);
    }
    out_->value("lk_ms", ms_since(t0));
    auto f = std::make_shared<Features>();
    std::vector<MapPoint *> mps;
    std::vector<Vec3> surv_X;
    std::vector<uint8_t> surv_bo;
    std::vector<float> flow;
    if (viz_) viz_klt_prev_.clear();
    const bool use_snap = bg_pending_ && klt_snap_X_.size() == p1.size();
    const float w = (float)cam_.width, h = (float)cam_.height;
    for (size_t i = 0; i < p1.size(); i++) {
        MapPoint *p = (klt_mps_[i] && (use_snap || !klt_mps_[i]->bad)) ? klt_mps_[i] : nullptr;
        if (!st[i] || !st2[i] || (!p && !(p_.gftt && p_.gftt_keep))) continue;
        const cv::Point2f &q = p1[i];
        if (q.x < 0 || q.y < 0 || q.x >= w || q.y >= h) continue;
        if (!cam_.in_valid_circle(q.x, q.y, 0.0)) continue;
        const float dx = p0[i].x - klt_pts_[i].x, dy = p0[i].y - klt_pts_[i].y;
        if (p_.klt_fb > 0 && dx * dx + dy * dy > p_.klt_fb * p_.klt_fb) continue;
        f->kps.emplace_back(q, 7.f, -1.f, 0.f, 0);
        mps.push_back(p);
        if (viz_) viz_klt_prev_.push_back(klt_pts_[i]);
        if (use_snap) surv_X.push_back(p ? klt_snap_X_[i] : Vec3::Zero()), surv_bo.push_back(p ? klt_snap_bo_[i] : 0);
        flow.push_back(std::hypot(q.x - klt_pts_[i].x, q.y - klt_pts_[i].y));
    }
    // klt.revive: attempt last-KF -> cur KLT on dropped landmarks whose predicted projection is in-bounds
    if (p_.klt_revive > 0 && !klt_kf_mps_.empty()) {
        std::unordered_set<MapPoint *> alive;
        alive.reserve(mps.size() * 2 + 16);
        for (MapPoint *mp : mps)
            if (mp) alive.insert(mp);
        std::vector<cv::Point2f> r0, r1;
        std::vector<MapPoint *> rmps;
        std::vector<Vec3> rX;
        std::vector<uint8_t> rbo;
        for (size_t i = 0; i < klt_kf_mps_.size(); i++) {
            MapPoint *mp = klt_kf_mps_[i];
            if (!mp || alive.count(mp)) continue;
            if (!use_snap && mp->bad) continue;
            const bool bo = use_snap ? (i < klt_kf_bo_.size() && klt_kf_bo_[i] != 0) : mp->bearing_only;
            if (bo) continue;
            if ((p_.map_close_ratio > 0.0 || p_.map_close_m > 0.0) && !use_snap && mp->is_close) continue;
            const Vec3 &Xp = (use_snap && i < klt_kf_X_.size()) ? klt_kf_X_[i] : mp->X;
            const Vec3 Xc = Tp * Xp;
            if (Xc.z() <= 1e-3) continue;
            if (p_.map_close_m > 0.0 && vi_done_fg() && Xc.z() < p_.map_close_m) continue;
            const Vec2 up = cam_.project_distorted(Xc);
            if (up.x() < 4.0 || up.y() < 4.0 || up.x() >= w - 4.0 || up.y() >= h - 4.0) continue;
            if (!cam_.in_valid_circle(up.x(), up.y(), 0.0)) continue;
            r0.push_back(klt_kf_pts_[i]);
            r1.emplace_back((float)up.x(), (float)up.y());
            rmps.push_back(mp);
            if (use_snap) rX.push_back(Xp), rbo.push_back(0);
        }
        if (!r0.empty()) {
            const int nr = (int)r0.size();
            n_klt_revive_tries_ += nr;
            std::vector<uchar> rst(nr, 0), rst2(nr, 1);
            std::vector<cv::Point2f> rback = r0;
            if (p_.klt_kernel == "own" && !klt_kf_own_pyr_.empty()) {
                kern::KltOptions ko;
                ko.win = p_.klt_own_win;
                ko.max_level = p_.klt_levels;
                ko.max_iters = p_.klt_iters;
                ko.count_ops = (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c");
                if (p_.klt_photo == "mean_norm") ko.photo = kern::KltPhoto::MeanNorm;
                else if (p_.klt_photo == "affine") ko.photo = kern::KltPhoto::Affine;
                std::vector<kern::KltPt> k0(nr), k1(nr);
                for (int j = 0; j < nr; j++) k0[j] = {r0[j].x, r0[j].y}, k1[j] = {r1[j].x, r1[j].y};
                kern::klt_track_fb(klt_kf_own_pyr_, klt_cur_own_pyr_, k0.data(), k1.data(), rst.data(), nr, true, ko, (float)p_.klt_fb, fbl);
                for (int j = 0; j < nr; j++) r1[j] = cv::Point2f(k1[j].x, k1[j].y);
            } else if (!klt_kf_pyr_.empty()) {
                std::vector<float> rerr;
                cv::calcOpticalFlowPyrLK(klt_kf_pyr_, pyr, r0, r1, rst, rerr, win, p_.klt_levels, crit, cv::OPTFLOW_USE_INITIAL_FLOW);
                if (p_.klt_fb > 0) cv::calcOpticalFlowPyrLK(pyr, klt_kf_pyr_, r1, rback, rst2, rerr, win, fbl, crit, cv::OPTFLOW_USE_INITIAL_FLOW);
            }
            for (int j = 0; j < nr; j++) {
                if (!rst[j] || !rst2[j]) continue;
                const cv::Point2f &q = r1[j];
                if (q.x < 0 || q.y < 0 || q.x >= w || q.y >= h) continue;
                if (!cam_.in_valid_circle(q.x, q.y, 0.0)) continue;
                if (p_.klt_kernel != "own" && p_.klt_fb > 0) {
                    const float dx = rback[j].x - r0[j].x, dy = rback[j].y - r0[j].y;
                    if (dx * dx + dy * dy > p_.klt_fb * p_.klt_fb) continue;
                }
                f->kps.emplace_back(q, 7.f, -1.f, 0.f, 0);
                mps.push_back(rmps[j]);
                if (viz_) viz_klt_prev_.push_back(r0[j]);
                if (use_snap) surv_X.push_back(rX[j]), surv_bo.push_back(rbo[j]);
                n_klt_revived_++;
            }
        }
    }
    if (p_.vi_zupt || p_.klt_own_win_hi > 0 || p_.sys_async_defer_adapt) {
        bool small = false;
        if (flow.size() >= 10) {
            // quantile of the track flow: the median stays small while driving towards a far scene
            // (OpenLORIS cafe1-2), the peripheral tracks do not
            std::sort(flow.begin(), flow.end());
            const double fp90 = flow[std::min(flow.size() - 1, flow.size() * 9 / 10)];
            last_flow_p90_ = fp90;
            if (p_.vi_zupt) {
                const size_t iq = std::min(flow.size() - 1, (size_t)(p_.vi_zupt_q * flow.size()));
                small = flow[iq] < p_.vi_zupt_px;
                out_->value("flow_med", flow[flow.size() / 2]);
                out_->value("flow_p90", fp90);
            }
        } else if (p_.klt_own_win_hi > 0) {
            last_flow_p90_ = 0.0;
        }
        if (p_.vi_zupt && small && (p_.vi_zupt_acc_std > 0 || p_.vi_zupt_gyr_max > 0)) {
            const double t_win = cur_.t - std::max(0.2, p_.vi_zupt_s);
            Vec3 am = Vec3::Zero(), a2 = Vec3::Zero(), gm = Vec3::Zero();
            int n_imu = 0;
            for (const auto &s : imu_buf_) {
                if (s.t < t_win || s.t > cur_.t) continue;
                const Vec3 a(s.acc[0], s.acc[1], s.acc[2]);
                const Vec3 g = Vec3(s.gyr[0], s.gyr[1], s.gyr[2]) - gyro_bias_;
                am += a;
                a2 += a.cwiseProduct(a);
                gm += g;
                n_imu++;
            }
            if (n_imu < 5) {
                small = false;
            } else {
                am /= n_imu;
                a2 /= n_imu;
                const Vec3 var = (a2 - am.cwiseProduct(am)).cwiseMax(0.0);
                const double acc_std = std::sqrt(var.maxCoeff());
                const double gyr_norm = (gm / n_imu).norm();
                if (p_.vi_zupt_acc_std > 0 && acc_std >= p_.vi_zupt_acc_std) small = false;
                if (p_.vi_zupt_gyr_max > 0 && gyr_norm >= p_.vi_zupt_gyr_max) small = false;
            }
        }
        if (p_.vi_zupt) {
            if (!small) zupt_since_ = -1;
            else if (zupt_since_ < 0) zupt_since_ = cur_.t;
            zupt_still_ = small && cur_.t - zupt_since_ >= p_.vi_zupt_s;
            out_->value("still", zupt_still_ ? 1 : 0);
        }
    }
    f->kpu = cam_.undistort(f->kps);
    f->grid.assign(Features::GW * Features::GH, {});
    cur_.f = f;
    cur_.reset_matches();
    int n_mp = 0;
    std::vector<MapPoint> tmp_mps;
    if (use_snap) {
        tmp_mps.resize(mps.size());
        for (size_t i = 0; i < mps.size(); i++) {
            if (mps[i]) {
                tmp_mps[i].X = surv_X[i];
                tmp_mps[i].bad = false;
                tmp_mps[i].bearing_only = surv_bo[i] != 0;
                cur_.mps[i] = &tmp_mps[i];
                n_mp++;
            } else {
                cur_.mps[i] = nullptr;
            }
        }
    } else {
        for (size_t i = 0; i < mps.size(); i++) cur_.mps[i] = mps[i], n_mp += mps[i] != nullptr;
    }
    cur_.T_cw = Tp;
    if (p_.stereo_klt_gate > 0 && stereo_on_ && n_mp >= 10) {
        SE3 Tr;
        if (stereo_klt_gate(Tp, &Tr)) cur_.T_cw = Tr;
        n_mp = 0;
        for (MapPoint *mp : cur_.mps) n_mp += (mp != nullptr);
    }
    if (p_.depth.klt_gate && depth_map_usable() && n_mp >= 10) {
        depth_klt_gate(Tp, p_.stereo_klt_gate_px, p_.stereo_klt_gate_id);
        n_mp = 0;
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            if (!cur_.mps[i]) mps[i] = nullptr;
            else n_mp++;
        }
    }
    const int inl = n_mp >= 10 ? opt_pose() : 0;
    if (use_snap) {
        for (size_t i = 0; i < mps.size(); i++) cur_.mps[i] = mps[i];
        klt_snap_X_.swap(surv_X);
        klt_snap_bo_.swap(surv_bo);
    }
    n_inliers_ = inl;
    out_->value("klt_ms", ms_since(t0));
    out_->value("n_klt", (double)n_mp);
    out_->value("n_klt_all", (double)mps.size());
    out_->value("n_klt_inl", inl);
    // DSP fetch planning (LS_PTS_DEBUG): bytes touched when gathering per-point windows in 64 B row
    // segments vs reading each pyramid level whole; KLT window (klt.win + 2 px grad/bilinear) and SVO 6x6
    static const bool pts_dbg = std::getenv("LS_PTS_DEBUG") != nullptr;
    if (pts_dbg) {
        std::fprintf(stderr, "pdbg %.6f %zu", cur_.t, f->kps.size());
        std::vector<uint8_t> occ(8 * 6, 0);
        for (const cv::KeyPoint &kp : f->kps) {
            const int gx = std::min(7, std::max(0, (int)(kp.pt.x * 8 / cam_.width)));
            const int gy = std::min(5, std::max(0, (int)(kp.pt.y * 6 / cam_.height)));
            occ[gy * 8 + gx] = 1;
        }
        int n_occ = 0;
        for (uint8_t o : occ) n_occ += o;
        std::fprintf(stderr, " %d", n_occ);
        for (int half : {p_.klt_win / 2 + 2, 3}) {
            for (int l = 0; l <= 3; l++) {
                const int w = cam_.width >> l, h = cam_.height >> l, nseg = (w + 63) / 64;
                std::vector<uint8_t> seg((size_t)nseg * h, 0);
                for (const cv::KeyPoint &kp : f->kps) {
                    const int cx = (int)std::lround((kp.pt.x + 0.5f) / (1 << l) - 0.5f);
                    const int cy = (int)std::lround((kp.pt.y + 0.5f) / (1 << l) - 0.5f);
                    const int x0 = std::max(0, cx - half), x1 = std::min(w - 1, cx + half);
                    const int y0 = std::max(0, cy - half), y1 = std::min(h - 1, cy + half);
                    for (int y = y0; y <= y1; y++)
                        for (int s = x0 / 64; s <= x1 / 64; s++) seg[(size_t)y * nseg + s] = 1;
                }
                long n = 0;
                for (uint8_t v : seg) n += v;
                std::fprintf(stderr, " %ld/%d", n * 64, w * h);
            }
        }
        std::fprintf(stderr, "\n");
    }
    if (lost) return inl >= p_.klt_lost_min ? 2 : 0;
    if (inl < (p_.klt_accept_min > 0 ? p_.klt_accept_min : p_.min_inliers)) return 0;
    if (inl < p_.min_inliers && p_.klt_accept_gate > 0) {
        const bool gate_ok = have_last_ && coast_wheel_gate_ok(cur_.T_cw, last_.t, last_.T_cw.inv() * cam_.T_bc.inv(), gyro_bias_, nullptr);
        out_->value("klt_gate", gate_ok ? 1 : 0);
        if (!gate_ok) return 0;
    }
    bool decay_due = false;
    if (p_.klt_decay_drop > 0.0 && klt_inl_prev2_ >= p_.klt_min && klt_inl_prev1_ >= p_.klt_min &&
        last_flow_p90_ >= p_.klt_decay_flow_px) {
        if (inl < klt_inl_prev1_ && klt_inl_prev1_ < klt_inl_prev2_) {
            const double drop = (double)(klt_inl_prev2_ - inl) / (double)klt_inl_prev2_;
            if (drop >= p_.klt_decay_drop) decay_due = true;
        }
    }
    klt_inl_prev2_ = klt_inl_prev1_;
    klt_inl_prev1_ = inl;
    // ZUPT: a still camera adds no keyframes by frame count (the tracks themselves still decide)
    const bool by_count = cur_.id - last_kf_frame_ >= p_.kf_max_frames && !(p_.vi_zupt && zupt_still_);
    const bool due = inl < p_.klt_kf_ratio * klt_seed_n_ || inl < p_.klt_min || by_count || decay_due;
    return due ? 1 : 2;
}

bool System::track_seeded(const std::vector<MapPoint *> &seeds)
{
    // cur_.T_cw is the KLT pose: the KLT-tracked points are searched in a small window first
    for (MapPoint *p : seeds) p->track_frame = cur_.id;
    const int n = matcher_.search_local(cur_, seeds, p_.klt_seed_radius);
    if (p_.klt_obs_prefer > 0.0 && !klt_obs_pref_.empty() && n > 0) {
        const double max_d2 = p_.klt_obs_prefer * p_.klt_obs_prefer;
        std::shared_ptr<Features> nf;
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            MapPoint *p = cur_.mps[i];
            if (!p) continue;
            auto it = klt_obs_pref_.find(p);
            if (it == klt_obs_pref_.end()) continue;
            if ((cur_.f->kpu[i] - it->second.second).squaredNorm() <= max_d2) {
                if (!nf) nf = std::make_shared<Features>(*cur_.f);
                nf->kps[i].pt = it->second.first;
                nf->kpu[i] = it->second.second;
            }
        }
        if (nf) {
            if (nf->raw_grid) build_features_grid(nf.get(), cam_);
            cur_.f = nf;
        }
    }
    klt_obs_pref_.clear();
    out_->value("n_seed", (double)seeds.size());
    out_->value("n_seed_m", n);
    if (n < 20) return false;
    const int inl = opt_pose();
    for (size_t i = 0; i < cur_.mps.size(); i++)
        if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;
    return inl >= 10 && track_local_map();
}

void System::klt_seed(bool fresh)
{
    // tracks of cur_'s inlier map points (an ORB frame: all its matches; a KLT frame: the survivors)
    const bool use_snap = !fresh && bg_pending_ && klt_snap_X_.size() == cur_.mps.size();
    std::vector<Vec3> prev_snap;
    std::vector<uint8_t> prev_bo;
    if (use_snap) prev_snap.swap(klt_snap_X_), prev_bo.swap(klt_snap_bo_);
    else klt_snap_X_.clear(), klt_snap_bo_.clear();
    klt_pts_.clear(), klt_mps_.clear(), klt_kpu_.clear();
    int n_mp = 0;
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        MapPoint *p = cur_.mps[i];
        const bool good = p && (use_snap || !p->bad) && !cur_.outlier[i];
        if (!good && !(p_.gftt && p_.gftt_keep)) continue;  // kept tracks: every keypoint, map point or not
        klt_pts_.push_back(cur_.f->kps[i].pt);
        klt_kpu_.push_back(cur_.f->kpu[i]);
        klt_mps_.push_back(good ? p : nullptr);
        if (p_.sys_async) {
            klt_snap_X_.push_back(good ? (use_snap ? prev_snap[i] : p->X) : Vec3::Zero());
            klt_snap_bo_.push_back(good ? (use_snap ? prev_bo[i] : (uint8_t)p->bearing_only) : 0);
        }
        n_mp += good;
    }
    if (fresh && p_.klt_carry && !klt_carry_mps_.empty()) {
        // tracks ORB did not re-find stay alive when they fit the new pose (chi2 5.991 at 1 px)
        for (MapPoint *p : klt_mps_)
            if (p) p->fuse_for = -2000 - cur_.id;  // membership marker
        int n = 0;
        for (size_t i = 0; i < klt_carry_mps_.size(); i++) {
            MapPoint *p = klt_carry_mps_[i];
            if (p->bad || p->fuse_for == -2000 - cur_.id) continue;
            const Vec3 Xc = p->bearing_only ? Vec3(cur_.T_cw.R * p->X) : (cur_.T_cw * p->X);
            if (Xc.z() <= 0 || (cam_.project(Xc) - klt_carry_kpu_[i]).squaredNorm() > 5.991) continue;
            klt_pts_.push_back(klt_carry_pts_[i]);
            klt_kpu_.push_back(klt_carry_kpu_[i]);
            klt_mps_.push_back(p);
            if (p_.sys_async) klt_snap_X_.push_back(p->X), klt_snap_bo_.push_back((uint8_t)p->bearing_only);
            n++, n_mp++;
        }
        out_->value("n_carry", n);
    }
    klt_carry_mps_.clear();
    if (fresh) {
        klt_seed_n_ = (p_.kf_sync_mps == 2 && klt_pre_sync_n_ >= 0) ? klt_pre_sync_n_ : n_mp;
        klt_pre_sync_n_ = -1;
        klt_inl_prev1_ = -1;
        klt_inl_prev2_ = -1;
        if (p_.klt_revive > 0) {
            if (p_.klt_kernel == "own") klt_kf_own_pyr_ = klt_own_pyr_;
            else klt_kf_pyr_ = klt_pyr_;
            klt_kf_pts_ = klt_pts_;
            klt_kf_mps_ = klt_mps_;
            klt_kf_X_ = klt_snap_X_;
            klt_kf_bo_ = klt_snap_bo_;
        }
    }
}

bool System::track_motion()
{
    cur_.T_cw = predict();
    cur_.reset_matches();
    int n = matcher_.search_by_projection(cur_, last_, p_.th_motion);
    if (n < 20) {
        cur_.reset_matches();
        n = matcher_.search_by_projection(cur_, last_, 2 * p_.th_motion);
    }
    if (n < 20) return false;
    const int inl = opt_pose();
    for (size_t i = 0; i < cur_.mps.size(); i++)
        if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;
    return inl >= 10;
}

bool System::track_motion_map()
{
    std::vector<MapPoint *> pts;
    for (MapPoint *p : last_.mps)
        if (p && !p->bad) pts.push_back(p);
    const SE3 T = p_.track_vi_motion_map && pred_ok_ ? pred_prior_.T_cw : predict();
    // radius th x (2.5 or 4) x level scale: th 4 is about the motion model's 15 px
    return track_projection(T, pts, {4.0, 8.0});
}

bool System::track_projection(const SE3 &T, std::vector<MapPoint *> pts, std::initializer_list<double> ths)
{
    cur_.T_cw = T;
    cur_.reset_matches();
    std::sort(pts.begin(), pts.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });
    pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
    int n = 0;
    for (double th : ths) {
        cur_.reset_matches();
        for (MapPoint *p : pts) p->track_frame = cur_.id, p->last_frame_seen = -1;
        n = matcher_.search_local(cur_, pts, th);
        if (n >= 20) break;
    }
    proj_n_ = n, proj_inl_ = 0;
    if (n < 20) return false;
    const int inl = opt_pose();
    proj_inl_ = inl;
    for (size_t i = 0; i < cur_.mps.size(); i++)
        if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;
    return inl >= 10;
}

bool System::track_reference()
{
    if (!ref_kf_ || ref_kf_->bad) {
        auto kfs = map_.keyframes();
        if (kfs.empty()) return false;
        ref_kf_ = kfs.back();
    }
    cur_.T_cw = have_last_ ? last_.T_cw : ref_kf_->T_cw;
    cur_.reset_matches();
    const int n = matcher_.search_keyframe(cur_, *ref_kf_);
    if (n < 15) return false;
    const int inl = opt_pose();
    for (size_t i = 0; i < cur_.mps.size(); i++)
        if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;
    return inl >= 10;
}

bool System::relocalize()
{
    // candidates in a fixed order: reference keyframe neighbours, then the most recent ones
    std::vector<KeyFrame *> cand;
    auto add = [&](KeyFrame *k) {
        if (k && !k->bad && std::find(cand.begin(), cand.end(), k) == cand.end()) cand.push_back(k);
    };
    if (ref_kf_ && !ref_kf_->bad)
        for (KeyFrame *k : ref_kf_->best_covis(p_.reloc_kfs)) add(k);
    auto kfs = map_.keyframes();
    for (int i = (int)kfs.size() - 1; i >= 0 && (int)cand.size() < 2 * p_.reloc_kfs; i--) add(kfs[i]);
    for (KeyFrame *k : cand) {
        cur_.T_cw = k->T_cw;
        cur_.reset_matches();
        if (matcher_.search_keyframe(cur_, *k) < 15) continue;
        if (optimize_pose(cur_, cam_, pyr_) < 10) continue;
        for (size_t i = 0; i < cur_.mps.size(); i++)
            if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;
        if (!track_local_map() || n_inliers_ < p_.reloc_min_inliers) continue;
        out_->event("relocalized at %.6f on keyframe %ld (%d inliers)\n", cur_.t, k->id, n_inliers_);
        out_->value("track_path", 3);
        return true;
    }
    return false;
}

void System::update_local_map()
{
    std::vector<int> cnt;
    std::vector<KeyFrame *> touched;
    touched.reserve(64);
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        MapPoint *p = cur_.mps[i];
        if (!p) continue;
        if (p->bad) {
            cur_.mps[i] = nullptr;
            continue;
        }
        for (const auto &o : p->obs) {
            const size_t id = (size_t)o.first->id;
            if (id >= cnt.size()) cnt.resize(id + 64, 0);
            if (cnt[id]++ == 0) touched.push_back(o.first);
        }
    }
    local_kfs_.clear();
    KeyFrame *best = nullptr;
    int wbest = 0;
    std::vector<std::pair<KeyFrame *, int>> v;
    v.reserve(touched.size());
    for (KeyFrame *k : touched) v.emplace_back(k, cnt[(size_t)k->id]);
    if (p_.local_kf_cap > 0) {
        std::sort(v.begin(), v.end(), [](const auto &a, const auto &b) {
            return a.second != b.second ? a.second > b.second : a.first->id < b.first->id;
        });
        for (auto &c : v) {
            if (c.first->bad) continue;
            if (c.second > wbest) wbest = c.second, best = c.first;
            if ((int)local_kfs_.size() >= p_.local_kf_cap) break;
            local_kfs_.push_back(c.first);
            c.first->local_track_for = cur_.id;
        }
        const size_t n1 = local_kfs_.size();
        for (size_t i = 0; i < n1 && (int)local_kfs_.size() < p_.local_kf_cap; i++)
            for (auto *k : local_kfs_[i]->best_covis(10))
                if (!k->bad && k->local_track_for != cur_.id) {
                    k->local_track_for = cur_.id;
                    local_kfs_.push_back(k);
                    break;
                }
    } else {
        std::sort(v.begin(), v.end(), [](const auto &a, const auto &b) { return a.first->id < b.first->id; });
        for (auto &c : v) {
            if (c.first->bad) continue;
            local_kfs_.push_back(c.first);
            c.first->local_track_for = cur_.id;
            if (c.second > wbest) wbest = c.second, best = c.first;
        }
        const size_t n1 = local_kfs_.size();
        for (size_t i = 0; i < n1 && (int)local_kfs_.size() < p_.local_kf_max; i++)
            for (auto *k : local_kfs_[i]->best_covis(10))
                if (!k->bad && k->local_track_for != cur_.id) {
                    k->local_track_for = cur_.id;
                    local_kfs_.push_back(k);
                    break;  // ORB-SLAM: one new neighbour per keyframe
                }
    }
    if (best) ref_kf_ = best, cur_.ref = best;
    local_mps_.clear();
    for (auto *k : local_kfs_)
        for (auto *p : k->mps)
            if (p && !p->bad && p->local_for != cur_.id) {
                p->local_for = cur_.id;
                local_mps_.push_back(p);
            }
    std::sort(local_mps_.begin(), local_mps_.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });
}

void System::search_local_points()
{
    for (auto *p : cur_.mps)
        if (p && !p->bad) {
            p->n_visible++;
            p->last_frame_seen = cur_.id;
            p->track_frame = -1;
        }
    const Vec3 Ow = cur_.T_cw.center();
    int n_vis = 0;
    for (auto *p : local_mps_) {
        if (p->last_frame_seen == cur_.id || p->bad) continue;
        const Vec3 Xc = p->bearing_only ? Vec3(cur_.T_cw.R * p->X) : (cur_.T_cw * p->X);
        if (Xc.z() <= 0) continue;
        const Vec2 pixel = cam_.raw_search ? cam_.project_distorted(Xc) : cam_.project(Xc);
        if (!cam_.search_visible(pixel)) continue;
        if (!p->bearing_only) {
            const Vec3 v = p->X - Ow;
            const double d = v.norm();
            if (d < 0.8 * p->min_dist || d > 1.2 * p->max_dist) continue;
            if (p->normal.dot(v) < 0.5 * d) continue;
        }
        p->track_frame = cur_.id;
        p->n_visible++;
        p->n_consec_miss++;
        n_vis++;
    }
    double th = p_.gftt ? p_.gftt_radius : 1.0;
    if (p_.track_cov_radius && have_cov_) {
        const double sp = std::sqrt(std::max(0.0, last_cov_wb_.topLeftCorner<3, 3>().trace()));
        const double sr = std::sqrt(std::max(0.0, last_cov_wb_.bottomRightCorner<3, 3>().trace()));
        const double ref_d = ref_kf_ ? std::max(0.5, ref_kf_->median_depth()) : 2.0;
        const double sig_px = cam_.fx * (sp / ref_d + sr);
        const double scale_r = std::max(0.75, std::min(2.0, sig_px / 3.0));
        th *= scale_r;
    }
    if (n_vis > 0) matcher_.search_local(cur_, local_mps_, th);
}

bool System::track_local_map()
{
    update_local_map();
    search_local_points();
    opt_pose();
    if (p_.track_dyn_mask) update_dyn_mask();
    n_inliers_ = 0;
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        MapPoint *p = cur_.mps[i];
        if (!p) continue;
        if (!cur_.outlier[i]) {
            p->n_found++;
            p->n_consec_miss = 0;
            n_inliers_++;
        }
    }
    out_->value("n_local_kf", (double)local_kfs_.size());
    if (!local_kfs_.empty()) {
        std::vector<double> age;
        for (auto *k : local_kfs_) age.push_back(cur_.t - k->t);
        std::sort(age.begin(), age.end());
        out_->value("lkf_age_med", age[age.size() / 2]);
        out_->value("lkf_age_max", age.back());
    }
    if (ref_kf_) out_->value("ref_age", cur_.t - ref_kf_->t);
    out_->value("n_local_mp", (double)local_mps_.size());
    return n_inliers_ >= p_.min_inliers;
}

bool System::need_keyframe() const
{
    const long since = cur_.id - last_kf_frame_;
    const int min_obs = map_.n_keyframes() <= 2 ? 2 : 3;
    const int ref_n = ref_kf_ ? ref_kf_->n_tracked(min_obs) : 0;
    // rate limit, unless tracking is weakening (a keyframe then keeps the map attached)
    const bool weak = n_inliers_ < p_.kf_weak_ratio * ref_n;
    const bool young = (int)map_.n_keyframes() < p_.kf_young_kfs;  // a fresh map needs keyframes fast
    if (since < p_.kf_min_frames && !weak && !young) return false;
    // geometric gate: a keyframe this close to the last one adds no depth information (short
    // baselines bias new points, M1 report 5), whatever the time since
    if (p_.kf_min_baseline > 0 && !weak && !young) {
        const KeyFrame *lk = last_kf_ && !last_kf_->bad ? last_kf_ : ref_kf_;
        if (lk) {
            const double b = (cur_.T_cw.center() - lk->T_cw.center()).norm() / std::max(1e-6, lk->median_depth());
            if (b < p_.kf_min_baseline) return false;
        }
    }
    const bool c1 = since >= p_.kf_max_frames;
    const bool c2 = n_inliers_ < p_.kf_ref_ratio * ref_n && n_inliers_ > 15;
    return (c1 && n_inliers_ > 15) || c2;
}

double System::fast_lap_var(const cv::Mat &img)
{
    if (img.empty() || img.type() != CV_8UC1 || img.rows < 16 || img.cols < 16) return 0.0;
    const int step = (int)img.step;
    const int h = img.rows, w = img.cols;
    const int y0 = std::max(1, h / 8), y1 = std::min(h - 1, h - h / 8);
    const int x0 = std::max(1, w / 8), x1 = std::min(w - 1, w - w / 8);
    double s = 0.0, s2 = 0.0;
    int n = 0;
    for (int y = y0; y < y1; y += 4) {
        const uint8_t *rm = img.data + (size_t)(y - 1) * step;
        const uint8_t *rc = img.data + (size_t)y * step;
        const uint8_t *rp = img.data + (size_t)(y + 1) * step;
        for (int x = x0; x < x1; x += 4) {
            const double v = (double)(4 * (int)rc[x] - (int)rc[x - 1] - (int)rc[x + 1] - (int)rm[x] - (int)rp[x]);
            s += v;
            s2 += v * v;
            n++;
        }
    }
    if (n < 16) return 0.0;
    const double mu = s / n;
    return std::max(0.0, s2 / n - mu * mu);
}

bool System::need_keyframe_dc(double sharp_scale) const
{
    if (cur_.id - last_kf_frame_ >= p_.kf_max_frames || n_inliers_ < p_.kf_dc_min) return true;
    if (p_.kf_dc_no_gap_rec && p_.vi_ba_gap_rec_s > 0.0 && vi_gap_rec_until_ > 0.0 && cur_.t <= vi_gap_rec_until_) return true;
    if (p_.kf_dc_max_s > 0.0 && last_kf_ && !last_kf_->bad && cur_.t - last_kf_->t >= p_.kf_dc_max_s * sharp_scale) return true;
    if (p_.kf_dc_max_base > 0.0 || p_.kf_dc_max_rot > 0.0) {
        if (!last_kf_ || last_kf_->bad) return true;
        if (p_.kf_dc_max_base > 0.0) {
            const double b = (cur_.T_cw.center() - last_kf_->T_cw.center()).norm() / std::max(1e-6, last_kf_->median_depth());
            if (b >= p_.kf_dc_max_base * sharp_scale) return true;
        }
        if (p_.kf_dc_max_rot > 0.0) {
            const Mat3 dR = cur_.T_cw.R * last_kf_->T_cw.R.transpose();
            const double c = std::max(-1.0, std::min(1.0, 0.5 * (dR.trace() - 1.0)));
            const double rot_deg = std::acos(c) * (180.0 / M_PI);
            if (rot_deg >= p_.kf_dc_max_rot * sharp_scale) return true;
        }
    }
    if (p_.kf_dc_min_covis != 0 || p_.kf_dc_last_ratio > 0.0) {
        const int target_covis = p_.kf_dc_min_covis < 0 ? p_.ba.max_free : p_.kf_dc_min_covis;
        std::vector<int> cnt;
        int n_covis = 0;
        int shared_last = 0;
        const long last_id = (last_kf_ && !last_kf_->bad) ? last_kf_->id : -1;
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            const MapPoint *p = cur_.mps[i];
            if (!p || p->bad || cur_.outlier[i]) continue;
            for (const auto &o : p->obs) {
                const KeyFrame *k = o.first;
                if (!k || k->bad) continue;
                if (k->id == last_id) shared_last++;
                if (target_covis > 0) {
                    const size_t id = (size_t)k->id;
                    if (id >= cnt.size()) cnt.resize(id + 64, 0);
                    if (++cnt[id] == 15) n_covis++;
                }
            }
        }
        if (target_covis > 0 && n_covis < target_covis) return true;
        if (p_.kf_dc_last_ratio > 0.0) {
            if (!last_kf_ || last_kf_->bad) return true;
            const int last_n = last_kf_->n_tracked(1);
            if (shared_last < p_.kf_dc_last_ratio * last_n) return true;
        }
    }
    if (p_.kf_dc_min_cells > 0 && cur_.f) {
        uint64_t occ = 0;
        int n_occ = 0;
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            const MapPoint *p = cur_.mps[i];
            if (!p || p->bad || cur_.outlier[i]) continue;
            const uint64_t bit = uint64_t(1) << dyn_cell(cur_.f->kps[i].pt);
            if (!(occ & bit)) {
                occ |= bit;
                n_occ++;
            }
        }
        if (n_occ < p_.kf_dc_min_cells) return true;
    }
    if (p_.kf_dc_ratio <= 0.0) return false;
    const int min_obs = map_.n_keyframes() <= 2 ? 2 : 3;
    if (p_.kf_dc_grid_mode == 1 && cur_.f) {
        if (!ref_kf_ || !ref_kf_->f) return false;
        int cur_cnt[48] = {}, ref_cnt[48] = {};
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            const MapPoint *p = cur_.mps[i];
            if (!p || p->bad || cur_.outlier[i]) continue;
            cur_cnt[dyn_cell(cur_.f->kps[i].pt)]++;
        }
        for (size_t i = 0; i < ref_kf_->mps.size(); i++) {
            const MapPoint *p = ref_kf_->mps[i];
            if (!p || p->bad || (int)p->obs.size() < min_obs) continue;
            ref_cnt[dyn_cell(ref_kf_->f->kps[i].pt)]++;
        }
        const int cap = p_.kf_dc_grid_cap;
        int cur_sum = 0, ref_sum = 0;
        for (int c = 0; c < 48; c++) {
            cur_sum += std::min(cur_cnt[c], cap);
            ref_sum += std::min(ref_cnt[c], cap);
        }
        return ref_sum > 0 && cur_sum < p_.kf_dc_ratio * ref_sum;
    }
    if ((p_.kf_dc_grid_mode == 2 || p_.kf_dc_grid_mode == 3) && cur_.f) {
        int inl_cnt[48] = {}, kp_cnt[48] = {};
        for (size_t i = 0; i < cur_.f->kps.size(); i++) {
            const int c = dyn_cell(cur_.f->kps[i].pt);
            kp_cnt[c]++;
            if (i < cur_.mps.size()) {
                const MapPoint *p = cur_.mps[i];
                if (p && !p->bad && !cur_.outlier[i]) inl_cnt[c]++;
            }
        }
        const int cap = p_.kf_dc_grid_cap;
        if (p_.kf_dc_grid_mode == 2) {
            int inl_sum = 0, kp_sum = 0;
            for (int c = 0; c < 48; c++) {
                inl_sum += std::min(inl_cnt[c], cap);
                kp_sum += std::min(kp_cnt[c], cap);
            }
            return kp_sum > 0 && inl_sum < p_.kf_dc_ratio * kp_sum;
        }
        const int kp_min = std::max(cap, 3);
        int ok_cells = 0, tex_cells = 0;
        for (int c = 0; c < 48; c++) {
            if (kp_cnt[c] >= kp_min) {
                tex_cells++;
                if (inl_cnt[c] >= cap) ok_cells++;
            }
        }
        return tex_cells > 0 && ok_cells < p_.kf_dc_ratio * tex_cells;
    }
    if ((p_.kf_dc_grid_mode == 4 || p_.kf_dc_grid_mode == 5 || p_.kf_dc_grid_mode == 6) && cur_.f) {
        if (!ref_kf_ || !ref_kf_->f) return false;
        const bool use_nxn = p_.kf_dc_grid_mode == 6 || p_.kf_dc_grid_n >= 2;
        if (!use_nxn) {
            int cur_cnt[48] = {}, ref_cnt[48] = {};
            for (size_t i = 0; i < cur_.mps.size(); i++) {
                const MapPoint *p = cur_.mps[i];
                if (!p || p->bad || cur_.outlier[i]) continue;
                cur_cnt[dyn_cell(cur_.f->kps[i].pt)]++;
            }
            for (size_t i = 0; i < ref_kf_->mps.size(); i++) {
                const MapPoint *p = ref_kf_->mps[i];
                if (!p || p->bad || (int)p->obs.size() < min_obs) continue;
                ref_cnt[dyn_cell(ref_kf_->f->kps[i].pt)]++;
            }
            double cur_sum = 0.0, ref_sum = 0.0;
            for (int c = 0; c < 48; c++) {
                if (cur_cnt[c] > 0) cur_sum += std::sqrt((double)cur_cnt[c]);
                if (ref_cnt[c] > 0) ref_sum += std::sqrt((double)ref_cnt[c]);
            }
            if (ref_sum > 0.0 && cur_sum < p_.kf_dc_ratio * ref_sum) return true;
            if (p_.kf_dc_grid_mode == 5) {
                // 4-quadrant (4x3 cells each) uncovered-texture hole guard.
                int kp_q[4] = {}, inl_q[4] = {}, ref_q[4] = {};
                for (size_t i = 0; i < cur_.f->kps.size(); i++) {
                    const int c = dyn_cell(cur_.f->kps[i].pt);
                    const int q = ((c / 8) >= 3 ? 2 : 0) + ((c % 8) >= 4 ? 1 : 0);
                    kp_q[q]++;
                }
                for (int c = 0; c < 48; c++) {
                    const int q = ((c / 8) >= 3 ? 2 : 0) + ((c % 8) >= 4 ? 1 : 0);
                    inl_q[q] += cur_cnt[c];
                    ref_q[q] += ref_cnt[c];
                }
                const bool can_new = cur_.id - last_kf_frame_ >= 4;
                for (int q = 0; q < 4; q++) {
                    if (kp_q[q] >= 50 && ((ref_q[q] >= 12 && inl_q[q] * 10 < 3 * ref_q[q]) || (inl_q[q] < 6 && can_new)))
                        return true;
                }
            }
            return false;
        }
        const int N = (p_.kf_dc_grid_mode == 6) ? (p_.kf_dc_grid_n >= 3 ? p_.kf_dc_grid_n : 5) : p_.kf_dc_grid_n;
        const int cells = N * N;
        const int w = std::max(1, cam_.width);
        const int h = std::max(1, cam_.height);
        auto cell_of = [&](const cv::Point2f &pt) {
            const int gx = std::max(0, std::min(N - 1, (int)(pt.x * (float)N / (float)w)));
            const int gy = std::max(0, std::min(N - 1, (int)(pt.y * (float)N / (float)h)));
            return gy * N + gx;
        };
        int cur_cnt[64] = {}, ref_cnt[64] = {}, kp_cnt[64] = {};
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            const MapPoint *p = cur_.mps[i];
            if (!p || p->bad || cur_.outlier[i]) continue;
            cur_cnt[cell_of(cur_.f->kps[i].pt)]++;
        }
        for (size_t i = 0; i < ref_kf_->mps.size(); i++) {
            const MapPoint *p = ref_kf_->mps[i];
            if (!p || p->bad || (int)p->obs.size() < min_obs) continue;
            ref_cnt[cell_of(ref_kf_->f->kps[i].pt)]++;
        }
        double cur_sum = 0.0, ref_sum = 0.0;
        for (int c = 0; c < cells; c++) {
            if (cur_cnt[c] > 0) cur_sum += std::sqrt((double)cur_cnt[c]);
            if (ref_cnt[c] > 0) ref_sum += std::sqrt((double)ref_cnt[c]);
        }
        if (ref_sum > 0.0 && cur_sum < p_.kf_dc_ratio * ref_sum) return true;
        if (p_.kf_dc_grid_mode == 4) return false;
        for (size_t i = 0; i < cur_.f->kps.size(); i++) kp_cnt[cell_of(cur_.f->kps[i].pt)]++;
        const bool can_new = cur_.id - last_kf_frame_ >= 4;
        if (p_.kf_dc_grid_mode == 5) {
            const int kp_min = std::max(6, 200 / cells);
            const int ref_min = std::max(2, 48 / cells);
            const int inl_min = std::max(2, 24 / cells);
            int starved = 0;
            for (int c = 0; c < cells; c++) {
                if (kp_cnt[c] >= kp_min && ((ref_cnt[c] >= ref_min && cur_cnt[c] * 10 < 3 * ref_cnt[c]) || (cur_cnt[c] < inl_min && can_new)))
                    starved++;
            }
            return starved >= std::max(1, cells / 4);
        }
        // mode 6: 3-of-4 outer border sides support guard on the NxN grid.
        int side_kp[4] = {}, side_inl[4] = {}, side_ref[4] = {}, side_cells_ok[4] = {};
        for (int gy = 0; gy < N; gy++) {
            for (int gx = 0; gx < N; gx++) {
                const int c = gy * N + gx;
                auto add_side = [&](int s) {
                    side_kp[s] += kp_cnt[c];
                    side_inl[s] += cur_cnt[c];
                    side_ref[s] += ref_cnt[c];
                    if (cur_cnt[c] >= 2) side_cells_ok[s]++;
                };
                if (gy == 0) add_side(0);
                if (gy == N - 1) add_side(1);
                if (gx == 0) add_side(2);
                if (gx == N - 1) add_side(3);
            }
        }
        int tex_sides = 0, ok_sides = 0;
        for (int s = 0; s < 4; s++) {
            if (side_kp[s] < 30) continue;
            tex_sides++;
            const bool ok_now = (side_cells_ok[s] >= 2 || side_inl[s] >= 6) && (side_ref[s] < 12 || side_inl[s] * 4 >= side_ref[s]);
            if (ok_now || (side_ref[s] < 12 && !can_new)) ok_sides++;
        }
        return tex_sides > 0 && ok_sides < std::min(3, tex_sides);
    }
    if ((p_.kf_dc_grid_mode == 7 || p_.kf_dc_grid_mode == 8 || p_.kf_dc_grid_mode == 9) && cur_.f) {
        if (!ref_kf_ || !ref_kf_->f) return false;
        const int nx = p_.kf_dc_grid_n >= 2 ? p_.kf_dc_grid_n : 6;
        const int ny = p_.kf_dc_grid_n >= 2 ? p_.kf_dc_grid_n : 4;
        const int cells = nx * ny;
        const int w = std::max(1, cam_.width);
        const int h = std::max(1, cam_.height);
        const float inv_w = 1.0f / (float)w, inv_h = 1.0f / (float)h;
        auto cell_of = [&](const cv::Point2f &pt) {
            const int gx = std::max(0, std::min(nx - 1, (int)(pt.x * (float)nx * inv_w)));
            const int gy = std::max(0, std::min(ny - 1, (int)(pt.y * (float)ny * inv_h)));
            return gy * nx + gx;
        };
        const int kp_min = std::max(4, 150 / cells);
        const bool can_new = cur_.id - last_kf_frame_ >= 4;
        int kp_cnt[64] = {}, inl_cnt[64] = {}, ref_cnt[64] = {};
        for (size_t i = 0; i < cur_.f->kps.size(); i++) kp_cnt[cell_of(cur_.f->kps[i].pt)]++;
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            const MapPoint *p = cur_.mps[i];
            if (!p || p->bad || cur_.outlier[i]) continue;
            inl_cnt[cell_of(cur_.f->kps[i].pt)]++;
        }
        for (size_t i = 0; i < ref_kf_->mps.size(); i++) {
            const MapPoint *p = ref_kf_->mps[i];
            if (!p || p->bad || (int)p->obs.size() < min_obs) continue;
            ref_cnt[cell_of(ref_kf_->f->kps[i].pt)]++;
        }
        if (p_.kf_dc_grid_mode == 7 || p_.kf_dc_grid_mode == 9) {
            int ref_kp_cnt[64] = {};
            for (size_t i = 0; i < ref_kf_->f->kps.size(); i++) ref_kp_cnt[cell_of(ref_kf_->f->kps[i].pt)]++;
            const int cap = p_.kf_dc_grid_cap;
            const bool soft_sat = p_.kf_dc_grid_mode == 9;
            auto cell_cov = [&](int cnt) {
                return soft_sat ? ((double)cnt / (double)(cnt + cap)) : (std::min(cnt, cap) / (double)cap);
            };
            double cur_cov = 0.0, ref_cov = 0.0;
            int cur_tex = 0, ref_tex = 0;
            for (int c = 0; c < cells; c++) {
                if (kp_cnt[c] >= kp_min) {
                    cur_tex++;
                    cur_cov += cell_cov(inl_cnt[c]);
                }
                if (ref_kp_cnt[c] >= kp_min) {
                    ref_tex++;
                    ref_cov += cell_cov(ref_cnt[c]);
                }
            }
            if (cur_tex > 0 && ref_tex > 0 && ref_cov > 0.0 && (cur_cov / cur_tex) < p_.kf_dc_ratio * (ref_cov / ref_tex))
                return true;
            // Relative 2D minor-axis spread guard (anti-collinearity).
            auto minor_std = [&](bool only_inl) {
                double sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0, syy = 0.0;
                int n = 0;
                const size_t N = only_inl ? std::min(cur_.mps.size(), cur_.f->kps.size()) : cur_.f->kps.size();
                for (size_t i = 0; i < N; i++) {
                    if (only_inl) {
                        const MapPoint *p = cur_.mps[i];
                        if (!p || p->bad || cur_.outlier[i]) continue;
                    }
                    const double x = cur_.f->kps[i].pt.x * inv_w;
                    const double y = cur_.f->kps[i].pt.y * inv_h;
                    sx += x, sy += y, sxx += x * x, sxy += x * y, syy += y * y;
                    n++;
                }
                if (n < 6) return -1.0;
                const double inv_n = 1.0 / n;
                const double mx = sx * inv_n, my = sy * inv_n;
                const double cxx = sxx * inv_n - mx * mx;
                const double cyy = syy * inv_n - my * my;
                const double cxy = sxy * inv_n - mx * my;
                const double tr = cxx + cyy;
                const double disc = std::sqrt(std::max(0.0, (cxx - cyy) * (cxx - cyy) + 4.0 * cxy * cxy));
                return std::sqrt(std::max(0.0, 0.5 * (tr - disc)));
            };
            const double smin_kp = minor_std(false);
            const double smin_cur = minor_std(true);
            return can_new && smin_kp >= 0.12 && smin_cur >= 0.0 && smin_cur < 0.65 * smin_kp;
        }
        // mode 8: 6-DoF Fisher info gain (pose_cov_gain) + sqrt density backstop.
        double cur_sum = 0.0, ref_sum = 0.0;
        for (int c = 0; c < cells; c++) {
            if (inl_cnt[c] > 0) cur_sum += std::sqrt((double)inl_cnt[c]);
            if (ref_cnt[c] > 0) ref_sum += std::sqrt((double)ref_cnt[c]);
        }
        if (ref_sum > 0.0 && cur_sum < p_.kf_dc_ratio * ref_sum) return true;
        int cell_taken[64] = {};
        std::vector<int> extra_kps;
        extra_kps.reserve(cells * 3);
        for (size_t i = 0; i < cur_.f->kps.size(); i++) {
            const bool tracked = i < cur_.mps.size() && cur_.mps[i] && !cur_.mps[i]->bad && !cur_.outlier[i];
            if (tracked) continue;
            const int c = cell_of(cur_.f->kps[i].pt);
            if (kp_cnt[c] >= kp_min && inl_cnt[c] < 2 && (ref_cnt[c] >= 2 || can_new) && cell_taken[c] < 3) {
                cell_taken[c]++;
                extra_kps.push_back((int)i);
            }
        }
        if (!extra_kps.empty()) {
            double d_med = ref_kf_->median_depth();
            if (!(d_med > 0.1)) d_med = (last_kf_ && !last_kf_->bad) ? last_kf_->median_depth() : 2.0;
            if (!(d_med > 0.1)) d_med = 2.0;
            const double g = pose_cov_gain(cur_, cam_, pyr_, extra_kps, d_med);
            if (g >= p_.kf_dc_cov_gain) return true;
        }
        return false;
    }
    const int ref_n = ref_kf_ ? ref_kf_->n_tracked(min_obs) : 0;
    return n_inliers_ < p_.kf_dc_ratio * ref_n;
}

bool System::oracle_kf_hook(const cv::Mat &img, bool want_kf)
{
    if (!oracle_init_) {
        oracle_init_ = true;
        const char *pe = std::getenv("LS_KF_PROBE");
        if (pe && *pe && std::string(pe) != "0") {
            oracle_probe_ = true;
            oracle_probe_f_ = out_->aux("kf_probe.csv");
            if (oracle_probe_f_)
                std::fputs("frame_id,t,want_kf,n_inliers,ref_n3,last_n1,shared_last,n_covis,n_occ,dt_kf,base,rot_deg,flow_p90,lap_var\n",
                           oracle_probe_f_);
        }
        const char *ae = std::getenv("LS_KF_ALLOW");
        if (ae && *ae) {
            std::ifstream fin(ae);
            if (!fin) throw std::runtime_error(std::string("LS_KF_ALLOW: cannot open ") + ae);
            long fid = 0;
            while (fin >> fid) oracle_allow_ids_.push_back(fid);
            std::sort(oracle_allow_ids_.begin(), oracle_allow_ids_.end());
            oracle_allow_ids_.erase(std::unique(oracle_allow_ids_.begin(), oracle_allow_ids_.end()), oracle_allow_ids_.end());
            oracle_allow_on_ = true;
        }
    }
    if (!oracle_probe_ && !oracle_allow_on_) return want_kf;
    bool res = want_kf;
    if (oracle_allow_on_) {
        if (oracle_allow_idx_ < oracle_allow_ids_.size() && cur_.id >= oracle_allow_ids_[oracle_allow_idx_]) {
            res = true;
            while (oracle_allow_idx_ < oracle_allow_ids_.size() && oracle_allow_ids_[oracle_allow_idx_] <= cur_.id)
                oracle_allow_idx_++;
        } else {
            res = false;
        }
    }
    if (oracle_probe_ && oracle_probe_f_) {
        std::vector<int> cnt;
        int n_covis = 0, shared_last = 0;
        const long last_id = (last_kf_ && !last_kf_->bad) ? last_kf_->id : -1;
        uint64_t occ = 0;
        int n_occ = 0;
        for (size_t i = 0; i < cur_.mps.size(); i++) {
            const MapPoint *p = cur_.mps[i];
            if (!p || p->bad || cur_.outlier[i]) continue;
            if (cur_.f) {
                const uint64_t bit = uint64_t(1) << dyn_cell(cur_.f->kps[i].pt);
                if (!(occ & bit)) { occ |= bit; n_occ++; }
            }
            for (const auto &o : p->obs) {
                const KeyFrame *k = o.first;
                if (!k || k->bad) continue;
                if (k->id == last_id) shared_last++;
                const size_t id = (size_t)k->id;
                if (id >= cnt.size()) cnt.resize(id + 64, 0);
                if (++cnt[id] == 15) n_covis++;
            }
        }
        const int min_obs = map_.n_keyframes() <= 2 ? 2 : 3;
        const int ref_n3 = ref_kf_ ? ref_kf_->n_tracked(min_obs) : 0;
        const int last_n1 = (last_kf_ && !last_kf_->bad) ? last_kf_->n_tracked(1) : 0;
        double dt_kf = 0.0, base = 0.0, rot_deg = 0.0;
        if (last_kf_ && !last_kf_->bad) {
            dt_kf = cur_.t - last_kf_->t;
            base = (cur_.T_cw.center() - last_kf_->T_cw.center()).norm() / std::max(1e-6, last_kf_->median_depth());
            const Mat3 dR = cur_.T_cw.R * last_kf_->T_cw.R.transpose();
            const double c = std::max(-1.0, std::min(1.0, 0.5 * (dR.trace() - 1.0)));
            rot_deg = std::acos(c) * (180.0 / M_PI);
        }
        double lap_var = 0.0;
        if (!img.empty()) {
            cv::Mat lap;
            cv::Laplacian(img, lap, CV_32F);
            cv::Scalar mu, sd;
            cv::meanStdDev(lap, mu, sd);
            lap_var = sd[0] * sd[0];
        }
        std::fprintf(oracle_probe_f_, "%ld,%.6f,%d,%d,%d,%d,%d,%d,%d,%.4f,%.4f,%.2f,%.2f,%.1f\n",
                     cur_.id, cur_.t, res ? 1 : 0, n_inliers_, ref_n3, last_n1, shared_last, n_covis, n_occ,
                     dt_kf, base, rot_deg, last_flow_p90_, lap_var);
    }
    return res;
}

KeyFrame *System::create_keyframe()
{
    KeyFrame *kf = map_.new_keyframe();
    kf->frame_id = cur_.id, kf->t = cur_.t, kf->T_cw = cur_.T_cw, kf->f = cur_.f;
    kf->lineage = ref_kf_ ? ref_kf_->lineage : 0;
    kf->loop_skip = cur_.t < wb_noloop_until_;
    kf->mps.assign(cur_.f->size(), nullptr);
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        MapPoint *p = cur_.mps[i];
        if (!p || p->bad || cur_.outlier[i]) continue;
        map_.add_obs(p, kf, (int)i);
        map_.add_descriptor(p, kf, (int)i, pyr_);
        map_.update_normal_depth(p, pyr_);
    }
    map_.update_covis(kf);
    ref_kf_ = kf;
    last_kf_ = kf;
    cur_.ref = kf;
    last_kf_frame_ = cur_.id;
    return kf;
}

int System::dyn_cell(const cv::Point2f &pt) const
{
    const int gx = std::max(0, std::min(7, (int)(pt.x * 8.0f / std::max(1, cam_.width))));
    const int gy = std::max(0, std::min(5, (int)(pt.y * 6.0f / std::max(1, cam_.height))));
    return gy * 8 + gx;
}

void System::update_dyn_mask()
{
    for (int c = 0; c < 48; c++)
        if (dyn_grid_[c] > 0) dyn_grid_[c]--;
    int inl[48] = {}, outl[48] = {};
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        if (!cur_.mps[i] || cur_.mps[i]->bad) continue;
        const int c = dyn_cell(cur_.f->kps[i].pt);
        if (cur_.outlier[i]) outl[c]++;
        else inl[c]++;
    }
    for (int c = 0; c < 48; c++) {
        const int tot = inl[c] + outl[c];
        if (tot >= 4 && outl[c] * 10 >= 7 * tot) dyn_grid_[c] = 3;
    }
}

float System::grav_brief_angle() const
{
    Vec3 g_c = Vec3::Zero();
    bool ok = false;
    if (vi_done_ && have_last_) {
        g_c = last_.T_cw.R * Vec3(0.0, 0.0, -1.0);
        ok = true;
    } else if (p_.front_grav_brief == 1 && !imu_buf_.empty()) {
        Vec3 am = Vec3::Zero();
        int n = 0;
        for (const auto &s : imu_buf_)
            if (s.t >= cur_.t - 0.15 && s.t <= cur_.t + 0.01) am += Vec3(s.acc[0], s.acc[1], s.acc[2]), n++;
        if (n >= 3 && am.norm() > 2.0) {
            // raw accel points UP (+g); gravity DOWN in camera frame is -R_bc^T * acc_norm
            g_c = -cam_.T_bc.R.transpose() * am.normalized();
            ok = true;
        }
    }
    if (!ok) return 0.0f;
    if (std::hypot(g_c.x(), g_c.y()) < 0.25) return 0.0f;
    return (float)std::atan2(-g_c.x(), g_c.y());
}

System::~System()
{
    stop_bg();
    stop_gba();
    if (depth_on_) set_stereo(false, SE3());
}

}  // namespace ls
