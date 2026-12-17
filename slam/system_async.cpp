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

void System::run_kf_backend(KeyFrame *kf)
{
    if (p_.loop_gba > 0 && gba_pending_) loop_try_commit_gba(kf);
    local_mapping(kf);
    if (!p_.sys_async && p_.init_multi > 0 && p_.init_reuse_s > 0) {
        Frame f;
        f.id = cur_.id, f.t = cur_.t, f.f = cur_.f;
        recent_kff_.push_back(f);
        while (!recent_kff_.empty() && recent_kff_.front().t < cur_.t - p_.init_reuse_s) recent_kff_.pop_front();
    }
    if (!p_.sys_async && p_.gyro_bias_ema > 0) {
        const Mat3 R_wb = (cur_.T_cw.inv() * cam_.T_bc.inv()).R;
        const double T = cur_.t - gb_t_;
        if (gb_valid_ && T > 0.1 && T < 3.0) {
            const Eigen::AngleAxisd aa(gb_acc_.transpose() * (gb_R_wb_.transpose() * R_wb));
            if (aa.angle() < 5.0 * M_PI / 180.0) gyro_bias_ -= p_.gyro_bias_ema * (aa.angle() * aa.axis()) / T;
        }
        gb_acc_ = Mat3::Identity(), gb_R_wb_ = R_wb, gb_t_ = cur_.t, gb_valid_ = true;
    }
    if (p_.vi_init) vi_step();
    if (vi_done_ && vi_reset_.empty() && !kf->bad && kf->has_imu) {
        if (p_.health_max_vel > 0 && kf->v.norm() > p_.health_max_vel) {
            char why[96];
            std::snprintf(why, sizeof why, "health vel %.2f m/s", kf->v.norm());
            vi_reset_ = why;
        } else if (p_.health_max_ba > 0 && kf->ba.norm() > p_.health_max_ba) {
            char why[96];
            std::snprintf(why, sizeof why, "health ba %.2f m/s2", kf->ba.norm());
            vi_reset_ = why;
        } else if (p_.health_max_bg > 0 && kf->bg.norm() > p_.health_max_bg) {
            char why[96];
            std::snprintf(why, sizeof why, "health bg %.3f rad/s", kf->bg.norm());
            vi_reset_ = why;
        }
    }
    if (p_.submap_max_count > 0 && p_.submap_merge && vi_done_ && vi_reset_.empty() && !kf->bad && !submaps_.empty() &&
        (!p_.submap_merge_scale_ok || vi_scale_ok_))
        try_merge_submaps(kf);
    if (p_.loop_enable && vi_done_ && vi_reset_.empty() && !kf->bad) loop_step(kf);
    if (bg_ctx_) return;  // the foreground takes the keyframe state at the hand-over
    if (p_.track_vi_bg && vi_done_ && !kf->bad && kf->has_imu && kf->bg.allFinite() && kf->bg.norm() < 0.5) gyro_bias_ = kf->bg;
    vi_frame_update(true, kf);
}

void System::bg_worker_loop()
{
    Output::set_bg_thread(true);
    for (;;) {
        KeyFrame *kf = nullptr;
        {
            std::unique_lock<std::mutex> lk(bg_mtx_);
            bg_cv_.wait(lk, [&]() { return bg_stop_ || bg_kf_ != nullptr; });
            if (bg_stop_ && !bg_kf_) break;
            kf = bg_kf_;
        }
        const auto tb0 = std::chrono::steady_clock::now();
        bg_ctx_ = true;
        run_kf_backend(kf);
        bg_ctx_ = false;
        const double ms = ms_since(tb0);
        {
            std::lock_guard<std::mutex> lk(bg_mtx_);
            bg_last_ms_ = ms;
            bg_kf_ = nullptr;
            bg_busy_.store(false, std::memory_order_release);
        }
        bg_cv_.notify_all();
    }
    Output::set_bg_thread(false);
}

void System::launch_bg(KeyFrame *kf)
{
    bg_pending_ = true;
    bg_ho_kf_ = kf;
    bg_kf_T0_ = kf->T_cw;
    bg_vi_done0_ = vi_done_;
    bg_n_kfs0_ = map_.n_keyframes();
    bg_frame_s_ = 1.0;
    bg_frame_R_ = Mat3::Identity();
    bg_frame_change_ = false;
    bg_frame_what_.clear();
    n_bg_launch_++;
    if (p_.sys_async_sim_ms > 0) {
        // deterministic simulation: the backend runs now; the foreground sees it after the latency
        bg_kf_t_ = kf->t;
        bg_ctx_ = true;
        run_kf_backend(kf);
        bg_ctx_ = false;
        bg_sim_until_ = kf->t + 1e-3 * p_.sys_async_sim_ms;
        return;
    }
    {
        std::lock_guard<std::mutex> lk(bg_mtx_);
        bg_kf_ = kf;
        bg_kf_t_ = kf->t;
        bg_busy_.store(true, std::memory_order_release);
    }
    bg_cv_.notify_all();
}

bool System::bg_running(double t) const
{
    if (!bg_pending_) return false;
    if (p_.sys_async_sim_ms > 0) return t < bg_sim_until_;
    return bg_busy_.load(std::memory_order_acquire);
}

void System::wait_bg()
{
    if (!p_.sys_async || !bg_running(cur_.t)) return;
    n_bg_wait_++;
    if (p_.sys_async_sim_ms > 0) {
        bg_wait_ms_ += 1e3 * (bg_sim_until_ - cur_.t);
        bg_sim_until_ = cur_.t;
        return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    std::unique_lock<std::mutex> lk(bg_mtx_);
    bg_cv_.wait(lk, [&]() { return !bg_busy_.load(std::memory_order_acquire); });
    bg_wait_ms_ += ms_since(t0);
}

// sys.async: the foreground takes over a finished backend result (the backend is idle). The frames
// tracked since the launch hold poses relative to the launched keyframe's pose at launch: they keep
// that relative pose (scaled by a backend world change) on the keyframe's new pose.
void System::bg_handover(double t)
{
    if (!bg_pending_) return;
    bg_pending_ = false;
    n_bg_handover_++;
    KeyFrame *kf = bg_ho_kf_;
    bg_ho_kf_ = nullptr;
    const bool kf_ok = kf && !kf->bad;
    const double s = bg_frame_s_;
    const Mat3 Rg = bg_frame_R_;
    const SE3 T0i = bg_kf_T0_.inv();
    auto fix = [&](SE3 &T) {
        if (kf_ok) {
            const SE3 rel = T * T0i;
            T = SE3(rel.R, s * rel.t) * kf->T_cw;
        } else if (bg_frame_change_) {
            T = SE3(T.R * Rg.transpose(), s * T.t);
        }
    };
    fix(last_.T_cw);
    fix(cur_.T_cw);
    vel_.t *= s;
    if (bg_frame_change_) {
        fr_ok_ = false;
        out_->event("frame change at %.6f: %s (async hand-over, keyframe %.6f), scale %.4f\n", t, bg_frame_what_.c_str(),
                    kf ? kf->t : -1.0, s);
    }
    if (kf_ok) {
        if (p_.track_vi_bg && vi_done_ && kf->has_imu && kf->bg.allFinite() && kf->bg.norm() < 0.5) gyro_bias_ = kf->bg;
        vi_frame_update(true, kf);
    }
    // tracks of points the backend culled: sync seeding never counts them (the keyframe ratio test)
    int n_cull = 0;
    for (MapPoint *p : klt_mps_)
        if (p && p->bad) n_cull++;
    klt_seed_n_ = std::max(0, klt_seed_n_ - n_cull);
}

void System::bg_sync()
{
    if (!bg_pending_) return;
    wait_bg();
    bg_handover(cur_.t);
    vi_frame_predict();  // this frame's IMU prediction, from the keyframe state just taken over
}

void System::stop_bg()
{
    if (!bg_thread_.joinable()) return;
    wait_bg();
    {
        std::lock_guard<std::mutex> lk(bg_mtx_);
        bg_stop_ = true;
    }
    bg_cv_.notify_all();
    bg_thread_.join();
}

}  // namespace ls
