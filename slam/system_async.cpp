#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <sys/resource.h>

#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ls {

namespace {
// Pin current or target pthread to a single CPU core and apply FreeRTOS-like 3-tier priority.
// tier: 1 = High (Frontend 30 Hz), 2 = Mid (Local BA / Loop), 3 = Low (Global BA).
void apply_dsp_thread_sched(pthread_t th, bool is_self, int core, int tier, const char *name)
{
    if (core < 0) return;
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(core, &set);
    pthread_setaffinity_np(th, sizeof(set), &set);

    const int fifo_prio = (tier == 1) ? 50 : (tier == 2 ? 30 : 10);
    sched_param sp{};
    sp.sched_priority = fifo_prio;
    if (pthread_setschedparam(th, SCHED_FIFO, &sp) == 0) {
        std::fprintf(stderr, "[dsp-sim] %s -> core %d, SCHED_FIFO prio %d\n", name, core, fifo_prio);
        return;
    }
    if (is_self) {
        if (tier == 3) {
            sp.sched_priority = 0;
            if (pthread_setschedparam(th, SCHED_IDLE, &sp) == 0) {
                std::fprintf(stderr, "[dsp-sim] %s -> core %d, SCHED_IDLE\n", name, core);
                return;
            }
        }
        const int nice_val = (tier == 1) ? 0 : (tier == 2 ? 10 : 19);
        setpriority(PRIO_PROCESS, 0, nice_val);
        std::fprintf(stderr, "[dsp-sim] %s -> core %d, SCHED_OTHER nice %+d\n", name, core, nice_val);
    }
}
}  // namespace

void System::set_dsp_sim_core(int core)
{
    dsp_sim_core_.store(core, std::memory_order_release);
    if (core < 0) return;
    apply_dsp_thread_sched(pthread_self(), true, core, 1, "Frontend(High)");
    if (bg_thread_.joinable()) apply_dsp_thread_sched(bg_thread_.native_handle(), false, core, 2, "LocalBA(Mid)");
    if (gba_thread_.joinable()) apply_dsp_thread_sched(gba_thread_.native_handle(), false, core, 3, "GlobalBA(Low)");
}

void System::run_kf_backend(KeyFrame *kf)
{
    const auto viz_start = viz_ ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    if (p_.loop_gba > 0) loop_try_commit_gba(kf);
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
    if (!bg_ctx_) {  // async: the foreground takes the keyframe state at the hand-over
        if (p_.track_vi_bg && vi_done_ && !kf->bad && kf->has_imu && kf->bg.allFinite() && kf->bg.norm() < 0.5) gyro_bias_ = kf->bg;
        vi_frame_update(true, kf);
    }
    if (viz_) viz_->on_timing(VizTimingLane::Keyframe, static_cast<float>(ms_since(viz_start)));
}

void System::bg_worker_loop()
{
    Output::set_bg_thread(true);
    int applied_core = -1;
    for (;;) {
        KeyFrame *kf = nullptr;
        {
            std::unique_lock<std::mutex> lk(bg_mtx_);
            bg_cv_.wait(lk, [&]() { return bg_stop_ || bg_kf_ != nullptr; });
            if (bg_stop_ && !bg_kf_) break;
            kf = bg_kf_;
        }
        const int c = dsp_sim_core_.load(std::memory_order_acquire);
        if (c >= 0 && c != applied_core) {
            apply_dsp_thread_sched(pthread_self(), true, c, 2, "LocalBA(Mid)");
            applied_core = c;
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
    bg_frame_t_.setZero();
    bg_frame_change_ = false;
    bg_lidar_reset_ = false;
    bg_frame_what_.clear();
    bg_seed_mps_ = klt_mps_;
    std::memcpy(bg_dyn_grid_, dyn_grid_, sizeof dyn_grid_);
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
    const Vec3 bt = bg_frame_t_;
    const bool has_bt = bt.squaredNorm() > 0.0;
    const SE3 T0i = bg_kf_T0_.inv();
    auto fix = [&](SE3 &T) {
        if (kf_ok) {
            const SE3 rel = T * T0i;
            T = SE3(rel.R, s * rel.t) * kf->T_cw;
        } else if (bg_frame_change_) {
            const Mat3 R = T.R * Rg.transpose();
            T = SE3(R, has_bt ? Vec3(s * T.t - R * bt) : Vec3(s * T.t));
        }
    };
    fix(last_.T_cw);
    fix(cur_.T_cw);
    vel_.t *= s;
    if (bg_lidar_reset_) {
        bg_lidar_reset_ = false;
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
    if (bg_frame_change_) {
        fr_ok_ = false;
        eskf_.reset();
        svo_sharp_valid_ = false;
        if (p_.klt_revive > 0) {
            for (Vec3 &X : klt_kf_X_) X = has_bt ? Vec3(s * (Rg * X) + bt) : Vec3(s * (Rg * X));
        }
        out_->event("frame change at %.6f: %s (async hand-over, keyframe %.6f), scale %.4f\n", t, bg_frame_what_.c_str(),
                    kf ? kf->t : -1.0, s);
    }
    if (kf_ok) {
        if (p_.track_vi_bg && vi_done_ && kf->has_imu && kf->bg.allFinite() && kf->bg.norm() < 0.5) gyro_bias_ = kf->bg;
        vi_frame_update(true, kf);
        // Forward-propagate velocity (or ESKF state) to handover-corrected last_ so the next vi_frame_predict()
        // integrates only one frame instead of the full backend latency (e.g. 150+ ms).
        if (vi_done_ && fr_ok_ && have_last_ && last_.t > kf->t + 1e-6 && last_.t - kf->t <= p_.vi_ba_max_dt) {
            const std::vector<ImuSample> imu = vi_imu_to(last_.t);
            const SE3 T_wb_last = last_.T_cw.inv() * cam_.T_bc.inv();
            if (p_.track_eskf > 0 && eskf_.valid) {
                const EskfParams ep = eskf_params();
                const bool use_wheel = p_.track_eskf_wheel && p_.wheel_enable && has_wheel_;
                if (eskf_.propagate_to(last_.t, imu, imu_noise_default(), ep, use_wheel ? &odom_buf_ : nullptr, use_wheel, T_bi_, wheel_scale_)) {
                    eskf_.update_pose(T_wb_last, p_.track_eskf_vis_r * M_PI / 180.0, p_.track_eskf_vis_p, 0.0);
                    if (p_.track_eskf == 1 || p_.track_eskf == 2) {
                        fr_Rwb_ = eskf_.R;
                        fr_p_ = eskf_.p;
                        fr_v_ = eskf_.v;
                        fr_ba_ = eskf_.ba;
                        fr_bg_ = eskf_.bg;
                        fr_t_ = eskf_.t;
                    }
                }
            }
            if (p_.track_eskf == 0 || p_.track_eskf == 3) {
                ImuPreint pre;
                if (preintegrate(imu, kf->t, last_.t, kf->ba, kf->bg, imu_noise_default(), &pre)) {
                    const Vec3 G(0, 0, -9.81);
                    const Vec3 v_last = kf->v + G * pre.dt + fr_Rwb_ * pre.dv;
                    if (v_last.allFinite()) {
                        fr_Rwb_ = T_wb_last.R;
                        fr_p_ = T_wb_last.t;
                        fr_v_ = v_last;
                        fr_t_ = last_.t;
                    }
                }
            }
        }
    }
    // Follow Map::replace pointers from fuse_neighbors so valid tracks survive handover.
    auto resolve_mp = [](MapPoint *p) -> MapPoint * {
        if (!p || !p->bad) return p;
        MapPoint *r = p->replaced;
        for (int h = 0; h < 8 && r && r->bad && r->replaced; h++) r = r->replaced;
        return (r && !r->bad) ? r : nullptr;
    };
    // Adjust klt_seed_n_ against the full initial seed snapshot (not just surviving klt_mps_),
    // including culled points already dropped by KLT during bg_pending_ and deduplicated merges.
    if (!bg_seed_mps_.empty()) {
        int n_seed_init = 0;
        std::unordered_set<MapPoint *> live_seeds;
        live_seeds.reserve(bg_seed_mps_.size() * 2 + 16);
        for (MapPoint *p : bg_seed_mps_) {
            if (!p) continue;
            n_seed_init++;
            if (MapPoint *r = resolve_mp(p)) live_seeds.insert(r);
        }
        const int n_cull = std::max(0, n_seed_init - (int)live_seeds.size());
        klt_seed_n_ = std::max(0, klt_seed_n_ - n_cull);
        n_bg_seed_cull_ += n_cull;
        bg_seed_mps_.clear();
    } else {
        int n_cull = 0;
        for (MapPoint *p : klt_mps_)
            if (p && !resolve_mp(p)) n_cull++;
        klt_seed_n_ = std::max(0, klt_seed_n_ - n_cull);
        n_bg_seed_cull_ += n_cull;
    }
    std::unordered_set<MapPoint *> seen_klt;
    seen_klt.reserve(klt_mps_.size() * 2 + 16);
    for (MapPoint *&p : klt_mps_) {
        if (!p) continue;
        if (p->bad) {
            MapPoint *r = resolve_mp(p);
            if (r) n_bg_mp_rep_++;
            p = r;
        }
        if (p && !seen_klt.insert(p).second) p = nullptr;
    }
    if (p_.klt_revive > 0) {
        for (MapPoint *&p : klt_kf_mps_)
            if (p && p->bad) p = resolve_mp(p);
    }
    for (MapPoint *&p : last_.mps)
        if (p && p->bad) p = resolve_mp(p);
    for (MapPoint *&p : cur_.mps)
        if (p && p->bad) p = resolve_mp(p);
    klt_snap_X_.clear();
    klt_snap_bo_.clear();
    if (bg_frame_change_) viz_force_full_map_ = true;
    if (viz_) viz_emit_map();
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

void System::gba_worker_loop()
{
    Output::set_bg_thread(true);
    int applied_core = -1;
    for (;;) {
        GbaSnapshot snap;
        {
            std::unique_lock<std::mutex> lk(gba_mtx_);
            gba_cv_.wait(lk, [&]() { return gba_stop_ || gba_job_ready_; });
            if (gba_stop_) break;
            snap = std::move(gba_job_snap_);
            gba_job_ready_ = false;
            gba_running_ = true;
        }
        const int c = dsp_sim_core_.load(std::memory_order_acquire);
        if (c >= 0 && c != applied_core) {
            apply_dsp_thread_sched(pthread_self(), true, c, 3, "GlobalBA(Low)");
            applied_core = c;
        }
        const auto t0 = std::chrono::steady_clock::now();
        const BaStats st = solve_snapshot_gba(&snap, cam_, p_.ba.huber2, p_.loop_gba_iters,
                                              p_.loop_gba_prior_r, p_.loop_gba_prior_p, p_.loop_gba_kernel, p_.loop_gba_dof);
        const double ms = ms_since(t0);
        if (viz_) viz_->on_timing(VizTimingLane::GlobalBA, static_cast<float>(ms));
        {
            std::lock_guard<std::mutex> lk(gba_mtx_);
            gba_res_snap_ = std::move(snap);
            gba_res_stats_ = st;
            gba_res_ms_ = ms;
            gba_result_ready_ = true;
            gba_res_flag_.store(true, std::memory_order_release);
            gba_running_ = false;
        }
        gba_cv_.notify_all();
    }
    Output::set_bg_thread(false);
}

void System::stop_gba()
{
    if (!gba_thread_.joinable()) return;
    {
        std::lock_guard<std::mutex> lk(gba_mtx_);
        if (gba_job_ready_) {
            gba_job_ready_ = false;
            n_gba_discarded_++;
        }
        gba_stop_ = true;
    }
    gba_cv_.notify_all();
    gba_thread_.join();
    if (gba_result_ready_) {
        gba_total_ms_ += gba_res_ms_;
        if (gba_res_stats_.rejected) n_gba_rejected_++;
        else n_gba_discarded_++;
        gba_result_ready_ = false;
        gba_res_flag_.store(false, std::memory_order_release);
    }
}

}  // namespace ls
