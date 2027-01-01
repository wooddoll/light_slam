// Monocular visual SLAM without IMU (dev_plan M1): ORB on every frame, motion-model / reference
// keyframe tracking, local map tracking (SearchLocalPoints), keyframe insertion, and a
// synchronous local mapping step (point culling, covisible triangulation, fusion, Ceres local
// BA, keyframe culling). Deterministic: one thread, id-ordered iteration.
//
// Tracking failure: no relocalization in M1. A lost track is retried against the reference
// keyframe; after track.lost_frames frames (or at once with <= 5 keyframes) the map is reset
// ("reset at <t>" in events.log) and the system re-initializes in a new world frame.
#ifndef LIGHT_SLAM_SYSTEM_H
#define LIGHT_SLAM_SYSTEM_H

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

#include <opencv2/core.hpp>

#include "camera.h"
#include "config.h"
#include "dataset.h"
#include "depth.h"
#include "eskf.h"
#include "frame.h"
#include "kernel/klt_kernel.h"
#include "kernel/svo_align.h"
#include "lidar2d.h"
#include "map.h"
#include "matcher.h"
#include "mih.h"
#include "optimizer.h"
#include "output.h"
#include "pnp4dof.h"
#include "pose_graph.h"
#include "vi_init.h"
#include "viz_observer.h"

namespace ls {

struct SystemParams {
    OrbParams orb;
    MatchParams match;
    MapParams map;
    BaParams ba;
    int init_min_kps = 100, init_min_matches = 100, init_min_tri = 50;
    double init_min_parallax_deg = 1.0, init_window = 100.0;
    double init_gyro_gate_deg = 0;  // reject an initialization whose rotation disagrees with the gyro
    double th_motion = 15.0;
    int min_inliers = 30, lost_frames = 20;
    int reloc_kfs = 0, reloc_min_inliers = 50;  // relocalization candidates (0 = off), acceptance
    bool vel_dt = false;          // motion model scaled by the frame gap (dropped frames)
    double jump_ratio = 0;        // suspect pose: step > ratio x predicted step (0 = off) ...
    double jump_floor = 0.005;    // ... and step > floor x reference median depth
    int jump_max = 3;             // consecutive suspect frames before one is accepted anyway
    bool gyro_pred = false;       // motion model rotation from the gyro (M2, dev_plan 2.3)
    double gyro_gate_deg = 0;     // suspect pose: tracked rotation differs from the gyro by more (0 = off)
    // KLT bridge (M2, dev_plan 2.3): ORB only on keyframe frames, KLT tracks of map points between
    bool klt = false;
    double klt_fb = 0.5;          // forward-backward limit (px; 0 = no backward pass)
    int klt_win = 21, klt_levels = 3, klt_iters = 30;
    int klt_fb_levels = -1;       // pyramid levels of the backward pass (-1: klt_levels; VINS uses 1)
    double klt_kf_ratio = 0.7;    // keyframe (ORB frame) when KLT inliers < ratio x seeded tracks
    int klt_min = 50;             // ... or fewer than this
    bool klt_keep_fallback = false;  // gftt, keyframe frame re-find fails: KLT positions become its keypoints
    bool klt_motion_map = false;  // KLT lost, last frame without descriptors: search its map points around the motion-model pose
    bool klt_fallback = false;    // keyframe frame fails but the KLT pose held: keep it as a KLT frame
    int klt_fallback_min = 0;     // klt.fallback inlier floor (0: klt.min)
    int klt_accept_min = 0;       // min KLT inliers to hand a KLT pose on (0: track.min_inliers)
    int klt_lost_keep = 0;        // >0: keep the last frame's KLT tracks for this many lost frames and track them from the last good image (0: off)
    int klt_lost_min = 25;        // klt.lost_keep: min KLT inliers of the pose that recovers a lost frame
    int klt_lost_pred = 0;        // klt.lost_keep: start pose, 0 = wheel+gyro (VI prediction as fallback), 1 = VI prediction (wheel as fallback)
    int klt_lost_gate = 1;        // klt.lost_keep: the recovering pose must agree with the wheel+gyro motion (coast_wheel_gate_ok)
    int klt_accept_gate = 0;      // 1: KLT poses below track.min_inliers must pass the wheel+gyro gate against the last frame
    double klt_blur_dps = 0;      // keyframe due but the gyro rate is above this: defer it (0: off)
    double klt_seed_radius = 1.0; // keyframe frame re-find radius factor
    int fuse_max_targets = 0;     // 0: no cap on fuse target keyframes
    int fuse_second_nbrs = 5;     // 2nd-order covisibility fan-out per 1st-order neighbor (5 = default)
    bool fuse_asym = false;       // true: project kf->mps only to 1st-order neighbors (opt-in; regressed V1_03)
    double fuse_min_cos = -1.0;   // min optical-axis dot product for 2nd-order neighbors (-1 = off)
    int init_multi = 0, init_multi_min = 2;
    bool init_multi_keep = true;  // init.multi: keep intermediate keyframes
    bool init_multi_parallax = false;  // init.multi: pick intermediate frames by parallax increment (1 = on)
    // True multi-view sliding-window KLT SfM initialization (VINS-Mono style, default off)
    bool init_sfm = false;
    int init_sfm_min_frames = 5;       // minimum window frames before attempting SfM (max W=10)
    double init_sfm_min_px = 20.0;     // minimum median pixel parallax between anchor l and newest frame
    int init_sfm_max_kfs = 5;          // max KFs promoted to initial Map
    double init_sfm_wheel_ds = 0.0;    // >0: promote temp KF by wheel linear distance (m) instead of time
    double init_sfm_wheel_min_m = 0.0; // >0: require wheel linear baseline (m) between anchor and latest frame
    double init_reuse_s = 0;      // init.multi: seconds of keyframe frames reused after a reset  // multi-frame initialization
    double gyro_bias_ema = 0;     // online gyro bias EMA weight (0: bias 0)
    bool track_vi_bg = false;     // gyro prediction bias from the VI keyframe state (M3 5a)
    bool track_vi_pred = false;   // frame pose predicted by IMU preintegration from the VI state (M3 5b)
    int track_vi_pred_mode = 0;   // 1: prediction is the motion model, 2: prior only
    double track_vi_prior_r = 0;  // ... and kept as a pose-only prior: rotation sigma (deg), 0 = no prior
    double track_vi_prior_p = 0;  // camera-centre sigma (m)
    int track_vi_prior_weak = 0;  // prior only when the prior-free solve keeps fewer inliers (0: always)
    double track_vi_coast_s = 0;  // lost: propagate IMU pose up to this many seconds for local-map projection recovery (0 = off)
    double track_coast_th_scale = 1.0;  // lost: scale of the coast projection search radii {4, 8} px (1 = unchanged)
    bool track_coast_wheel = false;  // lost: also project with a wheel+gyro predicted pose inside the coast window
    bool track_vi_motion_map = false;  // KLT failed: track_motion_map uses IMU predicted pose instead of constant velocity
    bool klt_gain = false;        // KLT exposure gain compensation
    double klt_gain_max = 0;      // skip the gain when |g - 1| is above this (0 = no limit)
    int img_eq = 0;               // brightness normalization: 0 none, 1 equalizeHist, 2 lagged LUT
    double img_eq_ema = 0.5;
    int kf_sync_mps = 0;          // 0 = off, 1 = sync new KF points into cur_.mps, 2 = sync without inflating klt_seed_n_
    bool klt_seed_local = false;  // seeded re-find fails: search the local map at the KLT pose
    bool klt_carry = true;        // keep KLT tracks the ORB frame did not re-match (if they fit its pose)
    bool klt_predict = true;      // initial flow from the motion-model pose
    int klt_pred_fast_lvl = -1;   // >=0: fast KLT pass at this max_level + fb_levels=0 when klt.predict active, full fallback on miss (-1 = off)
    bool klt_pred_distort = false;  // klt.predict: re-distort projected points for the initial LK flow (fisheye/KB4)
    int klt_revive = 0;             // revive dropped last-KF landmarks via last-KF -> cur KLT (0 = off, 1 = on)
    double klt_obs_prefer = 0.0;    // KLT+BRIEF fusion: on klt==1 frames, prefer KLT subpixel obs for same MP within px (0 = off)
    // unified detector (dev_plan M2 design b): GFTT + upright BRIEF on keyframe frames, every
    // KLT track (with or without a map point) becomes a keypoint there; implies klt
    bool gftt = false;
    double gftt_radius = 1.0;     // local map search radius factor (single level: no octave scaling)
    bool gftt_keep = true;        // tracks become keyframe keypoints (0: fresh corners, map points re-found by descriptor)
    GfttParams gftt_p;
    int kf_min_frames = 0, kf_max_frames = 20;
    double kf_weak_ratio = 0;
    int kf_young_kfs = 0;
    double kf_min_baseline = 0;  // keyframe gate: baseline to the last keyframe / its median depth
    double kf_ref_ratio = 0.9;
    // kf.decouple: a KLT-due frame re-finds map points by descriptor (pose + KLT re-seed) but becomes a
    // keyframe only when inliers < kf_dc_ratio x reference keyframe points, < kf_dc_min, or kf.max_frames
    bool kf_decouple = false;
    double kf_dc_ratio = 0.75;
    int kf_dc_grid_mode = 0;     // 0: raw n_inliers/ref_n, 1: capped 8x6 density vs ref_kf, 2: active-texture capped density vs cur kps, 3: active-texture cell coverage, 4: sqrt density vs ref_kf, 5: sqrt density + hole guard, 6: NxN sqrt density + 3-of-4 outer sides support guard, 7: self-normalized 6x4 active-texture coverage + relative 2D spread guard, 8: 6-DoF Fisher info gain (pose_cov_gain) + 6x4 sqrt density
    int kf_dc_grid_cap = 4;      // per-cell cap (mode 1/2/7) or min inliers per textured cell (mode 3)
    int kf_dc_grid_n = 0;        // 0: default (8x6 + 2x2 for mode 5, 5x5 for mode 6, 6x4 for mode 7/8); >=2: NxN macro-grid
    double kf_dc_cov_gain = 1.20; // mode 8: worst-axis 6-DoF pose std improvement ratio threshold (> 1.0)
    int kf_dc_min = 80;
    double kf_dc_max_s = 0.0;    // kf.decouple: max time between keyframes (s; 0 = off)
    int kf_dc_min_cells = 0;     // kf.decouple: min occupied 8x6 grid cells of tracked inliers (0 = off)
    int kf_dc_min_covis = 0;     // kf.decouple: min live KFs sharing >=15 inliers with cur_ (-1 = ba.max_free; 0 = off)
    double kf_dc_max_base = 0.0; // kf.decouple: max baseline / median_depth from last_kf before forcing KF (0 = off)
    double kf_dc_max_rot = 0.0;  // kf.decouple: max rotation (deg) from last_kf before forcing KF (0 = off)
    double kf_dc_last_ratio = 0.0; // kf.decouple: min shared inliers with last_kf / last_kf->n_tracked(1) (0 = off)
    bool kf_dc_no_gap_rec = false; // kf.decouple: disable KF skip while VI gap recovery is active (0 = off)
    double kf_dc_blur_ratio = 0.0; // kf.decouple: defer non-crisis KF when fast Laplacian var < ratio * EMA (0 = off)
    int kf_dc_blur_max = 2;        // kf.decouple: max consecutive frames to defer a blurry KF
    double kf_dc_sharp_pre = 0.0;  // kf.decouple: pre-emptively promote sharp frame (>= EMA) at fraction of motion/time cap (0 = off)
    int tri_neighbors = 20;
    double tri_min_parallax_deg = 1.0;
    double tri_min_baseline = 0.03, tri_min_baseline_starved = 0.01;
    int tri_starve_points = 150;
    int cull_min_obs = 3;
    double cull_found_ratio = 0.25;
    int cull_max_miss = 0;  // M5: > 0 culls mature points after N consecutive visible misses
    double kf_redundant = 0.9;
    // Area-based KF budget (floor grid cell_m x cell_m x yaw_deg, default 0 = off)
    double kf_cell_m = 0.0;
    double kf_cell_yaw_deg = 60.0;
    int kf_cell_max = 2;
    double kf_cell_keep_dt = 0.0;  // kfcull.cell_keep_dt: keep a KF whose temporal neighbors would be farther apart (s)
    double kf_active_keep_dt = 0.0;  // kfcull.active_keep_dt: guard redundancy culls in active temporal window (s)
    int kf_active_kfs = 0;           // kfcull.active_kfs: recent live KF count guarded by active_keep_dt (0 = auto)
    bool kf_red_oldest_first = false; // kfcull.red_oldest_first: cull oldest redundant KFs before newest ones
    int local_kf_max = 80;
    int local_kf_cap = 0;         // track.local_kf_cap: hard cap on total local_kfs_ (incl. 1st-order; 0 = legacy unbounded 1st-order)
    // visual-inertial alignment (M3 step 3b, slam/vi_init.h): after vi_init_s seconds of map,
    // the map is rotated to gravity and scaled to metres ("frame change at <t>" in events.log)
    bool vi_init = false;
    double vi_init_s = 4.0;
    double vi_stereo_init_s = 0.0;  // >0: shorter vi.init_s window when stereo_on_ (scale already known = 1.0)
    int vi_min_kfs = 10;
    double vi_max_g_ratio_err = 0.1;
    double vi_check_s = 0;        // log the alignment of the last vi_check_window s every vi_check_s (0 = off)
    double vi_check_window = 10;
    int vi_check_max_kfs = 30;    // evenly subsample vi.check_s window to at most this many keyframes (0 = no cap)
    bool vi_check_ba = true;      // the check estimates the accelerometer bias
    int vi_check_map_ba = 0;      // 0=linear SVD, 1=MAP check centered on BA's (ba,bg), 2=MAP check centered on ba=0
    // health gate on the checks (M3 step 3c): a map whose IMU scale jumps between consecutive
    // checks (|log ratio| > vi_gate_jump, check gravity < vi_gate_grav) or turns non-positive is reset
    bool vi_ba = false;           // IMU factors in the local BA after the alignment (M3 step 4)
    double vi_ba_max_dt = 1.0;    // longest keyframe gap with an IMU factor (s)
    int vi_ba_temporal_kfs = 0;   // > 0: scope IMU factors to contiguous temporal chain (max KFs incl. cur_kf)
    int vi_ba_temporal_mode = 0;  // 0 = hybrid free, 1 = pure temporal free, 2 = legacy free + IMU scope only
    double vi_ba_cull_bridge_s = 0.0, vi_ba_cull_bridge_imu_dt = 0.0;  // max bridge span and raw sample interval (s)
    bool vi_ba_cull_bridge_rot_only = false;
    int vi_gap_propagate = 0;          // 0 = chain stops, 1 = preintegrate across gap, 2 = visual delta v, 3 = short-interval exact v init
    bool track_vi_pred_stale = false;  // no keyframe IMU state: stop the frame prediction
    double vi_imu_keep_s = 15;    // IMU kept after the alignment (local BA reach)
    // delayed refinement (M3 step 4b): a stable, trusted check (two consecutive scales within
    // vi_realign_agree in log, gravity < vi_realign_grav) off by more than vi_realign_min in log
    // is applied to the whole map (scale, gravity, keyframe velocities and biases)
    bool vi_realign = false;
    double vi_realign_min = 0.08, vi_realign_agree = 0.05, vi_realign_grav = 5.0;
    int vi_realign_keep_g = 0;  // re-alignment keeps the current gravity (M3 5c; 2: scale must agree with the check)
    bool vi_realign_lineage = false;  // M7 §8.25: scope vi_apply scale to active lineage only; keep merged submaps rigid
    bool vi_realign_local = false;    // regional vi_apply scale: keep confirmed past KFs/MPs rigid, scale only recent check window around continuous anchor (0 = global, 1 = on)
    double vi_realign_cool_s = 0.0;   // min seconds between consecutive vi realigns (0 = off)
    int vi_realign_max = 0;           // max vi realigns per map/submap (0 = unlimited)
    double vi_realign_damp = 1.0;     // damping exponent on log(scale) per vi realign in (0, 1] (1 = full step)
    double vi_realign_damp_rep = 1.0; // damping exponent for a realign repeating the previous one's direction (1 = same as vi.realign_damp)
    int vi_realign_damp_after = 0;    // apply vi.realign_damp only when vi_realign_count_ >= this (0 = from 1st realign)
    double vi_realign_max_sig = 0.0;  // > 0: reject vi realign checks with scale_sig/scale > this
    int vi_realign_both_min = 0;      // 1: require |log(sqrt(prev*cur))|>min & apply geo mean; 2: require both >min & apply geo mean
    double vi_realign_max_ba = 0.0;   // > 0: reject vi realign checks with |ba| > this (m/s^2)
    // static start (M3 step 4c): while the init reference stays still in the image (median
    // track displacement < vi_static_px), the IMU mean gives gravity and gyro bias at the
    // reference keyframe; the alignment then solves only velocities and scale
    bool vi_static = false;
    double vi_static_px = 2.0, vi_static_min_s = 0.5;
    double vi_ba_acc_k = 15, vi_ba_gyr_k = 7;  // vi.ba noise inflation (imu_noise_default)
    double vi_ba_acc_dt_k = 0.0;               // > 0: scale acc_n by (1 + k * dt) per IMU factor
    double vi_ba_acc_gap_k = 0.0;              // > 0: scale acc_n by (1 + k) only on first IMU factor after a gap
    double vi_ba_acc_w_k = 1.0;                // > 1: multiply acc_w (ba random walk) in local BA
    double vi_ba_acc_w_s = 0.0;                // > 0: apply vi_ba_acc_w_k only within this many seconds after vi_init
    double vi_ba_bnd_wa_k = 1.0;               // > 1: relax ba random-walk weight wa /= k on fixed-predecessor boundary factor
    double vi_ba_gap_rec_s = 0.0;              // > 0: gate vi_ba_acc_w_k / vi_ba_bnd_wa_k to at most N seconds after a gap or reloc
    int vi_ba_gap_rec_stop_k = 0;              // > 0: early-stop gap recovery once the selected convergence rule passes K KFs
    int vi_ba_gap_rec_stop_mode = 0;           // 0: visual-IMU consistency; 1: free-KF ba consensus + drift
    double vi_ba_gap_rec_eps = 0.03;           // max relative VI displacement error for vi_ba_gap_rec_stop_k (default 3%)
    double vi_ba_gap_rec_ba_std = 0.015;       // max norm of per-axis free-KF ba standard deviation for mode 1
    double vi_ba_gap_rec_dba3 = 0.06;          // max current-vs-3s ba drift for mode 1
    double vi_ba_gap_rec_drift_s = 3.0;        // history span used by the mode-1 drift check
    double vi_ba_gap_rec_min_s = 5.0;          // minimum recovery age before mode 1 can stop early
    bool vi_ba_gap_rec_reloc = false;          // true: also trigger gap recovery on reloc_prev / submap relocalization
    double vi_ba_imu_huber = 0.0;              // > 0: Huber delta on 15-DoF IMU factors in local BA (0 = L2)
    int vi_ba_fixed_max = -1;                  // >= 0: cap fixed_kfs in local_ba when vi.ba is active
    double vi_init_ba_prior = 0.0;             // > 0: MAP prior sigma on ba in vi_init_align (when estimate_ba)
    int vi_init_map_ba = 0;                    // 0=off, 1=MAP refine (v,g,log_s,ba,bg), 2=MAP refine ba=0 fixed, 3=hybrid (ba free if cond>=min_cond else fixed)
    double vi_init_map_ba_sigma = 0.15;
    double vi_init_map_ba_min_cond = 0.0;
    double vi_init_map_huber = 0.0;            // > 0: Huber delta on 9-DoF whitened residual + 2% step floor in MAP refine
    bool vi_reset_carry = false;               // reset: carry the last VI-aligned generation's bg into the new map's vi_init (P2.1)
    double vi_reset_carry_max_s = 10.0;        // vi.reset_carry: max age of the carried bg (s)
    double vi_reset_carry_bg_sigma = 0.0;      // > 0: soft Gaussian prior sigma on carried bg (0 = hard fix bg_known=true)
    double vi_zupt_q = 0.5;                    // vi.zupt flow quantile
    // ZUPT (M3 step 4c / M5): median KLT flow below vi_zupt_px (and optional IMU std/gyr gates) for
    // vi_zupt_s = still; no keyframe for the frame-count rule while still, and still keyframes get
    // a zero-velocity prior in the BA
    bool vi_zupt = false;
    double vi_zupt_px = 0.3, vi_zupt_s = 0.3, vi_zupt_sigma = 0.01;
    double vi_zupt_acc_std = 0.0, vi_zupt_gyr_max = 0.0, vi_zupt_huber = 0.0;
    bool vi_gate = false;
    double vi_gate_jump = 0.3, vi_gate_grav = 10.0;
    double vi_gate_max_sig = 0.0;     // > 0: ignore vi.check results with rel scale_sig > this for vi.gate / health.scale_hard
    double vi_gate_wheel_agree = 0.0; // > 0: ignore vi.check when wheel check is healthy (|log w| < health.scale_hard) and |log(vi/w)| > this
    int vi_gate_nonpos_consist = 1;   // consecutive status == -5 checks required before resetting (1 = legacy)
    // vi_init effective moving span + conditioning guard (default off)
    bool vi_init_guard = false;
    double vi_init_max_cond = 80.0;
    bool vi_init_excite = false;      // gate the first alignment on motion (accel variation, parallax) instead of map age
    double vi_init_min_acc = 0.08;    // std of per-keyframe-interval mean acceleration (m/s^2)
    double vi_init_min_par_deg = 3.0; // median ray parallax between the first keyframe and a later one (deg)
    double vi_init_agree = 0.0;       // |log| scale agreement with the window minus its newest keyframe
    double vi_init_excite_min_s = 1.5;  // early attempt: minimum keyframe span (s)
    double vi_init_excite_sig = 0.05;   // early attempt: max relative scale sigma (0 = off)
    double vi_init_sig = 0.0;           // first alignment accepted when relative scale sigma <= this (0 = off, vi.init_s timing)
    double vi_init_sig_min_s = 1.5;     // vi.init_sig: minimum keyframe span (s)
    double vi_init_sig_max_s = 10.0;    // vi.init_sig: map age (s) after which any successful alignment is accepted
    bool vi_scale_prov = false;       // provisional scale: weakly observed init scale is refined on the cumulative window, no scale-jump reset until confirmed
    double vi_scale_prov_sig = 0.05;  // relative scale sigma at the initialization above which the scale is provisional
    double vi_scale_prov_agree = 0.03; // |log| agreement of consecutive cumulative checks (re-align / confirm)
    double vi_scale_prov_min_s = 20.0; // cumulative window span needed to confirm (s)
    double vi_scale_prov_max_s = 60.0; // confirmed after this long anyway (s)
    int vi_scale_prov_kfs = 40;       // keyframes (evenly subsampled) of the cumulative alignment
    bool diag_points = false;  // points.csv: new points and final observations (GT depth check)
    bool diag_map_dump = false;  // map_dump.csv for the M4 revisit recall gate
    // M4: relocalize into a frozen previous map after a reset (reports/M4.md 3)
    // 0: off, 1: during NotInit, 2: also on keyframe frames of a young unaligned map (!vi_done_)
    int reloc_prev = 0;
    int reloc_lost = 0;  // M4: MIH + PnP relocalization against the current map during State::Lost (2 = VI-aligned map only)
    int reloc_prev_min_kfs = 10;
    int reloc_prev_min_inl = 20;
    int reloc_prev_consist = 2;
    double reloc_prev_pos = 0.15;
    double reloc_prev_deg = 2.0;
    double reloc_prev_max_dt = 0.35;
    int reloc_mih_stop = 128;
    int reloc_mih_votes = 10;
    // M4: incremental MIH loop closure + 2-pt 4-DoF PnP + competitive hypothesis + 4-DoF Pose Graph
    bool loop_enable = false;
    int loop_min_kf_gap = 20;
    double loop_min_time_gap = 10.0;
    int loop_mih_stop = 64;
    int loop_mih_votes = 15;
    int loop_mih_vote_ham = 50;
    int loop_mih_rep_desc = 0;  // 0: all K<=4 descs, 1: 1 rep desc in MIH index, 2: also in neighborhood match
    int loop_mih_query_kps = 0; // cap query keypoints by response in MIH voting (0 = all)
    int loop_mih_bits = 16;     // MIH chunk bit width: 12 (672KB) | 14 (2.25MB) | 16 (8MB, default)
    int loop_every = 1;         // search every N-th eligible KF (always searches when streak > 0)
    int loop_top_k = 1;
    int loop_min_inl = 30;
    double loop_max_dp = 1.5;
    double loop_pnp_px = 4.0;
    double loop_rival_ratio = 2.0;
    double loop_max_tilt_deg = 2.0;
    double loop_min_spread_px = 30.0;
    int loop_consist = 2;
    double loop_consist_s = 5.0;
    double loop_consist_pos = 0.15;
    double loop_consist_yaw_deg = 2.0;
    double loop_yaw_gate_deg = 2.0;
    double loop_yaw_gate_dps = 0.0;  // > 0: drift-aware yaw gate slope (deg/s of dt_loop, capped at 15 deg)
    double loop_scale_gate = 0.0;    // > 0: reject 4-DoF loop if |log(median(z_cur/z_old))| > gate (0 = off)
    bool loop_anchor_near = false;   // among old KFs observing >=75% of max inliers, pick closest to PnP pose
    bool loop_dc_confirm = false;    // kf.decouple: promote 1 confirmation KF when loop_cand_streak_ > 0
    double loop_pg_loop_sp = 0.05;
    double loop_pg_loop_sth_deg = 3.0;
    double loop_pg_seq_sth_deg = 0.1;
    double loop_pg_huber = 3.0;
    bool loop_fuse = false;
    int loop_gba = 0;                 // 0: off, 1: snapshot Full Global BA after loop closure (dev_plan 2.8)
    double loop_gba_sim_ms = 0.0;     // simulated FreeRTOS low-priority GBA latency (ms; 0 = commit immediately)
    int loop_gba_min_obs = 3;         // minimum KF observations for a MapPoint to enter GBA
    int loop_gba_iters = 10;          // max Ceres SPARSE_SCHUR iterations
    double loop_gba_cooldown_s = 10.0; // min time (s) between GBA launches
    double loop_gba_prior_r = 2.0;    // soft PG pose prior rotation sigma (deg; 0 = off)
    double loop_gba_prior_p = 0.5;    // soft PG pose prior position sigma (m; 0 = off)
    std::string loop_gba_kernel = "f32";  // f32 (own Schur-PCG float32) | f64 (own double) | ceres
    int loop_gba_dof = 6;                 // 6 = full SE(3) | 4 = gravity-aligned 4-DoF (t_xyz, world yaw)
    std::string map_save;
    std::string map_load;
    std::string pose_kernel = "ceres";  // M7 track.pose_kernel
    int track_pose_passes = 2;          // TODO L109: pose-only outlier reclassification passes (default 2)
    double tri_floor_z = 0.0;           // TODO L217: floor-reflection filter below O1.z - tri_floor_z after VI (0 = off)
    bool floor_filter = false;          // dev_plan 2.10: calibrated-height geometric floor filter (reflection reject + floor MIH isolation)
    double floor_cam_height = 0.0;      // camera height above floor (m; 0 = auto from (T_base_imu * T_imu_cam0).z)
    double floor_margin = 0.15;         // below-floor reflection rejection margin (m)
    double floor_tol = 0.10;            // floor-band half-thickness for MIH/multi-desc isolation (m; 0 = reflection reject only)
    bool kf_cell_protect = false;       // protect loop_anchor and active covisible KFs during kfcull.cell_m eviction
    int front_grav_brief = 0;           // gravity-aligned BRIEF patch rotation (0 = upright, 1 = always, 2 = after vi_done only)
    bool track_dyn_mask = false;        // 8x6 grid clustered-outlier dynamic object masking (0 = off)
    double tri_rot_comp_px = 0.0;       // min rotation-compensated parallax (px) for triangulation (0 = off)
    bool tri_bearing_only = false;      // far/low-parallax points as bearing-only rotation constraints until promoted (0 = off)
    double map_close_ratio = 0.0;       // dev_plan 2.10: z < ratio * median_depth -> is_close (exclude MIH/multi-desc/revive)
    double map_close_m = 0.0;           // dev_plan 2.10: metric z < close_m (after VI) -> is_close
    bool map_two_tier = false;          // 2-tier point promotion: hold 2-view triangulations as candidates until >= tier_min_obs KFs
    int map_tier_min_obs = 3;           // 2-tier: minimum KF observations to promote to permanent MapPoint
    int map_tier_max_age = 3;           // 2-tier: maximum KF age before discarding unpromoted candidate
    bool track_cov_radius = false;      // pose-covariance-scaled search_local radius (0 = off)
    int track_svo_align = 0;            // SVO sparse image alignment blur fallback: 0=off, 1=feat-verified, 2=+direct bridge
    bool track_svo_sharp_anchor = false; // SVO: cache last sharp frame as reference anchor + wheel-gyro prior
    int track_svo_max_streak = 8;        // SVO: max consecutive direct-bridged frames
    int track_svo_min_level = 1;         // SVO: finest pyramid level (1 or 2 for heavy blur)
    int track_coast_min_inl = 0;         // >0: conditional lower min_inliers in coast/SVO when wheel+gyro & spread gates pass
    // M7-6: own float32 KLT + photometric invariance kernel (default opencv)
    std::string klt_kernel = "opencv";  // opencv | own
    std::string klt_photo = "none";     // none | mean_norm | affine
    int klt_own_win = 11;
    int klt_own_win_hi = 0;       // adaptive own KLT patch width when prev flow_p90 >= klt_hi_flow_px (0 = off)
    int klt_own_win_hi2 = 0;      // 2nd-tier adaptive own KLT patch width (up to 27) when prev flow_p90 >= klt_hi2_flow_px
    int klt_retry_min = 0;        // retry own KLT once at klt_own_win_hi when raw survivors < this (0 = off)
    double klt_hi_flow_px = 0.0;  // flow_p90 threshold (px) for klt_own_win_hi
    double klt_hi2_flow_px = 20.0; // flow_p90 threshold (px) for klt_own_win_hi2 / klt_hi_levels
    int klt_hi_levels = 0;        // > klt_levels: extra pyramid level(s) used only when prev flow_p90 >= klt_hi2_flow_px
    bool klt_hi_wheel_pred = false; // use wheel_predict for KLT initial pixel guess only when prev flow_p90 >= klt_hi_flow_px
    double klt_decay_drop = 0.0;  // > 0: preemptive KF when 2-frame monotonic KLT inlier drop >= ratio under high flow
    double klt_decay_flow_px = 10.0; // min flow_p90 (px) for klt_decay_drop
    // M7-8: own camera undistortion (RADTAN/KB4) & Lambda Twist P3P (default opencv)
    std::string cam_kernel = "opencv";  // opencv | own
    bool cam_kb4_lut = false;           // 1D 1024-entry float32 KB4 undistort LUT (4 KB, default off)
    double cam_kb4_max_r = 0.0;         // KB4 circular lens mask max normalized radius r_d/f (0 = off; T265 rim ~1.35)
    double cam_kb4_max_fov_deg = 0.0;   // KB4 circular lens mask max full FoV in degrees (0 = off; e.g. 165 / 170)
    bool cam_kb4_spherical_residual = false;  // unit-ray tangent-plane visual residual for KB4
    std::string pnp_kernel = "opencv";  // opencv | own
    bool sys_async = false;             // async KF backend thread (KLT+pose-only stays wait-free, default 0 = sync)
    double sys_async_sim_ms = 0.0;      // sys.async: >0 = deterministic single-thread simulation of a backend latency (ms)
    int sys_async_defer = 0;            // sys.async: KLT frames a due keyframe may wait for a busy backend (0 = block)
    bool sys_async_defer_adapt = false; // sys.async_defer: require quality/motion/drop safety gates before deferring
    double sys_async_defer_ratio = 0.65; // sys.async_defer_adapt: min n_inliers / klt_seed_n_ to defer
    double sys_async_defer_dps = 60.0;   // sys.async_defer_adapt: max gyro rate (deg/s) to defer (0 = off)
    double sys_async_defer_dt_k = 0.0;   // > 0: adaptive frame-drop gate dt < k * fg_dt_ema_ (0 = legacy 0.08 s)
    double sys_async_defer_flow_px = 0.0; // sys.async_defer_adapt: max flow_p90 (px) to defer (0 = legacy hi_flow_px/12, <0 = off)
    int sys_async_sync_vi = 0;           // 1: sync backend while !vi_done_; 2: also sync on vi_check KFs
    // M5: ground-robot wheel odometry weak coupling (default off)
    bool wheel_enable = false;
    double wheel_sigma_v = 0.05;
    double wheel_sigma_nh = 0.05;
    double wheel_huber = 2.0;
    double wheel_slip_w = 0.3;
    double wheel_slip_v = 0.5;
    bool wheel_init = true;
    bool wheel_init_robust = false;   // per-KF-pair wheel_gyro_delta median scale0 in vi_init
    int wheel_realign_mode = 0;       // 0=off, 1=gate pure-IMU vi.realign with wheel, 2=wheel-driven realign
    double wheel_realign_agree = 0.0; // mode=2: >0 requires same sign & |log(w_scale/vi_scale)| <= agree
    double wheel_check_min_m = 0.0;   // > 0: min chord (m) & step 1..4 in vi wheel check (0 = legacy 0.03 m, step 1..2)
    bool wheel_calib_scale = false;
    bool wheel_rel = false;           // wheel-gyro relative position factor in the local BA (kernel BA)
    double wheel_rel_sigma0 = 0.02;   // m
    double wheel_rel_sigma_k = 0.03;  // x path length
    bool wheel_rel_adapt = false;     // dev_plan 2.10: slip gate + rotation/slip-adaptive sigma on wheel.rel
    double wheel_rel_rot_k = 0.08;    // m/rad extra sigma during rotation
    int wheel_rel_span = 0;           // > 1: multi-hop slip-free wheel.rel span in local BA window
    double wheel_rel_span_m = 0.0;    // > 0: distance-targeted multi-hop wheel.rel (m; overrides wheel.rel_span)
    double wheel_rel_span_max_rot = 0.35; // > 0: max cumulative rotation (rad) along wheel.rel_span_m chain
    double wheel_rel_aniso_lat = 0.0;     // > 0: anisotropic body-frame wheel.rel lateral sigma multiplier (0 = isotropic)
    double wheel_rel_aniso_z = 1.0;       // vertical (z) sigma multiplier when wheel_rel_aniso_lat > 0
    double wheel_rel_aniso_rot_k = 0.0;   // extra lateral sigma per rot_rad * max(dist, 0.25) when anisotropic
    bool track_wheel_pred = false;    // after vi.init: motion model = wheel-gyro dead reckoning
    double track_wheel_bridge_s = 0.0;  // > 0: slip-free wheel+gyro kinematic bridge duration in State::Lost (s)
    double track_wheel_bridge_base = 0.08; // min wheel-metric baseline (m) between the two bootstrap frames
    int track_wheel_bridge_tri = 65;       // min triangulated points of the wheel bridge bootstrap
    double track_wheel_bridge_par = 1.5;   // min parallax (deg) of a bootstrap point (weak short-baseline depth is biased far)
    double track_wheel_bridge_zmax = 12.0; // max depth (m) of a bootstrap point
    double track_wheel_bridge_noloop_s = 0.0; // keyframes within this many seconds after a bootstrap skip loop closure (0 = off)
    double track_wheel_bridge_lap = 50.0; // min 4x4 Laplacian variance for sharp bootstrap frames in wheel bridge
    int track_wheel_bridge_fix = 0;       // bitmask: 1=block create_points(kf2,kf1) leak, 2=sync backend on kf2 (0 = off)
    // Foreground 15-state ESKF (IMU propagate + wheel/NHC + visual pose update)
    int track_eskf = 0;               // 0 = off, 1 = prior+coast, 2 = also motion model, 3 = parallel coast/state only (Ok tracking unchanged)
    bool track_eskf_wheel = true;     // interleave wheel+NHC velocity updates when wheel.enable && has_wheel_
    bool track_eskf_prior_cov = true; // derive pred_prior_ sigma_r/sigma_p from ESKF covariance
    bool track_eskf_output = false;   // output ESKF fused pose on Ok frames instead of raw visual pose
    double track_eskf_vis_p = 0.015;  // nominal visual pose update position std (m) at >=60 inliers
    double track_eskf_vis_r = 0.5;    // nominal visual pose update rotation std (deg) at >=60 inliers
    double track_eskf_chi2_wheel = 12.84; // 3-DoF Mahalanobis gate for wheel update (0 = off)
    double track_eskf_chi2_vis = 30.0;    // 6-DoF Mahalanobis gate for visual pose update (0 = off)
    // M6: tracking failure recovery (state/cov output, health gate, 4-DoF PnP reloc, submap split/merge)
    bool out_state = false;
    bool track_coast_output = false;
    double health_max_vel = 0.0;
    double health_max_ba = 0.0;
    double health_max_bg = 0.0;
    double health_max_dp = 0.0;
    double health_scale_hard = 0.0;
    int health_max_ba_reject = 0;
    bool reloc_pnp4 = false;
    double reloc_pnp4_tilt_deg = 6.0;
    int reloc_query_levels = 0;     // dev_plan 2.10: LOST/Kidnap query-only pyramid levels (level_step=1, 0 = off)
    int submap_max_count = 0;
    int submap_max_kfs = 400;
    bool submap_merge = true;
    int submap_merge_scale_ok = 0;  // merge only after a VI check confirmed the active map's scale (2: the latest check)
    bool submap_merge_sim3 = false;  // 5-DoF Sim3-gravity submap merge (aligns old submap scale to active map at junction)
    bool submap_merge_into_larger = false;  // when old submap has more KFs, transform active map into old submap frame instead of shrinking old
    bool submap_reloc_unaligned = false;    // try relocalizing into inactive submaps on KF frames while !vi_done_
    bool submap_merge_fuse = false;         // fuse matched junction landmarks via loop_fuse_junction after submap merge
    // Hardware configuration capability keys (used by Config::validate() for sensor gating)
    std::string hw_camera = "auto";  // auto | mono | stereo
    std::string hw_imu = "auto";     // auto | 0 | 1
    std::string hw_wheel = "auto";   // auto | 0 | 1
    std::string hw_depth = "none";   // none | tof | rgbd
    std::string hw_lidar = "none";   // none | 2d | 3d
    // M8 sparse stereo (default off): keypoint depth from cam1 on keyframe frames (Features::depth)
    bool stereo = false;
    double stereo_min_depth = 0.1, stereo_max_depth_b = 40.0, stereo_fb_px = 1.0;
    int stereo_win = 21, stereo_levels = 4;
    int stereo_fb_levels = -1;        // -1 = same as stereo.levels (default); >=0 = max level for backward FB check
    int stereo_max_iters = 30;        // max IC-LK iterations per pyramid level in stereo_depth
    bool stereo_skip_lost = false;    // skip stereo_depth in State::Lost (reloc does not use depth)
    std::string stereo_method = "klt"; // klt (default) | epi (1D epipolar coarse-to-fine ZNCC)
    int stereo_epi_win = 7;            // odd patch width (5 or 7) for epi matcher
    int stereo_epi_levels = 2;         // coarse-to-fine levels for epi matcher: 2 (1->0, default) | 3 (2->1->0)
    double stereo_epi_step = 1.0;      // coarse epipolar search step in px at coarsest level (default 1.0)
    double stereo_epi_zncc = 0.70;     // min ZNCC score [0..1]
    double stereo_epi_margin = 0.05;   // min gap between best and non-adjacent 2nd peak
    double stereo_epi_min_z = 0.3;     // min depth (m) for 1D epipolar search range
    double stereo_epi_min_var = 9.0;   // min patch variance for ZNCC (lower helps dark 0.4x right images like V2_03)
    int stereo_epi_refine = 0;         // 1: extra fine 1D ZNCC subpixel polish (+-0.5 px at 0.25 px + parabola)
    int stereo_epi_klt = 0;            // 1: level-0 2D IC-LK polish on accepted epi matches (kills 1D kpr scale bias)
    int stereo_epi_klt_win = 11;       // patch width for stereo.epi_klt level-0 polish
    double stereo_epi_klt_jump = 2.0;  // max px jump from initial epi match (0 = disabled)
    double stereo_epi_klt_fb = 0.0;    // level-0 backward FB threshold in px (0 = disabled)
    double stereo_ba_max_depth_b = 0.0;// max depth/baseline for right kpr residual in BA/pose (0 = same as max_depth_b)
    double stereo_ba_weight_depth_b = 0.0; // >0: soft kpr weight min(1, (K*b)/z) in BA/pose (0 = uniform)
    int stereo_epi_dy_calib = 0;       // 1: online median perpendicular epipolar offset calibration for epi matcher
    int stereo_klt_init_tp = 0;        // 1: seed klt stereo from tracked MPs (<=4px, ml=0), 2: also cell depth (ml=1); fallback ml=3
    int stereo_new_bal = 0;            // create_stereo_points: 0=nearest, 1=8x6 grid round-robin, 2=8x6 grid depth-balanced
    bool stereo_ba = true;
    int stereo_init_min = 80;
    int stereo_new_max = 0;
    int stereo_klt_gate = 0;          // 1: stereo depth check on suspect KLT points + 3D-3D Kabsch RANSAC fallback
    double stereo_klt_gate_px = 4.0;  // 2D residual vs predicted pose Tp above which a point is checked in cam1 (px)
    double stereo_klt_gate_id = 0.15; // max relative inverse-depth discrepancy |1/Zs - 1/Zp| / (1/Zp) before rejecting
    double stereo_lost_bridge_s = 0.0; // >0: max IMU coast gap (s) for 1-KF stereo bridge recovery in State::Lost
    // 2D LiDAR heterogeneous fusion (dev_plan 2.7: 30 Hz camera + 10 Hz 2D LiDAR)
    bool lidar2d_enable = false;
    std::string lidar2d_file;
    double lidar2d_rate_hz = 10.0;
    int lidar2d_prior_weak = 80;      // inject ICP PosePrior when visual inliers < this (0 = always on LiDAR frames)
    double lidar2d_prior_p = 0.05;    // ICP prior position sigma (m)
    double lidar2d_prior_r = 1.0;     // ICP prior rotation sigma (deg)
    bool lidar2d_init_scale = true;   // use 2D LiDAR metric path length for vi_init scale
    bool lidar2d_ba = true;           // inject 2D LiDAR Hessian RelPoseCost into Local BA (own kernel)
    double lidar2d_ba_sigma = 0.05;        // min position sigma cap (m) for 2D LiDAR BA factor
    double lidar2d_ba_huber = 2.0;         // Huber threshold (sigma) for 2D LiDAR BA factor
    double lidar2d_ba_span_m = 0.0;        // > 0: distance-targeted multi-hop span (m, <=2.5 s) for 2D LiDAR BA (0 = adjacent only)
    double lidar2d_ba_span_max_rot = 0.52; // > 0: max rotation (rad) along multi-hop 2D LiDAR BA span (0 = unlimited)
    bool lidar2d_loop = true;         // 2D LiDAR submap ICP geometric loop closure in 4-DoF Pose Graph
    bool lidar2d_zupt_gate = false;   // suppress 2D LiDAR ICP prior/BA/path accumulation while stationary (1 = on)
    double lidar2d_max_tilt_dps = 0.0; // > 0: reject 2D LiDAR scan when body pitch/roll rate exceeds this (deg/s)

    DepthParams depth;

    static void declare(Config *c);
    static SystemParams from(const Config &c);
};

class System {
public:
    System(const Camera &cam, const SystemParams &p, Output *out);
    ~System();
    // one image; returns true and the body pose (world = first camera of the current map) when
    // tracking is good
    bool track(double t, const cv::Mat &img, SE3 *T_wb);
    // same, with the IMU samples in (previous frame, t] (gyro prediction and gate, M2)
    bool track(double t, const cv::Mat &img, const std::vector<ImuSample> &imu, SE3 *T_wb);
    // same, with optional wheel odometry samples (M5, ground robot)
    bool track(double t, const cv::Mat &img, const std::vector<ImuSample> &imu, const std::vector<OdomSample> &odom, SE3 *T_wb);
    void set_wheel_extrinsics(const double T_base_imu[16]);
    // stereo.enable: cam1 calibration (once), and the right image of the next track() call
    void set_stereo_camera(const Camera &cam1);
    void set_right(const cv::Mat &img1);
    // Calibration is set once. The image and optional confidence mask belong to the next track().
    void set_depth_sensor(const DepthCamera &sensor);
    void set_depth(const cv::Mat &img, double t, const cv::Mat &confidence = cv::Mat(),
                   const std::vector<ImuSample> &sync_imu = {});
    // lidar2d.enable: T_imu_laser extrinsics (once), and the latest 2D LiDAR scan for the next track() call
    void set_lidar2d_extrinsics(const SE3 &T_il);
    void set_lidar2d_scan(const Lidar2DScan *scan);
    void finish();  // final keyframe trajectory into kf_traj.txt
    void kernel_report();  // M7: own-kernel counters of the frame into timing.csv, then reset
    void set_viz_observer(VizObserver *obs) { viz_ = obs; }
    // FreeRTOS-style 1-core DSP simulation: pin Frontend(High) > LocalBA(Mid) > GBA(Low) to one CPU core
    void set_dsp_sim_core(int core);

    static std::vector<std::string> timing_columns(bool depth = false);

private:
    enum class State { NotInit, Ok, Lost };
    enum class TrackStatus { NotInit = 0, Ok = 1, Coast = 2, Reloc = 3, Lost = 4 };
    struct Submap {
        int id = 0;
        int map_no = 0;
        Map map;
        MihIndex mih;
        bool vi_done = false;
        bool depth_metric = false;
        bool has_bias = false;
        Vec3 ba = Vec3::Zero(), bg = Vec3::Zero();
        double last_t = 0.0;
    };

    void initialize();
    // M8 sparse stereo (system_stereo.cpp)
    void stereo_depth(Features *f, const cv::Mat &left, const Frame *hint_frame = nullptr);
    bool stereo_klt_gate(const SE3 &Tp, SE3 *T_out);
    int create_depth_points(KeyFrame *kf);
    void initialize_metric_depth();
    bool metric_depth_on() const { return stereo_on_ || depth_on_; }
    bool metric_depth_scale_known() const { return metric_depth_on() && (stereo_on_ || depth_metric_map_); }
    bool depth_map_usable() const { return depth_on_ && (depth_metric_map_ || vi_done_fg()); }
    int metric_depth_init_min() const { return stereo_on_ ? p_.stereo_init_min : p_.depth.init_min; }
    int metric_depth_new_max() const { return stereo_on_ ? p_.stereo_new_max : p_.depth.new_max; }
    bool depth_ready() const;
    SE3 depth_transform() const;
    int inject_depth(Features *f);
    void inject_reloc_depth(const std::shared_ptr<Features> &f, bool target_metric);
    void depth_klt_gate(const SE3 &Tp, double max_px, double max_rel_id);
    struct DepthFrame {
        cv::Mat image, confidence;
        double t = -1;
        std::vector<ImuSample> imu;
    } pending_depth_, depth_frame_;
    bool depth_on_ = false, depth_metric_map_ = false, prev_depth_metric_map_ = false;
    double depth_ms_ = 0.0;
    double depth_init_cooldown_until_ = -1e9;
    int depth_rapid_resets_ = 0;
    DepthCamera depth_sensor_;
    PinholeCamera depth_cam_;
    cv::Mat depth_rays_;  // host-only lookup for the optional Z-buffer reference
    long n_depth_gate_checked_ = 0, n_depth_gate_dropped_ = 0;
    bool stereo_on_ = false;
    PinholeCamera cam1_;
    SE3 T_rl_;  // right <- left camera
    double stereo_b_ = 0.0;
    cv::Mat right_img_;
    float epi_ox_ = 0.0f, epi_oy_ = 0.0f;
    bool epi_perp_ready_ = false;
    double st_last_bridge_t_ = -1e18;
    int n_st_bridge_ = 0;
    int proj_n_ = 0, proj_inl_ = 0;  // last track_projection: search_local matches, pose inliers (diagnostics)
    bool track_motion();
    bool track_projection(const SE3 &T, std::vector<MapPoint *> pts, std::initializer_list<double> ths);  // pose T + projection search of pts
    bool track_motion_map();  // KLT lost after a KLT frame: motion-model pose + projection search of the last frame's map points
    bool track_reference();
    bool relocalize();  // lost: match the reference keyframe's neighbours and recent keyframes
    bool track_local_map();
    void update_local_map();
    void search_local_points();
    bool need_keyframe() const;
    bool need_keyframe_dc(double sharp_scale = 1.0) const;
    static double fast_lap_var(const cv::Mat &img);
    bool oracle_kf_hook(const cv::Mat &img, bool want_kf);
    KeyFrame *create_keyframe();
    void local_mapping(KeyFrame *kf);
    void cull_points(KeyFrame *kf);
    int create_points(KeyFrame *kf);
    void fuse_neighbors(KeyFrame *kf);
    void cull_keyframes(KeyFrame *kf);
    double effective_floor_height() const;
    bool is_below_floor(const Vec3 &X, const Vec3 &O_cam, double hc) const;
    void reset(const std::string &reason);
    void dump_keyframes();
    void dump_keyframes(const Map &m);
    void dump_points();  // diag_points: final observations of the current map's points
    void dump_points(const Map &m, int map_id);
    void dump_map();     // diag_map_dump: keyframes, keypoints, points with descriptors
    void dump_map(const Map &m, int map_id);
    std::shared_ptr<Features> extract_reloc_query(const cv::Mat &img) const;
    bool try_reloc_prev(bool from_uninit_map, const cv::Mat *img = nullptr);
    bool try_reloc_submap(const cv::Mat *img = nullptr, bool from_uninit_map = false);
    bool try_reloc_lost(const cv::Mat *img = nullptr);
    void try_merge_submaps(KeyFrame *kf);
    void finish_reloc_prev(const std::vector<cv::Mat> &pyr, const cv::Mat &img, SE3 *T_wb);
    void discard_prev_map();
    void discard_submap(Submap *sm);
    bool raw_imu_up_c(Vec3 *up_c) const;
    void write_state_row(TrackStatus st, double coast_s, const SE3 *T_wb, const Vec3 *sig_p, const Vec3 *sig_r);
    void viz_emit_frame(bool ok, bool was_reloc, const SE3 &T_wb);
    void viz_emit_map();
    VizObserver *viz_ = nullptr;
    long viz_last_kf_id_ = -1;
    uint32_t viz_n_kfs_ = 0, viz_n_mps_ = 0;
    double viz_last_revisit_t_ = -1e9;
    bool viz_force_full_map_ = true;
    uint32_t viz_map_seq_ = 0;
    std::unordered_map<long, MapPoint *> viz_live_mps_;
    std::vector<cv::Point2f> viz_klt_prev_;
    std::atomic<int> dsp_sim_core_{-1};
    void loop_init_from_map();
    void loop_step(KeyFrame *kf);
    void loop_fuse_junction(KeyFrame *kf, KeyFrame *kb, const std::vector<std::pair<int, MapPoint *>> &inliers);
    void loop_launch_gba(KeyFrame *kf, const std::vector<std::pair<int, MapPoint *>> &inliers);
    void loop_try_commit_gba(KeyFrame *kf);
    PoseGraphParams pg_params() const;
    bool map_dump_head_ = false;

    SystemParams p_;
    PinholeCamera cam_;
    Pyramid pyr_;
    Matcher matcher_;
    Output *out_;
    Map map_;
    State state_ = State::NotInit;
    long frame_id_ = 0;
    Frame cur_, last_;
    bool have_last_ = false, have_vel_ = false;
    SE3 vel_;
    double vel_dt_ = 0;  // time span of vel_
    int n_suspect_ = 0;  // consecutive suspect frames
    SE3 predict() const;  // motion model pose of cur_ from last_
    bool wheel_predict(SE3 *T_cw, bool force = false) const;  // track.wheel_pred: cur_ pose from last_ by wheel-gyro dead reckoning
    bool coast_wheel_gate_ok(const SE3 &T_cand, double ref_t, const SE3 &T_wb_ref, const Vec3 &bg_ref, SE3 *T_cw_wheel_out = nullptr) const;
    // gyro rotation R_{b(t0) <- b(t1)} (zero bias), false without IMU coverage
    bool gyro_delta(double t0, double t1, Mat3 *dR) const;
    Mat3 gyro_cam_delta(const Mat3 &dRb) const;  // camera rotation R_{c(t1) <- c(t0)}
    std::deque<ImuSample> imu_buf_;
    // vi.init: IMU since the current map's first keyframe, alignment state of the current map
    void vi_step();
    void vi_apply(const ViInitResult &r, const std::vector<KeyFrame *> &kfs, const char *what);
    std::vector<ImuSample> vi_imu_to(double t, double *last_real_t = nullptr) const;
    void vi_propagate(KeyFrame *prev, KeyFrame *kf);
    // M3 5b: IMU state of the last tracked frame (pose, velocity, biases), set from each new VI
    // keyframe and carried frame to frame by the IMU; the predicted pose of the current frame
    void vi_frame_predict();
    int opt_pose();
    int n_prior_used_ = 0;
    int n_coast_rec_ = 0;
    long n_klt_lost_try_ = 0, n_klt_lost_rec_ = 0;
    bool klt_lost_rec_ = false;
    int n_dc_skip_ = 0;  // kf.decouple: re-find frames that made no keyframe
    int n_dc_blur_defer_ = 0;
    int dc_blur_defer_n_ = 0;
    bool dc_blur_pending_ = false;
    double dc_sharp_ema_ = 0.0;
    double dc_blur_last_sharp_ = 0.0;
    bool oracle_init_ = false;
    bool oracle_probe_ = false;
    bool oracle_allow_on_ = false;
    FILE *oracle_probe_f_ = nullptr;
    std::vector<long> oracle_allow_ids_;
    size_t oracle_allow_idx_ = 0;
    void vi_frame_update(bool from_kf, const KeyFrame *kf);
    EskfParams eskf_params() const;
    Eskf eskf_;
    SE3 eskf_pred_rel_cw_;
    bool eskf_pred_rel_ok_ = false;
    const PosePrior *vi_prior() const { return pred_ok_ && p_.track_vi_prior_r > 0 ? &pred_prior_ : nullptr; }
    bool fr_ok_ = false, pred_ok_ = false;
    double fr_t_ = 0;
    Mat3 fr_Rwb_ = Mat3::Identity();
    Vec3 fr_p_ = Vec3::Zero(), fr_v_ = Vec3::Zero(), fr_ba_ = Vec3::Zero(), fr_bg_ = Vec3::Zero();
    ImuPreint pred_pre_;
    PosePrior pred_prior_;  // IMU state of a new keyframe from its predecessor
    std::deque<ImuSample> vi_imu_;
    bool vi_done_ = false;
    double vi_init_t_ = 0.0;
    double vi_gap_rec_until_ = 0.0;
    double vi_gap_rec_since_ = 0.0;
    bool recovery_replay_started_ = false;
    int vi_gap_rec_stable_ = 0;
    bool vi_gap_rec_has_prev_ = false;
    double vi_gap_rec_rot_deg_ = 0.0;
    double vi_gap_rec_dv_ = 0.0;
    Mat3 vi_gap_rec_last_R_ = Mat3::Identity();
    Vec3 vi_gap_rec_last_v_ = Vec3::Zero();
    std::deque<std::pair<double, Vec3>> vi_gap_rec_ba_hist_;
    void trigger_vi_gap_rec(double t, const char *tag = "unknown") {
        if (p_.vi_ba_gap_rec_s > 0.0) {
            vi_gap_rec_until_ = std::max(vi_gap_rec_until_, t + p_.vi_ba_gap_rec_s);
            vi_gap_rec_since_ = t;
            vi_gap_rec_stable_ = 0;
            vi_gap_rec_has_prev_ = false;
            vi_gap_rec_rot_deg_ = 0.0;
            vi_gap_rec_dv_ = 0.0;
            vi_gap_rec_ba_hist_.clear();
            if (out_) out_->event("vi gap rec trigger at %.9f: %s\n", t, tag);
        }
    }
    double vi_next_check_ = 0;
    double vi_ex_log_t_ = -1e18;  // vi.init_excite: last "waiting" event
    bool vi_prov_ = false;        // vi.scale_prov: the map scale is provisional
    bool vi_scale_ok_ = false;    // a VI check agreed with the map scale since the last (re-)alignment
    double vi_prov_t0_ = 0, vi_prov_since_ = 0;  // first keyframe of the cumulative window; when it began
    double vi_prov_acc_ = 1.0, vi_prov_prev_ = 0.0;  // scale applied since the init; previous check scale in init-frame units
    double vi_check_after_t_ = 0;  // vi check ignores keyframes before a relocalization discontinuity
    double vi_prev_check_ = 0;     // last trusted check scale of this map (0: none)
    int vi_nonpos_streak_ = 0;     // consecutive status == -5 vi.check results (vi.gate_nonpos_consist)
    double zupt_since_ = -1;  // start of the current small-flow run (-1: moving)
    bool zupt_still_ = false;
    double vi_static_ref_ = -1, vi_static_end_ = -1, last_init_t_ = -1;  // still interval of the init reference (s)
    double vi_last_check_ = 0;     // last check scale with gravity < vi_realign_grav (0: none)
    double vi_last_wcheck_ = 0;    // last wheel-window check scale (wheel.realign_mode=2)
    double vi_last_realign_t_ = -1e18;  // timestamp of last vi realign (vi.realign_cool_s)
    int vi_realign_count_ = 0;          // number of vi realigns applied in current map (vi.realign_max)
    double vi_last_realign_ls_ = 0.0;   // log of the last realign's undamped scale (vi.realign_damp_rep direction test)
    double vi_last_ok_t_ = -1.0;        // latest timestamp where scale check was within vi_realign_min (vi.realign_local)
    std::string vi_reset_;          // gate fired: reset at the end of this frame

    // KLT bridge state, all belonging to last_ (the image the tracks are in)
    // non-keyframe frame: 0 no pose, 1 pose but an ORB keyframe frame is due, 2 KLT frame done
    int klt_track(const std::vector<cv::Mat> &pyr, bool lost = false);
    bool track_seeded(const std::vector<MapPoint *> &seeds);  // ORB frame: search around the KLT pose
    void klt_seed(bool fresh);  // tracks from cur_'s inliers (fresh: an ORB frame, new seed count)
    std::vector<cv::Mat> klt_pyr_;
    kern::KltPyr klt_own_pyr_, klt_cur_own_pyr_;  // M7-6 own pyramid (ping-pong buffers)
    // klt.revive: saved last-KF pyramid & landmark pool to revive dropped points
    kern::KltPyr klt_kf_own_pyr_;
    std::vector<cv::Mat> klt_kf_pyr_;
    std::vector<cv::Point2f> klt_kf_pts_;
    std::vector<MapPoint *> klt_kf_mps_;
    std::vector<Vec3> klt_kf_X_;
    std::vector<uint8_t> klt_kf_bo_;
    long n_klt_revive_tries_ = 0, n_klt_revived_ = 0;
    long n_st_gate_checked_ = 0, n_st_gate_dropped_ = 0, n_st_gate_ransac_ = 0;
    // 2D LiDAR state (dev_plan 2.7)
    bool has_lidar2d_ = false;
    SE3 T_il_;  // body/IMU <- laser
    const Lidar2DScan *cur_lidar_scan_ = nullptr;
    Lidar2DIcp lidar_icp_;
    Lidar2DIcp lidar_init_icp_;
    SE3 lidar_init_T_;
    bool lidar_init_has_T_ = false;
    std::vector<std::pair<double, double>> lidar_init_path_;  // (t, cumulative metric dist m)
    bool lidar_prior_ok_ = false;
    PosePrior lidar_prior_;
    // Latest valid 10 Hz ICP result for async KF attachment (handles 30 Hz cam / 10 Hz LiDAR mismatch)
    bool last_lidar_ok_ = false;
    double last_lidar_t_ = -1e9;
    SE3 last_lidar_Twb_icp_, last_lidar_Twb_odom_;
    Mat3 last_lidar_Lambda_ = Mat3::Zero();
    int last_lidar_n_inl_ = 0;
    std::vector<Vec3> last_lidar_pts_kf_;
    std::deque<std::pair<double, double>> lidar_path_;  // rolling (t, cumulative metric ICP dist) for delayed scale realign
    bool lidar_realigned_ = false;
    double last_lidar_loop_t_ = -1e9;
    long n_lidar_scans_ = 0, n_lidar_icp_ok_ = 0, n_lidar_prior_used_ = 0, n_lidar_lost_rec_ = 0, n_lidar_loops_ = 0;
    kern::KltPyr st_pyr_l_, st_pyr_r_;             // stereo: left / right pyramids of a keyframe frame
    long st_pyr_r_frame_id_ = -1;
    int st_pyr_r_levels_ = -1;
    void ensure_stereo_pyr_r(int ml, bool count_ops);
    cv::Mat klt_img_, klt_cur_img_;  // klt.gain: previous / current images
    cv::Mat normalize_brightness(const cv::Mat &in);
    float eq_hist_[256] = {};
    uint8_t eq_lut_[256] = {};
    int eq_frames_ = 0;
    std::deque<Frame> init_buf_;
    std::deque<double> init_disp_;  // median pixel displacement from init_ref_ per init_buf_ entry
    std::deque<Frame> recent_kff_;  // init.reuse_s: recent keyframe frames  // init.multi: frames between the init reference and now
    Vec3 gyro_bias_ = Vec3::Zero();  // body frame, rad/s; survives reset()
    Mat3 gb_acc_ = Mat3::Identity(), gb_R_wb_ = Mat3::Identity();  // gyro rotation / pose at the last keyframe frame
    double gb_t_ = 0;
    bool gb_valid_ = false;
    std::vector<cv::Point2f> klt_pts_;
    std::vector<MapPoint *> klt_mps_;  // null: a track without a map point (gftt)
    std::vector<Vec2> klt_kpu_;        // undistorted klt_pts_
    std::vector<Vec3> klt_snap_X_;     // sys.async: thread-local snapshot of klt_mps_[i]->X (race-free KLT frames)
    int klt_seed_n_ = 0;               // tracks with map points at the last keyframe frame
    int klt_pre_sync_n_ = -1;          // kf.sync_mps=2: pre-sync inlier count preserved as klt_seed_n_
    double last_flow_p90_ = 0.0;       // previous frame's 90th-percentile KLT flow (px) for klt.own_win_hi
    int klt_inl_prev1_ = -1, klt_inl_prev2_ = -1;  // last 2 KLT inlier counts for klt.decay_drop
    double fg_dt_ema_ = 0.0;           // EMA frame period (s) for sys.async_defer_dt_k
    // KLT tracks of the frame before ORB was extracted (carried over if ORB does not re-find them)
    std::vector<cv::Point2f> klt_carry_pts_;
    std::vector<Vec2> klt_carry_kpu_;
    std::vector<MapPoint *> klt_carry_mps_;
    // initialization
    bool have_init_ref_ = false;
    Frame init_ref_;
    // Sliding-window KLT SfM initializer (init.sfm)
    struct SfmObs {
        int tid = -1;
        Vec2 u_undist = Vec2::Zero();
        int kp_idx = -1;  // snapped index in f->kps (-1 if not snapped)
    };
    struct SfmFrame {
        long id = 0;
        double t = 0.0;
        std::shared_ptr<const Features> f;
        std::vector<SfmObs> obs;
    };
    std::deque<SfmFrame> sfm_win_;
    std::vector<int> sfm_tids_;
    std::vector<cv::Point2f> sfm_pts_;
    std::vector<cv::Mat> sfm_prev_pyr_;
    kern::KltPyr sfm_prev_own_pyr_;
    int next_sfm_tid_ = 1;
    void sfm_clear();
    void initialize_sfm(const std::vector<cv::Mat> &pyr, const cv::Mat &img);
    // tracking
    KeyFrame *ref_kf_ = nullptr;
    long last_kf_frame_ = 0;
    KeyFrame *last_kf_ = nullptr;  // most recent keyframe (geometric keyframe gate)
    int lost_count_ = 0;
    int map_no_ = 0;  // maps started so far (point ids restart with each map)
    int n_inliers_ = 0;
    std::vector<KeyFrame *> local_kfs_;
    std::vector<MapPoint *> local_mps_;
    std::unordered_map<MapPoint *, std::pair<cv::Point2f, Vec2>> klt_obs_pref_;
    std::deque<MapPoint *> recent_mps_;
    // M4: frozen previous map + MIH index for relocalization after reset
    Map prev_map_;
    MihIndex prev_mih_;
    bool prev_vi_done_ = false;
    int prev_map_no_ = -1;
    Vec3 prev_ba_ = Vec3::Zero(), prev_bg_ = Vec3::Zero();
    bool prev_has_bias_ = false;
    // vi.reset_carry (P2.1): gyro bias of the last VI-aligned generation (survives resets)
    bool carry_valid_ = false;
    double carry_t_ = 0.0;
    Vec3 carry_bg_ = Vec3::Zero();
    long n_carry_used_ = 0;
    int prev_reloc_streak_ = 0;
    double prev_reloc_t_ = -1;
    SE3 prev_reloc_T_cw_;
    bool reloc_init_vi_ = false;
    Vec3 reloc_init_v_ = Vec3::Zero();
    int n_prev_reloc_ = 0;
    int n_prev_reloc_tries_ = 0;
    // M4: in-map MIH relocalization during State::Lost (reloc.lost)
    MihIndex lost_mih_;
    int lost_reloc_streak_ = 0;
    double lost_reloc_t_ = -1;
    SE3 lost_reloc_T_cw_;
    bool lost_reloc_hit_ = false;
    Vec3 lost_reloc_v_ = Vec3::Zero();
    int n_lost_reloc_ = 0;
    // M4: live incremental MIH loop closure + 4-DoF Pose Graph
    MihIndex loop_mih_;
    std::deque<std::pair<int, KeyFrame *>> loop_pending_kfs_;  // (pg_idx, kf) awaiting age-gated MIH indexing
    PoseGraph pg_;
    bool loop_cand_valid_ = false;
    double loop_cand_t_ = -1.0;
    Vec3 loop_cand_t_mo_ = Vec3::Zero();
    double loop_cand_yaw_mo_ = 0.0;
    int loop_cand_streak_ = 0;
    std::atomic<int> loop_confirm_pending_{0};
    std::atomic<double> loop_confirm_t_{-1.0};
    int n_dc_loop_confirm_ = 0;
    int n_loop_tries_ = 0;
    int n_loop_pnp_ok_ = 0;
    int n_loop_accepted_ = 0;
    int n_loop_reject_rival_ = 0;
    int n_loop_reject_yaw_ = 0;
    int n_loop_reject_scale_ = 0;
    int n_loop_reject_spread_ = 0;
    int n_loop_mih_hit_ = 0;
    int n_loop_match_ok_ = 0;
    int n_loop_pnp_rej_inl_ = 0;
    int n_loop_pnp_rej_tilt_ = 0;
    int n_loop_pnp_rej_ref_ = 0;
    int n_loop_rej_dp_ = 0;
    int n_loop_consist_start_ = 0;
    int n_loop_consist_break_pos_ = 0;
    int n_loop_consist_break_yaw_ = 0;
    int n_loop_pending_culled_ = 0;
    // Delayed snapshot Full Global BA (loop.gba, dev_plan 2.8)
    bool gba_pending_ = false;
    int gba_epoch_ = 0;
    GbaSnapshot gba_snap_;
    double gba_last_launch_t_ = -1e9;
    int n_gba_launched_ = 0;
    int n_gba_committed_ = 0;
    int n_gba_rejected_ = 0;
    int n_gba_discarded_ = 0;
    double gba_total_ms_ = 0.0;
    size_t gba_commit_pg_loops_ = 0;
    // Dedicated 3rd low-priority worker thread for Full Global BA (active when sys.async=1, sim=0, loop.gba=1, gba_sim=0)
    std::thread gba_thread_;
    std::mutex gba_mtx_;
    std::condition_variable gba_cv_;
    bool gba_stop_ = false;
    bool gba_job_ready_ = false;
    bool gba_running_ = false;
    bool gba_result_ready_ = false;
    std::atomic<bool> gba_res_flag_{false};
    GbaSnapshot gba_job_snap_;
    GbaSnapshot gba_res_snap_;
    BaStats gba_res_stats_;
    double gba_res_ms_ = 0.0;
    bool gba_use_thread() const { return p_.loop_gba > 0 && p_.sys_async && p_.sys_async_sim_ms <= 0.0 && p_.loop_gba_sim_ms <= 0.0; }
    void gba_worker_loop();
    void stop_gba();
    // M5: wheel odometry state (ground robot)
    bool has_wheel_ = false;
    SE3 T_bi_;  // base_link <- imu
    std::deque<OdomSample> odom_buf_;
    double wheel_scale_ = 1.0;
    int n_wheel_used_ = 0;
    int n_wheel_slip_ = 0;
    bool wheel_at(double t, double *vx, double *wz) const;
    // M6: state/covariance output, health gate, and Atlas submap atlas
    bool state_head_ = false;
    Mat6 last_cov_wb_ = Mat6::Identity() * 1e-4;
    bool have_cov_ = false;
    int ba_reject_streak_ = 0;
    int n_health_resets_ = 0;
    int active_submap_id_ = 0;
    int next_submap_id_ = 1;
    std::vector<std::unique_ptr<Submap>> submaps_;
    int prev_reloc_submap_id_ = -1;
    int merge_cand_submap_id_ = -1;
    double merge_cand_t_ = -1.0;
    SE3 merge_cand_T_no_;
    double merge_cand_s_ = 1.0;
    int merge_cand_streak_ = 0;
    int n_submap_merges_ = 0;
    int n_coast_out_ = 0;
    int n_cell_culled_ = 0;
    std::unordered_set<long> cell_kept_dt_ids_;  // kfcull.cell_keep_dt: distinct KFs kept at least once
    int n_red_kept_dt_ = 0;     // kfcull.cell_keep_dt: redundancy culls skipped
    int n_red_kept_active_ = 0; // kfcull.active_keep_dt: active-window redundancy culls skipped
    int n_cull_gap_red_ = 0, n_cull_gap_cell_ = 0;  // culls that left a live KF gap > vi.ba_max_dt
    int n_cull_gap_red_recent_ = 0, n_cull_gap_red_old_ = 0;  // rank from newest <= max_free vs > max_free
    int n_cull_gap_red_age5_ = 0, n_cull_gap_red_agege5_ = 0; // cur->t - k->t < 5s vs >= 5s
    long n_ba_imu_gap_ = 0;     // local BA free KFs without IMU factor because of a gap > vi.ba_max_dt
    long n_ba_imu_gap_chain_ = 0, n_ba_imu_gap_recent_ = 0, n_ba_imu_gap_old_ = 0;
    long n_ba_imu_old_fac_ = 0, n_ba_imu_bnd_ = 0, n_ba_imu_bnd_old_ = 0;
    long n_ba_imu_cull_bridge_ = 0, n_ba_imu_cull_uncovered_ = 0;
    int n_bo_created_ = 0;
    int n_bo_promoted_ = 0;
    // 2-tier point promotion (map.two_tier)
    struct PointCand {
        Vec3 X = Vec3::Zero();
        KeyFrame *ref = nullptr;
        long first_kf = 0;
        std::vector<std::pair<KeyFrame *, int>> obs;
        uint8_t desc[32] = {};
        int ref_oct = 0;
        double min_dist = 0.0, max_dist = 0.0;
        Vec3 normal = Vec3::UnitZ();
    };
    std::deque<PointCand> cands_;
    int n_tier_created_ = 0;
    int n_tier_promoted_ = 0;
    int n_tier_dropped_ = 0;
    void promote_candidates(KeyFrame *kf);
    // SVO sparse image alignment blur fallback (track.svo_align)
    int svo_bridge_streak_ = 0;
    int n_svo_tries_ = 0;
    int n_svo_feat_rec_ = 0;
    int n_svo_bridged_ = 0;
    // Frozen sharp reference anchor while bridging through multi-frame blur (avoids blur-to-blur drift)
    bool svo_anchor_valid_ = false;
    kern::KltPyr svo_anchor_pyr_;
    SE3 svo_anchor_T_;
    double svo_anchor_t_ = 0.0;
    std::vector<kern::SvoPoint> svo_anchor_pts_;
    std::vector<MapPoint *> svo_anchor_mps_;
    // Rolling sharp anchor cache updated on healthy sharp frames (track.svo_sharp_anchor)
    bool svo_sharp_valid_ = false;
    kern::KltPyr svo_sharp_pyr_;
    // UGV slip-free wheel+gyro kinematic bridge state (track.wheel_bridge_s)
    bool wb_active_ = false;
    double wb_t0_ = 0.0;
    SE3 wb_Twb0_;
    Vec3 wb_bg_ = Vec3::Zero(), wb_ba_ = Vec3::Zero();
    bool wb_seed_valid_ = false;
    double wb_seed_t_ = 0.0;
    SE3 wb_seed_Tcw_, wb_seed_Twb_;
    std::shared_ptr<const Features> wb_seed_f_;
    int n_wheel_bridge_ = 0;
    int n_wheel_bridge_reattach_ = 0;
    double wb_last_bridge_t_ = -1e18;
    double wb_noloop_until_ = -1e18;
    long n_lidar_gated_zupt_ = 0;
    long n_lidar_gated_tilt_ = 0;
    SE3 svo_sharp_T_;
    double svo_sharp_t_ = 0.0;
    std::vector<cv::Point2f> svo_sharp_kps_;
    std::vector<MapPoint *> svo_sharp_mps_;
    void update_svo_sharp_anchor();
    bool try_svo_align(bool *bridged);
    // Async tracking / mapping split (sys.async=1; default 0 = single-threaded deterministic)
    std::thread bg_thread_;
    std::mutex bg_mtx_;
    std::condition_variable bg_cv_;
    mutable std::mutex imu_mtx_;
    std::atomic<bool> bg_busy_{false};
    bool bg_stop_ = false;
    KeyFrame *bg_kf_ = nullptr;
    double bg_kf_t_ = 0.0;
    double bg_last_ms_ = 0.0;
    // hand-over: the foreground tracks against a snapshot until it applies the backend result
    bool bg_ctx_ = false;          // run_kf_backend runs as the async backend (no foreground state writes)
    bool bg_pending_ = false;      // a launched backend result not yet applied by the foreground
    KeyFrame *bg_ho_kf_ = nullptr;  // launched keyframe
    SE3 bg_kf_T0_;                 // its pose at launch
    bool bg_vi_done0_ = false;     // vi_done_ at launch (the foreground's view while pending)
    size_t bg_n_kfs0_ = 0;
    double bg_frame_s_ = 1.0;      // backend world change X' = s R X + t (vi_apply), composed
    Mat3 bg_frame_R_ = Mat3::Identity();
    Vec3 bg_frame_t_ = Vec3::Zero();
    bool bg_frame_change_ = false;
    bool bg_lidar_reset_ = false;
    std::string bg_frame_what_;
    double bg_sim_until_ = 0.0;    // sys.async_sim_ms: simulated completion time
    int bg_defer_n_ = 0;
    std::string fg_reset_;         // foreground health reset raised while a result is pending
    std::vector<uint8_t> klt_snap_bo_;  // bearing_only flags of klt_snap_X_
    std::vector<MapPoint *> bg_seed_mps_;  // initial klt_mps_ snapshot at KF launch for exact post-BA klt_seed_n_
    uint8_t bg_dyn_grid_[48] = {};         // thread-safe dyn_grid_ snapshot for backend triangulation
    int n_bg_launch_ = 0, n_bg_handover_ = 0, n_bg_wait_ = 0, n_bg_defer_ = 0;
    int n_bg_seed_cull_ = 0, n_bg_mp_rep_ = 0;
    double bg_wait_ms_ = 0.0;
    bool bg_running(double t) const;
    bool vi_done_fg() const { return bg_pending_ ? bg_vi_done0_ : vi_done_; }
    void bg_handover(double t);
    void bg_sync();  // wait for the backend, then hand over
    void run_kf_backend(KeyFrame *kf);
    void bg_worker_loop();
    void launch_bg(KeyFrame *kf);
    void wait_bg();
    void stop_bg();
    // Robot / accuracy extensions (default off)
    uint8_t dyn_grid_[48] = {};  // 8x6 dynamic mask TTL frames (track.dyn_mask)
    int dyn_cell(const cv::Point2f &pt) const;
    void update_dyn_mask();
    float grav_brief_angle() const;
};

}  // namespace ls
#endif
