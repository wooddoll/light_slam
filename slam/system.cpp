#include "system.h"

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

void SystemParams::declare(Config *c)
{
    c->declare("orb.n_features", "1000", "ORB features per image");
    c->declare("orb.scale", "1.2", "pyramid scale factor");
    c->declare("orb.levels", "8", "pyramid levels");
    c->declare("orb.fast_th", "20", "FAST threshold (retried with orb.fast_min if too few)");
    c->declare("orb.fast_min", "7", "fallback FAST threshold");
    c->declare("map.max_desc", "4", "descriptors per map point (dev_plan 2.2)");
    c->declare("map.desc_angle_deg", "30", "new descriptor if the viewing direction differs more");
    c->declare("map.desc_hamming", "35", "new descriptor if farther than this from all stored");
    c->declare("map.replace_clean", "0", "TODO L94: enforce descriptor diversity & recompute normal/depth in Map::replace (1 = on)");
    c->declare("match.ratio_local", "0.8", "Lowe ratio, local map search");
    c->declare("match.ratio_tri", "0.8", "Lowe ratio, triangulation search");
    c->declare("match.level_win", "1", "octave window of the projection searches: [lvl - w, lvl + w - 1]; 1 = ORB, set it to the detection level step (gftt.level_step) so a window holds two detection octaves");
    c->declare("match.th_low", "50", "Hamming limit for keyframe / triangulation matches");
    c->declare("ba.point", "xyz", "local BA point parameterization: xyz | invdepth (free keyframe host)");
    c->declare("ba.max_free", "15", "free covisible keyframes in local BA (besides the new one)");
    c->declare("ba.max_fixed", "20", "fixed keyframes in local BA");
    c->declare("ba.max_pts", "0", "M5: local BA max points (0 = no cap)");
    c->declare("ba.outlier_px", "3.0", "local BA outlier threshold (level-0 px)");
    c->declare("ba.guard_move", "0.3", "BA guard: max keyframe move / median depth per BA");
    c->declare("ba.guard_rot_deg", "10", "BA guard: max keyframe rotation per BA (deg)");
    c->declare("ba.kernel", "ceres", "M7 local / global BA solver: ceres | f64 | f32 | f32c (own kernel; f32c counts ops per phase)");
    c->declare("ba.model_stop", "0", "M7-4 own kernel early stop: stop LM when predicted decrease <= model_stop * cost (0 = off)");
    c->declare("ba.max_ops", "0", "M7-4 own kernel op budget per BA pass (0 = off)");
    c->declare("ba.cull_sigma", "0", "M7-9 own kernel: cull <=3-obs points with Schur sigma = sqrt(tr(Hpp^-1)) > this (m, 0 = off)");
    c->declare("ba.max_pts_grid", "0", "M7-11b: spatially balanced 8x6 grid cap on local BA points (0 = off)");
    c->declare("ba.dogleg", "0", "Powell Dogleg trust-region BA solver (reuses Schur/LDLT on rejected steps; 0 = LM)");
    c->declare("track.pose_kernel", "ceres", "M7 pose-only solver: ceres | f64 | f32 | f32c (own kernel)");
    c->declare("track.pose_passes", "2", "pose-only outlier reclassification passes (default 2, ORB-SLAM3 = 4)");
    c->declare("klt.kernel", "opencv", "M7-6 KLT tracker: opencv | own (float32 IC-LK + Arena)");
    c->declare("klt.photo", "none", "M7-6 own KLT photometric invariance: none | mean_norm | affine");
    c->declare("klt.own_win", "11", "M7-6 own KLT odd patch width (5..21, default 11)");
    c->declare("front.feat_kernel", "opencv", "M7-7 GFTT+BRIEF extractor: opencv | own (float32/Arena active-octave)");
    c->declare("front.grav_brief", "0", "gravity-aligned BRIEF patch rotation in own feat_kernel (0 = upright)");
    c->declare("track.dyn_mask", "0", "8x6 grid clustered-outlier dynamic object masking (1 = on)");
    c->declare("track.cov_radius", "0", "pose-covariance-scaled search_local radius (1 = on)");
    c->declare("track.svo_align", "0", "SVO sparse image alignment blur fallback: 0=off, 1=feature-verified, 2=+direct blur bridge");
    c->declare("cam.kernel", "opencv", "M7-8 camera undistortion: opencv | own (pure cmath RADTAN/KB4 Newton)");
    c->declare("cam.kb4_lut", "0", "KB4 fisheye 1D 1024-entry float32 undistortion LUT (4 KB, 1 = on)");
    c->declare("reloc.pnp_kernel", "opencv", "M7-8 6-DoF reloc PnP: opencv | own (Lambda Twist P3P + MSAC RANSAC)");
    c->declare("sys.async", "0", "async KF backend thread (KLT+pose-only runs wait-free on foreground; 0 = sync deterministic)");
    c->declare("sys.async_sim_ms", "0", "sys.async: simulate the backend deterministically on one thread with this latency (ms; 0 = real thread)");
    c->declare("sys.async_defer", "0", "sys.async: a due keyframe stays a KLT frame for up to this many frames while the backend is busy (0 = block)");
    c->declare("init.min_matches", "100", "initialization: minimum matches");
    c->declare("init.min_tri", "50", "initialization: minimum triangulated points");
    c->declare("init.gyro_gate_deg", "0", "initialization: reject the two-view solution if its rotation differs from the gyro by more than this (deg, 0 = off)");
    c->declare("init.multi", "0", "multi-frame initialization: intermediate frames between the two-view pair registered by PnP and refined in one BA (0 = two-view only)");
    c->declare("init.multi_min", "2", "init.multi: intermediate frames that must register (PnP inliers) or the attempt is rejected and retried with the next frame");
    c->declare("init.multi_keep", "1", "init.multi: keep the intermediate frames as keyframes (1) or use them only for the check and the BA, then drop them (0)");
    c->declare("init.multi_parallax", "0", "init.multi: select intermediate frames by median pixel parallax increment instead of uniform time (1 = on)");
    c->declare("init.sfm", "0", "true multi-view sliding-window KLT SfM initialization (VINS-Mono style, 1 = on)");
    c->declare("init.sfm_min_frames", "5", "init.sfm: minimum window frames before attempting SfM (max 10)");
    c->declare("init.sfm_min_px", "20.0", "init.sfm: minimum median pixel parallax between anchor l and newest frame");
    c->declare("init.sfm_max_kfs", "5", "init.sfm: maximum KFs promoted to initial Map");
    c->declare("init.reuse_s", "0", "init.multi: after a reset, the keyframe frames of the last S seconds seed the next initialization (reference + candidates) instead of starting empty (0 = off)");
    c->declare("init.min_parallax_deg", "1.0", "initialization: parallax of the 50th smallest point");
    c->declare("track.th_motion", "15", "motion model search radius (px at level 0)");
    c->declare("track.min_inliers", "30", "local map tracking inliers to accept a pose");
    c->declare("track.lost_frames", "20", "frames lost before a map reset");
    c->declare("track.reloc_kfs", "0", "lost: keyframes tried for relocalization (covisible of the reference + recent; 0 = off)");
    c->declare("track.vel_dt", "0", "motion model scaled by the frame gap (1 = on; dropped frames)");
    c->declare("track.jump_ratio", "0", "suspect pose: step > ratio x motion-model step; no keyframe, velocity and last frame kept (0 = off)");
    c->declare("track.jump_floor", "0.005", "suspect pose also needs step > floor x reference keyframe median depth");
    c->declare("track.jump_max", "3", "consecutive suspect frames before one is accepted anyway");
    c->declare("track.gyro_pred", "0", "motion model rotation from the gyro (1 = on)");
    c->declare("track.gyro_gate_deg", "0", "suspect pose: tracked rotation differs from the gyro by more than this (deg; 0 = off)");
    c->declare("front.detector", "orb", "keypoints: orb (M1) | gftt (GFTT + upright BRIEF, KLT tracks kept as keypoints; implies front.klt)");
    c->declare("gftt.n", "400", "gftt: keypoints per image (tracks + new corners)");
    c->declare("gftt.min_dist", "12", "gftt: minimum corner distance / free radius around tracks (px)");
    c->declare("gftt.keep_tracks", "1", "gftt: KLT tracks become keyframe keypoints (0: fresh corners, map points re-found by descriptor around the KLT pose)");
    c->declare("gftt.levels", "1", "gftt: detection levels (1: single level; > 1: octaves 0, step, ... with ORB octave logic)");
    c->declare("gftt.level_step", "2", "gftt: octave step between detection levels");
    c->declare("gftt.radius", "1.0", "gftt: local map search radius factor");
    c->declare("gftt.quality", "0.01", "gftt: relative minimum eigenvalue");
    c->declare("gftt.fast", "0", "gftt: > 0 = FAST threshold; corners are FAST candidates ranked by the Shi-Tomasi score (no full-image eigenvalue pass)");
    c->declare("front.klt", "0", "KLT bridge: ORB only on keyframe frames, map point KLT tracks between (1 = on)");
    c->declare("klt.fb_px", "0.5", "KLT forward-backward limit (px; 0 = no backward pass)");
    c->declare("klt.win", "21", "KLT window (px)");
    c->declare("klt.fb_levels", "-1", "KLT backward pass pyramid levels (-1: klt.levels; VINS uses 1)");
    c->declare("klt.iters", "30", "KLT iterations per level");
    c->declare("klt.levels", "3", "KLT pyramid levels above the image");
    c->declare("klt.kf_ratio", "0.7", "ORB keyframe frame when KLT inliers < ratio x seeded tracks");
    c->declare("klt.min", "50", "ORB keyframe frame when KLT inliers fall below this");
    c->declare("klt.keep_fallback", "0", "gftt without kept tracks: if the keyframe frame cannot re-find the KLT map points by descriptor although the KLT pose held, re-extract with the KLT positions as keypoints (1 = on)");
    c->declare("klt.motion_map", "0", "KLT lost after a KLT frame (no descriptors): project the last frame's map points around the motion-model pose (1 = on)");
    c->declare("klt.fallback_min", "0", "klt.fallback: KLT inliers needed to keep the KLT pose (0: klt.min)");
    c->declare("klt.blur_dps", "0", "a keyframe is due on a KLT frame but the gyro rate since the last frame exceeds this (deg/s): defer the keyframe, keep the KLT pose (0 = off)");
    c->declare("klt.seed_local", "0", "the keyframe frame re-finds too few KLT map points by descriptor: search the whole local map at the KLT pose before giving up (1 = on)");
    c->declare("klt.seed_radius", "1.0", "radius factor of the keyframe frame's re-find of the KLT map points (search_local th)");
    c->declare("vi.init", "0", "visual-inertial alignment (M3): rotate the map to gravity and scale it to metres after vi.init_s seconds (1 = on)");
    c->declare("vi.init_s", "4", "vi.init: map age (s, first keyframe to now) before the alignment");
    c->declare("vi.min_kfs", "10", "vi.init: keyframes needed");
    c->declare("vi.max_g_ratio_err", "0.1", "vi.init: accept when the unconstrained |G| / 9.81 is within 1 +- this");
    c->declare("vi.check_s", "0", "after the alignment: log the alignment of the recent keyframes every this many s (0 = off; diagnosis, nothing applied)");
    c->declare("vi.check_window", "10", "vi.check_s: seconds of keyframes");
    c->declare("vi.ba", "0", "IMU factors (velocity, shared-rate biases) in the local BA after vi.init (1 = on)");
    c->declare("vi.ba_max_dt", "1.0", "vi.ba: longest keyframe gap with an IMU factor (s)");
    c->declare("vi.imu_keep_s", "15", "IMU samples kept after the alignment (s)");
    c->declare("vi.realign", "0", "apply a stable, trusted vi.check_s alignment to the whole map (scale, gravity, velocities, biases; 1 = on)");
    c->declare("vi.realign_min", "0.08", "vi.realign: |log scale| below this is left alone (check noise: |log| p90 0.054)");
    c->declare("vi.realign_agree", "0.05", "vi.realign: the previous check's scale must agree within this |log| ratio");
    c->declare("vi.realign_keep_g", "0", "vi.realign: keep the current gravity, re-solve velocities and scale with it (1 = on; 2 = only when that scale agrees with the check within vi.realign_agree)");
    c->declare("vi.realign_grav", "5", "vi.realign: check gravity error below this (deg)");
    c->declare("vi.static", "0", "vi.init: gravity and gyro bias from the IMU mean while the init reference stays still (1 = on)");
    c->declare("vi.static_px", "2.0", "vi.static: median track displacement from the init reference below this (px) = still (EuRoC at rest with motors on: ~1.4 px jitter)");
    c->declare("vi.static_min_s", "0.5", "vi.static: shortest still interval used");
    c->declare("vi.ba_acc_k", "15", "vi.ba: accelerometer white noise inflation over the EuRoC datasheet 2.0e-3 (imu_noise_default: 15)");
    c->declare("vi.ba_gyr_k", "7", "vi.ba: gyro white noise inflation over the EuRoC datasheet 1.6968e-4 (imu_noise_default: 7)");
    c->declare("vi.ba_fixed_max", "-1", "M5: cap fixed_kfs in local_ba when vi.ba is active (-1 = default ba.fixed, 1 = gauge anchor only)");
    c->declare("vi.init_ba_prior", "0", "M5: MAP prior sigma on ba in vi_init_align when estimate_ba is true (0 = off)");
    c->declare("vi.zupt", "0", "ZUPT: still camera (small KLT flow) blocks frame-count keyframes and puts a zero-velocity prior on still keyframes (needs vi.ba; 1 = on)");
    c->declare("vi.zupt_px", "0.3", "vi.zupt: median KLT flow per frame below this (px)");
    c->declare("vi.zupt_q", "0.5", "vi.zupt: flow quantile compared with vi.zupt_px (0.5 = median)");
    c->declare("vi.zupt_s", "0.3", "vi.zupt: ... for at least this long (s)");
    c->declare("vi.zupt_sigma", "0.01", "vi.zupt: zero-velocity prior sigma (m/s)");
    c->declare("vi.zupt_acc_std", "0", "M5: vi.zupt max per-axis accel std (m/s^2) over recent window (0 = off)");
    c->declare("vi.zupt_gyr_max", "0", "M5: vi.zupt max gyro norm (rad/s) over recent window (0 = off)");
    c->declare("vi.zupt_huber", "0", "M5: vi.zupt Huber loss scale on ZeroVelCost (0 = off)");
    c->declare("vi.gate", "0", "health gate on the vi.check_s alignments: reset the map when the IMU scale jumps or turns non-positive (1 = on)");
    c->declare("vi.gate_jump", "0.3", "vi.gate: |log| of the scale ratio between consecutive checks");
    c->declare("vi.gate_grav", "10", "vi.gate: checks whose gravity is off by more than this (deg) are not trusted (low excitation, b_a trade)");
    c->declare("vi.init_guard", "0", "vi.init: require effective IMU-covered moving KF span >= vi.init_s and bounded cond before accepting initial alignment (1 = on)");
    c->declare("vi.init_max_cond", "80", "vi.init_guard: max condition number accepted before 2*vi.init_s timeout");
    c->declare("vi.init_excite", "0", "vi.init: attempt the first alignment when the window has enough motion (vi.init_min_acc, vi.init_min_par_deg) instead of after vi.init_s of map age, and reject results with rot rms > 1 deg (1 = on)");
    c->declare("vi.init_min_acc", "0.08", "vi.init_excite: std of the per-keyframe-interval mean IMU acceleration (m/s^2)");
    c->declare("vi.init_min_par_deg", "3.0", "vi.init_excite: median ray parallax between the window's first keyframe and some later keyframe (deg)");
    c->declare("vi.init_agree", "0", "vi.init_excite: |log scale ratio| allowed between the window and the window without its newest keyframe (0 = off)");
    c->declare("vi.scale_prov", "0", "provisional scale: an initial alignment with relative scale sigma > vi.scale_prov_sig keeps the scale provisional; vi.check_s then aligns all keyframes since the initialization, re-aligns the map when two consecutive checks agree within vi.scale_prov_agree, and does not reset on scale jumps until confirmed (agreement over a window >= vi.scale_prov_min_s, or vi.scale_prov_max_s) (1 = on)");
    c->declare("vi.scale_prov_sig", "0.05", "vi.scale_prov: relative scale sigma of the initial alignment (residual variance x (M^T M)^-1) above which the scale is provisional");
    c->declare("vi.scale_prov_agree", "0.03", "vi.scale_prov: |log| ratio within which consecutive cumulative check scales agree");
    c->declare("vi.scale_prov_min_s", "20", "vi.scale_prov: cumulative window span needed to confirm (s)");
    c->declare("vi.scale_prov_max_s", "60", "vi.scale_prov: the scale is confirmed after this long anyway (s)");
    c->declare("vi.scale_prov_kfs", "40", "vi.scale_prov: keyframes of the cumulative alignment (evenly subsampled)");
    c->declare("vi.check_ba", "1", "vi.check_s: estimate the accelerometer bias");
    c->declare("track.vi_pred", "0", "after vi.init: frame pose predicted by IMU preintegration from the last frame's IMU state; 1 = it replaces the motion model (KLT start), 2 = only for the track.vi_prior_* prior (motion model unchanged)");
    c->declare("track.vi_prior_r", "0", "track.vi_pred: the prediction as a pose-only prior, rotation sigma (deg; 0 = no prior)");
    c->declare("track.vi_prior_weak", "0", "track.vi_prior_r > 0: 0 = prior on every pose-only solve; N > 0 = only when the solve without it keeps fewer than N inliers (weak frames; the prior-free poses keep the vi.check gate independent)");
    c->declare("track.vi_prior_p", "0.02", "track.vi_pred prior: camera-centre sigma (m)");
    c->declare("track.vi_coast_s", "0", "lost after vi.init: propagate IMU pose up to S seconds for local-map projection recovery (0 = off)");
    c->declare("track.vi_motion_map", "0", "after vi.init: track_motion_map uses IMU predicted pose when KLT fails (1 = on)");
    c->declare("track.vi_bg", "0", "gyro prediction uses the IMU BA / alignment gyro bias of the newest keyframe (needs vi.init; 1 = on)");
    c->declare("track.gyro_bias_ema", "0", "online gyro bias from tracked rotations: EMA weight per tracked frame (0 = off, bias 0); kept across resets");
    c->declare("klt.gain", "0", "KLT brightness gain: the previous image is scaled to the current mean (4x4 subsample) before LK when they differ by more than 3% (1 = on)");
    c->declare("klt.gain_max", "0", "klt.gain: skip the correction when |gain - 1| exceeds this, so a large exposure jump fails KLT and goes to the map search (0 = no limit)");
    c->declare("img.eq", "0", "brightness normalization before detection and KLT: 0 none, 1 per-frame equalizeHist, 2 one-pass lagged LUT (vio_test HISTLAG_S4E: 4x4-subsampled histogram, EMA)");
    c->declare("img.eq_ema", "0.5", "img.eq 2: histogram EMA weight of the previous frames");
    c->declare("kf.sync_mps", "0", "after local mapping, the new keyframe's map points (new, fused, BA outliers removed) become the frame's matches, so KLT tracks them (1 = on)");
    c->declare("klt.fallback", "0", "keyframe frame tracking fails although the KLT pose held (>= klt.min inliers): keep the KLT pose, no keyframe (1 = on)");
    c->declare("klt.carry", "1", "keep KLT tracks the ORB keyframe frame did not re-match, if they fit its pose (1 = on)");
    c->declare("klt.predict", "1", "KLT initial flow from the motion-model pose (1 = on)");
    c->declare("klt.pred_distort", "0", "klt.predict: re-distort projected points for the initial LK flow (1 = on; fixes fisheye/KB4)");
    c->declare("track.reloc_min_inliers", "50", "lost: local map inliers to accept a relocalization");
    c->declare("kf.min_frames", "0", "frames between keyframes, minimum");
    c->declare("kf.min_baseline", "0", "no keyframe while baseline to the last keyframe / its median depth is below this, unless tracking is weak or the map young (0 = off)");
    c->declare("kf.young_kfs", "0", "kf.min_frames applies only once the map has this many keyframes");
    c->declare("kf.weak_ratio", "0", "bypass kf.min_frames when inliers < ratio x reference keyframe points (0 = off)");
    c->declare("kf.max_frames", "20", "frames between keyframes, maximum");
    c->declare("kf.ref_ratio", "0.9", "new keyframe when inliers < ratio x reference keyframe points");
    c->declare("tri.neighbors", "20", "covisible keyframes searched for new points");
    c->declare("fuse.max_targets", "0", "cap on the keyframes fused with a new keyframe (first-order neighbors first, then second-order); 0 = no cap");
    c->declare("tri.min_baseline", "0.03", "new points: keyframe pair baseline / neighbour median depth, minimum");
    c->declare("tri.starve_points", "150", "below this many tracked points a keyframe triangulates with tri.min_baseline_starved");
    c->declare("tri.min_baseline_starved", "0.01", "pair baseline / depth minimum while the map is starved");
    c->declare("tri.min_parallax_deg", "1.0", "new point minimum parallax");
    c->declare("tri.floor_z", "0", "floor-reflection filter: discard triangulated points below cam_z - floor_z after VI (m, 0 = off)");
    c->declare("tri.rot_comp_px", "0", "min rotation-compensated pixel parallax for triangulation (px, 0 = off)");
    c->declare("tri.bearing_only", "0", "far/low-parallax points as bearing-only rotation constraints until parallax grows (0 = off)");
    c->declare("map.two_tier", "0", "2-tier point promotion: hold 2-view triangulations as candidates until observed in >= map.tier_min_obs KFs (0 = off)");
    c->declare("map.tier_min_obs", "3", "map.two_tier: minimum KF observations to promote candidate to permanent MapPoint");
    c->declare("map.tier_max_age", "3", "map.two_tier: maximum KF age before dropping unpromoted candidate");
    c->declare("cull.min_obs", "3", "map point culling: observations needed 2 keyframes after creation");
    c->declare("cull.found_ratio", "0.25", "map point culling: found / visible minimum");
    c->declare("cull.max_miss", "0", "M5: map point aging: cull after N consecutive visible-but-unmatched frames (0 = off)");
    c->declare("kfcull.redundant", "0.9", "keyframe culling: share of points seen by >= 3 others");
    c->declare("kfcull.cell_m", "0", "area-based KF budget: floor grid cell size in meters (0 = off)");
    c->declare("kfcull.cell_yaw_deg", "60", "area-based KF budget: yaw bin size in degrees");
    c->declare("kfcull.cell_max", "2", "area-based KF budget: max KFs per (x, y, yaw) cell");
    c->declare("diag.map_dump", "0", "write map_dump.csv at every reset and at the end: keyframe poses, keypoints with descriptors and point ids, points with all descriptors (M4 revisit recall gate, tools/revisit_recall.py)");
    c->declare("diag.points", "0", "write points.csv (new points, final observations) for GT depth checks");
    c->declare("map.save", "", "M5: save lightweight map binary on finish (empty = off)");
    c->declare("map.load", "", "M5: load lightweight map binary at start for re-session relocalization (empty = off)");
    c->declare("wheel.enable", "0", "M5: ground-robot wheel odometry weak coupling (1 = on)");
    c->declare("wheel.sigma_v", "0.05", "wheel.enable: forward wheel speed sigma (m/s)");
    c->declare("wheel.sigma_nh", "0.05", "wheel.enable: non-holonomic vy, vz sigma (m/s)");
    c->declare("wheel.huber", "2.0", "wheel.enable: Huber loss scale on WheelVelCost (0 = off)");
    c->declare("wheel.slip_w", "0.3", "wheel.enable: max |wz_wheel - wz_imu| (rad/s) before rejecting as slip/lift (0 = off)");
    c->declare("wheel.slip_v", "0.5", "wheel.enable: max |v_est_x - v_wheel_x| (m/s) before rejecting as slip (0 = off)");
    c->declare("wheel.init", "1", "wheel.enable: use wheel-integrated distance for immediate metric scale in vi_init (1 = on)");
    c->declare("wheel.calib_scale", "0", "wheel.enable: low-frequency online wheel radius scale EMA (1 = on)");
    c->declare("wheel.rel", "0", "wheel.enable + vi.ba: wheel-gyro dead-reckoned relative position between IMU-linked keyframes as a local BA factor (1 = on; ba.kernel f32/f64 only)");
    c->declare("wheel.rel_sigma0", "0.02", "wheel.rel: position sigma constant part (m)");
    c->declare("wheel.rel_sigma_k", "0.03", "wheel.rel: position sigma per travelled distance (fraction of the path length)");
    c->declare("track.wheel_pred", "0", "wheel.enable, after vi.init: motion model = wheel-gyro dead reckoning from the last frame (1 = on; falls back to the constant-velocity model)");
    c->declare("reloc.prev", "0", "M4: freeze the last good map on reset and relocalize into it with MIH + PnP (0 = off, 1 = during NotInit, 2 = also on keyframe frames before vi.init)");
    c->declare("reloc.lost", "0", "M4: MIH + PnP relocalization against the current map during State::Lost before reset (1 = on)");
    c->declare("reloc.prev_min_kfs", "10", "reloc.prev: minimum keyframes to freeze a map on reset");
    c->declare("reloc.prev_min_inl", "20", "reloc.prev: minimum positive-depth PnP / pose-only inliers per hit");
    c->declare("reloc.prev_consist", "2", "reloc.prev: consecutive consistent hits required to accept");
    c->declare("reloc.prev_pos", "0.15", "reloc.prev: base position consistency tolerance between hits (m)");
    c->declare("reloc.prev_deg", "2.0", "reloc.prev: rotation consistency tolerance vs gyro between hits (deg)");
    c->declare("reloc.prev_max_dt", "0.35", "reloc.prev: maximum time gap between consecutive hits (s)");
    c->declare("reloc.mih_stop", "128", "reloc.prev: MIH stop-bucket cap (0 = unlimited)");
    c->declare("reloc.mih_votes", "10", "reloc.prev: minimum MIH votes for a candidate keyframe");
    c->declare("loop.enable", "0", "M4: incremental MIH loop closure + 2-pt 4-DoF PnP + competitive hypothesis + 4-DoF Pose Graph (needs vi.init; 1 = on)");
    c->declare("loop.min_kf_gap", "20", "loop: minimum pose-graph keyframe gap between loop candidates");
    c->declare("loop.min_time_gap", "10.0", "loop: minimum time gap between loop candidates (s)");
    c->declare("loop.mih_stop", "64", "loop: incremental MIH stop-bucket cap (0 = unlimited)");
    c->declare("loop.mih_votes", "15", "loop: minimum MIH votes for a candidate keyframe");
    c->declare("loop.mih_vote_ham", "50", "loop: max Hamming distance for a query descriptor to vote in MIH");
    c->declare("loop.mih_rep_desc", "0", "loop: representative descriptor mode (0 = all K<=4, 1 = 1 desc in MIH index, 2 = 1 desc in MIH and neighborhood match)");
    c->declare("loop.mih_query_kps", "0", "loop: cap MIH query keypoints by corner response (0 = all)");
    c->declare("loop.mih_bits", "16", "loop/reloc: MIH chunk bit width (12 = 672KB, 14 = 2.25MB, 16 = 8MB default)");
    c->declare("loop.every", "1", "loop: run MIH loop search every N-th eligible keyframe (always runs while confirming a candidate)");
    c->declare("loop.top_k", "1", "loop: max MIH candidate keyframes verified per keyframe");
    c->declare("loop.min_inl", "30", "loop: minimum 4-DoF PnP inliers");
    c->declare("loop.max_dp", "1.5", "loop: max relative translation norm ||dp|| to anchor keyframe (m; 0 = unlimited)");
    c->declare("loop.pnp_px", "4.0", "loop: 4-DoF PnP inlier threshold (px)");
    c->declare("loop.rival_ratio", "2.0", "loop: reject if rival_inliers * rival_ratio > best_inliers (0 = off)");
    c->declare("loop.max_tilt_deg", "2.0", "loop: maximum gravity tilt error after 6-DoF refinement (deg)");
    c->declare("loop.min_spread_px", "30.0", "loop: minimum 2D inlier spatial spread sqrt(var_u+var_v) (px; 0 = off)");
    c->declare("loop.consist", "2", "loop: consecutive consistent detections required to accept");
    c->declare("loop.consist_s", "5.0", "loop: max time span between consecutive consistent detections (s)");
    c->declare("loop.consist_pos", "0.15", "loop: position agreement tolerance between consecutive detections (m)");
    c->declare("loop.consist_yaw_deg", "2.0", "loop: yaw agreement tolerance between consecutive detections (deg)");
    c->declare("loop.yaw_gate_deg", "2.0", "loop: max yaw innovation against current pose graph (deg; 0 = off)");
    c->declare("loop.pg_loop_sp", "0.05", "loop: 4-DoF pose graph loop edge position sigma (m)");
    c->declare("loop.pg_loop_sth_deg", "3.0", "loop: 4-DoF pose graph loop edge yaw sigma (deg)");
    c->declare("loop.pg_seq_sth_deg", "0.1", "loop: 4-DoF pose graph sequential edge yaw sigma (deg/m)");
    c->declare("loop.pg_huber", "3.0", "loop: 4-DoF pose graph Huber threshold on loop edges (sigma)");
    c->declare("loop.fuse", "0", "loop: fuse matched map points across accepted loop junction (1 = on)");
    // M6: tracking failure recovery (state/cov output, health gate, 4-DoF PnP reloc, submap split/merge)
    c->declare("out.state", "0", "M6: write per-frame state.csv with status flag, submap_id, coast_s, pose, 6-DoF std");
    c->declare("track.coast_output", "0", "M6: output IMU-propagated pose during State::Lost within track.vi_coast_s");
    c->declare("health.max_vel", "0", "M6 health gate: max VI body speed (m/s, 0 = off)");
    c->declare("health.max_ba", "0", "M6 health gate: max accel bias norm (m/s^2, 0 = off)");
    c->declare("health.max_bg", "0", "M6 health gate: max gyro bias norm (rad/s, 0 = off)");
    c->declare("health.max_dp", "0", "M6 health gate: max single-frame position jump when dt < 0.5 s (m, 0 = off)");
    c->declare("health.scale_hard", "0", "M6 health gate: hard |log(scale/prev)| jump regardless of gravity (0 = off)");
    c->declare("health.max_ba_reject", "0", "M6 health gate: consecutive local BA rejections before reset (0 = off)");
    c->declare("reloc.pnp4", "0", "M6: use 2-pt 4-DoF PnP + rival test with raw IMU up_c for relocalization (1 = on)");
    c->declare("reloc.pnp4_tilt_deg", "6.0", "M6: max tilt error (deg) for raw-IMU 4-DoF PnP relocalization");
    c->declare("submap.max_count", "0", "M6 Atlas: max inactive submaps kept on reset (0 = off, legacy single prev_map)");
    c->declare("submap.max_kfs", "400", "M6 Atlas: max total KFs across inactive submaps (evicts oldest when exceeded)");
    c->declare("submap.merge", "1", "M6 Atlas: detect cross-submap revisits on VI KFs and merge into active map");
}

SystemParams SystemParams::from(const Config &c)
{
    SystemParams p;
    p.orb.n_features = c.integer("orb.n_features");
    p.orb.scale = c.num("orb.scale");
    p.orb.levels = c.integer("orb.levels");
    p.orb.fast_th = c.integer("orb.fast_th");
    p.orb.fast_min = c.integer("orb.fast_min");
    p.map.max_desc = c.integer("map.max_desc");
    p.map.desc_angle_deg = c.num("map.desc_angle_deg");
    p.map.desc_hamming = c.integer("map.desc_hamming");
    p.map.replace_clean = c.integer("map.replace_clean") != 0;
    p.match.ratio_local = c.num("match.ratio_local");
    p.match.ratio_tri = c.num("match.ratio_tri");
    p.match.th_low = c.integer("match.th_low");
    p.match.level_win = std::max(1, c.integer("match.level_win"));
    p.ba.point = c.str("ba.point");
    p.ba.max_free = c.integer("ba.max_free");
    p.ba.max_fixed = c.integer("ba.max_fixed");
    p.ba.max_pts = c.integer("ba.max_pts");
    p.ba.outlier_px = c.num("ba.outlier_px");
    p.ba.guard_move = c.num("ba.guard_move");
    p.ba.guard_rot_deg = c.num("ba.guard_rot_deg");
    p.ba.kernel = c.str("ba.kernel");
    p.ba.model_stop = c.num("ba.model_stop");
    p.ba.max_ops = (long long)c.integer("ba.max_ops");
    p.ba.cull_sigma = c.num("ba.cull_sigma");
    p.ba.max_pts_grid = c.integer("ba.max_pts_grid");
    p.ba.dogleg = c.integer("ba.dogleg") != 0;
    p.pose_kernel = c.str("track.pose_kernel");
    p.track_pose_passes = std::max(1, c.integer("track.pose_passes"));
    for (const std::string *k : {&p.ba.kernel, &p.pose_kernel})
        if (*k != "ceres" && *k != "f64" && *k != "f32" && *k != "f32c") throw std::runtime_error("ba.kernel / track.pose_kernel: ceres | f64 | f32 | f32c");
    p.klt_kernel = c.str("klt.kernel");
    p.klt_photo = c.str("klt.photo");
    p.klt_own_win = c.integer("klt.own_win");
    if (p.klt_kernel != "opencv" && p.klt_kernel != "own") throw std::runtime_error("klt.kernel: opencv | own");
    if (p.klt_photo != "none" && p.klt_photo != "mean_norm" && p.klt_photo != "affine") throw std::runtime_error("klt.photo: none | mean_norm | affine");
    p.gftt_p.kernel = c.str("front.feat_kernel");
    if (p.gftt_p.kernel != "opencv" && p.gftt_p.kernel != "own") throw std::runtime_error("front.feat_kernel: opencv | own");
    p.gftt_p.count_ops = (p.ba.kernel == "f32c" || p.pose_kernel == "f32c");
    p.front_grav_brief = c.integer("front.grav_brief") != 0;
    p.track_dyn_mask = c.integer("track.dyn_mask") != 0;
    p.track_cov_radius = c.integer("track.cov_radius") != 0;
    p.track_svo_align = c.integer("track.svo_align");
    p.cam_kernel = c.str("cam.kernel");
    p.cam_kb4_lut = c.integer("cam.kb4_lut") != 0;
    p.pnp_kernel = c.str("reloc.pnp_kernel");
    p.sys_async = c.integer("sys.async") != 0;
    p.sys_async_sim_ms = c.num("sys.async_sim_ms");
    p.sys_async_defer = c.integer("sys.async_defer");
    if (p.cam_kernel != "opencv" && p.cam_kernel != "own") throw std::runtime_error("cam.kernel: opencv | own");
    if (p.pnp_kernel != "opencv" && p.pnp_kernel != "own") throw std::runtime_error("reloc.pnp_kernel: opencv | own");
    p.init_min_matches = c.integer("init.min_matches");
    p.init_min_tri = c.integer("init.min_tri");
    p.init_min_parallax_deg = c.num("init.min_parallax_deg");
    p.init_gyro_gate_deg = c.num("init.gyro_gate_deg");
    p.th_motion = c.num("track.th_motion");
    p.min_inliers = c.integer("track.min_inliers");
    p.lost_frames = c.integer("track.lost_frames");
    p.reloc_kfs = c.integer("track.reloc_kfs");
    p.reloc_min_inliers = c.integer("track.reloc_min_inliers");
    p.vel_dt = c.integer("track.vel_dt") != 0;
    p.jump_ratio = c.num("track.jump_ratio");
    p.jump_floor = c.num("track.jump_floor");
    p.jump_max = c.integer("track.jump_max");
    p.gyro_pred = c.integer("track.gyro_pred") != 0;
    p.gyro_gate_deg = c.num("track.gyro_gate_deg");
    p.kf_min_frames = c.integer("kf.min_frames");
    p.kf_weak_ratio = c.num("kf.weak_ratio");
    p.kf_young_kfs = c.integer("kf.young_kfs");
    p.kf_min_baseline = c.num("kf.min_baseline");
    p.kf_max_frames = c.integer("kf.max_frames");
    p.kf_ref_ratio = c.num("kf.ref_ratio");
    p.tri_neighbors = c.integer("tri.neighbors");
    p.tri_min_parallax_deg = c.num("tri.min_parallax_deg");
    p.tri_min_baseline = c.num("tri.min_baseline");
    p.tri_starve_points = c.integer("tri.starve_points");
    p.tri_min_baseline_starved = c.num("tri.min_baseline_starved");
    p.tri_floor_z = c.num("tri.floor_z");
    p.tri_rot_comp_px = c.num("tri.rot_comp_px");
    p.tri_bearing_only = c.integer("tri.bearing_only") != 0;
    p.map_two_tier = c.integer("map.two_tier") != 0;
    p.map_tier_min_obs = std::max(2, c.integer("map.tier_min_obs"));
    p.map_tier_max_age = std::max(1, c.integer("map.tier_max_age"));
    p.cull_min_obs = c.integer("cull.min_obs");
    p.cull_found_ratio = c.num("cull.found_ratio");
    p.cull_max_miss = c.integer("cull.max_miss");
    p.kf_redundant = c.num("kfcull.redundant");
    p.kf_cell_m = c.num("kfcull.cell_m");
    p.kf_cell_yaw_deg = std::max(1.0, c.num("kfcull.cell_yaw_deg"));
    p.kf_cell_max = std::max(1, c.integer("kfcull.cell_max"));
    p.diag_points = c.integer("diag.points") != 0;
    p.diag_map_dump = c.integer("diag.map_dump") != 0;
    p.reloc_prev = c.integer("reloc.prev");
    p.reloc_lost = c.integer("reloc.lost") != 0;
    p.reloc_prev_min_kfs = c.integer("reloc.prev_min_kfs");
    p.reloc_prev_min_inl = c.integer("reloc.prev_min_inl");
    p.reloc_prev_consist = c.integer("reloc.prev_consist");
    p.reloc_prev_pos = c.num("reloc.prev_pos");
    p.reloc_prev_deg = c.num("reloc.prev_deg");
    p.reloc_prev_max_dt = c.num("reloc.prev_max_dt");
    p.reloc_mih_stop = c.integer("reloc.mih_stop");
    p.reloc_mih_votes = c.integer("reloc.mih_votes");
    p.loop_enable = c.integer("loop.enable") != 0;
    p.loop_min_kf_gap = c.integer("loop.min_kf_gap");
    p.loop_min_time_gap = c.num("loop.min_time_gap");
    p.loop_mih_stop = c.integer("loop.mih_stop");
    p.loop_mih_votes = c.integer("loop.mih_votes");
    p.loop_mih_vote_ham = c.integer("loop.mih_vote_ham");
    p.loop_mih_rep_desc = c.integer("loop.mih_rep_desc");
    p.loop_mih_query_kps = c.integer("loop.mih_query_kps");
    p.loop_mih_bits = c.integer("loop.mih_bits");
    if (p.loop_mih_bits != 12 && p.loop_mih_bits != 14 && p.loop_mih_bits != 16)
        throw std::runtime_error("loop.mih_bits: 12 | 14 | 16");
    p.loop_every = std::max(1, c.integer("loop.every"));
    p.loop_top_k = c.integer("loop.top_k");
    p.loop_min_inl = c.integer("loop.min_inl");
    p.loop_max_dp = c.num("loop.max_dp");
    p.loop_pnp_px = c.num("loop.pnp_px");
    p.loop_rival_ratio = c.num("loop.rival_ratio");
    p.loop_max_tilt_deg = c.num("loop.max_tilt_deg");
    p.loop_min_spread_px = c.num("loop.min_spread_px");
    p.loop_consist = c.integer("loop.consist");
    p.loop_consist_s = c.num("loop.consist_s");
    p.loop_consist_pos = c.num("loop.consist_pos");
    p.loop_consist_yaw_deg = c.num("loop.consist_yaw_deg");
    p.loop_yaw_gate_deg = c.num("loop.yaw_gate_deg");
    p.loop_pg_loop_sp = c.num("loop.pg_loop_sp");
    p.loop_pg_loop_sth_deg = c.num("loop.pg_loop_sth_deg");
    p.loop_pg_seq_sth_deg = c.num("loop.pg_seq_sth_deg");
    p.loop_pg_huber = c.num("loop.pg_huber");
    p.loop_fuse = c.integer("loop.fuse") != 0;
    p.map_save = c.str("map.save");
    p.map_load = c.str("map.load");
    p.wheel_enable = c.integer("wheel.enable") != 0;
    p.wheel_sigma_v = c.num("wheel.sigma_v");
    p.wheel_sigma_nh = c.num("wheel.sigma_nh");
    p.wheel_huber = c.num("wheel.huber");
    p.wheel_slip_w = c.num("wheel.slip_w");
    p.wheel_slip_v = c.num("wheel.slip_v");
    p.wheel_init = c.integer("wheel.init") != 0;
    p.wheel_calib_scale = c.integer("wheel.calib_scale") != 0;
    p.wheel_rel = c.integer("wheel.rel") != 0;
    p.wheel_rel_sigma0 = c.num("wheel.rel_sigma0");
    p.wheel_rel_sigma_k = c.num("wheel.rel_sigma_k");
    p.track_wheel_pred = c.integer("track.wheel_pred") != 0;
    if ((p.wheel_rel || p.track_wheel_pred) && !p.wheel_enable) throw std::runtime_error("wheel.rel / track.wheel_pred need wheel.enable");
    if (p.wheel_rel && p.ba.kernel == "ceres") throw std::runtime_error("wheel.rel needs ba.kernel f32 | f64 | f32c");
    if (p.wheel_rel && !(p.wheel_rel_sigma0 > 0)) throw std::runtime_error("wheel.rel_sigma0 must be > 0");
    p.out_state = c.integer("out.state") != 0;
    p.track_coast_output = c.integer("track.coast_output") != 0;
    p.health_max_vel = c.num("health.max_vel");
    p.health_max_ba = c.num("health.max_ba");
    p.health_max_bg = c.num("health.max_bg");
    p.health_max_dp = c.num("health.max_dp");
    p.health_scale_hard = c.num("health.scale_hard");
    p.health_max_ba_reject = c.integer("health.max_ba_reject");
    p.reloc_pnp4 = c.integer("reloc.pnp4") != 0;
    p.reloc_pnp4_tilt_deg = c.num("reloc.pnp4_tilt_deg");
    p.submap_max_count = c.integer("submap.max_count");
    p.submap_max_kfs = c.integer("submap.max_kfs");
    p.submap_merge = c.integer("submap.merge") != 0;
    p.klt = c.integer("front.klt") != 0;
    p.klt_fb = c.num("klt.fb_px");
    p.klt_win = c.integer("klt.win");
    p.klt_levels = c.integer("klt.levels");
    p.klt_iters = c.integer("klt.iters");
    p.klt_fb_levels = c.integer("klt.fb_levels");
    p.klt_kf_ratio = c.num("klt.kf_ratio");
    p.klt_min = c.integer("klt.min");
    p.klt_predict = c.integer("klt.predict") != 0;
    p.klt_pred_distort = c.integer("klt.pred_distort") != 0;
    p.klt_carry = c.integer("klt.carry") != 0;
    p.klt_fallback = c.integer("klt.fallback") != 0;
    p.klt_seed_radius = c.num("klt.seed_radius");
    p.kf_sync_mps = c.integer("kf.sync_mps") != 0;
    p.img_eq = c.integer("img.eq");
    p.klt_gain = c.integer("klt.gain") != 0;
    p.klt_gain_max = c.num("klt.gain_max");
    p.init_multi = c.integer("init.multi");
    p.init_multi_min = c.integer("init.multi_min");
    p.init_reuse_s = c.num("init.reuse_s");
    p.init_multi_keep = c.integer("init.multi_keep") != 0;
    p.init_multi_parallax = c.integer("init.multi_parallax") != 0;
    p.init_sfm = c.integer("init.sfm") != 0;
    p.init_sfm_min_frames = std::max(3, std::min(10, c.integer("init.sfm_min_frames")));
    p.init_sfm_min_px = c.num("init.sfm_min_px");
    p.init_sfm_max_kfs = std::max(2, std::min(10, c.integer("init.sfm_max_kfs")));
    p.gyro_bias_ema = c.num("track.gyro_bias_ema");
    p.track_vi_bg = c.integer("track.vi_bg") != 0;
    p.track_vi_pred_mode = c.integer("track.vi_pred");
    p.track_vi_pred = p.track_vi_pred_mode != 0;
    p.track_vi_prior_r = c.num("track.vi_prior_r");
    p.track_vi_prior_p = c.num("track.vi_prior_p");
    p.track_vi_prior_weak = c.integer("track.vi_prior_weak");
    p.track_vi_coast_s = c.num("track.vi_coast_s");
    p.track_vi_motion_map = c.integer("track.vi_motion_map") != 0;
    p.vi_init = c.integer("vi.init") != 0;
    p.vi_init_s = c.num("vi.init_s");
    p.vi_min_kfs = c.integer("vi.min_kfs");
    p.vi_max_g_ratio_err = c.num("vi.max_g_ratio_err");
    p.vi_check_s = c.num("vi.check_s");
    p.vi_check_window = c.num("vi.check_window");
    p.vi_check_ba = c.integer("vi.check_ba") != 0;
    p.vi_ba = c.integer("vi.ba") != 0;
    p.vi_ba_max_dt = c.num("vi.ba_max_dt");
    p.vi_imu_keep_s = c.num("vi.imu_keep_s");
    if (p.vi_ba && !p.vi_init) throw std::runtime_error("vi.ba needs vi.init");
    p.vi_gate = c.integer("vi.gate") != 0;
    p.vi_ba_acc_k = c.num("vi.ba_acc_k");
    p.vi_ba_gyr_k = c.num("vi.ba_gyr_k");
    p.vi_ba_fixed_max = c.integer("vi.ba_fixed_max");
    p.vi_init_ba_prior = c.num("vi.init_ba_prior");
    p.vi_zupt = c.integer("vi.zupt") != 0;
    p.vi_zupt_px = c.num("vi.zupt_px");
    p.vi_zupt_s = c.num("vi.zupt_s");
    p.vi_zupt_q = c.num("vi.zupt_q");
    p.vi_zupt_sigma = c.num("vi.zupt_sigma");
    p.vi_zupt_acc_std = c.num("vi.zupt_acc_std");
    p.vi_zupt_gyr_max = c.num("vi.zupt_gyr_max");
    p.vi_zupt_huber = c.num("vi.zupt_huber");
    if (p.vi_zupt && !p.vi_ba) throw std::runtime_error("vi.zupt needs vi.ba");
    if ((p.track_vi_pred || p.track_vi_bg || p.track_vi_coast_s > 0 || p.track_vi_motion_map) && !p.vi_init)
        throw std::runtime_error("track.vi_* options need vi.init");
    if (p.loop_enable && !p.vi_init) throw std::runtime_error("loop.enable needs vi.init");
    p.vi_static = c.integer("vi.static") != 0;
    p.vi_static_px = c.num("vi.static_px");
    p.vi_static_min_s = c.num("vi.static_min_s");
    p.vi_realign = c.integer("vi.realign") != 0;
    p.vi_realign_min = c.num("vi.realign_min");
    p.vi_realign_agree = c.num("vi.realign_agree");
    p.vi_realign_grav = c.num("vi.realign_grav");
    p.vi_realign_keep_g = c.integer("vi.realign_keep_g");
    if (p.vi_realign && p.vi_check_s <= 0) throw std::runtime_error("vi.realign needs vi.check_s > 0");
    p.vi_gate_jump = c.num("vi.gate_jump");
    p.vi_gate_grav = c.num("vi.gate_grav");
    p.vi_init_guard = c.integer("vi.init_guard") != 0;
    p.vi_init_max_cond = c.num("vi.init_max_cond");
    p.vi_init_excite = c.integer("vi.init_excite") != 0;
    p.vi_init_min_acc = c.num("vi.init_min_acc");
    p.vi_init_min_par_deg = c.num("vi.init_min_par_deg");
    p.vi_init_agree = c.num("vi.init_agree");
    p.vi_scale_prov = c.integer("vi.scale_prov") != 0;
    p.vi_scale_prov_sig = c.num("vi.scale_prov_sig");
    p.vi_scale_prov_agree = c.num("vi.scale_prov_agree");
    p.vi_scale_prov_min_s = c.num("vi.scale_prov_min_s");
    p.vi_scale_prov_max_s = c.num("vi.scale_prov_max_s");
    p.vi_scale_prov_kfs = c.integer("vi.scale_prov_kfs");
    if (p.vi_scale_prov && (p.vi_check_s <= 0 || p.vi_scale_prov_kfs < 3)) throw std::runtime_error("vi.scale_prov needs vi.check_s > 0 and vi.scale_prov_kfs >= 3");
    if (p.vi_gate && p.vi_check_s <= 0) throw std::runtime_error("vi.gate needs vi.check_s > 0");
    p.img_eq_ema = c.num("img.eq_ema");
    if (p.img_eq < 0 || p.img_eq > 2) throw std::runtime_error("img.eq: 0 | 1 | 2");
    p.fuse_max_targets = c.integer("fuse.max_targets");
    p.klt_fallback_min = c.integer("klt.fallback_min");
    p.klt_blur_dps = c.num("klt.blur_dps");
    p.klt_seed_local = c.integer("klt.seed_local") != 0;
    p.klt_motion_map = c.integer("klt.motion_map") != 0;
    p.klt_keep_fallback = c.integer("klt.keep_fallback") != 0;
    const std::string det = c.str("front.detector");
    if (det != "orb" && det != "gftt") throw std::runtime_error("front.detector: orb | gftt");
    p.gftt = det == "gftt";
    if (p.gftt) p.klt = true;
    p.gftt_p.n = c.integer("gftt.n");
    p.gftt_p.min_dist = c.num("gftt.min_dist");
    p.gftt_p.quality = c.num("gftt.quality");
    p.gftt_p.fast = c.integer("gftt.fast");
    p.gftt_keep = c.integer("gftt.keep_tracks") != 0;
    p.gftt_radius = c.num("gftt.radius");
    p.gftt_p.levels = c.integer("gftt.levels");
    p.gftt_p.level_step = c.integer("gftt.level_step");
    p.gftt_p.scale = p.orb.scale;
    // GFTT octaves index the shared ORB pyramid (pyr_.s, inv_s2): the top octave must exist
    if (p.gftt && p.gftt_p.levels > 1 && (p.gftt_p.levels - 1) * p.gftt_p.level_step >= p.orb.levels)
        throw std::runtime_error("gftt: (gftt.levels - 1) * gftt.level_step must be < orb.levels");
    return p;
}

std::vector<std::string> System::timing_columns()
{
    return {"orb_ms", "track_ms", "lm_ms", "tri_ms", "fuse_ms", "ba_ms", "kfcull_ms", "n_kp", "n_inliers", "n_local_kf", "n_local_mp", "n_new_mp", "ba_free", "ba_fixed",
            "ba_pts", "ba_obs", "ba_outliers", "ba_reject", "ba_scale", "new_depth_ratio", "new_near_frac", "n_kfs", "track_path", "lkf_age_med", "lkf_age_max", "ref_age", "tri_starved", "suspect", "gyro_err_deg", "gyro_bias_dps", "klt_gain", "klt", "klt_ms", "n_klt", "n_klt_inl", "n_seed", "n_seed_m", "lk_ms", "pyr_ms", "n_carry", "n_klt_all", "vi_ms", "ba_imu", "flow_med", "flow_p90", "still", "loop_ms", "pg_ms", "ba_iters", "ba_dim", "ba_arena_kb", "ba_idm_kb", "pose_iters", "pose_calls", "ops_pose", "ops_ba_lin", "ops_ba_schur", "ops_ba_solve", "ops_ba_backsub", "ops_ba_eval", "ops_ba_imu", "ops_klt_pyr", "ops_klt_track", "ops_feat_det", "ops_feat_desc"};
}

void System::kernel_report()
{
    if (p_.ba.kernel == "ceres" && p_.pose_kernel == "ceres" && p_.klt_kernel == "opencv" && p_.gftt_p.kernel == "opencv") return;
    KernelStats &ks = kernel_stats();
    out_->value("ba_iters", (double)ks.ba_iters);
    out_->value("ba_dim", ks.ba_dim);
    out_->value("ba_arena_kb", ks.ba_arena / 1024.0);
    out_->value("ba_idm_kb", ks.ba_idm / 1024.0);
    out_->value("pose_iters", (double)ks.pose_iters);
    out_->value("pose_calls", (double)ks.pose_calls);
    ks = KernelStats();
    if (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c") {
        using namespace kern;
        const char *cols[PH_COUNT] = {nullptr, "ops_pose", "ops_ba_lin", "ops_ba_schur", "ops_ba_solve", "ops_ba_backsub", "ops_ba_eval", "ops_ba_imu", "ops_klt_pyr", "ops_klt_track", "ops_feat_det", "ops_feat_desc"};
        for (int ph = 1; ph < PH_COUNT; ph++) out_->value(cols[ph], (double)g_ops[ph].total());
        opcount_reset();
    }
}

namespace {
double ms_since(std::chrono::steady_clock::time_point t0)
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}
}  // namespace

System::System(const Camera &cam, const SystemParams &p, Output *out) : p_(p), matcher_(cam_, pyr_, p.match), out_(out)
{
    cam_.init(cam, p_.cam_kernel, p_.cam_kb4_lut);
    pyr_.init(p.orb.scale, p.orb.levels);
    set_pose_kernel(p_.pose_kernel);
    if (p_.sys_async && p_.sys_async_sim_ms <= 0) bg_thread_ = std::thread(&System::bg_worker_loop, this);
    map_.params = p.map;
    prev_map_.params = p.map;
    if (!p_.map_load.empty()) {
        MapMeta meta;
        std::string merr;
        if (p_.submap_max_count > 0) {
            std::unique_ptr<Submap> sm(new Submap());
            sm->map.params = p.map;
            if (sm->map.load(p_.map_load, cam_, (int)pyr_.s.size(), &meta, &merr)) {
                sm->id = active_submap_id_;
                active_submap_id_ = next_submap_id_++;
                sm->map_no = 0;
                sm->vi_done = meta.vi_done;
                sm->has_bias = meta.has_bias;
                sm->ba = meta.ba;
                sm->bg = meta.bg;
                if (meta.has_bias) gyro_bias_ = meta.bg;
                sm->mih.set_chunk_bits(p_.loop_mih_bits);
                sm->mih.set_max_desc_per_pt(p_.loop_mih_rep_desc > 0 ? 1 : 0);
                sm->mih.build(sm->map);
                if (out_)
                    out_->event("map loaded into submap %d from %s (%zu kfs, %zu pts, vi=%d)\n", sm->id, p_.map_load.c_str(),
                                sm->map.n_keyframes(), sm->map.points().size(), (int)meta.vi_done);
                submaps_.push_back(std::move(sm));
            } else if (out_) {
                out_->event("map load failed (%s): %s\n", p_.map_load.c_str(), merr.c_str());
            }
        } else if (prev_map_.load(p_.map_load, cam_, (int)pyr_.s.size(), &meta, &merr)) {
            prev_vi_done_ = meta.vi_done;
            prev_has_bias_ = meta.has_bias;
            prev_ba_ = meta.ba;
            prev_bg_ = meta.bg;
            if (meta.has_bias) gyro_bias_ = meta.bg;
            prev_map_no_ = 0;
            prev_mih_.set_chunk_bits(p_.loop_mih_bits);
            prev_mih_.build(prev_map_);
            if (p_.reloc_prev == 0) p_.reloc_prev = 1;
            if (out_)
                out_->event("map loaded from %s (%zu kfs, %zu pts, vi=%d)\n", p_.map_load.c_str(), prev_map_.n_keyframes(),
                            prev_map_.points().size(), (int)meta.vi_done);
        } else if (out_) {
            out_->event("map load failed (%s): %s\n", p_.map_load.c_str(), merr.c_str());
        }
    }
}

void System::set_wheel_extrinsics(const double T_base_imu[16])
{
    Mat3 R;
    Vec3 t;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) R(r, c) = T_base_imu[4 * r + c];
        t[r] = T_base_imu[4 * r + 3];
    }
    T_bi_ = SE3(R, t);
    has_wheel_ = true;
}

bool System::wheel_at(double t, double *vx, double *wz) const
{
    if (odom_buf_.empty()) return false;
    if (t < odom_buf_.front().t - 0.15 || t > odom_buf_.back().t + 0.15) return false;
    auto it = std::lower_bound(odom_buf_.begin(), odom_buf_.end(), t, [](const OdomSample &a, double x) { return a.t < x; });
    if (it == odom_buf_.begin()) {
        *vx = it->vx, *wz = it->wz;
        return std::abs(it->t - t) <= 0.15;
    }
    if (it == odom_buf_.end()) {
        *vx = odom_buf_.back().vx, *wz = odom_buf_.back().wz;
        return std::abs(odom_buf_.back().t - t) <= 0.15;
    }
    const OdomSample &b = *it, &a = *(it - 1);
    if (b.t - a.t > 0.3) return false;
    const double s = b.t > a.t ? (t - a.t) / (b.t - a.t) : 0.0;
    *vx = a.vx + s * (b.vx - a.vx);
    *wz = a.wz + s * (b.wz - a.wz);
    return true;
}

bool System::track(double t, const cv::Mat &img, const std::vector<ImuSample> &imu, const std::vector<OdomSample> &odom, SE3 *T_wb)
{
    if (p_.wheel_enable && has_wheel_) {
        std::lock_guard<std::mutex> ilk(imu_mtx_);  // sys.async: vi_step reads odom_buf_
        for (const auto &o : odom)
            if (odom_buf_.empty() || o.t > odom_buf_.back().t) odom_buf_.push_back(o);
        const double keep_from = t - std::max(20.0, p_.vi_imu_keep_s + 2.0);
        while (odom_buf_.size() > 2 && odom_buf_[1].t < keep_from) odom_buf_.pop_front();
    }
    return track(t, img, imu, T_wb);
}

bool System::track(double t, const cv::Mat &img, const std::vector<ImuSample> &imu, SE3 *T_wb)
{
    for (const auto &s : imu)
        if (imu_buf_.empty() || s.t > imu_buf_.back().t) imu_buf_.push_back(s);
    // keep what the motion model may still need (last tracked frame), at most a few seconds
    // (before initialization: from the init reference frame, for the two-view gyro check)
    const double keep_from = std::max(have_last_ ? last_.t - 0.05 : have_init_ref_ ? init_ref_.t - 0.05 : t - 0.05, t - 5.0);
    while (imu_buf_.size() > 2 && imu_buf_[1].t < keep_from) imu_buf_.pop_front();
    if (p_.vi_init) {
        std::lock_guard<std::mutex> ilk(imu_mtx_);
        for (const auto &s : imu)
            if (vi_imu_.empty() || s.t > vi_imu_.back().t) vi_imu_.push_back(s);
        if (!bg_pending_) {
            // from the oldest keyframe the next alignment may use (before a map: the init reference)
            const auto kfs = map_.keyframes();
            double from = have_init_ref_ ? std::min(init_ref_.t, t - 1.0) : t - 1.0;
            if (!kfs.empty()) from = vi_done_ ? std::max(kfs.front()->t, t - std::max(p_.vi_check_window, p_.vi_imu_keep_s) - 1.0) : kfs.front()->t;
            if (!kfs.empty() && vi_done_ && vi_prov_) from = std::min(from, std::max(kfs.front()->t, vi_prov_t0_));
            while (vi_imu_.size() > 2 && vi_imu_[1].t < from - 0.1) vi_imu_.pop_front();
        }
    }
    return track(t, img, T_wb);
}

bool System::gyro_delta(double t0, double t1, Mat3 *dR) const
{
    if (imu_buf_.size() < 2 || imu_buf_.front().t > t0 || imu_buf_.back().t < t1 || t1 <= t0) return false;
    auto w_at = [&](double t) -> Vec3 {  // explicit type: "Vec3(...) - b" would dangle
        size_t j = 1;
        while (j + 1 < imu_buf_.size() && imu_buf_[j].t < t) j++;
        const ImuSample &a = imu_buf_[j - 1], &b = imu_buf_[j];
        const double s = b.t > a.t ? std::min(1.0, std::max(0.0, (t - a.t) / (b.t - a.t))) : 0.0;
        return Vec3((1 - s) * a.gyr[0] + s * b.gyr[0], (1 - s) * a.gyr[1] + s * b.gyr[1], (1 - s) * a.gyr[2] + s * b.gyr[2]) - gyro_bias_;
    };
    // midpoint integration over the sample boundaries inside [t0, t1]
    std::vector<double> ts{t0};
    for (const auto &s : imu_buf_)
        if (s.t > t0 && s.t < t1) ts.push_back(s.t);
    ts.push_back(t1);
    Mat3 R = Mat3::Identity();
    for (size_t k = 1; k < ts.size(); k++) {
        const double dt = ts[k] - ts[k - 1];
        if (dt <= 0) continue;
        const Vec3 th = w_at(0.5 * (ts[k] + ts[k - 1])) * dt;
        const double a = th.norm();
        if (a > 1e-12) R = R * Eigen::AngleAxisd(a, th / a).toRotationMatrix();
    }
    *dR = R;
    return true;
}

Mat3 System::gyro_cam_delta(const Mat3 &dRb) const
{
    // R_wb(t1) = R_wb(t0) dRb, R_wc = R_wb R_bc  =>  R_{c1 c0} = R_cb dRb^T R_bc
    const Mat3 &R_bc = cam_.T_bc.R;
    return R_bc.transpose() * dRb.transpose() * R_bc;
}

// img.eq 2 follows vio_test core/src/frontend.cpp vio_histlut_apply / build_lut (e8ebcb9)
static void build_lut(const float *hist, uint8_t *lut)
{
    float total = 0.0f;
    for (int i = 0; i < 256; i++) total += hist[i];
    if (!(total > 0.0f)) {
        for (int i = 0; i < 256; i++) lut[i] = (uint8_t)i;
        return;
    }
    float cdf = 0.0f;
    for (int i = 0; i < 256; i++) {
        cdf += hist[i];
        const float v = 255.0f * cdf / total + 0.5f;
        lut[i] = (uint8_t)(v > 255.0f ? 255.0f : v);
    }
}

cv::Mat System::normalize_brightness(const cv::Mat &in)
{
    if (p_.img_eq == 0 || in.type() != CV_8UC1) return in;
    cv::Mat out(in.size(), CV_8UC1);
    if (p_.img_eq == 1) {
        cv::equalizeHist(in, out);
        return out;
    }
    float h[256] = {};
    if (eq_frames_ == 0) {  // bootstrap: this frame's own subsampled histogram
        for (int y = 0; y < in.rows; y += 4)
            for (int x = 0; x < in.cols; x += 4) h[in.ptr<uint8_t>(y)[x]] += 1.0f;
        std::copy(h, h + 256, eq_hist_);
        build_lut(eq_hist_, eq_lut_);
        std::fill(h, h + 256, 0.0f);
    }
    // one pass: map with the previous frames' LUT, accumulate the 4x4-subsampled histogram
    for (int y = 0; y < in.rows; y++) {
        const uint8_t *src = in.ptr<uint8_t>(y);
        uint8_t *dst = out.ptr<uint8_t>(y);
        for (int x = 0; x < in.cols; x++) dst[x] = eq_lut_[src[x]];
        if ((y & 3) == 0)
            for (int x = 0; x < in.cols; x += 4) h[src[x]] += 1.0f;
    }
    const float ema = (float)p_.img_eq_ema;
    if (eq_frames_ > 0)
        for (int i = 0; i < 256; i++) eq_hist_[i] = ema * eq_hist_[i] + (1.0f - ema) * h[i];
    build_lut(eq_hist_, eq_lut_);
    eq_frames_++;
    return out;
}

bool System::track(double t, const cv::Mat &img_in, SE3 *T_wb)
{
    if (state_ != State::NotInit && have_last_ && t - last_.t > 10.0) {
        wait_bg();
        reset("session gap");
    }
    if (bg_pending_ && !bg_running(t)) bg_handover(t);
    const cv::Mat img = normalize_brightness(img_in);
    cur_ = Frame();
    cur_.id = frame_id_++;
    cur_.t = t;
    vi_frame_predict();
    int klt = 0;  // 0: no KLT pose, 1: KLT pose but a keyframe frame is due, 2: KLT frame
    bool force_keep = false;  // klt.keep_fallback: this extraction keeps the KLT tracks as keypoints
    auto extract = [&]() {
        const auto te = std::chrono::steady_clock::now();
        if (p_.gftt) {
            // KLT tracks stay keypoints (their map points too when the KLT pose holds)
            std::vector<cv::Point2f> tp;
            std::vector<MapPoint *> tm;
            if (klt > 0 && (p_.gftt_keep || force_keep))
                for (size_t i = 0; i < cur_.f->size(); i++) {
                    tp.push_back(cur_.f->kps[i].pt);
                    tm.push_back(klt == 1 && cur_.mps[i] && !cur_.outlier[i] ? cur_.mps[i] : nullptr);
                }
            std::vector<int> ti;
            GfttParams gp = p_.gftt_p;
            if (p_.front_grav_brief) gp.brief_angle = grav_brief_angle();
            cur_.f = extract_gftt(img, cam_, gp, tp, &ti);
            cur_.reset_matches();
            for (size_t i = 0; i < ti.size(); i++)
                if (ti[i] >= 0 && tm[i]) cur_.mps[ti[i]] = tm[i];
        } else {
            cur_.f = extract_orb(img, cam_, p_.orb);
            cur_.reset_matches();
        }
        out_->value("orb_ms", ms_since(te));
        out_->value("n_kp", (double)cur_.f->size());
    };
    // KLT bridge: a frame between keyframes is tracked from the last frame without ORB
    std::vector<cv::Mat> pyr;
    std::vector<MapPoint *> seeds;
    if (p_.klt) {
        const auto tp = std::chrono::steady_clock::now();
        if (p_.klt_kernel == "own") {
            const bool count_ops = (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c");
            kern::klt_build_pyr(img.data, img.cols, img.rows, (int)img.step, p_.klt_levels, &klt_cur_own_pyr_, count_ops);
        } else {
            cv::buildOpticalFlowPyramid(img, pyr, cv::Size(p_.klt_win, p_.klt_win), p_.klt_levels);
        }
        klt_cur_img_ = img;
        out_->value("pyr_ms", ms_since(tp));
        if (state_ == State::Ok && !klt_pts_.empty() && have_last_) klt = klt_track(pyr);
        klt_carry_pts_.clear(), klt_carry_kpu_.clear(), klt_carry_mps_.clear();
        if (klt == 1) {
            // seeds: map points to re-find by descriptor around the KLT pose (ORB, or gftt without
            // kept tracks); carry: KLT tracks kept if the ORB frame misses them (ORB only)
            for (size_t i = 0; i < cur_.mps.size(); i++) {
                if (!cur_.mps[i] || cur_.outlier[i]) continue;
                if (!p_.gftt || !p_.gftt_keep) seeds.push_back(cur_.mps[i]);
                if (!p_.gftt) {
                    klt_carry_pts_.push_back(cur_.f->kps[i].pt);
                    klt_carry_kpu_.push_back(cur_.f->kpu[i]);
                    klt_carry_mps_.push_back(cur_.mps[i]);
                }
            }
        }
        // fast rotation blurs the keyframe image: keep the KLT pose and try the next frame
        Mat3 dRb;
        if (klt == 1 && p_.klt_blur_dps > 0 && gyro_delta(last_.t, cur_.t, &dRb)) {
            const double a = Eigen::AngleAxisd(dRb).angle() * 180.0 / M_PI / std::max(1e-3, cur_.t - last_.t);
            if (a > p_.klt_blur_dps) klt = 2;
        }
        // sys.async_defer: a busy backend delays the keyframe while the KLT pose still holds
        if (klt == 1 && p_.sys_async_defer > 0 && bg_running(cur_.t) && bg_defer_n_ < p_.sys_async_defer && n_inliers_ >= p_.klt_min) {
            klt = 2;
            bg_defer_n_++;
            n_bg_defer_++;
        }
        out_->value("klt", klt);
    }
    if (klt != 2) {
        bg_defer_n_ = 0;
        bg_sync();  // the keyframe frame works on the backend's map
    }
    // the KLT result, restored if the keyframe frame fails (klt.fallback)
    Frame klt_frame;
    int klt_inl = 0;
    if (klt == 1 && (p_.klt_fallback || p_.klt_keep_fallback || p_.klt_seed_local)) klt_frame = cur_, klt_inl = n_inliers_;
    if (klt != 2) extract();

    auto t1 = std::chrono::steady_clock::now();
    bool ok = false;
    if (state_ == State::NotInit) {
        if (p_.submap_max_count > 0 && !submaps_.empty() && try_reloc_submap()) {
            out_->value("track_ms", ms_since(t1));
            finish_reloc_prev(pyr, img, T_wb);
            if (p_.out_state) {
                Mat6 cov;
                Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
                if (compute_pose_cov(cur_, cam_, pyr_, nullptr, &cov)) {
                    last_cov_wb_ = cov;
                    have_cov_ = true;
                    sp = cov.diagonal().head<3>().cwiseSqrt();
                    sr = cov.diagonal().tail<3>().cwiseSqrt();
                }
                write_state_row(TrackStatus::Reloc, 0.0, T_wb, &sp, &sr);
            }
            return true;
        }
        if (p_.reloc_prev > 0 && !prev_mih_.empty() && try_reloc_prev(false)) {
            out_->value("track_ms", ms_since(t1));
            finish_reloc_prev(pyr, img, T_wb);
            if (p_.out_state) {
                Mat6 cov;
                Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
                if (compute_pose_cov(cur_, cam_, pyr_, nullptr, &cov)) {
                    last_cov_wb_ = cov;
                    have_cov_ = true;
                    sp = cov.diagonal().head<3>().cwiseSqrt();
                    sr = cov.diagonal().tail<3>().cwiseSqrt();
                }
                write_state_row(TrackStatus::Reloc, 0.0, T_wb, &sp, &sr);
            }
            return true;
        }
        if (p_.init_sfm) initialize_sfm(pyr, img);
        else initialize();
        ok = state_ == State::Ok;
        out_->value("track_ms", ms_since(t1));
        if (ok) {
            *T_wb = cur_.T_cw.inv() * cam_.T_bc.inv();
            last_ = cur_, have_last_ = true;
            if (p_.klt) {
        if (p_.klt_kernel == "own") std::swap(klt_own_pyr_, klt_cur_own_pyr_);
        else klt_pyr_ = pyr;
        klt_img_ = img, klt_seed(true);
    }
        }
        if (p_.out_state) {
            if (ok) {
                Mat6 cov;
                Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
                if (compute_pose_cov(cur_, cam_, pyr_, nullptr, &cov)) {
                    last_cov_wb_ = cov;
                    have_cov_ = true;
                    sp = cov.diagonal().head<3>().cwiseSqrt();
                    sr = cov.diagonal().tail<3>().cwiseSqrt();
                }
                write_state_row(TrackStatus::Ok, 0.0, T_wb, &sp, &sr);
            } else {
                write_state_row(TrackStatus::NotInit, 0.0, nullptr, nullptr, nullptr);
            }
        }
        return ok;
    }
    if (p_.reloc_prev >= 2 && state_ == State::Ok && !vi_done_ && klt != 2 && !prev_mih_.empty() && try_reloc_prev(true)) {
        out_->value("track_ms", ms_since(t1));
        finish_reloc_prev(pyr, img, T_wb);
        return true;
    }
    bool tracked = false;
    bool coast_rec = false;
    if (state_ == State::Ok && klt == 2) {
        tracked = true;  // pose and n_inliers_ from klt_track
        out_->value("track_path", 5);
    } else if (state_ == State::Ok && klt == 1 && p_.gftt && p_.gftt_keep) {
        tracked = track_local_map();  // map points of the tracks already attached, KLT pose
        out_->value("track_path", tracked ? 4 : 2);
        if (!tracked) tracked = track_reference() && track_local_map();
    } else if (state_ == State::Ok && klt == 1) {
        tracked = track_seeded(seeds);
        out_->value("track_path", tracked ? 4 : 2);
        // fast motion right after a KLT stretch (typically the first keyframe frame after init):
        // fresh corners no longer sit where KLT tracked, so the KLT positions become the keypoints
        if (!tracked && p_.gftt && p_.klt_keep_fallback && klt_inl >= p_.klt_min) {
            cur_ = klt_frame;
            force_keep = true;
            extract();
            tracked = track_local_map();
            if (tracked) out_->value("track_path", 7);
        }
        if (!tracked && p_.klt_seed_local && klt_inl >= p_.min_inliers) {
            // fresh keypoints: the last keyframe's neighbourhood (a young map: all of it) is searched
            // around the KLT pose, then the local map as usual
            std::vector<MapPoint *> pts;
            if (last_kf_ && !last_kf_->bad) {
                std::vector<KeyFrame *> kfs = last_kf_->best_covis(10);
                kfs.push_back(last_kf_);
                for (KeyFrame *k : kfs)
                    if (!k->bad)
                        for (MapPoint *p : k->mps)
                            if (p && !p->bad) pts.push_back(p);
            }
            tracked = track_projection(klt_frame.T_cw, pts, {2.0, 4.0}) && track_local_map();
            if (tracked) out_->value("track_path", 8);
        }
        if (!tracked) tracked = track_reference() && track_local_map();
    } else if (state_ == State::Ok) {
        // the projection search needs ORB keypoints in the last frame (a KLT frame has none)
        tracked = have_vel_ && !last_.f->desc.empty() ? track_motion() : false;
        if (!tracked && (have_vel_ || (p_.track_vi_motion_map && pred_ok_)) && last_.f->desc.empty() && p_.klt_motion_map)
            tracked = track_motion_map();
        out_->value("track_path", tracked ? 1 : 2);
        if (!tracked) tracked = track_reference();
        if (tracked) tracked = track_local_map();
    } else {
        // with relocalization on, re-acquiring after a loss needs the stricter inlier count too
        const int need = p_.reloc_kfs > 0 ? p_.reloc_min_inliers : p_.min_inliers;
        if (p_.track_vi_coast_s > 0 && pred_ok_ && cur_.t - fr_t_ <= p_.track_vi_coast_s && last_kf_ && !last_kf_->bad) {
            std::vector<MapPoint *> pts;
            std::vector<KeyFrame *> kfs = last_kf_->best_covis(15);
            kfs.push_back(last_kf_);
            for (KeyFrame *k : kfs)
                if (!k->bad)
                    for (MapPoint *p : k->mps)
                        if (p && !p->bad) pts.push_back(p);
            if (!pts.empty()) {
                tracked = track_projection(pred_prior_.T_cw, pts, {4.0, 8.0}) && track_local_map() && n_inliers_ >= need;
                if (tracked) {
                    coast_rec = true;
                    n_coast_rec_++;
                    out_->value("track_path", 9);
                }
            }
        }
        if (!tracked) {
            tracked = track_reference() && track_local_map() && n_inliers_ >= need;
            if (!tracked && p_.reloc_kfs > 0) tracked = relocalize();
            if (!tracked && p_.reloc_lost && (int)map_.n_keyframes() >= p_.reloc_prev_min_kfs) tracked = try_reloc_lost();
        }
        if (tracked && !lost_mih_.empty()) {
            lost_mih_.clear();
            lost_reloc_streak_ = 0;
        }
    }
    bool svo_bridged = false;
    if (!tracked && state_ == State::Ok && p_.track_svo_align > 0) {
        if (try_svo_align(&svo_bridged)) {
            tracked = true;
            if (svo_bridged) klt = 2;
        }
    }
    if (!tracked && klt == 1 && p_.klt_fallback && klt_inl >= (p_.klt_fallback_min > 0 ? p_.klt_fallback_min : p_.klt_min)) {
        cur_ = klt_frame, n_inliers_ = klt_inl, klt = 2, tracked = true;
        out_->value("track_path", 6);
    }
    out_->value("track_ms", ms_since(t1));
    out_->value("n_inliers", n_inliers_);

    // a pose far beyond the motion model under weak tracking starts the V1_02 collapse (M1 report
    // 5.6): such a frame makes no keyframe and does not become the motion-model reference
    bool suspect = false;
    if (tracked && state_ == State::Ok && p_.jump_ratio > 0 && have_vel_ && have_last_ && ref_kf_ && !bg_pending_) {
        const Vec3 c_last = last_.T_cw.center();
        const double step = (cur_.T_cw.center() - c_last).norm();
        const double pred = (predict().center() - c_last).norm();
        suspect = step > p_.jump_ratio * pred && step > p_.jump_floor * ref_kf_->median_depth() && n_suspect_ < p_.jump_max;
    }
    // gyro consistency (independent of vision): the tracked rotation since the last frame
    Mat3 dRb;
    const bool have_dRb = tracked && state_ == State::Ok && have_last_ && gyro_delta(last_.t, cur_.t, &dRb);
    if (p_.gyro_bias_ema > 0 && !have_dRb) gb_valid_ = false;  // the gyro chain since the last keyframe frame broke
    if (have_dRb) {
        const Mat3 E = gyro_cam_delta(dRb).transpose() * (cur_.T_cw.R * last_.T_cw.R.transpose());
        const double err = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (E.trace() - 1.0)))) * 180.0 / M_PI;
        out_->value("gyro_err_deg", err);
        // online bias, accumulated between keyframe frames (their poses come from descriptor
        // matching, less tied to the gyro-predicted KLT start than KLT frames)
        if (p_.gyro_bias_ema > 0 && !suspect) gb_acc_ = gb_acc_ * dRb;
        out_->value("gyro_bias_dps", gyro_bias_.norm() * 180.0 / M_PI);
        if (p_.gyro_gate_deg > 0 && err > p_.gyro_gate_deg && n_suspect_ < p_.jump_max) suspect = true;
    }
    n_suspect_ = suspect ? n_suspect_ + 1 : 0;
    out_->value("suspect", suspect ? 1 : 0);
    if (tracked && !svo_bridged) vi_frame_update(false, nullptr);
    if (tracked && suspect) {
        lost_count_ = 0;
        for (size_t i = 0; i < cur_.mps.size(); i++)
            if (cur_.outlier[i]) cur_.mps[i] = nullptr;
        *T_wb = cur_.T_cw.inv() * cam_.T_bc.inv();
        out_->value("n_kfs", (double)(bg_pending_ ? bg_n_kfs0_ : map_.n_keyframes()));
        if (p_.out_state) {
            Vec3 sp = have_cov_ ? last_cov_wb_.diagonal().head<3>().cwiseSqrt() : Vec3(-1, -1, -1);
            Vec3 sr = have_cov_ ? last_cov_wb_.diagonal().tail<3>().cwiseSqrt() : Vec3(-1, -1, -1);
            write_state_row(TrackStatus::Ok, 0.0, T_wb, &sp, &sr);
        }
        return true;
    }
    const bool was_reloc = lost_reloc_hit_;
    if (tracked) {
        if (p_.health_max_dp > 0 && vi_done_fg() && (bg_pending_ ? fg_reset_.empty() : vi_reset_.empty()) && have_last_ && !coast_rec && !lost_reloc_hit_ && cur_.t - last_.t < 0.5) {
            const double dp = (cur_.T_cw.center() - last_.T_cw.center()).norm();
            if (dp > p_.health_max_dp) {
                char why[96];
                std::snprintf(why, sizeof why, "health pos jump %.2f m", dp);
                (bg_pending_ ? fg_reset_ : vi_reset_) = why;
            }
        }
        state_ = State::Ok;
        lost_count_ = 0;
        if (!svo_bridged) {
            svo_bridge_streak_ = 0;
            svo_anchor_valid_ = false;
        }
        if (!svo_bridged) {
            have_vel_ = have_last_ && !coast_rec && !lost_reloc_hit_;
            if (have_vel_) vel_ = cur_.T_cw * last_.T_cw.inv(), vel_dt_ = cur_.t - last_.t;
        }
        // KLT bridge: every tracked ORB frame is a keyframe frame (KLT asked for it or was lost)
        bool did_async_kf = false;
        if (p_.klt ? klt != 2 : need_keyframe()) {
            auto t2 = std::chrono::steady_clock::now();
            KeyFrame *prev_kf = last_kf_;
            KeyFrame *kf = create_keyframe();
            if (lost_reloc_hit_) {
                kf->imu_break = true;
                if (vi_done_ && p_.vi_ba) {
                    const std::vector<KeyFrame *> all_kfs = map_.keyframes();
                    for (int i = (int)all_kfs.size() - 1; i >= 0; i--) {
                        if (all_kfs[i] != kf && all_kfs[i]->has_imu && all_kfs[i]->ba.allFinite() && all_kfs[i]->bg.allFinite()) {
                            kf->ba = all_kfs[i]->ba;
                            kf->bg = all_kfs[i]->bg;
                            kf->v = lost_reloc_v_;
                            kf->has_imu = true;
                            break;
                        }
                    }
                }
                vi_prev_check_ = 0;
                vi_last_check_ = 0;
                vi_check_after_t_ = cur_.t;
                vi_next_check_ = cur_.t + std::max(p_.vi_check_s, p_.vi_init_s);
                lost_reloc_hit_ = false;
            } else if (vi_done_ && p_.vi_ba) {
                vi_propagate(prev_kf, kf);
            }
            if (p_.vi_zupt && zupt_still_) {
                kf->still = true;
                if (kf->has_imu) kf->v.setZero();
            }
            if (p_.wheel_enable && has_wheel_) {
                double vx = 0, wz = 0;
                if (wheel_at(kf->t, &vx, &wz)) {
                    Vec3 gm = Vec3::Zero();
                    int ng = 0;
                    for (const auto &s : imu_buf_) {
                        if (s.t >= kf->t - 0.1 && s.t <= kf->t + 0.05) {
                            gm += Vec3(s.gyr[0], s.gyr[1], s.gyr[2]);
                            ng++;
                        }
                    }
                    bool slip = false;
                    if (ng > 0 && p_.wheel_slip_w > 0) {
                        const Vec3 bg = kf->has_imu ? kf->bg : gyro_bias_;
                        const double w_imu_z = (T_bi_.R * (gm / ng - bg)).z();
                        if (std::abs(wz - w_imu_z) > p_.wheel_slip_w) slip = true;
                    }
                    if (!slip && kf->has_imu && p_.wheel_slip_v > 0) {
                        const double v_est_x = (T_bi_.R * cam_.T_bc.R * kf->T_cw.R * kf->v).x();
                        const double v_pred_x = wheel_scale_ * vx - wz * T_bi_.t.y();
                        if (std::abs(v_est_x - v_pred_x) > p_.wheel_slip_v) slip = true;
                    }
                    if (!slip) {
                        kf->has_wheel = true;
                        kf->wheel_vx = vx;
                        kf->wheel_wz = wz;
                        n_wheel_used_++;
                    } else {
                        n_wheel_slip_++;
                    }
                }
            }
            if (p_.sys_async) {
                for (size_t i = 0; i < cur_.mps.size(); i++)
                    if (cur_.outlier[i]) cur_.mps[i] = nullptr;
                last_ = cur_, have_last_ = true;
                if (p_.klt) {
                    if (p_.klt_kernel == "own") std::swap(klt_own_pyr_, klt_cur_own_pyr_);
                    else klt_pyr_ = pyr;
                    klt_img_ = img, klt_seed(true);
                }
                launch_bg(kf);
                did_async_kf = true;
                out_->value("lm_ms", ms_since(t2));
            } else {
                run_kf_backend(kf);
                out_->value("lm_ms", ms_since(t2));
                // Default (off) is deliberate: points triangulated in this keyframe enter the KLT seeds
                // only after the next keyframe's local-map search finds them again, which screens
                // short-baseline points before pose-only tracking relies on them. Syncing here
                // collapsed V2_03 in 7/10 perturbed runs (reports/M2.md 6.3).
                if (p_.kf_sync_mps)  // same Features: indices agree
                    for (size_t i = 0; i < cur_.mps.size(); i++) {
                        MapPoint *p = kf->mps[i];
                        cur_.mps[i] = p && !p->bad ? p : nullptr;
                        cur_.outlier[i] = false;
                    }
            }
        }
        if (!did_async_kf) {
            // drop outliers before this frame becomes the last one
            for (size_t i = 0; i < cur_.mps.size(); i++)
                if (cur_.outlier[i]) cur_.mps[i] = nullptr;
            last_ = cur_, have_last_ = true;
            if (p_.klt) {
                if (p_.klt_kernel == "own") std::swap(klt_own_pyr_, klt_cur_own_pyr_);
                else klt_pyr_ = pyr;
                klt_img_ = img, klt_seed(klt != 2);
            }
        }
        *T_wb = cur_.T_cw.inv() * cam_.T_bc.inv();
        ok = true;
    } else {
        state_ = State::Lost;
        have_vel_ = false;
        svo_bridge_streak_ = 0;
        svo_anchor_valid_ = false;
        klt_pts_.clear(), klt_mps_.clear(), klt_kpu_.clear();
        lost_count_++;
        if (map_.n_keyframes() <= 5 || lost_count_ > p_.lost_frames) reset("tracking lost");
        const double coast_dt = (state_ == State::Lost && vi_done_ && fr_ok_ && pred_ok_) ? (cur_.t - fr_t_) : -1.0;
        const SE3 T_wb_c_check = (coast_dt > 0.0) ? (pred_prior_.T_cw.inv() * cam_.T_bc.inv()) : SE3();
        const bool coast_vel_ok = !(p_.health_max_vel > 0.0 && fr_v_.norm() > p_.health_max_vel) &&
                                  !(p_.health_max_dp > 0.0 && coast_dt > 0.0 && (T_wb_c_check.t - fr_p_).norm() > p_.health_max_dp);
        const bool coasting = p_.track_vi_coast_s > 0 && coast_dt > 0.0 && coast_dt <= p_.track_vi_coast_s && coast_vel_ok;
        if (coasting && (p_.track_coast_output || p_.out_state)) {
            const SE3 T_wb_c = pred_prior_.T_cw.inv() * cam_.T_bc.inv();
            const Mat3 cov_p = (have_cov_ ? Mat3(last_cov_wb_.topLeftCorner<3, 3>()) : Mat3(Mat3::Identity() * 1e-4)) +
                               fr_Rwb_ * pred_pre_.cov.block<3, 3>(6, 6) * fr_Rwb_.transpose();
            const Mat3 cov_r = (have_cov_ ? Mat3(last_cov_wb_.bottomRightCorner<3, 3>()) : Mat3(Mat3::Identity() * 1e-4)) +
                               fr_Rwb_ * pred_pre_.cov.block<3, 3>(0, 0) * fr_Rwb_.transpose();
            const Vec3 sp = cov_p.diagonal().cwiseMax(0.0).cwiseSqrt();
            const Vec3 sr = cov_r.diagonal().cwiseMax(0.0).cwiseSqrt();
            if (p_.track_coast_output) {
                *T_wb = T_wb_c;
                ok = true;
                n_coast_out_++;
            }
            if (p_.out_state) write_state_row(TrackStatus::Coast, coast_dt, &T_wb_c, &sp, &sr);
        } else if (p_.out_state) {
            write_state_row(state_ == State::NotInit ? TrackStatus::NotInit : TrackStatus::Lost, 0.0, nullptr, nullptr, nullptr);
        }
    }
    if (!fg_reset_.empty()) {
        bg_sync();
        if (vi_reset_.empty()) vi_reset_.swap(fg_reset_);
        fg_reset_.clear();
    }
    if (!bg_pending_ && !vi_reset_.empty()) {
        // the frame's pose comes from the map the gate rejected: not reported
        n_health_resets_++;
        reset(vi_reset_);
        vi_reset_.clear();
        ok = false;
        if (p_.out_state) write_state_row(TrackStatus::Lost, 0.0, nullptr, nullptr, nullptr);
    } else if (tracked && p_.out_state) {
        Mat6 cov;
        Vec3 sp(-1, -1, -1), sr(-1, -1, -1);
        if (bg_pending_) {  // the map points are the backend's: the last covariance stands
            if (have_cov_) sp = last_cov_wb_.diagonal().head<3>().cwiseSqrt(), sr = last_cov_wb_.diagonal().tail<3>().cwiseSqrt();
        } else if (compute_pose_cov(cur_, cam_, pyr_, vi_prior(), &cov)) {
            last_cov_wb_ = cov;
            have_cov_ = true;
            sp = cov.diagonal().head<3>().cwiseSqrt();
            sr = cov.diagonal().tail<3>().cwiseSqrt();
        }
        write_state_row(was_reloc ? TrackStatus::Reloc : TrackStatus::Ok, 0.0, T_wb, &sp, &sr);
    }
    out_->value("n_kfs", (double)(bg_pending_ ? bg_n_kfs0_ : map_.n_keyframes()));
    return ok;
}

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
    const double disp_last = med_disp_vs(sfm_win_.back());
    if (p_.vi_static) {
        const double disp0 = med_disp_vs(sfm_win_.front());
        if (vi_static_ref_ != sfm_win_.front().t) vi_static_ref_ = vi_static_end_ = sfm_win_.front().t;
        if (disp0 < p_.vi_static_px && vi_static_end_ >= last_init_t_) vi_static_end_ = cur_.t;
    }
    last_init_t_ = cur_.t;

    // 3. Promote to sliding window when parallax, time, or track drop warrants a temporary KF
    const bool promote = (disp_last >= kPromotePx) || (cur_.t - sfm_win_.back().t >= kPromoteDt) || ((int)new_pts.size() < 120);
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

SE3 System::predict() const
{
    if (pred_ok_ && p_.track_vi_pred_mode == 1) return pred_prior_.T_cw;  // track.vi_pred 1: the IMU prediction is the motion model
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
bool System::wheel_predict(SE3 *T_cw) const
{
    if (!p_.track_wheel_pred || !has_wheel_ || !vi_done_fg()) return false;
    Mat3 dR;
    Vec3 dp;
    double dist;
    if (!wheel_gyro_delta(imu_buf_, odom_buf_, last_.t, cur_.t, gyro_bias_, T_bi_, wheel_scale_, &dR, &dp, &dist)) return false;
    *T_cw = cam_.T_bc.inv() * SE3(dR, dp).inv() * cam_.T_bc * last_.T_cw;
    return true;
}

int System::klt_track(const std::vector<cv::Mat> &pyr)
{
    const auto t0 = std::chrono::steady_clock::now();
    SE3 Tw;
    const SE3 Tp = have_vel_ || (pred_ok_ && p_.track_vi_pred_mode == 1) || wheel_predict(&Tw) ? predict() : last_.T_cw;
    std::vector<cv::Point2f> p1 = klt_pts_;
    int flags = 0;
    if (p_.klt_predict && have_vel_) {
        // shift by the predicted motion of the map point (distorted pixels when klt.pred_distort is on)
        const bool use_snap = bg_pending_ && klt_snap_X_.size() == p1.size();
        const Mat3 Rrel = Tp.R * last_.T_cw.R.transpose();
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
            const Vec3 a = last_.T_cw * Xp, b = Tp * Xp;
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
        ko.win = p_.klt_own_win;
        ko.max_level = p_.klt_levels;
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
        kern::klt_track_fb(klt_own_pyr_, klt_cur_own_pyr_, k0.data(), k1.data(), st.data(), np_k, flags != 0, ko, (float)p_.klt_fb, fbl);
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
    const bool use_snap = bg_pending_ && klt_snap_X_.size() == p1.size();
    const float w = (float)cam_.width, h = (float)cam_.height;
    for (size_t i = 0; i < p1.size(); i++) {
        MapPoint *p = (klt_mps_[i] && (use_snap || !klt_mps_[i]->bad)) ? klt_mps_[i] : nullptr;
        if (!st[i] || !st2[i] || (!p && !(p_.gftt && p_.gftt_keep))) continue;
        const cv::Point2f &q = p1[i];
        if (q.x < 0 || q.y < 0 || q.x >= w || q.y >= h) continue;
        const float dx = p0[i].x - klt_pts_[i].x, dy = p0[i].y - klt_pts_[i].y;
        if (p_.klt_fb > 0 && dx * dx + dy * dy > p_.klt_fb * p_.klt_fb) continue;
        f->kps.emplace_back(q, 7.f, -1.f, 0.f, 0);
        mps.push_back(p);
        if (use_snap) surv_X.push_back(p ? klt_snap_X_[i] : Vec3::Zero()), surv_bo.push_back(p ? klt_snap_bo_[i] : 0);
        flow.push_back(std::hypot(q.x - klt_pts_[i].x, q.y - klt_pts_[i].y));
    }
    if (p_.vi_zupt) {
        bool small = false;
        if (flow.size() >= 10) {
            // quantile of the track flow: the median stays small while driving towards a far scene
            // (OpenLORIS cafe1-2), the peripheral tracks do not
            std::sort(flow.begin(), flow.end());
            const size_t iq = std::min(flow.size() - 1, (size_t)(p_.vi_zupt_q * flow.size()));
            small = flow[iq] < p_.vi_zupt_px;
            out_->value("flow_med", flow[flow.size() / 2]);
            out_->value("flow_p90", flow[std::min(flow.size() - 1, flow.size() * 9 / 10)]);
        }
        if (small && (p_.vi_zupt_acc_std > 0 || p_.vi_zupt_gyr_max > 0)) {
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
        if (!small) zupt_since_ = -1;
        else if (zupt_since_ < 0) zupt_since_ = cur_.t;
        zupt_still_ = small && cur_.t - zupt_since_ >= p_.vi_zupt_s;
        out_->value("still", zupt_still_ ? 1 : 0);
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
    if (inl < p_.min_inliers) return 0;
    // ZUPT: a still camera adds no keyframes by frame count (the tracks themselves still decide)
    const bool by_count = cur_.id - last_kf_frame_ >= p_.kf_max_frames && !(p_.vi_zupt && zupt_still_);
    const bool due = inl < p_.klt_kf_ratio * klt_seed_n_ || inl < p_.klt_min || by_count;
    return due ? 1 : 2;
}

bool System::try_svo_align(bool *bridged)
{
    *bridged = false;
    if (p_.klt_kernel != "own" || klt_own_pyr_.empty() || klt_cur_own_pyr_.empty() || !have_last_) return false;

    const bool use_anchor = (svo_bridge_streak_ > 0 && svo_anchor_valid_ && !svo_anchor_pyr_.empty() && svo_anchor_pts_.size() >= 15);
    std::vector<kern::SvoPoint> local_spts;
    std::vector<MapPoint *> local_smps;
    const kern::KltPyr *ref_pyr = &klt_own_pyr_;
    SE3 T_ref = last_.T_cw;
    const std::vector<kern::SvoPoint> *spts_ptr = &local_spts;
    const std::vector<MapPoint *> *smps_ptr = &local_smps;

    if (use_anchor) {
        ref_pyr = &svo_anchor_pyr_;
        T_ref = svo_anchor_T_;
        spts_ptr = &svo_anchor_pts_;
        smps_ptr = &svo_anchor_mps_;
    } else {
        local_spts.reserve(200);
        local_smps.reserve(200);
        const double eps = 1e-4;
        for (size_t i = 0; i < klt_mps_.size() && local_spts.size() < 200; i++) {
            MapPoint *mp = klt_mps_[i];
            if (!mp || mp->bad || mp->bearing_only) continue;
            const Vec3 Xr = last_.T_cw * mp->X;
            if (Xr.z() <= 0.05) continue;
            const double xn = Xr.x() / Xr.z(), yn = Xr.y() / Xr.z();
            const Vec2 ux_p = cam_.project_distorted(Vec3(xn + eps, yn, 1.0));
            const Vec2 ux_m = cam_.project_distorted(Vec3(xn - eps, yn, 1.0));
            const Vec2 uy_p = cam_.project_distorted(Vec3(xn, yn + eps, 1.0));
            const Vec2 uy_m = cam_.project_distorted(Vec3(xn, yn - eps, 1.0));
            if (!ux_p.allFinite() || !ux_m.allFinite() || !uy_p.allFinite() || !uy_m.allFinite()) continue;
            kern::SvoPoint sp;
            sp.Xr[0] = (float)Xr.x();
            sp.Xr[1] = (float)Xr.y();
            sp.Xr[2] = (float)Xr.z();
            sp.ur = klt_pts_[i].x;
            sp.vr = klt_pts_[i].y;
            const double inv2e = 0.5 / eps;
            sp.Jd[0] = (float)((ux_p.x() - ux_m.x()) * inv2e);
            sp.Jd[1] = (float)((uy_p.x() - uy_m.x()) * inv2e);
            sp.Jd[2] = (float)((ux_p.y() - ux_m.y()) * inv2e);
            sp.Jd[3] = (float)((uy_p.y() - uy_m.y()) * inv2e);
            local_spts.push_back(sp);
            local_smps.push_back(mp);
        }
        if ((int)local_spts.size() < 15) return false;
    }
    n_svo_tries_++;

    const SE3 Tp = pred_ok_ ? pred_prior_.T_cw : predict();
    const SE3 T_cr0 = Tp * T_ref.inv();
    double R_cr[9], t_cr[3];
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) R_cr[3 * r + c] = T_cr0.R(r, c);
        t_cr[r] = T_cr0.t[r];
    }
    auto proj_cb = [](const void *ctx, const float Xc[3], float *u, float *v) {
        const PinholeCamera *cam = static_cast<const PinholeCamera *>(ctx);
        const Vec2 uv = cam->project_distorted(Vec3((double)Xc[0], (double)Xc[1], (double)Xc[2]));
        *u = (float)uv.x();
        *v = (float)uv.y();
    };
    kern::SvoAlignOptions opt;
    opt.max_level = std::min(3, p_.klt_levels);
    opt.min_level = 1;
    opt.max_iters = 10;
    if (pred_ok_ || have_vel_) {
        opt.use_prior = true;
        for (int k = 0; k < 9; k++) opt.R_prior[k] = R_cr[k];
        for (int k = 0; k < 3; k++) opt.t_prior[k] = t_cr[k];
        opt.prior_wt = pred_ok_ ? 20.0f : 10.0f;
        opt.prior_wr = pred_ok_ ? 20.0f : 10.0f;
    }
    const kern::SvoAlignResult res = kern::svo_align_pose(*ref_pyr, klt_cur_own_pyr_, spts_ptr->data(), (int)spts_ptr->size(),
                                                          proj_cb, &cam_, R_cr, t_cr, opt);
    if (!res.ok) return false;

    Mat3 R;
    Vec3 t;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) R(r, c) = R_cr[3 * r + c];
        t[r] = t_cr[r];
    }
    if (!R.allFinite() || !t.allFinite()) return false;
    SE3 T_cr(R, t);
    T_cr.orthonormalize();
    const SE3 T_svo = T_cr * T_ref;

    // Sanity guard against divergence from predicted pose
    const SE3 dT = T_svo * Tp.inv();
    const double rot_deg = std::acos(std::min(1.0, std::max(-1.0, 0.5 * (dT.R.trace() - 1.0)))) * 180.0 / M_PI;
    const double dpos = (T_svo.center() - Tp.center()).norm();
    const double max_dp = ref_kf_ ? std::max(0.5, 0.5 * ref_kf_->median_depth()) : 0.5;
    if (rot_deg > 20.0 || dpos > max_dp) return false;

    // 1. Feature-verified recovery around SVO-aligned pose (BRIEF returns!)
    std::vector<MapPoint *> pts;
    if (last_kf_ && !last_kf_->bad) {
        std::vector<KeyFrame *> kfs = last_kf_->best_covis(10);
        kfs.push_back(last_kf_);
        for (KeyFrame *k : kfs)
            if (!k->bad)
                for (MapPoint *mp : k->mps)
                    if (mp && !mp->bad) pts.push_back(mp);
    }
    if (!pts.empty() && track_projection(T_svo, pts, {4.0, 8.0}) && track_local_map()) {
        n_svo_feat_rec_++;
        svo_bridge_streak_ = 0;
        svo_anchor_valid_ = false;
        out_->value("track_path", 10);
        return true;
    }

    // 2. Direct blur-bridging (mode >= 2): freeze sharp anchor and hold up to 8 frames until BRIEF returns
    if (p_.track_svo_align >= 2 && svo_bridge_streak_ < 8 && res.valid_pts >= 25 && res.rmse1 < 0.12f) {
        if (!use_anchor) {
            svo_anchor_pyr_ = klt_own_pyr_;
            svo_anchor_T_ = last_.T_cw;
            svo_anchor_pts_ = local_spts;
            svo_anchor_mps_ = local_smps;
            svo_anchor_valid_ = true;
        }
        auto f = std::make_shared<Features>();
        f->single_level = true;
        std::vector<MapPoint *> kept_mps;
        for (MapPoint *mp : *smps_ptr) {
            if (!mp || mp->bad) continue;
            const Vec3 Xc = T_svo * mp->X;
            if (Xc.z() <= 0.05) continue;
            const Vec2 ud = cam_.project_distorted(Xc);
            const Vec2 uu = cam_.project(Xc);
            if (ud.x() < 2.0 || ud.x() >= cam_.width - 2.0 || ud.y() < 2.0 || ud.y() >= cam_.height - 2.0) continue;
            cv::KeyPoint kp;
            kp.pt = cv::Point2f((float)ud.x(), (float)ud.y());
            kp.octave = 0;
            f->kps.push_back(kp);
            f->kpu.push_back(uu);
            kept_mps.push_back(mp);
        }
        if ((int)kept_mps.size() >= 15) {
            f->grid.assign(Features::GW * Features::GH, {});
            cur_.f = f;
            cur_.mps = std::move(kept_mps);
            cur_.outlier.assign(cur_.mps.size(), false);
            cur_.T_cw = T_svo;
            n_inliers_ = res.valid_pts;
            svo_bridge_streak_++;
            n_svo_bridged_++;
            *bridged = true;
            out_->value("track_path", 11);
            return true;
        }
    }
    return false;
}

bool System::track_seeded(const std::vector<MapPoint *> &seeds)
{
    // cur_.T_cw is the KLT pose: the KLT-tracked points are searched in a small window first
    for (MapPoint *p : seeds) p->track_frame = cur_.id;
    const int n = matcher_.search_local(cur_, seeds, p_.klt_seed_radius);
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
    if (fresh) klt_seed_n_ = n_mp;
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
    if (n < 20) return false;
    const int inl = opt_pose();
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
    IdMap<KeyFrame, int> cnt;
    for (size_t i = 0; i < cur_.mps.size(); i++) {
        MapPoint *p = cur_.mps[i];
        if (!p) continue;
        if (p->bad) {
            cur_.mps[i] = nullptr;
            continue;
        }
        for (auto &o : p->obs) cnt[o.first]++;
    }
    local_kfs_.clear();
    KeyFrame *best = nullptr;
    int wbest = 0;
    std::vector<std::pair<KeyFrame *, int>> v(cnt.begin(), cnt.end());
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
        if (!cam_.in_bounds(cam_.project(Xc))) continue;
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

KeyFrame *System::create_keyframe()
{
    KeyFrame *kf = map_.new_keyframe();
    kf->frame_id = cur_.id, kf->t = cur_.t, kf->T_cw = cur_.T_cw, kf->f = cur_.f;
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

void System::local_mapping(KeyFrame *kf)
{
    cull_points(kf);
    if (p_.map_two_tier) promote_candidates(kf);
    auto ta = std::chrono::steady_clock::now();
    const int n_new = create_points(kf);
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
            ibuf = vi_imu_to(kf->t);
            ib.imu = &ibuf;
            ib.chain = map_.keyframes();
            if (p_.submap_max_count > 0)
                std::sort(ib.chain.begin(), ib.chain.end(), [](const KeyFrame *a, const KeyFrame *b) { return a->t < b->t; });
            ib.T_bc = cam_.T_bc;
            ib.noise = imu_noise_default();
            ib.noise.acc_n = 2.0e-3 * p_.vi_ba_acc_k, ib.noise.gyr_n = 1.6968e-4 * p_.vi_ba_gyr_k;
            ib.max_dt = p_.vi_ba_max_dt;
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
                }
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
        if (age >= 2 && (int)p->obs.size() < p_.cull_min_obs) {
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
                const Vec2 u = cam_.project(Xc);
                if (cam_.in_bounds(u)) {
                    const Vec3 v = c.X - Ow;
                    const double dist = v.norm();
                    if (dist >= 0.8 * c.min_dist && dist <= 1.2 * c.max_dist && c.normal.dot(v) >= 0.5 * dist) {
                        int lvl = 0;
                        if (c.max_dist > 0 && dist > 0) {
                            const int l = (int)std::ceil(std::log(c.max_dist / dist) / pyr_.log_scale);
                            lvl = std::max(0, std::min((int)pyr_.s.size() - 1, l));
                        }
                        const double r = 3.0 * pyr_.s[kf->f->single_level ? 0 : lvl];
                        const auto cand = kf->f->in_area(u.x(), u.y(), r);
                        int best = 256, bi = -1;
                        for (int j : cand) {
                            if (kf->mps[j] != nullptr) continue;
                            const int o = kf->f->kps[j].octave;
                            if (!kf->f->single_level && (o < lvl - lw || o > lvl + lw - 1)) continue;
                            const Vec2 e = kf->f->kpu[j] - u;
                            if (e.squaredNorm() * pyr_.inv_s2[o] > 5.991) continue;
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
        const Vec3 O2 = nb->T_cw.center();
        if ((O2 - O1).norm() / nb->median_depth() < min_baseline) continue;
        std::vector<std::pair<int, int>> m;
        matcher_.search_triangulation(*kf, *nb, &m);
        for (auto &pr : m) {
            const int i = pr.first, j = pr.second;
            if (kf->mps[i] || nb->mps[j]) continue;
            if (p_.track_dyn_mask && dyn_grid_[dyn_cell(kf->f->kps[i].pt)] > 0) continue;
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
    const size_t n1 = targets.size();
    const size_t cap = p_.fuse_max_targets > 0 ? (size_t)p_.fuse_max_targets : SIZE_MAX;
    if (targets.size() > cap) targets.resize(cap);
    for (size_t i = 0; i < std::min(n1, targets.size()); i++)
        for (KeyFrame *k2 : targets[i]->best_covis(5))
            if (targets.size() < cap && !k2->bad && k2 != kf && k2->fuse_for != kf->id) {
                k2->fuse_for = kf->id;
                targets.push_back(k2);
            }
    for (KeyFrame *t : targets) matcher_.fuse(map_, t, kf->mps, 3.0);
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
    map_.update_covis(kf);
    for (KeyFrame *t : targets) map_.update_covis(t);
}

void System::cull_keyframes(KeyFrame *kf)
{
    for (KeyFrame *k : std::vector<KeyFrame *>(kf->ordered)) {
        if (k->bad || k->id == 0 || k == kf) continue;
        int n = 0, redundant = 0;
        for (int i = 0; i < (int)k->mps.size(); i++) {
            MapPoint *p = k->mps[i];
            if (!p || p->bad) continue;
            n++;
            if ((int)p->obs.size() <= 3) continue;
            const int oc = k->f->kps[i].octave;
            int others = 0;
            for (auto &o : p->obs) {
                if (o.first == k) continue;
                if (o.first->f->kps[o.second].octave <= oc + 1 && ++others >= 3) break;
            }
            if (others >= 3) redundant++;
        }
        if (n > 0 && redundant > p_.kf_redundant * n) {
            if (ref_kf_ == k) ref_kf_ = kf;
            map_.set_bad(k);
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
                    cands.push_back({k->n_tracked(2), k});
                }
                std::sort(cands.begin(), cands.end(), [](const auto &a, const auto &b) {
                    return a.first != b.first ? a.first < b.first : a.second->id < b.second->id;
                });
                int excess = (int)vec.size() - p_.kf_cell_max;
                for (size_t i = 0; i < cands.size() && excess > 0; i++) {
                    map_.set_bad(cands[i].second);
                    n_cell_culled_++;
                    excess--;
                }
            }
        }
    }
}

void System::dump_keyframes() { dump_keyframes(map_); }

void System::dump_keyframes(const Map &m)
{
    const bool use_pg = (&m == &map_) && p_.loop_enable && pg_.n_loops() > 0;
    for (KeyFrame *k : m.keyframes()) {
        SE3 Twb = k->T_cw.inv() * cam_.T_bc.inv();
        if (use_pg) {
            const int idx = pg_.find_node(k->id);
            if (idx >= 0) Twb = pg_.pose_wb(idx);
        }
        double q[4];
        const Eigen::Quaterniond qq = Twb.q();
        q[0] = qq.w(), q[1] = qq.x(), q[2] = qq.y(), q[3] = qq.z();
        out_->kf_pose(k->t, q, Twb.t.data());
    }
}

// diag.map_dump (M4 start gate): C header once, K map kf t tx ty tz qx qy qz qw (T_cw) / F map kf idx u v octave
// point desc (keypoints, undistorted pixels, point -1 if none) / P map point X Y Z desc;desc...
void System::dump_map() { dump_map(map_, map_no_); }

void System::dump_map(const Map &m, int map_id)
{
    if (!p_.diag_map_dump) return;
    std::FILE *f = out_->aux("map_dump.csv");
    if (!f) return;
    auto hex = [&](const uint8_t *d) {
        for (int k = 0; k < 32; k++) std::fprintf(f, "%02x", d[k]);
    };
    if (!map_dump_head_) {
        // C fx fy cx cy (undistorted pixels), T_bc tx ty tz qx qy qz qw
        const Eigen::Quaterniond q = cam_.T_bc.q();
        std::fprintf(f, "C,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.8f\n", cam_.fx, cam_.fy, cam_.cx, cam_.cy, cam_.T_bc.t.x(), cam_.T_bc.t.y(), cam_.T_bc.t.z(), q.x(), q.y(), q.z(), q.w());
        map_dump_head_ = true;
    }
    for (KeyFrame *k : m.keyframes()) {
        if (k->bad) continue;
        const Eigen::Quaterniond q = k->T_cw.q();
        std::fprintf(f, "K,%d,%ld,%.9f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.8f\n", map_id, k->id, k->t, k->T_cw.t.x(), k->T_cw.t.y(), k->T_cw.t.z(), q.x(), q.y(), q.z(), q.w());
        for (size_t i = 0; i < k->f->size(); i++) {
            const MapPoint *p = k->mps[i];
            std::fprintf(f, "F,%d,%ld,%zu,%.3f,%.3f,%d,%ld,", map_id, k->id, i, k->f->kpu[i].x(), k->f->kpu[i].y(), k->f->kps[i].octave, p && !p->bad ? p->id : -1L);
            hex(k->f->d((int)i));
            std::fprintf(f, "\n");
        }
    }
    for (MapPoint *p : m.points()) {
        if (p->bad) continue;
        std::fprintf(f, "P,%d,%ld,%.6f,%.6f,%.6f,", map_id, p->id, p->X.x(), p->X.y(), p->X.z());
        for (size_t j = 0; j < p->descs.size(); j++) {
            if (j) std::fprintf(f, ";");
            hex(p->descs[j].d);
        }
        std::fprintf(f, "\n");
    }
}

void System::dump_points() { dump_points(map_, map_no_); }

void System::dump_points(const Map &m, int map_id)
{
    if (!p_.diag_points) return;
    std::FILE *f = out_->aux("points.csv");
    if (!f) return;
    for (MapPoint *p : m.points()) {
        if (p->bad || p->obs.size() < 2) continue;
        const Vec3 Xr = p->ref->T_cw * p->X;
        std::fprintf(f, "e,%d,%ld,%.9f,%.6f,%zu\n", map_id, p->id, p->ref->t, Xr.z(), p->obs.size());
        for (auto &o : p->sorted_obs()) {
            const Vec2 x = cam_.normalize(o.first->f->kpu[o.second]);
            std::fprintf(f, "o,%d,%ld,%.9f,%.7f,%.7f\n", map_id, p->id, o.first->t, x.x(), x.y());
        }
    }
}

void System::write_state_row(TrackStatus st, double coast_s, const SE3 *T_wb, const Vec3 *sig_p, const Vec3 *sig_r)
{
    std::FILE *f = out_->aux("state.csv");
    if (!f) return;
    if (!state_head_) {
        std::fprintf(f, "t,state,submap_id,n_inliers,coast_s,px,py,pz,qx,qy,qz,qw,sig_px,sig_py,sig_pz,sig_rx,sig_ry,sig_rz\n");
        state_head_ = true;
    }
    double px = 0, py = 0, pz = 0, qx = 0, qy = 0, qz = 0, qw = 1;
    if (T_wb) {
        px = T_wb->t.x(), py = T_wb->t.y(), pz = T_wb->t.z();
        const Eigen::Quaterniond q = T_wb->q();
        qx = q.x(), qy = q.y(), qz = q.z(), qw = q.w();
    }
    const double spx = sig_p ? sig_p->x() : -1.0, spy = sig_p ? sig_p->y() : -1.0, spz = sig_p ? sig_p->z() : -1.0;
    const double srx = sig_r ? sig_r->x() : -1.0, sry = sig_r ? sig_r->y() : -1.0, srz = sig_r ? sig_r->z() : -1.0;
    std::fprintf(f, "%.9f,%d,%d,%d,%.4f,%.6f,%.6f,%.6f,%.7f,%.7f,%.7f,%.7f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
                 cur_.t, (int)st, active_submap_id_, n_inliers_, coast_s, px, py, pz, qx, qy, qz, qw, spx, spy, spz, srx, sry, srz);
}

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
    prev_map_no_ = -1;
    prev_has_bias_ = false;
    prev_reloc_streak_ = 0;
}

bool System::try_reloc_prev(bool from_uninit_map)
{
    if (prev_mih_.empty() || !cur_.f || cur_.f->desc.empty()) return false;
    if (prev_reloc_streak_ > 0 && cur_.t - prev_reloc_t_ > p_.reloc_prev_max_dt) prev_reloc_streak_ = 0;

    n_prev_reloc_tries_++;
    MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
    mp.stop_bucket = p_.reloc_mih_stop;
    mp.min_votes = p_.reloc_mih_votes;
    int best_votes = 0;
    const std::vector<KeyFrame *> cands = prev_mih_.query(*cur_.f, mp, &best_votes);
    if (cands.empty()) {
        prev_reloc_streak_ = 0;
        return false;
    }

    for (KeyFrame *kb : cands) {
        std::vector<std::pair<int, MapPoint *>> matches;
        MihIndex::match_neighborhood(*cur_.f, kb, mp, &matches);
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
            const Pnp4Result pr = solve_pnp_4dof(*cur_.f, matches, cam_, pyr_, up_c, po, seed);
            if (pr.ok) {
                T_pnp = pr.T_cw;
                pnp_inl = pr.inliers;
                pnp_ok = true;
            }
        } else {
            pnp_ok = MihIndex::solve_pnp(*cur_.f, matches, cam_, mp, p_.reloc_prev_min_inl, seed, &T_pnp, &pnp_inl);
        }
        if (!pnp_ok) continue;

        Frame tmp;
        tmp.id = cur_.id;
        tmp.t = cur_.t;
        tmp.f = cur_.f;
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
        map_.clear();
        std::swap(map_, prev_map_);
        prev_mih_.clear();
        vi_done_ = prev_vi_done_;
        prev_vi_done_ = false;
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
    svo_bridge_streak_ = 0;
        local_kfs_.clear();
        local_mps_.clear();
        ref_kf_ = kb;
        last_kf_ = kb;
        lost_count_ = 0;
        n_suspect_ = 0;
        fr_ok_ = pred_ok_ = false;
        vi_prev_check_ = 0;
        vi_last_check_ = 0;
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

bool System::try_reloc_lost()
{
    if (!cur_.f || cur_.f->desc.empty()) return false;
    if (lost_mih_.empty()) {
        lost_mih_.set_chunk_bits(p_.loop_mih_bits);
        lost_mih_.build(map_);
    }
    if (lost_mih_.empty()) return false;
    if (lost_reloc_streak_ > 0 && cur_.t - lost_reloc_t_ > p_.reloc_prev_max_dt) lost_reloc_streak_ = 0;

    MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
    mp.stop_bucket = p_.reloc_mih_stop;
    mp.min_votes = p_.reloc_mih_votes;
    int best_votes = 0;
    const std::vector<KeyFrame *> cands = lost_mih_.query(*cur_.f, mp, &best_votes);
    if (cands.empty()) {
        lost_reloc_streak_ = 0;
        return false;
    }

    for (KeyFrame *kb : cands) {
        std::vector<std::pair<int, MapPoint *>> matches;
        MihIndex::match_neighborhood(*cur_.f, kb, mp, &matches);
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
            const Pnp4Result pr = solve_pnp_4dof(*cur_.f, matches, cam_, pyr_, up_c, po, seed);
            if (pr.ok) {
                T_pnp = pr.T_cw;
                pnp_inl = pr.inliers;
                pnp_ok = true;
            }
        } else {
            pnp_ok = MihIndex::solve_pnp(*cur_.f, matches, cam_, mp, p_.reloc_prev_min_inl, seed, &T_pnp, &pnp_inl);
        }
        if (!pnp_ok) continue;

        Frame tmp;
        tmp.id = cur_.id;
        tmp.t = cur_.t;
        tmp.f = cur_.f;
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

        cur_.T_cw = tmp.T_cw;
        cur_.mps = tmp.mps;
        cur_.outlier = tmp.outlier;
        for (size_t i = 0; i < cur_.mps.size(); i++)
            if (cur_.outlier[i]) cur_.mps[i] = nullptr, cur_.outlier[i] = false;
        ref_kf_ = kb;
        if (!track_local_map()) continue;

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

bool System::try_reloc_submap()
{
    if (submaps_.empty() || !cur_.f || cur_.f->desc.empty()) return false;
    if (prev_reloc_streak_ > 0 && cur_.t - prev_reloc_t_ > p_.reloc_prev_max_dt) {
        prev_reloc_streak_ = 0;
        prev_reloc_submap_id_ = -1;
    }
    n_prev_reloc_tries_++;
    MihParams mp;
    mp.pnp_kernel = p_.pnp_kernel;
    mp.stop_bucket = p_.reloc_mih_stop;
    mp.min_votes = p_.reloc_mih_votes;
    if (p_.loop_mih_query_kps > 0) mp.max_query_kps = p_.loop_mih_query_kps;
    Vec3 up_c;
    const bool have_up = p_.reloc_pnp4 && raw_imu_up_c(&up_c);

    for (int si = (int)submaps_.size() - 1; si >= 0; si--) {
        Submap *sm = submaps_[si].get();
        if (sm->mih.empty()) continue;
        int best_votes = 0;
        const std::vector<KeyFrame *> cands = sm->mih.query(*cur_.f, mp, &best_votes);
        for (KeyFrame *kb : cands) {
            std::vector<std::pair<int, MapPoint *>> matches;
            MihIndex::match_neighborhood(*cur_.f, kb, mp, &matches);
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
                const Pnp4Result pr = solve_pnp_4dof(*cur_.f, matches, cam_, pyr_, up_c, po, seed);
                if (pr.ok) {
                    T_pnp = pr.T_cw;
                    pnp_inl = pr.inliers;
                    pnp_ok = true;
                }
            } else {
                pnp_ok = MihIndex::solve_pnp(*cur_.f, matches, cam_, mp, p_.reloc_prev_min_inl, seed, &T_pnp, &pnp_inl);
            }
            if (!pnp_ok) continue;

            Frame tmp;
            tmp.id = cur_.id;
            tmp.t = cur_.t;
            tmp.f = cur_.f;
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
            map_.clear();
            std::swap(map_, sm->map);
            active_submap_id_ = sm->id;
            vi_done_ = sm->vi_done;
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
    svo_bridge_streak_ = 0;
            local_kfs_.clear();
            local_mps_.clear();
            ref_kf_ = kb;
            last_kf_ = kb;
            lost_count_ = 0;
            n_suspect_ = 0;
            fr_ok_ = pred_ok_ = false;
            vi_prev_check_ = 0;
            vi_last_check_ = 0;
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

            // 4-DoF transform T_new_old mapping inactive submap sm into active map frame (keeps live odom continuous).
            const SE3 T_wc_new = kf->T_cw.inv();
            const SE3 T_wc_old = pr.T_cw.inv();
            const Mat3 R_raw = T_wc_new.R * T_wc_old.R.transpose();
            const double yaw_no = std::atan2(R_raw(1, 0) - R_raw(0, 1), R_raw(0, 0) + R_raw(1, 1));
            const Mat3 R_no = Eigen::AngleAxisd(yaw_no, Vec3::UnitZ()).toRotationMatrix();
            const Vec3 t_no = T_wc_new.t - R_no * T_wc_old.t;
            const SE3 T_no(R_no, t_no);

            if (p_.loop_consist <= 1) {
                merge_cand_streak_ = 1;
            } else if (merge_cand_streak_ > 0 && merge_cand_submap_id_ == sm->id && kf->t - merge_cand_t_ <= p_.loop_consist_s) {
                const double dp = (T_no.t - merge_cand_T_no_.t).norm();
                const Mat3 dR = merge_cand_T_no_.R.transpose() * T_no.R;
                const double dyaw = std::abs(std::atan2(dR(1, 0) - dR(0, 1), dR(0, 0) + dR(1, 1))) * 180.0 / M_PI;
                if (dp <= 0.25 && dyaw <= 3.0)
                    merge_cand_streak_++;
                else
                    merge_cand_streak_ = 1;
            } else {
                merge_cand_streak_ = 1;
            }
            merge_cand_submap_id_ = sm->id;
            merge_cand_t_ = kf->t;
            merge_cand_T_no_ = T_no;

            if (merge_cand_streak_ < p_.loop_consist) return;

            // Mark earliest KF of active map with imu_break so IMU chain does not bridge the gap.
            KeyFrame *first_active = nullptr;
            for (KeyFrame *ak : map_.keyframes()) {
                if (!first_active || ak->t < first_active->t) first_active = ak;
            }
            if (first_active) first_active->imu_break = true;

            const int old_id = sm->id;
            const size_t old_kfs = sm->map.n_keyframes();
            map_.merge_from(sm->map, T_no);
            submaps_.erase(submaps_.begin() + si);
            merge_cand_streak_ = 0;
            merge_cand_submap_id_ = -1;
            vi_prev_check_ = 0;
            vi_last_check_ = 0;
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
            out_->event("submap merge at %.6f: merged submap %d (%zu kfs) into %d (%zu total kfs, inl=%zu)\n",
                        kf->t, old_id, old_kfs, active_submap_id_, map_.n_keyframes(), pr.inliers.size());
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

void System::reset(const std::string &reason)
{
    wait_bg();
    bg_pending_ = false;  // the result belongs to the map being dropped
    bg_ho_kf_ = nullptr;
    bg_defer_n_ = 0;
    fg_reset_.clear();
    lost_mih_.clear();
    lost_reloc_streak_ = 0;
    lost_reloc_hit_ = false;
    loop_mih_.clear();
    loop_pending_kfs_.clear();
    pg_.clear();
    loop_cand_valid_ = false;
    loop_cand_streak_ = 0;
    out_->reset(cur_.t, reason + ", " + std::to_string(map_.n_keyframes()) + " keyframes");
    const bool gate_reset = !vi_reset_.empty();
    ba_reject_streak_ = 0;
    have_cov_ = false;
    merge_cand_streak_ = 0;
    merge_cand_submap_id_ = -1;
    if (p_.submap_max_count > 0) {
        const bool freeze = !gate_reset && (int)map_.n_keyframes() >= p_.reloc_prev_min_kfs && (!p_.vi_init || vi_done_);
        if (freeze) {
            std::unique_ptr<Submap> sm(new Submap());
            sm->id = active_submap_id_;
            sm->map_no = map_no_;
            sm->vi_done = vi_done_;
            sm->last_t = cur_.t;
            sm->map.params = p_.map;
            const std::vector<KeyFrame *> kfs = map_.keyframes();
            for (int i = (int)kfs.size() - 1; i >= 0; i--) {
                if (kfs[i]->has_imu && kfs[i]->ba.allFinite() && kfs[i]->bg.allFinite()) {
                    sm->ba = kfs[i]->ba;
                    sm->bg = kfs[i]->bg;
                    sm->has_bias = true;
                    break;
                }
            }
            std::swap(sm->map, map_);
            sm->mih.set_chunk_bits(p_.loop_mih_bits);
            sm->mih.set_max_desc_per_pt(p_.loop_mih_rep_desc > 0 ? 1 : 0);
            sm->mih.build(sm->map);
            const size_t sm_kfs = sm->map.n_keyframes(), sm_pts = sm->mih.n_points();
            const int sm_id = sm->id;
            submaps_.push_back(std::move(sm));
            // Enforce Atlas memory budget (count and total inactive KF cap).
            auto total_inactive_kfs = [&]() {
                size_t n = 0;
                for (const auto &s : submaps_) n += s->map.n_keyframes();
                return n;
            };
            while ((int)submaps_.size() > p_.submap_max_count ||
                   (p_.submap_max_kfs > 0 && (int)total_inactive_kfs() > p_.submap_max_kfs && submaps_.size() > 1)) {
                out_->event("submap evicted at %.6f: id=%d (%zu kfs)\n", cur_.t, submaps_.front()->id, submaps_.front()->map.n_keyframes());
                discard_submap(submaps_.front().get());
                submaps_.erase(submaps_.begin());
            }
            prev_reloc_streak_ = 0;
            prev_reloc_submap_id_ = -1;
            out_->event("submap frozen at %.6f: id=%d, %zu kfs, %zu pts (atlas %zu submaps, %zu kfs)\n",
                        cur_.t, sm_id, sm_kfs, sm_pts, submaps_.size(), total_inactive_kfs());
        } else {
            dump_keyframes();
            dump_points();
            dump_map();
            map_.clear();
        }
        active_submap_id_ = next_submap_id_++;
    } else {
        const bool freeze = p_.reloc_prev > 0 && !gate_reset && (int)map_.n_keyframes() >= p_.reloc_prev_min_kfs && (!p_.vi_init || vi_done_);
        if (freeze) {
            discard_prev_map();
            prev_has_bias_ = false;
            const std::vector<KeyFrame *> kfs = map_.keyframes();
            for (int i = (int)kfs.size() - 1; i >= 0; i--) {
                if (kfs[i]->has_imu && kfs[i]->ba.allFinite() && kfs[i]->bg.allFinite()) {
                    prev_ba_ = kfs[i]->ba;
                    prev_bg_ = kfs[i]->bg;
                    prev_has_bias_ = true;
                    break;
                }
            }
            std::swap(prev_map_, map_);
            prev_vi_done_ = vi_done_;
            prev_map_no_ = map_no_;
            prev_mih_.set_chunk_bits(p_.loop_mih_bits);
            prev_mih_.build(prev_map_);
            prev_reloc_streak_ = 0;
            out_->event("prev map frozen at %.6f: %zu kfs, %zu pts (%zu buckets)\n", cur_.t, prev_map_.n_keyframes(), prev_mih_.n_points(), prev_mih_.n_buckets());
        } else {
            dump_keyframes();
            dump_points();
            dump_map();
            map_.clear();
        }
    }
    map_no_++;
    state_ = State::NotInit;
    have_last_ = have_vel_ = have_init_ref_ = false;
    ref_kf_ = nullptr;
    last_kf_ = nullptr;
    local_kfs_.clear();
    local_mps_.clear();
    recent_mps_.clear();
    cands_.clear();
    svo_anchor_valid_ = false;
    svo_bridge_streak_ = 0;
    lost_count_ = 0;
    n_suspect_ = 0;
    vi_done_ = false;
    vi_prov_ = false;
    vi_check_after_t_ = 0;
    zupt_since_ = -1, zupt_still_ = false;
    fr_ok_ = pred_ok_ = false;
    vi_prev_check_ = 0;
    vi_last_check_ = 0;
    // init.reuse_s: the recent keyframe frames (and this one, which was extracted) restart the
    // initialization at once; a reference too far away fails its match count and restarts as usual
    init_buf_.clear();
    init_disp_.clear();
    sfm_clear();
    if (p_.init_multi > 0 && p_.init_reuse_s > 0 && !recent_kff_.empty()) {
        if (cur_.f && cur_.t > recent_kff_.back().t) {
            Frame f;
            f.id = cur_.id, f.t = cur_.t, f.f = cur_.f;
            recent_kff_.push_back(f);
        }
        while (!recent_kff_.empty() && (recent_kff_.front().t < cur_.t - p_.init_reuse_s || (int)recent_kff_.front().f->size() <= p_.init_min_kps))
            recent_kff_.pop_front();
        if (!recent_kff_.empty()) {
            init_ref_ = recent_kff_.front(), have_init_ref_ = true;
            for (size_t i = 1; i < recent_kff_.size(); i++) {
                init_buf_.push_back(recent_kff_[i]);
                init_disp_.push_back(0.0);
            }
            out_->event("init reuse at %.6f: reference %.6f, %zu candidates\n", cur_.t, init_ref_.t, init_buf_.size());
        }
    }
    recent_kff_.clear();
    std::memset(dyn_grid_, 0, sizeof dyn_grid_);
    last_ = Frame();
    klt_pts_.clear(), klt_mps_.clear(), klt_kpu_.clear(), klt_pyr_.clear(), klt_own_pyr_.clear(), klt_cur_own_pyr_.clear(), klt_img_.release();
}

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
    if (!check && (int)all.size() < p_.vi_min_kfs) return;
    if (!check && !p_.vi_init_excite && t_now - all.front()->t < p_.vi_init_s) return;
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
    }
    if ((int)kfs.size() < p_.vi_min_kfs) return;
    const double eff_span = kfs.back()->t - kfs.front()->t;
    if (!check && p_.vi_init_guard && eff_span < p_.vi_init_s) return;
    double ex_acc = 0.0, ex_par = 0.0;
    if (!check && p_.vi_init_excite) {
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
    bool used_static = false;
    if (!check && p_.vi_static && vi_static_end_ - vi_static_ref_ >= p_.vi_static_min_s && std::abs(all.front()->t - vi_static_ref_) < 1e-6) {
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
    if (!check && p_.wheel_enable && p_.wheel_init && has_wheel_) {
        std::lock_guard<std::mutex> olk(imu_mtx_);  // the foreground appends odom_buf_
        const double t0_w = kfs.front()->t, t1_w = kfs.back()->t;
        const Vec3 p_bc = T_bi_.R * cam_.T_bc.t + T_bi_.t;  // camera position in base_link
        double l_wheel = 0.0;
        for (size_t i = 1; i < odom_buf_.size(); i++) {
            const double ta = std::max(t0_w, odom_buf_[i - 1].t), tb = std::min(t1_w, odom_buf_[i].t);
            if (tb <= ta || tb - ta > 0.3) continue;
            const double vx = 0.5 * (odom_buf_[i - 1].vx + odom_buf_[i].vx);
            const double wz = 0.5 * (odom_buf_[i - 1].wz + odom_buf_[i].wz);
            const Vec3 vc(wheel_scale_ * vx - wz * p_bc.y(), wz * p_bc.x(), 0.0);
            l_wheel += vc.norm() * (tb - ta);
        }
        double l_vis = 0.0;
        for (size_t i = 1; i < kfs.size(); i++)
            l_vis += (kfs[i]->T_cw.center() - kfs[i - 1]->T_cw.center()).norm();
        if (l_wheel >= 0.25 && l_vis > 1e-4) {
            o.scale_known = true;
            o.scale0 = l_wheel / l_vis;
        }
    }
    if (!check && p_.vi_init_guard && !used_static && !o.scale_known && kfs.size() >= 2 &&
        (kfs[1]->t - kfs[0]->t > 1.0) && (kfs.back()->t - kfs[1]->t < std::min(p_.vi_init_s, 2.0)))
        return;
    const std::vector<ImuSample> imu = vi_imu_to(t_now);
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
        vi_last_check_ = r.status == 0 && dg < p_.vi_realign_grav ? r.scale : 0;
        if (p_.vi_gate) {
            // results/M3/vi_init.md (3c): the check scale follows the GT local scale (|log| p90 5 %),
            // its gravity does not (low excitation trades it against b_a), so gravity only screens
            char why[96] = "";
            if (r.status == -5 && vi_prev_check_ > 0)
                std::snprintf(why, sizeof why, "vi scale non-positive");
            else if (r.status == 0 && dg < p_.vi_gate_grav) {
                if (vi_prev_check_ > 0 && std::abs(std::log(r.scale / vi_prev_check_)) > p_.vi_gate_jump)
                    std::snprintf(why, sizeof why, "vi scale jump %.3f -> %.3f", vi_prev_check_, r.scale);
                else if (p_.health_scale_hard > 0 && std::abs(std::log(r.scale)) > p_.health_scale_hard)
                    std::snprintf(why, sizeof why, "health scale drift %.3f", r.scale);
                vi_prev_check_ = r.scale;
            } else if (p_.health_scale_hard > 0 && r.status == 0 && vi_prev_check_ > 0 &&
                       std::abs(std::log(r.scale / vi_prev_check_)) > p_.health_scale_hard) {
                std::snprintf(why, sizeof why, "health hard scale jump %.3f -> %.3f", vi_prev_check_, r.scale);
            }
            if (why[0]) vi_reset_ = why;
        }
        if (p_.vi_realign && vi_reset_.empty() && vi_last_check_ > 0 && prev_raw > 0 &&
            std::abs(std::log(vi_last_check_ / prev_raw)) < p_.vi_realign_agree && std::abs(std::log(r.scale)) > p_.vi_realign_min) {
            if (p_.vi_realign_keep_g) {
                // the check's scale follows the GT local scale, its gravity does not (3c): the
                // re-alignment keeps the current world gravity (+z) and solves velocities and scale
                ViInitOptions og = o;
                og.g_known = true, og.G_known = Vec3::UnitZ();
                const ViInitResult rg = vi_init_align(in, cam_.T_bc, imu, og);
                out_->event("vi realign keep gravity: status %d, scale %.4f (check %.4f)\n", rg.status, rg.scale, r.scale);
                // 2: the gravity-fixed scale must agree with the check scale (vi.realign_agree)
                const bool agree = p_.vi_realign_keep_g < 2 || (rg.scale > 0 && std::abs(std::log(rg.scale / r.scale)) < p_.vi_realign_agree);
                if (rg.status == 0 && agree) vi_apply(rg, kfs, "vi realign");
            } else
                vi_apply(r, kfs, "vi realign");
            vi_last_check_ = 0, vi_prev_check_ = 0;  // later checks are in the new frame
        }
        return;
    }
    out_->event("vi init try at %.6f: status %d, %zu keyframes over %.1f s, scale %.4f, g ratio %.3f, bg %.4f %.4f %.4f, rot rms %.3f deg, cond %.3g, scale sig %.4f%s\n",
                t_now, r.status, kfs.size(), kfs.back()->t - kfs.front()->t, r.scale, r.g_ratio, r.bg.x(), r.bg.y(), r.bg.z(), r.rot_rms_deg, r.cond,
                r.scale > 0 ? r.scale_sig / r.scale : -1.0,
                p_.vi_static ? (std::string(used_static ? ", static used " : ", static not used ") + std::to_string(vi_static_end_ - vi_static_ref_).substr(0, 4) + " s from " + std::to_string(vi_static_ref_ - all.front()->t).substr(0, 5)).c_str() : "");
    if (r.status != 0) return;
    if (p_.vi_init_excite && !used_static && !o.scale_known && r.rot_rms_deg > 1.0) {
        out_->event("vi init rejected at %.6f: acc std %.3f m/s2, parallax %.2f deg, cond %.3g, rot_rms %.3f deg\n",
                    t_now, ex_acc, ex_par, r.cond, r.rot_rms_deg);
        return;
    }
    // self-consistency: the window without its newest keyframe must give the same scale; a weakly
    // excited window lets the scale move freely with one keyframe more or less
    if (p_.vi_init_excite && p_.vi_init_agree > 0 && !o.scale_known) {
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
std::vector<ImuSample> System::vi_imu_to(double t) const
{
    std::vector<ImuSample> v;
    {
        std::lock_guard<std::mutex> ilk(imu_mtx_);
        v.assign(vi_imu_.begin(), vi_imu_.end());
    }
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
    const PosePrior *pr = vi_prior();
    if (!pr || p_.track_vi_prior_weak <= 0) return optimize_pose(cur_, cam_, pyr_, 5.991, pr, p_.track_pose_passes);
    const SE3 T0 = cur_.T_cw;
    const int inl = optimize_pose(cur_, cam_, pyr_, 5.991, nullptr, p_.track_pose_passes);
    if (inl >= p_.track_vi_prior_weak) return inl;
    cur_.T_cw = T0;
    n_prior_used_++;
    return optimize_pose(cur_, cam_, pyr_, 5.991, pr, p_.track_pose_passes);
}

// track.vi_pred (M3 5b): body pose at the current frame from the last frame's IMU state,
// R_j = R_i dR, p_j = p_i + v_i dt + G dt^2 / 2 + R_i dp (G = (0, 0, -9.81), aligned metric world)
void System::vi_frame_predict()
{
    pred_ok_ = false;
    const bool need_pred = p_.track_vi_pred || p_.track_vi_coast_s > 0 || p_.track_vi_motion_map;
    if (!need_pred || !vi_done_fg() || !fr_ok_) return;
    const double dt = cur_.t - fr_t_;
    if (dt <= 0 || dt > p_.vi_ba_max_dt) return;
    const std::vector<ImuSample> imu = vi_imu_to(cur_.t);
    if (!preintegrate(imu, fr_t_, cur_.t, fr_ba_, fr_bg_, imu_noise_default(), &pred_pre_)) return;
    const Vec3 G(0, 0, -9.81);
    const SE3 T_wb(fr_Rwb_ * pred_pre_.dR, fr_p_ + fr_v_ * dt + 0.5 * G * dt * dt + fr_Rwb_ * pred_pre_.dp);
    pred_prior_.T_cw = (T_wb * cam_.T_bc).inv();
    pred_prior_.sigma_r = p_.track_vi_prior_r * M_PI / 180.0;
    pred_prior_.sigma_p = p_.track_vi_prior_p;
    pred_ok_ = true;
}

// the frame state follows the tracked pose; the velocity is carried by the IMU from the last
// keyframe state (a new VI keyframe resets it to its BA / propagated estimate)
void System::vi_frame_update(bool from_kf, const KeyFrame *kf)
{
    if (!p_.track_vi_pred && p_.track_vi_coast_s <= 0 && !p_.track_vi_motion_map) return;
    if (from_kf) {
        if (!vi_done_ || !kf || kf->bad || !kf->has_imu) return;
        const SE3 T_wb = kf->T_cw.inv() * cam_.T_bc.inv();
        fr_Rwb_ = T_wb.R, fr_p_ = T_wb.t, fr_v_ = kf->v, fr_ba_ = kf->ba, fr_bg_ = kf->bg, fr_t_ = kf->t;
        fr_ok_ = fr_v_.allFinite();
        return;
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
    if (!prev || prev->bad || !prev->has_imu || kf->t - prev->t > p_.vi_ba_max_dt) return;
    const std::vector<ImuSample> imu = vi_imu_to(kf->t);
    ImuPreint pre;
    if (!preintegrate(imu, prev->t, kf->t, prev->ba, prev->bg, imu_noise_default(), &pre)) return;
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
    if (!bg_ctx_) fr_ok_ = false;  // track.vi_pred: the frame state is set again from the next VI keyframe
    const double s = r.scale;
    const Mat3 Rg = r.R_gw;
    auto pose = [&](SE3 &T) { T = SE3(T.R * Rg.transpose(), s * T.t); };
    for (KeyFrame *k : map_.keyframes()) pose(k->T_cw);
    for (MapPoint *p : map_.points()) {
        p->X = p->bearing_only ? Vec3((Rg * p->X).normalized()) : Vec3(s * (Rg * p->X));
        p->normal = Rg * p->normal;
        if (!p->bearing_only) p->min_dist *= s, p->max_dist *= s;
        for (auto &d : p->descs) d.n = Rg * d.n, d.dist = p->bearing_only ? 1.0 : d.dist * s;
    }
    for (auto &c : cands_) {
        c.X = s * (Rg * c.X);
        c.normal = Rg * c.normal;
        c.min_dist *= s;
        c.max_dist *= s;
    }
    for (KeyFrame *k : map_.keyframes())
        if (k->has_imu) k->v = s * (Rg * k->v);  // re-alignment: keyframes outside the window
    for (size_t i = 0; i < kfs.size(); i++) {
        kfs[i]->has_imu = true;
        kfs[i]->v = Rg * r.v[i];
        kfs[i]->bg = r.bg, kfs[i]->ba = r.ba;
    }
    if (bg_ctx_) {
        // the foreground's frames follow at the hand-over
        bg_frame_s_ *= s;
        bg_frame_R_ = Rg * bg_frame_R_;
        bg_frame_change_ = true;
    } else {
        pose(cur_.T_cw);
        pose(last_.T_cw);
        vel_.t *= s;  // relative motion: rotation unchanged
        gb_R_wb_ = Rg * gb_R_wb_;
    }
    const double t_now = bg_ctx_ ? bg_kf_t_ : cur_.t;
    vi_done_ = true;
    vi_next_check_ = t_now + p_.vi_check_s;
    if (std::string(what) == "vi init" && prev_map_.n_keyframes() > 0) discard_prev_map();
    if (p_.loop_enable) loop_init_from_map();
    if (bg_ctx_) {
        // eval cuts at "frame change at": stamped by the hand-over, where the output changes frame
        bg_frame_what_ = what;
        out_->event("backend %s at %.6f: scale %.4f, %zu keyframes (pending hand-over)\n", what, t_now, s, kfs.size());
    } else {
        out_->event("frame change at %.6f: %s, scale %.4f, %zu keyframes\n", t_now, what, s, kfs.size());
    }
}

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
    } else if (!imu_buf_.empty()) {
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

System::~System() { stop_bg(); }

void System::run_kf_backend(KeyFrame *kf)
{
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
    if (p_.submap_max_count > 0 && p_.submap_merge && vi_done_ && vi_reset_.empty() && !kf->bad && !submaps_.empty())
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

void System::finish()
{
    stop_bg();
    if (!p_.map_save.empty()) {
        const Map *m = &map_;
        MapMeta meta;
        meta.vi_done = vi_done_;
        const auto kfs = map_.keyframes();
        for (auto it = kfs.rbegin(); it != kfs.rend(); ++it) {
            if (!(*it)->has_imu) continue;
            meta.has_bias = true;
            meta.ba = (*it)->ba;
            meta.bg = (*it)->bg;
            break;
        }
        if ((int)map_.n_keyframes() < p_.reloc_prev_min_kfs && (int)prev_map_.n_keyframes() >= p_.reloc_prev_min_kfs &&
            (!p_.vi_init || prev_vi_done_)) {
            m = &prev_map_;
            meta.vi_done = prev_vi_done_;
            meta.has_bias = prev_has_bias_;
            meta.ba = prev_ba_;
            meta.bg = prev_bg_;
        }
        std::string merr;
        if (m->save(p_.map_save, meta, &merr))
            out_->event("map saved to %s (%zu kfs, %zu pts, vi=%d)\n", p_.map_save.c_str(), m->n_keyframes(),
                        m->points().size(), (int)meta.vi_done);
        else
            out_->event("map save failed (%s): %s\n", p_.map_save.c_str(), merr.c_str());
    }
    for (auto &sm : submaps_) discard_submap(sm.get());
    submaps_.clear();
    discard_prev_map();
    dump_keyframes();
    dump_points();
    dump_map();
    if (p_.reloc_prev > 0 || p_.submap_max_count > 0) out_->event("reloc prev: %d restored (%d tries)\n", n_prev_reloc_, n_prev_reloc_tries_);
    if (p_.submap_max_count > 0) out_->event("submap: %d merged\n", n_submap_merges_);
    if (p_.track_coast_output) out_->event("coast output: %d frames\n", n_coast_out_);
    if (n_health_resets_ > 0) out_->event("health gate resets: %d\n", n_health_resets_);
    if (p_.reloc_lost) out_->event("reloc lost: %d recovered\n", n_lost_reloc_);
    if (p_.loop_enable)
        out_->event("loop: %d accepted (%d pnp_ok / %d tries, reject rival=%d yaw=%d spread=%d)\n",
                    n_loop_accepted_, n_loop_pnp_ok_, n_loop_tries_, n_loop_reject_rival_,
                    n_loop_reject_yaw_, n_loop_reject_spread_);
    if (p_.track_vi_coast_s > 0) out_->event("vi coast recovered %d lost frames\n", n_coast_rec_);
    if (p_.sys_async)
        out_->event("async: %d launched, %d handed over, %d waits (%.1f ms), %d deferred frames (sim %.1f ms)\n", n_bg_launch_,
                    n_bg_handover_, n_bg_wait_, bg_wait_ms_, n_bg_defer_, p_.sys_async_sim_ms);
    if (p_.track_vi_prior_weak > 0) out_->event("vi prior used on %d weak pose solves\n", n_prior_used_);
    if (p_.wheel_enable && has_wheel_)
        out_->event("wheel: %d used, %d slip-rejected, final scale %.4f\n", n_wheel_used_, n_wheel_slip_, wheel_scale_);
    if (n_cell_culled_ > 0) out_->event("area kf budget: %d culled (cell %.2fm x %.0fdeg, max %d)\n", n_cell_culled_, p_.kf_cell_m, p_.kf_cell_yaw_deg, p_.kf_cell_max);
    if (p_.tri_bearing_only) out_->event("bearing-only: %d created, %d promoted\n", n_bo_created_, n_bo_promoted_);
    if (p_.map_two_tier)
        out_->event("two-tier: %d created, %d promoted (%.1f%%), %d dropped, total_alloc_mps %zu\n",
                    n_tier_created_, n_tier_promoted_,
                    n_tier_created_ > 0 ? 100.0 * n_tier_promoted_ / n_tier_created_ : 0.0,
                    n_tier_dropped_, map_.total_allocated_points());
    if (p_.track_svo_align > 0)
        out_->event("svo align: %d tries, %d feat_rec, %d bridged\n", n_svo_tries_, n_svo_feat_rec_, n_svo_bridged_);
    out_->event("finish: %zu keyframes, %zu points\n", map_.n_keyframes(), map_.points().size());
}

}  // namespace ls
