// M8 sparse stereo (stereo.enable): keypoint depth from the right image on keyframe frames.
//
// Every frame that extracts keypoints (klt != 2) tracks them left -> right with the own pyramidal
// KLT kernel (klt.photo: mean_norm absorbs the exposure difference of the two cameras) and a
// right -> left check, undistorts the right point with the cam1 model and triangulates the two
// rays with the full extrinsics (no rectification). Accepted keypoints get Features::depth (left
// camera z) and Features::kpr (the right observation mapped onto the cam0 pinhole), the common
// depth interface: the map starts metric from one keyframe, keyframes create points from depth,
// and the own-kernel local BA and pose-only add a right-camera residual (stereo.ba).
#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

#include "kernel/klt_kernel.h"

namespace ls {

void System::set_stereo_camera(const Camera &cam1)
{
    if (!p_.stereo) return;
    cam1_.init(cam1, p_.cam_kernel, p_.cam_kb4_lut, p_.cam_kb4_max_r, p_.cam_kb4_max_fov_deg,
               p_.cam_kb4_spherical_residual);
    T_rl_ = cam1_.T_bc.inv() * cam_.T_bc;
    stereo_b_ = T_rl_.t.norm();
    stereo_on_ = stereo_b_ > 1e-3;
    set_stereo(stereo_on_ && p_.stereo_ba, T_rl_);
    if (out_)
        out_->event("stereo: baseline %.4f m, max depth %.2f m, ba %d\n", stereo_b_, p_.stereo_max_depth_b * stereo_b_, (int)p_.stereo_ba);
}

void System::set_right(const cv::Mat &img1)
{
    if (!stereo_on_) return;
    if (img1.empty() || p_.img_eq == 0 || img1.type() != CV_8UC1) {
        right_img_ = img1;
        return;
    }
    cv::Mat out(img1.size(), CV_8UC1);
    if (p_.img_eq == 1) {
        cv::equalizeHist(img1, out);
    } else {  // the left image's current LUT
        for (int y = 0; y < img1.rows; y++) {
            const uint8_t *s = img1.ptr<uint8_t>(y);
            uint8_t *d = out.ptr<uint8_t>(y);
            for (int x = 0; x < img1.cols; x++) d[x] = eq_lut_[s[x]];
        }
    }
    right_img_ = out;
}

void System::stereo_depth(Features *f, const cv::Mat &left)
{
    const auto t0 = std::chrono::steady_clock::now();
    struct Done {
        Output *o;
        std::chrono::steady_clock::time_point t;
        ~Done() { o->value("stereo_ms", ms_since(t)); }
    } done{out_, t0};
    const int n = (int)f->size();
    f->depth.assign(n, 0.0f);
    f->kpr.assign(n, Vec2::Zero());
    if (n == 0 || right_img_.empty() || right_img_.size() != left.size()) return;
    // initial guess: zero disparity (far points), the pyramid reaches near ones
    const bool count_ops = (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c");
    const int ml = std::min(p_.stereo_levels - 1, kern::kKltMaxLevels - 1);
    kern::klt_build_pyr(left.data, left.cols, left.rows, (int)left.step, ml, &st_pyr_l_, count_ops);
    kern::klt_build_pyr(right_img_.data, right_img_.cols, right_img_.rows, (int)right_img_.step, ml, &st_pyr_r_, count_ops);
    kern::KltOptions ko;
    ko.win = p_.stereo_win;
    ko.max_level = ml;
    ko.max_iters = 30;
    ko.count_ops = count_ops;
    if (p_.klt_photo == "mean_norm") ko.photo = kern::KltPhoto::MeanNorm;
    else if (p_.klt_photo == "affine") ko.photo = kern::KltPhoto::Affine;
    std::vector<kern::KltPt> pl(n), pr(n);
    for (int i = 0; i < n; i++) pl[i] = pr[i] = {f->kps[i].pt.x, f->kps[i].pt.y};
    std::vector<uint8_t> st(n, 0);
    kern::klt_track_fb(st_pyr_l_, st_pyr_r_, pl.data(), pr.data(), st.data(), n, false, ko, (float)p_.stereo_fb_px);
    std::vector<int> ids;
    std::vector<cv::KeyPoint> kr;
    for (int i = 0; i < n; i++) {
        if (!st[i]) continue;
        if (pr[i].x < 0 || pr[i].y < 0 || pr[i].x >= cam1_.width || pr[i].y >= cam1_.height) continue;
        ids.push_back(i);
        kr.emplace_back(cv::Point2f(pr[i].x, pr[i].y), 1.0f, -1.0f, 0.0f, f->kps[i].octave);
    }
    const std::vector<Vec2> ru = cam1_.undistort(kr);
    const double zmax = p_.stereo_max_depth_b * stereo_b_;
    const SE3 I;
    int n_ok = 0;
    for (size_t k = 0; k < ids.size(); k++) {
        const int i = ids[k];
        const Vec2 x1 = cam_.normalize(f->kpu[i]), x2 = cam1_.normalize(ru[k]);
        Vec3 X;
        if (!triangulate(x1, I, x2, T_rl_, &X)) continue;
        if (!(X.z() >= p_.stereo_min_depth && X.z() <= zmax)) continue;
        const Vec3 Xr = T_rl_ * X;
        if (Xr.z() <= 0) continue;
        const int oc = f->kps[i].octave;
        if ((cam_.project(X) - f->kpu[i]).squaredNorm() * pyr_.inv_s2[oc] > 5.991) continue;
        if ((cam1_.project(Xr) - ru[k]).squaredNorm() * pyr_.inv_s2[oc] > 5.991) continue;
        f->depth[i] = (float)X.z();
        f->kpr[i] = Vec2(cam_.fx * x2.x() + cam_.cx, cam_.fy * x2.y() + cam_.cy);
        n_ok++;
    }
    out_->value("n_stereo", n_ok);
}

int System::create_stereo_points(KeyFrame *kf)
{
    if (!stereo_on_ || kf->f->depth.empty()) return 0;
    std::vector<std::pair<float, int>> cand;
    for (int i = 0; i < (int)kf->f->size(); i++) {
        if (!kf->f->has_depth(i) || (kf->mps[i] && !kf->mps[i]->bad)) continue;
        if (p_.track_dyn_mask && dyn_grid_[dyn_cell(kf->f->kps[i].pt)] > 0) continue;
        cand.push_back({kf->f->depth[i], i});
    }
    std::sort(cand.begin(), cand.end());
    if (p_.stereo_new_max > 0 && (int)cand.size() > p_.stereo_new_max) cand.resize(p_.stereo_new_max);
    const SE3 T_wc = kf->T_cw.inv();
    const double floor_hc = (vi_done_ && p_.floor_filter) ? effective_floor_height() : 0.0;
    int n_created = 0;
    for (const auto &c : cand) {
        const int i = c.second;
        const Vec2 x = cam_.normalize(kf->f->kpu[i]);
        const Vec3 X = T_wc * Vec3(Vec3(x.x(), x.y(), 1.0) * (double)c.first);
        if (floor_hc > 0.0 && is_below_floor(X, T_wc.t, floor_hc)) continue;
        MapPoint *mp = map_.new_point(X, kf);
        map_.add_obs(mp, kf, i);
        map_.add_descriptor(mp, kf, i, pyr_);
        map_.update_normal_depth(mp, pyr_);
        recent_mps_.push_back(mp);
        n_created++;
    }
    return n_created;
}

void System::initialize_stereo()
{
    const Features &cf = *cur_.f;
    int n = 0;
    for (int i = 0; i < (int)cf.size(); i++) n += cf.has_depth(i);
    if (n < p_.stereo_init_min) return;
    KeyFrame *k0 = map_.new_keyframe();
    k0->frame_id = cur_.id, k0->t = cur_.t, k0->T_cw = SE3(), k0->f = cur_.f, k0->mps.assign(cf.size(), nullptr);
    const int n_pts = create_stereo_points(k0);
    map_.update_covis(k0);
    cur_.T_cw = SE3();
    for (int j = 0; j < (int)cf.size(); j++) cur_.mps[j] = k0->mps[j];
    cur_.ref = k0;
    ref_kf_ = k0;
    last_kf_ = k0;
    last_kf_frame_ = cur_.id;
    local_kfs_ = {k0};
    init_buf_.clear();
    state_ = State::Ok;
    have_vel_ = false;
    have_init_ref_ = false;
    out_->event("stereo init at %.6f: %d keypoints with depth of %zu, %d points, median depth %.3f\n", cur_.t, n, cf.size(), n_pts,
                k0->median_depth());
}

namespace {
// 3-point Kabsch (rigid SE3) mapping world Xw -> camera Xc
bool kabsch_3pt(const Vec3 Xw[3], const Vec3 Xc[3], SE3 *T_cw)
{
    const Vec3 mw = (Xw[0] + Xw[1] + Xw[2]) / 3.0;
    const Vec3 mc = (Xc[0] + Xc[1] + Xc[2]) / 3.0;
    Mat3 H = Mat3::Zero();
    for (int i = 0; i < 3; i++) H += (Xc[i] - mc) * (Xw[i] - mw).transpose();
    Eigen::JacobiSVD<Mat3> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3 R = svd.matrixU() * svd.matrixV().transpose();
    if (R.determinant() < 0.0) {
        Mat3 U = svd.matrixU();
        U.col(2) *= -1.0;
        R = U * svd.matrixV().transpose();
    }
    const Vec3 t = mc - R * mw;
    if (!R.allFinite() || !t.allFinite()) return false;
    *T_cw = SE3(R, t);
    return true;
}
}  // namespace

bool System::stereo_klt_gate(const SE3 &Tp, SE3 *T_out)
{
    if (!stereo_on_ || p_.stereo_klt_gate <= 0 || right_img_.empty() || !cur_.f) return false;
    const Features &cf = *cur_.f;
    const int n = (int)cur_.mps.size();
    std::vector<int> valid, suspect;
    valid.reserve(n);
    const double th2 = p_.stereo_klt_gate_px * p_.stereo_klt_gate_px;
    for (int i = 0; i < n; i++) {
        MapPoint *mp = cur_.mps[i];
        if (!mp || mp->bad || mp->bearing_only) continue;
        valid.push_back(i);
        const Vec3 Xc = Tp * mp->X;
        if (Xc.z() <= 1e-3 || (cam_.project(Xc) - cf.kpu[i]).squaredNorm() > th2) suspect.push_back(i);
    }
    if (suspect.empty() || valid.size() < 6) return false;

    const bool majority_bad = (int)suspect.size() * 5 >= (int)valid.size() * 2 && (int)valid.size() >= 10;
    std::vector<int> check_ids;
    if (majority_bad) {
        // Predicted pose Tp itself is likely off (e.g. frame drop): sample up to 120 points for 3D-3D RANSAC
        const int step = std::max(1, (int)valid.size() / 120);
        for (size_t k = 0; k < valid.size(); k += step) check_ids.push_back(valid[k]);
    } else {
        check_ids = suspect;
    }

    const int m = (int)check_ids.size();
    n_st_gate_checked_ += m;
    const bool count_ops = (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c");
    const int ml = std::min(p_.stereo_levels - 1, kern::kKltMaxLevels - 1);
    const kern::KltPyr *pl_pyr = &klt_cur_own_pyr_;
    if (p_.klt_kernel != "own" || klt_cur_own_pyr_.empty()) {
        kern::klt_build_pyr(klt_cur_img_.data, klt_cur_img_.cols, klt_cur_img_.rows, (int)klt_cur_img_.step, ml, &st_pyr_l_, count_ops);
        pl_pyr = &st_pyr_l_;
    }
    kern::klt_build_pyr(right_img_.data, right_img_.cols, right_img_.rows, (int)right_img_.step, ml, &st_pyr_r_, count_ops);

    kern::KltOptions ko;
    ko.win = p_.stereo_win;
    ko.max_level = ml;
    ko.max_iters = 20;
    ko.count_ops = count_ops;
    if (p_.klt_photo == "mean_norm") ko.photo = kern::KltPhoto::MeanNorm;
    else if (p_.klt_photo == "affine") ko.photo = kern::KltPhoto::Affine;

    std::vector<kern::KltPt> pl(m), pr(m);
    for (int k = 0; k < m; k++) {
        const int i = check_ids[k];
        pl[k] = {cf.kps[i].pt.x, cf.kps[i].pt.y};
        pr[k] = pl[k];
        if (!majority_bad) {
            const Vec3 Xr = T_rl_ * (Tp * cur_.mps[i]->X);
            if (Xr.z() > 1e-3) {
                const Vec2 ur = cam1_.project_distorted(Xr);
                if (ur.x() >= 0 && ur.y() >= 0 && ur.x() < cam1_.width && ur.y() < cam1_.height)
                    pr[k] = {(float)ur.x(), (float)ur.y()};
            }
        }
    }
    std::vector<uint8_t> st(m, 0);
    kern::klt_track_fb(*pl_pyr, st_pyr_r_, pl.data(), pr.data(), st.data(), m, !majority_bad, ko, (float)p_.stereo_fb_px);

    std::vector<int> matched_k;
    std::vector<cv::KeyPoint> kr;
    for (int k = 0; k < m; k++) {
        if (!st[k]) continue;
        if (pr[k].x < 0 || pr[k].y < 0 || pr[k].x >= cam1_.width || pr[k].y >= cam1_.height) continue;
        matched_k.push_back(k);
        kr.emplace_back(cv::Point2f(pr[k].x, pr[k].y), 1.0f, -1.0f, 0.0f, 0);
    }
    const std::vector<Vec2> ru = cam1_.undistort(kr);
    const double zmax = p_.stereo_max_depth_b * stereo_b_;
    const SE3 I;
    std::vector<Vec3> Xc_st(m, Vec3::Zero());
    std::vector<uint8_t> has_st(m, 0);
    for (size_t j = 0; j < matched_k.size(); j++) {
        const int k = matched_k[j];
        const int i = check_ids[k];
        const Vec2 x1 = cam_.normalize(cf.kpu[i]), x2 = cam1_.normalize(ru[j]);
        Vec3 X;
        if (!triangulate(x1, I, x2, T_rl_, &X)) continue;
        if (!(X.z() >= p_.stereo_min_depth && X.z() <= zmax)) continue;
        const Vec3 Xr = T_rl_ * X;
        if (Xr.z() <= 0) continue;
        if ((cam_.project(X) - cf.kpu[i]).squaredNorm() > 5.991) continue;
        if ((cam1_.project(Xr) - ru[j]).squaredNorm() > 5.991) continue;
        Xc_st[k] = X;
        has_st[k] = 1;
    }

    if (!majority_bad) {
        // Case A: minority suspects -> filter out points whose stereo inverse depth disagrees with Tp
        for (int k = 0; k < m; k++) {
            const int i = check_ids[k];
            const Vec3 Xp = Tp * cur_.mps[i]->X;
            bool drop = false;
            if (has_st[k] && Xp.z() > 1e-3) {
                const double rel_id = std::abs(1.0 / Xc_st[k].z() - 1.0 / Xp.z()) * Xp.z();
                if (rel_id > p_.stereo_klt_gate_id) drop = true;
            } else if (!has_st[k] && Xp.z() > p_.stereo_min_depth && Xp.z() < 0.5 * zmax) {
                // Near/mid suspect point that also failed stereo epipolar check -> likely occlusion/mismatch
                drop = true;
            }
            if (drop) {
                cur_.mps[i] = nullptr;
                n_st_gate_dropped_++;
            }
        }
        return false;
    }

    // Case B: majority disagree with Tp -> 3D-3D Kabsch RANSAC to recover T_cw
    std::vector<int> r_idx;
    for (int k = 0; k < m; k++)
        if (has_st[k]) r_idx.push_back(k);
    if ((int)r_idx.size() < 6) return false;

    auto count_inl = [&](const SE3 &T) {
        int cnt = 0;
        for (int i : valid) {
            const Vec3 Xc = T * cur_.mps[i]->X;
            if (Xc.z() > 1e-3 && (cam_.project(Xc) - cf.kpu[i]).squaredNorm() <= 16.0) cnt++;
        }
        return cnt;
    };

    const int tp_inl = count_inl(Tp);
    int best_inl = tp_inl;
    SE3 best_T = Tp;
    uint64_t rng = (uint64_t)cur_.id * 6364136223846793005ULL + 1442695040888963407ULL;
    auto next_u = [&]() -> int {
        rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
        return (int)((rng >> 33) % r_idx.size());
    };
    const int n_iters = 40;
    for (int it = 0; it < n_iters; it++) {
        const int a = next_u(), b = next_u(), c = next_u();
        if (a == b || b == c || a == c) continue;
        const int ka = r_idx[a], kb = r_idx[b], kc = r_idx[c];
        Vec3 Xw3[3] = {cur_.mps[check_ids[ka]]->X, cur_.mps[check_ids[kb]]->X, cur_.mps[check_ids[kc]]->X};
        Vec3 Xc3[3] = {Xc_st[ka], Xc_st[kb], Xc_st[kc]};
        SE3 Tc;
        if (!kabsch_3pt(Xw3, Xc3, &Tc)) continue;
        const int inl = count_inl(Tc);
        if (inl > best_inl) best_inl = inl, best_T = Tc;
    }
    if (best_inl > tp_inl + 5 && best_inl >= 10) {
        *T_out = best_T;
        n_st_gate_ransac_++;
        return true;
    }
    return false;
}

}  // namespace ls
