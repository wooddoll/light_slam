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
    cam1_.init(cam1, p_.cam_kernel, p_.cam_kb4_lut);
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
    for (const auto &c : cand) {
        const int i = c.second;
        const Vec2 x = cam_.normalize(kf->f->kpu[i]);
        const Vec3 X = T_wc * Vec3(Vec3(x.x(), x.y(), 1.0) * (double)c.first);
        MapPoint *mp = map_.new_point(X, kf);
        map_.add_obs(mp, kf, i);
        map_.add_descriptor(mp, kf, i, pyr_);
        map_.update_normal_depth(mp, pyr_);
        recent_mps_.push_back(mp);
    }
    return (int)cand.size();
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

}  // namespace ls
