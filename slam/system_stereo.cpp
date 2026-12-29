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
#include "kernel/opcount.h"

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
    set_stereo_ba_max_depth(p_.stereo_ba_max_depth_b > 0.0 ? p_.stereo_ba_max_depth_b * stereo_b_ : 0.0);
    set_stereo_ba_weight_depth(p_.stereo_ba_weight_depth_b > 0.0 ? p_.stereo_ba_weight_depth_b * stereo_b_ : 0.0);
    epi_ox_ = 0.0f;
    epi_oy_ = 0.0f;
    epi_perp_ready_ = false;
    if (out_)
        out_->event("stereo: baseline %.4f m, max depth %.2f m, ba %d\n", stereo_b_, p_.stereo_max_depth_b * stereo_b_, (int)p_.stereo_ba);
}

void System::set_right(const cv::Mat &img1)
{
    if (!stereo_on_) return;
    st_pyr_r_frame_id_ = -1;
    st_pyr_r_levels_ = -1;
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

namespace {
// Sample win x win zero-mean normalized patch at (cx, cy) via bilinear interpolation.
// Returns false if out of bounds or variance too low (flat/dark region).
inline bool sample_zncc_patch(const kern::KltLevel &im, float cx, float cy, int half, float *out, float *inv_norm, float min_var)
{
    const float margin = (float)half + 0.001f;
    if (cx < margin || cy < margin || cx >= (float)(im.w - 1) - margin || cy >= (float)(im.h - 1) - margin) return false;
    const int side = 2 * half + 1;
    const int np = side * side;
    const int ix = (int)std::floor(cx);
    const int iy = (int)std::floor(cy);
    const float ax = cx - (float)ix;
    const float ay = cy - (float)iy;
    const float w00 = (1.0f - ax) * (1.0f - ay);
    const float w10 = ax * (1.0f - ay);
    const float w01 = (1.0f - ax) * ay;
    const float w11 = ax * ay;
    float sum = 0.0f;
    int k = 0;
    for (int dy = -half; dy <= half; dy++) {
        const uint8_t *r0 = im.data + (size_t)(iy + dy) * im.stride + (ix - half);
        const uint8_t *r1 = r0 + im.stride;
        for (int x = 0; x < side; x++) {
            const float v = w00 * (float)r0[x] + w10 * (float)r0[x + 1] + w01 * (float)r1[x] + w11 * (float)r1[x + 1];
            out[k++] = v;
            sum += v;
        }
    }
    const float mean = sum / (float)np;
    float ss = 0.0f;
    for (int i = 0; i < np; i++) {
        const float d = out[i] - mean;
        out[i] = d;
        ss += d * d;
    }
    if (ss < min_var * (float)np) return false;
    *inv_norm = 1.0f / std::sqrt(ss);
    return true;
}

inline float eval_zncc_at(const kern::KltLevel &im, float cx, float cy, int half, const float *ref_norm, float min_var,
                          unsigned long long *ops)
{
    const float margin = (float)half + 0.001f;
    if (cx < margin || cy < margin || cx >= (float)(im.w - 1) - margin || cy >= (float)(im.h - 1) - margin) return -2.0f;
    const int side = 2 * half + 1;
    const int np = side * side;
    const int ix = (int)std::floor(cx);
    const int iy = (int)std::floor(cy);
    const float ax = cx - (float)ix;
    const float ay = cy - (float)iy;
    const float w00 = (1.0f - ax) * (1.0f - ay);
    const float w10 = ax * (1.0f - ay);
    const float w01 = (1.0f - ax) * ay;
    const float w11 = ax * ay;
    const float base = (float)im.data[(size_t)iy * im.stride + ix];
    float sum = 0.0f, sq = 0.0f, dot = 0.0f;
    int k = 0;
    // Shift by center pixel for float32 variance stability; sum(ref_norm) == 0 so dot is exact!
    for (int dy = -half; dy <= half; dy++) {
        const uint8_t *r0 = im.data + (size_t)(iy + dy) * im.stride + (ix - half);
        const uint8_t *r1 = r0 + im.stride;
        for (int x = 0; x < side; x++) {
            const float v = w00 * (float)r0[x] + w10 * (float)r0[x + 1] + w01 * (float)r1[x] + w11 * (float)r1[x + 1] - base;
            sum += v;
            sq += v * v;
            dot += v * ref_norm[k++];
        }
    }
    if (ops) *ops += (unsigned long long)np * 12ULL + 12ULL;
    const float ss = sq - (sum * sum) / (float)np;
    if (ss < min_var * (float)np) return -2.0f;
    return dot / std::sqrt(ss);
}

inline void eval_polyline(const Vec2 kn[4], float s, float *x, float *y)
{
    const float sc = std::max(0.0f, std::min(1.0f, s)) * 3.0f;
    const int seg = std::min(2, (int)sc);
    const float t = sc - (float)seg;
    *x = (float)((1.0 - t) * kn[seg].x() + t * kn[seg + 1].x());
    *y = (float)((1.0 - t) * kn[seg].y() + t * kn[seg + 1].y());
}

void epi_match_batch(const PinholeCamera &cam0, const PinholeCamera &cam1, const SE3 &T_rl, const kern::KltPyr &pl_pyr,
                     const kern::KltPyr &pr_pyr, const Features &f, const int *query_ids, int n_query, float ox, float oy,
                     int win_in, int epi_levels, double step_px, float min_var, float zncc_th, float margin_th, double rho_min,
                     double rho_max, int refine, unsigned long long *ops_ptr, std::vector<int> *out_ids,
                     std::vector<cv::KeyPoint> *out_kr, std::vector<Vec2> *out_tan)
{
    out_ids->clear();
    out_kr->clear();
    if (out_tan) out_tan->clear();
    const int win = std::max(5, std::min(9, win_in | 1));
    const int half = win / 2;
    const int np = win * win;
    const float min_var_r = std::min(min_var, 1.0f);  // right camera can be 0.4x darker (e.g. V2_03)
    const bool use_3lvl = (epi_levels >= 3 && pl_pyr.n_levels >= 3 && pr_pyr.n_levels >= 3);
    const kern::KltLevel L0 = pl_pyr.level(0), L1 = pl_pyr.level(1);
    const kern::KltLevel R0 = pr_pyr.level(0), R1 = pr_pyr.level(1);
    const kern::KltLevel L2 = use_3lvl ? pl_pyr.level(2) : L1;
    const kern::KltLevel R2 = use_3lvl ? pr_pyr.level(2) : R1;
    float ref_buf[81], ref_norm[81];

    for (int q = 0; q < n_query; q++) {
        const int i = query_ids ? query_ids[q] : q;
        const float x0 = f.kps[i].pt.x, y0 = f.kps[i].pt.y;
        const float x0_1 = (x0 + 0.5f) * 0.5f - 0.5f, y0_1 = (y0 + 0.5f) * 0.5f - 0.5f;

        if (!use_3lvl) {
            float inv_n1 = 0.0f;
            if (!sample_zncc_patch(L1, x0_1, y0_1, half, ref_buf, &inv_n1, min_var)) continue;
            for (int k = 0; k < np; k++) ref_norm[k] = ref_buf[k] * inv_n1;
            if (ops_ptr) *ops_ptr += (unsigned long long)np * 9ULL;
        }

        const Vec2 xn = cam0.normalize(f.kpu[i]);
        const Vec3 r_rot = T_rl.R * Vec3(xn.x(), xn.y(), 1.0);
        Vec2 kn[4];
        bool kn_ok = true;
        for (int s = 0; s < 4; s++) {
            const double rho = rho_min + (rho_max - rho_min) * (double)s / 3.0;
            const Vec3 Xr = r_rot + rho * T_rl.t;
            if (Xr.z() <= 1e-4) {
                kn_ok = false;
                break;
            }
            kn[s] = cam1.project_distorted(Xr);
            if (!std::isfinite(kn[s].x()) || !std::isfinite(kn[s].y())) {
                kn_ok = false;
                break;
            }
            kn[s].x() += ox;
            kn[s].y() += oy;
        }
        if (!kn_ok) continue;
        double len0 = 0.0;
        for (int s = 0; s < 3; s++) len0 += (kn[s + 1] - kn[s]).norm();
        if (len0 < 1.0) continue;

        float s_center = 0.0f;
        if (use_3lvl) {
            const float x0_2 = (x0 + 0.5f) * 0.25f - 0.5f, y0_2 = (y0 + 0.5f) * 0.25f - 0.5f;
            float inv_n2 = 0.0f;
            if (!sample_zncc_patch(L2, x0_2, y0_2, half, ref_buf, &inv_n2, min_var)) continue;
            for (int k = 0; k < np; k++) ref_norm[k] = ref_buf[k] * inv_n2;
            if (ops_ptr) *ops_ptr += (unsigned long long)np * 9ULL;

            const int n_steps2 = std::max(4, std::min(64, (int)std::ceil(len0 * (0.25 / step_px))));
            const float inv_ns2 = 1.0f / (float)n_steps2;
            float scores2[65];
            int k1 = -1;
            float z1 = -2.0f;
            for (int k = 0; k <= n_steps2; k++) {
                float px0, py0;
                eval_polyline(kn, (float)k * inv_ns2, &px0, &py0);
                const float z = eval_zncc_at(R2, (px0 + 0.5f) * 0.25f - 0.5f, (py0 + 0.5f) * 0.25f - 0.5f, half, ref_norm, min_var_r, ops_ptr);
                scores2[k] = z;
                if (z > z1) z1 = z, k1 = k;
            }
            if (k1 < 0 || z1 < zncc_th - 0.20f) continue;
            int k2 = -1;
            float z2 = -2.0f;
            for (int k = 0; k <= n_steps2; k++)
                if (std::abs(k - k1) >= 2 && scores2[k] > z2) z2 = scores2[k], k2 = k;

            float inv_n1 = 0.0f;
            if (!sample_zncc_patch(L1, x0_1, y0_1, half, ref_buf, &inv_n1, min_var)) continue;
            for (int k = 0; k < np; k++) ref_norm[k] = ref_buf[k] * inv_n1;
            if (ops_ptr) *ops_ptr += (unsigned long long)np * 9ULL;

            const float ds1 = 2.0f / (float)std::max(1.0, len0);
            const int r1 = std::max(2, std::min(4, (int)std::ceil(2.0 * step_px)));
            auto refine_l1 = [&](float s0, float *out_s, float *out_z) {
                float bz = -2.0f, bs = s0;
                for (int j = -r1; j <= r1; j++) {
                    const float s = s0 + (float)j * ds1;
                    if (s < 0.0f || s > 1.0f) continue;
                    float px0, py0;
                    eval_polyline(kn, s, &px0, &py0);
                    const float z = eval_zncc_at(R1, (px0 + 0.5f) * 0.5f - 0.5f, (py0 + 0.5f) * 0.5f - 0.5f, half, ref_norm, min_var_r, ops_ptr);
                    if (z > bz) bz = z, bs = s;
                }
                *out_s = bs;
                *out_z = bz;
            };
            float s_b1 = 0.0f, z_b1 = -2.0f;
            refine_l1((float)k1 * inv_ns2, &s_b1, &z_b1);
            float s_b2 = -1.0f, z_b2 = -2.0f;
            if (k2 >= 0 && z2 >= zncc_th - 0.20f) {
                refine_l1((float)k2 * inv_ns2, &s_b2, &z_b2);
                if (z_b2 > z_b1) {
                    std::swap(s_b1, s_b2);
                    std::swap(z_b1, z_b2);
                }
            }
            if (z_b1 < zncc_th - 0.10f) continue;
            if (z_b2 > -1.0f && std::abs(s_b1 - s_b2) >= 2.5f * ds1 && (z_b1 - z_b2) < margin_th) continue;
            s_center = s_b1;
        } else {
            const int n_steps = (step_px == 1.0) ? std::max(4, std::min(96, (int)std::ceil(len0 * 0.5)))
                                                 : std::max(4, std::min(96, (int)std::ceil(len0 * (0.5 / step_px))));
            const float inv_ns = 1.0f / (float)n_steps;
            float scores[97];
            int best_k = -1;
            float best_z = -2.0f;
            for (int k = 0; k <= n_steps; k++) {
                float px0, py0;
                eval_polyline(kn, (float)k * inv_ns, &px0, &py0);
                const float z = eval_zncc_at(R1, (px0 + 0.5f) * 0.5f - 0.5f, (py0 + 0.5f) * 0.5f - 0.5f, half, ref_norm, min_var_r, ops_ptr);
                scores[k] = z;
                if (z > best_z) best_z = z, best_k = k;
            }
            if (best_k < 0 || best_z < zncc_th - 0.10f) continue;
            const int sep = (step_px == 1.0) ? 3 : std::max(2, (int)std::lround(3.0 / step_px));
            float second_z = -2.0f;
            for (int k = 0; k <= n_steps; k++)
                if (std::abs(k - best_k) >= sep && scores[k] > second_z) second_z = scores[k];
            if (best_z - second_z < margin_th) continue;
            s_center = (float)best_k * inv_ns;
        }

        // Fine 1D ZNCC at level 0 around best coarse position (+- r0 px, 1 px step + parabolic subpixel)
        float inv_n0 = 0.0f;
        if (!sample_zncc_patch(L0, x0, y0, half, ref_buf, &inv_n0, min_var)) continue;
        for (int k = 0; k < np; k++) ref_norm[k] = ref_buf[k] * inv_n0;
        if (ops_ptr) *ops_ptr += (unsigned long long)np * 9ULL;

        const float ds0 = 1.0f / (float)std::max(1.0, len0);  // ~1 px in level 0
        const int r0 = (!use_3lvl && step_px > 1.0) ? std::min(6, (int)std::ceil(2.0 * step_px + 1.0)) : 3;
        const int n_fine = 2 * r0 + 1;
        float fz[13];
        int fbest = -1;
        float fbest_z = -2.0f;
        for (int j = 0; j < n_fine; j++) {
            const float s = s_center + (float)(j - r0) * ds0;
            float px0, py0;
            eval_polyline(kn, s, &px0, &py0);
            fz[j] = eval_zncc_at(R0, px0, py0, half, ref_norm, min_var_r, ops_ptr);
            if (fz[j] > fbest_z) fbest_z = fz[j], fbest = j;
        }
        if (fbest < 0 || fbest_z < zncc_th) continue;
        float sub = 0.0f;
        if (fbest > 0 && fbest < n_fine - 1) {
            const float zm = fz[fbest - 1], zc = fz[fbest], zp = fz[fbest + 1];
            if (zm > -1.0f && zp > -1.0f) {
                const float denom = zm - 2.0f * zc + zp;
                if (denom < -1e-4f) sub = std::max(-0.5f, std::min(0.5f, 0.5f * (zm - zp) / denom));
            }
        }
        float s_final = s_center + ((float)(fbest - r0) + sub) * ds0;
        if (refine > 0) {
            constexpr int kSub = 5;
            const float dsub = 0.25f * ds0;
            float sz[kSub];
            int sb = 2;
            float sbz = -2.0f;
            for (int j = 0; j < kSub; j++) {
                float px0, py0;
                eval_polyline(kn, s_final + (float)(j - 2) * dsub, &px0, &py0);
                sz[j] = eval_zncc_at(R0, px0, py0, half, ref_norm, min_var_r, ops_ptr);
                if (sz[j] > sbz) sbz = sz[j], sb = j;
            }
            float sub2 = 0.0f;
            if (sb > 0 && sb < kSub - 1 && sz[sb - 1] > -1.0f && sz[sb + 1] > -1.0f) {
                const float denom = sz[sb - 1] - 2.0f * sz[sb] + sz[sb + 1];
                if (denom < -1e-4f) sub2 = std::max(-0.5f, std::min(0.5f, 0.5f * (sz[sb - 1] - sz[sb + 1]) / denom));
            }
            if (sbz >= zncc_th) s_final += ((float)(sb - 2) + sub2) * dsub;
        }
        float rx, ry;
        eval_polyline(kn, s_final, &rx, &ry);
        if (rx < 0 || ry < 0 || rx >= cam1.width || ry >= cam1.height) continue;
        out_ids->push_back(q);
        out_kr->emplace_back(cv::Point2f(rx, ry), 1.0f, -1.0f, 0.0f, f.kps[i].octave);
        if (out_tan) {
            Vec2 tan = kn[3] - kn[0];
            const double tn = tan.norm();
            out_tan->push_back(tn > 1e-6 ? (tan / tn) : Vec2(1.0, 0.0));
        }
    }
}
}  // namespace

void System::ensure_stereo_pyr_r(int ml, bool count_ops)
{
    if (st_pyr_r_frame_id_ == cur_.id && st_pyr_r_levels_ >= ml && !st_pyr_r_.empty()) return;
    kern::klt_build_pyr(right_img_.data, right_img_.cols, right_img_.rows, (int)right_img_.step, ml, &st_pyr_r_, count_ops);
    st_pyr_r_frame_id_ = cur_.id;
    st_pyr_r_levels_ = ml;
}

void System::stereo_depth(Features *f, const cv::Mat &left, const Frame *hint_frame)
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
    const bool count_ops = (p_.ba.kernel == "f32c" || p_.pose_kernel == "f32c");
    const bool use_epi = (p_.stereo_method == "epi");
    const int ml = use_epi ? (p_.stereo_epi_levels >= 3 ? 2 : 1) : std::min(p_.stereo_levels - 1, kern::kKltMaxLevels - 1);
    const kern::KltPyr *pl_pyr = &st_pyr_l_;
    if (p_.klt && p_.klt_kernel == "own" && !klt_cur_own_pyr_.empty() && klt_cur_own_pyr_.n_levels >= ml + 1 &&
        klt_cur_own_pyr_.w[0] == left.cols && klt_cur_own_pyr_.h[0] == left.rows) {
        pl_pyr = &klt_cur_own_pyr_;
    } else {
        kern::klt_build_pyr(left.data, left.cols, left.rows, (int)left.step, ml, &st_pyr_l_, count_ops);
    }
    ensure_stereo_pyr_r(ml, count_ops);

    std::vector<int> ids;
    std::vector<cv::KeyPoint> kr;
    const double zmax = p_.stereo_max_depth_b * stereo_b_;

    if (use_epi) {
        const float min_var = (float)p_.stereo_epi_min_var;
        const float zncc_th = (float)p_.stereo_epi_zncc;
        const float margin_th = (float)p_.stereo_epi_margin;
        const double zmin_epi = std::max(p_.stereo_min_depth, p_.stereo_epi_min_z);
        const double rho_min = 1.0 / std::max(zmin_epi + 1e-3, zmax);
        const double rho_max = 1.0 / zmin_epi;
        unsigned long long ops = 0;
        unsigned long long *ops_ptr = count_ops ? &ops : nullptr;

        auto run_epi_pass = [&](float ox, float oy, std::vector<int> *out_ids, std::vector<cv::KeyPoint> *out_kr,
                                std::vector<Vec2> *out_tan) {
            epi_match_batch(cam_, cam1_, T_rl_, *pl_pyr, st_pyr_r_, *f, nullptr, n, ox, oy, p_.stereo_epi_win,
                            p_.stereo_epi_levels, p_.stereo_epi_step, min_var, zncc_th, margin_th, rho_min, rho_max,
                            p_.stereo_epi_refine, ops_ptr, out_ids, out_kr, out_tan);
        };

        std::vector<Vec2> tans;
        const bool need_calib = (p_.stereo_epi_dy_calib > 0 && !epi_perp_ready_);
        run_epi_pass(epi_ox_, epi_oy_, &ids, &kr, need_calib ? &tans : nullptr);

        if (need_calib && (int)ids.size() >= 20) {
            // One-time online calibration of median perpendicular epipolar offset (e.g. V2_03 +1.53 px y-offset)
            const int step = std::max(1, (int)ids.size() / 96);
            std::vector<kern::KltPt> cl, cr;
            std::vector<int> cidx;
            for (size_t k = 0; k < ids.size(); k += step) {
                const int i = ids[k];
                cl.push_back({f->kps[i].pt.x, f->kps[i].pt.y});
                cr.push_back({kr[k].pt.x, kr[k].pt.y});
                cidx.push_back((int)k);
            }
            const int mc = (int)cl.size();
            std::vector<uint8_t> cst(mc, 0);
            kern::KltOptions co;
            co.win = 21;
            co.max_level = 0;
            co.max_iters = 8;
            co.count_ops = count_ops;
            if (p_.klt_photo == "mean_norm") co.photo = kern::KltPhoto::MeanNorm;
            else if (p_.klt_photo == "affine") co.photo = kern::KltPhoto::Affine;
            kern::klt_track_fb(*pl_pyr, st_pyr_r_, cl.data(), cr.data(), cst.data(), mc, true, co, 1.0f, 0);
            if (p_.stereo_epi_dy_calib >= 2) {
                // Online 2-DoF (pitch/roll) or 3-DoF R_rl rotation calibration from 2D KLT stereo pairs
                std::vector<int> ok_i;
                std::vector<cv::KeyPoint> ok_kr;
                ok_i.reserve(mc);
                ok_kr.reserve(mc);
                for (int j = 0; j < mc; j++) {
                    if (!cst[j]) continue;
                    const int k = cidx[j];
                    const float dx = cr[j].x - kr[k].pt.x, dy = cr[j].y - kr[k].pt.y;
                    if (dx * dx + dy * dy > 16.0f) continue;
                    if (cr[j].x < 0 || cr[j].y < 0 || cr[j].x >= cam1_.width || cr[j].y >= cam1_.height) continue;
                    ok_i.push_back(ids[k]);
                    ok_kr.emplace_back(cv::Point2f(cr[j].x, cr[j].y), 1.0f, -1.0f, 0.0f, 0);
                }
                if ((int)ok_i.size() >= 20) {
                    const std::vector<Vec2> ok_ru = cam1_.undistort(ok_kr);
                    const int n_ok = (int)ok_i.size();
                    std::vector<Vec3> r1(n_ok), r2(n_ok);
                    for (int j = 0; j < n_ok; j++) {
                        const Vec2 x1 = cam_.normalize(f->kpu[ok_i[j]]);
                        const Vec2 x2 = cam1_.normalize(ok_ru[j]);
                        r1[j] = Vec3(x1.x(), x1.y(), 1.0);
                        r2[j] = Vec3(x2.x(), x2.y(), 1.0);
                    }
                    const double f_avg = 0.5 * (cam1_.fx + cam1_.fy);
                    const Vec3 &t_rl = T_rl_.t;
                    auto med_epi_px = [&](const Mat3 &R) -> double {
                        std::vector<double> errs;
                        errs.reserve(n_ok);
                        for (int j = 0; j < n_ok; j++) {
                            const Vec3 l = t_rl.cross(R * r1[j]);
                            const double nl = std::hypot(l.x(), l.y());
                            if (nl > 1e-9) errs.push_back(std::abs(r2[j].dot(l)) / nl * f_avg);
                        }
                        if (errs.empty()) return 1e9;
                        std::nth_element(errs.begin(), errs.begin() + errs.size() / 2, errs.end());
                        return errs[errs.size() / 2];
                    };
                    const double e0_px = med_epi_px(T_rl_.R);
                    Mat3 R_cur = T_rl_.R;
                    const double hub = 1.5 / f_avg;
                    constexpr double reg_y = 1e6;  // lock yaw (unobservable from epipolar line alone)
                    for (int it = 0; it < 8; it++) {
                        Mat3 H = Mat3::Zero();
                        Vec3 g = Vec3::Zero();
                        for (int j = 0; j < n_ok; j++) {
                            const Vec3 u1 = R_cur * r1[j];
                            const Vec3 l = t_rl.cross(u1);
                            const double nl = std::hypot(l.x(), l.y());
                            if (nl <= 1e-9) continue;
                            const double res = r2[j].dot(l) / nl;
                            const Vec3 J = u1.cross(r2[j].cross(t_rl)) / nl;
                            const double ar = std::abs(res);
                            const double w = ar > hub ? (hub / ar) : 1.0;
                            H += w * (J * J.transpose());
                            g += w * res * J;
                        }
                        H(0, 0) += 1e-6;
                        H(1, 1) += reg_y;
                        H(2, 2) += 1e-6;
                        const Vec3 dw = -H.ldlt().solve(g);
                        if (!dw.allFinite()) break;
                        const double dn = dw.norm();
                        if (dn > 0.05) break;
                        if (dn > 1e-12) R_cur = Eigen::AngleAxisd(dn, dw / dn).toRotationMatrix() * R_cur;
                        if (dn < 1e-6) break;
                    }
                    const double e1_px = med_epi_px(R_cur);
                    const Eigen::AngleAxisd aa(R_cur * T_rl_.R.transpose());
                    const Vec3 dth = (aa.axis() * aa.angle()) * (180.0 / M_PI);
                    const double ang_deg = std::abs(aa.angle()) * (180.0 / M_PI);
                    bool applied = false;
                    if (ang_deg >= 0.03 && ang_deg <= 2.0 && e1_px < e0_px * 0.85 && (e0_px - e1_px) >= 0.15) {
                        T_rl_.R = R_cur;
                        set_stereo(stereo_on_ && p_.stereo_ba, T_rl_);
                        epi_ox_ = 0.0f;
                        epi_oy_ = 0.0f;
                        run_epi_pass(0.0f, 0.0f, &ids, &kr, nullptr);
                        applied = true;
                    }
                    epi_perp_ready_ = true;
                    if (out_)
                        out_->event("stereo epi_dy_calib R_rl: n=%d dth=(%+.3f,%+.3f,%+.3f) deg epi_px %.3f->%.3f applied=%d\n",
                                    n_ok, dth.x(), dth.y(), dth.z(), e0_px, e1_px, (int)applied);
                }
            } else {
                std::vector<float> px_v, py_v;
                px_v.reserve(mc);
                py_v.reserve(mc);
                for (int j = 0; j < mc; j++) {
                    if (!cst[j]) continue;
                    const int k = cidx[j];
                    const float dx = cr[j].x - kr[k].pt.x, dy = cr[j].y - kr[k].pt.y;
                    if (dx * dx + dy * dy > 16.0f) continue;
                    const Vec2 nrm(-tans[k].y(), tans[k].x());
                    const float proj = dx * (float)nrm.x() + dy * (float)nrm.y();
                    px_v.push_back(proj * (float)nrm.x());
                    py_v.push_back(proj * (float)nrm.y());
                }
                if ((int)px_v.size() >= 16) {
                    std::nth_element(px_v.begin(), px_v.begin() + px_v.size() / 2, px_v.end());
                    std::nth_element(py_v.begin(), py_v.begin() + py_v.size() / 2, py_v.end());
                    const float mx = px_v[px_v.size() / 2], my = py_v[py_v.size() / 2];
                    const float mag = std::hypot(mx, my);
                    if (mag >= 0.25f && mag <= 4.0f) {
                        epi_ox_ = mx;
                        epi_oy_ = my;
                        run_epi_pass(epi_ox_, epi_oy_, &ids, &kr, nullptr);
                    }
                    epi_perp_ready_ = true;
                    if (out_) out_->event("stereo epi_dy_calib: n=%zu offset=(%+.3f,%+.3f) px\n", px_v.size(), (double)epi_ox_, (double)epi_oy_);
                }
            }
        }
        if (count_ops) kern::g_ops[kern::PH_KLT_TRACK].other += ops;
        if (p_.stereo_epi_klt > 0 && !ids.empty()) {
            // Level-0 2D IC-LK polish on accepted epi matches (already within ~0.5 px; removes 1D kpr scale bias)
            const int m = (int)ids.size();
            kern::KltOptions ko;
            ko.win = p_.stereo_epi_klt_win;
            ko.max_level = 0;
            ko.max_iters = 8;
            ko.count_ops = count_ops;
            if (p_.klt_photo == "mean_norm") ko.photo = kern::KltPhoto::MeanNorm;
            else if (p_.klt_photo == "affine") ko.photo = kern::KltPhoto::Affine;
            std::vector<kern::KltPt> pl(m), pr(m);
            std::vector<uint8_t> st(m, 0);
            for (int k = 0; k < m; k++) {
                const int i = ids[k];
                pl[k] = {f->kps[i].pt.x, f->kps[i].pt.y};
                pr[k] = {kr[k].pt.x, kr[k].pt.y};
            }
            if (p_.stereo_epi_klt_fb > 0.0)
                kern::klt_track_fb(*pl_pyr, st_pyr_r_, pl.data(), pr.data(), st.data(), m, true, ko, (float)p_.stereo_epi_klt_fb, 0);
            else
                kern::klt_track_points(*pl_pyr, st_pyr_r_, pl.data(), pr.data(), st.data(), m, true, ko);
            std::vector<int> ids2;
            std::vector<cv::KeyPoint> kr2;
            ids2.reserve(m);
            kr2.reserve(m);
            const bool use_jump = (p_.stereo_epi_klt_jump > 0.0);
            const float jump2 = (float)(p_.stereo_epi_klt_jump * p_.stereo_epi_klt_jump);
            for (int k = 0; k < m; k++) {
                if (!st[k]) continue;
                if (use_jump) {
                    const float dx = pr[k].x - kr[k].pt.x, dy = pr[k].y - kr[k].pt.y;
                    if (dx * dx + dy * dy > jump2) continue;
                }
                if (pr[k].x < 0 || pr[k].y < 0 || pr[k].x >= cam1_.width || pr[k].y >= cam1_.height) continue;
                ids2.push_back(ids[k]);
                kr2.emplace_back(cv::Point2f(pr[k].x, pr[k].y), 1.0f, -1.0f, 0.0f, kr[k].octave);
            }
            ids.swap(ids2);
            kr.swap(kr2);
        }
    } else {
        kern::KltOptions ko;
        ko.win = p_.stereo_win;
        ko.max_level = ml;
        ko.max_iters = p_.stereo_max_iters;
        ko.count_ops = count_ops;
        if (p_.klt_photo == "mean_norm") ko.photo = kern::KltPhoto::MeanNorm;
        else if (p_.klt_photo == "affine") ko.photo = kern::KltPhoto::Affine;
        std::vector<kern::KltPt> pl(n), pr(n);
        for (int i = 0; i < n; i++) pl[i] = pr[i] = {f->kps[i].pt.x, f->kps[i].pt.y};
        std::vector<uint8_t> st(n, 0);
        if (p_.stereo_klt_init_tp > 0 && hint_frame && hint_frame->f && !hint_frame->mps.empty()) {
            // Seed KLT from tracked MapPoints in a 32x32 grid; fallback to full ml=3 on miss
            const int cw = 32, gw = (cam_.width + cw - 1) / cw, gh = (cam_.height + cw - 1) / cw;
            struct Seed { float x = 0, y = 0, z = 0; int valid = 0; Vec2 ur = Vec2::Zero(); };
            std::vector<Seed> grid((size_t)gw * gh);
            const auto &hf = *hint_frame->f;
            for (size_t k = 0; k < hint_frame->mps.size(); k++) {
                MapPoint *mp = hint_frame->mps[k];
                if (!mp || mp->bad || mp->bearing_only) continue;
                const Vec3 Xc = hint_frame->T_cw * mp->X;
                if (!(Xc.z() >= p_.stereo_min_depth && Xc.z() <= zmax)) continue;
                const int gx = std::max(0, std::min(gw - 1, (int)hf.kps[k].pt.x / cw));
                const int gy = std::max(0, std::min(gh - 1, (int)hf.kps[k].pt.y / cw));
                Seed &s = grid[(size_t)gy * gw + gx];
                if (!s.valid) {
                    const Vec3 Xr = T_rl_ * Xc;
                    if (Xr.z() > 1e-4) {
                        const Vec2 ur = cam1_.project_distorted(Xr);
                        if (std::isfinite(ur.x()) && std::isfinite(ur.y())) {
                            s = {hf.kps[k].pt.x, hf.kps[k].pt.y, (float)Xc.z(), 1, ur};
                        }
                    }
                }
            }
            std::vector<int> fast0_id, fast1_id, full_id;
            std::vector<kern::KltPt> f0l, f0r, f1l, f1r, ful, fur;
            for (int i = 0; i < n; i++) {
                const float x = f->kps[i].pt.x, y = f->kps[i].pt.y;
                const int gx = std::max(0, std::min(gw - 1, (int)x / cw));
                const int gy = std::max(0, std::min(gh - 1, (int)y / cw));
                const Seed &s = grid[(size_t)gy * gw + gx];
                if (s.valid) {
                    const float dx = x - s.x, dy = y - s.y;
                    if (dx * dx + dy * dy <= 16.0f && s.ur.x() >= 0 && s.ur.y() >= 0 && s.ur.x() < cam1_.width && s.ur.y() < cam1_.height) {
                        fast0_id.push_back(i);
                        f0l.push_back({x, y});
                        f0r.push_back({(float)s.ur.x(), (float)s.ur.y()});
                        continue;
                    }
                    if (p_.stereo_klt_init_tp >= 2) {
                        const Vec2 xn = cam_.normalize(f->kpu[i]);
                        const Vec3 Xr = T_rl_ * Vec3(xn.x() * s.z, xn.y() * s.z, s.z);
                        if (Xr.z() > 1e-4) {
                            const Vec2 ur = cam1_.project_distorted(Xr);
                            if (std::isfinite(ur.x()) && std::isfinite(ur.y()) && ur.x() >= 0 && ur.y() >= 0 && ur.x() < cam1_.width && ur.y() < cam1_.height) {
                                fast1_id.push_back(i);
                                f1l.push_back({x, y});
                                f1r.push_back({(float)ur.x(), (float)ur.y()});
                                continue;
                            }
                        }
                    }
                }
                full_id.push_back(i);
                ful.push_back({x, y});
                fur.push_back({x, y});
            }
            if (!fast0_id.empty()) {
                kern::KltOptions k0 = ko; k0.max_level = 0; k0.max_iters = 8;
                std::vector<uint8_t> fs(fast0_id.size(), 0);
                kern::klt_track_fb(*pl_pyr, st_pyr_r_, f0l.data(), f0r.data(), fs.data(), (int)fast0_id.size(), true, k0, (float)p_.stereo_fb_px, 0);
                for (size_t k = 0; k < fast0_id.size(); k++) {
                    if (fs[k]) { st[fast0_id[k]] = 1; pr[fast0_id[k]] = f0r[k]; }
                    else { full_id.push_back(fast0_id[k]); ful.push_back(f0l[k]); fur.push_back(f0l[k]); }
                }
            }
            if (!fast1_id.empty()) {
                kern::KltOptions k1 = ko; k1.max_level = std::min(1, ml); k1.max_iters = 10;
                std::vector<uint8_t> fs(fast1_id.size(), 0);
                kern::klt_track_fb(*pl_pyr, st_pyr_r_, f1l.data(), f1r.data(), fs.data(), (int)fast1_id.size(), true, k1, (float)p_.stereo_fb_px, 0);
                for (size_t k = 0; k < fast1_id.size(); k++) {
                    if (fs[k]) { st[fast1_id[k]] = 1; pr[fast1_id[k]] = f1r[k]; }
                    else { full_id.push_back(fast1_id[k]); ful.push_back(f1l[k]); fur.push_back(f1l[k]); }
                }
            }
            if (!full_id.empty()) {
                std::vector<uint8_t> fs(full_id.size(), 0);
                kern::klt_track_fb(*pl_pyr, st_pyr_r_, ful.data(), fur.data(), fs.data(), (int)full_id.size(), false, ko, (float)p_.stereo_fb_px, p_.stereo_fb_levels);
                for (size_t k = 0; k < full_id.size(); k++) {
                    if (fs[k]) { st[full_id[k]] = 1; pr[full_id[k]] = fur[k]; }
                }
            }
        } else {
            kern::klt_track_fb(*pl_pyr, st_pyr_r_, pl.data(), pr.data(), st.data(), n, false, ko, (float)p_.stereo_fb_px, p_.stereo_fb_levels);
        }
        for (int i = 0; i < n; i++) {
            if (!st[i]) continue;
            if (pr[i].x < 0 || pr[i].y < 0 || pr[i].x >= cam1_.width || pr[i].y >= cam1_.height) continue;
            ids.push_back(i);
            kr.emplace_back(cv::Point2f(pr[i].x, pr[i].y), 1.0f, -1.0f, 0.0f, f->kps[i].octave);
        }
    }
    const std::vector<Vec2> ru = cam1_.undistort(kr);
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
        if (p_.track_dyn_mask && (bg_ctx_ ? bg_dyn_grid_ : dyn_grid_)[dyn_cell(kf->f->kps[i].pt)] > 0) continue;
        cand.push_back({kf->f->depth[i], i});
    }
    std::sort(cand.begin(), cand.end());
    if (p_.stereo_new_max > 0 && (int)cand.size() > p_.stereo_new_max) {
        if (p_.stereo_new_bal > 0) {
            // 8x6 spatial grid selection: 1 = nearest round-robin, 2 = depth-balanced (mid/far/close) round-robin
            constexpr int GX = 8, GY = 6, NC = GX * GY;
            std::vector<std::pair<float, int>> cells[NC];
            const float cw = (float)cam_.width / GX, ch = (float)cam_.height / GY;
            for (const auto &c : cand) {
                const cv::Point2f &pt = kf->f->kps[c.second].pt;
                const int gx = std::max(0, std::min(GX - 1, (int)(pt.x / cw)));
                const int gy = std::max(0, std::min(GY - 1, (int)(pt.y / ch)));
                cells[gy * GX + gx].push_back(c);
            }
            if (p_.stereo_new_bal >= 2) {
                // Within each cell (sorted near->far), reorder to interleave middle, far, close
                for (int cid = 0; cid < NC; cid++) {
                    auto &v = cells[cid];
                    const size_t m = v.size();
                    if (m < 3) continue;
                    const size_t i1 = m / 3, i2 = (2 * m) / 3;
                    std::vector<std::pair<float, int>> reord;
                    reord.reserve(m);
                    size_t pm = i1, pf = i2, pc = 0;
                    while (reord.size() < m) {
                        if (pm < i2) reord.push_back(v[pm++]);
                        if (pf < m) reord.push_back(v[pf++]);
                        if (pc < i1) reord.push_back(v[pc++]);
                    }
                    v.swap(reord);
                }
            }
            std::vector<std::pair<float, int>> sel;
            sel.reserve(p_.stereo_new_max);
            size_t pos[NC] = {};
            while ((int)sel.size() < p_.stereo_new_max) {
                bool added = false;
                for (int cid = 0; cid < NC && (int)sel.size() < p_.stereo_new_max; cid++) {
                    if (pos[cid] < cells[cid].size()) {
                        sel.push_back(cells[cid][pos[cid]++]);
                        added = true;
                    }
                }
                if (!added) break;
            }
            cand.swap(sel);
        } else {
            cand.resize(p_.stereo_new_max);
        }
    }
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
    const bool gate_epi = (p_.stereo_klt_gate == 2);
    const int ml = gate_epi ? (p_.stereo_epi_levels >= 3 ? 2 : 1) : std::min(p_.stereo_levels - 1, kern::kKltMaxLevels - 1);
    const kern::KltPyr *pl_pyr = &klt_cur_own_pyr_;
    if (p_.klt_kernel != "own" || klt_cur_own_pyr_.empty() || klt_cur_own_pyr_.n_levels < ml + 1) {
        kern::klt_build_pyr(klt_cur_img_.data, klt_cur_img_.cols, klt_cur_img_.rows, (int)klt_cur_img_.step, ml, &st_pyr_l_, count_ops);
        pl_pyr = &st_pyr_l_;
    }
    ensure_stereo_pyr_r(ml, count_ops);

    const double zmax = p_.stereo_max_depth_b * stereo_b_;
    std::vector<int> matched_k;
    std::vector<cv::KeyPoint> kr;
    if (gate_epi) {
        const double zmin_epi = std::max(p_.stereo_min_depth, p_.stereo_epi_min_z);
        const double rho_min = 1.0 / std::max(zmin_epi + 1e-3, zmax);
        const double rho_max = 1.0 / zmin_epi;
        unsigned long long ops = 0;
        epi_match_batch(cam_, cam1_, T_rl_, *pl_pyr, st_pyr_r_, cf, check_ids.data(), m, epi_ox_, epi_oy_, p_.stereo_epi_win,
                        p_.stereo_epi_levels, p_.stereo_epi_step, (float)p_.stereo_epi_min_var, (float)p_.stereo_epi_zncc,
                        (float)p_.stereo_epi_margin, rho_min, rho_max, 0, count_ops ? &ops : nullptr, &matched_k, &kr, nullptr);
        if (count_ops) kern::g_ops[kern::PH_KLT_TRACK].other += ops;
    } else {
        kern::KltOptions ko;
        ko.win = p_.stereo_win;
        ko.max_level = ml;
        ko.max_iters = (p_.stereo_klt_gate == 3) ? p_.stereo_max_iters : 20;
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
        const int fb_lvls = (p_.stereo_klt_gate == 3) ? p_.stereo_fb_levels : -1;
        kern::klt_track_fb(*pl_pyr, st_pyr_r_, pl.data(), pr.data(), st.data(), m, !majority_bad, ko, (float)p_.stereo_fb_px, fb_lvls);

        for (int k = 0; k < m; k++) {
            if (!st[k]) continue;
            if (pr[k].x < 0 || pr[k].y < 0 || pr[k].x >= cam1_.width || pr[k].y >= cam1_.height) continue;
            matched_k.push_back(k);
            kr.emplace_back(cv::Point2f(pr[k].x, pr[k].y), 1.0f, -1.0f, 0.0f, 0);
        }
    }
    const std::vector<Vec2> ru = cam1_.undistort(kr);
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
