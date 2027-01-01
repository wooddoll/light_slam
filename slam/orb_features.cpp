#include "orb_features.h"
#include "kernel/feat_kernel.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <opencv2/features2d.hpp>
#include <opencv2/imgproc.hpp>

namespace ls {

void Pyramid::init(double scale, int levels)
{
    s.resize(levels), s2.resize(levels), inv_s2.resize(levels);
    for (int l = 0; l < levels; l++) {
        s[l] = std::pow(scale, l);
        s2[l] = s[l] * s[l];
        inv_s2[l] = 1.0 / s2[l];
    }
    log_scale = std::log(scale);
}

int hamming(const uint8_t *a, const uint8_t *b)
{
    uint64_t x[4], y[4];
    std::memcpy(x, a, 32), std::memcpy(y, b, 32);
    return __builtin_popcountll(x[0] ^ y[0]) + __builtin_popcountll(x[1] ^ y[1]) + __builtin_popcountll(x[2] ^ y[2]) +
           __builtin_popcountll(x[3] ^ y[3]);
}

void Features::in_area(double x, double y, double r, std::vector<int> *out, int min_level, int max_level) const
{
    SearchProjection q;
    q.center = Vec2(x, y);
    in_projection(q, r, out, min_level, max_level);
}

void Features::in_projection(const SearchProjection &q, double r, std::vector<int> *out, int min_level, int max_level) const
{
    out->clear();
    const Vec2 lo = q.center - r * q.extent, hi = q.center + r * q.extent;
    const int c0 = std::max(0, (int)std::floor((lo.x() - gx0) * ginv_w));
    const int c1 = std::min(GW - 1, (int)std::floor((hi.x() - gx0) * ginv_w));
    const int r0 = std::max(0, (int)std::floor((lo.y() - gy0) * ginv_h));
    const int r1 = std::min(GH - 1, (int)std::floor((hi.y() - gy0) * ginv_h));
    if (c0 > GW - 1 || c1 < 0 || r0 > GH - 1 || r1 < 0) return;
    const double r2 = r * r;
    for (int gy = r0; gy <= r1; gy++)
        for (int gx = c0; gx <= c1; gx++)
            for (int i : grid[gy * GW + gx]) {
                const int o = kps[i].octave;
                if (!single_level && ((min_level >= 0 && o < min_level) || (max_level >= 0 && o > max_level))) continue;
                if (search_error2(i, q) <= r2) out->push_back(i);
            }
}

std::vector<int> Features::in_area(double x, double y, double r, int min_level, int max_level) const
{
    std::vector<int> out;
    in_area(x, y, r, &out, min_level, max_level);
    return out;
}

static void make_grid(Features *f, const PinholeCamera &cam, bool raw)
{
    f->raw_grid = raw;
    f->gx0 = raw ? 0 : cam.min_x;
    f->gy0 = raw ? 0 : cam.min_y;
    f->ginv_w = Features::GW / (raw ? cam.width : cam.max_x - cam.min_x);
    f->ginv_h = Features::GH / (raw ? cam.height : cam.max_y - cam.min_y);
    f->grid.assign(Features::GW * Features::GH, {});
    for (int i = 0; i < (int)f->kps.size(); i++) {
        const Vec2 point = f->grid_point(i);
        const int gx = (int)std::floor((point.x() - f->gx0) * f->ginv_w), gy = (int)std::floor((point.y() - f->gy0) * f->ginv_h);
        if (gx < 0 || gx >= Features::GW || gy < 0 || gy >= Features::GH) continue;
        f->grid[gy * Features::GW + gx].push_back(i);
    }
}

void build_features_grid(Features *f, const PinholeCamera &cam)
{
    make_grid(f, cam, cam.raw_search);
}

static void finish_features(Features *f, const PinholeCamera &cam)
{
    f->kpu = cam.undistort(f->kps);
    build_features_grid(f, cam);
}

std::shared_ptr<Features> extract_orb(const cv::Mat &img, const PinholeCamera &cam, const OrbParams &p)
{
    auto f = std::make_shared<Features>();
    std::vector<cv::KeyPoint> cand;
    for (int th : {p.fast_th, p.fast_min}) {
        auto orb = cv::ORB::create(2 * p.n_features, (float)p.scale, p.levels, 19, 0, 2, cv::ORB::HARRIS_SCORE, 31, th);
        orb->detect(img, cand);
        if ((int)cand.size() >= p.n_features || th == p.fast_min) break;
    }
    // bucketing: best responses first, per-cell cap
    std::stable_sort(cand.begin(), cand.end(), [](const cv::KeyPoint &a, const cv::KeyPoint &b) { return a.response > b.response; });
    const int cw = (img.cols + p.cell_px - 1) / p.cell_px, ch = (img.rows + p.cell_px - 1) / p.cell_px;
    const int cap = std::max(2, (int)std::ceil(2.0 * p.n_features / (cw * ch)));
    std::vector<int> cnt(cw * ch, 0);
    std::vector<cv::KeyPoint> keep, rest;
    for (const auto &k : cand) {
        const int c = std::min(cw - 1, (int)(k.pt.x / p.cell_px)) + cw * std::min(ch - 1, (int)(k.pt.y / p.cell_px));
        if (cnt[c] < cap) cnt[c]++, keep.push_back(k);
        else rest.push_back(k);
        if ((int)keep.size() >= p.n_features) break;
    }
    for (size_t i = 0; (int)keep.size() < p.n_features && i < rest.size(); i++) keep.push_back(rest[i]);
    auto orb = cv::ORB::create(p.n_features, (float)p.scale, p.levels, 19, 0, 2, cv::ORB::HARRIS_SCORE, 31, p.fast_th);
    orb->compute(img, keep, f->desc);
    f->kps = keep;
    finish_features(f.get(), cam);
    return f;
}

// Shi-Tomasi minimum eigenvalue at (x, y): 3x3 Sobel gradients summed over a block x block window
// (the score cv::cornerMinEigenVal computes for every pixel, here only where FAST fired)
static float min_eig_at(const cv::Mat &im, int x, int y, int block)
{
    const int c = block / 2;
    double a = 0, b = 0, d = 0;
    for (int v = y - c; v <= y + c; v++) {
        const uchar *r0 = im.ptr<uchar>(v - 1), *r1 = im.ptr<uchar>(v), *r2 = im.ptr<uchar>(v + 1);
        for (int u = x - c; u <= x + c; u++) {
            const double gx = (r0[u + 1] + 2.0 * r1[u + 1] + r2[u + 1]) - (r0[u - 1] + 2.0 * r1[u - 1] + r2[u - 1]);
            const double gy = (r2[u - 1] + 2.0 * r2[u] + r2[u + 1]) - (r0[u - 1] + 2.0 * r0[u] + r0[u + 1]);
            a += gx * gx, b += gx * gy, d += gy * gy;
        }
    }
    return (float)(0.5 * (a + d) - std::sqrt(0.25 * (a - d) * (a - d) + b * b));
}

// FAST candidates outside the mask, best Shi-Tomasi score first, greedy minimum distance (grid)
static void fast_corners(const cv::Mat &im, const cv::Mat &mask, int th, int n, double min_dist, int block,
                         std::vector<cv::Point2f> *out)
{
    std::vector<cv::KeyPoint> cand;
    cv::FAST(im, cand, th, true);
    const int r = block / 2 + 1;
    std::vector<std::pair<float, int>> sc;
    sc.reserve(cand.size());
    for (int i = 0; i < (int)cand.size(); i++) {
        const int x = (int)std::lround(cand[i].pt.x), y = (int)std::lround(cand[i].pt.y);
        if (x < r || y < r || x >= im.cols - r || y >= im.rows - r || !mask.at<uchar>(y, x)) continue;
        sc.emplace_back(min_eig_at(im, x, y, block), i);
    }
    std::stable_sort(sc.begin(), sc.end(), [](const auto &p, const auto &q) { return p.first > q.first; });
    const double cell = std::max(1.0, min_dist);
    const int gw = (int)(im.cols / cell) + 1, gh = (int)(im.rows / cell) + 1;
    std::vector<std::vector<cv::Point2f>> grid(gw * gh);
    const double md2 = min_dist * min_dist;
    for (const auto &e : sc) {
        if ((int)out->size() >= n) break;
        const cv::Point2f p((float)std::lround(cand[e.second].pt.x), (float)std::lround(cand[e.second].pt.y));
        const int cx = (int)(p.x / cell), cy = (int)(p.y / cell);
        bool ok = true;
        for (int gy = std::max(0, cy - 1); ok && gy <= std::min(gh - 1, cy + 1); gy++)
            for (int gx = std::max(0, cx - 1); ok && gx <= std::min(gw - 1, cx + 1); gx++)
                for (const auto &q : grid[gy * gw + gx])
                    if ((q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y) < md2) {
                        ok = false;
                        break;
                    }
        if (!ok) continue;
        grid[cy * gw + cx].push_back(p);
        out->push_back(p);
    }
}

std::shared_ptr<Features> extract_gftt(const cv::Mat &img, const PinholeCamera &cam, const GfttParams &p,
                                       const std::vector<cv::Point2f> &tracks, std::vector<int> *track_idx)
{
    if (p.kernel == "own") {
        auto f = std::make_shared<Features>();
        kern::FeatOptions fo;
        fo.n = p.n;
        fo.min_dist = (float)p.min_dist;
        fo.quality = (float)p.quality;
        fo.levels = std::max(1, p.levels);
        fo.level_step = p.level_step;
        fo.scale = (float)p.scale;
        fo.count_ops = p.count_ops;
        fo.grid_valid_roi = (float)p.grid_valid_roi;
        fo.brief_angle = p.brief_angle;
        fo.kb4_patch = p.kb4_patch && cam.is_kb4();
        fo.kb4_spherical_patch = p.kb4_spherical_patch && cam.is_kb4();
        fo.kb4_match = p.kb4_match && cam.is_kb4();
        fo.use_harris = p.use_harris;
        fo.blur_size = p.blur_size;
        fo.fast_th = p.fast;
        fo.det_ds = p.det_ds;
        fo.cam_fx = (float)cam.fx, fo.cam_fy = (float)cam.fy;
        fo.cam_cx = (float)cam.cx, fo.cam_cy = (float)cam.cy;
        for (int d = 0; d < 4; d++) fo.cam_d[d] = (float)cam.distortion(d);
        if (cam.valid_radius_px() > 0.0) {
            fo.mask_cx = (float)cam.cx;
            fo.mask_cy = (float)cam.cy;
            fo.mask_r = (float)cam.valid_radius_px();
        }
        std::vector<kern::FeatTrack> ftr(tracks.size());
        for (size_t i = 0; i < tracks.size(); i++) ftr[i] = {tracks[i].x, tracks[i].y};
        std::vector<kern::FeatKp> out;
        kern::feat_extract_gftt_brief(img.data, img.cols, img.rows, (int)img.step, fo,
                                      ftr.empty() ? nullptr : ftr.data(), (int)ftr.size(), &out);
        const int nk = (int)out.size();
        f->kps.reserve((size_t)nk);
        f->desc = cv::Mat(nk, 32, CV_8UC1);
        track_idx->assign(tracks.size(), -1);
        for (int i = 0; i < nk; i++) {
            const kern::FeatKp &k = out[i];
            f->kps.emplace_back(cv::Point2f(k.x, k.y), k.size, 0.f, k.response, k.octave, i);
            std::memcpy(f->desc.ptr<uint8_t>(i), k.desc, 32);
            if (k.track_id >= 0 && k.track_id < (int)tracks.size()) (*track_idx)[k.track_id] = i;
        }
        f->single_level = fo.levels == 1;
        f->kpu = cam.undistort(f->kps);
        make_grid(f.get(), cam, fo.kb4_match || fo.kb4_spherical_patch);
        return f;
    }
    auto f = std::make_shared<Features>();
    std::vector<cv::KeyPoint> kps;
    for (size_t i = 0; i < tracks.size(); i++) kps.emplace_back(tracks[i], 31.f, 0.f, 0.f, 0, (int)i);
    const int need = p.n - (int)tracks.size();
    const int L = std::max(1, p.levels);
    if (need > 0) {
        // budget per level by image area
        std::vector<double> w(L);
        double ws = 0;
        for (int l = 0; l < L; l++) ws += (w[l] = std::pow(p.scale, -2.0 * l * p.level_step));
        for (int l = 0; l < L; l++) {
            const int oct = l * p.level_step;
            const double sc = std::pow(p.scale, oct);
            cv::Mat im = img;
            if (oct > 0) cv::resize(img, im, cv::Size((int)std::lround(img.cols / sc), (int)std::lround(img.rows / sc)), 0, 0, cv::INTER_LINEAR);
            cv::Mat mask(im.size(), CV_8U, cv::Scalar(cam.valid_radius_px() > 0.0 ? 0 : 255));
            if (cam.valid_radius_px() > 0.0) {
                const int mr = std::max(0, (int)std::lround(cam.valid_radius_px() / sc));
                if (mr > 0)
                    cv::circle(mask, cv::Point((int)std::lround(cam.cx / sc), (int)std::lround(cam.cy / sc)), mr, 255, -1);
            }
            for (const auto &t : tracks)
                cv::circle(mask, cv::Point((int)std::lround(t.x / sc), (int)std::lround(t.y / sc)), (int)p.min_dist, 0, -1);
            std::vector<cv::Point2f> c;
            const int n_l = std::max(1, (int)std::lround(need * w[l] / ws));
            if (p.fast > 0) fast_corners(im, mask, p.fast, n_l, p.min_dist, p.block, &c);
            else cv::goodFeaturesToTrack(im, c, n_l, p.quality, p.min_dist, mask, p.block);
            for (const auto &q : c)
                kps.emplace_back(cv::Point2f((float)(q.x * sc), (float)(q.y * sc)), (float)(31 * sc), 0.f, 0.f, oct, (int)kps.size());
        }
    }
    // upright BRIEF: the provided angle (0) is kept, each keypoint at its own octave
    const int nl = (L - 1) * p.level_step + 1;
    static thread_local cv::Ptr<cv::ORB> orb;
    static thread_local int orb_nl = 0;
    if (!orb || orb_nl != nl) orb = cv::ORB::create(500, (float)p.scale, nl, 19, 0, 2, cv::ORB::HARRIS_SCORE, 31, 20), orb_nl = nl;
    std::vector<int> oct0(kps.size());
    for (size_t i = 0; i < kps.size(); i++) oct0[i] = kps[i].octave;
    orb->compute(img, kps, f->desc);  // drops keypoints too close to the border
    track_idx->assign(tracks.size(), -1);
    for (int i = 0; i < (int)kps.size(); i++) {
        kps[i].angle = 0.f, kps[i].octave = oct0[kps[i].class_id];
        if (kps[i].class_id < (int)tracks.size()) (*track_idx)[kps[i].class_id] = i;
    }
    f->kps = kps;
    f->single_level = L == 1;
    finish_features(f.get(), cam);
    return f;
}

}  // namespace ls
