#include "orb_features.h"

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

std::vector<int> Features::in_area(double x, double y, double r, int min_level, int max_level) const
{
    std::vector<int> out;
    const int c0 = std::max(0, (int)std::floor((x - gx0 - r) * ginv_w)), c1 = std::min(GW - 1, (int)std::floor((x - gx0 + r) * ginv_w));
    const int r0 = std::max(0, (int)std::floor((y - gy0 - r) * ginv_h)), r1 = std::min(GH - 1, (int)std::floor((y - gy0 + r) * ginv_h));
    if (c0 > GW - 1 || c1 < 0 || r0 > GH - 1 || r1 < 0) return out;
    const double r2 = r * r;
    for (int gy = r0; gy <= r1; gy++)
        for (int gx = c0; gx <= c1; gx++)
            for (int i : grid[gy * GW + gx]) {
                const int o = kps[i].octave;
                if (!single_level && ((min_level >= 0 && o < min_level) || (max_level >= 0 && o > max_level))) continue;
                const double dx = kpu[i].x() - x, dy = kpu[i].y() - y;
                if (dx * dx + dy * dy <= r2) out.push_back(i);
            }
    return out;
}

static void finish_features(Features *f, const PinholeCamera &cam)
{
    f->kpu = cam.undistort(f->kps);
    f->gx0 = cam.min_x, f->gy0 = cam.min_y;
    f->ginv_w = Features::GW / (cam.max_x - cam.min_x), f->ginv_h = Features::GH / (cam.max_y - cam.min_y);
    f->grid.assign(Features::GW * Features::GH, {});
    for (int i = 0; i < (int)f->kps.size(); i++) {
        const int gx = (int)std::floor((f->kpu[i].x() - f->gx0) * f->ginv_w), gy = (int)std::floor((f->kpu[i].y() - f->gy0) * f->ginv_h);
        if (gx < 0 || gx >= Features::GW || gy < 0 || gy >= Features::GH) continue;
        f->grid[gy * Features::GW + gx].push_back(i);
    }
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

std::shared_ptr<Features> extract_gftt(const cv::Mat &img, const PinholeCamera &cam, const GfttParams &p,
                                       const std::vector<cv::Point2f> &tracks, std::vector<int> *track_idx)
{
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
            cv::Mat mask(im.size(), CV_8U, cv::Scalar(255));
            for (const auto &t : tracks)
                cv::circle(mask, cv::Point((int)std::lround(t.x / sc), (int)std::lround(t.y / sc)), (int)p.min_dist, 0, -1);
            std::vector<cv::Point2f> c;
            const int n_l = std::max(1, (int)std::lround(need * w[l] / ws));
            cv::goodFeaturesToTrack(im, c, n_l, p.quality, p.min_dist, mask, p.block);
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
