#include "mih.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include <opencv2/calib3d.hpp>

namespace ls {

void MihIndex::clear()
{
    kfs_.clear();
    kf_idx_.clear();
    pts_.clear();
    buckets_.clear();
}

void MihIndex::build(const Map &map)
{
    clear();
    kfs_ = map.keyframes();
    for (int i = 0; i < (int)kfs_.size(); i++) kf_idx_[kfs_[i]->id] = i;

    const std::vector<MapPoint *> all_pts = map.points();
    pts_.reserve(all_pts.size());
    for (MapPoint *p : all_pts) {
        if (!p || p->bad || p->descs.empty()) continue;
        const int pi = (int)pts_.size();
        pts_.push_back(p);
        for (const auto &desc : p->descs) {
            const uint8_t *d = desc.d;
            for (uint32_t c = 0; c < 16; c++) {
                const uint32_t key = (c << 16) | ((uint32_t)d[2 * c] << 8) | (uint32_t)d[2 * c + 1];
                auto &b = buckets_[key];
                if (b.empty() || b.back() != pi) b.push_back(pi);
            }
        }
    }
}

std::vector<KeyFrame *> MihIndex::query(const Features &f, const MihParams &p, int *best_votes) const
{
    if (best_votes) *best_votes = 0;
    if (pts_.empty() || kfs_.empty() || f.size() == 0 || f.desc.empty()) return {};

    std::vector<int> votes(kfs_.size(), 0);
    std::vector<int> seen(pts_.size(), -1);
    const int n_kp = (int)f.size();

    for (int j = 0; j < n_kp; j++) {
        const uint8_t *qd = f.d(j);
        int b1 = 256, bp = -1;
        for (uint32_t c = 0; c < 16; c++) {
            const uint32_t key = (c << 16) | ((uint32_t)qd[2 * c] << 8) | (uint32_t)qd[2 * c + 1];
            auto it = buckets_.find(key);
            if (it == buckets_.end()) continue;
            const auto &b = it->second;
            if (p.stop_bucket > 0 && (int)b.size() > p.stop_bucket) continue;
            for (int pi : b) {
                if (seen[pi] == j) continue;
                seen[pi] = j;
                const int d = pts_[pi]->distance(qd, Vec3::Zero());
                if (d < b1) b1 = d, bp = pi;
            }
        }
        if (bp >= 0 && b1 <= p.vote_ham) {
            for (const auto &o : pts_[bp]->obs) {
                auto kit = kf_idx_.find(o.first->id);
                if (kit != kf_idx_.end()) votes[kit->second]++;
            }
        }
    }

    // Rank keyframes by vote count (desc), tie-break by id (asc) for determinism.
    std::vector<int> order;
    order.reserve(kfs_.size());
    for (int i = 0; i < (int)kfs_.size(); i++)
        if (votes[i] >= p.min_votes) order.push_back(i);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        if (votes[a] != votes[b]) return votes[a] > votes[b];
        return kfs_[a]->id < kfs_[b]->id;
    });
    if (order.empty()) return {};
    if (best_votes) *best_votes = votes[order.front()];

    // Pick up to top_k candidates; skip keyframes covisible with an already-selected one so
    // multiple candidates cover distinct views/places.
    std::vector<KeyFrame *> out;
    out.reserve(p.top_k);
    for (int idx : order) {
        KeyFrame *k = kfs_[idx];
        bool covered = false;
        for (KeyFrame *s : out) {
            if (s->covis.count(k)) {
                covered = true;
                break;
            }
        }
        if (covered) continue;
        out.push_back(k);
        if ((int)out.size() >= p.top_k) break;
    }
    return out;
}

void MihIndex::match_neighborhood(const Features &f, const KeyFrame *kb, const MihParams &p,
                                  std::vector<std::pair<int, MapPoint *>> *matches)
{
    matches->clear();
    if (!kb || kb->bad || f.size() == 0 || f.desc.empty()) return;

    // Collect unique good MapPoints from kb and its top covisible neighbors in id order.
    std::vector<KeyFrame *> kfs = kb->best_covis(p.covis_nbr);
    kfs.push_back(const_cast<KeyFrame *>(kb));
    std::vector<MapPoint *> nb;
    std::unordered_set<long> seen_mp;
    for (KeyFrame *k : kfs) {
        if (!k || k->bad) continue;
        for (MapPoint *mp : k->mps) {
            if (!mp || mp->bad || mp->descs.empty()) continue;
            if (seen_mp.insert(mp->id).second) nb.push_back(mp);
        }
    }
    if (nb.empty()) return;
    std::sort(nb.begin(), nb.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });

    // For each query keypoint, find best and 2nd-best MapPoint (Lowe ratio across distinct points).
    // Enforce 1-to-1 per MapPoint keeping the smallest Hamming distance.
    std::unordered_map<long, std::pair<int, int>> best_for_mp;  // mp->id -> (kp_idx, dist)
    const int n_kp = (int)f.size();
    for (int j = 0; j < n_kp; j++) {
        const uint8_t *qd = f.d(j);
        int b1 = 256, b2 = 256;
        MapPoint *bp = nullptr;
        for (MapPoint *mp : nb) {
            const int d = mp->distance(qd, Vec3::Zero());
            if (d < b1) {
                b2 = b1;
                b1 = d;
                bp = mp;
            } else if (d < b2) {
                b2 = d;
            }
        }
        if (!bp || b1 > p.match_ham) continue;
        if (b2 < 256 && b1 >= p.match_ratio * b2) continue;
        auto it = best_for_mp.find(bp->id);
        if (it == best_for_mp.end() || b1 < it->second.second) best_for_mp[bp->id] = {j, b1};
    }

    matches->reserve(best_for_mp.size());
    for (MapPoint *mp : nb) {
        auto it = best_for_mp.find(mp->id);
        if (it != best_for_mp.end()) matches->push_back({it->second.first, mp});
    }
}

bool MihIndex::solve_pnp(const Features &f, const std::vector<std::pair<int, MapPoint *>> &matches,
                         const PinholeCamera &cam, const MihParams &p, int min_inliers, uint64_t rng_seed,
                         SE3 *T_cw, std::vector<std::pair<int, MapPoint *>> *inliers)
{
    inliers->clear();
    if ((int)matches.size() < std::max(4, min_inliers)) return false;

    std::vector<cv::Point3f> obj;
    std::vector<cv::Point2f> img;
    obj.reserve(matches.size());
    img.reserve(matches.size());
    for (const auto &m : matches) {
        const Vec3 &X = m.second->X;
        obj.emplace_back((float)X.x(), (float)X.y(), (float)X.z());
        const Vec2 &u = f.kpu[m.first];
        img.emplace_back((float)u.x(), (float)u.y());
    }
    const cv::Mat K = (cv::Mat_<double>(3, 3) << cam.fx, 0, cam.cx, 0, cam.fy, cam.cy, 0, 0, 1);

    auto eval_pose = [&](const cv::Mat &rvec, const cv::Mat &tvec, SE3 *pose,
                         std::vector<std::pair<int, MapPoint *>> *good) -> int {
        good->clear();
        if (rvec.empty() || tvec.empty()) return 0;
        cv::Mat Rcv;
        cv::Rodrigues(rvec, Rcv);
        Mat3 R;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++) R(r, c) = Rcv.at<double>(r, c);
        Vec3 t(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
        if (!R.allFinite() || !t.allFinite()) return 0;
        *pose = SE3(R, t);
        const double thr2 = p.pnp_reproj_px * p.pnp_reproj_px;
        for (const auto &m : matches) {
            const Vec3 Xc = (*pose) * m.second->X;
            if (Xc.z() <= 0.05) continue;  // mandatory depth-sign check (rejects EPnP mirror poses)
            const Vec2 proj = cam.project(Xc);
            if ((proj - f.kpu[m.first]).squaredNorm() <= thr2) good->push_back(m);
        }
        return (int)good->size();
    };

    const uint64_t saved_rng = cv::theRNG().state;
    const uint64_t seed = rng_seed ? rng_seed : 1ULL;

    bool ok = false;
    SE3 best_pose;
    std::vector<std::pair<int, MapPoint *>> best_inl;

    for (int method : {cv::SOLVEPNP_EPNP, cv::SOLVEPNP_AP3P}) {
        cv::theRNG().state = seed;
        cv::Mat rvec, tvec, inl_idx;
        if (!cv::solvePnPRansac(obj, img, K, cv::Mat(), rvec, tvec, false, p.pnp_iters,
                                (float)p.pnp_reproj_px, 0.99, inl_idx, method))
            continue;
        SE3 pose;
        std::vector<std::pair<int, MapPoint *>> good;
        const int n = eval_pose(rvec, tvec, &pose, &good);
        if (n > (int)best_inl.size()) {
            best_pose = pose;
            best_inl = std::move(good);
        }
        if ((int)best_inl.size() >= min_inliers) {
            ok = true;
            break;
        }
    }

    cv::theRNG().state = saved_rng;
    if (!ok) return false;
    *T_cw = best_pose;
    *inliers = std::move(best_inl);
    return true;
}

}  // namespace ls
