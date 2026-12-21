#include "mih.h"
#include "kernel/pnp_kernel.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_set>

#include <opencv2/calib3d.hpp>

namespace ls {

namespace {

#if defined(__GNUC__) && (defined(__x86_64__) || defined(__i386__))
#define LS_POPCNT_ATTR __attribute__((target("popcnt")))
#else
#define LS_POPCNT_ATTR
#endif

LS_POPCNT_ATTR inline int hamming_u64(const uint64_t a[4], const uint64_t b[4])
{
    return __builtin_popcountll(a[0] ^ b[0]) + __builtin_popcountll(a[1] ^ b[1]) +
           __builtin_popcountll(a[2] ^ b[2]) + __builtin_popcountll(a[3] ^ b[3]);
}

LS_POPCNT_ATTR void match_nb_popcnt(const Features &f, int n_nb,
                                    const std::vector<std::array<uint64_t, 4>> &nb_desc,
                                    const std::vector<int> &nb_pt_start,
                                    int match_ham, double match_ratio,
                                    std::vector<int> *best_kp)
{
    best_kp->assign(n_nb, -1);
    std::vector<int> best_dist(n_nb, 256);
    const int n_kp = (int)f.size();
    const auto *nb_ptr = nb_desc.data();
    const int *st_ptr = nb_pt_start.data();
    for (int j = 0; j < n_kp; j++) {
        uint64_t qw[4];
        std::memcpy(qw, f.d(j), 32);
        int b1 = 256, b2 = 256, bp = -1;
        for (int pi = 0; pi < n_nb; pi++) {
            int d = 256;
            const int s0 = st_ptr[pi], s1 = st_ptr[pi + 1];
            for (int di = s0; di < s1; di++) {
                const int hd = hamming_u64(qw, nb_ptr[di].data());
                if (hd < d) d = hd;
            }
            if (d < b1) {
                b2 = b1;
                b1 = d;
                bp = pi;
            } else if (d < b2) {
                b2 = d;
            }
        }
        if (bp < 0 || b1 > match_ham) continue;
        if (b2 < 256 && b1 >= match_ratio * b2) continue;
        if (b1 < best_dist[bp]) {
            best_dist[bp] = b1;
            (*best_kp)[bp] = j;
        }
    }
}

inline uint32_t mih_chunk_key(const uint64_t w[4], const uint8_t *d, int c, int bits)
{
    if (bits == 16) return ((uint32_t)c << 16) | ((uint32_t)d[2 * c] << 8) | (uint32_t)d[2 * c + 1];
    const int b0 = c * bits;
    const int wi = b0 >> 6;
    const int sh = b0 & 63;
    uint64_t v = w[wi] >> sh;
    if (sh + bits > 64 && wi + 1 < 4) v |= w[wi + 1] << (64 - sh);
    const uint32_t val = (uint32_t)(v & ((1ULL << bits) - 1ULL));
    return ((uint32_t)c << bits) | val;
}

}  // namespace

void MihIndex::set_chunk_bits(int bits)
{
    if (bits != 12 && bits != 14 && bits != 16) bits = 16;
    if (chunk_bits_ == bits) return;
    chunk_bits_ = bits;
    n_chunks_ = 256 / bits;
    num_buckets_ = (size_t)n_chunks_ << bits;
    if (!head_.empty()) clear();
}

size_t MihIndex::n_buckets() const
{
    size_t n = 0;
    for (int sz : bucket_sz_)
        if (sz > 0) n++;
    return n;
}

void MihIndex::clear()
{
    kfs_.clear();
    kf_idx_.clear();
    pts_.clear();
    pt_idx_.clear();
    pt_ndesc_.clear();
    descs_.clear();
    head_.clear();
    bucket_sz_.clear();
    next_.clear();
    entry_desc_.clear();
    seen_.clear();
    seen_epoch_ = 0;
    votes_.clear();
    kf_excl_.clear();
}

void MihIndex::add_point(MapPoint *p)
{
    if (!p || p->bad || p->bearing_only || p->is_close || p->is_floor || p->descs.empty()) return;
    if (head_.empty()) {
        head_.assign(num_buckets_, -1);
        bucket_sz_.assign(num_buckets_, 0);
    }
    int pi = -1;
    auto it = pt_idx_.find(p->id);
    if (it == pt_idx_.end()) {
        pi = (int)pts_.size();
        pts_.push_back(p);
        pt_idx_[p->id] = pi;
        pt_ndesc_.push_back(0);
    } else {
        pi = it->second;
    }
    int n_descs = (int)p->descs.size();
    if (max_desc_per_pt_ > 0 && n_descs > max_desc_per_pt_) n_descs = max_desc_per_pt_;
    for (int di_local = pt_ndesc_[pi]; di_local < n_descs; di_local++) {
        const uint8_t *d = p->descs[di_local].d;
        const int flat_i = (int)descs_.size();
        FlatDesc fd;
        std::memcpy(fd.w, d, 32);
        fd.pt_idx = pi;
        descs_.push_back(fd);
        for (int c = 0; c < n_chunks_; c++) {
            const uint32_t key = mih_chunk_key(fd.w, d, c, chunk_bits_);
            const int e = (int)entry_desc_.size();
            entry_desc_.push_back(flat_i);
            next_.push_back(head_[key]);
            head_[key] = e;
            bucket_sz_[key]++;
        }
    }
    pt_ndesc_[pi] = n_descs;
}

void MihIndex::add_keyframe(KeyFrame *kf)
{
    if (!kf || kf->bad) return;
    if (kf_idx_.find(kf->id) == kf_idx_.end()) {
        kf_idx_[kf->id] = (int)kfs_.size();
        kfs_.push_back(kf);
    }
    for (MapPoint *mp : kf->mps) add_point(mp);
}

void MihIndex::build(const Map &map)
{
    clear();
    kfs_ = map.keyframes();
    for (int i = 0; i < (int)kfs_.size(); i++) kf_idx_[kfs_[i]->id] = i;

    const std::vector<MapPoint *> all_pts = map.points();
    pts_.reserve(all_pts.size());
    pt_ndesc_.reserve(all_pts.size());
    descs_.reserve(all_pts.size() * 2);
    entry_desc_.reserve(all_pts.size() * 32);
    next_.reserve(all_pts.size() * 32);
    for (MapPoint *p : all_pts) add_point(p);
}

std::vector<KeyFrame *> MihIndex::query(const Features &f, const MihParams &p, int *best_votes) const
{
    static const std::unordered_set<long> kEmpty;
    return query_excluding(f, p, kEmpty, best_votes);
}

LS_POPCNT_ATTR std::vector<KeyFrame *> MihIndex::query_excluding(const Features &f, const MihParams &p,
                                                                 const std::unordered_set<long> &exclude_kfs,
                                                                 int *best_votes) const
{
    if (best_votes) *best_votes = 0;
    if (pts_.empty() || kfs_.empty() || head_.empty() || f.size() == 0 || f.desc.empty()) return {};

    const int n_kfs = (int)kfs_.size();
    const int n_kp_all = (int)f.size();
    std::vector<int> q_idx;
    const bool sub = (p.max_query_kps > 0 && n_kp_all > p.max_query_kps);
    if (sub) {
        q_idx.resize(n_kp_all);
        for (int j = 0; j < n_kp_all; j++) q_idx[j] = j;
        std::nth_element(q_idx.begin(), q_idx.begin() + p.max_query_kps, q_idx.end(), [&](int a, int b) {
            const float ra = f.kps[a].response, rb = f.kps[b].response;
            if (ra != rb) return ra > rb;
            return a < b;
        });
        q_idx.resize(p.max_query_kps);
        std::sort(q_idx.begin(), q_idx.end());  // deterministic order
    }
    const int n_kp = sub ? (int)q_idx.size() : n_kp_all;
    votes_.assign(n_kfs, 0);
    kf_excl_.assign(n_kfs, 0);
    for (long id : exclude_kfs) {
        auto kit = kf_idx_.find(id);
        if (kit != kf_idx_.end()) kf_excl_[kit->second] = 1;
    }
    if (seen_.size() < descs_.size()) seen_.resize(descs_.size(), 0);
    if (seen_epoch_ > 1000000000 - n_kp) {
        std::fill(seen_.begin(), seen_.end(), 0);
        seen_epoch_ = 0;
    }
    const int base_stamp = seen_epoch_ + 1;
    seen_epoch_ += n_kp;

    const int stop = p.stop_bucket;
    const int *head_ptr = head_.data();
    const int *bsz_ptr = bucket_sz_.data();
    const int *next_ptr = next_.data();
    const int *edesc_ptr = entry_desc_.data();
    const FlatDesc *desc_ptr = descs_.data();
    MapPoint *const *pts_ptr = pts_.data();
    int *seen_ptr = seen_.data();

    for (int qi = 0; qi < n_kp; qi++) {
        const int j = sub ? q_idx[qi] : qi;
        const uint8_t *qd = f.d(j);
        uint64_t qw[4];
        std::memcpy(qw, qd, 32);
        const int stamp = base_stamp + qi;
        int b1 = 256, bp = -1;
        for (int c = 0; c < n_chunks_; c++) {
            const uint32_t key = mih_chunk_key(qw, qd, c, chunk_bits_);
            const int sz = bsz_ptr[key];
            if (sz == 0 || (stop > 0 && sz > stop)) continue;
            for (int e = head_ptr[key]; e >= 0; e = next_ptr[e]) {
                const int di = edesc_ptr[e];
                if (seen_ptr[di] == stamp) continue;
                seen_ptr[di] = stamp;
                const int pi = desc_ptr[di].pt_idx;
                if (pts_ptr[pi]->bad) continue;
                const int d = hamming_u64(qw, desc_ptr[di].w);
                if (d < b1 || (d == b1 && pi < bp)) b1 = d, bp = pi;
            }
        }
        if (bp >= 0 && b1 <= p.vote_ham) {
            for (const auto &o : pts_ptr[bp]->obs) {
                if (!o.first || o.first->bad) continue;
                auto kit = kf_idx_.find(o.first->id);
                if (kit != kf_idx_.end() && !kf_excl_[kit->second]) votes_[kit->second]++;
            }
        }
    }

    // Rank keyframes by vote count (desc), tie-break by id (asc) for determinism.
    std::vector<int> order;
    order.reserve(n_kfs);
    for (int i = 0; i < n_kfs; i++)
        if (!kfs_[i]->bad && !kf_excl_[i] && votes_[i] >= p.min_votes) order.push_back(i);
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        if (votes_[a] != votes_[b]) return votes_[a] > votes_[b];
        return kfs_[a]->id < kfs_[b]->id;
    });
    if (order.empty()) return {};
    if (best_votes) *best_votes = votes_[order.front()];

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
            if (!mp || mp->bad || mp->is_floor || mp->descs.empty()) continue;
            if (seen_mp.insert(mp->id).second) nb.push_back(mp);
        }
    }
    if (nb.empty()) return;
    std::sort(nb.begin(), nb.end(), [](MapPoint *a, MapPoint *b) { return a->id < b->id; });

    // Flatten neighborhood descriptors for cache-friendly inline hardware popcnt matching.
    const int n_nb = (int)nb.size();
    std::vector<std::array<uint64_t, 4>> nb_desc;
    std::vector<int> nb_pt_start(n_nb + 1, 0);
    nb_desc.reserve(p.match_rep_only ? n_nb : n_nb * 2);
    for (int pi = 0; pi < n_nb; pi++) {
        nb_pt_start[pi] = (int)nb_desc.size();
        const size_t nd = p.match_rep_only ? std::min<size_t>(1, nb[pi]->descs.size()) : nb[pi]->descs.size();
        for (size_t di = 0; di < nd; di++) {
            std::array<uint64_t, 4> w;
            std::memcpy(w.data(), nb[pi]->descs[di].d, 32);
            nb_desc.push_back(w);
        }
    }
    nb_pt_start[n_nb] = (int)nb_desc.size();

    // For each query keypoint, find best and 2nd-best MapPoint (Lowe ratio across distinct points).
    // Enforce 1-to-1 per MapPoint keeping the smallest Hamming distance.
    std::vector<int> best_kp;
    match_nb_popcnt(f, n_nb, nb_desc, nb_pt_start, p.match_ham, p.match_ratio, &best_kp);

    matches->reserve(n_nb);
    for (int pi = 0; pi < n_nb; pi++) {
        if (best_kp[pi] >= 0) matches->push_back({best_kp[pi], nb[pi]});
    }
}

bool MihIndex::solve_pnp(const Features &f, const std::vector<std::pair<int, MapPoint *>> &matches,
                         const PinholeCamera &cam, const MihParams &p, int min_inliers, uint64_t rng_seed,
                         SE3 *T_cw, std::vector<std::pair<int, MapPoint *>> *inliers)
{
    inliers->clear();
    if ((int)matches.size() < std::max(4, min_inliers)) return false;

    if (p.pnp_kernel == "own") {
        const int n = (int)matches.size();
        std::vector<kern::PnpObs> obs((size_t)n);
        for (int i = 0; i < n; i++) {
            const Vec3 &X = matches[i].second->X;
            const Vec2 &u = f.kpu[matches[i].first];
            obs[i] = {{X.x(), X.y(), X.z()}, u.x(), u.y()};
        }
        kern::PnpParams pp;
        pp.fx = cam.fx, pp.fy = cam.fy, pp.cx = cam.cx, pp.cy = cam.cy;
        pp.reproj_px = p.pnp_reproj_px;
        pp.min_depth = 0.05;
        pp.max_iters = p.pnp_iters;
        pp.min_inliers = min_inliers;
        pp.rng_seed = rng_seed ? rng_seed : 1ULL;
        double R_cw[9], t_cw[3];
        std::vector<uint8_t> inl((size_t)n, 0);
        const int n_inl = kern::pnp_ransac_6dof(obs.data(), n, pp, R_cw, t_cw, inl.data());
        if (n_inl < min_inliers) return false;
        Mat3 R;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 3; c++) R(r, c) = R_cw[3 * r + c];
        Vec3 t(t_cw[0], t_cw[1], t_cw[2]);
        if (!R.allFinite() || !t.allFinite()) return false;
        *T_cw = SE3(R, t);
        T_cw->orthonormalize();
        for (int i = 0; i < n; i++)
            if (inl[i]) inliers->push_back(matches[i]);
        return (int)inliers->size() >= min_inliers;
    }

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
