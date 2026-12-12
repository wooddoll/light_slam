// Multi-Index Hashing (MIH) for pose-free map relocalization and loop candidate search
// (dev_plan 2.6, M4).
//
// Algorithm adapted from vio_test pipeline/map.cpp (Map::mih_update, Map::associate_free,
// commit 7c6288e), extended for light_slam's multi-descriptor MapPoints (K <= 4),
// stop-bucket latency caps, and PnP depth-sign verification (reports/M4.md 2).
#ifndef LIGHT_SLAM_MIH_H
#define LIGHT_SLAM_MIH_H

#include <array>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "camera.h"
#include "geometry.h"
#include "map.h"
#include "orb_features.h"

namespace ls {

struct MihParams {
    int vote_ham = 50;      // max Hamming distance for a descriptor to vote
    int match_ham = 50;     // max Hamming distance for neighborhood matching
    double match_ratio = 0.8;  // Lowe ratio between best and 2nd-best MapPoint
    int min_votes = 10;     // minimum votes for a candidate keyframe
    int stop_bucket = 128;  // skip hash buckets larger than this (0 = unlimited)
    int top_k = 3;          // number of distinct candidate keyframes returned
    int covis_nbr = 10;     // covisible neighbors pooled for neighborhood matching
    int max_query_kps = 0;  // cap query keypoints by corner response (0 = all)
    bool match_rep_only = false;  // match only representative descriptor descs[0] per MapPoint
    double pnp_reproj_px = 4.0;
    int pnp_iters = 200;
    std::string pnp_kernel = "opencv";  // M7-8: opencv | own (Lambda Twist P3P + MSAC RANSAC)
};

class MihIndex {
public:
    void set_max_desc_per_pt(int n) { max_desc_per_pt_ = n; }
    void set_chunk_bits(int bits);  // 12 | 14 | 16 (default 16; must be set when empty or before build)
    int chunk_bits() const { return chunk_bits_; }
    size_t table_bytes() const { return (head_.size() + bucket_sz_.size()) * sizeof(int); }
    void build(const Map &map);
    // Incremental indexing for live loop-closure queries: register a keyframe and any new
    // points / descriptors observed by it.
    void add_keyframe(KeyFrame *kf);
    void add_point(MapPoint *p);
    void clear();
    bool empty() const { return pts_.empty(); }
    size_t n_points() const { return pts_.size(); }
    size_t n_buckets() const;

    // Return up to p.top_k candidate keyframes (deterministic id-ordered tie-breaks).
    std::vector<KeyFrame *> query(const Features &f, const MihParams &p, int *best_votes = nullptr) const;
    // Same as query(), skipping keyframes whose id is in exclude_kfs (e.g. recent & covisible).
    std::vector<KeyFrame *> query_excluding(const Features &f, const MihParams &p,
                                            const std::unordered_set<long> &exclude_kfs,
                                            int *best_votes = nullptr) const;

    // Ratio-tested 1-to-1 matching of f against kb and its top covisible neighbors.
    static void match_neighborhood(const Features &f, const KeyFrame *kb, const MihParams &p,
                                   std::vector<std::pair<int, MapPoint *>> *matches);

    // Deterministic PnP RANSAC with mandatory positive-depth check (rejects EPnP mirror poses,
    // falling back to AP3P). Saves and restores cv::theRNG() state.
    static bool solve_pnp(const Features &f, const std::vector<std::pair<int, MapPoint *>> &matches,
                          const PinholeCamera &cam, const MihParams &p, int min_inliers, uint64_t rng_seed,
                          SE3 *T_cw, std::vector<std::pair<int, MapPoint *>> *inliers);

private:
    struct FlatDesc {
        uint64_t w[4];
        int pt_idx = -1;
    };
    int chunk_bits_ = 16;        // 12 (21x4K = 672KB), 14 (18x16K = 2.25MB), 16 (16x64K = 8MB)
    int n_chunks_ = 16;
    size_t num_buckets_ = 16u * 65536u;
    int max_desc_per_pt_ = 0;    // 0 = all descriptors per point; N > 0 = cap at first N descriptors
    std::vector<KeyFrame *> kfs_;
    std::unordered_map<long, int> kf_idx_;
    std::vector<MapPoint *> pts_;
    std::unordered_map<long, int> pt_idx_;
    std::vector<int> pt_ndesc_;  // number of descriptors already indexed per point
    std::vector<FlatDesc> descs_;
    // Flat direct-indexed hash table (allocated lazily on first add_point):
    // key = (chunk << 16) | (b0 << 8) | b1 -> singly-linked list of descriptor indices.
    std::vector<int> head_;
    std::vector<int> bucket_sz_;
    std::vector<int> next_;
    std::vector<int> entry_desc_;
    // Reusable scratch buffers for zero-allocation queries.
    mutable std::vector<int> seen_;
    mutable int seen_epoch_ = 0;
    mutable std::vector<int> votes_;
    mutable std::vector<uint8_t> kf_excl_;
};

}  // namespace ls
#endif
