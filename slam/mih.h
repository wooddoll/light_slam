// Multi-Index Hashing (MIH) for pose-free map relocalization and loop candidate search
// (dev_plan 2.6, M4).
//
// Algorithm adapted from vio_test pipeline/map.cpp (Map::mih_update, Map::associate_free,
// commit 7c6288e), extended for light_slam's multi-descriptor MapPoints (K <= 4),
// stop-bucket latency caps, and PnP depth-sign verification (reports/M4.md 2).
#ifndef LIGHT_SLAM_MIH_H
#define LIGHT_SLAM_MIH_H

#include <cstdint>
#include <unordered_map>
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
    double pnp_reproj_px = 4.0;
    int pnp_iters = 200;
};

class MihIndex {
public:
    void build(const Map &map);
    void clear();
    bool empty() const { return pts_.empty(); }
    size_t n_points() const { return pts_.size(); }
    size_t n_buckets() const { return buckets_.size(); }

    // Return up to p.top_k candidate keyframes (deterministic id-ordered tie-breaks).
    std::vector<KeyFrame *> query(const Features &f, const MihParams &p, int *best_votes = nullptr) const;

    // Ratio-tested 1-to-1 matching of f against kb and its top covisible neighbors.
    static void match_neighborhood(const Features &f, const KeyFrame *kb, const MihParams &p,
                                   std::vector<std::pair<int, MapPoint *>> *matches);

    // Deterministic PnP RANSAC with mandatory positive-depth check (rejects EPnP mirror poses,
    // falling back to AP3P). Saves and restores cv::theRNG() state.
    static bool solve_pnp(const Features &f, const std::vector<std::pair<int, MapPoint *>> &matches,
                          const PinholeCamera &cam, const MihParams &p, int min_inliers, uint64_t rng_seed,
                          SE3 *T_cw, std::vector<std::pair<int, MapPoint *>> *inliers);

private:
    std::vector<KeyFrame *> kfs_;
    std::unordered_map<long, int> kf_idx_;
    std::vector<MapPoint *> pts_;
    // chunk key = (chunk << 16) | (b0 << 8) | b1 -> list of indices into pts_
    std::unordered_map<uint32_t, std::vector<int>> buckets_;
};

}  // namespace ls
#endif
