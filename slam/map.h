// Map: keyframes, map points with several descriptors, covisibility graph (dev_plan 2.2, M1).
//
// Storage: the Map owns every KeyFrame and MapPoint (unique_ptr, never freed during a run; bad
// ones are flagged). Iteration is always in id order so runs are deterministic.
#ifndef LIGHT_SLAM_MAP_H
#define LIGHT_SLAM_MAP_H

#include <algorithm>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include "orb_features.h"
#include "geometry.h"

namespace ls {

class KeyFrame;

// Ordering of keyframe / map point keyed containers by id, never by address: heap addresses
// shift with unrelated allocations (e.g. the output path length), and a pointer order changed
// the BA parameter order and floating-point sums, so identical runs differed (2026-12-06).
struct ById {
    template <class T>
    bool operator()(const T *a, const T *b) const { return a->id < b->id; }
};
template <class K, class V>
using IdMap = std::map<K *, V, ById>;

// Cache-friendly sorted flat map keyed by K::id (exact same deterministic id order as IdMap,
// zero per-entry heap allocations; ideal for MapPoint::obs and KeyFrame::covis).
template <class K, class V>
class FlatIdMap {
public:
    using value_type = std::pair<K *, V>;
    using iterator = typename std::vector<value_type>::iterator;
    using const_iterator = typename std::vector<value_type>::const_iterator;

    iterator begin() { return v_.begin(); }
    iterator end() { return v_.end(); }
    const_iterator begin() const { return v_.begin(); }
    const_iterator end() const { return v_.end(); }
    size_t size() const { return v_.size(); }
    bool empty() const { return v_.empty(); }
    void clear() { v_.clear(); }
    void reserve(size_t n) { v_.reserve(n); }
    void swap(FlatIdMap &o) noexcept { v_.swap(o.v_); }
    const std::vector<value_type> &vec() const { return v_; }
    void assign_sorted(std::vector<value_type> &&sorted) { v_ = std::move(sorted); }

    iterator find(K *k)
    {
        const long kid = k->id;
        auto it = lower_bound_id(kid);
        return (it != v_.end() && it->first->id == kid) ? it : v_.end();
    }
    const_iterator find(K *k) const
    {
        const long kid = k->id;
        auto it = lower_bound_id(kid);
        return (it != v_.end() && it->first->id == kid) ? it : v_.end();
    }
    size_t count(K *k) const { return find(k) != v_.end() ? 1 : 0; }
    V &at(K *k)
    {
        auto it = find(k);
        if (it == v_.end()) throw std::out_of_range("FlatIdMap::at");
        return it->second;
    }
    const V &at(K *k) const
    {
        auto it = find(k);
        if (it == v_.end()) throw std::out_of_range("FlatIdMap::at");
        return it->second;
    }
    V &operator[](K *k)
    {
        const long kid = k->id;
        auto it = lower_bound_id(kid);
        if (it != v_.end() && it->first->id == kid) return it->second;
        return v_.emplace(it, k, V{})->second;
    }
    bool set(K *k, const V &val)
    {
        const long kid = k->id;
        auto it = lower_bound_id(kid);
        if (it != v_.end() && it->first->id == kid) {
            if (it->second == val) return false;
            it->second = val;
            return true;
        }
        v_.emplace(it, k, val);
        return true;
    }
    size_t erase(K *k)
    {
        auto it = find(k);
        if (it == v_.end()) return 0;
        v_.erase(it);
        return 1;
    }
    iterator erase(iterator it) { return v_.erase(it); }

private:
    iterator lower_bound_id(long kid)
    {
        if (v_.size() <= 12) {
            auto it = v_.begin();
            while (it != v_.end() && it->first->id < kid) ++it;
            return it;
        }
        return std::lower_bound(v_.begin(), v_.end(), kid,
                                [](const value_type &a, long id) { return a.first->id < id; });
    }
    const_iterator lower_bound_id(long kid) const
    {
        if (v_.size() <= 12) {
            auto it = v_.begin();
            while (it != v_.end() && it->first->id < kid) ++it;
            return it;
        }
        return std::lower_bound(v_.begin(), v_.end(), kid,
                                [](const value_type &a, long id) { return a.first->id < id; });
    }
    std::vector<value_type> v_;
};

struct MapParams {
    int max_desc = 4;              // descriptors kept per point (dev_plan 2.2: K <= 4)
    double desc_angle_deg = 30.0;  // add a descriptor if the view differs by more than this ...
    double desc_dist_ratio = 0.0;  // ... or distance ratio exceeds this (> 1.0 enables angle+log-dist diversity; 0 = off)
    int desc_hamming = 35;         // ... or its distance to all stored ones exceeds this
    bool replace_clean = false;    // TODO L94: enforce diversity + recompute normal/depth in Map::replace
};

class MapPoint {
public:
    struct Desc {
        uint8_t d[32];
        Vec3 n;             // unit viewing direction (point - camera centre) when stored
        double dist = 0;    // distance when stored
        int octave = 0;
    };

    long id = 0;
    int lineage = 0;  // submap lineage id (0 = active map; incremented for merged submaps in Map::merge_from)
    Vec3 X = Vec3::Zero();
    std::vector<Desc> descs;
    FlatIdMap<KeyFrame, int> obs;  // keyframe -> keypoint index (id order)
    KeyFrame *ref = nullptr;        // keyframe that created it
    long first_kf = 0;
    int n_visible = 1, n_found = 1, n_consec_miss = 0;
    bool bad = false;
    bool bearing_only = false;  // far/low-parallax unit world bearing in X (rotation-only until promoted)
    bool is_close = false;      // close-range point: short-term tracking only, excluded from MIH & multi-desc (dev_plan 2.10)
    bool is_floor = false;      // floor-band point: short-term tracking only, excluded from MIH & multi-desc (dev_plan 2.10)
    MapPoint *replaced = nullptr;
    // viewing statistics (ORB-SLAM: scale invariance range and mean normal)
    Vec3 normal = Vec3::UnitZ();
    double min_dist = 0, max_dist = 0;
    long last_frame_seen = -1, track_frame = -1, local_for = -1, fuse_for = -1;  // bookkeeping (frame / keyframe ids)

    std::vector<std::pair<KeyFrame *, int>> sorted_obs() const;
    double found_ratio() const { return (double)n_found / n_visible; }
    // smallest Hamming distance between d and the 1-2 stored descriptors closest in viewing
    // direction (and log-distance when dist > 0 && dist_weight > 0) to view; all descriptors if view is zero
    int distance(const uint8_t *d, const Vec3 &view, double dist = 0.0, double dist_weight = 0.0) const;
    int predict_level(double dist, const Pyramid &pyr) const;
};

class KeyFrame {
public:
    long id = 0, frame_id = 0;
    int lineage = 0;  // submap lineage id (0 = active map; incremented for merged submaps in Map::merge_from)
    double t = 0;
    SE3 T_cw;
    std::shared_ptr<const Features> f;
    std::vector<MapPoint *> mps;
    bool bad = false;
    FlatIdMap<KeyFrame, int> covis;             // weights (id order)
    std::vector<KeyFrame *> ordered;            // by weight desc, then id
    long local_ba_for = -1, fixed_ba_for = -1, local_track_for = -1, fuse_for = -1;
    // visual-inertial state (vi.init, M3): world velocity (m/s), biases; valid after the alignment
    bool has_imu = false;
    bool loop_skip = false;  // created shortly after a wheel-bridge bootstrap: kept out of loop search and the MIH index
    bool wb_bootstrap = false;  // part of a wheel-bridge Tier-2 bootstrap pair (kf1, kf2)
    bool imu_break = false;  // do not link an IMU factor to the temporal predecessor (e.g. after relocalization)
    bool imu_gap = false;    // created right after a gap > vi.ba_max_dt (pending short-interval velocity init)
    bool imu_after_gap = false;  // first normal KF after an imu_gap KF (for optional local covariance relaxation)
    std::optional<double> imu_link_from;  // predecessor of a propagated or cull-composed IMU link
    bool still = false;  // created while the camera was still (vi.zupt): zero-velocity prior
    bool loop_anchor = false;  // endpoint of an accepted loop closure edge (protected by kfcull.cell_protect)
    bool has_wheel = false;
    double wheel_vx = 0.0, wheel_wz = 0.0;
    // 2D LiDAR ICP pose & world (x, y, yaw) Hessian for Local BA RelPoseCost (dev_plan 2.7)
    bool has_lidar2d = false;
    SE3 T_wb_lidar;
    Mat3 lidar_Lambda = Mat3::Zero();
    int lidar_n_inl = 0;
    std::vector<Vec3> lidar_pts;  // compact subsampled body-frame 2D scan for LiDAR loop closure
    Vec3 v = Vec3::Zero(), ba = Vec3::Zero(), bg = Vec3::Zero();
    bool has_ba_sigma = false;
    Vec3 ba_sigma = Vec3::Zero();  // per-axis marginal std of ba (m/s^2) from local BA reduced Hessian

    std::vector<KeyFrame *> best_covis(int n) const;
    void compose_imu_link(const KeyFrame &prev, const KeyFrame &removed);
    int n_tracked(int min_obs) const;
    double median_depth() const;
};

struct MapMeta {
    bool vi_done = false;
    bool has_bias = false;
    Vec3 ba = Vec3::Zero();
    Vec3 bg = Vec3::Zero();
};

class Map {
public:
    KeyFrame *new_keyframe();
    MapPoint *new_point(const Vec3 &X, KeyFrame *ref);

    // observation bookkeeping (both directions)
    void add_obs(MapPoint *p, KeyFrame *k, int idx);
    void erase_obs(MapPoint *p, KeyFrame *k);  // point becomes bad below 2 observations
    void set_bad(MapPoint *p);
    void set_bad(KeyFrame *k);
    void replace(MapPoint *p, MapPoint *by, const Pyramid *pyr = nullptr);  // p's observations move to by (fuse)

    // descriptors and viewing statistics from the observations (dev_plan 2.2 rule)
    void add_descriptor(MapPoint *p, KeyFrame *k, int idx, const Pyramid &pyr) const;
    void update_normal_depth(MapPoint *p, const Pyramid &pyr) const;
    void update_covis(KeyFrame *k) const;
    void update_covis_batch(const std::vector<KeyFrame *> &kfs) const;

    std::vector<KeyFrame *> keyframes() const;  // good ones, id order
    std::vector<MapPoint *> points() const;
    size_t n_keyframes() const;
    size_t total_allocated_points() const { return mps_.size(); }
    void clear();

    // rigid / Sim3 transform (X_dst = scale * R_dst_src * X_src + t_dst_src) and submap merge (M6)
    void transform(const SE3 &T_dst_src);
    void transform_sim3(const SE3 &T_dst_src, double scale);
    void merge_from(Map &src, const SE3 &T_dst_src, double scale = 1.0);

    bool save(const std::string &path, const MapMeta &meta, std::string *err) const;
    // n_levels: scale pyramid levels; stored octaves outside [0, n_levels) are rejected
    bool load(const std::string &path, const PinholeCamera &cam, int n_levels, MapMeta *meta, std::string *err);

    MapParams params;

private:
    std::vector<std::unique_ptr<KeyFrame>> kfs_;
    std::vector<std::unique_ptr<MapPoint>> mps_;
    long next_kf_ = 0, next_mp_ = 0;
};

}  // namespace ls
#endif
