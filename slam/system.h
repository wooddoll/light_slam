// Monocular visual SLAM without IMU (dev_plan M1): ORB on every frame, motion-model / reference
// keyframe tracking, local map tracking (SearchLocalPoints), keyframe insertion, and a
// synchronous local mapping step (point culling, covisible triangulation, fusion, Ceres local
// BA, keyframe culling). Deterministic: one thread, id-ordered iteration.
//
// Tracking failure: no relocalization in M1. A lost track is retried against the reference
// keyframe; after track.lost_frames frames (or at once with <= 5 keyframes) the map is reset
// ("reset at <t>" in events.log) and the system re-initializes in a new world frame.
#ifndef LIGHT_SLAM_SYSTEM_H
#define LIGHT_SLAM_SYSTEM_H

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "camera.h"
#include "config.h"
#include "frame.h"
#include "map.h"
#include "matcher.h"
#include "optimizer.h"
#include "output.h"

namespace ls {

struct SystemParams {
    OrbParams orb;
    MatchParams match;
    MapParams map;
    BaParams ba;
    int init_min_kps = 100, init_min_matches = 100, init_min_tri = 50;
    double init_min_parallax_deg = 1.0, init_window = 100.0;
    double th_motion = 15.0;
    int min_inliers = 30, lost_frames = 20;
    int reloc_kfs = 0, reloc_min_inliers = 50;
    bool vel_dt = false;          // motion model scaled by the frame gap (dropped frames)
    double jump_ratio = 0;        // suspect pose: step > ratio x predicted step (0 = off) ...
    double jump_floor = 0.005;    // ... and step > floor x reference median depth
    int jump_max = 3;             // consecutive suspect frames before one is accepted anyway  // relocalization candidates (0 = off), acceptance
    int kf_min_frames = 0, kf_max_frames = 20;
    double kf_weak_ratio = 0;
    int kf_young_kfs = 0;
    double kf_min_baseline = 0;  // keyframe gate: baseline to the last keyframe / its median depth
    double kf_ref_ratio = 0.9;
    int tri_neighbors = 20;
    double tri_min_parallax_deg = 1.0;
    double tri_min_baseline = 0.03, tri_min_baseline_starved = 0.01;
    int tri_starve_points = 150;
    int cull_min_obs = 3;
    double cull_found_ratio = 0.25;
    double kf_redundant = 0.9;
    int local_kf_max = 80;
    bool diag_points = false;  // points.csv: new points and final observations (GT depth check)

    static void declare(Config *c);
    static SystemParams from(const Config &c);
};

class System {
public:
    System(const Camera &cam, const SystemParams &p, Output *out);
    // one image; returns true and the body pose (world = first camera of the current map) when
    // tracking is good
    bool track(double t, const cv::Mat &img, SE3 *T_wb);
    void finish();  // final keyframe trajectory into kf_traj.txt

    static std::vector<std::string> timing_columns();

private:
    enum class State { NotInit, Ok, Lost };

    void initialize();
    bool track_motion();
    bool track_reference();
    bool relocalize();  // lost: match the reference keyframe's neighbours and recent keyframes
    bool track_local_map();
    void update_local_map();
    void search_local_points();
    bool need_keyframe() const;
    KeyFrame *create_keyframe();
    void local_mapping(KeyFrame *kf);
    void cull_points(KeyFrame *kf);
    int create_points(KeyFrame *kf);
    void fuse_neighbors(KeyFrame *kf);
    void cull_keyframes(KeyFrame *kf);
    void reset(const std::string &reason);
    void dump_keyframes();
    void dump_points();  // diag_points: final observations of the current map's points

    SystemParams p_;
    PinholeCamera cam_;
    Pyramid pyr_;
    Matcher matcher_;
    Output *out_;
    Map map_;
    State state_ = State::NotInit;
    long frame_id_ = 0;
    Frame cur_, last_;
    bool have_last_ = false, have_vel_ = false;
    SE3 vel_;
    double vel_dt_ = 0;  // time span of vel_
    int n_suspect_ = 0;  // consecutive suspect frames
    SE3 predict() const;  // motion model pose of cur_ from last_
    // initialization
    bool have_init_ref_ = false;
    Frame init_ref_;
    // tracking
    KeyFrame *ref_kf_ = nullptr;
    long last_kf_frame_ = 0;
    KeyFrame *last_kf_ = nullptr;  // most recent keyframe (geometric keyframe gate)
    int lost_count_ = 0;
    int map_no_ = 0;  // maps started so far (point ids restart with each map)
    int n_inliers_ = 0;
    std::vector<KeyFrame *> local_kfs_;
    std::vector<MapPoint *> local_mps_;
    std::deque<MapPoint *> recent_mps_;
};

}  // namespace ls
#endif
