// Opt-in read-only visualization observer for light_slam (default nullptr).
// When unset, zero work is performed and offline runs remain byte-identical.
#ifndef LIGHT_SLAM_VIZ_OBSERVER_H
#define LIGHT_SLAM_VIZ_OBSERVER_H

#include <cstdint>
#include <vector>

#include "geometry.h"

namespace ls {

struct VizKp {
    float u = 0.0f, v = 0.0f;
    float prev_u = 0.0f, prev_v = 0.0f;
    uint8_t type = 0;        // 0: KLT, 1: ORB, 2: Shared, 3: Outlier
    uint8_t age_obs = 0;     // observing KF count (0 if no MapPoint)
    uint8_t importance = 0;  // 0..255 combined maturity/reliability/multi-desc score
};

struct VizFrame {
    double t = 0.0;
    uint32_t frame_id = 0;
    uint8_t track_status = 0;  // 0:NotInit, 1:Ok, 2:Coast, 3:Reloc, 4:Lost
    bool zupt_still = false;
    bool is_kf = false;
    bool vi_done = false;
    SE3 T_wb;
    Vec3 mo_t = Vec3::Zero();
    double mo_yaw = 0.0;
    Vec3 vel = Vec3::Zero();
    Vec3 ba = Vec3::Zero();
    Vec3 bg = Vec3::Zero();
    std::vector<VizKp> kps;
    uint32_t n_total_kfs = 0;
    uint32_t n_total_mps = 0;
    uint32_t n_loops = 0;
    float bg_last_ms = 0.0f;
    float gba_last_ms = 0.0f;
    bool gba_running = false;
};

struct VizKf {
    uint32_t id = 0;
    SE3 T_wb;
    uint8_t role = 0;  // 0:Normal, 1:LocalBA, 2:FixedBA, 3:Current(Ref)KF, 4:LastKF
};

struct VizCovis {
    uint32_t a = 0, b = 0, weight = 0;
};

struct VizMp {
    uint32_t id = 0;
    float x = 0.0f, y = 0.0f, z = 0.0f;
    uint8_t n_desc = 1;
    uint8_t n_obs = 1;
    uint8_t flags = 0;       // bit0: active, bit1: bearing_only
    uint8_t importance = 0;  // 0..255 same score as VizKp for identical 2D/3D coloring
};

struct VizMap {
    uint32_t map_epoch = 0;
    std::vector<VizKf> kfs;
    std::vector<uint32_t> kf_remove;
    std::vector<VizCovis> covis;
    std::vector<VizMp> mps;
    std::vector<uint32_t> mp_remove;
};

struct VizRevisitEvent {
    double t = 0.0;
    uint32_t cur_kf_id = 0;
    uint32_t mih_votes = 0;
    bool is_reloc = false;
    std::vector<uint32_t> match_kfs;
    std::vector<uint32_t> match_mps;
};

struct VizLoopEvent {
    double t = 0.0;
    uint8_t kind = 0;  // 0: Loop, 1: GBA
    uint32_t kf_cur = 0;
    uint32_t kf_match = 0;
    uint32_t n_inliers = 0;
    float dp_norm = 0.0f;
    float dyaw_deg = 0.0f;
    std::vector<std::pair<uint32_t, SE3>> kf_poses;
};

enum class VizTimingLane : uint8_t { Frontend = 1, Keyframe = 2, GlobalBA = 3 };

class VizObserver {
public:
    virtual ~VizObserver() = default;
    virtual void on_frame(const VizFrame &f) = 0;
    virtual void on_map(const VizMap &m, bool full_sync) = 0;
    virtual void on_revisit(const VizRevisitEvent &) {}
    virtual void on_loop(const VizLoopEvent &) {}
    // Keyframe/GBA workers may call this concurrently; the observer must be thread-safe.
    virtual void on_timing(VizTimingLane, float /*ms*/) {}
    virtual void on_reset(uint32_t /*map_epoch*/) {}
};

}  // namespace ls

#endif  // LIGHT_SLAM_VIZ_OBSERVER_H
