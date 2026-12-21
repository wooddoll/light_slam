// Descriptor matching (ORB-SLAM style, without a vocabulary): projection searches against
// frames and the local map, initialization window search, epipolar search for triangulation,
// and map point fusion.
#ifndef LIGHT_SLAM_MATCHER_H
#define LIGHT_SLAM_MATCHER_H

#include <vector>

#include "camera.h"
#include "frame.h"
#include "map.h"

namespace ls {

struct MatchParams {
    int th_high = 100, th_low = 50;
    double ratio_local = 0.8;  // Lowe ratio between the best and second best map point candidates
    double ratio_init = 0.9;
    double ratio_tri = 0.8;
    bool check_orientation = true;
    int level_win = 1;  // octave window [lvl - w, lvl + w - 1] (w = detection level step; 1: ORB [lvl - 1, lvl])
    double desc_dist_weight = 0.0;  // > 0: weight for |log(d_q / d_i)| in MapPoint::distance() (dev_plan 2.10)
};

class Matcher {
public:
    Matcher(const PinholeCamera &cam, const Pyramid &pyr, const MatchParams &p) : cam_(cam), pyr_(pyr), p_(p) {}

    // last frame's points projected into cur (pose cur.T_cw); radius th * scale(octave)
    int search_by_projection(Frame &cur, const Frame &last, double th) const;
    // local map points projected into the frame; only points with track_frame == cur.id
    // (visibility already checked) and not yet matched
    int search_local(Frame &cur, const std::vector<MapPoint *> &pts, double th) const;
    // brute-force matching of a frame against the map points of a keyframe (reference KF
    // tracking and recovery, no pose prior)
    int search_keyframe(Frame &cur, const KeyFrame &kf) const;
    // initialization: features of f2 near the positions of f1's (window radius), level 0 only
    int search_init(const Features &f1, const Features &f2, double window, std::vector<int> *m12) const;
    // unmatched keypoints of k1 and k2 consistent with the epipolar geometry
    int search_triangulation(const KeyFrame &k1, const KeyFrame &k2, std::vector<std::pair<int, int>> *m) const;
    // projects pts into kf; replaces / adds observations. Returns fused + added count
    int fuse(Map &map, KeyFrame *kf, const std::vector<MapPoint *> &pts, double th) const;

    // ORB-SLAM radius factor by viewing angle
    static double radius_by_cos(double c) { return c > 0.998 ? 2.5 : 4.0; }

private:
    const PinholeCamera &cam_;
    const Pyramid &pyr_;
    MatchParams p_;
};

}  // namespace ls
#endif
