// One image in the tracker: features, pose estimate, map point associations.
#ifndef LIGHT_SLAM_FRAME_H
#define LIGHT_SLAM_FRAME_H

#include <memory>
#include <vector>

#include "orb_features.h"
#include "geometry.h"

namespace ls {

class MapPoint;
class KeyFrame;

struct Frame {
    long id = 0;
    double t = 0;
    SE3 T_cw;
    std::shared_ptr<const Features> f;
    std::vector<MapPoint *> mps;
    std::vector<bool> outlier;
    KeyFrame *ref = nullptr;

    void reset_matches()
    {
        mps.assign(f->size(), nullptr);
        outlier.assign(f->size(), false);
    }
    int n_matches() const
    {
        int n = 0;
        for (size_t i = 0; i < mps.size(); i++) n += mps[i] && !outlier[i];
        return n;
    }
};

}  // namespace ls
#endif
