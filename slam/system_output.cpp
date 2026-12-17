#include "system.h"
#include "system_internal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <stdexcept>

#include "kernel/opcount.h"
#include "kernel/pnp_kernel.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

namespace ls {

void System::dump_keyframes() { dump_keyframes(map_); }

void System::dump_keyframes(const Map &m)
{
    const bool use_gba = (&m == &map_) && p_.loop_gba > 0 && gba_commit_pg_loops_ > 0 && pg_.n_loops() == gba_commit_pg_loops_;
    const bool use_pg = !use_gba && (&m == &map_) && p_.loop_enable && pg_.n_loops() > 0;
    for (KeyFrame *k : m.keyframes()) {
        SE3 Twb = k->T_cw.inv() * cam_.T_bc.inv();
        if (use_pg) {
            const int idx = pg_.find_node(k->id);
            if (idx >= 0) Twb = pg_.pose_wb(idx);
        }
        double q[4];
        const Eigen::Quaterniond qq = Twb.q();
        q[0] = qq.w(), q[1] = qq.x(), q[2] = qq.y(), q[3] = qq.z();
        out_->kf_pose(k->t, q, Twb.t.data());
    }
}

// diag.map_dump (M4 start gate): C header once, K map kf t tx ty tz qx qy qz qw (T_cw) / F map kf idx u v octave
// point desc (keypoints, undistorted pixels, point -1 if none) / P map point X Y Z desc;desc...
void System::dump_map() { dump_map(map_, map_no_); }

void System::dump_map(const Map &m, int map_id)
{
    if (!p_.diag_map_dump) return;
    std::FILE *f = out_->aux("map_dump.csv");
    if (!f) return;
    auto hex = [&](const uint8_t *d) {
        for (int k = 0; k < 32; k++) std::fprintf(f, "%02x", d[k]);
    };
    if (!map_dump_head_) {
        // C fx fy cx cy (undistorted pixels), T_bc tx ty tz qx qy qz qw
        const Eigen::Quaterniond q = cam_.T_bc.q();
        std::fprintf(f, "C,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.8f\n", cam_.fx, cam_.fy, cam_.cx, cam_.cy, cam_.T_bc.t.x(), cam_.T_bc.t.y(), cam_.T_bc.t.z(), q.x(), q.y(), q.z(), q.w());
        map_dump_head_ = true;
    }
    for (KeyFrame *k : m.keyframes()) {
        if (k->bad) continue;
        const Eigen::Quaterniond q = k->T_cw.q();
        std::fprintf(f, "K,%d,%ld,%.9f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f,%.8f\n", map_id, k->id, k->t, k->T_cw.t.x(), k->T_cw.t.y(), k->T_cw.t.z(), q.x(), q.y(), q.z(), q.w());
        for (size_t i = 0; i < k->f->size(); i++) {
            const MapPoint *p = k->mps[i];
            std::fprintf(f, "F,%d,%ld,%zu,%.3f,%.3f,%d,%ld,", map_id, k->id, i, k->f->kpu[i].x(), k->f->kpu[i].y(), k->f->kps[i].octave, p && !p->bad ? p->id : -1L);
            hex(k->f->d((int)i));
            std::fprintf(f, "\n");
        }
    }
    for (MapPoint *p : m.points()) {
        if (p->bad) continue;
        std::fprintf(f, "P,%d,%ld,%.6f,%.6f,%.6f,", map_id, p->id, p->X.x(), p->X.y(), p->X.z());
        for (size_t j = 0; j < p->descs.size(); j++) {
            if (j) std::fprintf(f, ";");
            hex(p->descs[j].d);
        }
        std::fprintf(f, "\n");
    }
}

void System::dump_points() { dump_points(map_, map_no_); }

void System::dump_points(const Map &m, int map_id)
{
    if (!p_.diag_points) return;
    std::FILE *f = out_->aux("points.csv");
    if (!f) return;
    for (MapPoint *p : m.points()) {
        if (p->bad || p->obs.size() < 2) continue;
        const Vec3 Xr = p->ref->T_cw * p->X;
        std::fprintf(f, "e,%d,%ld,%.9f,%.6f,%zu\n", map_id, p->id, p->ref->t, Xr.z(), p->obs.size());
        for (auto &o : p->sorted_obs()) {
            const Vec2 x = cam_.normalize(o.first->f->kpu[o.second]);
            std::fprintf(f, "o,%d,%ld,%.9f,%.7f,%.7f\n", map_id, p->id, o.first->t, x.x(), x.y());
        }
    }
}

void System::write_state_row(TrackStatus st, double coast_s, const SE3 *T_wb, const Vec3 *sig_p, const Vec3 *sig_r)
{
    std::FILE *f = out_->aux("state.csv");
    if (!f) return;
    if (!state_head_) {
        std::fprintf(f, "t,state,submap_id,n_inliers,coast_s,px,py,pz,qx,qy,qz,qw,sig_px,sig_py,sig_pz,sig_rx,sig_ry,sig_rz\n");
        state_head_ = true;
    }
    double px = 0, py = 0, pz = 0, qx = 0, qy = 0, qz = 0, qw = 1;
    if (T_wb) {
        px = T_wb->t.x(), py = T_wb->t.y(), pz = T_wb->t.z();
        const Eigen::Quaterniond q = T_wb->q();
        qx = q.x(), qy = q.y(), qz = q.z(), qw = q.w();
    }
    const double spx = sig_p ? sig_p->x() : -1.0, spy = sig_p ? sig_p->y() : -1.0, spz = sig_p ? sig_p->z() : -1.0;
    const double srx = sig_r ? sig_r->x() : -1.0, sry = sig_r ? sig_r->y() : -1.0, srz = sig_r ? sig_r->z() : -1.0;
    std::fprintf(f, "%.9f,%d,%d,%d,%.4f,%.6f,%.6f,%.6f,%.7f,%.7f,%.7f,%.7f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n",
                 cur_.t, (int)st, active_submap_id_, n_inliers_, coast_s, px, py, pz, qx, qy, qz, qw, spx, spy, spz, srx, sry, srz);
}

}  // namespace ls
