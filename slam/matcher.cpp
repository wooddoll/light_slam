#include "matcher.h"

#include <algorithm>
#include <cmath>

namespace ls {
namespace {
constexpr int HIST = 30;

// rotation consistency: keep the three most populated orientation-difference bins
struct RotHist {
    std::vector<int> bins[HIST];
    void add(double a1, double a2, int idx)
    {
        if (a1 < 0 || a2 < 0) return;  // unoriented/KLT keypoints (-1)
        double r = std::fmod(a1 - a2, 360.0);
        if (r < 0) r += 360.0;
        int b = (int)std::lround(r * HIST / 360.0);
        if (b < 0 || b >= HIST) b = 0;
        bins[b].push_back(idx);
    }
    // indices in the bins outside the top three
    std::vector<int> rejects() const
    {
        int i1 = -1, i2 = -1, i3 = -1, m1 = 0, m2 = 0, m3 = 0;
        for (int i = 0; i < HIST; i++) {
            const int s = (int)bins[i].size();
            if (s > m1) m3 = m2, i3 = i2, m2 = m1, i2 = i1, m1 = s, i1 = i;
            else if (s > m2) m3 = m2, i3 = i2, m2 = s, i2 = i;
            else if (s > m3) m3 = s, i3 = i;
        }
        if (m2 < 0.1 * m1) i2 = -1;
        if (m3 < 0.1 * m1) i3 = -1;
        std::vector<int> out;
        for (int i = 0; i < HIST; i++)
            if (i != i1 && i != i2 && i != i3) out.insert(out.end(), bins[i].begin(), bins[i].end());
        return out;
    }
};
}  // namespace

int Matcher::search_by_projection(Frame &cur, const Frame &last, double th) const
{
    int n = 0;
    RotHist hist;
    const Vec3 Ow = cur.T_cw.center();
    for (size_t i = 0; i < last.mps.size(); i++) {
        MapPoint *p = last.mps[i];
        if (!p || p->bad || last.outlier[i]) continue;
        const Vec3 Xc = p->bearing_only ? Vec3(cur.T_cw.R * p->X) : (cur.T_cw * p->X);
        if (Xc.z() <= 0) continue;
        const Vec2 u = cam_.project(Xc);
        if (!cam_.in_bounds(u)) continue;
        const int lo = last.f->kps[i].octave;
        const double r = th * pyr_.s[lo];
        const auto cand = cur.f->in_area(u.x(), u.y(), r, std::max(0, lo - 1), lo + 1);
        const Vec3 v = p->X - Ow;
        const double dist = p->bearing_only ? 0.0 : v.norm();
        const Vec3 view = p->bearing_only ? p->X : (dist > 0 ? Vec3(v / dist) : Vec3::UnitZ());
        int best = 256, bi = -1;
        for (int j : cand) {
            if (cur.mps[j] && cur.mps[j]->obs.size() > 0) continue;
            const int d = p->distance(cur.f->d(j), view, dist, p_.desc_dist_weight);
            if (d < best) best = d, bi = j;
        }
        if (bi >= 0 && best <= p_.th_high) {
            cur.mps[bi] = p;
            cur.outlier[bi] = false;
            n++;
            if (p_.check_orientation) hist.add(last.f->kps[i].angle, cur.f->kps[bi].angle, bi);
        }
    }
    if (p_.check_orientation)
        for (int j : hist.rejects()) cur.mps[j] = nullptr, n--;
    return n;
}

int Matcher::search_local(Frame &cur, const std::vector<MapPoint *> &pts, double th) const
{
    int n = 0;
    const Vec3 Ow = cur.T_cw.center();
    for (MapPoint *p : pts) {
        if (p->bad || p->track_frame != cur.id || p->last_frame_seen == cur.id) continue;
        const Vec3 Xc = p->bearing_only ? Vec3(cur.T_cw.R * p->X) : (cur.T_cw * p->X);
        if (Xc.z() <= 0) continue;  // behind the camera (a motion-model pose can put points there)
        const Vec2 u = cam_.project(Xc);
        int lvl = 0;
        double r = 0, dist = 0.0;
        Vec3 view;
        if (p->bearing_only) {
            lvl = p->descs.empty() ? 0 : p->descs[0].octave;
            r = th * pyr_.s[cur.f->single_level ? 0 : lvl];
            view = p->X;
        } else {
            const Vec3 v = p->X - Ow;
            dist = v.norm();
            lvl = p->predict_level(dist, pyr_);
            r = th * radius_by_cos(p->normal.dot(v / dist)) * pyr_.s[cur.f->single_level ? 0 : lvl];
            view = v / dist;
        }
        const int w = p_.level_win;
        const auto cand = cur.f->in_area(u.x(), u.y(), r, std::max(0, lvl - w), lvl + w - 1);
        int best = 256, second = 256, bi = -1, blvl = -1, slvl = -1;
        for (int j : cand) {
            if (cur.mps[j] && cur.mps[j]->obs.size() > 0) continue;
            const int d = p->distance(cur.f->d(j), view, dist, p_.desc_dist_weight);
            if (d < best) second = best, slvl = blvl, best = d, bi = j, blvl = cur.f->kps[j].octave;
            else if (d < second) second = d, slvl = cur.f->kps[j].octave;
        }
        if (bi < 0 || best > p_.th_high) continue;
        if (blvl == slvl && best > p_.ratio_local * second) continue;
        cur.mps[bi] = p;
        cur.outlier[bi] = false;
        n++;
    }
    return n;
}

int Matcher::search_keyframe(Frame &cur, const KeyFrame &kf) const
{
    int n = 0;
    RotHist hist;
    std::vector<int> best_for(cur.f->size(), 256), src_for(cur.f->size(), -1);
    for (size_t i = 0; i < kf.mps.size(); i++) {
        MapPoint *p = kf.mps[i];
        if (!p || p->bad) continue;
        int best = 256, second = 256, bi = -1;
        for (int j = 0; j < (int)cur.f->size(); j++) {
            const int d = hamming(kf.f->d((int)i), cur.f->d(j));
            if (d < best) second = best, best = d, bi = j;
            else if (d < second) second = d;
        }
        if (bi < 0 || best > p_.th_low || best > 0.7 * second || best >= best_for[bi]) continue;
        if (src_for[bi] >= 0) n--;
        best_for[bi] = best;
        src_for[bi] = (int)i;
        cur.mps[bi] = p;
        cur.outlier[bi] = false;
        n++;
    }
    // orientation votes only for the surviving match of each keypoint: a replaced match must not
    // leave a stale entry that could reject its successor
    if (p_.check_orientation) {
        for (int j = 0; j < (int)src_for.size(); j++)
            if (src_for[j] >= 0) hist.add(kf.f->kps[src_for[j]].angle, cur.f->kps[j].angle, j);
        for (int j : hist.rejects()) cur.mps[j] = nullptr, n--;
    }
    return n;
}

int Matcher::search_init(const Features &f1, const Features &f2, double window, std::vector<int> *m12) const
{
    m12->assign(f1.size(), -1);
    std::vector<int> m21(f2.size(), -1), dist21(f2.size(), 256);
    RotHist hist;
    int n = 0;
    for (int i = 0; i < (int)f1.size(); i++) {
        if (f1.kps[i].octave > 0) continue;
        const auto cand = f2.in_area(f1.kpu[i].x(), f1.kpu[i].y(), window, 0, 0);
        int best = 256, second = 256, bi = -1;
        for (int j : cand) {
            const int d = hamming(f1.d(i), f2.d(j));
            if (d > dist21[j]) continue;
            if (d < best) second = best, best = d, bi = j;
            else if (d < second) second = d;
        }
        if (bi < 0 || best > p_.th_low || best >= p_.ratio_init * second) continue;
        if (m21[bi] >= 0) (*m12)[m21[bi]] = -1, n--;
        (*m12)[i] = bi, m21[bi] = i, dist21[bi] = best;
        n++;
        if (p_.check_orientation) hist.add(f1.kps[i].angle, f2.kps[bi].angle, i);
    }
    if (p_.check_orientation)
        for (int i : hist.rejects())
            if ((*m12)[i] >= 0) (*m12)[i] = -1, n--;
    return n;
}

int Matcher::search_triangulation(const KeyFrame &k1, const KeyFrame &k2, std::vector<std::pair<int, int>> *m) const
{
    // fundamental matrix in undistorted pixels: F = K^-T [t]x R K^-1, T_21 = T2 * T1^-1
    const SE3 T21 = k2.T_cw * k1.T_cw.inv();
    Mat3 K;
    K << cam_.fx, 0, cam_.cx, 0, cam_.fy, cam_.cy, 0, 0, 1;
    const Mat3 Ki = K.inverse();
    const Mat3 F = Ki.transpose() * skew(T21.t) * T21.R * Ki;
    // epipole of k1 in k2 (camera centre of k1 projected)
    const Vec3 C1 = k2.T_cw * k1.T_cw.center();
    const bool has_ep = C1.z() > 1e-6;
    const Vec2 ep = has_ep ? cam_.project(C1) : Vec2(0, 0);

    const Features &f1 = *k1.f, &f2 = *k2.f;
    std::vector<int> m21(f2.size(), -1), d21(f2.size(), 256), m12(f1.size(), -1);
    std::vector<int> free2;
    for (int j = 0; j < (int)f2.size(); j++)
        if (!k2.mps[j]) free2.push_back(j);
    RotHist hist;
    for (int i = 0; i < (int)f1.size(); i++) {
        if (k1.mps[i]) continue;
        const Vec3 x1(f1.kpu[i].x(), f1.kpu[i].y(), 1.0);
        const Vec3 l = F * x1;  // line in k2
        const double ln = l.head<2>().squaredNorm();
        if (ln <= 0) continue;
        int best = 256, second = 256, bi = -1;
        for (int j : free2) {
            const int d = hamming(f1.d(i), f2.d(j));
            if (d > p_.th_low || d >= second) continue;
            const Vec2 &u2 = f2.kpu[j];
            const double num = l.x() * u2.x() + l.y() * u2.y() + l.z();
            if (num * num / ln > 3.84 * pyr_.s2[f2.kps[j].octave]) continue;
            if (has_ep) {  // too close to the epipole: depth ill-conditioned
                const double dx = ep.x() - u2.x(), dy = ep.y() - u2.y();
                if (dx * dx + dy * dy < 100 * pyr_.s[f2.kps[j].octave]) continue;
            }
            if (d < best) second = best, best = d, bi = j;
            else if (d < second) second = d;
        }
        if (bi < 0 || (second < 256 && best > p_.ratio_tri * second)) continue;
        if (best >= d21[bi]) continue;
        if (m21[bi] >= 0) m12[m21[bi]] = -1;
        m21[bi] = i, d21[bi] = best, m12[i] = bi;
    }
    for (int i = 0; i < (int)f1.size(); i++)
        if (m12[i] >= 0 && p_.check_orientation) hist.add(f1.kps[i].angle, f2.kps[m12[i]].angle, i);
    if (p_.check_orientation)
        for (int i : hist.rejects()) m12[i] = -1;
    m->clear();
    for (int i = 0; i < (int)f1.size(); i++)
        if (m12[i] >= 0) m->push_back({i, m12[i]});
    return (int)m->size();
}

int Matcher::fuse(Map &map, KeyFrame *kf, const std::vector<MapPoint *> &pts, double th) const
{
    int n = 0;
    const Vec3 Ow = kf->T_cw.center();
    const Mat3 &R = kf->T_cw.R;
    const Vec3 &t = kf->T_cw.t;
    const bool single_lvl = kf->f->single_level;
    std::vector<int> cand;
    cand.reserve(64);
    for (MapPoint *p : pts) {
        if (!p || p->bad || p->obs.count(kf)) continue;
        int lvl = 0;
        double dist = 0.0;
        Vec3 view;
        Vec3 Xc;
        if (p->bearing_only) {
            Xc = R * p->X;
            if (Xc.z() <= 0) continue;
            lvl = p->descs.empty() ? 0 : p->descs[0].octave;
            view = p->X;
        } else {
            const double z = R(2, 0) * p->X.x() + R(2, 1) * p->X.y() + R(2, 2) * p->X.z() + t.z();
            if (z <= 0) continue;
            const Vec3 v = p->X - Ow;
            const double dist2 = v.squaredNorm();
            const double dmin = 0.8 * p->min_dist, dmax = 1.2 * p->max_dist;
            if (dist2 < dmin * dmin || dist2 > dmax * dmax) continue;
            dist = std::sqrt(dist2);
            if (p->normal.dot(v) < 0.5 * dist) continue;
            Xc = Vec3(R(0, 0) * p->X.x() + R(0, 1) * p->X.y() + R(0, 2) * p->X.z() + t.x(),
                      R(1, 0) * p->X.x() + R(1, 1) * p->X.y() + R(1, 2) * p->X.z() + t.y(),
                      z);
            lvl = p->predict_level(dist, pyr_);
            view = v / dist;
        }
        const Vec2 u = cam_.project(Xc);
        if (!cam_.in_bounds(u)) continue;
        const double r = th * pyr_.s[single_lvl ? 0 : lvl];
        const int min_lvl = single_lvl ? -1 : lvl - p_.level_win;
        const int max_lvl = single_lvl ? -1 : lvl + p_.level_win - 1;
        kf->f->in_area(u.x(), u.y(), r, &cand, min_lvl, max_lvl);
        if (cand.empty()) continue;
        int best = 256, bi = -1;
        for (int j : cand) {
            const int o = kf->f->kps[j].octave;
            const Vec2 e = kf->f->kpu[j] - u;
            if (e.squaredNorm() * pyr_.inv_s2[o] > 5.99) continue;
            const int d = p->distance(kf->f->d(j), view, p->bearing_only ? 0.0 : dist, p_.desc_dist_weight);
            if (d < best) best = d, bi = j;
        }
        if (bi < 0 || best > p_.th_low) continue;
        MapPoint *q = kf->mps[bi];
        if (q && !q->bad) {
            if (p->bearing_only && !q->bearing_only) map.replace(p, q, &pyr_);
            else if (!p->bearing_only && q->bearing_only) map.replace(q, p, &pyr_);
            else if (q->obs.size() > p->obs.size()) map.replace(p, q, &pyr_);
            else map.replace(q, p, &pyr_);
        } else {
            map.add_obs(p, kf, bi);
            map.add_descriptor(p, kf, bi, pyr_);
        }
        n++;
    }
    return n;
}

}  // namespace ls
