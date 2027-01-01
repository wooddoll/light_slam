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
        const auto q = cam_.search_projection(Xc);
        if (!cam_.search_visible(q.center)) continue;
        const int lo = last.f->kps[i].octave;
        const double r = th * pyr_.s[lo];
        std::vector<int> cand;
        cur.f->in_projection(q, r, &cand, std::max(0, lo - 1), lo + 1);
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
        const auto q = cam_.search_projection(Xc);
        if (cam_.raw_search && !cam_.search_visible(q.center)) continue;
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
        std::vector<int> cand;
        cur.f->in_projection(q, r, &cand, std::max(0, lvl - w), lvl + w - 1);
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
        const Vec2 center = f1.grid_point(i);
        const auto cand = f2.in_area(center.x(), center.y(), window);
        int best = 256, second = 256, bi = -1;
        for (int j : cand) {
            if (!f2.single_level && f2.kps[j].octave != 0) continue;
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
    const int n1 = (int)f1.size(), n2 = (int)f2.size();
    std::vector<int> m21(n2, -1), d21(n2, 256), m12(n1, -1);

    // Precompute epipole-filtered free keypoints of k2 in flat SoA arrays.
    std::vector<int> free_j;
    std::vector<double> free_x, free_y, free_thr;
    std::vector<const uint8_t *> free_d;
    free_j.reserve(n2);
    free_x.reserve(n2);
    free_y.reserve(n2);
    free_thr.reserve(n2);
    free_d.reserve(n2);
    double xmin = 1e18, xmax = -1e18, ymin = 1e18, ymax = -1e18, max_thr = 0.0;
    for (int j = 0; j < n2; j++) {
        if (k2.mps[j]) continue;
        const Vec2 &u2 = f2.kpu[j];
        const int oct = f2.kps[j].octave;
        if (has_ep) {  // too close to the epipole: depth ill-conditioned
            const double dx = ep.x() - u2.x(), dy = ep.y() - u2.y();
            if (dx * dx + dy * dy < 100 * pyr_.s[oct]) continue;
        }
        const double thr = 3.84 * pyr_.s2[oct];
        free_j.push_back(j);
        free_x.push_back(u2.x());
        free_y.push_back(u2.y());
        free_thr.push_back(thr);
        free_d.push_back(f2.d(j));
        if (u2.x() < xmin) xmin = u2.x();
        if (u2.x() > xmax) xmax = u2.x();
        if (u2.y() < ymin) ymin = u2.y();
        if (u2.y() > ymax) ymax = u2.y();
        if (thr > max_thr) max_thr = thr;
    }

    const int nf = (int)free_j.size();
    // Build a uniform G x G bucket grid over the actual free2 kpu bounding box (handles fisheye/KB4
    // coordinates outside [0, width] x [0, height]). Exact candidate filtering: only cells
    // intersecting the epipolar band |l·u| <= sqrt(max_thr * (lx^2 + ly^2)) are visited.
    constexpr int G = 32;
    constexpr int NC = G * G;
    const bool use_grid = (nf >= 32) && std::isfinite(xmin) && std::isfinite(xmax) &&
                          std::isfinite(ymin) && std::isfinite(ymax);
    const double span_x = std::max(1.0, xmax - xmin);
    const double span_y = std::max(1.0, ymax - ymin);
    const double cw = span_x / G;
    const double ch = span_y / G;
    const double inv_cw = 1.0 / cw;
    const double inv_ch = 1.0 / ch;
    const double r_max = std::sqrt(max_thr);
    const double pad = 1e-6 * (span_x + span_y + 1.0);

    int cell_off[NC + 1];
    std::vector<int> grid_idx;
    if (use_grid) {
        int cell_cnt[NC] = {};
        std::vector<int> cell_of(nf);
        for (int k = 0; k < nf; k++) {
            const int cx = std::max(0, std::min(G - 1, (int)((free_x[k] - xmin) * inv_cw)));
            const int cy = std::max(0, std::min(G - 1, (int)((free_y[k] - ymin) * inv_ch)));
            const int c = cy * G + cx;
            cell_of[k] = c;
            cell_cnt[c]++;
        }
        cell_off[0] = 0;
        for (int c = 0; c < NC; c++) cell_off[c + 1] = cell_off[c] + cell_cnt[c];
        grid_idx.resize(nf);
        int cur_off[NC];
        for (int c = 0; c < NC; c++) cur_off[c] = cell_off[c];
        for (int k = 0; k < nf; k++) grid_idx[cur_off[cell_of[k]]++] = k;
    }

    RotHist hist;
    for (int i = 0; i < n1; i++) {
        if (k1.mps[i]) continue;
        const Vec3 x1(f1.kpu[i].x(), f1.kpu[i].y(), 1.0);
        const Vec3 l = F * x1;  // line in k2
        const double lx = l.x(), ly = l.y(), lz = l.z();
        const double ln = lx * lx + ly * ly;
        if (ln <= 0) continue;
        const uint8_t *d1 = f1.d(i);
        int best = 256, second = 256, bi = -1;
        auto test_k = [&](int k) {
            const double num = lx * free_x[k] + ly * free_y[k] + lz;
            if (num * num / ln > free_thr[k]) return;
            const int d = hamming(d1, free_d[k]);
            if (d > p_.th_low || d > second) return;
            const int j = free_j[k];
            if (d < best || (d == best && j < bi)) second = best, best = d, bi = j;
            else if (d < second) second = d;
        };
        if (use_grid) {
            const double band = r_max * std::sqrt(ln);
            if (std::abs(ly) >= std::abs(lx)) {
                const double inv_ly = -1.0 / ly;
                const double dy = band * std::abs(inv_ly) + pad;
                for (int cx = 0; cx < G; cx++) {
                    const double x0 = xmin + cx * cw;
                    const double x1b = (cx == G - 1) ? xmax : (x0 + cw);
                    const double y0 = (lx * x0 + lz) * inv_ly;
                    const double y1 = (lx * x1b + lz) * inv_ly;
                    const double ylo = std::min(y0, y1) - dy;
                    const double yhi = std::max(y0, y1) + dy;
                    if (yhi < ymin || ylo > ymax) continue;
                    const int cy0 = std::max(0, std::min(G - 1, (int)((ylo - ymin) * inv_ch)));
                    const int cy1 = std::max(0, std::min(G - 1, (int)((yhi - ymin) * inv_ch)));
                    for (int cy = cy0; cy <= cy1; cy++) {
                        const int c = cy * G + cx;
                        for (int p = cell_off[c]; p < cell_off[c + 1]; p++) test_k(grid_idx[p]);
                    }
                }
            } else {
                const double inv_lx = -1.0 / lx;
                const double dx = band * std::abs(inv_lx) + pad;
                for (int cy = 0; cy < G; cy++) {
                    const double y0 = ymin + cy * ch;
                    const double y1b = (cy == G - 1) ? ymax : (y0 + ch);
                    const double x0 = (ly * y0 + lz) * inv_lx;
                    const double x1 = (ly * y1b + lz) * inv_lx;
                    const double xlo = std::min(x0, x1) - dx;
                    const double xhi = std::max(x0, x1) + dx;
                    if (xhi < xmin || xlo > xmax) continue;
                    const int cx0 = std::max(0, std::min(G - 1, (int)((xlo - xmin) * inv_cw)));
                    const int cx1 = std::max(0, std::min(G - 1, (int)((xhi - xmin) * inv_cw)));
                    for (int cx = cx0; cx <= cx1; cx++) {
                        const int c = cy * G + cx;
                        for (int p = cell_off[c]; p < cell_off[c + 1]; p++) test_k(grid_idx[p]);
                    }
                }
            }
        } else {
            for (int k = 0; k < nf; k++) test_k(k);
        }
        if (bi < 0 || (second < 256 && best > p_.ratio_tri * second)) continue;
        if (best >= d21[bi]) continue;
        if (m21[bi] >= 0) m12[m21[bi]] = -1;
        m21[bi] = i, d21[bi] = best, m12[i] = bi;
    }
    for (int i = 0; i < n1; i++)
        if (m12[i] >= 0 && p_.check_orientation) hist.add(f1.kps[i].angle, f2.kps[m12[i]].angle, i);
    if (p_.check_orientation)
        for (int i : hist.rejects()) m12[i] = -1;
    m->clear();
    for (int i = 0; i < n1; i++)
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
        const auto q = cam_.search_projection(Xc);
        if (!cam_.search_visible(q.center)) continue;
        const double r = th * pyr_.s[single_lvl ? 0 : lvl];
        const int min_lvl = single_lvl ? -1 : lvl - p_.level_win;
        const int max_lvl = single_lvl ? -1 : lvl + p_.level_win - 1;
        kf->f->in_projection(q, r, &cand, min_lvl, max_lvl);
        if (cand.empty()) continue;
        int best = 256, bi = -1;
        for (int j : cand) {
            const int o = kf->f->kps[j].octave;
            const double err2 = cam_.spherical_residual()
                                    ? kf->f->search_error2(j, q)
                                    : (kf->f->kpu[j] - cam_.project(Xc)).squaredNorm();
            if (err2 * pyr_.inv_s2[o] > 5.99) continue;
            const int d = p->distance(kf->f->d(j), view, p->bearing_only ? 0.0 : dist, p_.desc_dist_weight);
            if (d < best) best = d, bi = j;
        }
        if (bi < 0 || best > p_.th_low) continue;
        MapPoint *existing = kf->mps[bi];
        if (existing && !existing->bad) {
            if (p->bearing_only && !existing->bearing_only) map.replace(p, existing, &pyr_);
            else if (!p->bearing_only && existing->bearing_only) map.replace(existing, p, &pyr_);
            else if (existing->obs.size() > p->obs.size()) map.replace(p, existing, &pyr_);
            else map.replace(existing, p, &pyr_);
        } else {
            map.add_obs(p, kf, bi);
            map.add_descriptor(p, kf, bi, pyr_);
        }
        n++;
    }
    return n;
}

}  // namespace ls
