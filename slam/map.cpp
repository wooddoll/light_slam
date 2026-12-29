#include "map.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <unordered_map>
#include <unordered_set>

namespace ls {

std::vector<std::pair<KeyFrame *, int>> MapPoint::sorted_obs() const
{
    return obs.vec();  // FlatIdMap is already maintained in ascending id order
}

int MapPoint::distance(const uint8_t *d, const Vec3 &view, double dist, double dist_weight) const
{
    if (descs.empty()) return 256;
    if (descs.size() <= 2 || view.squaredNorm() == 0) {
        int best = 256;
        for (const auto &x : descs) best = std::min(best, hamming(d, x.d));
        return best;
    }
    if (dist_weight > 0.0 && dist > 0.0) {
        // the two descriptors closest in combined (viewing angle, log-distance) space
        int i0 = -1, i1 = -1;
        double c0 = 1e18, c1 = 1e18;
        for (int i = 0; i < (int)descs.size(); i++) {
            const double ang2 = 2.0 * std::max(0.0, 1.0 - descs[i].n.dot(view));
            const double dlog = descs[i].dist > 0.0 ? dist_weight * std::log(dist / descs[i].dist) : 0.0;
            const double c = ang2 + dlog * dlog;
            if (c < c0) c1 = c0, i1 = i0, c0 = c, i0 = i;
            else if (c < c1) c1 = c, i1 = i;
        }
        int best = hamming(d, descs[i0].d);
        if (i1 >= 0) best = std::min(best, hamming(d, descs[i1].d));
        return best;
    }
    // the two descriptors closest in viewing direction
    int i0 = -1, i1 = -1;
    double c0 = -2, c1 = -2;
    for (int i = 0; i < (int)descs.size(); i++) {
        const double c = descs[i].n.dot(view);
        if (c > c0) c1 = c0, i1 = i0, c0 = c, i0 = i;
        else if (c > c1) c1 = c, i1 = i;
    }
    int best = hamming(d, descs[i0].d);
    if (i1 >= 0) best = std::min(best, hamming(d, descs[i1].d));
    return best;
}

int MapPoint::predict_level(double dist, const Pyramid &pyr) const
{
    if (max_dist <= 0 || dist <= 0) return 0;
    const int l = (int)std::ceil(std::log(max_dist / dist) / pyr.log_scale);
    return std::max(0, std::min((int)pyr.s.size() - 1, l));
}

std::vector<KeyFrame *> KeyFrame::best_covis(int n) const
{
    if ((int)ordered.size() <= n) return ordered;
    return std::vector<KeyFrame *>(ordered.begin(), ordered.begin() + n);
}

int KeyFrame::n_tracked(int min_obs) const
{
    int n = 0;
    for (auto *p : mps)
        if (p && !p->bad && (int)p->obs.size() >= min_obs) n++;
    return n;
}

double KeyFrame::median_depth() const
{
    std::vector<double> z;
    for (auto *p : mps)
        if (p && !p->bad && !p->bearing_only) z.push_back((T_cw * p->X).z());
    if (z.empty()) return 1.0;
    std::nth_element(z.begin(), z.begin() + z.size() / 2, z.end());
    return z[z.size() / 2];
}

KeyFrame *Map::new_keyframe()
{
    kfs_.push_back(std::make_unique<KeyFrame>());
    kfs_.back()->id = next_kf_++;
    return kfs_.back().get();
}

MapPoint *Map::new_point(const Vec3 &X, KeyFrame *ref)
{
    mps_.push_back(std::make_unique<MapPoint>());
    MapPoint *p = mps_.back().get();
    p->id = next_mp_++;
    p->X = X;
    p->ref = ref;
    p->first_kf = ref ? ref->id : 0;
    p->lineage = ref ? ref->lineage : 0;
    return p;
}

void Map::add_obs(MapPoint *p, KeyFrame *k, int idx)
{
    if (p->obs.count(k)) return;
    p->obs[k] = idx;
    k->mps[idx] = p;
}

void Map::erase_obs(MapPoint *p, KeyFrame *k)
{
    auto it = p->obs.find(k);
    if (it == p->obs.end()) return;
    if (k->mps[it->second] == p) k->mps[it->second] = nullptr;
    p->obs.erase(it);
    if (p->ref == k && !p->obs.empty()) p->ref = p->obs.begin()->first;
    if (p->obs.size() < 2) set_bad(p);
}

void Map::set_bad(MapPoint *p)
{
    if (p->bad) return;
    p->bad = true;
    for (auto &o : p->obs)
        if (o.first->mps[o.second] == p) o.first->mps[o.second] = nullptr;
    p->obs.clear();
}

void KeyFrame::compose_imu_link(const KeyFrame &prev, const KeyFrame &removed)
{
    if (has_imu && removed.has_imu && prev.has_imu && !imu_break && !removed.imu_break &&
        prev.lineage == removed.lineage && removed.lineage == lineage &&
        imu_link_from == removed.t && removed.imu_link_from == prev.t)
        imu_link_from = prev.t;
    else
        imu_link_from.reset();
}

void Map::set_bad(KeyFrame *k)
{
    if (k->bad) return;
    k->bad = true;
    for (int i = 0; i < (int)k->mps.size(); i++)
        if (MapPoint *p = k->mps[i]) erase_obs(p, k);
    for (auto &c : k->covis) {
        c.first->covis.erase(k);
        c.first->ordered.erase(std::remove(c.first->ordered.begin(), c.first->ordered.end(), k), c.first->ordered.end());
    }
    k->covis.clear();
    k->ordered.clear();
}

namespace {

// Normalized (angle, log-distance) dissimilarity between two stored descriptors (dev_plan 2.10).
// Equals 1.0 at desc_angle_deg (with same distance) or at desc_dist_ratio (with same angle).
double desc_dissim2(const MapPoint::Desc &a, const MapPoint::Desc &b, double inv_th0, double inv_l0)
{
    const double dot = std::max(-1.0, std::min(1.0, a.n.dot(b.n)));
    const double da = std::acos(dot) * inv_th0;
    const double dl = (a.dist > 0.0 && b.dist > 0.0) ? std::log(a.dist / b.dist) * inv_l0 : 0.0;
    return da * da + dl * dl;
}

void insert_desc_diverse(std::vector<MapPoint::Desc> &descs, const MapPoint::Desc &d, const MapParams &params)
{
    if (descs.empty()) {
        descs.push_back(d);
        return;
    }
    if (params.desc_dist_ratio > 1.0) {
        const double inv_th0 = 1.0 / std::max(1e-6, params.desc_angle_deg * M_PI / 180.0);
        const double inv_l0 = 1.0 / std::log(params.desc_dist_ratio);
        bool new_view = true;
        int dmin = 256;
        for (const auto &x : descs) {
            if (desc_dissim2(x, d, inv_th0, inv_l0) <= 1.0) new_view = false;
            dmin = std::min(dmin, hamming(x.d, d.d));
        }
        if (!(new_view || dmin > params.desc_hamming)) return;
        if ((int)descs.size() < params.max_desc) {
            descs.push_back(d);
            return;
        }
        // Full (K <= 4): find the most redundant pair (smallest dissimilarity) and replace one of its
        // endpoints if doing so strictly increases the minimum pairwise dissimilarity in the set.
        const int n = (int)descs.size();
        int pi = -1, pj = -1;
        double min_d2 = 1e18;
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++) {
                const double s2 = desc_dissim2(descs[i], descs[j], inv_th0, inv_l0);
                if (s2 < min_d2) min_d2 = s2, pi = i, pj = j;
            }
        int best_rep = -1;
        double best_new_min = min_d2;
        for (int rep : {pi, pj}) {
            if (rep < 0) continue;
            double cand_min = 1e18;
            for (int i = 0; i < n; i++) {
                const MapPoint::Desc &ai = (i == rep) ? d : descs[i];
                for (int j = i + 1; j < n; j++) {
                    const MapPoint::Desc &aj = (j == rep) ? d : descs[j];
                    cand_min = std::min(cand_min, desc_dissim2(ai, aj, inv_th0, inv_l0));
                }
            }
            if (cand_min > best_new_min) best_new_min = cand_min, best_rep = rep;
        }
        if (best_rep >= 0) descs[best_rep] = d;
        return;
    }
    const double cmin = std::cos(params.desc_angle_deg * M_PI / 180.0);
    bool new_view = true;
    int dmin = 256;
    for (const auto &x : descs) {
        if (x.n.dot(d.n) >= cmin) new_view = false;
        dmin = std::min(dmin, hamming(x.d, d.d));
    }
    if (!(new_view || dmin > params.desc_hamming)) return;
    if ((int)descs.size() < params.max_desc) {
        descs.push_back(d);
        return;
    }
    // full: replace the stored descriptor whose direction is closest to another stored one
    // (keeps the set spread over viewing directions)
    int worst = -1;
    double cbest = -2;
    for (int i = 0; i < (int)descs.size(); i++)
        for (int j = 0; j < (int)descs.size(); j++)
            if (i != j && descs[i].n.dot(descs[j].n) > cbest) cbest = descs[i].n.dot(descs[j].n), worst = i;
    if (worst >= 0 && cbest > d.n.dot(descs[worst].n)) descs[worst] = d;
}

}  // namespace

void Map::replace(MapPoint *p, MapPoint *by, const Pyramid *pyr)
{
    if (p == by || p->bad || by->bad) return;
    for (const auto &o : p->obs) {
        KeyFrame *k = o.first;
        if (!by->obs.count(k)) {
            k->mps[o.second] = by;
            by->obs[k] = o.second;
        } else {
            k->mps[o.second] = nullptr;
        }
    }
    by->n_visible += p->n_visible;
    by->n_found += p->n_found;
    if (params.replace_clean) {
        for (const auto &d : p->descs) insert_desc_diverse(by->descs, d, params);
        if (pyr) update_normal_depth(by, *pyr);
    } else {
        for (const auto &d : p->descs)
            if ((int)by->descs.size() < params.max_desc) by->descs.push_back(d);
    }
    p->obs.clear();
    p->bad = true;
    p->replaced = by;
}

void Map::add_descriptor(MapPoint *p, KeyFrame *k, int idx, const Pyramid &pyr) const
{
    MapPoint::Desc d;
    std::memcpy(d.d, k->f->d(idx), 32);
    if (p->bearing_only) {
        d.dist = 1.0;
        d.n = p->X;
    } else {
        const Vec3 v = p->X - k->T_cw.center();
        d.dist = v.norm();
        d.n = d.dist > 0 ? Vec3(v / d.dist) : Vec3::UnitZ();
    }
    d.octave = k->f->kps[idx].octave;
    if (p->descs.empty()) {
        p->descs.push_back(d);
        return;
    }
    if (p->is_close) return;
    insert_desc_diverse(p->descs, d, params);
}

void Map::update_normal_depth(MapPoint *p, const Pyramid &pyr) const
{
    if (p->bad || p->obs.empty()) return;
    if (p->bearing_only) {
        p->normal = p->X;
        p->min_dist = 0.0;
        p->max_dist = 1e9;
        return;
    }
    Vec3 n = Vec3::Zero();
    for (auto &o : p->obs) n += (p->X - o.first->T_cw.center()).normalized();
    p->normal = n.normalized();
    KeyFrame *r = p->ref && p->obs.count(p->ref) ? p->ref : p->obs.begin()->first;
    const double dist = (p->X - r->T_cw.center()).norm();
    // single-level keypoints have no octave: centre the scale range on the observed distance
    const int lvl = r->f->single_level ? (int)pyr.s.size() / 2 : r->f->kps[p->obs.at(r)].octave;
    p->max_dist = dist * pyr.s[lvl];
    p->min_dist = p->max_dist / pyr.s.back();
}

namespace {

void sort_covis_ordered(KeyFrame *x)
{
    std::vector<std::pair<int, KeyFrame *>> tmp;
    tmp.reserve(x->covis.size());
    for (const auto &c : x->covis) tmp.push_back({c.second, c.first});
    std::sort(tmp.begin(), tmp.end(), [](const auto &a, const auto &b) {
        return a.first != b.first ? a.first > b.first : a.second->id < b.second->id;
    });
    x->ordered.resize(tmp.size());
    for (size_t i = 0; i < tmp.size(); i++) x->ordered[i] = tmp[i].second;
}

struct CovisScratch {
    std::vector<int> cnt;
    std::vector<KeyFrame *> touched;
    std::vector<uint8_t> dirty_flag;
    std::vector<KeyFrame *> dirty_list;

    void mark_dirty(KeyFrame *k)
    {
        const size_t id = (size_t)k->id;
        if (id >= dirty_flag.size()) dirty_flag.resize(id + 64, 0);
        if (!dirty_flag[id]) {
            dirty_flag[id] = 1;
            dirty_list.push_back(k);
        }
    }
};

void update_covis_one(KeyFrame *k, CovisScratch &sc)
{
    if (!k || k->bad) return;
    sc.touched.clear();
    for (auto *p : k->mps) {
        if (!p || p->bad) continue;
        for (const auto &o : p->obs) {
            KeyFrame *nb = o.first;
            if (nb == k || nb->bad) continue;
            const size_t id = (size_t)nb->id;
            if (id >= sc.cnt.size()) sc.cnt.resize(id + 64, 0);
            if (sc.cnt[id]++ == 0) sc.touched.push_back(nb);
        }
    }
    KeyFrame *best = nullptr;
    int wbest = 0;
    std::vector<std::pair<KeyFrame *, int>> new_vec;
    new_vec.reserve(sc.touched.size());
    for (KeyFrame *nb : sc.touched) {
        const int w = sc.cnt[(size_t)nb->id];
        sc.cnt[(size_t)nb->id] = 0;
        if (w > wbest || (w == wbest && best && nb->id < best->id)) wbest = w, best = nb;
        if (w >= 15) new_vec.emplace_back(nb, w);
    }
    if (new_vec.empty() && best) new_vec.emplace_back(best, wbest);
    std::sort(new_vec.begin(), new_vec.end(),
              [](const std::pair<KeyFrame *, int> &a, const std::pair<KeyFrame *, int> &b) { return a.first->id < b.first->id; });
    FlatIdMap<KeyFrame, int> new_covis;
    new_covis.assign_sorted(std::move(new_vec));

    bool self_changed = (k->ordered.size() != new_covis.size()) || (k->covis.size() != new_covis.size());
    auto it_old = k->covis.begin(), end_old = k->covis.end();
    auto it_new = new_covis.begin(), end_new = new_covis.end();
    while (it_old != end_old && it_new != end_new) {
        const long oid = it_old->first->id;
        const long nid = it_new->first->id;
        if (oid < nid) {
            it_old->first->covis.erase(k);
            sc.mark_dirty(it_old->first);
            self_changed = true;
            ++it_old;
        } else if (nid < oid) {
            self_changed = true;
            if (it_new->first->covis.set(k, it_new->second)) sc.mark_dirty(it_new->first);
            ++it_new;
        } else {
            if (it_old->second != it_new->second) self_changed = true;
            if (it_new->first->covis.set(k, it_new->second)) sc.mark_dirty(it_new->first);
            ++it_old;
            ++it_new;
        }
    }
    while (it_old != end_old) {
        it_old->first->covis.erase(k);
        sc.mark_dirty(it_old->first);
        self_changed = true;
        ++it_old;
    }
    while (it_new != end_new) {
        self_changed = true;
        if (it_new->first->covis.set(k, it_new->second)) sc.mark_dirty(it_new->first);
        ++it_new;
    }
    if (self_changed) {
        k->covis.swap(new_covis);
        sc.mark_dirty(k);
    }
}

}  // namespace

void Map::update_covis(KeyFrame *k) const
{
    CovisScratch sc;
    const size_t cap = (size_t)std::max(1L, next_kf_);
    sc.cnt.assign(cap, 0);
    sc.dirty_flag.assign(cap, 0);
    update_covis_one(k, sc);
    for (KeyFrame *x : sc.dirty_list) sort_covis_ordered(x);
}

void Map::update_covis_batch(const std::vector<KeyFrame *> &kfs) const
{
    CovisScratch sc;
    const size_t cap = (size_t)std::max(1L, next_kf_);
    sc.cnt.assign(cap, 0);
    sc.dirty_flag.assign(cap, 0);
    for (KeyFrame *k : kfs) update_covis_one(k, sc);
    for (KeyFrame *x : sc.dirty_list) sort_covis_ordered(x);
}

std::vector<KeyFrame *> Map::keyframes() const
{
    std::vector<KeyFrame *> v;
    for (auto &k : kfs_)
        if (!k->bad) v.push_back(k.get());
    return v;
}

std::vector<MapPoint *> Map::points() const
{
    std::vector<MapPoint *> v;
    for (auto &p : mps_)
        if (!p->bad) v.push_back(p.get());
    return v;
}

size_t Map::n_keyframes() const
{
    size_t n = 0;
    for (auto &k : kfs_) n += !k->bad;
    return n;
}

void Map::clear()
{
    kfs_.clear();
    mps_.clear();
    next_kf_ = next_mp_ = 0;
}

void Map::transform(const SE3 &T_dst_src)
{
    const SE3 T_src_dst = T_dst_src.inv();
    for (auto &k : kfs_) {
        if (k->bad) continue;
        k->T_cw = k->T_cw * T_src_dst;
        k->v = T_dst_src.R * k->v;
    }
    for (auto &p : mps_) {
        if (p->bad) continue;
        p->X = p->bearing_only ? Vec3((T_dst_src.R * p->X).normalized()) : (T_dst_src * p->X);
        p->normal = T_dst_src.R * p->normal;
        for (auto &d : p->descs) d.n = T_dst_src.R * d.n;
    }
}

void Map::transform_sim3(const SE3 &T_dst_src, double scale)
{
    if (scale == 1.0) {
        transform(T_dst_src);
        return;
    }
    const Mat3 &R = T_dst_src.R;
    const Vec3 &t = T_dst_src.t;
    for (auto &k : kfs_) {
        if (k->bad) continue;
        // X_dst = s R X_src + t  =>  R_dst = R_src R^T, t_dst = s t_src - R_dst t
        const Mat3 Rd = k->T_cw.R * R.transpose();
        k->T_cw = SE3(Rd, scale * k->T_cw.t - Rd * t);
        if (k->has_imu) k->v = scale * (R * k->v);
    }
    for (auto &p : mps_) {
        if (p->bad) continue;
        if (p->bearing_only) {
            p->X = (R * p->X).normalized();
        } else {
            p->X = scale * (R * p->X) + t;
            p->min_dist *= scale;
            p->max_dist *= scale;
        }
        p->normal = R * p->normal;
        for (auto &d : p->descs) {
            d.n = R * d.n;
            if (!p->bearing_only) d.dist *= scale;
        }
    }
}

void Map::merge_from(Map &src, const SE3 &T_dst_src, double scale)
{
    if (scale == 1.0) src.transform(T_dst_src);
    else src.transform_sim3(T_dst_src, scale);
    int max_lin = 0;
    for (const auto &k : kfs_) max_lin = std::max(max_lin, k->lineage);
    for (const auto &p : mps_) max_lin = std::max(max_lin, p->lineage);
    const int lin_off = max_lin + 1;
    const long kf_off = next_kf_;
    const long mp_off = next_mp_;
    kfs_.reserve(kfs_.size() + src.kfs_.size());
    for (auto &k : src.kfs_) {
        k->id += kf_off;
        k->lineage += lin_off;
        k->local_ba_for = k->fixed_ba_for = k->local_track_for = k->fuse_for = -1;
        next_kf_ = std::max(next_kf_, k->id + 1);
        kfs_.push_back(std::move(k));
    }
    mps_.reserve(mps_.size() + src.mps_.size());
    for (auto &p : src.mps_) {
        p->id += mp_off;
        p->lineage += lin_off;
        if (p->first_kf >= 0) p->first_kf += kf_off;
        p->track_frame = p->last_frame_seen = -1;
        next_mp_ = std::max(next_mp_, p->id + 1);
        mps_.push_back(std::move(p));
    }
    src.clear();
}

namespace {
template <class T>
void wr(std::ostream &os, const T &v)
{
    os.write(reinterpret_cast<const char *>(&v), sizeof(T));
}

template <class T>
bool rd(std::istream &is, T *v)
{
    return (bool)is.read(reinterpret_cast<char *>(v), sizeof(T));
}
}  // namespace

bool Map::save(const std::string &path, const MapMeta &meta, std::string *err) const
{
    std::ofstream os(path, std::ios::binary);
    if (!os) {
        if (err) *err = "cannot open for write: " + path;
        return false;
    }
    const char magic[8] = {'L', 'S', 'M', 'A', 'P', '0', '0', '1'};
    const int32_t ver = 1;
    os.write(magic, 8);
    wr(os, ver);
    const uint8_t vi_done = meta.vi_done ? 1 : 0, has_bias = meta.has_bias ? 1 : 0;
    wr(os, vi_done);
    wr(os, has_bias);
    os.write(reinterpret_cast<const char *>(meta.ba.data()), 3 * sizeof(double));
    os.write(reinterpret_cast<const char *>(meta.bg.data()), 3 * sizeof(double));

    const auto kfs = keyframes();
    const auto pts = points();
    const uint32_t nk = (uint32_t)kfs.size(), np = (uint32_t)pts.size();
    wr(os, nk);
    for (const KeyFrame *kf : kfs) {
        const int64_t id = kf->id, fid = kf->frame_id;
        wr(os, id);
        wr(os, fid);
        wr(os, kf->t);
        os.write(reinterpret_cast<const char *>(kf->T_cw.R.data()), 9 * sizeof(double));
        os.write(reinterpret_cast<const char *>(kf->T_cw.t.data()), 3 * sizeof(double));
        const uint8_t himu = kf->has_imu ? 1 : 0, ib = kf->imu_break ? 1 : 0, st = kf->still ? 1 : 0;
        wr(os, himu);
        wr(os, ib);
        wr(os, st);
        os.write(reinterpret_cast<const char *>(kf->v.data()), 3 * sizeof(double));
        os.write(reinterpret_cast<const char *>(kf->ba.data()), 3 * sizeof(double));
        os.write(reinterpret_cast<const char *>(kf->bg.data()), 3 * sizeof(double));
        const uint8_t sl = (kf->f && kf->f->single_level) ? 1 : 0;
        const uint32_t nkp = kf->f ? (uint32_t)kf->f->size() : 0;
        wr(os, sl);
        wr(os, nkp);
        for (uint32_t i = 0; i < nkp; i++) {
            const cv::KeyPoint &kp = kf->f->kps[i];
            const float x = kp.pt.x, y = kp.pt.y, sz = kp.size, ang = kp.angle, resp = kp.response;
            const int32_t oct = kp.octave;
            wr(os, x), wr(os, y), wr(os, sz), wr(os, ang), wr(os, resp), wr(os, oct);
            const double ux = kf->f->kpu[i].x(), uy = kf->f->kpu[i].y();
            wr(os, ux), wr(os, uy);
            os.write(reinterpret_cast<const char *>(kf->f->d(i)), 32);
        }
    }
    wr(os, np);
    for (const MapPoint *mp : pts) {
        const int64_t id = mp->id, fkf = mp->first_kf, rkf = (mp->ref && !mp->ref->bad) ? mp->ref->id : -1;
        wr(os, id), wr(os, fkf), wr(os, rkf);
        os.write(reinterpret_cast<const char *>(mp->X.data()), 3 * sizeof(double));
        os.write(reinterpret_cast<const char *>(mp->normal.data()), 3 * sizeof(double));
        wr(os, mp->min_dist), wr(os, mp->max_dist);
        const int32_t nv = mp->n_visible, nf = mp->n_found;
        wr(os, nv), wr(os, nf);
        const uint32_t nd = (uint32_t)mp->descs.size();
        wr(os, nd);
        for (const auto &dc : mp->descs) {
            os.write(reinterpret_cast<const char *>(dc.d), 32);
            os.write(reinterpret_cast<const char *>(dc.n.data()), 3 * sizeof(double));
            wr(os, dc.dist);
            const int32_t oct = dc.octave;
            wr(os, oct);
        }
        const auto obs = mp->sorted_obs();
        uint32_t no = 0;
        for (const auto &kv : obs)
            if (kv.first && !kv.first->bad) no++;
        wr(os, no);
        for (const auto &kv : obs) {
            if (!kv.first || kv.first->bad) continue;
            const int64_t kid = kv.first->id;
            const int32_t kpi = kv.second;
            wr(os, kid), wr(os, kpi);
        }
    }
    if (!os) {
        if (err) *err = "write error: " + path;
        return false;
    }
    return true;
}

bool Map::load(const std::string &path, const PinholeCamera &cam, int n_levels, MapMeta *meta, std::string *err)
{
    std::ifstream is(path, std::ios::binary | std::ios::ate);
    if (!is) {
        if (err) *err = "cannot open for read: " + path;
        return false;
    }
    const uint64_t file_size = (uint64_t)is.tellg();
    is.seekg(0);
    // a stored count is only plausible if the remaining bytes can hold that many minimum-size records
    auto fits = [&](uint64_t count, uint64_t min_bytes) {
        const std::streamoff pos = is.tellg();
        return pos >= 0 && count * min_bytes <= file_size - (uint64_t)pos;
    };
    auto fail = [&](const char *why) {
        clear();
        if (err) *err = std::string(why) + ": " + path;
        return false;
    };
    constexpr uint64_t KF_BYTES = 200, KP_BYTES = 72, MP_BYTES = 104, DESC_BYTES = 68, OBS_BYTES = 12;
    char magic[8];
    if (!is.read(magic, 8) || std::memcmp(magic, "LSMAP001", 8) != 0) {
        if (err) *err = "invalid map magic: " + path;
        return false;
    }
    int32_t ver = 0;
    uint8_t vi_done = 0, has_bias = 0;
    if (!rd(is, &ver) || ver != 1 || !rd(is, &vi_done) || !rd(is, &has_bias)) {
        if (err) *err = "invalid map header: " + path;
        return false;
    }
    Vec3 ba, bg;
    if (!is.read(reinterpret_cast<char *>(ba.data()), 3 * sizeof(double)) ||
        !is.read(reinterpret_cast<char *>(bg.data()), 3 * sizeof(double))) {
        if (err) *err = "truncated map header: " + path;
        return false;
    }
    if (meta) {
        meta->vi_done = vi_done != 0;
        meta->has_bias = has_bias != 0;
        meta->ba = ba;
        meta->bg = bg;
    }

    clear();
    uint32_t nk = 0;
    if (!rd(is, &nk)) return fail("truncated keyframe count");
    if (!fits(nk, KF_BYTES)) return fail("keyframe count exceeds file size");
    std::unordered_map<long, KeyFrame *> kf_by_id;
    kf_by_id.reserve(nk);
    for (uint32_t i = 0; i < nk; i++) {
        int64_t id = 0, fid = 0;
        double t = 0;
        if (!rd(is, &id) || !rd(is, &fid) || !rd(is, &t)) {
            clear();
            if (err) *err = "truncated keyframe";
            return false;
        }
        auto kf = std::make_unique<KeyFrame>();
        kf->id = (long)id;
        kf->frame_id = (long)fid;
        kf->t = t;
        next_kf_ = std::max(next_kf_, (long)id + 1);
        is.read(reinterpret_cast<char *>(kf->T_cw.R.data()), 9 * sizeof(double));
        is.read(reinterpret_cast<char *>(kf->T_cw.t.data()), 3 * sizeof(double));
        uint8_t himu = 0, ib = 0, st = 0, sl = 0;
        uint32_t nkp = 0;
        rd(is, &himu), rd(is, &ib), rd(is, &st);
        kf->has_imu = himu != 0, kf->imu_break = ib != 0, kf->still = st != 0;
        is.read(reinterpret_cast<char *>(kf->v.data()), 3 * sizeof(double));
        is.read(reinterpret_cast<char *>(kf->ba.data()), 3 * sizeof(double));
        is.read(reinterpret_cast<char *>(kf->bg.data()), 3 * sizeof(double));
        if (!rd(is, &sl) || !rd(is, &nkp)) {
            clear();
            if (err) *err = "truncated keyframe features";
            return false;
        }
        if (!fits(nkp, KP_BYTES)) return fail("keypoint count exceeds file size");
        auto feat = std::make_shared<Features>();
        feat->single_level = sl != 0;
        feat->kps.resize(nkp);
        feat->kpu.resize(nkp);
        feat->desc = cv::Mat((int)nkp, 32, CV_8UC1);
        for (uint32_t j = 0; j < nkp; j++) {
            float x = 0, y = 0, sz = 0, ang = 0, resp = 0;
            int32_t oct = 0;
            double ux = 0, uy = 0;
            rd(is, &x), rd(is, &y), rd(is, &sz), rd(is, &ang), rd(is, &resp), rd(is, &oct);
            rd(is, &ux), rd(is, &uy);
            is.read(reinterpret_cast<char *>(feat->desc.ptr<uint8_t>((int)j)), 32);
            if (oct < 0 || oct >= n_levels) return fail("keypoint octave out of range");
            feat->kps[j] = cv::KeyPoint(x, y, sz, ang, resp, oct);
            feat->kpu[j] = Vec2(ux, uy);
        }
        if (!is) return fail("truncated keypoints");
        build_features_grid(feat.get(), cam);
        kf->f = feat;
        kf->mps.assign(nkp, nullptr);
        kf_by_id[kf->id] = kf.get();
        kfs_.push_back(std::move(kf));
    }

    uint32_t np = 0;
    if (!rd(is, &np)) {
        clear();
        if (err) *err = "truncated point count";
        return false;
    }
    if (!fits(np, MP_BYTES)) return fail("point count exceeds file size");
    for (uint32_t i = 0; i < np; i++) {
        int64_t id = 0, fkf = -1, rkf = -1;
        if (!rd(is, &id) || !rd(is, &fkf) || !rd(is, &rkf)) {
            clear();
            if (err) *err = "truncated point header";
            return false;
        }
        auto mp = std::make_unique<MapPoint>();
        mp->id = (long)id;
        mp->first_kf = (long)fkf;
        auto rit = kf_by_id.find((long)rkf);
        mp->ref = rit != kf_by_id.end() ? rit->second : nullptr;
        next_mp_ = std::max(next_mp_, (long)id + 1);
        is.read(reinterpret_cast<char *>(mp->X.data()), 3 * sizeof(double));
        is.read(reinterpret_cast<char *>(mp->normal.data()), 3 * sizeof(double));
        int32_t nv = 1, nf = 1;
        uint32_t nd = 0, no = 0;
        rd(is, &mp->min_dist), rd(is, &mp->max_dist), rd(is, &nv), rd(is, &nf), rd(is, &nd);
        mp->n_visible = nv, mp->n_found = nf;
        if (!is) return fail("truncated point");
        if (!fits(nd, DESC_BYTES)) return fail("descriptor count exceeds file size");
        mp->descs.resize(nd);
        for (uint32_t j = 0; j < nd; j++) {
            is.read(reinterpret_cast<char *>(mp->descs[j].d), 32);
            is.read(reinterpret_cast<char *>(mp->descs[j].n.data()), 3 * sizeof(double));
            int32_t oct = 0;
            rd(is, &mp->descs[j].dist), rd(is, &oct);
            if (oct < 0 || oct >= n_levels) return fail("descriptor octave out of range");
            mp->descs[j].octave = oct;
        }
        if (!rd(is, &no)) {
            clear();
            if (err) *err = "truncated point obs";
            return false;
        }
        if (!fits(no, OBS_BYTES)) return fail("observation count exceeds file size");
        MapPoint *mp_ptr = mp.get();
        mps_.push_back(std::move(mp));
        for (uint32_t j = 0; j < no; j++) {
            int64_t kid = -1;
            int32_t kpi = -1;
            rd(is, &kid), rd(is, &kpi);
            auto kit = kf_by_id.find((long)kid);
            if (kit != kf_by_id.end() && kpi >= 0 && (size_t)kpi < kit->second->mps.size()) {
                add_obs(mp_ptr, kit->second, kpi);
                if (!mp_ptr->ref) mp_ptr->ref = kit->second;
            }
        }
    }
    if (!is) {
        clear();
        if (err) *err = "read error: " + path;
        return false;
    }
    for (auto &kf : kfs_) update_covis(kf.get());
    return true;
}

}  // namespace ls
