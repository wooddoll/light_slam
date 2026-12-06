#include "map.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace ls {

std::vector<std::pair<KeyFrame *, int>> MapPoint::sorted_obs() const
{
    std::vector<std::pair<KeyFrame *, int>> v(obs.begin(), obs.end());
    std::sort(v.begin(), v.end(), [](const auto &a, const auto &b) { return a.first->id < b.first->id; });
    return v;
}

int MapPoint::distance(const uint8_t *d, const Vec3 &view) const
{
    if (descs.empty()) return 256;
    if (descs.size() <= 2 || view.squaredNorm() == 0) {
        int best = 256;
        for (const auto &x : descs) best = std::min(best, hamming(d, x.d));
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
        if (p && !p->bad) z.push_back((T_cw * p->X).z());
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
    if (p->ref == k && !p->obs.empty()) p->ref = p->sorted_obs().front().first;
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

void Map::replace(MapPoint *p, MapPoint *by)
{
    if (p == by || p->bad || by->bad) return;
    for (auto &o : p->sorted_obs()) {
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
    for (const auto &d : p->descs)
        if ((int)by->descs.size() < params.max_desc) by->descs.push_back(d);
    p->obs.clear();
    p->bad = true;
    p->replaced = by;
}

void Map::add_descriptor(MapPoint *p, KeyFrame *k, int idx, const Pyramid &pyr) const
{
    MapPoint::Desc d;
    std::memcpy(d.d, k->f->d(idx), 32);
    const Vec3 v = p->X - k->T_cw.center();
    d.dist = v.norm();
    d.n = d.dist > 0 ? Vec3(v / d.dist) : Vec3::UnitZ();
    d.octave = k->f->kps[idx].octave;
    if (p->descs.empty()) {
        p->descs.push_back(d);
        return;
    }
    const double cmin = std::cos(params.desc_angle_deg * M_PI / 180.0);
    bool new_view = true;
    int dmin = 256;
    for (const auto &x : p->descs) {
        if (x.n.dot(d.n) >= cmin) new_view = false;
        dmin = std::min(dmin, hamming(x.d, d.d));
    }
    if (!(new_view || dmin > params.desc_hamming)) return;
    if ((int)p->descs.size() < params.max_desc) {
        p->descs.push_back(d);
        return;
    }
    // full: replace the stored descriptor whose direction is closest to another stored one
    // (keeps the set spread over viewing directions)
    int worst = -1;
    double cbest = -2;
    for (int i = 0; i < (int)p->descs.size(); i++)
        for (int j = 0; j < (int)p->descs.size(); j++)
            if (i != j && p->descs[i].n.dot(p->descs[j].n) > cbest) cbest = p->descs[i].n.dot(p->descs[j].n), worst = i;
    if (worst >= 0 && cbest > d.n.dot(p->descs[worst].n)) p->descs[worst] = d;
}

void Map::update_normal_depth(MapPoint *p, const Pyramid &pyr) const
{
    if (p->bad || p->obs.empty()) return;
    Vec3 n = Vec3::Zero();
    for (auto &o : p->obs) n += (p->X - o.first->T_cw.center()).normalized();
    p->normal = n.normalized();
    KeyFrame *r = p->ref && p->obs.count(p->ref) ? p->ref : p->sorted_obs().front().first;
    const double dist = (p->X - r->T_cw.center()).norm();
    // single-level keypoints have no octave: centre the scale range on the observed distance
    const int lvl = r->f->single_level ? (int)pyr.s.size() / 2 : r->f->kps[p->obs.at(r)].octave;
    p->max_dist = dist * pyr.s[lvl];
    p->min_dist = p->max_dist / pyr.s.back();
}

void Map::update_covis(KeyFrame *k) const
{
    IdMap<KeyFrame, int> cnt;
    for (auto *p : k->mps) {
        if (!p || p->bad) continue;
        for (auto &o : p->obs)
            if (o.first != k && !o.first->bad) cnt[o.first]++;
    }
    // drop old links
    std::vector<KeyFrame *> old;
    for (auto &c : k->covis) {
        c.first->covis.erase(k);
        old.push_back(c.first);
    }
    k->covis.clear();
    KeyFrame *best = nullptr;
    int wbest = 0;
    for (auto &c : cnt) {
        if (c.second > wbest || (c.second == wbest && best && c.first->id < best->id)) wbest = c.second, best = c.first;
        if (c.second >= 15) k->covis[c.first] = c.second;
    }
    if (k->covis.empty() && best) k->covis[best] = wbest;
    auto sort_ordered = [](KeyFrame *x) {
        x->ordered.clear();
        for (auto &c : x->covis) x->ordered.push_back(c.first);
        std::sort(x->ordered.begin(), x->ordered.end(), [x](KeyFrame *a, KeyFrame *b) {
            const int wa = x->covis.at(a), wb = x->covis.at(b);
            return wa != wb ? wa > wb : a->id < b->id;
        });
    };
    for (auto &c : k->covis) {
        c.first->covis[k] = c.second;
        sort_ordered(c.first);
    }
    // neighbours that lost the link
    for (auto *x : old)
        if (!k->covis.count(x)) sort_ordered(x);
    for (auto &c : cnt)
        if (!k->covis.count(c.first)) sort_ordered(c.first);
    sort_ordered(k);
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

}  // namespace ls
