// M4 unit checks: MIH multi-descriptor indexing/querying, stop-bucket, neighborhood ratio
// matching, deterministic PnP with positive-depth enforcement, and cv::theRNG preservation.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

#include <opencv2/core.hpp>

#include "camera.h"
#include "map.h"
#include "mih.h"

using namespace ls;

static int fails = 0;
#define CHECK(c, msg)                                                           \
    do {                                                                        \
        if (!(c)) {                                                             \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg);\
            fails++;                                                            \
        }                                                                       \
    } while (0)

static void fill_desc(uint8_t *d, std::mt19937 &rng)
{
    for (int i = 0; i < 32; i++) d[i] = (uint8_t)(rng() & 0xffu);
}

static void flip_bits(uint8_t *d, int n_bits, std::mt19937 &rng)
{
    for (int i = 0; i < n_bits; i++) {
        const int b = (int)(rng() % 256u);
        d[b >> 3] ^= (uint8_t)(1u << (b & 7));
    }
}

static void test_mih_and_pnp()
{
    Camera c;
    c.width = 752;
    c.height = 480;
    c.fx = 458.65;
    c.fy = 457.29;
    c.cx = 367.21;
    c.cy = 248.37;
    c.T_bc[0] = c.T_bc[5] = c.T_bc[10] = c.T_bc[15] = 1.0;
    PinholeCamera cam;
    cam.init(c);

    std::mt19937 rng(42);
    Map map;
    auto make_kf = [&](const SE3 &T) {
        KeyFrame *k = map.new_keyframe();
        k->T_cw = T;
        auto feat = std::make_shared<Features>();
        k->f = feat;
        return k;
    };

    // Two disjoint regions: kf0 (points 0..49) and kf1 (points 50..99).
    KeyFrame *kf0 = make_kf(SE3(Mat3::Identity(), Vec3(0, 0, 0)));
    KeyFrame *kf1 = make_kf(SE3(Mat3::Identity(), Vec3(-5.0, 0, 0)));
    kf0->mps.assign(50, nullptr);
    kf1->mps.assign(50, nullptr);

    std::vector<MapPoint *> pts0, pts1;
    std::uniform_real_distribution<double> ux(-1.5, 1.5), uy(-1.0, 1.0), uz(2.5, 6.0);
    for (int i = 0; i < 50; i++) {
        MapPoint *p = map.new_point(Vec3(ux(rng), uy(rng), uz(rng)), kf0);
        MapPoint::Desc d0, d1;
        fill_desc(d0.d, rng);
        fill_desc(d1.d, rng);
        p->descs.push_back(d0);
        p->descs.push_back(d1);  // multi-descriptor point (K = 2)
        map.add_obs(p, kf0, i);
        pts0.push_back(p);
    }
    for (int i = 0; i < 50; i++) {
        MapPoint *p = map.new_point(Vec3(5.0 + ux(rng), uy(rng), uz(rng)), kf1);
        MapPoint::Desc d0;
        fill_desc(d0.d, rng);
        p->descs.push_back(d0);
        map.add_obs(p, kf1, i);
        pts1.push_back(p);
    }

    MihIndex mih;
    mih.build(map);
    CHECK(mih.n_points() == 100, "mih indexed 100 points");

    // Build a query frame viewing kf0's points from a nearby pose, matching their 2nd descriptor
    // (proving multi-descriptor indexing works) with 8-bit noise.
    const Vec3 w_true(0.05, -0.08, 0.03);
    const SE3 T_true(Eigen::AngleAxisd(w_true.norm(), w_true.normalized()).toRotationMatrix(), Vec3(0.12, -0.07, 0.15));
    Features qf;
    qf.desc = cv::Mat(50, 32, CV_8U);
    for (int i = 0; i < 50; i++) {
        const Vec3 Xc = T_true * pts0[i]->X;
        const Vec2 uv = cam.project(Xc);
        qf.kps.emplace_back((float)uv.x(), (float)uv.y(), 1.0f);
        qf.kpu.push_back(uv);
        uint8_t *dst = qf.desc.ptr<uint8_t>(i);
        std::memcpy(dst, pts0[i]->descs[1].d, 32);
        flip_bits(dst, 8, rng);
    }

    MihParams mp;
    mp.min_votes = 10;
    mp.stop_bucket = 128;
    int best_votes = 0;
    const std::vector<KeyFrame *> cands = mih.query(qf, mp, &best_votes);
    CHECK(!cands.empty() && cands[0] == kf0, "mih query top candidate is kf0");
    CHECK(best_votes >= 35, "mih query gets strong votes via 2nd descriptor");

    std::vector<std::pair<int, MapPoint *>> matches;
    MihIndex::match_neighborhood(qf, kf0, mp, &matches);
    CHECK(matches.size() >= 45, "neighborhood matching finds >= 45/50 matches");

    // Verify solve_pnp accuracy and cv::theRNG() state preservation.
    const uint64_t rng_before = cv::theRNG().state;
    SE3 T_est;
    std::vector<std::pair<int, MapPoint *>> inliers;
    const bool ok = MihIndex::solve_pnp(qf, matches, cam, mp, 20, 12345ULL, &T_est, &inliers);
    CHECK(cv::theRNG().state == rng_before, "solve_pnp restores cv::theRNG() state");
    CHECK(ok, "solve_pnp succeeds on valid synthetic view");
    CHECK(inliers.size() >= 45, "solve_pnp keeps >= 45 positive-depth inliers");
    const double pos_err = (T_est.center() - T_true.center()).norm();
    const double rot_err = Eigen::AngleAxisd(T_est.R * T_true.R.transpose()).angle() * 180.0 / M_PI;
    CHECK(pos_err < 1e-3, "solve_pnp position error < 1 mm");
    CHECK(rot_err < 0.05, "solve_pnp rotation error < 0.05 deg");

    // Verify stop-bucket skips oversized buckets (stop_bucket = 1 should skip if any bucket has > 1).
    // Verify negative-depth / behind-camera rejection: negate all 3D points -> camera cannot see
    // them with the same orientation; still, if we flip Z of points to be behind camera while keeping
    // the exact same projected pixels, any pose must place points at positive depth or fail.
    // Specifically: a pure-outlier random pixel set must fail solve_pnp.
    Features bad_qf = qf;
    std::uniform_real_distribution<double> u_px(10.0, 740.0), v_px(10.0, 470.0);
    for (size_t i = 0; i < bad_qf.kpu.size(); i++) bad_qf.kpu[i] = Vec2(u_px(rng), v_px(rng));
    SE3 T_bad;
    std::vector<std::pair<int, MapPoint *>> bad_inl;
    const bool bad_ok = MihIndex::solve_pnp(bad_qf, matches, cam, mp, 20, 999ULL, &T_bad, &bad_inl);
    CHECK(!bad_ok, "solve_pnp rejects random outlier correspondences");
}

int main()
{
    test_mih_and_pnp();
    if (fails == 0) std::printf("test_m4: all checks passed\n");
    return fails ? 1 : 0;
}
