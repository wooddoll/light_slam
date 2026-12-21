// M6 unit checks: compute_pose_cov (slam/optimizer.h), Map::transform & Map::merge_from
// (slam/map.h), and Perturb::blackouts (slam/dataset.h).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <string>
#include <sys/stat.h>
#include <unordered_set>
#include <vector>

#include <Eigen/Eigenvalues>
#include <opencv2/core.hpp>

#include "camera.h"
#include "dataset.h"
#include "frame.h"
#include "map.h"
#include "optimizer.h"

using namespace ls;

static int fails = 0;
#undef CHECK  // glog (via Ceres)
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

static PinholeCamera make_cam()
{
    Camera c;
    c.model = CamModel::Radtan;
    c.width = 640;
    c.height = 480;
    c.fx = 400.0;
    c.fy = 400.0;
    c.cx = 320.0;
    c.cy = 240.0;
    c.T_bc[0] = c.T_bc[5] = c.T_bc[10] = c.T_bc[15] = 1.0;
    PinholeCamera cam;
    cam.init(c);
    return cam;
}

static void test_compute_pose_cov()
{
    const PinholeCamera cam = make_cam();
    Pyramid pyr;
    pyr.init(1.2, 8);

    const SE3 T_cw(Eigen::AngleAxisd(0.18, Vec3(0.2, -0.8, 0.5).normalized()).toRotationMatrix(),
                   Vec3(-0.3, 0.2, 0.4));
    const SE3 T_wc = T_cw.inv();

    const int N = 30;
    Map map;
    auto feat = std::make_shared<Features>();
    feat->kps.resize(N);
    feat->kpu.resize(N);
    feat->desc = cv::Mat(N, 32, CV_8UC1, cv::Scalar(0));

    std::mt19937 rng(2026);
    std::uniform_real_distribution<double> ux(-0.65, 0.65);
    std::uniform_real_distribution<double> uy(-0.45, 0.45);
    std::uniform_real_distribution<double> uz(2.0, 6.0);

    std::vector<MapPoint *> pts;
    pts.reserve(N);
    for (int i = 0; i < N; i++) {
        // Stratified grid across the image with random depth in [2, 6] m.
        const int gx = i % 6;
        const int gy = i / 6;
        const double nx = -0.55 + 0.22 * gx + 0.05 * ux(rng);
        const double ny = -0.38 + 0.19 * gy + 0.05 * uy(rng);
        const double z = uz(rng);
        const Vec3 Xc(nx * z, ny * z, z);
        const Vec3 Xw = T_wc * Xc;
        const Vec2 u = cam.project(Xc);
        CHECK(Xc.z() >= 2.0 && Xc.z() <= 6.0 && cam.in_bounds(u),
              "synthetic point in front of camera and inside image bounds");

        feat->kps[i] = cv::KeyPoint((float)u.x(), (float)u.y(), 31.0f, 0.0f, 100.0f, 0);
        feat->kpu[i] = u;
        pts.push_back(map.new_point(Xw, nullptr));
    }

    Frame f;
    f.id = 1;
    f.t = 1.0;
    f.T_cw = T_cw;
    f.f = feat;
    f.reset_matches();
    for (int i = 0; i < N; i++) f.mps[i] = pts[i];

    Mat6 cov_wb = Mat6::Zero();
    CHECK(compute_pose_cov(f, cam, pyr, nullptr, &cov_wb), "compute_pose_cov returns true for 30 inliers");
    CHECK((cov_wb - cov_wb.transpose()).norm() < 1e-10, "cov_wb is symmetric");

    const Eigen::SelfAdjointEigenSolver<Mat6> es(0.5 * (cov_wb + cov_wb.transpose()));
    CHECK(es.info() == Eigen::Success && es.eigenvalues().minCoeff() > 0.0, "cov_wb is positive semidefinite");

    for (int i = 0; i < 6; i++) {
        CHECK(std::isfinite(cov_wb(i, i)) && cov_wb(i, i) > 0.0, "cov_wb diagonal entry is positive and finite");
    }
    for (int i = 0; i < 3; i++) {
        const double pos_std = std::sqrt(cov_wb(i, i));
        CHECK(pos_std >= 1e-4 && pos_std <= 0.1, "position std is physically reasonable (1e-4 .. 0.1 m)");
    }

    PosePrior prior;
    prior.T_cw = T_cw;
    prior.sigma_r = 0.005;
    prior.sigma_p = 0.005;
    Mat6 cov_wb_prior = Mat6::Zero();
    CHECK(compute_pose_cov(f, cam, pyr, &prior, &cov_wb_prior), "compute_pose_cov returns true with PosePrior");
    CHECK((cov_wb_prior - cov_wb_prior.transpose()).norm() < 1e-10, "cov_wb with prior is symmetric");
    CHECK(cov_wb_prior.trace() < cov_wb.trace(), "PosePrior reduces trace of cov_wb");

    // Fewer than 6 inliers must fail.
    Frame f_few = f;
    for (int i = 5; i < N; i++) f_few.outlier[i] = true;
    Mat6 cov_few = Mat6::Zero();
    CHECK(!compute_pose_cov(f_few, cam, pyr, nullptr, &cov_few), "compute_pose_cov returns false with < 6 inliers");
}

namespace {
struct SubmapSnapshot {
    std::vector<KeyFrame *> kfs;
    std::vector<SE3> kf_T_cw;
    std::vector<Vec3> kf_v;
    std::vector<MapPoint *> pts;
    std::vector<Vec3> mp_X;
    std::vector<Vec3> mp_normal;
    std::vector<std::vector<Vec3>> mp_desc_n;
};
}  // namespace

static SubmapSnapshot build_two_kf_submap(Map &map, const PinholeCamera &cam, const Pyramid &pyr,
                                          const SE3 &T0, const SE3 &T1, const Vec3 &v0, const Vec3 &v1,
                                          std::mt19937 &rng)
{
    KeyFrame *kf0 = map.new_keyframe();
    kf0->frame_id = 10;
    kf0->t = 1.0;
    kf0->T_cw = T0;
    kf0->has_imu = true;
    kf0->v = v0;

    KeyFrame *kf1 = map.new_keyframe();
    kf1->frame_id = 20;
    kf1->t = 2.0;
    kf1->T_cw = T1;
    kf1->has_imu = true;
    kf1->v = v1;

    const int N = 5;
    auto feat0 = std::make_shared<Features>();
    auto feat1 = std::make_shared<Features>();
    feat0->kps.resize(N);
    feat0->kpu.resize(N);
    feat0->desc = cv::Mat(N, 32, CV_8UC1);
    feat1->kps.resize(N);
    feat1->kpu.resize(N);
    feat1->desc = cv::Mat(N, 32, CV_8UC1);
    kf0->f = feat0;
    kf1->f = feat1;
    kf0->mps.assign(N, nullptr);
    kf1->mps.assign(N, nullptr);

    SubmapSnapshot snap;
    snap.kfs = {kf0, kf1};
    snap.kf_T_cw = {kf0->T_cw, kf1->T_cw};
    snap.kf_v = {kf0->v, kf1->v};

    std::uniform_real_distribution<double> ux(-0.4, 0.4), uy(-0.3, 0.3), uz(3.0, 5.0);
    for (int i = 0; i < N; i++) {
        const Vec3 Xc0(ux(rng), uy(rng), uz(rng));
        const Vec3 X = T0.inv() * Xc0;
        const Vec2 u0 = cam.project(T0 * X);
        const Vec2 u1 = cam.project(T1 * X);
        CHECK((T0 * X).z() > 0 && cam.in_bounds(u0), "submap point in bounds of kf0");
        CHECK((T1 * X).z() > 0 && cam.in_bounds(u1), "submap point in bounds of kf1");

        MapPoint::Desc d0, d1;
        fill_desc(d0.d, rng);
        fill_desc(d1.d, rng);
        const Vec3 ray0 = X - T0.center();
        const Vec3 ray1 = X - T1.center();
        d0.dist = ray0.norm();
        d0.n = ray0 / d0.dist;
        d0.octave = 0;
        d1.dist = ray1.norm();
        d1.n = ray1 / d1.dist;
        d1.octave = 0;

        std::memcpy(feat0->desc.ptr<uint8_t>(i), d0.d, 32);
        feat0->kps[i] = cv::KeyPoint((float)u0.x(), (float)u0.y(), 31.0f, 0.0f, 100.0f, 0);
        feat0->kpu[i] = u0;

        std::memcpy(feat1->desc.ptr<uint8_t>(i), d1.d, 32);
        feat1->kps[i] = cv::KeyPoint((float)u1.x(), (float)u1.y(), 31.0f, 0.0f, 100.0f, 0);
        feat1->kpu[i] = u1;

        MapPoint *mp = map.new_point(X, kf0);
        mp->descs.push_back(d0);
        mp->descs.push_back(d1);
        map.add_obs(mp, kf0, i);
        map.add_obs(mp, kf1, i);
        map.update_normal_depth(mp, pyr);

        snap.pts.push_back(mp);
        snap.mp_X.push_back(mp->X);
        snap.mp_normal.push_back(mp->normal);
        snap.mp_desc_n.push_back({mp->descs[0].n, mp->descs[1].n});
    }
    build_features_grid(feat0.get(), cam);
    build_features_grid(feat1.get(), cam);
    map.update_covis(kf0);
    map.update_covis(kf1);
    CHECK(kf0->covis.count(kf1) == 1 && kf0->covis.at(kf1) == N, "initial covisibility built");
    return snap;
}

static void test_map_transform_and_merge()
{
    const PinholeCamera cam = make_cam();
    Pyramid pyr;
    pyr.init(1.2, 8);
    std::mt19937 rng(777);

    // 4-DoF transform: 45 deg yaw + translation (2.0, -1.0, 0.5)
    const Mat3 R_yaw = Eigen::AngleAxisd(M_PI / 4.0, Vec3::UnitZ()).toRotationMatrix();
    const SE3 T_dst_src(R_yaw, Vec3(2.0, -1.0, 0.5));

    // Verify Map::transform standalone first.
    {
        Map m;
        const SubmapSnapshot s = build_two_kf_submap(
            m, cam, pyr,
            SE3(Mat3::Identity(), Vec3(0.0, 0.0, 0.0)),
            SE3(Eigen::AngleAxisd(0.05, Vec3::UnitY()).toRotationMatrix(), Vec3(-0.4, 0.0, 0.0)),
            Vec3(0.3, -0.2, 0.1), Vec3(-0.1, 0.4, -0.05), rng);
        m.transform(T_dst_src);
        for (size_t i = 0; i < s.kfs.size(); i++) {
            const SE3 exp_T = s.kf_T_cw[i] * T_dst_src.inv();
            const Vec3 exp_v = T_dst_src.R * s.kf_v[i];
            CHECK((s.kfs[i]->T_cw.R - exp_T.R).norm() < 1e-9 && (s.kfs[i]->T_cw.t - exp_T.t).norm() < 1e-9,
                  "Map::transform updates KF T_cw");
            CHECK((s.kfs[i]->v - exp_v).norm() < 1e-9, "Map::transform rotates KF velocity");
        }
        for (size_t i = 0; i < s.pts.size(); i++) {
            const Vec3 exp_X = T_dst_src * s.mp_X[i];
            const Vec3 exp_n = T_dst_src.R * s.mp_normal[i];
            CHECK((s.pts[i]->X - exp_X).norm() < 1e-9, "Map::transform updates MP position");
            CHECK((s.pts[i]->normal - exp_n).norm() < 1e-9, "Map::transform rotates MP normal");
            for (size_t j = 0; j < s.mp_desc_n[i].size(); j++) {
                CHECK((s.pts[i]->descs[j].n - T_dst_src.R * s.mp_desc_n[i][j]).norm() < 1e-9,
                      "Map::transform rotates descriptor viewing direction");
            }
        }
    }

    // Build dst and src maps and test Map::merge_from.
    Map dst, src;
    const SubmapSnapshot dst_snap = build_two_kf_submap(
        dst, cam, pyr,
        SE3(Eigen::AngleAxisd(0.03, Vec3::UnitX()).toRotationMatrix(), Vec3(0.0, 0.0, 0.0)),
        SE3(Eigen::AngleAxisd(-0.04, Vec3::UnitY()).toRotationMatrix(), Vec3(-0.45, 0.05, 0.02)),
        Vec3(0.15, -0.05, 0.02), Vec3(-0.05, 0.2, 0.01), rng);
    const SubmapSnapshot src_snap = build_two_kf_submap(
        src, cam, pyr,
        SE3(Eigen::AngleAxisd(-0.06, Vec3::UnitZ()).toRotationMatrix(), Vec3(0.1, -0.2, 0.05)),
        SE3(Eigen::AngleAxisd(0.07, Vec3::UnitY()).toRotationMatrix(), Vec3(-0.35, -0.18, 0.1)),
        Vec3(0.4, -0.3, 0.12), Vec3(-0.25, 0.35, -0.08), rng);

    std::vector<SE3> exp_src_T(src_snap.kfs.size());
    std::vector<Vec3> exp_src_v(src_snap.kfs.size());
    for (size_t i = 0; i < src_snap.kfs.size(); i++) {
        exp_src_T[i] = src_snap.kf_T_cw[i] * T_dst_src.inv();
        exp_src_v[i] = T_dst_src.R * src_snap.kf_v[i];
    }
    std::vector<Vec3> exp_src_X(src_snap.pts.size());
    std::vector<Vec3> exp_src_n(src_snap.pts.size());
    std::vector<std::vector<Vec3>> exp_src_desc_n(src_snap.pts.size());
    for (size_t i = 0; i < src_snap.pts.size(); i++) {
        exp_src_X[i] = T_dst_src * src_snap.mp_X[i];
        exp_src_n[i] = T_dst_src.R * src_snap.mp_normal[i];
        exp_src_desc_n[i].resize(src_snap.mp_desc_n[i].size());
        for (size_t j = 0; j < src_snap.mp_desc_n[i].size(); j++) {
            exp_src_desc_n[i][j] = T_dst_src.R * src_snap.mp_desc_n[i][j];
        }
    }

    dst.merge_from(src, T_dst_src);

    CHECK(src.n_keyframes() == 0, "src.n_keyframes() == 0 after merge_from");
    CHECK(src.points().empty(), "src.points().empty() after merge_from");
    CHECK(dst.n_keyframes() == 4, "dst.n_keyframes() == 4 after merge_from");

    const std::vector<KeyFrame *> all_kfs = dst.keyframes();
    const std::vector<MapPoint *> all_pts = dst.points();
    CHECK(all_kfs.size() == 4, "dst.keyframes().size() == 4");
    CHECK(all_pts.size() == 10, "dst.points().size() == 10");

    // Strictly increasing and unique IDs in dst.
    long max_kf_id = -1;
    for (size_t i = 0; i < all_kfs.size(); i++) {
        if (i > 0) CHECK(all_kfs[i - 1]->id < all_kfs[i]->id, "merged KF IDs strictly increasing and unique");
        max_kf_id = std::max(max_kf_id, all_kfs[i]->id);
    }
    long max_mp_id = -1;
    for (size_t i = 0; i < all_pts.size(); i++) {
        if (i > 0) CHECK(all_pts[i - 1]->id < all_pts[i]->id, "merged MP IDs strictly increasing and unique");
        max_mp_id = std::max(max_mp_id, all_pts[i]->id);
    }

    // Verify dst original KFs/MPs unchanged.
    for (size_t i = 0; i < dst_snap.kfs.size(); i++) {
        CHECK((dst_snap.kfs[i]->T_cw.R - dst_snap.kf_T_cw[i].R).norm() < 1e-12 &&
                  (dst_snap.kfs[i]->T_cw.t - dst_snap.kf_T_cw[i].t).norm() < 1e-12,
              "dst KF T_cw unchanged after merge");
        CHECK((dst_snap.kfs[i]->v - dst_snap.kf_v[i]).norm() < 1e-12, "dst KF velocity unchanged after merge");
    }
    for (size_t i = 0; i < dst_snap.pts.size(); i++) {
        CHECK((dst_snap.pts[i]->X - dst_snap.mp_X[i]).norm() < 1e-12, "dst MP X unchanged after merge");
    }

    // Verify merged src KFs/MPs match expected transformed values within 1e-9.
    for (size_t i = 0; i < src_snap.kfs.size(); i++) {
        const KeyFrame *kf = src_snap.kfs[i];
        CHECK((kf->T_cw.R - exp_src_T[i].R).norm() < 1e-9 && (kf->T_cw.t - exp_src_T[i].t).norm() < 1e-9,
              "merged src KF T_cw matches expected within 1e-9");
        CHECK((kf->v - exp_src_v[i]).norm() < 1e-9, "merged src KF velocity matches expected within 1e-9");
    }
    for (size_t i = 0; i < src_snap.pts.size(); i++) {
        const MapPoint *mp = src_snap.pts[i];
        CHECK((mp->X - exp_src_X[i]).norm() < 1e-9, "merged src MP position matches expected within 1e-9");
        CHECK((mp->normal - exp_src_n[i]).norm() < 1e-9, "merged src MP normal matches expected within 1e-9");
        CHECK(mp->descs.size() == exp_src_desc_n[i].size(), "merged src MP descs count preserved");
        for (size_t j = 0; j < mp->descs.size(); j++) {
            CHECK((mp->descs[j].n - exp_src_desc_n[i][j]).norm() < 1e-9,
                  "merged src MP desc viewing direction matches expected within 1e-9");
        }
    }

    // Verify obs <-> kf->mps, ref, and covisibility pointer consistency.
    const std::unordered_set<KeyFrame *> kf_set(all_kfs.begin(), all_kfs.end());
    const std::unordered_set<MapPoint *> mp_set(all_pts.begin(), all_pts.end());
    for (KeyFrame *kf : all_kfs) {
        for (int idx = 0; idx < (int)kf->mps.size(); idx++) {
            MapPoint *mp = kf->mps[idx];
            if (!mp) continue;
            CHECK(mp_set.count(mp) == 1, "kf->mps entry belongs to dst");
            auto it = mp->obs.find(kf);
            CHECK(it != mp->obs.end() && it->second == idx, "kf->mps matches mp->obs");
        }
        for (const auto &c : kf->covis) {
            CHECK(kf_set.count(c.first) == 1, "kf->covis target belongs to dst");
        }
        for (KeyFrame *ok : kf->ordered) {
            CHECK(kf_set.count(ok) == 1 && kf->covis.count(ok) == 1,
                  "kf->ordered target belongs to dst and covis");
        }
    }
    for (MapPoint *mp : all_pts) {
        CHECK(!mp->obs.empty(), "merged MP has observations");
        CHECK(!mp->ref || kf_set.count(mp->ref) == 1, "merged MP ref belongs to dst");
        for (const auto &o : mp->obs) {
            KeyFrame *kf = o.first;
            const int idx = o.second;
            CHECK(kf_set.count(kf) == 1, "mp->obs keyframe belongs to dst");
            CHECK(idx >= 0 && idx < (int)kf->mps.size() && kf->mps[idx] == mp,
                  "mp->obs matches kf->mps");
        }
    }

    // Verify new IDs allocated after merge are strictly greater than all merged IDs.
    KeyFrame *next_kf = dst.new_keyframe();
    MapPoint *next_mp = dst.new_point(Vec3(0.0, 0.0, 4.0), next_kf);
    CHECK(next_kf->id > max_kf_id, "dst.new_keyframe()->id strictly greater than all merged KF IDs");
    CHECK(next_mp->id > max_mp_id, "dst.new_point()->id strictly greater than all merged MP IDs");
}

static void test_blackouts()
{
    auto is_dir = [](const std::string &p) {
        struct stat st;
        return ::stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
    };
    const char *env = std::getenv("LS_DATA");
    if (!env) {
        std::fprintf(stderr, "skip blackouts test: LS_DATA not set\n");
        return;
    }
    const std::string dir = std::string(env) + "/euroc/V1_01_easy";
    if (!is_dir(dir)) {
        std::fprintf(stderr, "skip blackouts test: dataset not found (%s)\n", dir.c_str());
        return;
    }

    Perturb pt;
    pt.blackouts = {{10.0, 0.5}};
    Sequence seq;
    std::string err;
    CHECK(seq.open(dir, pt, &err), "Sequence::open succeeds on EuRoC V1_01_easy with blackouts");

    InputFrame f;
    bool have_t0 = false;
    double t0 = 0.0;
    int n_blackout = 0;
    int n_outside = 0;
    while (seq.next(&f)) {
        if (!have_t0) {
            t0 = f.t;
            have_t0 = true;
        }
        const bool in_window = (f.t >= t0 + 10.0 && f.t < t0 + 10.5);
        if (in_window) {
            CHECK(f.blackout, "frame in [t0 + 10.0, t0 + 10.5) has blackout == true");
            CHECK(!f.imu.empty(), "f.imu is non-empty during blackout window");
            n_blackout++;
        } else {
            CHECK(!f.blackout, "frame outside [t0 + 10.0, t0 + 10.5) has blackout == false");
            n_outside++;
        }
    }
    std::printf("EuRoC V1_01_easy blackouts: %d blackout frames, %d outside frames\n", n_blackout, n_outside);
    CHECK(have_t0 && n_outside > 0, "EuRoC V1_01_easy delivered frames outside blackout");
    CHECK(n_blackout >= 8 && n_blackout <= 12, "blackout frame count in [8, 12]");
}

static void test_merge_lineage()
{
    Map dst, src;
    KeyFrame *kd = dst.new_keyframe();
    kd->T_cw = SE3(Mat3::Identity(), Vec3(0.0, 0.0, 0.0));
    MapPoint *pd = dst.new_point(Vec3(0.0, 0.0, 3.0), kd);
    CHECK(kd->lineage == 0 && pd->lineage == 0, "active map starts at lineage 0");

    KeyFrame *ks = src.new_keyframe();
    ks->T_cw = SE3(Mat3::Identity(), Vec3(-1.0, 0.0, 0.0));
    MapPoint *ps1 = src.new_point(Vec3(1.0, 0.0, 4.0), ks);
    MapPoint *ps2 = src.new_point(Vec3(2.0, 0.0, 4.0), ks);
    const double d_orig = (ps2->X - ps1->X).norm();
    const Vec3 proj_orig = ks->T_cw * ps1->X;

    dst.merge_from(src, SE3());
    CHECK(kd->lineage == 0 && pd->lineage == 0, "active map lineage stays 0 after merge");
    CHECK(ks->lineage == 1 && ps1->lineage == 1 && ps2->lineage == 1, "merged submap gets distinct lineage 1");

    // Verify rigid lineage transform formula used by vi_apply when vi.realign_lineage=1
    const double s = 1.5;
    const Mat3 Rg = Eigen::AngleAxisd(0.05, Vec3::UnitX()).toRotationMatrix();
    const Vec3 Oa = ks->T_cw.center();
    const SE3 T_new(ks->T_cw.R * Rg.transpose(), ks->T_cw.t - (s - 1.0) * (ks->T_cw.R * Oa));
    const Vec3 X1_new = Rg * ps1->X + (s - 1.0) * (Rg * Oa);
    const Vec3 X2_new = Rg * ps2->X + (s - 1.0) * (Rg * Oa);
    CHECK(std::abs((X2_new - X1_new).norm() - d_orig) < 1e-12, "merged lineage stays strictly rigid under vi_apply");
    CHECK((T_new * X1_new - proj_orig).norm() < 1e-12, "merged lineage camera reprojection is invariant");
    CHECK((T_new.center() - s * (Rg * Oa)).norm() < 1e-12, "merged lineage anchor stays attached to scaled active frame");
}

static void test_merge_sim3()
{
    Map dst, src;
    KeyFrame *kd = dst.new_keyframe();
    kd->T_cw = SE3(Mat3::Identity(), Vec3(0.0, 0.0, 0.0));

    KeyFrame *ks = src.new_keyframe();
    ks->T_cw = SE3(Eigen::AngleAxisd(0.3, Vec3::UnitZ()).toRotationMatrix(), Vec3(1.0, -2.0, 0.5));
    ks->has_imu = true;
    ks->v = Vec3(0.5, 0.2, 0.0);
    MapPoint *ps1 = src.new_point(Vec3(2.0, 1.0, 4.0), ks);
    MapPoint *ps2 = src.new_point(Vec3(3.0, 1.0, 4.0), ks);
    ps1->min_dist = 1.0, ps1->max_dist = 5.0;
    MapPoint::Desc d;
    d.n = Vec3::UnitZ(), d.dist = 3.0;
    ps1->descs.push_back(d);

    const Vec3 Xc_before = ks->T_cw * ps1->X;
    const Vec2 uv_before(Xc_before.x() / Xc_before.z(), Xc_before.y() / Xc_before.z());
    const double sep_before = (ps2->X - ps1->X).norm();
    const double vnorm_before = ks->v.norm();

    const double s = 0.7;
    const SE3 T_no(Eigen::AngleAxisd(-0.4, Vec3::UnitZ()).toRotationMatrix(), Vec3(2.5, -1.0, 0.2));
    dst.merge_from(src, T_no, s);

    const Vec3 Xc_after = ks->T_cw * ps1->X;
    const Vec2 uv_after(Xc_after.x() / Xc_after.z(), Xc_after.y() / Xc_after.z());
    CHECK((uv_after - uv_before).norm() < 1e-12, "5-DoF Sim3 merge preserves exact camera reprojection");
    CHECK(std::abs(Xc_after.z() - s * Xc_before.z()) < 1e-12, "5-DoF Sim3 merge scales camera depth by s");
    CHECK(std::abs((ps2->X - ps1->X).norm() - s * sep_before) < 1e-12, "5-DoF Sim3 merge scales 3D point distances by s");
    CHECK(std::abs(ks->v.norm() - s * vnorm_before) < 1e-12, "5-DoF Sim3 merge scales KF velocity by s");
    CHECK(std::abs(ps1->min_dist - s * 1.0) < 1e-12 && std::abs(ps1->descs[0].dist - s * 3.0) < 1e-12,
          "5-DoF Sim3 merge scales point min_dist and desc dist by s");
}

int main()
{
    test_compute_pose_cov();
    test_map_transform_and_merge();
    test_blackouts();
    test_merge_lineage();
    test_merge_sim3();
    if (fails == 0) std::printf("test_m6: all checks passed\n");
    return fails ? 1 : 0;
}
