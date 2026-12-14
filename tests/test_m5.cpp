// M5 unit checks: Map::save / Map::load binary serialization round-trip, MihIndex on a loaded
// map (query, match_neighborhood, solve_pnp), and Map::load error handling.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <sys/stat.h>
#include <vector>

#include <opencv2/core.hpp>

#include "ba_costs.h"
#include "camera.h"
#include "dataset.h"
#include "map.h"
#include "mih.h"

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

static double rot_err_deg(const Mat3 &A, const Mat3 &B)
{
    const Mat3 dR = A * B.transpose();
    const double c = std::max(-1.0, std::min(1.0, 0.5 * (dR.trace() - 1.0)));
    return std::acos(c) * 180.0 / M_PI;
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

static void test_map_roundtrip_and_mih()
{
    const PinholeCamera cam = make_cam();
    std::mt19937 rng(1337);
    Pyramid pyr;
    pyr.init(1.2, 8);

    Map map;
    KeyFrame *kf0 = map.new_keyframe();
    kf0->frame_id = 10;
    kf0->t = 1.0;
    kf0->T_cw = SE3(Eigen::AngleAxisd(0.08, Vec3(0.1, 1.0, -0.2).normalized()).toRotationMatrix(),
                    Vec3(0.1, -0.05, 0.02));
    kf0->has_imu = true;
    kf0->v = Vec3(0.2, -0.1, 0.05);

    KeyFrame *kf1 = map.new_keyframe();
    kf1->frame_id = 20;
    kf1->t = 2.0;
    kf1->T_cw = SE3(Eigen::AngleAxisd(-0.07, Vec3(-0.2, 1.0, 0.1).normalized()).toRotationMatrix(),
                    Vec3(-0.35, 0.05, 0.1));
    kf1->has_imu = true;
    kf1->v = Vec3(-0.1, 0.15, -0.02);

    const int N = 30;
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

    std::uniform_real_distribution<double> ux(-0.9, 0.9), uy(-0.7, 0.7), uz(2.8, 5.5);
    std::vector<MapPoint *> orig_pts;
    orig_pts.reserve(N);

    for (int i = 0; i < N; i++) {
        const Vec3 Xc0(ux(rng), uy(rng), uz(rng));
        const Vec3 X = kf0->T_cw.inv() * Xc0;
        const Vec2 u0 = cam.project(kf0->T_cw * X);
        const Vec2 u1 = cam.project(kf1->T_cw * X);
        CHECK((kf0->T_cw * X).z() > 0 && cam.in_bounds(u0), "point in front and bounds of kf0");
        CHECK((kf1->T_cw * X).z() > 0 && cam.in_bounds(u1), "point in front and bounds of kf1");

        MapPoint::Desc d0, d1;
        fill_desc(d0.d, rng);
        fill_desc(d1.d, rng);
        const Vec3 v0 = X - kf0->T_cw.center();
        const Vec3 v1 = X - kf1->T_cw.center();
        d0.dist = v0.norm();
        d0.n = v0 / d0.dist;
        d0.octave = 0;
        d1.dist = v1.norm();
        d1.n = v1 / d1.dist;
        d1.octave = 0;

        std::memcpy(feat0->desc.ptr<uint8_t>(i), d0.d, 32);
        feat0->kps[i] = cv::KeyPoint((float)u0.x(), (float)u0.y(), 31.0f, 0.0f, 100.0f, 0);
        feat0->kpu[i] = u0;

        const bool two_descs = (i % 3 != 0);
        std::memcpy(feat1->desc.ptr<uint8_t>(i), two_descs ? d1.d : d0.d, 32);
        feat1->kps[i] = cv::KeyPoint((float)u1.x(), (float)u1.y(), 31.0f, 0.0f, 100.0f, 0);
        feat1->kpu[i] = u1;

        MapPoint *mp = map.new_point(X, kf0);
        mp->descs.push_back(d0);
        if (two_descs) mp->descs.push_back(d1);
        map.add_obs(mp, kf0, i);
        map.add_obs(mp, kf1, i);
        map.update_normal_depth(mp, pyr);
        orig_pts.push_back(mp);
    }

    build_features_grid(feat0.get(), cam);
    build_features_grid(feat1.get(), cam);
    map.update_covis(kf0);
    map.update_covis(kf1);

    const std::string path = "/tmp/test_m5_map.bin";
    const MapMeta meta_out{true, true, Vec3(0.01, -0.02, 0.03), Vec3(-0.001, 0.002, -0.003)};
    std::string err;
    CHECK(map.save(path, meta_out, &err), "Map::save succeeds");

    Map loaded;
    MapMeta meta_in;
    CHECK(loaded.load(path, cam, 8, &meta_in, &err), "Map::load succeeds");

    CHECK(loaded.n_keyframes() == 2, "loaded n_keyframes() == 2");
    const auto lkfs = loaded.keyframes();
    const auto lpts = loaded.points();
    CHECK(lkfs.size() == 2, "loaded keyframes().size() == 2");
    CHECK(lpts.size() == (size_t)N, "loaded points().size() == 30");

    CHECK(meta_in.vi_done == meta_out.vi_done, "MapMeta::vi_done round-trip");
    CHECK(meta_in.has_bias == meta_out.has_bias, "MapMeta::has_bias round-trip");
    CHECK((meta_in.ba - meta_out.ba).norm() < 1e-12, "MapMeta::ba round-trip");
    CHECK((meta_in.bg - meta_out.bg).norm() < 1e-12, "MapMeta::bg round-trip");

    KeyFrame *lkf0 = lkfs[0];
    KeyFrame *lkf1 = lkfs[1];
    CHECK(lkf0->id == kf0->id && lkf1->id == kf1->id, "keyframe ids preserved");
    CHECK(rot_err_deg(lkf0->T_cw.R, kf0->T_cw.R) < 1e-9 && (lkf0->T_cw.t - kf0->T_cw.t).norm() < 1e-12,
          "kf0 T_cw round-trip");
    CHECK(rot_err_deg(lkf1->T_cw.R, kf1->T_cw.R) < 1e-9 && (lkf1->T_cw.t - kf1->T_cw.t).norm() < 1e-12,
          "kf1 T_cw round-trip");

    CHECK(lkf0->ordered.size() == 1 && lkf0->ordered[0] == lkf1 && lkf0->covis.at(lkf1) == N,
          "kf0 covisibility ordered and weight preserved");
    CHECK(lkf1->ordered.size() == 1 && lkf1->ordered[0] == lkf0 && lkf1->covis.at(lkf0) == N,
          "kf1 covisibility ordered and weight preserved");

    for (int i = 0; i < N; i++) {
        const MapPoint *omp = orig_pts[i];
        const MapPoint *lmp = lpts[i];
        CHECK(lmp->id == omp->id, "MapPoint id preserved");
        CHECK((lmp->X - omp->X).norm() < 1e-12, "MapPoint::X preserved");
        CHECK(lmp->descs.size() == omp->descs.size(), "MapPoint::descs size preserved");
        for (size_t j = 0; j < omp->descs.size(); j++) {
            CHECK(std::memcmp(lmp->descs[j].d, omp->descs[j].d, 32) == 0, "MapPoint::descs bytes preserved");
            CHECK((lmp->descs[j].n - omp->descs[j].n).norm() < 1e-12, "MapPoint::descs normal preserved");
            CHECK(std::abs(lmp->descs[j].dist - omp->descs[j].dist) < 1e-12, "MapPoint::descs dist preserved");
            CHECK(lmp->descs[j].octave == omp->descs[j].octave, "MapPoint::descs octave preserved");
        }
        const Vec2 &u0 = lkf0->f->kpu[i];
        const std::vector<int> near = lkf0->f->in_area(u0.x(), u0.y(), 2.0);
        CHECK(std::find(near.begin(), near.end(), i) != near.end(),
              "Features::in_area returns matching keypoint on loaded kf0");
    }

    // 2. MihIndex on the loaded map
    MihIndex mih;
    mih.build(loaded);
    CHECK(mih.n_points() == (size_t)N, "MihIndex built with 30 points");

    MihParams mp;
    int votes = 0;
    const std::vector<KeyFrame *> cands = mih.query(*kf0->f, mp, &votes);
    CHECK(!cands.empty() && cands[0] == lkf0 && votes == N,
          "MihIndex::query returns loaded kf0 with expected votes");

    std::vector<std::pair<int, MapPoint *>> matches;
    MihIndex::match_neighborhood(*kf0->f, cands[0], mp, &matches);
    CHECK((int)matches.size() == N, "MihIndex::match_neighborhood finds all 30 matches");

    SE3 T_est;
    std::vector<std::pair<int, MapPoint *>> inliers;
    const bool pnp_ok = MihIndex::solve_pnp(*kf0->f, matches, cam, mp, 10, 42, &T_est, &inliers);
    CHECK(pnp_ok, "MihIndex::solve_pnp succeeds on loaded map");
    CHECK((int)inliers.size() == N, "MihIndex::solve_pnp keeps all 30 inliers");
    const double t_err = (T_est.t - kf0->T_cw.t).norm();
    const double c_err = (T_est.center() - kf0->T_cw.center()).norm();
    const double r_err = rot_err_deg(T_est.R, kf0->T_cw.R);
    CHECK(t_err < 1e-3 && c_err < 1e-3, "solve_pnp recovers kf0 translation within 1e-3 m");
    CHECK(r_err < 0.1, "solve_pnp recovers kf0 rotation within 0.1 deg");

    std::remove(path.c_str());
}

static void test_load_errors()
{
    const PinholeCamera cam = make_cam();
    Map m;
    MapMeta meta;
    std::string err;

    CHECK(!m.load("/tmp/test_m5_nonexistent_file_xyz.bin", cam, 8, &meta, &err),
          "Map::load returns false on nonexistent file");

    const std::string bad_path = "/tmp/test_m5_bad_magic.bin";
    {
        std::ofstream os(bad_path, std::ios::binary);
        const char bad_magic[12] = {'B', 'A', 'D', 'M', 'A', 'G', 'I', 'C', 1, 0, 0, 0};
        os.write(bad_magic, sizeof(bad_magic));
    }
    CHECK(!m.load(bad_path, cam, 8, &meta, &err), "Map::load returns false on corrupted magic");
    std::remove(bad_path.c_str());

    // huge keyframe count with no payload: must be rejected without allocating
    const std::string huge_path = "/tmp/test_m5_huge_nk.bin";
    {
        std::ofstream os(huge_path, std::ios::binary);
        const char magic[8] = {'L', 'S', 'M', 'A', 'P', '0', '0', '1'};
        const int32_t ver = 1;
        const uint8_t flags[2] = {0, 0};
        const double bias[6] = {0, 0, 0, 0, 0, 0};
        const uint32_t nk = 0xFFFFFFFFu;
        os.write(magic, 8);
        os.write(reinterpret_cast<const char *>(&ver), sizeof(ver));
        os.write(reinterpret_cast<const char *>(flags), sizeof(flags));
        os.write(reinterpret_cast<const char *>(bias), sizeof(bias));
        os.write(reinterpret_cast<const char *>(&nk), sizeof(nk));
    }
    err.clear();
    CHECK(!m.load(huge_path, cam, 8, &meta, &err), "Map::load returns false on oversized keyframe count");
    CHECK(m.n_keyframes() == 0, "Map is empty after oversized keyframe count");
    std::remove(huge_path.c_str());

    // keypoint octave outside [0, n_levels)
    const std::string oct_path = "/tmp/test_m5_octave.bin";
    {
        Map small;
        KeyFrame *kf = small.new_keyframe();
        kf->frame_id = 1;
        kf->t = 0.0;
        auto feat = std::make_shared<Features>();
        feat->kps.assign(1, cv::KeyPoint(320.0f, 240.0f, 31.0f, 0.0f, 100.0f, 0));
        feat->kpu.assign(1, Vec2(320.0, 240.0));
        feat->desc = cv::Mat::zeros(1, 32, CV_8UC1);
        kf->f = feat;
        kf->mps.assign(1, nullptr);
        build_features_grid(feat.get(), cam);
        CHECK(small.save(oct_path, MapMeta{}, &err), "Map::save succeeds for octave test map");
    }
    CHECK(m.load(oct_path, cam, 8, &meta, &err), "Map::load accepts octave 0 with n_levels 8");
    err.clear();
    CHECK(!m.load(oct_path, cam, 0, &meta, &err), "Map::load returns false on octave out of range");
    CHECK(!err.empty(), "Map::load sets err on octave out of range");
    CHECK(m.n_keyframes() == 0, "Map is empty after octave out of range");
    std::remove(oct_path.c_str());
}

static void test_wheel_vel_cost_jacobian()
{
    const SE3 T_bi(so3_exp(Vec3(0.05, -0.08, 1.57)), Vec3(0.18, -0.04, 0.09));
    const Mat3 R_bc = so3_exp(Vec3(-1.45, 0.03, 0.07));
    const ba::PoseManifold man;
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> U(-1.0, 1.0);

    double max_err = 0.0;
    const double h = 1e-6;
    for (int trial = 0; trial < 10; trial++) {
        const SE3 T_cw(so3_exp(Vec3(0.8 * U(rng), 0.8 * U(rng), 0.8 * U(rng))),
                       Vec3(2.0 * U(rng), 2.0 * U(rng), 2.0 * U(rng)));
        ba::PoseBlock pb;
        pb.set(T_cw);
        double vb[9];
        for (int i = 0; i < 9; i++) vb[i] = (i < 3 ? 1.5 : 0.05) * U(rng);

        const double vx = 0.8 * U(rng);
        const double wz = 0.6 * U(rng);
        const double sigma_v = 0.05 + 0.02 * std::abs(U(rng));
        const double sigma_nh = 0.08 + 0.02 * std::abs(U(rng));
        ba::WheelVelCost cost(T_bi, R_bc, vx, wz, sigma_v, sigma_nh);

        const double *x[2] = {pb.x, vb};
        double r[3];
        double Jp[3 * 7], Jv[3 * 9];
        double *J[2] = {Jp, Jv};
        CHECK(cost.Evaluate(x, r, J), "WheelVelCost::Evaluate succeeds");

        // Column 6 of pose ambient Jacobian must be zero (PoseManifold PlusJacobian is [I6; 0]).
        for (int row = 0; row < 3; row++) {
            max_err = std::max(max_err, std::abs(Jp[row * 7 + 6]));
        }

        // Block 0: PoseManifold::Plus perturbation (6D tangent)
        for (int c = 0; c < 6; c++) {
            double d[6] = {0, 0, 0, 0, 0, 0};
            double xp[7], xm[7], rp[3], rm[3];
            d[c] = h;
            man.Plus(pb.x, d, xp);
            d[c] = -h;
            man.Plus(pb.x, d, xm);
            const double *x_p[2] = {xp, vb};
            const double *x_m[2] = {xm, vb};
            CHECK(cost.Evaluate(x_p, rp, nullptr), "WheelVelCost::Evaluate (+h pose) succeeds");
            CHECK(cost.Evaluate(x_m, rm, nullptr), "WheelVelCost::Evaluate (-h pose) succeeds");
            for (int row = 0; row < 3; row++) {
                const double num = (rp[row] - rm[row]) / (2.0 * h);
                const double err = std::abs(num - Jp[row * 7 + c]);
                max_err = std::max(max_err, err);
            }
        }

        // Block 1: standard perturbation on [v, ba, bg] (9D)
        for (int c = 0; c < 9; c++) {
            double vbp[9], vbm[9], rp[3], rm[3];
            std::memcpy(vbp, vb, sizeof(vb));
            std::memcpy(vbm, vb, sizeof(vb));
            vbp[c] += h;
            vbm[c] -= h;
            const double *x_p[2] = {pb.x, vbp};
            const double *x_m[2] = {pb.x, vbm};
            CHECK(cost.Evaluate(x_p, rp, nullptr), "WheelVelCost::Evaluate (+h vb) succeeds");
            CHECK(cost.Evaluate(x_m, rm, nullptr), "WheelVelCost::Evaluate (-h vb) succeeds");
            for (int row = 0; row < 3; row++) {
                const double num = (rp[row] - rm[row]) / (2.0 * h);
                const double err = std::abs(num - Jv[row * 9 + c]);
                max_err = std::max(max_err, err);
            }
        }
    }
    std::printf("WheelVelCost Jacobian max abs error: %.2e\n", max_err);
    CHECK(max_err < 1e-6, "WheelVelCost analytic Jacobian matches finite differences within 1e-6");
}

static void test_openloris_odom()
{
    auto is_dir = [](const std::string &p) {
        struct stat st;
        return ::stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
    };
    std::string dir;
    if (const char *d = std::getenv("LS_DATA")) {
        const std::string cand = std::string(d) + "/openloris/t265/office1-1";
        if (is_dir(cand)) dir = cand;
    }
    if (dir.empty() && is_dir("/data/openloris/t265/office1-1")) {
        dir = "/data/openloris/t265/office1-1";
    }
    if (dir.empty()) {
        std::fprintf(stderr, "skip openloris odom test: dataset not found\n");
        return;
    }

    Sequence seq;
    std::string err;
    CHECK(seq.open(dir, Perturb{}, &err), "Sequence::open succeeds on openloris office1-1");
    CHECK(seq.has_odom(), "Sequence::has_odom() is true on openloris office1-1");

    InputFrame f;
    size_t n_frames = 0;
    size_t frames_with_odom = 0;
    size_t total_odom = 0;
    bool ordered = true;
    while (seq.next(&f) && n_frames < 50) {
        n_frames++;
        if (!f.odom.empty()) frames_with_odom++;
        total_odom += f.odom.size();
        for (const auto &o : f.odom) {
            if (o.t > f.t || !std::isfinite(o.vx) || !std::isfinite(o.wz)) ordered = false;
        }
    }
    std::printf("openloris office1-1: %zu frames checked, %zu with odom, %zu total odom samples\n",
                n_frames, frames_with_odom, total_odom);
    CHECK(n_frames > 0, "openloris office1-1 delivered frames");
    CHECK(total_odom > 0 && frames_with_odom > 0, "openloris office1-1 delivered f.odom samples");
    CHECK(ordered, "openloris office1-1 f.odom timestamps <= f.t and finite");
}

int main()
{
    test_map_roundtrip_and_mih();
    test_load_errors();
    test_wheel_vel_cost_jacobian();
    test_openloris_odom();
    if (fails == 0) std::printf("test_m5: all checks passed\n");
    return fails ? 1 : 0;
}
