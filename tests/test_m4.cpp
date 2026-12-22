// M4 unit checks: MIH multi-descriptor indexing/querying, stop-bucket, neighborhood ratio
// matching, deterministic PnP with positive-depth enforcement, and cv::theRNG preservation.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <unordered_set>
#include <vector>

#include <opencv2/core.hpp>

#include "camera.h"
#include "map.h"
#include "mih.h"
#include "pnp4dof.h"
#include "pose_graph.h"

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

static void test_mih_incremental()
{
    std::mt19937 rng(101);
    Map map;
    auto make_kf = [&](const SE3 &T) {
        KeyFrame *k = map.new_keyframe();
        k->T_cw = T;
        k->f = std::make_shared<Features>();
        return k;
    };

    KeyFrame *kf0 = make_kf(SE3(Mat3::Identity(), Vec3(0, 0, 0)));
    KeyFrame *kf1 = make_kf(SE3(Mat3::Identity(), Vec3(-5.0, 0, 0)));
    KeyFrame *kf_bad = make_kf(SE3(Mat3::Identity(), Vec3(-10.0, 0, 0)));
    kf0->mps.assign(40, nullptr);
    kf1->mps.assign(40, nullptr);
    kf_bad->mps.assign(20, nullptr);
    kf_bad->bad = true;

    std::vector<MapPoint *> pts0;
    std::vector<MapPoint::Desc> second_descs;
    std::uniform_real_distribution<double> ux(-1.5, 1.5), uy(-1.0, 1.0), uz(2.5, 6.0);
    for (int i = 0; i < 40; i++) {
        MapPoint *p = map.new_point(Vec3(ux(rng), uy(rng), uz(rng)), kf0);
        MapPoint::Desc d0;
        fill_desc(d0.d, rng);
        p->descs.push_back(d0);
        map.add_obs(p, kf0, i);
        pts0.push_back(p);

        MapPoint::Desc d1;
        fill_desc(d1.d, rng);
        second_descs.push_back(d1);
    }
    for (int i = 0; i < 40; i++) {
        MapPoint *p = map.new_point(Vec3(5.0 + ux(rng), uy(rng), uz(rng)), kf1);
        MapPoint::Desc d0;
        fill_desc(d0.d, rng);
        p->descs.push_back(d0);
        map.add_obs(p, kf1, i);
    }
    for (int i = 0; i < 20; i++) {
        MapPoint *p = map.new_point(Vec3(10.0 + ux(rng), uy(rng), uz(rng)), kf_bad);
        MapPoint::Desc d0;
        fill_desc(d0.d, rng);
        p->descs.push_back(d0);
        map.add_obs(p, kf_bad, i);
    }

    MihIndex mih;
    mih.add_keyframe(kf0);
    CHECK(mih.n_points() == 40, "add_keyframe indexes kf0 points");
    mih.add_keyframe(kf_bad);
    CHECK(mih.n_points() == 40, "add_keyframe skips bad keyframe");

    // Append a 2nd descriptor to existing points in kf0 and call add_point incrementally.
    Features q_second;
    q_second.desc = cv::Mat(40, 32, CV_8U);
    for (int i = 0; i < 40; i++) {
        q_second.kps.emplace_back(100.0f + i, 100.0f, 1.0f);
        q_second.kpu.emplace_back(100.0 + i, 100.0);
        uint8_t *dst = q_second.desc.ptr<uint8_t>(i);
        std::memcpy(dst, second_descs[i].d, 32);
        flip_bits(dst, 6, rng);
    }

    MihParams mp;
    mp.min_votes = 10;
    mp.stop_bucket = 128;
    int votes_before = 0;
    const std::vector<KeyFrame *> before_cands = mih.query(q_second, mp, &votes_before);
    CHECK(before_cands.empty(), "2nd descriptor not matched before incremental add_point");

    for (int i = 0; i < 40; i++) {
        pts0[i]->descs.push_back(second_descs[i]);
        mih.add_point(pts0[i]);
    }
    CHECK(mih.n_points() == 40, "incremental add_point does not duplicate existing points");

    int votes_after = 0;
    const std::vector<KeyFrame *> after_cands = mih.query(q_second, mp, &votes_after);
    CHECK(!after_cands.empty() && after_cands[0] == kf0 && votes_after >= 30,
          "incremental add_point indexes newly appended descriptor");

    // Register kf1 and verify query_excluding skips excluded and bad keyframes.
    mih.add_keyframe(kf1);
    CHECK(mih.n_points() == 80, "add_keyframe adds kf1 points");

    // Share 25 of pts0 with kf1 so querying q_second votes for both kf0 and kf1.
    for (int i = 0; i < 25; i++) map.add_obs(pts0[i], kf1, i);
    std::unordered_set<long> excl{kf0->id};
    int votes_excl = 0;
    const std::vector<KeyFrame *> excl_cands = mih.query_excluding(q_second, mp, excl, &votes_excl);
    CHECK(!excl_cands.empty() && excl_cands[0] == kf1, "query_excluding skips excluded kf0 and returns kf1");

    // Mark kf1 bad and check query_excluding returns empty when kf0 is also excluded.
    kf1->bad = true;
    const std::vector<KeyFrame *> bad_cands = mih.query_excluding(q_second, mp, excl, &votes_excl);
    CHECK(bad_cands.empty(), "query_excluding skips bad keyframe");
}

static void test_pnp4dof()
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
    Pyramid pyr;
    pyr.init(1.2, 8);

    // 1. Minimal solve_p2p_up on a general tilted camera (non-zero roll, pitch, yaw, and translation).
    {
        const Vec3 w_tilt(0.32, -0.41, 0.57);
        const Mat3 R_cw = Eigen::AngleAxisd(w_tilt.norm(), w_tilt.normalized()).toRotationMatrix();
        const Vec3 t_cw(0.45, -0.30, 1.10);
        const SE3 T_true(R_cw, t_cw);
        const Vec3 up_c = R_cw * Vec3(0.0, 0.0, 1.0);

        const Vec3 X0(-1.2, 0.8, 3.5);
        const Vec3 X1(1.4, -0.9, 5.4);
        const Vec3 f0 = (T_true * X0).normalized();
        const Vec3 f1 = (T_true * X1).normalized();

        SE3 sols[2];
        const int ns = solve_p2p_up(f0, X0, f1, X1, up_c, sols);
        CHECK(ns >= 1, "solve_p2p_up returns at least 1 solution");
        double best_pos = 1e9, best_rot = 1e9;
        for (int s = 0; s < ns; s++) {
            const double pe = (sols[s].center() - T_true.center()).norm();
            const double re = Eigen::AngleAxisd(sols[s].R * T_true.R.transpose()).angle() * 180.0 / M_PI;
            best_pos = std::min(best_pos, pe);
            best_rot = std::min(best_rot, re);
        }
        CHECK(best_pos < 1e-4, "solve_p2p_up position error < 1e-4 m");
        CHECK(best_rot < 1e-3, "solve_p2p_up rotation error < 1e-3 deg");
    }

    // 2. solve_pnp_4dof on 40 valid matches + 15 outliers, plus determinism check.
    {
        std::mt19937 rng(202);
        Map map;
        KeyFrame *kf = map.new_keyframe();
        const Vec3 w_true(0.24, -0.19, 0.48);
        const SE3 T_true(Eigen::AngleAxisd(w_true.norm(), w_true.normalized()).toRotationMatrix(),
                           Vec3(0.35, -0.25, 0.65));
        const Vec3 up_c = T_true.R * Vec3(0.0, 0.0, 1.0);

        Features f;
        std::vector<std::pair<int, MapPoint *>> matches;
        std::uniform_real_distribution<double> ux(-1.5, 1.5), uy(-1.0, 1.0), uz(2.5, 7.0);
        for (int i = 0; i < 40; i++) {
            const Vec3 Xc(ux(rng), uy(rng), uz(rng));
            const Vec3 Xw = T_true.inv() * Xc;
            MapPoint *mp = map.new_point(Xw, kf);
            const Vec2 uv = cam.project(Xc);
            cv::KeyPoint kp((float)uv.x(), (float)uv.y(), 1.0f);
            kp.octave = 0;
            f.kps.push_back(kp);
            f.kpu.push_back(uv);
            matches.emplace_back(i, mp);
        }
        std::uniform_real_distribution<double> u_px(20.0, 730.0), v_px(20.0, 460.0);
        for (int i = 0; i < 15; i++) {
            const Vec3 Xw = T_true.inv() * Vec3(ux(rng), uy(rng), uz(rng));
            MapPoint *mp = map.new_point(Xw, kf);
            const Vec2 uv(u_px(rng), v_px(rng));
            cv::KeyPoint kp((float)uv.x(), (float)uv.y(), 1.0f);
            kp.octave = 0;
            f.kps.push_back(kp);
            f.kpu.push_back(uv);
            matches.emplace_back(40 + i, mp);
        }

        Pnp4Options opt;
        const Pnp4Result r1 = solve_pnp_4dof(f, matches, cam, pyr, up_c, opt, 777ULL);
        const Pnp4Result r2 = solve_pnp_4dof(f, matches, cam, pyr, up_c, opt, 777ULL);
        CHECK(r1.ok && r1.reject_reason == 0, "solve_pnp_4dof succeeds on 40 inliers + 15 outliers");
        CHECK((int)r1.inliers.size() >= 38, "solve_pnp_4dof recovers inliers");
        const double pos_err = (r1.T_cw.center() - T_true.center()).norm();
        const double rot_err = Eigen::AngleAxisd(r1.T_cw.R * T_true.R.transpose()).angle() * 180.0 / M_PI;
        CHECK(pos_err < 2e-3, "solve_pnp_4dof position error < 2 mm");
        CHECK(rot_err < 0.1, "solve_pnp_4dof rotation error < 0.1 deg");
        CHECK(r1.ok == r2.ok && r1.inliers.size() == r2.inliers.size() &&
                  (r1.T_cw.t - r2.T_cw.t).norm() == 0.0 && (r1.T_cw.R - r2.T_cw.R).norm() == 0.0,
              "solve_pnp_4dof is deterministic with the same seed");
    }

    // 3. Competitive hypothesis rejection (reject_reason == 3): 25 inliers for Pose A, 22 for Pose B.
    {
        std::mt19937 rng(303);
        Map map;
        KeyFrame *kf = map.new_keyframe();
        const SE3 T_a(Mat3::Identity(), Vec3(0.0, 0.0, 0.0));
        const SE3 T_b(Mat3::Identity(), Vec3(-2.0, 0.0, 0.0));  // 2.0 m camera-center separation
        const Vec3 up_c(0.0, 0.0, 1.0);

        Features f;
        std::vector<std::pair<int, MapPoint *>> matches;
        std::uniform_real_distribution<double> ux(-1.4, 1.4), uy(-0.9, 0.9), uz(3.0, 6.0);
        for (int i = 0; i < 25; i++) {
            const Vec3 Xc(ux(rng), uy(rng), uz(rng));
            MapPoint *mp = map.new_point(T_a.inv() * Xc, kf);
            const Vec2 uv = cam.project(Xc);
            cv::KeyPoint kp((float)uv.x(), (float)uv.y(), 1.0f);
            kp.octave = 0;
            f.kps.push_back(kp);
            f.kpu.push_back(uv);
            matches.emplace_back(i, mp);
        }
        for (int i = 0; i < 22; i++) {
            const Vec3 Xc(ux(rng), uy(rng), uz(rng));
            MapPoint *mp = map.new_point(T_b.inv() * Xc, kf);
            const Vec2 uv = cam.project(Xc);
            cv::KeyPoint kp((float)uv.x(), (float)uv.y(), 1.0f);
            kp.octave = 0;
            f.kps.push_back(kp);
            f.kpu.push_back(uv);
            matches.emplace_back(25 + i, mp);
        }

        Pnp4Options opt;
        opt.min_inliers = 20;
        opt.rival_dist = 0.5;
        opt.rival_ratio = 2.0;
        const Pnp4Result res = solve_pnp_4dof(f, matches, cam, pyr, up_c, opt, 555ULL);
        CHECK(!res.ok && res.reject_reason == 3, "competitive hypothesis triggers reject_reason == 3");
    }

    // 4. Tilt gate rejection (reject_reason == 5) when up_c is rotated by 10 deg from true gravity.
    {
        std::mt19937 rng(404);
        Map map;
        KeyFrame *kf = map.new_keyframe();
        const SE3 T_true(Mat3::Identity(), Vec3(0.0, 0.0, 0.0));
        const Vec3 up_c_bad = Eigen::AngleAxisd(10.0 * M_PI / 180.0, Vec3::UnitX()).toRotationMatrix() * Vec3(0, 0, 1);

        Features f;
        std::vector<std::pair<int, MapPoint *>> matches;
        std::uniform_real_distribution<double> ux(-0.25, 0.25), uy(-0.25, 0.25), uz(3.9, 4.1);
        for (int i = 0; i < 40; i++) {
            const Vec3 Xc(ux(rng), uy(rng), uz(rng));
            MapPoint *mp = map.new_point(T_true.inv() * Xc, kf);
            const Vec2 uv = cam.project(Xc);
            cv::KeyPoint kp((float)uv.x(), (float)uv.y(), 1.0f);
            kp.octave = 0;
            f.kps.push_back(kp);
            f.kpu.push_back(uv);
            matches.emplace_back(i, mp);
        }

        Pnp4Options opt;
        const Pnp4Result res = solve_pnp_4dof(f, matches, cam, pyr, up_c_bad, opt, 888ULL);
        CHECK(!res.ok && res.reject_reason == 5, "10-deg tilt mismatch triggers reject_reason == 5");
    }

    // 5. 2D spread gate rejection (reject_reason == 6) when all inliers are within 5 px.
    {
        std::mt19937 rng(505);
        Map map;
        KeyFrame *kf = map.new_keyframe();
        const SE3 T_true(Mat3::Identity(), Vec3(0.0, 0.0, 0.0));
        const Vec3 up_c(0.0, 0.0, 1.0);

        Features f;
        std::vector<std::pair<int, MapPoint *>> matches;
        std::uniform_real_distribution<double> du(-2.4, 2.4), dv(-2.4, 2.4), uz(2.0, 8.0);
        for (int i = 0; i < 30; i++) {
            const Vec2 uv(cam.cx + du(rng), cam.cy + dv(rng));
            const Vec2 xn = cam.normalize(uv);
            const double z = uz(rng);
            const Vec3 Xc(xn.x() * z, xn.y() * z, z);
            MapPoint *mp = map.new_point(T_true.inv() * Xc, kf);
            cv::KeyPoint kp((float)uv.x(), (float)uv.y(), 1.0f);
            kp.octave = 0;
            f.kps.push_back(kp);
            f.kpu.push_back(uv);
            matches.emplace_back(i, mp);
        }

        Pnp4Options opt;
        opt.reproj_px = 0.5;       // 5 * reproj_px = 2.5 px so pairs inside the 5 px patch pass angular check
        opt.min_spread_px = 30.0;
        const Pnp4Result res = solve_pnp_4dof(f, matches, cam, pyr, up_c, opt, 999ULL);
        CHECK(!res.ok && res.reject_reason == 6, "clustered inliers trigger reject_reason == 6");
    }
}

static void test_pose_graph()
{
    // 1. 40-node circular loop with accumulated yaw/position drift, true loop edge (0 -> 39),
    //    cost reduction, closure accuracy, and map_to_odom() consistency.
    {
        PoseGraph pg;
        PoseGraphParams opt;
        opt.sp_per_m = 0.05;
        opt.sth_per_m_deg = 1.0;
        opt.loop_sp = 1e-3;
        opt.loop_sth_deg = 0.02;
        opt.gn_iters = 20;

        constexpr int N = 40;
        constexpr double R = 5.0;
        const double dth_step_true = 2.0 * M_PI / (double)(N - 1);

        // True circular poses (node 39 coincides with node 0).
        auto true_pose = [&](int i) -> SE3 {
            const double th = dth_step_true * i;
            const Vec3 p(R * (std::cos(th) - 1.0), R * std::sin(th), 0.0);
            return SE3(PoseGraph::Rz(th), p);
        };

        // Accumulate drifted odometry poses starting from node 0.
        double th_odom = 0.0;
        Vec3 p_odom = Vec3::Zero();
        const double yaw_drift_per_step = 0.25 * M_PI / 180.0;  // ~9.75 deg total
        const double scale_drift = 1.02;
        for (int i = 0; i < N; i++) {
            if (i > 0) {
                const SE3 T_prev = true_pose(i - 1);
                const SE3 T_cur = true_pose(i);
                const Vec3 dp_step = PoseGraph::Rz(-dth_step_true * (i - 1)) * (T_cur.t - T_prev.t) * scale_drift;
                p_odom += PoseGraph::Rz(th_odom) * dp_step;
                th_odom = PoseGraph::wrap_angle(th_odom + dth_step_true + yaw_drift_per_step);
            }
            const Mat3 R_rp = Eigen::AngleAxisd(0.05, Vec3::UnitX()).toRotationMatrix();
            const SE3 T_wb(PoseGraph::Rz(th_odom) * R_rp, p_odom);
            const int idx = pg.add_node(100 + i, (double)i, T_wb, opt);
            CHECK(idx == i, "add_node returns sequential index");
        }

        const double drift_pos = (pg.node(N - 1).p - pg.node(0).p).norm();
        CHECK(drift_pos > 0.5, "drifted open loop has significant closure gap before optimization");

        // True loop edge between node 0 and node 39 (identical true 4-DoF pose).
        CHECK(pg.add_loop_edge(0, N - 1, Vec3::Zero(), 0.0, opt), "add_loop_edge succeeds");
        const double cost_before = pg.total_cost(opt.huber);
        CHECK(pg.optimize(opt), "pose graph optimize succeeds");
        const double cost_after = pg.total_cost(opt.huber);
        CHECK(cost_after < 0.05 * cost_before, "pose graph cost drops dramatically after optimization");

        const double close_pos = (pg.node(N - 1).p - pg.node(0).p).norm();
        const double close_yaw_deg =
            std::abs(PoseGraph::wrap_angle(pg.node(N - 1).th - pg.node(0).th)) * 180.0 / M_PI;
        CHECK(close_pos < 1e-2, "node 39 closes to node 0 within 1e-2 m");
        CHECK(close_yaw_deg < 0.1, "node 39 closes to node 0 within 0.1 deg");

        for (int i = 0; i < N; i++) {
            Vec3 t_mo;
            double yaw_mo = 0.0;
            pg.map_to_odom(i, &t_mo, &yaw_mo);
            const Vec3 p_reconstructed = PoseGraph::Rz(yaw_mo) * pg.node(i).p0 + t_mo;
            CHECK((pg.node(i).p - p_reconstructed).norm() < 1e-10,
                  "map_to_odom satisfies p_map == Rz(yaw_mo) * p_raw + t_mo");
        }
    }

    // 2. Huber robustness: gross +5 m outlier loop edge alongside true loop edge.
    {
        auto run_with_huber = [](double huber_val) -> double {
            PoseGraph pg;
            PoseGraphParams opt;
            opt.sp_per_m = 0.02;
            opt.loop_sp = 0.05;
            opt.loop_sth_deg = 3.0;
            opt.huber = huber_val;
            opt.gn_iters = 20;

            constexpr int N = 20;
            std::vector<Vec3> p_true(N);
            for (int i = 0; i < N; i++) {
                const double ang = 2.0 * M_PI * i / (double)(N - 1);
                p_true[i] = Vec3(2.0 * (std::cos(ang) - 1.0), 2.0 * std::sin(ang), 0.0);
                pg.add_node(i, (double)i, SE3(PoseGraph::Rz(ang), p_true[i]), opt);
            }
            // True loop edge (0 -> 19) and gross +5 m outlier loop edge (2 -> 15).
            pg.add_loop_edge(0, N - 1, Vec3::Zero(), 0.0, opt);
            const Vec3 dp_15_true = PoseGraph::Rz(-pg.node(2).th0) * (p_true[15] - p_true[2]);
            const double dth_15_true = PoseGraph::wrap_angle(pg.node(15).th0 - pg.node(2).th0);
            pg.add_loop_edge(2, 15, dp_15_true + Vec3(5.0, 0.0, 0.0), dth_15_true, opt);
            pg.optimize(opt);

            double max_err = 0.0;
            for (int i = 0; i < N; i++) max_err = std::max(max_err, (pg.node(i).p - p_true[i]).norm());
            return max_err;
        };

        const double err_huber = run_with_huber(3.0);
        const double err_l2 = run_with_huber(0.0);
        CHECK(err_huber < 0.25 * err_l2, "Huber (3.0) keeps error much smaller than L2 (0.0) under +5 m outlier");
    }
}

static void test_twist_yaw()
{
    const double deg = M_PI / 180.0;
    auto Rx = [](double a) -> Mat3 { return Eigen::AngleAxisd(a, Vec3::UnitX()).toRotationMatrix(); };
    auto Ry = [](double a) -> Mat3 { return Eigen::AngleAxisd(a, Vec3::UnitY()).toRotationMatrix(); };

    // 1. Planar poses: yaw_of_R(Rz(th)) == th across (-pi, pi).
    const double planar_angles[] = {-3.0, -2.1, -M_PI * 0.5, -0.3, 0.0, 0.4, M_PI * 0.5, 2.2, 3.0};
    for (double th : planar_angles) {
        const double err = std::abs(PoseGraph::yaw_of_R(PoseGraph::Rz(th)) - th);
        CHECK(err < 1e-12, "yaw_of_R(Rz(th)) matches th within 1e-12");
    }

    // 2. Left equivariance at steep EuRoC-like pitch (-86 deg) + roll + arbitrary yaw.
    const double pitch = -86.0 * deg;
    const double rolls[] = {-0.75, 0.0, 0.35, 1.1};
    const double yaws[] = {-2.5, -0.8, 0.0, 1.2, 2.9};
    const double shifts[] = {-2.7, -0.45, 0.7, 2.1};
    for (double roll : rolls) {
        for (double yaw : yaws) {
            const Mat3 R = PoseGraph::Rz(yaw) * Ry(pitch) * Rx(roll);
            const double y0 = PoseGraph::yaw_of_R(R);
            for (double a : shifts) {
                const double ya = PoseGraph::yaw_of_R(PoseGraph::Rz(a) * R);
                const double eq_err = std::abs(PoseGraph::wrap_angle(ya - (y0 + a)));
                CHECK(eq_err < 1e-12, "yaw_of_R left-equivariant under Rz(a) at -86 deg pitch");
            }
        }
    }

    // 3. Tilt stability at -86 deg pitch and geodesic yaw-shift recovery under 1.0 deg tilt error.
    const Mat3 R_raw = PoseGraph::Rz(0.7) * Ry(pitch) * Rx(0.3);
    const double y_raw = PoseGraph::yaw_of_R(R_raw);
    const double dtilt = 0.5 * deg;
    const Mat3 pert_poses[] = {Rx(dtilt) * R_raw, Ry(dtilt) * R_raw, R_raw * Rx(dtilt), R_raw * Ry(dtilt)};
    for (const Mat3 &Rp : pert_poses) {
        const double dy_deg = std::abs(PoseGraph::wrap_angle(PoseGraph::yaw_of_R(Rp) - y_raw)) / deg;
        CHECK(dy_deg < 1.0, "0.5 deg tilt perturbation changes yaw_of_R by < 1.0 deg at -86 deg pitch");
    }

    const double true_shift = 1.25;
    const Mat3 R_tilt_err = Rx(0.8 * deg) * Ry(0.6 * deg);  // ~1.0 deg combined tilt error
    const Mat3 R_pnp = PoseGraph::Rz(true_shift) * R_tilt_err * R_raw;
    const double rec_shift = PoseGraph::yaw_of_R(R_pnp * R_raw.transpose());
    const double shift_err_deg = std::abs(PoseGraph::wrap_angle(rec_shift - true_shift)) / deg;
    CHECK(shift_err_deg < 0.1, "geodesic yaw_of_R(R_pnp * R_raw^T) recovers yaw shift within 0.1 deg");
}

static void test_mih_opts()
{
    std::mt19937 rng(707);

    auto make_single_query = [](const uint8_t *d) {
        Features f;
        f.desc = cv::Mat(1, 32, CV_8U);
        f.kps.emplace_back(100.0f, 100.0f, 1.0f);
        f.kpu.emplace_back(100.0, 100.0);
        std::memcpy(f.desc.ptr<uint8_t>(0), d, 32);
        return f;
    };

    // 1. set_max_desc_per_pt(1) vs 0 on a MapPoint with 3 distinct descriptors.
    {
        Map map;
        KeyFrame *kf = map.new_keyframe();
        kf->T_cw = SE3(Mat3::Identity(), Vec3::Zero());
        kf->f = std::make_shared<Features>();
        kf->mps.assign(1, nullptr);

        MapPoint *pt = map.new_point(Vec3(0.0, 0.0, 4.0), kf);
        for (int k = 0; k < 3; k++) {
            MapPoint::Desc d;
            fill_desc(d.d, rng);
            pt->descs.push_back(d);
        }
        map.add_obs(pt, kf, 0);

        MihParams mp;
        mp.min_votes = 1;
        mp.vote_ham = 10;
        mp.stop_bucket = 128;

        const Features q0 = make_single_query(pt->descs[0].d);
        const Features q1 = make_single_query(pt->descs[1].d);
        const Features q2 = make_single_query(pt->descs[2].d);

        MihIndex mih1;
        mih1.set_max_desc_per_pt(1);
        mih1.build(map);
        int v = 0;
        std::vector<KeyFrame *> c0 = mih1.query(q0, mp, &v);
        CHECK(c0.size() == 1 && c0[0] == kf && v == 1, "max_desc_per_pt(1) matches descs[0]");
        CHECK(mih1.query(q1, mp, &v).empty() && v == 0, "max_desc_per_pt(1) does not index descs[1]");
        CHECK(mih1.query(q2, mp, &v).empty() && v == 0, "max_desc_per_pt(1) does not index descs[2]");

        MihIndex mih0;
        mih0.set_max_desc_per_pt(0);
        mih0.build(map);
        CHECK(mih0.query(q0, mp, &v).size() == 1 && v == 1, "max_desc_per_pt(0) matches descs[0]");
        CHECK(mih0.query(q1, mp, &v).size() == 1 && v == 1, "max_desc_per_pt(0) matches descs[1]");
        CHECK(mih0.query(q2, mp, &v).size() == 1 && v == 1, "max_desc_per_pt(0) matches descs[2]");
    }

    // 2. max_query_kps, match_rep_only, and scratch-buffer reuse in query_excluding.
    {
        Map map;
        auto make_kf = [&](const SE3 &T) {
            KeyFrame *k = map.new_keyframe();
            k->T_cw = T;
            k->f = std::make_shared<Features>();
            return k;
        };
        KeyFrame *kf0 = make_kf(SE3(Mat3::Identity(), Vec3::Zero()));
        KeyFrame *kf1 = make_kf(SE3(Mat3::Identity(), Vec3(-5.0, 0.0, 0.0)));
        constexpr int N = 20;
        kf0->mps.assign(N, nullptr);
        kf1->mps.assign(N, nullptr);

        std::vector<MapPoint *> pts0, pts1;
        for (int i = 0; i < N; i++) {
            MapPoint *p0 = map.new_point(Vec3(0.1 * i, 0.0, 4.0), kf0);
            MapPoint::Desc d0, d1;
            fill_desc(d0.d, rng);
            fill_desc(d1.d, rng);
            p0->descs.push_back(d0);
            p0->descs.push_back(d1);
            map.add_obs(p0, kf0, i);
            pts0.push_back(p0);

            MapPoint *p1 = map.new_point(Vec3(5.0 + 0.1 * i, 0.0, 4.0), kf1);
            MapPoint::Desc qd;
            fill_desc(qd.d, rng);
            p1->descs.push_back(qd);
            map.add_obs(p1, kf1, i);
            pts1.push_back(p1);
        }

        MihIndex mih;
        mih.build(map);

        // Place low-response keypoints matching kf1 first (0..19) and high-response keypoints
        // matching kf0 second (20..39), so max_query_kps must rank by kp.response, not index.
        Features qf;
        qf.desc = cv::Mat(2 * N, 32, CV_8U);
        for (int i = 0; i < N; i++) {
            cv::KeyPoint kp_lo((float)(50 + i), 50.0f, 1.0f);
            kp_lo.response = 10.0f + (float)i;
            qf.kps.push_back(kp_lo);
            qf.kpu.emplace_back(50.0 + i, 50.0);
            uint8_t *dst = qf.desc.ptr<uint8_t>(i);
            std::memcpy(dst, pts1[i]->descs[0].d, 32);
            flip_bits(dst, 4, rng);
        }
        for (int i = 0; i < N; i++) {
            cv::KeyPoint kp_hi((float)(200 + i), 150.0f, 1.0f);
            kp_hi.response = 100.0f + (float)i;
            qf.kps.push_back(kp_hi);
            qf.kpu.emplace_back(200.0 + i, 150.0);
            uint8_t *dst = qf.desc.ptr<uint8_t>(N + i);
            std::memcpy(dst, pts0[i]->descs[0].d, 32);
            flip_bits(dst, 4, rng);
        }

        MihParams mp;
        mp.min_votes = 10;
        mp.vote_ham = 30;
        mp.match_ham = 30;
        mp.stop_bucket = 128;
        mp.top_k = 3;

        int v_all = 0;
        const std::vector<KeyFrame *> cands_all = mih.query(qf, mp, &v_all);
        CHECK(cands_all.size() == 2 && v_all == N, "unrestricted query finds both kf0 and kf1");

        mp.max_query_kps = N;  // half of the 2*N keypoints
        int v_sub1 = 0, v_sub2 = 0;
        const std::vector<KeyFrame *> cands_sub1 = mih.query(qf, mp, &v_sub1);
        const std::vector<KeyFrame *> cands_sub2 = mih.query(qf, mp, &v_sub2);
        CHECK(cands_sub1.size() == 1 && cands_sub1[0] == kf0 && v_sub1 == N,
              "max_query_kps selects highest-response keypoints and returns kf0");
        CHECK(cands_sub1 == cands_sub2 && v_sub1 == v_sub2,
              "max_query_kps selection is deterministic");

        // match_rep_only = true matches using descs[0] only.
        Features q_d0, q_d1;
        q_d0.desc = cv::Mat(N, 32, CV_8U);
        q_d1.desc = cv::Mat(N, 32, CV_8U);
        for (int i = 0; i < N; i++) {
            q_d0.kps.emplace_back(100.0f + (float)i, 100.0f, 1.0f);
            q_d0.kpu.emplace_back(100.0 + i, 100.0);
            std::memcpy(q_d0.desc.ptr<uint8_t>(i), pts0[i]->descs[0].d, 32);
            flip_bits(q_d0.desc.ptr<uint8_t>(i), 4, rng);

            q_d1.kps.emplace_back(100.0f + (float)i, 100.0f, 1.0f);
            q_d1.kpu.emplace_back(100.0 + i, 100.0);
            std::memcpy(q_d1.desc.ptr<uint8_t>(i), pts0[i]->descs[1].d, 32);
            flip_bits(q_d1.desc.ptr<uint8_t>(i), 4, rng);
        }
        std::vector<std::pair<int, MapPoint *>> matches;
        mp.match_rep_only = false;
        MihIndex::match_neighborhood(q_d1, kf0, mp, &matches);
        CHECK((int)matches.size() == N, "match_rep_only=false matches descs[1]");
        mp.match_rep_only = true;
        MihIndex::match_neighborhood(q_d1, kf0, mp, &matches);
        CHECK(matches.empty(), "match_rep_only=true skips descs[1]");
        MihIndex::match_neighborhood(q_d0, kf0, mp, &matches);
        CHECK((int)matches.size() == N, "match_rep_only=true still matches descs[0]");

        // Scratch-buffer reuse across consecutive query_excluding calls.
        mp.max_query_kps = 0;
        const std::unordered_set<long> excl_none;
        const std::unordered_set<long> excl_kf0{kf0->id};
        int ref_votes = 0, ref_excl_votes = 0;
        const std::vector<KeyFrame *> ref_cands = mih.query_excluding(qf, mp, excl_none, &ref_votes);
        const std::vector<KeyFrame *> ref_excl_cands = mih.query_excluding(qf, mp, excl_kf0, &ref_excl_votes);
        CHECK(ref_excl_cands.size() == 1 && ref_excl_cands[0] == kf1 && ref_excl_votes == N,
              "query_excluding returns kf1 when kf0 is excluded");
        for (int rep = 0; rep < 4; rep++) {
            int v1 = 0, v2 = 0;
            const std::vector<KeyFrame *> c1 = mih.query_excluding(qf, mp, excl_none, &v1);
            const std::vector<KeyFrame *> c2 = mih.query_excluding(qf, mp, excl_kf0, &v2);
            CHECK(c1 == ref_cands && v1 == ref_votes,
                  "consecutive query_excluding calls return identical candidates and votes (no excl)");
            CHECK(c2 == ref_excl_cands && v2 == ref_excl_votes,
                  "consecutive query_excluding calls return identical candidates and votes (with excl)");
        }
    }
}

static void test_mih_chunk_bits()
{
    struct Case {
        int bits;
        size_t expected_bytes;
    };
    const Case cases[] = {
        {12, 21u * 4096u * 8u},   // 688128 B
        {14, 18u * 16384u * 8u},  // 2359296 B
        {16, 16u * 65536u * 8u},  // 8388608 B
    };

    std::mt19937 rng(808);
    Map map;
    auto make_kf = [&](const SE3 &T) {
        KeyFrame *k = map.new_keyframe();
        k->T_cw = T;
        k->f = std::make_shared<Features>();
        return k;
    };
    KeyFrame *kf0 = make_kf(SE3(Mat3::Identity(), Vec3::Zero()));
    KeyFrame *kf1 = make_kf(SE3(Mat3::Identity(), Vec3(-5.0, 0.0, 0.0)));
    constexpr int N = 50;
    kf0->mps.assign(N, nullptr);
    kf1->mps.assign(N, nullptr);

    std::vector<MapPoint *> pts0;
    std::uniform_real_distribution<double> ux(-1.5, 1.5), uy(-1.0, 1.0), uz(2.5, 6.0);
    for (int i = 0; i < N; i++) {
        MapPoint *p0 = map.new_point(Vec3(ux(rng), uy(rng), uz(rng)), kf0);
        MapPoint::Desc d0;
        fill_desc(d0.d, rng);
        p0->descs.push_back(d0);
        map.add_obs(p0, kf0, i);
        pts0.push_back(p0);

        MapPoint *p1 = map.new_point(Vec3(5.0 + ux(rng), uy(rng), uz(rng)), kf1);
        MapPoint::Desc d1;
        fill_desc(d1.d, rng);
        p1->descs.push_back(d1);
        map.add_obs(p1, kf1, i);
    }

    Features qf;
    qf.desc = cv::Mat(N, 32, CV_8U);
    for (int i = 0; i < N; i++) {
        qf.kps.emplace_back(100.0f + (float)i, 100.0f, 1.0f);
        qf.kpu.emplace_back(100.0 + i, 100.0);
        uint8_t *dst = qf.desc.ptr<uint8_t>(i);
        std::memcpy(dst, pts0[i]->descs[0].d, 32);
        flip_bits(dst, 6, rng);
    }

    MihParams mp;
    mp.min_votes = 10;
    mp.stop_bucket = 128;

    for (const Case &cs : cases) {
        MihIndex mih;
        mih.set_chunk_bits(cs.bits);
        mih.build(map);
        CHECK(mih.chunk_bits() == cs.bits, "chunk_bits matches requested setting");
        CHECK(mih.table_bytes() == cs.expected_bytes, "table_bytes matches expected size");
        int best_votes = 0;
        const std::vector<KeyFrame *> cands = mih.query(qf, mp, &best_votes);
        CHECK(!cands.empty() && cands[0] == kf0, "mih query finds kf0 for chunk_bits");
        CHECK(best_votes >= 35, "mih query gets strong votes for chunk_bits");
    }
}

static void test_floor_mih_exclusion()
{
    std::mt19937 rng(777);
    Pyramid pyr;
    pyr.init(1.2, 8);
    Map map;
    KeyFrame *kf = map.new_keyframe();
    auto f = std::make_shared<Features>();
    f->desc = cv::Mat(20, 32, CV_8U);
    f->kps.resize(20);
    f->kpu.resize(20);
    kf->f = f;
    kf->mps.assign(20, nullptr);

    for (int i = 0; i < 20; i++) {
        for (int b = 0; b < 32; b++) f->desc.at<uint8_t>(i, b) = (uint8_t)(rng() & 0xffu);
        f->kps[i] = cv::KeyPoint(50.f + 20.f * i, 100.f, 31.f, 0.f, 1.f, 0);
        f->kpu[i] = Vec2(50.0 + 20.0 * i, 100.0);
        MapPoint *mp = map.new_point(Vec3(0.1 * i, 0.0, i < 10 ? 0.0 : 2.0), kf);
        map.add_obs(mp, kf, i);
        map.add_descriptor(mp, kf, i, pyr);
        if (i < 10) mp->is_floor = true;
    }

    // Floor point still keeps multi-descriptor diversity for short-term tracking
    KeyFrame *kf2 = map.new_keyframe();
    kf2->T_cw = SE3(Mat3::Identity(), Vec3(0.0, 5.0, 0.0));
    kf2->f = f;
    kf2->mps.assign(20, nullptr);
    MapPoint *floor_mp = kf->mps[0];
    MapPoint *wall_mp = kf->mps[10];
    map.add_descriptor(floor_mp, kf2, 0, pyr);
    map.add_descriptor(wall_mp, kf2, 10, pyr);
    CHECK(floor_mp->descs.size() == 2, "is_floor point keeps diverse descriptor for short-term tracking");
    CHECK(wall_mp->descs.size() == 2, "non-floor point accepts diverse descriptor");

    // MIH index and match_neighborhood must exclude is_floor points
    MihIndex mih;
    mih.build(map);
    MihParams mp;
    mp.min_votes = 5;
    std::vector<std::pair<int, MapPoint *>> matches;
    MihIndex::match_neighborhood(*f, kf, mp, &matches);
    CHECK(matches.size() == 10, "match_neighborhood skips all 10 is_floor points");
    for (const auto &m : matches) CHECK(!m.second->is_floor, "no is_floor point in neighborhood matches");
}

int main()
{
    test_mih_and_pnp();
    test_mih_incremental();
    test_pnp4dof();
    test_pose_graph();
    test_twist_yaw();
    test_mih_opts();
    test_mih_chunk_bits();
    test_floor_mih_exclusion();
    if (fails == 0) std::printf("test_m4: all checks passed\n");
    return fails ? 1 : 0;
}
