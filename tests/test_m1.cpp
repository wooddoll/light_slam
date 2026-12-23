// M1 unit checks: analytic BA Jacobians vs central differences through the pose manifold,
// triangulation, and the map's descriptor rule.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

#include "ba_costs.h"
#include "map.h"
#include "matcher.h"
#include "optimizer.h"

using namespace ls;
static int fails = 0;
#define EXPECT(c)                                                                              \
    do {                                                                                      \
        if (!(c)) std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c), fails++; \
    } while (0)

// numeric Jacobian of cost w.r.t. block b (tangent for poses via manifold Plus)
static Eigen::MatrixXd numeric(const ceres::CostFunction &cf, std::vector<double *> blocks, int b, bool pose)
{
    const ba::PoseManifold man;
    const int n = pose ? 6 : cf.parameter_block_sizes()[b];
    const int sz = cf.parameter_block_sizes()[b];
    Eigen::MatrixXd J(2, n);
    std::vector<double> orig(blocks[b], blocks[b] + sz), xp(sz), xm(sz);
    for (int k = 0; k < n; k++) {
        const double h = 1e-6;
        std::vector<double> d(n, 0.0);
        d[k] = h;
        if (pose) man.Plus(orig.data(), d.data(), xp.data());
        else xp = orig, xp[k] += h;
        d[k] = -h;
        if (pose) man.Plus(orig.data(), d.data(), xm.data());
        else xm = orig, xm[k] -= h;
        double rp[2] = {0, 0}, rm[2] = {0, 0};
        std::copy(xp.begin(), xp.end(), blocks[b]);
        cf.Evaluate(blocks.data(), rp, nullptr);
        std::copy(xm.begin(), xm.end(), blocks[b]);
        cf.Evaluate(blocks.data(), rm, nullptr);
        J(0, k) = (rp[0] - rm[0]) / (2 * h), J(1, k) = (rp[1] - rm[1]) / (2 * h);
    }
    std::copy(orig.begin(), orig.end(), blocks[b]);
    return J;
}

static Eigen::MatrixXd analytic(const ceres::CostFunction &cf, std::vector<double *> blocks, int b, bool pose)
{
    std::vector<std::vector<double>> store;
    std::vector<double *> J;
    for (int sz : cf.parameter_block_sizes()) store.emplace_back(2 * sz), J.push_back(store.back().data());
    double r[2];
    cf.Evaluate(blocks.data(), r, J.data());
    const int sz = cf.parameter_block_sizes()[b], n = pose ? 6 : sz;
    Eigen::MatrixXd out(2, n);
    for (int i = 0; i < 2; i++)
        for (int k = 0; k < n; k++) out(i, k) = J[b][i * sz + k];
    return out;
}

static void set_pose(double *x, const Eigen::Quaterniond &q, const Vec3 &t)
{
    x[0] = t.x(), x[1] = t.y(), x[2] = t.z(), x[3] = q.x(), x[4] = q.y(), x[5] = q.z(), x[6] = q.w();
}

static void test_jacobians()
{
    Camera c;
    c.width = 752, c.height = 480, c.fx = 458, c.fy = 457, c.cx = 367, c.cy = 248;
    c.T_bc[0] = c.T_bc[5] = c.T_bc[10] = c.T_bc[15] = 1;
    PinholeCamera cam;
    cam.init(c);
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> U(-1, 1);
    for (int trial = 0; trial < 20; trial++) {
        const Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(0.3 * U(rng), Vec3(U(rng), U(rng), U(rng)).normalized()));
        const Eigen::Quaterniond qh = Eigen::Quaterniond(Eigen::AngleAxisd(0.3 * U(rng), Vec3(U(rng), U(rng), U(rng)).normalized()));
        const Vec3 t(0.2 * U(rng), 0.2 * U(rng), 0.2 * U(rng)), th(0.2 * U(rng), 0.2 * U(rng), 0.2 * U(rng));
        double P[7], Ph[7];
        set_pose(P, q, t), set_pose(Ph, qh, th);
        double X[3] = {0.5 * U(rng), 0.5 * U(rng), 3.0 + U(rng)};
        const ba::Proj pr(Vec2(300 + 50 * U(rng), 200 + 50 * U(rng)), 1.0 / 1.2, cam);
        ba::ReprojXYZ c1(pr);
        std::vector<double *> b1 = {P, X};
        EXPECT((analytic(c1, b1, 0, true) - numeric(c1, b1, 0, true)).norm() < 1e-4 * (1 + analytic(c1, b1, 0, true).norm()));
        EXPECT((analytic(c1, b1, 1, false) - numeric(c1, b1, 1, false)).norm() < 1e-4 * (1 + analytic(c1, b1, 1, false).norm()));
        ba::ReprojFixedPoint c2(pr, Vec3(X[0], X[1], X[2]));
        std::vector<double *> b2 = {P};
        EXPECT((analytic(c2, b2, 0, true) - numeric(c2, b2, 0, true)).norm() < 1e-4 * (1 + analytic(c2, b2, 0, true).norm()));
        double rho[1] = {1.0 / (2.5 + U(rng))};
        ba::ReprojInvDepth c3(pr, Vec3(0.1 * U(rng), 0.1 * U(rng), 1.0));
        std::vector<double *> b3 = {Ph, P, rho};
        for (int b = 0; b < 3; b++) {
            const bool pose = b < 2;
            const auto A = analytic(c3, b3, b, pose), N = numeric(c3, b3, b, pose);
            EXPECT((A - N).norm() < 1e-4 * (1 + A.norm()));
        }
    }

    Camera kb = c;
    kb.model = CamModel::KB4;
    kb.d[0] = -0.007, kb.d[1] = 0.043, kb.d[2] = -0.041, kb.d[3] = 0.008;
    PinholeCamera spherical_cam;
    spherical_cam.init(kb, "own", false, 0.0, 0.0, true);
    for (int trial = 0; trial < 20; trial++) {
        const Eigen::Quaterniond q = Eigen::Quaterniond(Eigen::AngleAxisd(0.2 * U(rng), Vec3(U(rng), U(rng), U(rng)).normalized()));
        double P[7];
        set_pose(P, q, Vec3(0.1 * U(rng), 0.1 * U(rng), 0.1 * U(rng)));
        double X[3] = {2.0 * U(rng), 2.0 * U(rng), 3.0 + U(rng)};
        const Vec2 u = spherical_cam.project(Vec3(U(rng), U(rng), 3.0));
        const ba::Proj pr(u, 1.0, spherical_cam);
        ba::ReprojXYZ cost(pr);
        std::vector<double *> blocks = {P, X};
        EXPECT((analytic(cost, blocks, 0, true) - numeric(cost, blocks, 0, true)).norm() < 2e-3);
        EXPECT((analytic(cost, blocks, 1, false) - numeric(cost, blocks, 1, false)).norm() < 2e-3);
    }
}

static void test_triangulate()
{
    const SE3 T1, T2(Eigen::AngleAxisd(0.1, Vec3::UnitY()).toRotationMatrix(), Vec3(-0.3, 0.02, 0.01));
    const Vec3 X(0.4, -0.2, 3.0);
    const Vec3 a = T1 * X, b = T2 * X;
    Vec3 Y;
    EXPECT(triangulate(Vec2(a.x() / a.z(), a.y() / a.z()), T1, Vec2(b.x() / b.z(), b.y() / b.z()), T2, &Y));
    EXPECT((Y - X).norm() < 1e-9);
}


// principle 1 regression: a point behind its would-be host keyframe must neither poison the map
// with a non-finite position nor make later BAs fail (M1: 1/d BA rejected ~1000 times)
static void test_ba_bad_point()
{
    for (const char *param : {"invdepth", "xyz"}) {
        PinholeCamera cam;
        cam.fx = cam.fy = 450, cam.cx = 376, cam.cy = 240;
        cam.min_x = cam.min_y = 0, cam.max_x = 752, cam.max_y = 480, cam.width = 752, cam.height = 480;
        Pyramid pyr;
        pyr.init(1.2, 8);
        Map map;
        std::mt19937 rng(3);
        std::uniform_real_distribution<double> ux(-2, 2), uz(3, 6);
        std::vector<Vec3> X;
        for (int i = 0; i < 150; i++) X.push_back(Vec3(ux(rng), ux(rng), uz(rng)));
        X.push_back(Vec3(0.3, 0.1, -2.0));  // behind every camera
        std::vector<KeyFrame *> kfs;
        for (int k = 0; k < 4; k++) {
            KeyFrame *kf = map.new_keyframe();
            kf->T_cw = SE3(Mat3::Identity(), Vec3(-0.2 * k, 0, 0));
            auto f = std::make_shared<Features>();
            for (const Vec3 &x : X) {
                const Vec3 Xc = kf->T_cw * x;
                const Vec2 u = Xc.z() > 0 ? cam.project(Xc) : Vec2(300, 200);
                cv::KeyPoint kp((float)u.x(), (float)u.y(), 31.f);
                kp.octave = 0;
                f->kps.push_back(kp);
                f->kpu.push_back(u);
            }
            kf->f = f;
            kf->mps.assign(X.size(), nullptr);
            kfs.push_back(kf);
        }
        for (size_t i = 0; i < X.size(); i++) {
            MapPoint *mp = map.new_point(X[i], kfs[0]);
            for (int k = 0; k < 4; k++) map.add_obs(mp, kfs[k], (int)i);
            map.update_normal_depth(mp, pyr);
        }
        for (auto *k : kfs) map.update_covis(k);
        BaParams bp;
        bp.point = param;
        for (int rep = 0; rep < 2; rep++) {
            const BaStats st = local_ba(map, kfs.back(), cam, pyr, bp);
            EXPECT(!st.rejected);
        }
        for (auto *mp : map.points()) EXPECT(mp->X.allFinite());
        for (auto *k : kfs) EXPECT(k->T_cw.t.allFinite());
    }
}

static void test_replace_clean()
{
    Pyramid pyr;
    pyr.init(1.2, 8);
    Map map;
    map.params.replace_clean = true;

    auto make_kf = [&](const Vec3 &center) {
        KeyFrame *k = map.new_keyframe();
        k->T_cw = SE3(Mat3::Identity(), -center);
        auto f = std::make_shared<Features>();
        cv::KeyPoint kp(100.f, 100.f, 31.f);
        kp.octave = 0;
        f->kps.push_back(kp);
        f->kpu.emplace_back(100.0, 100.0);
        k->f = f;
        k->mps.assign(1, nullptr);
        return k;
    };

    KeyFrame *kf0 = make_kf(Vec3(0.0, 0.0, 0.0));
    KeyFrame *kf1 = make_kf(Vec3(0.0, 0.0, 0.0));
    KeyFrame *kf2 = make_kf(Vec3(4.0, 0.0, 0.0));

    std::mt19937 rng(123);
    auto rand_desc = [&]() {
        MapPoint::Desc d;
        for (int i = 0; i < 32; i++) d.d[i] = (uint8_t)(rng() & 0xffu);
        return d;
    };

    const Vec3 X(0.0, 0.0, 4.0);
    MapPoint *by = map.new_point(X, kf0);
    map.add_obs(by, kf0, 0);
    MapPoint::Desc d_by = rand_desc();
    d_by.n = Vec3(0.0, 0.0, 1.0);
    d_by.dist = 4.0;
    by->descs.push_back(d_by);
    by->normal = Vec3(0.0, 1.0, 0.0);  // stale values to verify recomputation
    by->max_dist = 1.0;

    // 1. Duplicate/near-identical descriptor (same view direction & 2-bit Hamming diff) must not be appended.
    MapPoint *p_dup = map.new_point(X, kf1);
    map.add_obs(p_dup, kf1, 0);
    MapPoint::Desc d_dup = d_by;
    d_dup.d[0] ^= 0x03;  // Hamming distance = 2 <= desc_hamming (35)
    p_dup->descs.push_back(d_dup);

    map.replace(p_dup, by, &pyr);
    EXPECT(p_dup->bad && p_dup->replaced == by);
    EXPECT(by->descs.size() == 1);
    EXPECT((by->normal - Vec3(0.0, 0.0, 1.0)).norm() < 1e-9);
    EXPECT(std::abs(by->max_dist - 4.0) < 1e-9);

    // 2. Diverse descriptor (> 30 deg view diff & > 35 Hamming diff) must be added, updating normal/max_dist.
    MapPoint *p_div = map.new_point(X, kf2);
    map.add_obs(p_div, kf2, 0);
    MapPoint::Desc d_div = d_by;
    for (int i = 0; i < 10; i++) d_div.d[i] ^= 0xff;  // Hamming distance = 80 > 35
    d_div.n = (X - kf2->T_cw.center()).normalized();   // 45 deg from (0, 0, 1)
    d_div.dist = (X - kf2->T_cw.center()).norm();
    p_div->descs.push_back(d_div);

    map.replace(p_div, by, &pyr);
    EXPECT(p_div->bad && p_div->replaced == by);
    EXPECT(by->descs.size() == 2);
    const Vec3 expected_n = (2.0 * Vec3(0.0, 0.0, 1.0) + d_div.n).normalized();
    EXPECT((by->normal - expected_n).norm() < 1e-9);
    EXPECT(std::abs(by->max_dist - 4.0) < 1e-9);
}

static void test_search_by_projection_angles()
{
    PinholeCamera cam;
    cam.fx = cam.fy = 450.0, cam.cx = 376.0, cam.cy = 240.0;
    cam.min_x = cam.min_y = 0.0, cam.max_x = 752.0, cam.max_y = 480.0;
    cam.width = 752, cam.height = 480;
    Pyramid pyr;
    pyr.init(1.2, 8);

    Map map;
    KeyFrame *kf = map.new_keyframe();
    std::mt19937 rng(456);

    const float last_angles[6] = {-1.f, -1.f, 400.f, 400.f, 40.f, 400.f};
    const float cur_angles[6] = {-1.f, 10.f, 400.f, 40.5f, 400.f, 41.f};

    auto f_last = std::make_shared<Features>();
    auto f_cur = std::make_shared<Features>();
    f_last->desc = cv::Mat(6, 32, CV_8U);
    f_cur->desc = cv::Mat(6, 32, CV_8U);

    Frame last, cur;
    last.id = 1;
    cur.id = 2;
    last.f = f_last;
    cur.f = f_cur;
    last.mps.assign(6, nullptr);
    last.outlier.assign(6, false);

    for (int i = 0; i < 6; i++) {
        const Vec2 uv(150.0 + 80.0 * i, 240.0);
        const Vec3 X((uv.x() - cam.cx) * 4.0 / cam.fx, (uv.y() - cam.cy) * 4.0 / cam.fy, 4.0);
        MapPoint *mp = map.new_point(X, kf);
        MapPoint::Desc d;
        for (int b = 0; b < 32; b++) d.d[b] = (uint8_t)(rng() & 0xffu);
        d.n = X.normalized();
        d.dist = X.norm();
        mp->descs.push_back(d);
        last.mps[i] = mp;

        cv::KeyPoint kp_l((float)uv.x(), (float)uv.y(), 31.f, last_angles[i]);
        kp_l.octave = 0;
        f_last->kps.push_back(kp_l);
        f_last->kpu.push_back(uv);
        std::memcpy(f_last->desc.ptr<uint8_t>(i), d.d, 32);

        cv::KeyPoint kp_c((float)uv.x(), (float)uv.y(), 31.f, cur_angles[i]);
        kp_c.octave = 0;
        f_cur->kps.push_back(kp_c);
        f_cur->kpu.push_back(uv);
        std::memcpy(f_cur->desc.ptr<uint8_t>(i), d.d, 32);
    }
    build_features_grid(f_cur.get(), cam);
    cur.reset_matches();

    MatchParams mp;
    mp.check_orientation = true;
    Matcher matcher(cam, pyr, mp);
    const int n = matcher.search_by_projection(cur, last, 7.0);
    EXPECT(n == 6 && cur.n_matches() == 6);
}

static void test_desc_dist_diversity()
{
    Pyramid pyr;
    pyr.init(1.2, 8);
    Map map;
    map.params.max_desc = 4;
    map.params.desc_angle_deg = 30.0;
    map.params.desc_hamming = 100;  // isolate geometric diversity from Hamming trigger
    map.params.desc_dist_ratio = 1.5;

    auto make_kf = [&](const Vec3 &cam_pos, uint8_t fill_byte) {
        KeyFrame *kf = map.new_keyframe();
        kf->T_cw = SE3(Mat3::Identity(), -cam_pos);  // camera center at cam_pos
        auto f = std::make_shared<Features>();
        f->kps.emplace_back(100.f, 100.f, 31.f, 0.f, 1.f, 0);
        f->desc = cv::Mat(1, 32, CV_8U, cv::Scalar(fill_byte));
        kf->f = f;
        kf->mps.assign(1, nullptr);
        return kf;
    };

    // Point at (0, 0, 10), observed along the SAME viewing direction (+z) from distances 1, 2, 4, 8 m.
    // With desc_dist_ratio = 0 (angle-only), only 1 descriptor would be kept; with 1.5, all 4 are kept.
    KeyFrame *k0 = make_kf(Vec3(0, 0, 9.0), 0x00);   // dist = 1.0
    KeyFrame *k1 = make_kf(Vec3(0, 0, 8.0), 0x01);   // dist = 2.0 (2x > 1.5x)
    KeyFrame *k2 = make_kf(Vec3(0, 0, 6.0), 0x03);   // dist = 4.0 (2x)
    KeyFrame *k3 = make_kf(Vec3(0, 0, 2.0), 0x07);   // dist = 8.0 (2x)
    KeyFrame *k_dup = make_kf(Vec3(0, 0, 8.9), 0x0F);  // dist = 1.1 (1.1x < 1.5x -> rejected)

    MapPoint *mp = map.new_point(Vec3(0, 0, 10.0), k0);
    map.add_descriptor(mp, k0, 0, pyr);
    map.add_descriptor(mp, k1, 0, pyr);
    map.add_descriptor(mp, k2, 0, pyr);
    map.add_descriptor(mp, k3, 0, pyr);
    EXPECT(mp->descs.size() == 4);

    // Near-duplicate distance should not displace any of the 4 well-spaced distances
    map.add_descriptor(mp, k_dup, 0, pyr);
    EXPECT(mp->descs.size() == 4);
    for (const auto &d : mp->descs) EXPECT(d.d[0] != 0x0F);

    // MapPoint::distance with dist_weight > 0 should pick the descriptor at matching distance (8.0 m -> 0x07)
    // even though all 4 have identical viewing direction +z.
    uint8_t q[32];
    std::memset(q, 0x07, 32);
    const double w = (30.0 * M_PI / 180.0) / std::log(1.5);
    EXPECT(mp->distance(q, Vec3::UnitZ(), 8.0, w) == 0);
    // Without distance weight, angle-only picks indices 0 and 1 (0x00 and 0x01), which differ from 0x07
    EXPECT(mp->distance(q, Vec3::UnitZ(), 8.0, 0.0) > 0);
}

static void test_wide_reloc_pyramid()
{
    Camera c;
    c.width = 640, c.height = 480;
    c.fx = c.fy = 300.0, c.cx = 320.0, c.cy = 240.0;
    PinholeCamera cam;
    cam.init(c, "own", false);

    cv::Mat img(480, 640, CV_8U, cv::Scalar(128));
    for (int y = 20; y < 460; y += 32)
        for (int x = 20; x < 620; x += 32)
            img(cv::Rect(x, y, 16, 16)).setTo(cv::Scalar(((x + y) / 32) % 2 ? 230 : 25));

    GfttParams gp;
    gp.n = 400;
    gp.min_dist = 8.0;
    gp.quality = 0.005;
    gp.levels = 8;
    gp.level_step = 1;
    gp.scale = 1.2;
    gp.kernel = "own";
    std::vector<int> ti;
    auto f = extract_gftt(img, cam, gp, {}, &ti);
    EXPECT(f && f->size() > 50);
    int max_oct = -1;
    for (const auto &kp : f->kps) {
        EXPECT(kp.octave >= 0 && kp.octave < 8);
        max_oct = std::max(max_oct, kp.octave);
    }
    EXPECT(max_oct >= 5);  // wide pyramid reaches coarser octaves safely within Pyramid(1.2, 8)
}

int main()
{
    test_jacobians();
    test_triangulate();
    test_ba_bad_point();
    test_replace_clean();
    test_search_by_projection_angles();
    test_desc_dist_diversity();
    test_wide_reloc_pyramid();
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
