// M0 unit checks: configuration parsing and the sequence loader (loader part runs only when
// LS_DATA points at the datasets).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include "camera.h"
#include "config.h"
#include "dataset.h"

static int fails = 0;
#define CHECK(c)                                                          \
    do {                                                                  \
        if (!(c)) std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c), fails++; \
    } while (0)

static void test_config()
{
    ls::Config c;
    c.declare("a.x", "1", "");
    c.declare("a.flag", "0", "");
    std::string err;
    const std::string path = "/tmp/ls_test_m0.cfg";
    {
        std::ofstream f(path);
        f << "# comment\n a.x = 2.5  # trailing\n\na.flag=on\n";
    }
    CHECK(c.load_file(path, &err));
    CHECK(std::fabs(c.num("a.x") - 2.5) < 1e-12);
    CHECK(c.flag("a.flag"));
    CHECK(c.set("a.x=3", &err) && c.integer("a.x") == 3);
    CHECK(c.check_unknown(&err));
    CHECK(c.set("b.unknown=1", &err));
    CHECK(!c.check_unknown(&err));
    CHECK(!c.set("novalue", &err));
    // include: relative to the including file, later lines override
    {
        std::ofstream f("/tmp/ls_test_m0_top.cfg");
        f << "include ls_test_m0.cfg\na.x = 7\n";
    }
    ls::Config c2;
    c2.declare("a.x", "1", "");
    c2.declare("a.flag", "0", "");
    CHECK(c2.load_file("/tmp/ls_test_m0_top.cfg", &err));
    CHECK(c2.integer("a.x") == 7 && c2.flag("a.flag"));
    std::remove("/tmp/ls_test_m0_top.cfg");
    std::remove(path.c_str());
}

static void test_dataset(const std::string &data)
{
    ls::Sequence s;
    std::string err;
    const std::string dir = data + "/euroc/V1_01_easy";
    if (!s.open(dir, ls::Perturb{}, &err)) {
        std::fprintf(stderr, "skip dataset test: %s\n", err.c_str());
        return;
    }
    CHECK(s.kind() == "euroc");
    CHECK(s.cam0().width == 752 && s.cam0().height == 480);
    CHECK(std::fabs(s.cam0().fx - 458.654) < 1e-3);
    CHECK(s.has_cam1());
    CHECK(std::fabs(s.imu_rate() - 200.0) < 1.0);
    CHECK(s.gt().size() > 1000);
    const size_t n_all = s.n_frames();
    ls::InputFrame f;
    size_t n = 0, n1 = 0, imu = 0;
    double tp = -1;
    bool ordered = true;
    while (s.next(&f)) {
        ordered = ordered && f.t > tp;
        for (auto &x : f.imu) ordered = ordered && x.t <= f.t;
        tp = f.t, n++, n1 += !f.path1.empty(), imu += f.imu.size();
    }
    CHECK(ordered);
    CHECK(n == n_all && n1 == n);
    CHECK(imu >= 9 * n && imu <= 11 * n + 200);  // 200 Hz IMU, 20 Hz camera

    // perturbation: 5 % drop, 10 s offset, deterministic
    ls::Perturb pt;
    pt.start_offset = 10.0, pt.drop_seed = 1, pt.drop_prob = 0.05;
    ls::Sequence a, b;
    CHECK(a.open(dir, pt, &err) && b.open(dir, pt, &err));
    CHECK(a.n_frames() == b.n_frames());
    const double kept = (double)a.n_frames() / (n_all - 200);  // 10 s at 20 Hz
    CHECK(kept > 0.93 && kept < 0.97);

    ls::GtPose g;
    ls::Sequence c;
    CHECK(c.open(dir, ls::Perturb{}, &err));
    CHECK(c.gt_at(c.gt()[100].t + 0.01, &g));
    CHECK(!c.gt_at(c.gt().front().t - 1.0, &g));

    // OpenLORIS (converted by vio_test scripts/convert_openloris.sh), optional
    ls::Sequence o;
    if (o.open(data + "/openloris/t265/office1-1", ls::Perturb{}, &err)) {
        CHECK(o.kind() == "openloris");
        CHECK(o.cam0().model == ls::CamModel::KB4 && o.cam0().width == 848);
        CHECK(std::fabs(o.cam0().T_bc[0] + 0.999926331) < 1e-6);
        CHECK(o.gt().size() > 100);
        // camera-IMU offset: auto = +7.1 ms, IMU stamps move by -td; an explicit value overrides
        CHECK(std::fabs(o.imu_td() - 0.0071) < 1e-12);
        ls::Perturb p0;
        p0.imu_td = 0.0;
        ls::Sequence o0;
        CHECK(o0.open(data + "/openloris/t265/office1-1", p0, &err));
        ls::InputFrame fa, fb;
        CHECK(o.next(&fa) && o0.next(&fb) && !fa.imu.empty() && !fb.imu.empty());
        // the same raw sample (equal readings) is 7.1 ms earlier with the offset applied
        const ls::ImuSample &x = fb.imu.back();
        bool found = false;
        for (const auto &y : fa.imu)
            if (y.gyr[0] == x.gyr[0] && y.gyr[1] == x.gyr[1] && y.gyr[2] == x.gyr[2] && y.acc[0] == x.acc[0] && y.acc[1] == x.acc[1] && y.acc[2] == x.acc[2])
                found = found || std::fabs((x.t - y.t) - 0.0071) < 1e-6;  // stamps ~1.6e9 s: double resolution ~2e-7 s
        CHECK(found);
    }
    // CID-SIMS (tools/cidsims_to_asl.py), optional: radtan cam0, imu_td from calib.yaml
    ls::Sequence cs;
    if (cs.open(data + "/cid_sims/cid_office_3", ls::Perturb{}, &err)) {
        CHECK(cs.kind() == "cidsims");
        CHECK(cs.cam0().model == ls::CamModel::Radtan && cs.cam0().width == 640 && !cs.has_cam1());
        CHECK(std::fabs(cs.cam0().T_bc[3] - 0.027093993) < 1e-6);  // inv(T_ItoC)
        CHECK(std::fabs(cs.imu_td() + 0.009764878) < 1e-9);
        CHECK(cs.gt().size() > 100);
    }
    CHECK(c.imu_td() == 0.0);  // EuRoC auto
}

static void test_camera_distort()
{
    auto check_model = [](const ls::Camera &c, double max_x, double max_y, double tol) {
        ls::PinholeCamera cam;
        cam.init(c);
        const double fracs[] = {-1.0, -0.5, 0.0, 0.5, 1.0};
        std::vector<ls::Vec3> pts;
        std::vector<cv::KeyPoint> kps;
        for (double fx : fracs)
            for (double fy : fracs) {
                const ls::Vec3 X(fx * max_x, fy * max_y, 1.0);
                const ls::Vec2 ud = cam.project_distorted(X);
                pts.push_back(X);
                kps.emplace_back((float)ud.x(), (float)ud.y(), 1.f);
            }
        const auto und = cam.undistort(kps);
        for (size_t i = 0; i < pts.size(); i++) {
            const ls::Vec2 up = cam.project(pts[i]);
            const double err = (und[i] - up).norm();
            if (err >= tol) std::fprintf(stderr, "distort err=%.6f at (%.2f,%.2f)\n", err, pts[i].x(), pts[i].y());
            CHECK(err < tol);
        }
    };
    ls::Camera rt;
    rt.model = ls::CamModel::Radtan;
    rt.width = 752, rt.height = 480;
    rt.fx = 458.654, rt.fy = 457.296, rt.cx = 367.215, rt.cy = 248.375;
    rt.d[0] = -0.28340811, rt.d[1] = 0.07395907, rt.d[2] = 0.00019359, rt.d[3] = 1.76187114e-05;
    check_model(rt, 0.65, 0.45, 0.15);

    ls::Camera kb;
    kb.model = ls::CamModel::KB4;
    kb.width = 848, kb.height = 800;
    kb.fx = 285.722, kb.fy = 286.759, kb.cx = 420.135, kb.cy = 403.394;
    kb.d[0] = -0.00659769, kb.d[1] = 0.0473251, kb.d[2] = -0.0458259, kb.d[3] = 0.00897727;
    check_model(kb, 1.2, 1.1, 1e-2);

    ls::PinholeCamera kb_plain, kb_weighted, kb_full;
    kb_plain.init(kb);
    kb_weighted.init(kb, "opencv", false, 0.0, 0.0, 0.5);
    kb_full.init(kb, "opencv", false, 0.0, 0.0, 1.0);
    CHECK(kb_plain.obs_sigma_scale(kb.cx + 300.0, kb.cy + 250.0) == 1.0);
    const double center_sigma = kb_weighted.obs_sigma_scale(kb.cx, kb.cy);
    const double edge_sigma = kb_weighted.obs_sigma_scale(kb.cx + 300.0, kb.cy + 250.0);
    const double full_edge_sigma = kb_full.obs_sigma_scale(kb.cx + 300.0, kb.cy + 250.0);
    CHECK(std::fabs(center_sigma - 1.0) < 1e-8);
    CHECK(edge_sigma > center_sigma);
    CHECK(full_edge_sigma > edge_sigma);

    ls::PinholeCamera rt_weighted;
    rt_weighted.init(rt, "opencv", false, 0.0, 0.0, 1.0);
    CHECK(std::fabs(rt_weighted.obs_sigma_scale(rt.cx + 200.0, rt.cy + 100.0) - 1.0) < 1e-8);
}

int main()
{
    test_config();
    test_camera_distort();
    if (const char *d = std::getenv("LS_DATA")) test_dataset(d);
    else std::fprintf(stderr, "LS_DATA not set: dataset test skipped\n");
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
