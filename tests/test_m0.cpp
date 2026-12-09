// M0 unit checks: configuration parsing and the sequence loader (loader part runs only when
// LS_DATA points at the datasets).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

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

int main()
{
    test_config();
    if (const char *d = std::getenv("LS_DATA")) test_dataset(d);
    else std::fprintf(stderr, "LS_DATA not set: dataset test skipped\n");
    std::printf("%s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails ? 1 : 0;
}
