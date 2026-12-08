// Offline check of the visual-inertial alignment (slam/vi_init.h, TODO M3 step 3) on the keyframes
// of an existing monocular run against the GT.
//
//   vi_init_eval --seq <sequence dir> --run <run dir> [--windows "2 4 6 10"] [--step 2] [--ba]
//
// Windows of keyframes [t0, t0 + W] inside one map (maps split at "reset at" in events.log)
// start every --step seconds. Per window length: share of successful alignments, and the median
// / p90 of the scale error against the GT Sim3 scale of the same keyframes, the gravity direction
// error in the first body frame, and the gyro / accelerometer bias errors against the GT. The
// "consistent" windows agree with the alignment over their first 75 % (scale within --cons
// ratio, gravity within --cons degrees; default 0.02,1): the candidate acceptance test. The
// keyframe poses are the final ones of the run (after later BA), so this is optimistic
// compared with the alignment inside the running system.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "dataset.h"
#include "vi_init.h"

using namespace ls;

namespace {

struct KfPose {
    double t;
    SE3 T_wb;
};

std::vector<KfPose> read_tum(const std::string &path)
{
    std::vector<KfPose> v;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream s(line);
        double t, x, y, z, qx, qy, qz, qw;
        if (!(s >> t >> x >> y >> z >> qx >> qy >> qz >> qw)) continue;
        v.push_back({t, SE3::from_qt(Eigen::Quaterniond(qw, qx, qy, qz), Vec3(x, y, z))});
    }
    std::sort(v.begin(), v.end(), [](const KfPose &a, const KfPose &b) { return a.t < b.t; });
    return v;
}

std::vector<double> read_resets(const std::string &path)
{
    std::vector<double> r;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line))
        if (line.rfind("reset at ", 0) == 0) r.push_back(std::atof(line.c_str() + 9));
    return r;
}

// Sim3 scale aligning a onto b (Umeyama)
double sim3_scale(const std::vector<Vec3> &a, const std::vector<Vec3> &b)
{
    Vec3 ma = Vec3::Zero(), mb = Vec3::Zero();
    for (size_t i = 0; i < a.size(); i++) ma += a[i], mb += b[i];
    ma /= a.size(), mb /= b.size();
    Mat3 C = Mat3::Zero();
    double va = 0;
    for (size_t i = 0; i < a.size(); i++) C += (b[i] - mb) * (a[i] - ma).transpose(), va += (a[i] - ma).squaredNorm();
    C /= (double)a.size();
    Eigen::JacobiSVD<Mat3> svd(C, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Mat3 S = Mat3::Identity();
    if (svd.matrixU().determinant() * svd.matrixV().determinant() < 0) S(2, 2) = -1;
    return (svd.singularValues().asDiagonal() * S).trace() / (va / a.size());
}

double pct(std::vector<double> v, double p)
{
    if (v.empty()) return NAN;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, (size_t)(p * (v.size() - 1) + 0.5))];
}

Mat3 gt_R(const GtPose &g) { return Eigen::Quaterniond(g.q[0], g.q[1], g.q[2], g.q[3]).toRotationMatrix(); }

}  // namespace

int main(int argc, char **argv)
{
    std::string seq_dir, run_dir, windows = "2 4 6 10";
    double step = 2.0, cons_scale = 0.02, cons_deg = 1.0, min_exc = 0.0;
    ViInitOptions o;
    for (int i = 1; i < argc; i++) {
        const std::string k = argv[i];
        if (k == "--ba") o.estimate_ba = true;
        else if (i + 1 < argc && k == "--seq") seq_dir = argv[++i];
        else if (i + 1 < argc && k == "--run") run_dir = argv[++i];
        else if (i + 1 < argc && k == "--windows") windows = argv[++i];
        else if (i + 1 < argc && k == "--step") step = std::atof(argv[++i]);
        else if (i + 1 < argc && k == "--cons") std::sscanf(argv[++i], "%lf,%lf", &cons_scale, &cons_deg);
        else if (i + 1 < argc && k == "--exc") min_exc = std::atof(argv[++i]);
        else return std::fprintf(stderr, "usage: vi_init_eval --seq DIR --run DIR [--windows \"2 4\"] [--step s] [--ba]\n"), 2;
    }
    Sequence seq;
    std::string err;
    if (!seq.open(seq_dir, Perturb{}, &err)) return std::fprintf(stderr, "%s\n", err.c_str()), 1;
    std::vector<ImuSample> imu;
    InputFrame fr;
    while (seq.next(&fr)) imu.insert(imu.end(), fr.imu.begin(), fr.imu.end());
    const SE3 T_bc = SE3::from_rowmajor(seq.cam0().T_bc);
    const auto kfs = read_tum(run_dir + "/kf_traj.txt");
    auto resets = read_resets(run_dir + "/events.log");
    resets.push_back(1e30);
    auto map_of = [&](double t) { return (int)(std::upper_bound(resets.begin(), resets.end(), t) - resets.begin()); };
    std::istringstream ws(windows);
    double W;
    std::printf("%s | windows from %s, step %.1f s, b_a %s\n", seq.name().c_str(), run_dir.c_str(), step, o.estimate_ba ? "estimated" : "zero");
    std::printf("W s | windows | ok | scale err %% p50 / p90 | gravity deg p50 / p90 | bg err rad/s p50 | ba err m/s2 p50 | g ratio p50 | kfs p50 | consistent share | its scale err %% p50 / p90 / max | its gravity p90 / max\n");
    while (ws >> W) {
        std::vector<double> es, eg, ebg, eba, gr, nk, as, ag;
        int nwin = 0, nok = 0, nacc = 0;
        for (double t0 = kfs.front().t; t0 + W <= kfs.back().t; t0 += step) {
            std::vector<ViInitKf> win;
            std::vector<Vec3> cv, cg;
            GtPose g0{};
            int m0 = -1;
            bool ok = true;
            for (const auto &k : kfs) {
                if (k.t < t0 || k.t > t0 + W) continue;
                const int m = map_of(k.t);
                if (m0 < 0) m0 = m;
                if (m != m0) { ok = false; break; }
                GtPose g;
                if (!seq.gt_at(k.t, &g)) { ok = false; break; }
                const SE3 T_wc = k.T_wb * T_bc;
                win.push_back({k.t, T_wc.inv()});
                cv.push_back(T_wc.t);
                const SE3 Tg_wb(gt_R(g), Vec3(g.p[0], g.p[1], g.p[2]));
                cg.push_back((Tg_wb * T_bc).t);
                if (win.size() == 1) g0 = g;
            }
            if (!ok || win.size() < 4) continue;
            nwin++;
            const ViInitResult r = vi_init_align(win, T_bc, imu, o);
            if (r.status != 0) continue;
            // acceleration excitation: std of the accelerometer norm over the window (dev_plan 2.5: >= 0.25 m/s^2)
            double exc = 0;
            {
                double s1 = 0, s2 = 0;
                int m = 0;
                for (const auto &q : imu)
                    if (q.t >= win.front().t && q.t <= win.back().t) {
                        const double an = std::sqrt(q.acc[0] * q.acc[0] + q.acc[1] * q.acc[1] + q.acc[2] * q.acc[2]);
                        s1 += an, s2 += an * an, m++;
                    }
                if (m > 1) exc = std::sqrt(std::max(0.0, s2 / m - (s1 / m) * (s1 / m)));
            }
            // consistency check: the same alignment over the first 75 % of the window
            bool consistent = false;
            {
                std::vector<ViInitKf> sub;
                for (const auto &k : win)
                    if (k.t <= win.front().t + 0.75 * (win.back().t - win.front().t)) sub.push_back(k);
                const ViInitResult r2 = vi_init_align(sub, T_bc, imu, o);
                if (r2.status == 0) {
                    const double dg = std::acos(std::min(1.0, r.G.normalized().dot(r2.G.normalized()))) * 180.0 / M_PI;
                    consistent = std::abs(r.scale / r2.scale - 1.0) < cons_scale && dg < cons_deg && exc >= min_exc;
                }
            }
            nok++;
            const double s_gt = sim3_scale(cv, cg);
            es.push_back(std::abs(r.scale / s_gt - 1.0) * 100.0);
            const Mat3 R_wb0 = win.front().T_cw.R.transpose() * T_bc.R.transpose();
            const Vec3 g_est = (R_wb0.transpose() * r.G).normalized(), g_gt = gt_R(g0).transpose() * Vec3::UnitZ();
            eg.push_back(std::acos(std::min(1.0, g_est.dot(g_gt))) * 180.0 / M_PI);
            ebg.push_back((r.bg - Vec3(g0.bg[0], g0.bg[1], g0.bg[2])).norm());
            eba.push_back((r.ba - Vec3(g0.ba[0], g0.ba[1], g0.ba[2])).norm());
            gr.push_back(r.g_ratio);
            if (consistent) {
                nacc++;
                as.push_back(es.back()), ag.push_back(eg.back());
            }
            nk.push_back((double)win.size());
        }
        std::printf("%g | %d | %.2f | %.1f / %.1f | %.2f / %.2f | %.4f | %.3f | %.3f | %.0f | %.2f | %.1f / %.1f / %.1f | %.2f / %.2f\n", W, nwin,
                    nwin ? (double)nok / nwin : 0.0, pct(es, 0.5), pct(es, 0.9), pct(eg, 0.5), pct(eg, 0.9), pct(ebg, 0.5), pct(eba, 0.5),
                    pct(gr, 0.5), pct(nk, 0.5), nwin ? (double)nacc / nwin : 0.0, pct(as, 0.5), pct(as, 0.9), pct(as, 1.0), pct(ag, 0.9), pct(ag, 1.0));
    }
    return 0;
}
