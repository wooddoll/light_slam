// Deterministic offline runner (dev_plan M0).
//
//   run_seq --seq <dir> --out <run dir> [--config FILE] [--set key=value ...]
//           [--start-offset S] [--drop-seed K --drop-prob P] [--gap T,D] [--commit HASH]
//
// Single thread, no wall-clock dependence: the same inputs give the same outputs.
// Modes (run.mode):
//   gt    writes the GT body pose for every frame (and every 10th frame as a keyframe). Checks
//         input, timing and output formats against tools/eval.py: errors must be zero, and with
//         gt.scale != 1 the translation RPE must equal |scale - 1|.
//   slam  the SLAM system (slam/system.h): monocular ORB SLAM without IMU (M1)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "config.h"
#include "dataset.h"
#include "output.h"
#include "system.h"

using namespace ls;

namespace {
void declare_options(Config *c)
{
    c->declare("run.mode", "gt", "gt | slam");
    c->declare("imu.td", "auto", "IMU time = camera time + td (s); auto = per dataset (EuRoC 0, OpenLORIS t265 0.0071)");
    c->declare("run.max_frames", "0", "stop after this many frames (0: all)");
    c->declare("run.load_images", "1", "decode every image (gt mode: measures I/O cost)");
    c->declare("run.cv_threads", "1", "OpenCV threads (1 keeps runs deterministic)");
    c->declare("run.pace_hz", "0", "optional wall-clock frame pacing rate in Hz for real-thread sys.async testing (0 = as fast as possible)");
    c->declare("gt.scale", "1.0", "gt mode: scale positions about the first pose (eval self-check)");
    c->declare("gt.kf_every", "10", "gt mode: write every n-th frame to kf_traj.txt");
    SystemParams::declare(c);
}

int usage(const Config &c)
{
    std::fprintf(stderr,
                 "usage: run_seq --seq DIR --out DIR [--config FILE] [--set key=value ...]\n"
                 "               [--start-offset S] [--drop-seed K --drop-prob P] [--gap T,D]\n"
                 "               [--blackout T,D ...] [--commit HASH]\n"
                 "options:\n%s",
                 c.usage().c_str());
    return 2;
}
}  // namespace

int main(int argc, char **argv)
{
    Config cfg;
    declare_options(&cfg);
    std::string seq_dir, out_dir, commit = "unknown", err;
    Perturb pt;
    std::ostringstream cmdline;
    for (int i = 0; i < argc; i++) cmdline << (i ? " " : "") << argv[i];
    for (int i = 1; i < argc; i++) {
        const std::string k = argv[i];
        if (i + 1 >= argc) return usage(cfg);
        const char *v = argv[++i];
        if (k == "--seq") seq_dir = v;
        else if (k == "--out") out_dir = v;
        else if (k == "--commit") commit = v;
        else if (k == "--config") {
            if (!cfg.load_file(v, &err)) return std::fprintf(stderr, "%s\n", err.c_str()), 2;
        } else if (k == "--set") {
            if (!cfg.set(v, &err)) return std::fprintf(stderr, "%s\n", err.c_str()), 2;
        } else if (k == "--start-offset") pt.start_offset = std::atof(v);
        else if (k == "--drop-seed") pt.drop_seed = (unsigned)std::atoi(v);
        else if (k == "--drop-prob") pt.drop_prob = std::atof(v);
        else if (k == "--gap") {
            if (std::sscanf(v, "%lf,%lf", &pt.gap_t, &pt.gap_d) != 2) return usage(cfg);
        } else if (k == "--blackout") {
            double bt = -1.0, bd = 0.0;
            if (std::sscanf(v, "%lf,%lf", &bt, &bd) != 2) return usage(cfg);
            pt.blackouts.push_back({bt, bd});
        } else return usage(cfg);
    }
    if (seq_dir.empty() || out_dir.empty()) return usage(cfg);
    if (!cfg.check_unknown(&err)) return std::fprintf(stderr, "%s\n", err.c_str()), 2;
    std::vector<std::string> cfg_warns;
    if (!cfg.validate(&err, &cfg_warns)) return std::fprintf(stderr, "config: %s\n", err.c_str()), 2;
    for (const auto &w : cfg_warns) std::fprintf(stderr, "config warning: %s\n", w.c_str());
    const std::string mode = cfg.str("run.mode");
    if (mode != "gt" && mode != "slam") {
        std::fprintf(stderr, "unknown run.mode=%s\n", mode.c_str());
        return 2;
    }
    cv::setNumThreads(cfg.integer("run.cv_threads"));
    if (cfg.str("imu.td") != "auto") pt.imu_td = cfg.num("imu.td");
    SystemParams params;
    if (mode == "slam") {
        try {
            params = SystemParams::from(cfg);
        } catch (const std::exception &e) {
            return std::fprintf(stderr, "config: %s\n", e.what()), 2;
        }
        pt.depth = params.depth.input;
    }

    Sequence seq;
    if (!seq.open(seq_dir, pt, &err)) return std::fprintf(stderr, "%s\n", err.c_str()), 1;
    Output out;
    if (!out.open(out_dir, &err)) return std::fprintf(stderr, "%s\n", err.c_str()), 1;
    {
        std::ostringstream o;
        const Camera &c = seq.cam0();
        o << "commit = " << commit << "\n"
          << "cmdline = " << cmdline.str() << "\n"
          << "sequence = " << seq.name() << " (" << seq.kind() << ", " << seq.n_frames() << " frames, imu " << seq.imu_rate()
          << " Hz, cam0 " << c.width << "x" << c.height << " f " << c.fx << " " << c.fy << (c.model == CamModel::KB4 ? " kb4" : " radtan")
          << (seq.has_cam1() ? ", cam1" : "") << ", gt " << seq.gt().size() << ", imu td " << seq.imu_td() * 1e3 << " ms)\n"
          << "perturb = offset " << pt.start_offset << " drop " << pt.drop_seed << "/" << pt.drop_prob << " gap " << pt.gap_t << ","
          << pt.gap_d;
        if (!pt.blackouts.empty()) {
            o << " blackout";
            for (const auto &b : pt.blackouts) o << " " << b.first << "," << b.second;
        }
        o << "\n"
          << "[config]\n"
          << cfg.dump();
        out.write_run_info(o.str());
    }
    std::vector<std::string> cols = {"io_ms", "total_ms", "n_imu"};
    std::unique_ptr<System> sys;
    const bool stereo = mode == "slam" && cfg.flag("stereo.enable");
    const bool depth = pt.depth.enable && seq.has_depth();
    const bool use_lidar2d = mode == "slam" && cfg.flag("lidar2d.enable");
    Lidar2DLog lidar_log;
    if (use_lidar2d) {
        std::string lf = cfg.str("lidar2d.file");
        if (lf.empty()) lf = "/light_slam/data/openloris_lidar/" + seq.name() + ".l2d";
        std::string lerr;
        if (!lidar_log.load(lf, &lerr)) {
            out.event("lidar2d: %s (running without 2D LiDAR)\n", lerr.c_str());
        } else {
            out.event("lidar2d: loaded %zu scans from %s (target %.1f Hz)\n",
                      lidar_log.size(), lf.c_str(), cfg.num("lidar2d.rate_hz"));
        }
    }
    if (stereo && !seq.has_cam1()) out.event("stereo.enable: %s has no cam1, monocular run\n", seq.name().c_str());
    if (pt.depth.enable && !depth) out.event("depth.enable: %s has no depth0 stream, monocular run\n", seq.name().c_str());
    if (mode == "slam") {
        for (auto &c : System::timing_columns(pt.depth.enable)) cols.push_back(c);
        sys.reset(new System(seq.cam0(), params, &out));
        if (seq.has_odom()) sys->set_wheel_extrinsics(seq.T_base_imu());
        if (stereo && seq.has_cam1()) sys->set_stereo_camera(seq.cam1());
        if (depth) sys->set_depth_sensor(seq.depth_camera());
        if (!lidar_log.empty()) sys->set_lidar2d_extrinsics(lidar_log.T_imu_laser());
    }
    out.declare_columns(cols);

    const int max_frames = cfg.integer("run.max_frames"), kf_every = std::max(1, cfg.integer("gt.kf_every"));
    const bool load = cfg.flag("run.load_images") || sys;
    const double scale = cfg.num("gt.scale");
    bool have_origin = false;
    double origin[3] = {0, 0, 0};
    int n = 0, n_out = 0;
    InputFrame f;
    size_t lidar_idx = 0;
    double last_lidar_t = -1e18;
    const double lidar_min_dt = 1.0 / std::max(0.5, cfg.num("lidar2d.rate_hz")) - 1e-4;
    const double pace_hz = cfg.num("run.pace_hz");
    const auto pace_period = pace_hz > 0.0 ? std::chrono::duration<double>(1.0 / pace_hz) : std::chrono::duration<double>(0.0);
    auto next_tick = std::chrono::steady_clock::now();
    std::string last_depth_path;
    cv::Mat last_depth_img;
    while (seq.next(&f)) {
        if (max_frames > 0 && n >= max_frames) break;
        if (pace_hz > 0.0) {
            if (n == 0) next_tick = std::chrono::steady_clock::now();
            else {
                next_tick += std::chrono::duration_cast<std::chrono::steady_clock::duration>(pace_period);
                const auto now = std::chrono::steady_clock::now();
                if (now < next_tick) std::this_thread::sleep_until(next_tick);
                else next_tick = now;
            }
        }
        const bool is_kf = (n % kf_every) == 0;
        out.begin_frame(f.t, is_kf);
        cv::Mat img, img1;
        const bool load_depth = depth && !f.blackout && !f.depth_path.empty();
        if (load) {  // image I/O is timed apart: total_ms is the algorithm cost only
            PhaseTimer io(&out, "io_ms");
            if (f.blackout) {
                img = cv::Mat::zeros(seq.cam0().height, seq.cam0().width, CV_8UC1);
                if (stereo && seq.has_cam1()) img1 = cv::Mat::zeros(seq.cam1().height, seq.cam1().width, CV_8UC1);
            } else {
                img = cv::imread(f.path, cv::IMREAD_GRAYSCALE);
                if (img.empty()) out.event("cannot read %s\n", f.path.c_str());
                if (stereo && seq.has_cam1() && !f.path1.empty()) {
                    img1 = cv::imread(f.path1, cv::IMREAD_GRAYSCALE);
                    if (img1.empty()) out.event("cannot read %s\n", f.path1.c_str());
                }
                if (load_depth && last_depth_path != f.depth_path) {
                    last_depth_path = f.depth_path;
                    last_depth_img = cv::imread(f.depth_path, cv::IMREAD_UNCHANGED);
                    if (last_depth_img.empty() || last_depth_img.type() != CV_16UC1 ||
                        last_depth_img.cols != seq.depth_camera().width || last_depth_img.rows != seq.depth_camera().height) {
                        out.event("invalid depth image %s (expected %dx%d 16-bit grayscale)\n", f.depth_path.c_str(),
                                  seq.depth_camera().width, seq.depth_camera().height);
                        last_depth_img.release();
                    }
                }
            }
        }
        if (sys) {
            PhaseTimer total(&out, "total_ms");
            SE3 Twb;
            if (stereo) sys->set_right(img1);
            if (depth) sys->set_depth(load_depth ? last_depth_img : cv::Mat(), f.depth_t, cv::Mat(), f.depth_imu);
            if (!lidar_log.empty()) {
                const auto &sc = lidar_log.scans();
                const Lidar2DScan *picked = nullptr;
                while (lidar_idx < sc.size() && sc[lidar_idx].t <= f.t) {
                    if (sc[lidar_idx].t - last_lidar_t >= lidar_min_dt) {
                        picked = &sc[lidar_idx];
                        last_lidar_t = sc[lidar_idx].t;
                    }
                    lidar_idx++;
                }
                sys->set_lidar2d_scan(picked);
            }
            if (!img.empty() && sys->track(f.t, img, f.imu, f.odom, &Twb)) {
                const Eigen::Quaterniond q = Twb.q();
                const double qa[4] = {q.w(), q.x(), q.y(), q.z()};
                out.pose(f.t, qa, Twb.t.data());
                n_out++;
            }
            sys->kernel_report();
        } else {
            PhaseTimer total(&out, "total_ms");
            GtPose g;
            if (seq.gt_at(f.t, &g, seq.kind() == "openloris" ? 0.5 : 0.06)) {
                if (!have_origin) std::memcpy(origin, g.p, sizeof origin), have_origin = true;
                double p[3];
                for (int a = 0; a < 3; a++) p[a] = origin[a] + scale * (g.p[a] - origin[a]);
                out.pose(f.t, g.q, p);
                if (is_kf) out.kf_pose(f.t, g.q, p);
                n_out++;
            }
        }
        out.value("n_imu", (double)f.imu.size());
        out.end_frame();
        n++;
    }
    if (sys) sys->finish();
    out.event("run_seq: %s %d frames, %d poses written\n", seq.name().c_str(), n, n_out);
    out.close();
    return 0;
}
