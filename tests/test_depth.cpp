#include "ba_costs.h"
#include "depth.h"
#include "optimizer.h"
#include "system.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace fs = std::filesystem;
using namespace ls;

#define REQUIRE(expr) do { if (!(expr)) throw std::runtime_error(#expr); } while (false)

namespace {

Camera camera(CamModel model = CamModel::None)
{
    Camera c;
    c.model = model;
    c.width = 320, c.height = 240;
    c.fx = 235, c.fy = 233, c.cx = 160, c.cy = 120;
    if (model == CamModel::KB4) c.d[0] = 0.04, c.d[1] = -0.01;
    c.T_bc[0] = c.T_bc[5] = c.T_bc[10] = c.T_bc[15] = 1;
    return c;
}

struct Scratch {
    fs::path path;
    Scratch()
    {
        auto name = (fs::temp_directory_path() / "ls-depth-XXXXXX").string();
        const char *created = mkdtemp(name.data());
        REQUIRE(created);
        path = created;
    }
    ~Scratch() { fs::remove_all(path); }
};

void aligned()
{
    const Camera c = camera();
    DepthCamera d;
    static_cast<Camera &>(d) = c;
    d.check_alignment(c);
    REQUIRE(d.is_aligned);
    PinholeCamera cam;
    cam.init(c);
    DepthParams p;
    cv::Mat image(c.height, c.width, CV_16UC1, cv::Scalar(2012));
    const cv::Point2f raw(160, 120);
    const Vec2 u(160, 120);
    const cv::Rect tile(159, 119, 3, 3);
    const DepthSampler sampler(p, cam, cam, d, d.T_cam0_depth, image);
    REQUIRE(std::abs(sampler.sample(raw, u) - 2.012) < 0.001);
    Features f;
    f.kps.emplace_back(raw, 1);
    f.kpu.push_back(u);
    REQUIRE(sampler.inject(&f) == 1);
    REQUIRE(std::abs(f.kpr[0].x() - (u.x() - cam.fx * p.virtual_b / f.depth[0])) < 1e-5);
    REQUIRE(std::abs(f.depth_sigma[0] - (p.sigma_0 + p.sigma_z * 2.012 + p.sigma_z2 * 2.012 * 2.012)) < 1e-6);
    image(tile).setTo(200);
    REQUIRE(sampler.sample(raw, u) == 0);
    image(tile).setTo(4000);
    REQUIRE(sampler.sample(raw, u) == 0);
    image(tile).setTo(1000);
    image(cv::Rect(159, 119, 1, 3)).setTo(3000);
    REQUIRE(sampler.sample(raw, u) == 0);
    image(cv::Rect(159, 119, 1, 3)).setTo(0);
    REQUIRE(sampler.sample(raw, u) == 1);
    image(cv::Rect(160, 119, 1, 3)).setTo(0);
    REQUIRE(sampler.sample(raw, u) == 0);
    REQUIRE(sampler.sample(cv::Point2f(-1, 0), u) == 0);
    image.setTo(2000);
    cv::Mat confidence(c.height, c.width, CV_8UC1, cv::Scalar(255));
    confidence(tile).setTo(0);
    const DepthSampler masked(p, cam, cam, d, d.T_cam0_depth, image, confidence);
    REQUIRE(masked.sample(raw, u) == 0);
}

void nonaligned()
{
    Camera c = camera(CamModel::KB4);
    PinholeCamera cam, depth_cam;
    cam.init(c, "opencv", false, 0, 0, true);
    DepthCamera d;
    static_cast<Camera &>(d) = camera();
    d.T_cam0_depth = SE3(so3_exp(Vec3(0.03, -0.01, 0)), Vec3(0.12, 0.01, 0.035));
    d.check_alignment(c);
    REQUIRE(!d.is_aligned);
    depth_cam.init(d);
    DepthParams p;
    cv::Mat image(d.height, d.width, CV_16UC1, cv::Scalar(3000));
    image(cv::Rect(118, 100, 27, 44)).setTo(1000);
    const auto T = d.T_cam0_depth;
    const Vec3 foreground = T * Vec3(-0.13, 0.025, 1);
    const Vec3 background_on_same_ray = foreground * 3;
    REQUIRE(depth_cam.project(T.inv() * background_on_same_ray).x() > 145);
    Vec2 raw = cam.project_distorted(foreground);
    std::vector<cv::KeyPoint> kp{cv::KeyPoint(raw.x(), raw.y(), 1)};
    const auto und = cam.undistort(kp);
    const DepthSampler sampler(p, cam, depth_cam, d, T, image);
    REQUIRE(std::abs(sampler.sample(kp[0].pt, und[0]) - foreground.z()) < 1e-4);
    const Vec3 wall = T * Vec3(0.8, -0.7, 3);
    raw = cam.project_distorted(wall);
    REQUIRE(std::abs(sampler.sample(cv::Point2f(raw.x(), raw.y()), cam.project(wall)) - wall.z()) < 1e-4);
    REQUIRE(sampler.sample(cv::Point2f(-30, 0), Vec2(-300, 80)) == 0);

    cv::Mat depth_rays((d.height + 1) / 2, (d.width + 1) / 2, CV_32FC2);
    for (int y = 0; y < depth_rays.rows; y++)
        for (int x = 0; x < depth_rays.cols; x++) {
            const Vec2 ray = depth_cam.normalize(Vec2(2 * x, 2 * y));
            depth_rays.at<cv::Vec2f>(y, x) = cv::Vec2f(ray.x(), ray.y());
        }
    p.zbuffer = true;
    const DepthSampler reference(p, cam, depth_cam, d, T, image, cv::Mat(), depth_rays);
    REQUIRE(std::abs(reference.sample(kp[0].pt, und[0]) - foreground.z()) < 0.005);
}

void time_rotation()
{
    const Vec3 w(2.5, 0.1, -1.1), bias(0.11, 0.02, 0.015);
    const Mat3 R_bc = so3_exp(Vec3(0.05, -0.12, 0.3));
    std::vector<ImuSample> imu;
    for (int i = 0; i < 8; i++) {
        const Vec3 g = w + bias;
        imu.push_back({10 + i * 0.005, {0, 0, 0}, {g.x(), g.y(), g.z()}});
    }
    Mat3 R, backward;
    REQUIRE(depth_camera_rotation(imu, 10.008, 10.027, R_bc, bias, &R));
    REQUIRE(depth_camera_rotation(imu, 10.027, 10.008, R_bc, bias, &backward));
    REQUIRE((R - R_bc.transpose() * so3_exp(w * 0.019) * R_bc).norm() < 1e-10);
    REQUIRE((R - backward.transpose()).norm() < 1e-10);
    REQUIRE(!depth_camera_rotation(imu, 10.003, 10.038, R_bc, bias, &R));
    imu.erase(imu.begin() + 1, imu.end() - 1);
    imu.back().t = 10.06;
    REQUIRE(!depth_camera_rotation(imu, 10.003, 10.038, R_bc, bias, &R));
}

void sequence()
{
    Scratch tmp;
    const auto mav = tmp.path / "mav0";
    fs::create_directories(mav / "cam0");
    fs::create_directories(mav / "imu0");
    fs::create_directories(mav / "depth0");
    const char *identity = "[1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]";
    std::ofstream(mav / "cam0/sensor.yaml")
        << "T_BS: " << identity << "\nresolution: [320, 240]\nintrinsics: [235,233,160,120]\n"
        << "distortion_coefficients: [0,0,0,0]\n";
    std::ofstream(mav / "cam0/data.csv")
        << "1000000000,c0.png\n1030000000,c1.png\n1060000000,c2.png\n1090000000,c3.png\n1150000000,c4.png\n";
    {
        std::ofstream imu(mav / "imu0/data.csv");
        for (int i = 0; i < 40; i++) imu << 990000000 + i * 5000000 << ",0,1,0,0,0,9.81\n";
    }
    std::ofstream(mav / "depth0/sensor.yaml")
        << "resolution: [320, 240]\ndepth_factor: 500\ndistortion_model: none\nintrinsics: [235,233,160,120]\n"
        << "T_imu_depth: " << identity << "\n";
    std::ofstream(mav / "depth0/data.csv")
        << "1094000000,d3.png\n1004000000,d0.png\n1047000000,d2.png\n1036000000,d1.png\n";
    Perturb pt;
    Sequence seq;
    InputFrame f;
    std::string err;
    REQUIRE(seq.open(tmp.path.string(), pt, &err) && !seq.has_depth());
    REQUIRE(seq.next(&f) && f.depth_path.empty());
    pt.depth.enable = true;
    REQUIRE(seq.open(tmp.path.string(), pt, &err) && seq.has_depth());
    REQUIRE(seq.depth_camera().is_aligned && seq.depth_camera().depth_factor == 500);
    REQUIRE(seq.next(&f) && f.depth_path.find("d0.png") != std::string::npos);
    REQUIRE(f.depth_imu.front().t <= f.t && f.depth_imu.back().t >= f.depth_t);
    REQUIRE(seq.next(&f) && f.depth_path.find("d1.png") != std::string::npos);
    REQUIRE(seq.next(&f) && f.depth_path.find("d2.png") != std::string::npos);
    REQUIRE(f.depth_imu.front().t <= f.depth_t && f.depth_imu.back().t >= f.t);
    REQUIRE(seq.next(&f) && f.depth_path.find("d3.png") != std::string::npos);
    REQUIRE(seq.next(&f) && f.depth_path.empty() && f.depth_t == -1);
    pt.depth.rate_hz = 15;
    pt.blackouts = {{0.08, 0.03}};
    REQUIRE(seq.open(tmp.path.string(), pt, &err));
    REQUIRE(seq.next(&f) && !f.depth_path.empty());
    REQUIRE(seq.next(&f) && f.depth_path.empty());
    REQUIRE(seq.next(&f) && f.depth_path.empty());
    REQUIRE(seq.next(&f) && f.blackout && f.depth_path.empty());
    pt.blackouts.clear();
    pt.depth.rate_hz = 0;
    pt.depth.blackouts = {{0.02, 0.02}};
    REQUIRE(seq.open(tmp.path.string(), pt, &err));
    REQUIRE(seq.next(&f) && !f.depth_path.empty());
    REQUIRE(seq.next(&f) && !f.blackout && f.depth_path.empty());
}

void config()
{
    Config c;
    SystemParams::declare(&c);
    std::string err;
    REQUIRE(c.set("depth.enable=1", &err) && !c.validate(&err));
    for (const char *model : {"passive_stereo", "active_stereo", "tof"}) {
        REQUIRE(c.set(std::string("hw.depth=") + model, &err) && c.validate(&err));
        const auto p = SystemParams::from(c);
        REQUIRE(p.depth.max_m == (p.hw_depth == "tof" ? 3.5 : 5.0));
    }
    REQUIRE(c.set("hw.depth=active_stereo", &err));
    REQUIRE(c.set("depth.max_m=3.5", &err));
    REQUIRE(SystemParams::from(c).depth.max_m == 3.5);
    REQUIRE(c.set("stereo.enable=1", &err) && !c.validate(&err));
    REQUIRE(c.set("stereo.enable=0", &err));
    REQUIRE(c.set("depth.patch=4", &err));
    bool invalid = false;
    try { SystemParams::from(c); } catch (const std::runtime_error &) { invalid = true; }
    REQUIRE(invalid);
}

void ba_scale(bool spherical, const char *kernel, const char *point, double scale)
{
    Camera c = camera(spherical ? CamModel::KB4 : CamModel::None);
    DepthCamera d;
    static_cast<Camera &>(d) = c;
    d.check_alignment(c);
    PinholeCamera cam;
    cam.init(c, "opencv", false, 0, 0, spherical);
    Pyramid pyr;
    pyr.init(1.2, 8);
    DepthParams depth;
    depth.patch = 1;
    depth.sigma_z = 0.12;  // Exercise depth-dependent weights and the kernel's scale table.
    const SE3 T_rl(Mat3::Identity(), Vec3(-depth.virtual_b, 0, 0));
    set_stereo(true, T_rl);
    set_pose_kernel(kernel);
    Map map;
    std::vector<KeyFrame *> kfs;
    std::vector<Vec3> points;
    for (int y = -3; y <= 3; y++)
        for (int x = -5; x <= 5; x++)
            points.emplace_back(0.16 * x, 0.17 * y, 1.7 + (x + 5) * 0.10 + 0.021 * (y + 3) + 0.001 * x * y);
    std::vector<SE3> poses{{}, SE3(Mat3::Identity(), Vec3(-0.16, 0.01, 0)),
                           SE3(so3_exp(Vec3(0.02, 0.035, 0.01)), Vec3(-0.28, 0.01, 0.015))};
    for (size_t k = 0; k < poses.size(); k++) {
        auto f = std::make_shared<Features>();
        cv::Mat image(c.height, c.width, CV_16UC1, cv::Scalar(0));
        for (const auto &X : points) {
            const Vec3 x = poses[k] * X;
            const Vec2 raw = cam.project_distorted(x);
            f->kps.emplace_back(raw.x(), raw.y(), 1);
            f->kpu.push_back(cam.project(x));
            image.at<uint16_t>(std::lround(raw.y()), std::lround(raw.x())) = std::lround(1000 * x.z());
        }
        const DepthSampler sampler(depth, cam, cam, d, d.T_cam0_depth, image);
        REQUIRE(sampler.inject(f.get()) == (int)points.size());
        for (size_t i = 0; i < points.size(); i++) {
            const Vec3 X = poses[k] * points[i];
            const Vec3 axis = X / X.z();
            const Vec3 Xr = T_rl * (axis * f->depth[i]);
            double residual[2];
            ba::Proj(f->kpr[i], 1.0, cam).eval(Xr, residual, nullptr);
            REQUIRE(std::hypot(residual[0], residual[1]) < 1e-10);
        }
        KeyFrame *kf = map.new_keyframe();
        kf->T_cw = SE3(poses[k].R, poses[k].t * scale);
        kf->f = f;
        kf->mps.resize(points.size());
        kfs.push_back(kf);
    }
    for (size_t i = 0; i < points.size(); i++) {
        MapPoint *p = map.new_point(points[i] * scale, kfs[0]);
        for (auto *kf : kfs) map.add_obs(p, kf, i);
    }
    for (auto *kf : kfs) map.update_covis(kf);
    BaParams params;
    params.kernel = kernel;
    params.point = point;
    const BaStats stats = local_ba(map, kfs.back(), cam, pyr, params);
    if (stats.rejected || stats.n_obs < (int)(5 * points.size()))
        std::fprintf(stderr, "%s %s: BA observations %d, rejection '%s'\n", kernel, point, stats.n_obs, stats.reject_reason.c_str());
    REQUIRE(!stats.rejected && stats.n_obs >= (int)(5 * points.size()));
    const double ratio = kfs.back()->T_cw.t.norm() / poses.back().t.norm();
    std::printf("BA %s %s %s from %.2f → %.6f\n", kernel, point, spherical ? "KB4" : "pinhole", scale, ratio);
    REQUIRE(std::abs(ratio - 1.0) <= 0.005);

    Frame frame;
    frame.f = kfs.back()->f;
    frame.reset_matches();
    frame.mps = kfs.back()->mps;
    frame.T_cw = SE3(Mat3::Identity(), poses.back().t * 0.85);
    REQUIRE(optimize_pose(frame, cam, pyr, 5.991, nullptr, 3) >= (int)points.size() - 2);
    REQUIRE((frame.T_cw.t - poses.back().t).norm() < 0.003);
    set_stereo(false, SE3());
    set_pose_kernel("ceres");
}

void system_initialization()
{
    Scratch tmp;
    Output out;
    std::string err;
    REQUIRE(out.open(tmp.path.string(), &err));
    out.declare_columns(System::timing_columns(true));
    Camera c = camera();
    DepthCamera d;
    static_cast<Camera &>(d) = c;
    d.check_alignment(c);
    SystemParams p;
    p.depth.input.enable = true;
    p.hw_depth = "tof";
    p.depth.init_min = 30;
    p.gftt = true;
    p.gftt_p.n = 250;
    const cv::Mat img(c.height, c.width, CV_8UC1);
    cv::RNG rng(2);
    rng.fill(img, cv::RNG::UNIFORM, 0, 255);
    const cv::Mat dep(c.height, c.width, CV_16UC1, cv::Scalar(1500));
    cv::Mat clustered = cv::Mat::zeros(c.height, c.width, CV_16UC1);
    clustered(cv::Rect(128, 88, 64, 64)).setTo(1500);
    {
        SystemParams pc = p;
        pc.depth.init_min = 8;  // ensure count passes while 2D spread (< 30 px) rejects init
        System sys(c, pc, &out);
        sys.set_depth_sensor(d);
        SE3 pose;
        sys.set_depth(clustered, 1.055);
        out.begin_frame(1.055, false);
        REQUIRE(!sys.track(1.055, img, &pose));  // clustered depth patch lacks spatial spread
        out.end_frame();
    }
    {
        System sys(c, p, &out);
        sys.set_depth_sensor(d);
        SE3 pose;
        sys.set_depth(dep, 1.0);
        out.begin_frame(1.04, false);
        REQUIRE(!sys.track(1.04, img, &pose));  // stale depth is ignored
        out.end_frame();
        out.begin_frame(1.05, false);
        REQUIRE(!sys.track(1.05, img, &pose));  // one-shot input with no new depth
        out.end_frame();
        sys.set_depth(dep, 1.06);
        out.begin_frame(1.06, false);
        REQUIRE(sys.track(1.06, img, &pose));
        REQUIRE(pose.t.norm() < 1e-12);
        out.end_frame();
    }
    out.close();
}

}  // namespace

int main()
{
    try {
        aligned();
        nonaligned();
        time_rotation();
        sequence();
        config();
        for (bool spherical : {false, true}) {
            for (double scale : {0.7, 1.4}) {
                ba_scale(spherical, "f32", "xyz", scale);
                ba_scale(spherical, "ceres", "invdepth", scale);
            }
        }
        system_initialization();
    } catch (const std::exception &e) {
        std::fprintf(stderr, "test_depth failed: %s\n", e.what());
        return 1;
    }
    return 0;
}
