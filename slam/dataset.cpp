#include "dataset.h"

#include <algorithm>
#include <cctype>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <random>
#include <sstream>
#include <sys/stat.h>

namespace ls {
namespace {

bool exists(const std::string &p)
{
    struct stat st;
    return ::stat(p.c_str(), &st) == 0;
}

std::vector<std::string> split(const std::string &s, char d)
{
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string x;
    while (std::getline(ss, x, d)) out.push_back(x);
    return out;
}

std::string trim(std::string s)
{
    s.erase(std::remove_if(s.begin(), s.end(), ::isspace), s.end());
    return s;
}

std::string read_all(const std::string &path)
{
    std::ifstream f(path);
    if (!f) return "";
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// Numbers inside the bracket that follows key (searched from pos in s); nested brackets are
// flattened. Returns an empty vector if not exactly n numbers.
std::vector<double> nums_after(const std::string &s, const std::string &key, size_t n, size_t from = 0, size_t until = std::string::npos)
{
    std::vector<double> v;
    size_t p = s.find(key, from);
    if (p == std::string::npos || p >= until) return v;
    p = s.find('[', p);
    if (p == std::string::npos) return v;
    int depth = 0;
    size_t e = p;
    for (; e < s.size(); e++) {
        if (s[e] == '[') depth++;
        if (s[e] == ']' && --depth == 0) break;
    }
    std::string body = s.substr(p + 1, e - p - 1);
    for (char &c : body)
        if (c == '[' || c == ']' || c == '\n') c = ',';
    for (auto &x : split(body, ',')) {
        x = trim(x);
        if (!x.empty()) v.push_back(std::atof(x.c_str()));
    }
    if (v.size() < n) v.clear();
    else v.resize(n);  // OpenLORIS distortion carries a trailing 0
    return v;
}

// EuRoC cam<i>/sensor.yaml
bool read_euroc_cam(const std::string &path, Camera *cam)
{
    const std::string all = read_all(path);
    if (all.empty()) return false;
    const auto T = nums_after(all, "T_BS", 16), K = nums_after(all, "intrinsics:", 4),
               D = nums_after(all, "distortion_coefficients:", 4), S = nums_after(all, "resolution:", 2);
    if (T.empty() || K.empty() || D.empty() || S.empty()) return false;
    cam->model = all.find("equidistant") != std::string::npos ? CamModel::KB4 : CamModel::Radtan;
    cam->width = (int)S[0], cam->height = (int)S[1];
    cam->fx = K[0], cam->fy = K[1], cam->cx = K[2], cam->cy = K[3];
    for (int i = 0; i < 4; i++) cam->d[i] = D[i];
    for (int i = 0; i < 16; i++) cam->T_bc[i] = T[i];
    return true;
}

// OpenLORIS calib.yaml (vio_test tools/openloris_to_asl.py): section "cam<i>:"
bool read_openloris_cam(const std::string &path, int i, Camera *cam)
{
    const std::string all = read_all(path);
    const std::string sec = "cam" + std::to_string(i) + ":";
    const size_t a = all.find("\n" + sec);
    if (a == std::string::npos) return false;
    size_t b = all.find("\ncam", a + 1);
    const size_t bi = all.find("\nimu:", a + 1);
    b = std::min(b, bi);
    const auto S = nums_after(all, "resolution:", 2, a, b), K = nums_after(all, "intrinsics:", 4, a, b),
               D = nums_after(all, "distortion:", 4, a, b), T = nums_after(all, "T_imu_cam" + std::to_string(i), 16, a, b);
    if (S.empty() || K.empty() || D.empty() || T.empty()) return false;
    const size_t m = all.find("distortion_model:", a);
    cam->model = (m < b && all.find("Kannala", m) < b) ? CamModel::KB4 : CamModel::Radtan;
    cam->width = (int)S[0], cam->height = (int)S[1];
    cam->fx = K[0], cam->fy = K[1], cam->cx = K[2], cam->cy = K[3];
    for (int k = 0; k < 4; k++) cam->d[k] = D[k];
    for (int k = 0; k < 16; k++) cam->T_bc[k] = T[k];
    return true;
}

std::vector<std::pair<double, std::string>> read_images(const std::string &cam_dir)
{
    std::vector<std::pair<double, std::string>> out;
    std::ifstream f(cam_dir + "/data.csv");
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        auto v = split(line, ',');
        if (v.size() < 2) continue;
        out.push_back({std::atof(v[0].c_str()) * 1e-9, cam_dir + "/data/" + trim(v[1])});
    }
    return out;
}

std::string yaml_field(const std::string &yaml, const std::string &key)
{
    const std::string tag = key + ":";
    size_t start = yaml.compare(0, tag.size(), tag) == 0 ? 0 : yaml.find("\n" + tag);
    if (start == std::string::npos) return "";
    if (yaml[start] == '\n') start++;
    size_t end = yaml.find('\n', start);
    while (end != std::string::npos && end + 1 < yaml.size() &&
           (std::isspace(static_cast<unsigned char>(yaml[end + 1])) || yaml[end + 1] == ']'))
        end = yaml.find('\n', end + 1);
    return yaml.substr(start + tag.size(), end == std::string::npos ? end : end - start - tag.size());
}

bool same_intrinsics(const Camera &a, const Camera &b)
{
    const auto pinhole = [](const Camera &c) {
        if (c.model == CamModel::KB4) return false;
        for (double d : c.d)
            if (std::abs(d) > 1e-8) return false;
        return true;
    };
    if (a.width != b.width || a.height != b.height ||
        (a.model != b.model && !(pinhole(a) && pinhole(b)))) return false;
    if (std::abs(a.fx - b.fx) > 1e-3 || std::abs(a.fy - b.fy) > 1e-3 ||
        std::abs(a.cx - b.cx) > 1e-3 || std::abs(a.cy - b.cy) > 1e-3) return false;
    for (int i = 0; i < 4; i++)
        if (std::abs(a.d[i] - b.d[i]) > 1e-6) return false;
    return true;
}

bool read_depth_camera(const std::string &path, const Camera &cam0, DepthCamera *cam)
{
    const std::string yaml = read_all(path);
    if (yaml.empty()) return false;
    const auto list = [&](const std::string &key, size_t n) {
        return nums_after(yaml_field(yaml, key), "", n);
    };
    const auto size = list("resolution", 2), k = list("intrinsics", 4);
    if (size.empty() || k.empty() || !(size[0] >= 1 && size[0] <= INT_MAX && size[1] >= 1 && size[1] <= INT_MAX) ||
        !(k[0] > 0 && k[1] > 0) || !std::all_of(k.begin(), k.end(), [](double x) { return std::isfinite(x); })) return false;
    cam->width = (int)size[0], cam->height = (int)size[1];
    cam->fx = k[0], cam->fy = k[1], cam->cx = k[2], cam->cy = k[3];
    std::string model = yaml_field(yaml, "distortion_model");
    model.resize(std::min(model.size(), model.find('#')));
    std::transform(model.begin(), model.end(), model.begin(), [](unsigned char c) { return std::tolower(c); });
    auto d = list("distortion", 4);
    if (d.empty()) d = list("distortion_coefficients", 4);
    if (model.find("equidistant") != std::string::npos || model.find("kannala") != std::string::npos ||
        model.find("kb4") != std::string::npos) cam->model = CamModel::KB4;
    else if (model.find("radtan") != std::string::npos || model.find("brown") != std::string::npos ||
             model.find("radial") != std::string::npos) cam->model = CamModel::Radtan;
    else if (trim(model).empty() || model.find("none") != std::string::npos)
        cam->model = !d.empty() && trim(model).empty() ? CamModel::Radtan : CamModel::None;
    else return false;
    if (cam->model != CamModel::None) {
        if (d.empty() || !std::all_of(d.begin(), d.end(), [](double x) { return std::isfinite(x); })) return false;
        std::copy(d.begin(), d.end(), cam->d);
        if (cam->model == CamModel::Radtan && std::all_of(d.begin(), d.end(), [](double x) { return x == 0; }))
            cam->model = CamModel::None;
    }
    const std::string factor = yaml_field(yaml, "depth_factor");
    if (!factor.empty()) cam->depth_factor = std::atof(factor.c_str());
    if (!(cam->depth_factor > 0 && std::isfinite(cam->depth_factor))) return false;
    auto t = list("T_cam0_depth", 16);
    if (t.empty()) {
        t = list("T_imu_depth", 16);
        if (t.empty()) return false;
        cam->T_cam0_depth = SE3::from_rowmajor(cam0.T_bc).inv() * SE3::from_rowmajor(t.data());
    } else {
        cam->T_cam0_depth = SE3::from_rowmajor(t.data());
    }
    const SE3 &T = cam->T_cam0_depth;
    if (!T.R.allFinite() || !T.t.allFinite() || (T.R.transpose() * T.R - Mat3::Identity()).norm() > 1e-3 ||
        std::abs(T.R.determinant() - 1) > 1e-3) return false;
    cam->check_alignment(cam0);
    return true;
}

// EuRoC-style csv: t[ns], p xyz, q wxyz [, v xyz, bg xyz, ba xyz]
std::vector<GtPose> read_gt_csv(const std::string &path)
{
    std::vector<GtPose> gt;
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        auto v = split(line, ',');
        if (v.size() < 8) continue;
        GtPose g{};
        g.t = std::atof(v[0].c_str()) * 1e-9;
        for (int a = 0; a < 3; a++) g.p[a] = std::atof(v[1 + a].c_str());
        for (int a = 0; a < 4; a++) g.q[a] = std::atof(v[4 + a].c_str());
        if (v.size() >= 17)
            for (int a = 0; a < 3; a++)
                g.v[a] = std::atof(v[8 + a].c_str()), g.bg[a] = std::atof(v[11 + a].c_str()), g.ba[a] = std::atof(v[14 + a].c_str());
        gt.push_back(g);
    }
    return gt;
}

void slerp(const double *a, const double *b, double s, double *q)
{
    double d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    double bb[4] = {b[0], b[1], b[2], b[3]};
    if (d < 0) {
        d = -d;
        for (double &x : bb) x = -x;
    }
    double wa, wb;
    if (d > 0.9995) {
        wa = 1 - s, wb = s;
    } else {
        const double th = std::acos(d);
        wa = std::sin((1 - s) * th) / std::sin(th), wb = std::sin(s * th) / std::sin(th);
    }
    double n = 0;
    for (int i = 0; i < 4; i++) q[i] = wa * a[i] + wb * bb[i], n += q[i] * q[i];
    n = std::sqrt(n);
    for (int i = 0; i < 4; i++) q[i] /= n;
}
}  // namespace

void DepthCamera::check_alignment(const Camera &cam0)
{
    is_aligned = T_cam0_depth.t.norm() < 1e-3 && (T_cam0_depth.R - Mat3::Identity()).norm() < 1e-3 &&
                 same_intrinsics(*this, cam0);
}

bool Sequence::open(const std::string &dir, const Perturb &pt, std::string *err)
{
    if (dir.find(',') != std::string::npos) {
        std::vector<std::string> dirs;
        for (auto &s : split(dir, ',')) {
            std::string t = trim(s);
            if (!t.empty()) dirs.push_back(t);
        }
        return open_concat(dirs, pt, err);
    }
    return open_single(dir, pt, err);
}

bool Sequence::open_concat(const std::vector<std::string> &dirs, const Perturb &pt, std::string *err)
{
    if (dirs.empty()) {
        *err = "empty sequence list";
        return false;
    }
    if (!open_single(dirs[0], pt, err)) return false;
    Perturb sub_pt = pt;
    sub_pt.start_offset = 0.0;
    sub_pt.gap_t = -1.0;
    sub_pt.gap_d = 0.0;
    for (size_t i = 1; i < dirs.size(); i++) {
        Sequence sub;
        if (!sub.open_single(dirs[i], sub_pt, err)) return false;
        if (sub.kind_ != kind_ || sub.cam_[0].width != cam_[0].width || sub.cam_[0].height != cam_[0].height) {
            *err = "incompatible sequence in concat: " + dirs[i];
            return false;
        }
        if (sub.img_.front().first <= img_.back().first) {
            *err = "non-monotonic timestamps in concat: " + dirs[i];
            return false;
        }
        if (sub.has_depth_) {
            const auto &a = depth_camera_, &b = sub.depth_camera_;
            if (has_depth_ && (!same_intrinsics(a, b) || a.depth_factor != b.depth_factor ||
                               (a.T_cam0_depth.R - b.T_cam0_depth.R).norm() > 1e-3 ||
                               (a.T_cam0_depth.t - b.T_cam0_depth.t).norm() > 1e-3)) {
                *err = "incompatible depth calibration in concat: " + dirs[i];
                return false;
            }
            if (!has_depth_) {
                depth_camera_ = b;
                depth_matches_.resize(img_.size());
                has_depth_ = true;
            }
        }
        img_.insert(img_.end(), sub.img_.begin(), sub.img_.end());
        img1_.insert(img1_.end(), sub.img1_.begin(), sub.img1_.end());
        if (has_depth_) {
            depth_matches_.insert(depth_matches_.end(), sub.depth_matches_.begin(), sub.depth_matches_.end());
            depth_matches_.resize(img_.size());
        }
        for (const auto &s : sub.imu_)
            if (imu_.empty() || s.t > imu_.back().t) imu_.push_back(s);
        for (const auto &o : sub.odom_)
            if (odom_.empty() || o.t > odom_.back().t) odom_.push_back(o);
        gt_.insert(gt_.end(), sub.gt_.begin(), sub.gt_.end());
        name_ += "+" + sub.name_;
    }
    gap_pending_ = pt.gap_t >= 0.0;
    ii_ = ki_ = k1_ = oi_ = 0;
    return true;
}

bool Sequence::open_single(const std::string &dir, const Perturb &pt, std::string *err)
{
    imu_.clear();
    img1_.clear();
    std::string d = dir;
    while (!d.empty() && d.back() == '/') d.pop_back();
    name_ = d.substr(d.find_last_of('/') + 1);
    double calib_td = NAN;
    if (exists(d + "/calib.yaml")) {
        // calib.yaml: OpenLORIS (vio_test openloris_to_asl.py) or CID-SIMS (tools/cidsims_to_asl.py,
        // marked "dataset: cidsims", camera-IMU offset "imu_td:" from the Kalibr timeshift) or UZH-FPV
        // (tools/uzhfpv_to_asl.py, "dataset: uzhfpv")
        const std::string all = read_all(d + "/calib.yaml");
        kind_ = all.find("\ndataset: cidsims") != std::string::npos  ? "cidsims"
                : all.find("\ndataset: uzhfpv") != std::string::npos ? "uzhfpv"
                                                                       : "openloris";
        const auto td = nums_after(all, "\nimu_td:", 1, 0, all.size());
        if (!td.empty()) calib_td = td[0];
        if (!read_openloris_cam(d + "/calib.yaml", 0, &cam_[0])) {
            *err = "cannot read cam0 from " + d + "/calib.yaml";
            return false;
        }
        has_cam1_ = read_openloris_cam(d + "/calib.yaml", 1, &cam_[1]);
        const auto tbi = nums_after(all, "T_base_imu:", 16, 0, all.size());
        if (tbi.size() == 16) {
            for (int k = 0; k < 16; k++) T_base_imu_[k] = tbi[k];
        } else if (kind_ == "cidsims") {
            // CID-SIMS high-camera T_CHtoW * T_ItoC (orthonormalized, verified against gt_imu.csv);
            // t.z includes wheel_r = 0.06 m (calibration.yaml) so T_base_imu.t.z is height above floor (0.265 m).
            static const double kCidTbi[16] = {0.012429177, 0.049496787, 0.998696943, 0.263491564,
                                               -0.998600555, 0.051960121, 0.009852763, 0.026669878,
                                               -0.051404734, -0.997421783, 0.050073341, 0.264901557,
                                               0.0, 0.0, 0.0, 1.0};
            for (int k = 0; k < 16; k++) T_base_imu_[k] = kCidTbi[k];
        }
        gt_ = read_gt_csv(d + "/gt_imu.csv");
    } else {
        kind_ = "euroc";
        if (!read_euroc_cam(d + "/mav0/cam0/sensor.yaml", &cam_[0])) {
            *err = "cannot read " + d + "/mav0/cam0/sensor.yaml";
            return false;
        }
        has_cam1_ = read_euroc_cam(d + "/mav0/cam1/sensor.yaml", &cam_[1]);
        gt_ = read_gt_csv(d + "/gt_openvins.csv");
    }
    img_ = read_images(d + "/mav0/cam0");
    if (has_cam1_) img1_ = read_images(d + "/mav0/cam1");
    // camera-IMU offset: OpenLORIS t265 image stamps are 7.1 ms early against the IMU (median of
    // 10 sequences with correlation >= 0.83, tools/td_check.py, results/M3/td_check.md); EuRoC 0 (+-3 ms)
    // CID-SIMS: calib.yaml imu_td (Kalibr timeshift_CtoI, -9.8 ms)
    imu_td_ = !std::isnan(pt.imu_td) ? pt.imu_td : !std::isnan(calib_td) ? calib_td : kind_ == "openloris" ? 0.0071 : 0.0;
    {
        std::ifstream f(d + "/mav0/imu0/data.csv");
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            auto v = split(line, ',');
            if (v.size() < 7) continue;
            ImuSample s;
            s.t = std::atof(v[0].c_str()) * 1e-9 - imu_td_;
            for (int a = 0; a < 3; a++) {
                s.gyr[a] = std::atof(v[1 + a].c_str());
                s.acc[a] = std::atof(v[4 + a].c_str());
            }
            imu_.push_back(s);
        }
    }
    odom_.clear();
    has_odom_ = false;
    if (exists(d + "/mav0/odom0/data.csv")) {
        std::ifstream f(d + "/mav0/odom0/data.csv");
        std::string line;
        while (std::getline(f, line)) {
            if (line.empty() || line[0] == '#') continue;
            auto v = split(line, ',');
            if (v.size() < 14) continue;
            OdomSample o;
            o.t = std::atof(v[0].c_str()) * 1e-9;
            o.vx = std::atof(v[8].c_str());
            o.wz = std::atof(v[13].c_str());
            if (odom_.empty() || o.t > odom_.back().t) odom_.push_back(o);
        }
        has_odom_ = !odom_.empty();
    }
    if (img_.empty() || imu_.size() < 2) {
        *err = "no images or IMU in " + d;
        return false;
    }
    imu_rate_ = (imu_.size() - 1) / (imu_.back().t - imu_.front().t);

    const double first_t = img_.front().first;
    const double t0 = first_t + pt.start_offset;
    std::mt19937 rng(pt.drop_seed);
    std::uniform_real_distribution<double> U(0.0, 1.0);
    const double g0 = first_t + pt.gap_t, g1 = g0 + pt.gap_d;
    blackouts_.clear();
    for (const auto &b : pt.blackouts) {
        if (b.first >= 0.0 && b.second > 0.0) blackouts_.push_back({first_t + b.first, first_t + b.first + b.second});
    }
    auto in_gap = [&](double t) { return pt.gap_t >= 0.0 && t >= g0 && t < g1; };
    std::vector<std::pair<double, std::string>> keep;
    for (auto &x : img_) {
        if (x.first < t0 || in_gap(x.first)) continue;
        if (pt.drop_prob > 0.0 && U(rng) < pt.drop_prob) continue;
        keep.push_back(x);
    }
    img_.swap(keep);
    std::vector<ImuSample> ik;
    for (auto &s : imu_)
        if (s.t >= t0 - 1.0 && !in_gap(s.t)) ik.push_back(s);
    imu_.swap(ik);
    std::vector<OdomSample> ok;
    for (auto &o : odom_)
        if (o.t >= t0 - 1.0 && !in_gap(o.t)) ok.push_back(o);
    odom_.swap(ok);
    gap_pending_ = pt.gap_t >= 0.0;
    ii_ = ki_ = k1_ = oi_ = 0;
    if (img_.empty()) {
        *err = "no images left after perturbation";
        return false;
    }
    return read_depth(d + "/mav0/depth0", pt, first_t, err);
}

bool Sequence::read_depth(const std::string &dir, const Perturb &pt, double first_t, std::string *err)
{
    has_depth_ = false;
    depth_matches_.clear();
    if (!pt.depth.enable || !exists(dir + "/data.csv")) return true;
    auto images = read_images(dir);
    if (images.empty()) return true;
    if (!read_depth_camera(dir + "/sensor.yaml", cam_[0], &depth_camera_)) {
        *err = "invalid depth calibration: " + dir + "/sensor.yaml";
        return false;
    }
    has_depth_ = true;
    const double period = pt.depth.rate_hz > 0 ? 1.0 / pt.depth.rate_hz : 0.0;
    const double gap_start = first_t + pt.gap_t, gap_end = gap_start + pt.gap_d;
    const auto omitted = [&](double t) {
        if (pt.gap_t >= 0 && t >= gap_start && t < gap_end) return true;
        for (const auto &b : pt.depth.blackouts)
            if (t >= first_t + b.first && t < first_t + b.first + b.second) return true;
        return false;
    };
    std::sort(images.begin(), images.end());
    double last_kept = -std::numeric_limits<double>::infinity();
    size_t kept = 0;
    for (auto &image : images) {
        image.first += pt.depth.time_offset_s;
        if (omitted(image.first) || image.first <= last_kept || image.first - last_kept + 1e-6 < period) continue;
        last_kept = image.first;
        if (&image != &images[kept]) images[kept] = std::move(image);
        kept++;
    }
    images.resize(kept);
    depth_matches_.resize(img_.size());
    if (images.empty()) return true;
    const auto nearest = [](const auto &index, size_t i, double t) {
        while (i + 1 < index.size() && std::abs(index[i + 1].first - t) < std::abs(index[i].first - t)) i++;
        return i;
    };
    // For a rate-limited stream, assign each measurement to its closest camera frame once.
    if (period > 0) {
        size_t cam = 0;
        for (const auto &image : images) {
            cam = nearest(img_, cam, image.first);
            const double t = img_[cam].first, dt = std::abs(image.first - t);
            auto &match = depth_matches_[cam];
            if (!omitted(t) && dt <= pt.depth.max_dt_s + 1e-6 &&
                (match.path.empty() || dt < std::abs(match.t - t))) match = {image.second, image.first};
        }
    } else {
        size_t depth = 0;
        for (size_t cam = 0; cam < img_.size(); cam++) {
            const double t = img_[cam].first;
            depth = nearest(images, depth, t);
            if (!omitted(t) && std::abs(images[depth].first - t) <= pt.depth.max_dt_s + 1e-6)
                depth_matches_[cam] = {images[depth].second, images[depth].first};
        }
    }
    return true;
}

bool Sequence::next(InputFrame *f)
{
    if (ki_ >= img_.size()) return false;
    f->t = img_[ki_].first;
    f->path = img_[ki_].second;
    f->path1.clear();
    while (k1_ < img1_.size() && img1_[k1_].first < f->t - 1e-3) k1_++;
    if (k1_ < img1_.size() && std::fabs(img1_[k1_].first - f->t) <= 1e-3) f->path1 = img1_[k1_].second;
    f->imu.clear();
    while (ii_ < imu_.size() && imu_[ii_].t <= f->t) f->imu.push_back(imu_[ii_++]);
    f->odom.clear();
    while (oi_ < odom_.size() && odom_[oi_].t <= f->t) f->odom.push_back(odom_[oi_++]);
    f->after_gap = false;
    if (gap_pending_ && ki_ > 0 && f->t - img_[ki_ - 1].first > 0.5) {
        f->after_gap = true;
        gap_pending_ = false;
    }
    f->blackout = false;
    for (const auto &b : blackouts_) {
        if (f->t >= b.first && f->t < b.second) {
            f->blackout = true;
            break;
        }
    }
    f->depth_path.clear();
    f->depth_t = -1;
    f->depth_imu.clear();
    if (has_depth_ && !f->blackout) {
        const DepthMatch &match = depth_matches_[ki_];
        f->depth_path = match.path;
        if (!match.path.empty()) {
            f->depth_t = match.t;
            if (std::abs(match.t - f->t) > 0.001) {
                auto first = std::lower_bound(imu_.begin(), imu_.end(), std::min(match.t, f->t),
                                              [](const ImuSample &s, double t) { return s.t < t; });
                if (first != imu_.begin()) --first;
                auto last = std::lower_bound(first, imu_.end(), std::max(match.t, f->t),
                                             [](const ImuSample &s, double t) { return s.t < t; });
                if (last != imu_.end()) ++last;
                f->depth_imu.assign(first, last);
            }
        }
    }
    ki_++;
    return true;
}

bool Sequence::gt_at(double t, GtPose *out, double max_gap) const
{
    if (gt_.size() < 2 || t < gt_.front().t || t > gt_.back().t) return false;
    auto it = std::lower_bound(gt_.begin(), gt_.end(), t, [](const GtPose &p, double x) { return p.t < x; });
    if (it == gt_.begin()) it++;
    const GtPose &b = *it, &a = *(it - 1);
    if (b.t - a.t > max_gap) return false;
    const double s = (t - a.t) / (b.t - a.t);
    out->t = t;
    for (int i = 0; i < 3; i++) {
        out->p[i] = a.p[i] + s * (b.p[i] - a.p[i]);
        out->v[i] = a.v[i] + s * (b.v[i] - a.v[i]);
        out->bg[i] = a.bg[i] + s * (b.bg[i] - a.bg[i]);
        out->ba[i] = a.ba[i] + s * (b.ba[i] - a.ba[i]);
    }
    slerp(a.q, b.q, s, out->q);
    return true;
}

}  // namespace ls
