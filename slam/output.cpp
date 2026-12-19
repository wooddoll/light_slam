#include "output.h"

#include <algorithm>
#include <cstdarg>
#include <sys/stat.h>

namespace ls {

namespace {
thread_local bool g_out_bg_thread = false;
}

void Output::set_bg_thread(bool on) { g_out_bg_thread = on; }

Output::~Output() { close(); }

bool Output::open(const std::string &dir, std::string *err)
{
    dir_ = dir;
    for (size_t p = 1; p <= dir.size(); p++)
        if (p == dir.size() || dir[p] == '/') ::mkdir(dir.substr(0, p).c_str(), 0755);
    traj_ = std::fopen((dir + "/traj.txt").c_str(), "w");
    mo_ = std::fopen((dir + "/map_odom.txt").c_str(), "w");
    ev_ = std::fopen((dir + "/events.log").c_str(), "w");
    tm_ = std::fopen((dir + "/timing.csv").c_str(), "w");
    if (!traj_ || !mo_ || !ev_ || !tm_) {
        *err = "cannot write into " + dir;
        return false;
    }
    return true;
}

void Output::write_run_info(const std::string &text)
{
    if (std::FILE *f = std::fopen((dir_ + "/run.txt").c_str(), "w")) {
        std::fputs(text.c_str(), f);
        std::fclose(f);
    }
}

void Output::pose(double t, const double q[4], const double p[3])
{
    std::fprintf(traj_, "%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", t, p[0], p[1], p[2], q[1], q[2], q[3], q[0]);
}

void Output::kf_pose(double t, const double q[4], const double p[3])
{
    kf_.push_back({t, {q[0], q[1], q[2], q[3]}, {p[0], p[1], p[2]}});
}

void Output::map_odom(double t, const double xyz[3], double yaw)
{
    std::lock_guard<std::mutex> lk(mtx_);
    std::fprintf(mo_, "%.9f %.6f %.6f %.6f %.9f\n", t, xyz[0], xyz[1], xyz[2], yaw);
}

void Output::event(const char *fmt, ...)
{
    std::lock_guard<std::mutex> lk(mtx_);
    va_list a, b;
    va_start(a, fmt);
    va_copy(b, a);
    std::vfprintf(ev_, fmt, a);
    std::vfprintf(stderr, fmt, b);
    va_end(b);
    va_end(a);
}

void Output::reset(double t, const std::string &reason) { event("reset at %.9f (%s)\n", t, reason.c_str()); }

void Output::declare_columns(const std::vector<std::string> &cols)
{
    cols_ = cols;
    col_idx_.clear();
    for (size_t i = 0; i < cols_.size(); i++) col_idx_[cols_[i]] = i;
    std::fprintf(tm_, "t,is_kf");
    for (auto &c : cols_) std::fprintf(tm_, ",%s", c.c_str());
    std::fprintf(tm_, "\n");
}

void Output::begin_frame(double t, bool is_kf)
{
    row_t_ = t;
    row_kf_ = is_kf;
    row_.assign(cols_.size(), 0.0);
    in_row_ = true;
}

void Output::value(const std::string &col, double v)
{
    if (g_out_bg_thread || !in_row_) return;
    auto it = col_idx_.find(col);
    if (it == col_idx_.end()) {
        std::fprintf(stderr, "output: undeclared timing column '%s'\n", col.c_str());
        return;
    }
    row_[it->second] += v;
}

double Output::last_value(const std::string &col) const
{
    auto it = col_idx_.find(col);
    if (it == col_idx_.end() || it->second >= row_.size()) return 0.0;
    return row_[it->second];
}

void Output::end_frame()
{
    if (!in_row_) return;
    std::fprintf(tm_, "%.9f,%d", row_t_, row_kf_ ? 1 : 0);
    for (double v : row_) std::fprintf(tm_, ",%.4g", v);
    std::fprintf(tm_, "\n");
    in_row_ = false;
}

std::FILE *Output::aux(const std::string &name)
{
    if (dir_.empty()) return nullptr;
    auto it = aux_.find(name);
    if (it != aux_.end()) return it->second;
    std::FILE *f = std::fopen((dir_ + "/" + name).c_str(), "w");
    aux_[name] = f;
    return f;
}

void Output::close()
{
    for (auto &a : aux_)
        if (a.second) std::fclose(a.second);
    aux_.clear();
    if (!dir_.empty() && !kf_.empty()) {
        std::sort(kf_.begin(), kf_.end(), [](const KfLine &a, const KfLine &b) { return a.t < b.t; });
        if (std::FILE *f = std::fopen((dir_ + "/kf_traj.txt").c_str(), "w")) {
            for (auto &k : kf_)
                std::fprintf(f, "%.9f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n", k.t, k.p[0], k.p[1], k.p[2], k.q[1], k.q[2], k.q[3], k.q[0]);
            std::fclose(f);
        }
        kf_.clear();
    }
    for (std::FILE **f : {&traj_, &mo_, &ev_, &tm_})
        if (*f) std::fclose(*f), *f = nullptr;
}

}  // namespace ls
