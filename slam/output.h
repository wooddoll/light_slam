// Run directory outputs (dev_plan M0). One directory per (configuration, sequence, perturbation):
//
//   run.txt       commit, command line, sequence, perturbation, effective configuration
//   traj.txt      causal `odom` output, TUM (t px py pz qx qy qz qw), body (IMU) pose in world;
//                 one line per frame the system reports a pose for. Main input of tools/eval.py
//   kf_traj.txt   final keyframe trajectory after all optimization (non-causal), TUM
//   map_odom.txt  map -> odom correction (t x y z yaw_rad) whenever it changes (loop / reloc, M4)
//   events.log    one line per event; a reset is "reset at <t> (<reason>)" and cuts the
//                 trajectory for evaluation (vio_test baselines use "failure detected at <t>")
//   timing.csv    one row per frame: t, is_kf, then the declared phase times (ms) and problem
//                 sizes; columns are fixed by declare_columns() before the first frame
//   points.csv    optional (diag.points 1): new map points and their final observations, for
//                 GT depth checks (tools/depth_check.py)
#ifndef LIGHT_SLAM_OUTPUT_H
#define LIGHT_SLAM_OUTPUT_H

#include <chrono>
#include <cstdio>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace ls {

class Output {
public:
    ~Output();
    bool open(const std::string &dir, std::string *err);
    void write_run_info(const std::string &text);

    void pose(double t, const double q_wb[4], const double p[3]);     // q: w x y z
    void kf_pose(double t, const double q_wb[4], const double p[3]);  // buffered until close
    void map_odom(double t, const double xyz[3], double yaw);
    void event(const char *fmt, ...) __attribute__((format(printf, 2, 3)));  // also to stderr
    void reset(double t, const std::string &reason);

    void declare_columns(const std::vector<std::string> &cols);
    void begin_frame(double t, bool is_kf);
    void value(const std::string &col, double v);  // added to the current row (sums repeats)
    double last_value(const std::string &col) const;
    void end_frame();
    static void set_bg_thread(bool on);  // suppresses value() from async backend thread

    // extra diagnosis file in the run directory, opened on first use (nullptr without a directory)
    std::FILE *aux(const std::string &name);

    void close();

private:
    std::map<std::string, std::FILE *> aux_;
    std::string dir_;
    std::FILE *traj_ = nullptr, *mo_ = nullptr, *ev_ = nullptr, *tm_ = nullptr;
    std::vector<std::string> cols_;
    std::map<std::string, size_t> col_idx_;
    std::vector<double> row_;
    double row_t_ = 0;
    bool row_kf_ = false, in_row_ = false;
    struct KfLine {
        double t, q[4], p[3];
    };
    std::vector<KfLine> kf_;
    std::mutex mtx_;
};

// Scoped phase timer: adds the elapsed ms to column `col` of the current timing row.
class PhaseTimer {
public:
    PhaseTimer(Output *o, const char *col) : o_(o), col_(col), t0_(std::chrono::steady_clock::now()) {}
    ~PhaseTimer()
    {
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_).count();
        if (o_) o_->value(col_, ms);
    }

private:
    Output *o_;
    const char *col_;
    std::chrono::steady_clock::time_point t0_;
};

}  // namespace ls
#endif
