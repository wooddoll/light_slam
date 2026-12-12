// M7 per-phase operation counters (dev_plan 1.2 "계측": phase별 연산 수).
// Counting happens only in kernels instantiated with kern::cfloat (real.h); the float /
// double instantiations do not touch the table. Layout follows vio_test
// core/include/vio/opcount.h (commit 7c6288e, own code), reduced to the light_slam phases.
#ifndef LIGHT_SLAM_KERNEL_OPCOUNT_H
#define LIGHT_SLAM_KERNEL_OPCOUNT_H

namespace ls {
namespace kern {

enum Phase {
    PH_NONE = 0,
    PH_POSE_ONLY,      // pose-only: residuals, Jacobians, normal equations, 6x6 solve
    PH_BA_LINEARIZE,   // local BA: visual residuals + Jacobians (incl. robust weights)
    PH_BA_SCHUR,       // accumulation into the reduced camera system (point elimination)
    PH_BA_SOLVE,       // dense LDL^T of the reduced system
    PH_BA_BACKSUB,     // point back-substitution and state updates
    PH_BA_EVAL,        // cost of a candidate step
    PH_BA_IMU,         // IMU / ZUPT / wheel factors: residual, Jacobian, accumulation, cost
    PH_KLT_PYR,        // M7-6: image pyramid downsample
    PH_KLT_TRACK,      // M7-6: IC-LK forward/backward tracking
    PH_FEAT_DETECT,    // M7-7: active-octave resize + Shi-Tomasi + NMS
    PH_FEAT_DESC,      // M7-7: separable 5x5 Gaussian + upright 256-bit BRIEF
    PH_COUNT
};

struct OpCount {
    unsigned long long mul = 0, add = 0, div = 0, sqrt = 0, other = 0;  // other: compare, abs, sin/cos, atan2
    unsigned long long total() const { return mul + add + div + sqrt + other; }
};

extern int g_phase;
extern OpCount g_ops[PH_COUNT];

inline void opc_mul() { g_ops[g_phase].mul++; }
inline void opc_add() { g_ops[g_phase].add++; }
inline void opc_div() { g_ops[g_phase].div++; }
inline void opc_sqrt() { g_ops[g_phase].sqrt++; }
inline void opc_other() { g_ops[g_phase].other++; }

void opcount_reset();
const char *phase_name(int p);

struct PhaseScope {
    explicit PhaseScope(Phase p) : prev_(g_phase) { g_phase = p; }
    ~PhaseScope() { g_phase = prev_; }
    PhaseScope(const PhaseScope &) = delete;
    PhaseScope &operator=(const PhaseScope &) = delete;

private:
    int prev_;
};

}  // namespace kern
}  // namespace ls
#endif
