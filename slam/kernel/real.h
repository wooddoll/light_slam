// M7 own kernels: scalar types and math helpers.
//
// Kernels are templates on the scalar T and are instantiated for
//   float   the DSP target (dev_plan 1.2: float32)
//   double  reference (same code, to separate float32 effects from algorithm differences)
//   cfloat  float wrapper that counts every arithmetic operation into the current phase
//           (opcount.h), so the counts follow the code exactly.
// Idea and cfloat layout from vio_test core/include/vio/real.h (commit 7c6288e, own code);
// here cfloat is always compiled (selected at run time with kernel.opcount=1) instead of a
// build flag. Loads / stores are not counted. No Eigen / Ceres / OpenCV in kernel code.
#ifndef LIGHT_SLAM_KERNEL_REAL_H
#define LIGHT_SLAM_KERNEL_REAL_H

#include <cmath>

#include "kernel/opcount.h"

namespace ls {
namespace kern {

struct cfloat {
    float v;
    cfloat() = default;
    constexpr cfloat(double x) : v(static_cast<float>(x)) {}  // NOLINT: implicit (literals, loads)
    cfloat &operator+=(cfloat o) { opc_add(); v += o.v; return *this; }
    cfloat &operator-=(cfloat o) { opc_add(); v -= o.v; return *this; }
    cfloat &operator*=(cfloat o) { opc_mul(); v *= o.v; return *this; }
    cfloat &operator/=(cfloat o) { opc_div(); v /= o.v; return *this; }
};
inline cfloat operator+(cfloat a, cfloat b) { opc_add(); return cfloat(a.v + b.v); }
inline cfloat operator-(cfloat a, cfloat b) { opc_add(); return cfloat(a.v - b.v); }
inline cfloat operator*(cfloat a, cfloat b) { opc_mul(); return cfloat(a.v * b.v); }
inline cfloat operator/(cfloat a, cfloat b) { opc_div(); return cfloat(a.v / b.v); }
inline cfloat operator-(cfloat a) { return cfloat(-a.v); }  // sign flip: free
inline bool operator<(cfloat a, cfloat b) { opc_other(); return a.v < b.v; }
inline bool operator>(cfloat a, cfloat b) { opc_other(); return a.v > b.v; }
inline bool operator<=(cfloat a, cfloat b) { opc_other(); return a.v <= b.v; }
inline bool operator>=(cfloat a, cfloat b) { opc_other(); return a.v >= b.v; }
inline cfloat vsqrt(cfloat a) { opc_sqrt(); return cfloat(std::sqrt(a.v)); }
inline cfloat vsin(cfloat a) { opc_other(); return cfloat(std::sin(a.v)); }
inline cfloat vcos(cfloat a) { opc_other(); return cfloat(std::cos(a.v)); }
inline cfloat vabs(cfloat a) { opc_other(); return cfloat(std::fabs(a.v)); }
inline cfloat vatan2(cfloat y, cfloat x) { opc_other(); return cfloat(std::atan2(y.v, x.v)); }
inline cfloat vmax(cfloat a, cfloat b) { opc_other(); return a.v > b.v ? a : b; }
inline cfloat vmin(cfloat a, cfloat b) { opc_other(); return a.v < b.v ? a : b; }
inline bool is_finite(cfloat a) { opc_other(); return std::isfinite(a.v); }
inline double to_d(cfloat a) { return a.v; }

inline float vsqrt(float a) { return std::sqrt(a); }
inline float vsin(float a) { return std::sin(a); }
inline float vcos(float a) { return std::cos(a); }
inline float vabs(float a) { return std::fabs(a); }
inline float vatan2(float y, float x) { return std::atan2(y, x); }
inline float vmax(float a, float b) { return a > b ? a : b; }
inline float vmin(float a, float b) { return a < b ? a : b; }
inline bool is_finite(float a) { return std::isfinite(a); }
inline double to_d(float a) { return a; }

inline double vsqrt(double a) { return std::sqrt(a); }
inline double vsin(double a) { return std::sin(a); }
inline double vcos(double a) { return std::cos(a); }
inline double vabs(double a) { return std::fabs(a); }
inline double vatan2(double y, double x) { return std::atan2(y, x); }
inline double vmax(double a, double b) { return a > b ? a : b; }
inline double vmin(double a, double b) { return a < b ? a : b; }
inline bool is_finite(double a) { return std::isfinite(a); }
inline double to_d(double a) { return a; }

// storage type of a compute type (buffers of cfloat are plain float in memory size)
template <class T> struct Store { using type = T; };

}  // namespace kern
}  // namespace ls
#endif
