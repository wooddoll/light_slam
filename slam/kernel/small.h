// M7 own kernels: small dense helpers on plain arrays (row-major 3x3), SO(3) and LDL^T.
// SO(3) coefficient forms and the LDL^T factor / solve are copied from vio_test
// core/include/vio/imu_impl.h (so3_*) and core/include/vio/kernels.h (ldlt_*), commit 7c6288e
// (own code), templated on the compute type T (real.h).
#ifndef LIGHT_SLAM_KERNEL_SMALL_H
#define LIGHT_SLAM_KERNEL_SMALL_H

#include "kernel/real.h"

namespace ls {
namespace kern {

template <class T>
inline void skew(const T *w, T *M)
{
    M[0] = T(0.0); M[1] = -w[2]; M[2] = w[1];
    M[3] = w[2]; M[4] = T(0.0); M[5] = -w[0];
    M[6] = -w[1]; M[7] = w[0]; M[8] = T(0.0);
}
template <class T>
inline void mm(const T *A, const T *B, T *C)  // C = A B
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
}
template <class T>
inline void mtm(const T *A, const T *B, T *C)  // C = A^T B
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) C[3 * i + j] = A[i] * B[j] + A[3 + i] * B[3 + j] + A[6 + i] * B[6 + j];
}
template <class T>
inline void mmt(const T *A, const T *B, T *C)  // C = A B^T
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) C[3 * i + j] = A[3 * i] * B[3 * j] + A[3 * i + 1] * B[3 * j + 1] + A[3 * i + 2] * B[3 * j + 2];
}
template <class T>
inline void mv(const T *A, const T *x, T *y)  // y = A x
{
    for (int i = 0; i < 3; i++) y[i] = A[3 * i] * x[0] + A[3 * i + 1] * x[1] + A[3 * i + 2] * x[2];
}
template <class T>
inline void mtv(const T *A, const T *x, T *y)  // y = A^T x
{
    for (int i = 0; i < 3; i++) y[i] = A[i] * x[0] + A[3 + i] * x[1] + A[6 + i] * x[2];
}

// Exp(w) = I + a[w] + b[w]^2, Jr = I - b[w] + c[w]^2, Jr^-1 = I + [w]/2 + d[w]^2
template <class T>
inline void so3_coeffs(const T *w, T &a, T &b, T &c, T &d)
{
    const T t2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
    if (t2 < T(1e-4)) {
        a = T(1.0) - t2 * T(1.0 / 6.0);
        b = T(0.5) - t2 * T(1.0 / 24.0);
        c = T(1.0 / 6.0) - t2 * T(1.0 / 120.0);
        d = T(1.0 / 12.0) + t2 * T(1.0 / 720.0);
        return;
    }
    const T t = vsqrt(t2);
    const T s = vsin(t), co = vcos(t), sh = vsin(T(0.5) * t);
    a = s / t;
    b = T(2.0) * sh * sh / t2;
    c = (t - s) / (t2 * t);
    d = T(1.0) / t2 - (T(1.0) + co) / (T(2.0) * t * s);
}
template <class T>
inline void so3_poly(const T *w, T p, T q, T *M)  // M = I + p[w] + q[w]^2
{
    T W[9], W2[9];
    skew(w, W);
    mm(W, W, W2);
    for (int i = 0; i < 9; i++) M[i] = T((i % 4 == 0) ? 1.0 : 0.0) + p * W[i] + q * W2[i];
}
template <class T>
inline void so3_exp(const T *w, T *R)
{
    T a, b, c, d;
    so3_coeffs(w, a, b, c, d);
    so3_poly(w, a, b, R);
}
template <class T>
inline void so3_jr(const T *w, T *J)
{
    T a, b, c, d;
    so3_coeffs(w, a, b, c, d);
    so3_poly(w, -b, c, J);
}
template <class T>
inline void so3_jr_inv(const T *w, T *J)
{
    T a, b, c, d;
    so3_coeffs(w, a, b, c, d);
    so3_poly(w, T(0.5), d, J);
}
// away from pi (residuals near identity)
template <class T>
inline void so3_log(const T *R, T *w)
{
    const T v[3] = {T(0.5) * (R[7] - R[5]), T(0.5) * (R[2] - R[6]), T(0.5) * (R[3] - R[1])};
    const T s2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    const T co = T(0.5) * (R[0] + R[4] + R[8] - T(1.0));
    T k = T(1.0) + s2 * T(1.0 / 6.0);
    if (s2 >= T(1e-4)) {
        const T s = vsqrt(s2);
        k = vatan2(s, co) / s;
    }
    for (int i = 0; i < 3; i++) w[i] = k * v[i];
}

// R <- R Exp(w), then one Gram-Schmidt pass on the rows (dev_plan 1.2: re-orthonormalize
// after updates; vio_test TODO noted the drift without it)
template <class T>
inline void rotate_right(T *R, const T *w)
{
    T E[9], Rn[9];
    so3_exp(w, E);
    mm(R, E, Rn);
    // rows r0, r1 orthonormal, r2 = r0 x r1
    T *r0 = Rn, *r1 = Rn + 3, *r2 = Rn + 6;
    T n0 = T(1.0) / vsqrt(r0[0] * r0[0] + r0[1] * r0[1] + r0[2] * r0[2]);
    for (int i = 0; i < 3; i++) r0[i] = r0[i] * n0;
    const T d = r0[0] * r1[0] + r0[1] * r1[1] + r0[2] * r1[2];
    for (int i = 0; i < 3; i++) r1[i] = r1[i] - d * r0[i];
    T n1 = T(1.0) / vsqrt(r1[0] * r1[0] + r1[1] * r1[1] + r1[2] * r1[2]);
    for (int i = 0; i < 3; i++) r1[i] = r1[i] * n1;
    r2[0] = r0[1] * r1[2] - r0[2] * r1[1];
    r2[1] = r0[2] * r1[0] - r0[0] * r1[2];
    r2[2] = r0[0] * r1[1] - r0[1] * r1[0];
    for (int i = 0; i < 9; i++) R[i] = Rn[i];
}

// In-place LDL^T of a symmetric n x n matrix (upper triangle filled). On return the strict
// lower triangle holds L, inv_d[j] = 1 / D_j. tmp: n scratch. Returns 0, or -1 on a
// non-positive / non-finite pivot.
template <class T>
inline int ldlt_factor(int n, T *A, T *inv_d, T *tmp, T *d)
{
    for (int i = 0; i < n; i++)
        for (int j = 0; j < i; j++) A[i * n + j] = A[j * n + i];
    for (int j = 0; j < n; j++) {
        T dj = A[j * n + j];
        for (int k = 0; k < j; k++) {
            const T ljk = A[j * n + k];
            const T t = ljk * d[k];
            tmp[k] = t;
            dj -= ljk * t;
        }
        if (!(dj > T(0.0)) || !is_finite(dj)) return -1;
        const T id = T(1.0) / dj;
        d[j] = dj;
        inv_d[j] = id;
        for (int i = j + 1; i < n; i++) {
            T s = A[i * n + j];
            for (int k = 0; k < j; k++) s -= A[i * n + k] * tmp[k];
            A[i * n + j] = s * id;
        }
    }
    return 0;
}
template <class T>
inline void ldlt_solve(int n, const T *A, const T *inv_d, T *b)
{
    for (int i = 0; i < n; i++) {
        T s = b[i];
        for (int k = 0; k < i; k++) s -= A[i * n + k] * b[k];
        b[i] = s;
    }
    for (int i = 0; i < n; i++) b[i] = b[i] * inv_d[i];
    for (int i = n - 1; i >= 0; i--) {
        T s = b[i];
        for (int k = i + 1; k < n; k++) s -= A[k * n + i] * b[k];
        b[i] = s;
    }
}

// Envelope-restricted LDL^T (from vio_test core/include/vio/kernels.h, commit 7c6288e):
// env[i] <= i is the first nonzero column in row i of symmetric A (upper triangle filled).
// Identical math to ldlt_factor/ldlt_solve while skipping leading zeros outside the skyline.
template <class T>
inline int ldlt_factor_env(int n, T *A, const int *env, T *inv_d, T *tmp, T *d)
{
    for (int i = 0; i < n; i++)
        for (int j = env[i]; j < i; j++) A[i * n + j] = A[j * n + i];
    for (int j = 0; j < n; j++) {
        T dj = A[j * n + j];
        const int ej = env[j];
        for (int k = ej; k < j; k++) {
            const T ljk = A[j * n + k];
            const T t = ljk * d[k];
            tmp[k] = t;
            dj -= ljk * t;
        }
        if (!(dj > T(0.0)) || !is_finite(dj)) return -1;
        const T id = T(1.0) / dj;
        d[j] = dj;
        inv_d[j] = id;
        for (int i = j + 1; i < n; i++) {
            const int ei = env[i];
            if (j < ei) continue;
            T s = A[i * n + j];
            const int k0 = ei > ej ? ei : ej;
            for (int k = k0; k < j; k++) s -= A[i * n + k] * tmp[k];
            A[i * n + j] = s * id;
        }
    }
    return 0;
}
template <class T>
inline void ldlt_solve_env(int n, const T *A, const int *env, const T *inv_d, T *b)
{
    for (int i = 0; i < n; i++) {
        T s = b[i];
        for (int k = env[i]; k < i; k++) s -= A[i * n + k] * b[k];
        b[i] = s;
    }
    for (int i = 0; i < n; i++) b[i] = b[i] * inv_d[i];
    for (int i = n - 1; i >= 0; i--) {
        T s = b[i];
        for (int k = i + 1; k < n; k++)
            if (i >= env[k]) s -= A[k * n + i] * b[k];
        b[i] = s;
    }
}

// Packed lower-triangle (row-major: idx(i, j) = i*(i+1)/2 + j for 0 <= j <= i) envelope LDL^T.
// Uses N*(N+1)/2 elements instead of N*N (halves S memory for 256 KB DSP IDM).
inline size_t pack_idx(int i, int j) { return (size_t)i * (size_t)(i + 1) / 2 + (size_t)j; }

template <class T>
inline int ldlt_factor_env_packed(int n, T *A, const int *env, T *inv_d, T *tmp, T *d)
{
    for (int j = 0; j < n; j++) {
        const size_t rj = (size_t)j * (size_t)(j + 1) / 2;
        T dj = A[rj + j];
        const int ej = env[j];
        for (int k = ej; k < j; k++) {
            const T ljk = A[rj + k];
            const T t = ljk * d[k];
            tmp[k] = t;
            dj -= ljk * t;
        }
        if (!(dj > T(0.0)) || !is_finite(dj)) return -1;
        const T id = T(1.0) / dj;
        d[j] = dj;
        inv_d[j] = id;
        for (int i = j + 1; i < n; i++) {
            const int ei = env[i];
            if (j < ei) continue;
            const size_t ri = (size_t)i * (size_t)(i + 1) / 2;
            T s = A[ri + j];
            const int k0 = ei > ej ? ei : ej;
            for (int k = k0; k < j; k++) s -= A[ri + k] * tmp[k];
            A[ri + j] = s * id;
        }
    }
    return 0;
}
template <class T>
inline void ldlt_solve_env_packed(int n, const T *A, const int *env, const T *inv_d, T *b)
{
    for (int i = 0; i < n; i++) {
        const size_t ri = (size_t)i * (size_t)(i + 1) / 2;
        T s = b[i];
        for (int k = env[i]; k < i; k++) s -= A[ri + k] * b[k];
        b[i] = s;
    }
    for (int i = 0; i < n; i++) b[i] = b[i] * inv_d[i];
    for (int i = n - 1; i >= 0; i--) {
        T s = b[i];
        for (int k = i + 1; k < n; k++)
            if (i >= env[k]) s -= A[(size_t)k * (size_t)(k + 1) / 2 + i] * b[k];
        b[i] = s;
    }
}

// symmetric 3x3 inverse via cofactors; false if not positive definite
template <class T>
inline bool inv3_spd(const T *A, T *Ai)
{
    const T c00 = A[4] * A[8] - A[5] * A[7], c01 = A[5] * A[6] - A[3] * A[8], c02 = A[3] * A[7] - A[4] * A[6];
    const T det = A[0] * c00 + A[1] * c01 + A[2] * c02;
    if (!(A[0] > T(0.0)) || !(det > T(0.0)) || !is_finite(det)) return false;
    const T id = T(1.0) / det;
    Ai[0] = c00 * id;
    Ai[1] = (A[2] * A[7] - A[1] * A[8]) * id;
    Ai[2] = (A[1] * A[5] - A[2] * A[4]) * id;
    Ai[3] = Ai[1];
    Ai[4] = (A[0] * A[8] - A[2] * A[6]) * id;
    Ai[5] = (A[2] * A[3] - A[0] * A[5]) * id;
    Ai[6] = Ai[2];
    Ai[7] = Ai[5];
    Ai[8] = (A[0] * A[4] - A[1] * A[3]) * id;
    return true;
}

// Huber (Ceres HuberLoss(delta)): cost rho(s) = s (s <= delta^2) else 2 delta sqrt(s) - delta^2;
// IRLS weight on the residual / Jacobian sqrt(rho'(s)). Ceres' Corrector falls back to exactly
// this scaling when rho'' <= 0 (the linear part of Huber), so the linear systems match Ceres.
template <class T>
inline T huber_rho(T s, T delta)
{
    if (!(delta > T(0.0)) || s <= delta * delta) return s;
    return T(2.0) * delta * vsqrt(s) - delta * delta;
}
template <class T>
inline T huber_sqrt_w(T s, T delta)
{
    if (!(delta > T(0.0)) || s <= delta * delta) return T(1.0);
    return vsqrt(delta / vsqrt(s));
}

}  // namespace kern
}  // namespace ls
#endif
