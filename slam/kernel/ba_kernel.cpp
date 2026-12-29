// M7 own Local BA / pose-only kernels. See ba_kernel.h for the model and the solver schedule.
#include "kernel/ba_kernel.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <utility>

#include "kernel/arena.h"
#include "kernel/small.h"

namespace ls {
namespace kern {

KStats &kstats()
{
    static KStats s;
    return s;
}

namespace {

constexpr double kMinDiag = 1e-6, kMaxDiag = 1e32, kMinRelDecrease = 1e-3, kMaxRadius = 1e16, kMinRadius = 1e-32;

// Only touch global g_phase when instantiating cfloat (avoids store/restore overhead and cross-thread race in float/double).
template <class T>
struct BaPhase {
    explicit BaPhase(Phase) {}
};
template <>
struct BaPhase<cfloat> {
    PhaseScope ps;
    explicit BaPhase(Phase p) : ps(p) {}
};

template <class T>
inline void sub6x6_full(T *__restrict__ B, const T *__restrict__ V, const T *__restrict__ W)
{
    const T *v0 = V, *v1 = V + 6, *v2 = V + 12;
    const T *w0 = W, *w1 = W + 6, *w2 = W + 12;
    for (int i = 0; i < 6; i++) {
        const T a0 = v0[i], a1 = v1[i], a2 = v2[i];
        T *row = B + i * 6;
        for (int k = 0; k < 6; k++) row[k] -= a0 * w0[k] + a1 * w1[k] + a2 * w2[k];
    }
}

template <class T>
inline void sub6x6_diag(T *__restrict__ B, const T *__restrict__ V, const T *__restrict__ W)
{
    const T *v0 = V, *v1 = V + 6, *v2 = V + 12;
    const T *w0 = W, *w1 = W + 6, *w2 = W + 12;
    for (int i = 0; i < 6; i++) {
        const T a0 = v0[i], a1 = v1[i], a2 = v2[i];
        T *row = B + i * 6;
        for (int k = 0; k <= i; k++) row[k] -= a0 * w0[k] + a1 * w1[k] + a2 * w2[k];
    }
}

template <class T>
inline T clampd(T x)
{
    if (x < T(kMinDiag)) return T(kMinDiag);
    if (x > T(kMaxDiag)) return T(kMaxDiag);
    return x;
}

// J (m x da, row stride sa) ^T  J (m x db, row stride sb) added into packed lower-triangle L
// (ca >= cb, idx(r, c) = r*(r+1)/2 + c). Also accumulates Hcc diagonal into Dc when ca == cb.
template <class T>
inline void add_jtj_packed(T *L, T *Dc, int m, int ca, int da, const T *Ja, int sa, int cb, int db, const T *Jb, int sb)
{
    if (ca == cb) {
        for (int i = 0; i < da; i++) {
            const size_t ri = (size_t)(ca + i) * (size_t)(ca + i + 1) / 2 + (size_t)cb;
            for (int k = 0; k <= i; k++) {
                T s = T(0.0);
                for (int r = 0; r < m; r++) s += Ja[r * sa + i] * Jb[r * sb + k];
                L[ri + k] += s;
                if (i == k && Dc) Dc[ca + i] += s;
            }
        }
    } else {
        for (int i = 0; i < da; i++) {
            const size_t ri = (size_t)(ca + i) * (size_t)(ca + i + 1) / 2 + (size_t)cb;
            for (int k = 0; k < db; k++) {
                T s = T(0.0);
                for (int r = 0; r < m; r++) s += Ja[r * sa + i] * Jb[r * sb + k];
                L[ri + k] += s;
            }
        }
    }
}

// generic residual with up to 4 parameter blocks (col < 0: constant) into packed lower-triangle (L, Dc, g)
template <class T>
inline void acc_res_packed(T *L, T *Dc, T *g, int m, const T *r, int nb, const int *col, const int *dim, const T *const *J, const int *stride)
{
    for (int a = 0; a < nb; a++) {
        if (col[a] < 0) continue;
        for (int i = 0; i < dim[a]; i++) {
            T s = T(0.0);
            for (int k = 0; k < m; k++) s += J[a][k * stride[a] + i] * r[k];
            g[col[a] + i] += s;
        }
        for (int b = a; b < nb; b++) {
            if (col[b] < 0) continue;
            if (col[a] >= col[b]) add_jtj_packed(L, Dc, m, col[a], dim[a], J[a], stride[a], col[b], dim[b], J[b], stride[b]);
            else add_jtj_packed(L, Dc, m, col[b], dim[b], J[b], stride[b], col[a], dim[a], J[a], stride[a]);
        }
    }
}

template <class T>
struct St {
    T *R, *t, *vb, *X;  // X: pd per point (xyz or rho)
};

template <class T>
inline void visual_residual(bool spherical, T fx, T fy, T cx, T cy, const T X[3], T u, T v, T scale,
                            T r[2], T P2[6])
{
    if (!spherical) {
        const T iz = T(1.0) / X[2];
        r[0] = (fx * X[0] * iz + cx - u) * scale;
        r[1] = (fy * X[1] * iz + cy - v) * scale;
        if (P2) {
            P2[0] = fx * iz * scale, P2[1] = T(0.0), P2[2] = -fx * X[0] * iz * iz * scale;
            P2[3] = T(0.0), P2[4] = fy * iz * scale, P2[5] = -fy * X[1] * iz * iz * scale;
        }
        return;
    }
    const T bx = (u - cx) / fx, by = (v - cy) / fy;
    const T bl = vsqrt(bx * bx + by * by + T(1.0));
    const T bz = T(1.0) / bl;
    const T ox = bx * bz, oy = by * bz, oz = bz;
    T e1x = oz, e1z = -ox;
    const T exn = vsqrt(e1x * e1x + e1z * e1z);
    if (exn > T(1e-9)) {
        e1x /= exn, e1z /= exn;
    } else {
        e1x = T(1.0), e1z = T(0.0);
    }
    const T e2x = oy * e1z, e2y = oz * e1x - ox * e1z, e2z = -oy * e1x;
    const T nl = vsqrt(X[0] * X[0] + X[1] * X[1] + X[2] * X[2]);
    const T nx = X[0] / nl, ny = X[1] / nl, nz = X[2] / nl;
    const T fs = vsqrt(fx * fy) * scale;
    r[0] = (e1x * nx + e1z * nz) * fs;
    r[1] = (e2x * nx + e2y * ny + e2z * nz) * fs;
    if (!P2) return;
    const T in = T(1.0) / nl;
    for (int k = 0; k < 3; k++) {
        const T nk = k == 0 ? nx : (k == 1 ? ny : nz);
        const T d0 = (T(k == 0 ? 1.0 : 0.0) - nx * nk) * in;
        const T d1 = (T(k == 1 ? 1.0 : 0.0) - ny * nk) * in;
        const T d2 = (T(k == 2 ? 1.0 : 0.0) - nz * nk) * in;
        P2[k] = (e1x * d0 + e1z * d2) * fs;
        P2[3 + k] = (e2x * d0 + e2y * d1 + e2z * d2) * fs;
    }
}

template <class T>
struct Ba {
    const KProblem &P;
    int nc, nv, np, no, pd, N = 0;
    T fx, fy, cx, cy, delta, rho_min;
    double o[3] = {0, 0, 0};  // local origin (world)
    // compact obs SoA (M7-11a: 2 B cam + 1 B active/oct-LUT + 2*T u,v; no opt/owt/os arrays)
    uint16_t *ocam;
    uint8_t *oact_oct;  // bit 7: active, bits 0..6: index into os_lut
    T *ou, *ov;
    T os_lut[64];
    int n_os_lut = 0;
    int *pbeg, *phost;
    T *pb;  // host bearings (invdepth only)
    int *pose_col, *vb_col, *env;
    int *pose_idx = nullptr;  // 0..n_pf-1 for free poses (-1 if fixed)
    int n_pf = 0, pose_base = 0;
    bool use_bblk = false;    // contiguous 6x6 L1d block Schur accumulator (pd==3 && 0<n_pf<=32)
    T *Bblk = nullptr, *vtmp = nullptr;
    // Cached Pass-1 backsub state for use_bblk: stores factored (Jt 2x6, Jp 2x3) per active free obs
    // (same 72 B/obs as W, 18 FMAs/obs, zero vis/huber/inv3 relinearization, and bit-exact u=Jt*dc
    // conditioning with zero float32 cancellation on ill-conditioned/low-parallax points).
    int *bs_beg = nullptr;
    uint8_t *bs_ia = nullptr;
    T *bs_gp = nullptr, *bs_Dp = nullptr, *bs_Hi = nullptr, *bs_J = nullptr;
    St<T> cur, cand;
    // M7-11a streaming Schur: packed lower-triangle S (N*(N+1)/2), no Hcc/Wt/Hpp/Hinv/gp/Dp/Wh/dp!
    T *S, *gc, *Dc, *rhs, *sc, *ftmp, *fd, *finv, *dc;
    T *dc_gn = nullptr, *dc_sd = nullptr;  // Powell dogleg cached steps (allocated only when opt.dogleg)
    T *gp_all = nullptr, *Dp_all = nullptr, *dp_gn = nullptr;  // full-space dogleg: point gradient, diag, GN step
    int *lcol;
    T *wtmp;  // 1-point streaming scratch: (max_pobs + 1) * 6 * pd (~2.5 KB)
    int no_free = 0;
    bool solved_once = false;

    explicit Ba(const KProblem &p) : P(p) {}

    inline bool obs_active(int j) const { return (oact_oct[j] & 0x80u) != 0; }
    inline bool obs_right(int j) const { return (oact_oct[j] & 0x40u) != 0; }
    inline T obs_scale(int j) const { return os_lut[oact_oct[j] & 0x3Fu]; }
    T Rrl[9] = {T(1.0), T(0.0), T(0.0), T(0.0), T(1.0), T(0.0), T(0.0), T(0.0), T(1.0)}, trl[3] = {T(0.0), T(0.0), T(0.0)};

    // ---- visual residual -------------------------------------------------------------
    // r[2]; Jt (2x6, target pose), Jh (2x6, host pose, invdepth), Jp (2 x pd). false: behind.
    // A right observation (stereo) projects X_r = R_rl X_c + t_rl on the cam0 pinhole: the chain
    // is the left one with d r / d X_c = P2(X_r) R_rl.
    bool vis(const St<T> &s, int p, int j, T *r, T *Jt, T *Jh, T *Jp) const
    {
        const int c = (int)ocam[j];
        const bool rt = obs_right(j);
        const bool self = pd == 1 && c == phost[p];  // invdepth: the host's own right observation
        const T *R = s.R + 9 * c, *t = s.t + 3 * c;
        T Xw[3], Xc[3], A[9] = {};  // A = R Rh^T (invdepth)
        T bq[3] = {};
        if (pd == 3) {
            for (int k = 0; k < 3; k++) Xw[k] = s.X[3 * p + k];
        } else {
            const int h = phost[p];
            const T *Rh = s.R + 9 * h, *th = s.t + 3 * h;
            const T rho = s.X[p];
            const T irho = T(1.0) / rho;
            T d[3];
            for (int k = 0; k < 3; k++) bq[k] = pb[3 * p + k], d[k] = bq[k] * irho - th[k];
            mtv(Rh, d, Xw);
            if (self) {
                for (int k = 0; k < 9; k++) A[k] = T(k % 4 == 0 ? 1.0 : 0.0);
            } else if (Jh || Jp) {
                mmt(R, Rh, A);
            }
            if (self)
                for (int k = 0; k < 3; k++) Xc[k] = bq[k] * irho;
        }
        if (!self) {
            mv(R, Xw, Xc);
            for (int k = 0; k < 3; k++) Xc[k] = Xc[k] + t[k];
        }
        if (!(Xc[2] > T(1e-9))) return false;
        T Xp[3];  // projected point (left or right camera)
        if (rt) {
            mv(Rrl, Xc, Xp);
            for (int k = 0; k < 3; k++) Xp[k] = Xp[k] + trl[k];
            if (!(Xp[2] > T(1e-9))) return false;
        } else {
            for (int k = 0; k < 3; k++) Xp[k] = Xc[k];
        }
        const T sc_ = obs_scale(j);
        T P2[6];
        visual_residual(P.spherical, fx, fy, cx, cy, Xp, ou[j], ov[j], sc_, r, Jt ? P2 : nullptr);
        if (!Jt) return true;
        if (rt) {
            T Q[6];
            for (int i = 0; i < 2; i++)
                for (int k = 0; k < 3; k++) Q[3 * i + k] = P2[3 * i] * Rrl[k] + P2[3 * i + 1] * Rrl[3 + k] + P2[3 * i + 2] * Rrl[6 + k];
            for (int k = 0; k < 6; k++) P2[k] = Q[k];
        }
        T PR[6];  // P2 R
        for (int i = 0; i < 2; i++)
            for (int k = 0; k < 3; k++) PR[3 * i + k] = P2[3 * i] * R[k] + P2[3 * i + 1] * R[3 + k] + P2[3 * i + 2] * R[6 + k];
        T Sx[9];
        skew(Xw, Sx);
        for (int i = 0; i < 2; i++) {
            for (int k = 0; k < 3; k++) {
                Jt[6 * i + k] = P2[3 * i + k];
                Jt[6 * i + 3 + k] = -(PR[3 * i] * Sx[k] + PR[3 * i + 1] * Sx[3 + k] + PR[3 * i + 2] * Sx[6 + k]);
            }
        }
        if (pd == 3) {
            for (int i = 0; i < 6; i++) Jp[i] = PR[i];
        } else {
            T PA[6];  // P2 R Rh^T
            for (int i = 0; i < 2; i++)
                for (int k = 0; k < 3; k++) PA[3 * i + k] = P2[3 * i] * A[k] + P2[3 * i + 1] * A[3 + k] + P2[3 * i + 2] * A[6 + k];
            for (int i = 0; i < 2; i++)
                for (int k = 0; k < 3; k++) Jh[6 * i + k] = -PA[3 * i + k], Jh[6 * i + 3 + k] = -Jt[6 * i + 3 + k];
            const T rho = s.X[p];
            const T m = -T(1.0) / (rho * rho);
            for (int i = 0; i < 2; i++) Jp[i] = (PA[3 * i] * bq[0] + PA[3 * i + 1] * bq[1] + PA[3 * i + 2] * bq[2]) * m;
            if (self)
                for (int k = 0; k < 12; k++) Jt[k] = T(0.0), Jh[k] = T(0.0);
        }
        return true;
    }

    // ---- IMU residual (slam/imu.cpp imu_residual + ba_costs.h ImuCost chain rule) -----------
    // r[15]; J: four blocks 15x6, 15x9, 15x6, 15x9 (row-major), may be null
    void imu(const St<T> &s, const KImu &f, T *r, T *Jpi, T *Jvi, T *Jpj, T *Jvj) const
    {
        T Rwb[2][9], p[2][3], v[2][3], ba[2][3], bg[2][3], Rc[2][9];
        T Rcb[9], tcb[3], G[3];
        for (int k = 0; k < 9; k++) Rcb[k] = T(P.R_cb[k]);
        for (int k = 0; k < 3; k++) tcb[k] = T(P.t_cb[k]), G[k] = T(P.G[k]);
        const int cs[2] = {f.ci, f.cj}, vs[2] = {f.vi, f.vj};
        for (int q = 0; q < 2; q++) {
            const T *R = s.R + 9 * cs[q], *t = s.t + 3 * cs[q];
            for (int k = 0; k < 9; k++) Rc[q][k] = R[k];
            T w[3];
            for (int k = 0; k < 3; k++) w[k] = tcb[k] - t[k];
            mtm(R, Rcb, Rwb[q]);
            mtv(R, w, p[q]);
            const T *x = s.vb + 9 * vs[q];
            for (int k = 0; k < 3; k++) v[q][k] = x[k], ba[q][k] = x[3 + k], bg[q][k] = x[6 + k];
        }
        const T dt = T(f.dt);
        T dba[3], dbg[3];
        for (int k = 0; k < 3; k++) dba[k] = ba[0][k] - T(f.ba[k]), dbg[k] = bg[0][k] - T(f.bg[k]);
        T JRbg[9], Jvba[9], Jvbg[9], Jpba[9], Jpbg[9], dR[9];
        for (int k = 0; k < 9; k++)
            JRbg[k] = T(f.JRbg[k]), Jvba[k] = T(f.Jvba[k]), Jvbg[k] = T(f.Jvbg[k]), Jpba[k] = T(f.Jpba[k]), Jpbg[k] = T(f.Jpbg[k]), dR[k] = T(f.dR[k]);
        T phi[3], Ephi[9], dRc[9], t1[3], t2[3];
        mv(JRbg, dbg, phi);
        so3_exp(phi, Ephi);
        mm(dR, Ephi, dRc);
        T dvc[3], dpc[3];
        mv(Jvba, dba, t1), mv(Jvbg, dbg, t2);
        for (int k = 0; k < 3; k++) dvc[k] = T(f.dv[k]) + t1[k] + t2[k];
        mv(Jpba, dba, t1), mv(Jpbg, dbg, t2);
        for (int k = 0; k < 3; k++) dpc[k] = T(f.dp[k]) + t1[k] + t2[k];
        T RiRj[9], M[9], th[3];
        mtm(Rwb[0], Rwb[1], RiRj);
        mtm(dRc, RiRj, M);
        so3_log(M, th);
        T a[3], b[3], Ria_v[3], Ria_p[3];
        const T hdt2 = T(0.5) * dt * dt;
        for (int k = 0; k < 3; k++) a[k] = v[1][k] - v[0][k] + G[k] * dt, b[k] = p[1][k] - p[0][k] - v[0][k] * dt + G[k] * hdt2;
        mtv(Rwb[0], a, Ria_v);
        mtv(Rwb[0], b, Ria_p);
        T e[15];
        for (int k = 0; k < 3; k++) {
            e[k] = th[k], e[3 + k] = Ria_v[k] - dvc[k], e[6 + k] = Ria_p[k] - dpc[k];
            e[9 + k] = ba[1][k] - ba[0][k], e[12 + k] = bg[1][k] - bg[0][k];
        }
        const T wa = T(f.wa), wg = T(f.wg);
        for (int i = 0; i < 9; i++) {
            T s_ = T(0.0);
            for (int k = 0; k < 9; k++) s_ += T(f.Linv[9 * i + k]) * e[k];
            r[i] = s_;
        }
        for (int k = 0; k < 3; k++) r[9 + k] = wa * e[9 + k], r[12 + k] = wg * e[12 + k];
        if (!Jpi) return;
        // body Jacobian Jb (15 x 30): columns [phi_i, p_i, v_i, ba_i, bg_i, phi_j, p_j, v_j, ba_j, bg_j]
        T Jb[15 * 30];
        for (int k = 0; k < 15 * 30; k++) Jb[k] = T(0.0);
        auto put = [&](int r0, int c0, const T *B) {
            for (int i = 0; i < 3; i++)
                for (int k = 0; k < 3; k++) Jb[(r0 + i) * 30 + c0 + k] = B[3 * i + k];
        };
        T Jri[9], B[9], C[9], Rit[9];
        so3_jr_inv(th, Jri);
        for (int i = 0; i < 3; i++)
            for (int k = 0; k < 3; k++) Rit[3 * i + k] = Rwb[0][3 * k + i];
        mtm(Rwb[1], Rwb[0], C);  // Rj^T Ri
        mm(Jri, C, B);
        for (int k = 0; k < 9; k++) B[k] = -B[k];
        put(0, 0, B);
        put(0, 15, Jri);
        {
            T Eth[9], Jrphi[9], D1[9], D2[9];
            so3_exp(th, Eth);
            so3_jr(phi, Jrphi);
            // -Jri Exp(th)^T Jr(phi) J_R_bg
            T EthT[9];
            for (int i = 0; i < 3; i++)
                for (int k = 0; k < 3; k++) EthT[3 * i + k] = Eth[3 * k + i];
            mm(Jri, EthT, D1);
            mm(D1, Jrphi, D2);
            mm(D2, JRbg, D1);
            for (int k = 0; k < 9; k++) D1[k] = -D1[k];
            put(0, 12, D1);
        }
        T Sk[9], nRit[9], nRitdt[9], nJ[9];
        skew(Ria_v, Sk);
        put(3, 0, Sk);
        for (int k = 0; k < 9; k++) nRit[k] = -Rit[k], nRitdt[k] = -Rit[k] * dt;
        put(3, 6, nRit);
        put(3, 21, Rit);
        for (int k = 0; k < 9; k++) nJ[k] = -Jvba[k];
        put(3, 9, nJ);
        for (int k = 0; k < 9; k++) nJ[k] = -Jvbg[k];
        put(3, 12, nJ);
        skew(Ria_p, Sk);
        put(6, 0, Sk);
        put(6, 3, nRit);
        put(6, 18, Rit);
        put(6, 6, nRitdt);
        for (int k = 0; k < 9; k++) nJ[k] = -Jpba[k];
        put(6, 9, nJ);
        for (int k = 0; k < 9; k++) nJ[k] = -Jpbg[k];
        put(6, 12, nJ);
        for (int k = 0; k < 3; k++) {
            Jb[(9 + k) * 30 + 9 + k] = -T(1.0), Jb[(9 + k) * 30 + 24 + k] = T(1.0);
            Jb[(12 + k) * 30 + 12 + k] = -T(1.0), Jb[(12 + k) * 30 + 27 + k] = T(1.0);
        }
        // whitening
        T Jw[15 * 30];
        for (int i = 0; i < 9; i++)
            for (int c = 0; c < 30; c++) {
                T s_ = T(0.0);
                for (int k = 0; k < 9; k++) s_ += T(f.Linv[9 * i + k]) * Jb[k * 30 + c];
                Jw[i * 30 + c] = s_;
            }
        for (int i = 9; i < 12; i++)
            for (int c = 0; c < 30; c++) Jw[i * 30 + c] = wa * Jb[i * 30 + c];
        for (int i = 12; i < 15; i++)
            for (int c = 0; c < 30; c++) Jw[i * 30 + c] = wg * Jb[i * 30 + c];
        // chain to the camera tangent (dt, dtheta)
        T *Jp_[2] = {Jpi, Jpj}, *Jv_[2] = {Jvi, Jvj};
        for (int q = 0; q < 2; q++) {
            const int c0 = 15 * q;
            T X1[9], X2[9];  // -R_cw^T ; -R_cb^T R_cw
            for (int i = 0; i < 3; i++)
                for (int k = 0; k < 3; k++) X1[3 * i + k] = -Rc[q][3 * k + i];
            mtm(Rcb, Rc[q], X2);
            for (int k = 0; k < 9; k++) X2[k] = -X2[k];
            T Sp[9];
            skew(p[q], Sp);
            for (int i = 0; i < 15; i++) {
                const T *jphi = Jw + i * 30 + c0, *jp = jphi + 3;
                for (int k = 0; k < 3; k++) {
                    Jp_[q][6 * i + k] = jp[0] * X1[k] + jp[1] * X1[3 + k] + jp[2] * X1[6 + k];
                    Jp_[q][6 * i + 3 + k] = jphi[0] * X2[k] + jphi[1] * X2[3 + k] + jphi[2] * X2[6 + k] + jp[0] * Sp[k] + jp[1] * Sp[3 + k] + jp[2] * Sp[6 + k];
                }
                for (int k = 0; k < 9; k++) Jv_[q][9 * i + k] = Jw[i * 30 + c0 + 6 + k];
            }
        }
    }

    void imu_rot(const St<T> &s, const KImuRot &f, T *r, T *Jpi, T *Jvi, T *Jpj) const
    {
        const T *Ri = s.R + 9 * f.ci, *Rj = s.R + 9 * f.cj;
        T Rcb[9], W[9], dR[9], JRbg[9], dbg[3] = {};
        for (int k = 0; k < 9; k++)
            Rcb[k] = T(P.R_cb[k]), W[k] = T(f.W[k]), dR[k] = T(f.dR[k]), JRbg[k] = T(f.JRbg[k]);
        if (f.vi >= 0)
            for (int k = 0; k < 3; k++) dbg[k] = s.vb[9 * f.vi + 6 + k] - T(f.bg[k]);
        T phi[3], Ephi[9], dRc[9], Bi[9], Bj[9], Bij[9], E[9], th[3];
        mv(JRbg, dbg, phi);
        so3_exp(phi, Ephi);
        mm(dR, Ephi, dRc);
        mtm(Ri, Rcb, Bi), mtm(Rj, Rcb, Bj);
        mtm(Bi, Bj, Bij), mtm(dRc, Bij, E);
        so3_log(E, th);
        mv(W, th, r);
        if (!Jpi) return;
        T Jlog[9], H[9], X[9], A[9], B[9];
        so3_jr_inv(th, Jlog);
        mm(W, Jlog, H);
        mtm(Rcb, Ri, X);
        mtm(Bj, Bi, A);
        mm(H, A, B), mm(B, X, A);
        mtm(Rcb, Rj, X);
        mm(H, X, B);
        for (int i = 0; i < 3; i++)
            for (int k = 0; k < 3; k++) {
                Jpi[6 * i + k] = Jpj[6 * i + k] = T(0);
                Jpi[6 * i + 3 + k] = A[3 * i + k];
                Jpj[6 * i + 3 + k] = -B[3 * i + k];
            }
        for (int k = 0; k < 27; k++) Jvi[k] = T(0);
        if (f.vi < 0) return;
        T Jrphi[9];
        so3_jr(phi, Jrphi);
        mtm(E, Jrphi, A);
        mm(A, JRbg, B), mm(H, B, A);
        for (int i = 0; i < 3; i++)
            for (int k = 0; k < 3; k++) Jvi[9 * i + 6 + k] = -A[3 * i + k];
    }

    void acc_imu_rot(const KImuRot &f)
    {
        T r[3], Jpi[18], Jvi[27], Jpj[18];
        imu_rot(cur, f, r, Jpi, Jvi, Jpj);
        const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
        for (int k = 0; k < 3; k++) r[k] = r[k] * sw;
        for (int k = 0; k < 18; k++) Jpi[k] = Jpi[k] * sw, Jpj[k] = Jpj[k] * sw;
        for (int k = 0; k < 27; k++) Jvi[k] = Jvi[k] * sw;
        const int cols[3] = {pose_col[f.ci], f.vi >= 0 ? vb_col[f.vi] : -1, pose_col[f.cj]}, dims[3] = {6, 9, 6};
        const T *Js[3] = {Jpi, Jvi, Jpj};
        acc_res_packed(S, Dc, gc, 3, r, 3, cols, dims, Js, dims);
    }

    // ---- wheel residual (ba_costs.h WheelVelCost) --------------------------------------------
    void wheel(const St<T> &s, const KWheel &f, T *r, T *Jp, T *Jv) const
    {
        const T *R = s.R + 9 * f.cam, *v = s.vb + 9 * f.vb;
        T Rbic[9], Rbw[9], vb_[3];
        for (int k = 0; k < 9; k++) Rbic[k] = T(f.Rbic[k]);
        mm(Rbic, R, Rbw);
        mv(Rbw, v, vb_);
        const T w[3] = {T(f.w[0]), T(f.w[1]), T(f.w[2])};
        for (int k = 0; k < 3; k++) r[k] = w[k] * (vb_[k] - T(f.vpred[k]));
        if (!Jp) return;
        T Sv[9], M[9];
        skew(v, Sv);
        mm(Rbw, Sv, M);
        for (int i = 0; i < 3; i++) {
            for (int k = 0; k < 3; k++) Jp[6 * i + k] = T(0.0), Jp[6 * i + 3 + k] = -w[i] * M[3 * i + k];
            for (int k = 0; k < 9; k++) Jv[9 * i + k] = k < 3 ? w[i] * Rbw[3 * i + k] : T(0.0);
        }
    }

    // ---- wheel-gyro relative position residual (KWheelRel) -----------------------------------
    // r[3]; Jpi, Jpj 3x6 camera tangent (dt, dtheta), may be null
    void wrel(const St<T> &s, const KWheelRel &f, T *r, T *Jpi, T *Jpj) const
    {
        T Rcb[9], tcb[3], Rwb[2][9], p[2][3], Rc[2][9];
        for (int k = 0; k < 9; k++) Rcb[k] = T(P.R_cb[k]);
        for (int k = 0; k < 3; k++) tcb[k] = T(P.t_cb[k]);
        const int cs[2] = {f.ci, f.cj};
        for (int q = 0; q < 2; q++) {
            const T *R = s.R + 9 * cs[q], *t = s.t + 3 * cs[q];
            for (int k = 0; k < 9; k++) Rc[q][k] = R[k];
            T w[3];
            for (int k = 0; k < 3; k++) w[k] = tcb[k] - t[k];
            mtm(R, Rcb, Rwb[q]);
            mtv(R, w, p[q]);
        }
        T d[3], a[3], e[3];
        for (int k = 0; k < 3; k++) d[k] = p[1][k] - p[0][k];
        mtv(Rwb[0], d, a);
        for (int k = 0; k < 3; k++) e[k] = a[k] - T(f.dp[k]);
        const T w = T(f.w);
        if (f.use_W) {
            T W[9];
            for (int k = 0; k < 9; k++) W[k] = T(f.W[k]);
            mv(W, e, r);
        } else {
            for (int k = 0; k < 3; k++) r[k] = w * e[k];
        }
        if (!Jpi) return;
        // body Jacobian (3 x 12) of unweighted (a - dp): columns [phi_i, p_i, phi_j, p_j]
        T Jb[36];
        for (int k = 0; k < 36; k++) Jb[k] = T(0.0);
        T Sa[9];
        skew(a, Sa);
        for (int i = 0; i < 3; i++)
            for (int k = 0; k < 3; k++) {
                const T rit = Rwb[0][3 * k + i];  // R_wbi^T
                Jb[12 * i + k] = Sa[3 * i + k];
                Jb[12 * i + 3 + k] = -rit;
                Jb[12 * i + 9 + k] = rit;
            }
        T *Jp_[2] = {Jpi, Jpj};
        for (int q = 0; q < 2; q++) {
            const int c0 = 6 * q;
            T X1[9], X2[9];  // -R_cw^T ; -R_cb^T R_cw
            for (int i = 0; i < 3; i++)
                for (int k = 0; k < 3; k++) X1[3 * i + k] = -Rc[q][3 * k + i];
            mtm(Rcb, Rc[q], X2);
            for (int k = 0; k < 9; k++) X2[k] = -X2[k];
            T Sp[9];
            skew(p[q], Sp);
            T Ju[18];
            for (int i = 0; i < 3; i++) {
                const T *jphi = Jb + i * 12 + c0, *jp = jphi + 3;
                for (int k = 0; k < 3; k++) {
                    Ju[6 * i + k] = jp[0] * X1[k] + jp[1] * X1[3 + k] + jp[2] * X1[6 + k];
                    Ju[6 * i + 3 + k] = jphi[0] * X2[k] + jphi[1] * X2[3 + k] + jphi[2] * X2[6 + k] + jp[0] * Sp[k] + jp[1] * Sp[3 + k] + jp[2] * Sp[6 + k];
                }
            }
            if (f.use_W) {
                for (int i = 0; i < 3; i++)
                    for (int k = 0; k < 6; k++)
                        Jp_[q][6 * i + k] = T(f.W[3 * i]) * Ju[k] + T(f.W[3 * i + 1]) * Ju[6 + k] + T(f.W[3 * i + 2]) * Ju[12 + k];
            } else {
                for (int k = 0; k < 18; k++) Jp_[q][k] = w * Ju[k];
            }
        }
    }
    void acc_wrel(const KWheelRel &f)
    {
        T r[3], Jpi[18], Jpj[18];
        wrel(cur, f, r, Jpi, Jpj);
        const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
        for (int k = 0; k < 3; k++) r[k] = r[k] * sw;
        for (int k = 0; k < 18; k++) Jpi[k] = Jpi[k] * sw, Jpj[k] = Jpj[k] * sw;
        const int cols[2] = {pose_col[f.ci], pose_col[f.cj]}, dims[2] = {6, 6};
        const T *Js[2] = {Jpi, Jpj};
        acc_res_packed(S, Dc, gc, 3, r, 2, cols, dims, Js, dims);
    }

    // ---- cost ------------------------------------------------------------------------
    // false if a visual residual is not evaluable (point behind a camera)
    bool cost(const St<T> &s, T *out) const
    {
        BaPhase<T> ph(PH_BA_EVAL);
        T total = T(0.0);
        for (int p = 0; p < np; p++) {
            T part = T(0.0);
            for (int j = pbeg[p]; j < pbeg[p + 1]; j++) {
                if (!obs_active(j)) continue;
                T r[2];
                if (!vis(s, p, j, r, nullptr, nullptr, nullptr)) return false;
                part += huber_rho(r[0] * r[0] + r[1] * r[1], delta);
            }
            total += part;
        }
        BaPhase<T> ph2(PH_BA_IMU);
        for (const KImu &f : P.imus) {
            T r[15];
            imu(s, f, r, nullptr, nullptr, nullptr, nullptr);
            T q = T(0.0);
            for (int k = 0; k < 15; k++) q += r[k] * r[k];
            total += f.huber > 0.0 ? huber_rho(q, T(f.huber)) : q;
        }
        for (const KImuRot &f : P.imu_rots) {
            T r[3];
            imu_rot(s, f, r, nullptr, nullptr, nullptr);
            total += huber_rho(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
        }
        for (const KZupt &z : P.zupts) {
            const T *v = s.vb + 9 * z.vb;
            const T w = T(z.w);
            const T q = w * w * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            total += huber_rho(q, T(z.huber));
        }
        for (const KWheel &f : P.wheels) {
            T r[3];
            wheel(s, f, r, nullptr, nullptr);
            total += huber_rho(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
        }
        for (const KWheelRel &f : P.wrels) {
            T r[3];
            wrel(s, f, r, nullptr, nullptr);
            total += huber_rho(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
        }
        *out = T(0.5) * total;
        return is_finite(*out);
    }

    // ---- M7-11a Streaming Schur + Packed Lower-Triangle S + On-the-Fly Backsub ---------
    // Eliminates Hcc, Wt, Hpp, Hinv, gp, Dp, Wh, dp arrays (~894 KB saved for 256 KB IDM).
    // Returns false on linear solve / non-finite step failure.
    bool solve_streaming(T radius, KProblem &Pout, T *model, T *gmax_out, T *step_norm, T *x_norm, bool only_sigma = false)
    {
        const T mu = T(1.0) / radius;
        const size_t n_pack = (size_t)N * (size_t)(N + 1) / 2;
        T gmax = T(0.0);

        // Pass 1: Linearize + Streaming Point Schur directly into packed lower-triangle S
        // (or L1d-resident contiguous 6x6 block array Bblk for pd==3 && n_pf<=32).
        {
            BaPhase<T> ph(PH_BA_LINEARIZE);
            for (size_t i = 0; i < n_pack; i++) S[i] = T(0.0);
            for (int i = 0; i < N; i++) gc[i] = T(0.0), Dc[i] = T(0.0), rhs[i] = T(0.0);

            if (use_bblk) {
                const size_t n_blk = (size_t)n_pf * (size_t)(n_pf + 1) / 2;
                for (size_t i = 0; i < n_blk * 36; i++) Bblk[i] = T(0.0);
                int bs_cnt = 0;
                for (int p = 0; p < np; p++) {
                    if (!only_sigma) bs_beg[p] = bs_cnt;
                    T Hpp_p[9] = {}, gp_p[3] = {}, Dp_p[3] = {}, Hi_p[9] = {};
                    int nl = 0;
                    for (int j = pbeg[p]; j < pbeg[p + 1]; j++) {
                        if (!obs_active(j)) continue;
                        T r[2], Jt[12], Jp[6];
                        if (!vis(cur, p, j, r, Jt, nullptr, Jp)) continue;
                        const T w = huber_sqrt_w(r[0] * r[0] + r[1] * r[1], delta);
                        if (w < T(1.0)) {
                            r[0] = r[0] * w, r[1] = r[1] * w;
                            for (int k = 0; k < 12; k++) Jt[k] = Jt[k] * w;
                            for (int k = 0; k < 6; k++) Jp[k] = Jp[k] * w;
                        }
                        const int ia = pose_idx[ocam[j]];
                        {
                            BaPhase<T> ph2(PH_BA_SCHUR);
                            const T jp0 = Jp[0], jp1 = Jp[1], jp2 = Jp[2];
                            const T jp3 = Jp[3], jp4 = Jp[4], jp5 = Jp[5];
                            gp_p[0] += jp0 * r[0] + jp3 * r[1];
                            gp_p[1] += jp1 * r[0] + jp4 * r[1];
                            gp_p[2] += jp2 * r[0] + jp5 * r[1];
                            Hpp_p[0] += jp0 * jp0 + jp3 * jp3;
                            Hpp_p[1] += jp0 * jp1 + jp3 * jp4;
                            Hpp_p[2] += jp0 * jp2 + jp3 * jp5;
                            Hpp_p[4] += jp1 * jp1 + jp4 * jp4;
                            Hpp_p[5] += jp1 * jp2 + jp4 * jp5;
                            Hpp_p[8] += jp2 * jp2 + jp5 * jp5;
                            if (ia >= 0) {
                                if (!only_sigma) {
                                    bs_ia[bs_cnt] = (uint8_t)ia;
                                    T *__restrict__ Jd = bs_J + (size_t)bs_cnt * 18;
                                    for (int k = 0; k < 12; k++) Jd[k] = Jt[k];
                                    Jd[12] = jp0, Jd[13] = jp1, Jd[14] = jp2;
                                    Jd[15] = jp3, Jd[16] = jp4, Jd[17] = jp5;
                                    bs_cnt++;
                                }
                                const int tc = pose_base + 6 * ia;
                                T *__restrict__ Bdiag = Bblk + ((size_t)ia * (size_t)(ia + 1) / 2 + (size_t)ia) * 36;
                                for (int i = 0; i < 6; i++) {
                                    const T j0 = Jt[i], j1 = Jt[6 + i];
                                    gc[tc + i] += j0 * r[0] + j1 * r[1];
                                    Dc[tc + i] += j0 * j0 + j1 * j1;
                                    T *row = Bdiag + i * 6;
                                    for (int k = 0; k <= i; k++) row[k] += j0 * Jt[k] + j1 * Jt[6 + k];
                                }
                                int slot = -1;
                                for (int s = 0; s < nl; s++)
                                    if (lcol[s] == ia) {
                                        slot = s;
                                        break;
                                    }
                                if (slot < 0) {
                                    slot = nl++;
                                    lcol[slot] = ia;
                                    T *ws = wtmp + (size_t)slot * 18;
                                    for (int k = 0; k < 18; k++) ws[k] = T(0.0);
                                }
                                // Transposed layout: W[0..5]=x, W[6..11]=y, W[12..17]=z
                                T *__restrict__ W0 = wtmp + (size_t)slot * 18;
                                T *__restrict__ W1 = W0 + 6;
                                T *__restrict__ W2 = W0 + 12;
                                for (int i = 0; i < 6; i++) {
                                    const T j0 = Jt[i], j1 = Jt[6 + i];
                                    W0[i] += j0 * jp0 + j1 * jp3;
                                    W1[i] += j0 * jp1 + j1 * jp4;
                                    W2[i] += j0 * jp2 + j1 * jp5;
                                }
                            }
                        }
                    }
                    Hpp_p[3] = Hpp_p[1];
                    Hpp_p[6] = Hpp_p[2];
                    Hpp_p[7] = Hpp_p[5];
                    for (int a = 0; a < 3; a++) {
                        gmax = vmax(gmax, vabs(gp_p[a]));
                        Dp_p[a] = clampd(Hpp_p[4 * a]);
                        Hpp_p[4 * a] += Dp_p[a] * mu;
                    }
                    {
                        BaPhase<T> ph2(PH_BA_SCHUR);
                        if (!inv3_spd(Hpp_p, Hi_p)) return false;
                        const T h00 = Hi_p[0], h01 = Hi_p[1], h02 = Hi_p[2];
                        const T h11 = Hi_p[4], h12 = Hi_p[5], h22 = Hi_p[8];
                        const T g0 = gp_p[0], g1 = gp_p[1], g2 = gp_p[2];
                        if (!only_sigma) {
                            bs_gp[3 * p + 0] = g0;
                            bs_gp[3 * p + 1] = g1;
                            bs_gp[3 * p + 2] = g2;
                            bs_Dp[3 * p + 0] = Dp_p[0];
                            bs_Dp[3 * p + 1] = Dp_p[1];
                            bs_Dp[3 * p + 2] = Dp_p[2];
                            T *__restrict__ Hd = bs_Hi + (size_t)p * 6;
                            Hd[0] = h00, Hd[1] = h01, Hd[2] = h02;
                            Hd[3] = h11, Hd[4] = h12, Hd[5] = h22;
                        }
                        if (nl == 0) continue;
                        for (int a = 0; a < nl; a++) {
                            const int ca = pose_base + 6 * lcol[a];
                            const T *__restrict__ Wa = wtmp + (size_t)a * 18;
                            T *__restrict__ Va = vtmp + (size_t)a * 18;
                            for (int i = 0; i < 6; i++) {
                                const T w0 = Wa[i], w1 = Wa[6 + i], w2 = Wa[12 + i];
                                const T v0 = w0 * h00 + w1 * h01 + w2 * h02;
                                const T v1 = w0 * h01 + w1 * h11 + w2 * h12;
                                const T v2 = w0 * h02 + w1 * h12 + w2 * h22;
                                Va[i] = v0;
                                Va[6 + i] = v1;
                                Va[12 + i] = v2;
                                rhs[ca + i] += v0 * g0 + v1 * g1 + v2 * g2;
                            }
                        }
                        for (int a = 0; a < nl; a++) {
                            const int ia = lcol[a];
                            const T *Va = vtmp + (size_t)a * 18;
                            const T *Wa = wtmp + (size_t)a * 18;
                            sub6x6_diag(Bblk + ((size_t)ia * (size_t)(ia + 1) / 2 + (size_t)ia) * 36, Va, Wa);
                            for (int b = 0; b < a; b++) {
                                const int ib = lcol[b];
                                if (ia > ib)
                                    sub6x6_full(Bblk + ((size_t)ia * (size_t)(ia + 1) / 2 + (size_t)ib) * 36,
                                                Va, wtmp + (size_t)b * 18);
                                else
                                    sub6x6_full(Bblk + ((size_t)ib * (size_t)(ib + 1) / 2 + (size_t)ia) * 36,
                                                vtmp + (size_t)b * 18, Wa);
                            }
                        }
                    }
                }
                if (!only_sigma) bs_beg[np] = bs_cnt;
                // Copy L1d contiguous 6x6 blocks into packed lower-triangle S once per iteration
                {
                    BaPhase<T> ph2(PH_BA_SCHUR);
                    for (int ia = 0; ia < n_pf; ia++) {
                        const int ca = pose_base + 6 * ia;
                        for (int ib = 0; ib <= ia; ib++) {
                            const int cb = pose_base + 6 * ib;
                            const T *blk = Bblk + ((size_t)ia * (size_t)(ia + 1) / 2 + (size_t)ib) * 36;
                            const bool diag = (ia == ib);
                            size_t ri = (size_t)ca * (size_t)(ca + 1) / 2 + (size_t)cb;
                            for (int i = 0; i < 6; i++) {
                                const int kend = diag ? (i + 1) : 6;
                                const T *row = blk + i * 6;
                                for (int k = 0; k < kend; k++) S[ri + k] = row[k];
                                ri += (size_t)(ca + i + 1);
                            }
                        }
                    }
                }
            } else {
            for (int p = 0; p < np; p++) {
                T Hpp_p[9] = {}, gp_p[3] = {}, Dp_p[3] = {}, Hi_p[9] = {};
                const int hc = pd == 1 ? pose_col[phost[p]] : -1;
                int nl = 0;
                if (hc >= 0) {
                    lcol[0] = hc;
                    for (int k = 0; k < 6 * pd; k++) wtmp[k] = T(0.0);
                    nl = 1;
                }
                for (int j = pbeg[p]; j < pbeg[p + 1]; j++) {
                    if (!obs_active(j)) continue;
                    T r[2], Jt[12], Jh[12], Jp[6];
                    if (!vis(cur, p, j, r, Jt, pd == 1 ? Jh : nullptr, Jp)) continue;
                    const T w = huber_sqrt_w(r[0] * r[0] + r[1] * r[1], delta);
                    if (w < T(1.0)) {
                        r[0] = r[0] * w, r[1] = r[1] * w;
                        for (int k = 0; k < 12; k++) Jt[k] = Jt[k] * w;
                        if (pd == 1)
                            for (int k = 0; k < 12; k++) Jh[k] = Jh[k] * w;
                        for (int k = 0; k < 2 * pd; k++) Jp[k] = Jp[k] * w;
                    }
                    const int tc = pose_col[ocam[j]];
                    {
                        BaPhase<T> ph2(PH_BA_SCHUR);
                        const int cols[2] = {hc, tc}, dims[2] = {6, 6}, strides[2] = {6, 6};
                        const T *Js[2] = {Jh, Jt};
                        if (pd == 1) acc_res_packed(S, Dc, gc, 2, r, 2, cols, dims, Js, strides);
                        else acc_res_packed(S, Dc, gc, 2, r, 1, cols + 1, dims, Js + 1, strides);
                        for (int a = 0; a < pd; a++) {
                            gp_p[a] += Jp[a] * r[0] + Jp[pd + a] * r[1];
                            for (int b = 0; b < pd; b++) Hpp_p[a * pd + b] += Jp[a] * Jp[b] + Jp[pd + a] * Jp[pd + b];
                        }
                        if (tc >= 0) {
                            // Merge duplicate pose slots (e.g. stereo left+right on the same KF) so Schur is O(n_kf^2), not O(n_obs^2)
                            int slot = -1;
                            for (int s = 0; s < nl; s++)
                                if (lcol[s] == tc) {
                                    slot = s;
                                    break;
                                }
                            if (slot < 0) {
                                slot = nl++;
                                lcol[slot] = tc;
                                T *ws = wtmp + (size_t)slot * 6 * pd;
                                for (int k = 0; k < 6 * pd; k++) ws[k] = T(0.0);
                            }
                            T *Wt_ = wtmp + (size_t)slot * 6 * pd;
                            for (int a = 0; a < 6; a++) {
                                const T j0 = Jt[a], j1 = Jt[6 + a];
                                for (int b = 0; b < pd; b++) Wt_[a * pd + b] += j0 * Jp[b] + j1 * Jp[pd + b];
                            }
                        }
                        if (hc >= 0) {
                            T *Wh_ = wtmp;
                            for (int a = 0; a < 6; a++) {
                                const T j0 = Jh[a], j1 = Jh[6 + a];
                                for (int b = 0; b < pd; b++) Wh_[a * pd + b] += j0 * Jp[b] + j1 * Jp[pd + b];
                            }
                        }
                    }
                }
                for (int a = 0; a < pd; a++) {
                    gmax = vmax(gmax, vabs(gp_p[a]));
                    Dp_p[a] = clampd(Hpp_p[a * pd + a]);
                }
                {
                    BaPhase<T> ph2(PH_BA_SCHUR);
                    if (pd == 1) {
                        const T h = Hpp_p[0] + Dp_p[0] * mu;
                        if (!(h > T(0.0))) return false;
                        Hi_p[0] = T(1.0) / h;
                    } else {
                        for (int a = 0; a < 3; a++) Hpp_p[4 * a] += Dp_p[a] * mu;
                        if (!inv3_spd(Hpp_p, Hi_p)) return false;
                    }
                    if (nl == 0) continue;
                    if (pd == 3) {
                        const T h00 = Hi_p[0], h01 = Hi_p[1], h02 = Hi_p[2];
                        const T h11 = Hi_p[4], h12 = Hi_p[5], h22 = Hi_p[8];
                        const T g0 = gp_p[0], g1 = gp_p[1], g2 = gp_p[2];
                        for (int a = 0; a < nl; a++) {
                            const int ca = lcol[a];
                            const T *Wa = wtmp + (size_t)a * 18;
                            T V[18];
                            for (int i = 0; i < 6; i++) {
                                const T w0 = Wa[i * 3 + 0], w1 = Wa[i * 3 + 1], w2 = Wa[i * 3 + 2];
                                const T v0 = w0 * h00 + w1 * h01 + w2 * h02;
                                const T v1 = w0 * h01 + w1 * h11 + w2 * h12;
                                const T v2 = w0 * h02 + w1 * h12 + w2 * h22;
                                V[i * 3 + 0] = v0;
                                V[i * 3 + 1] = v1;
                                V[i * 3 + 2] = v2;
                                rhs[ca + i] += v0 * g0 + v1 * g1 + v2 * g2;
                            }
                            for (int b = 0; b < nl; b++) {
                                const int cb = lcol[b];
                                if (ca < cb) continue;  // packed lower triangle: ca >= cb
                                const T *Wb = wtmp + (size_t)b * 18;
                                const bool diag = (a == b);
                                size_t ri = (size_t)ca * (size_t)(ca + 1) / 2 + (size_t)cb;
                                for (int i = 0; i < 6; i++) {
                                    const T v0 = V[i * 3 + 0], v1 = V[i * 3 + 1], v2 = V[i * 3 + 2];
                                    const int kend = diag ? (i + 1) : 6;
                                    for (int k = 0; k < kend; k++) {
                                        const T *wk = Wb + k * 3;
                                        S[ri + k] -= v0 * wk[0] + v1 * wk[1] + v2 * wk[2];
                                    }
                                    ri += (size_t)(ca + i + 1);
                                }
                            }
                        }
                    } else {
                        const T hi = Hi_p[0], g0 = gp_p[0];
                        for (int a = 0; a < nl; a++) {
                            const int ca = lcol[a];
                            const T *Wa = wtmp + (size_t)a * 6;
                            T V[6];
                            for (int i = 0; i < 6; i++) {
                                V[i] = Wa[i] * hi;
                                rhs[ca + i] += V[i] * g0;
                            }
                            for (int b = 0; b < nl; b++) {
                                const int cb = lcol[b];
                                if (ca < cb) continue;
                                const T *Wb = wtmp + (size_t)b * 6;
                                const bool diag = (a == b);
                                size_t ri = (size_t)ca * (size_t)(ca + 1) / 2 + (size_t)cb;
                                for (int i = 0; i < 6; i++) {
                                    const T vi = V[i];
                                    const int kend = diag ? (i + 1) : 6;
                                    for (int k = 0; k < kend; k++) S[ri + k] -= vi * Wb[k];
                                    ri += (size_t)(ca + i + 1);
                                }
                            }
                        }
                    }
                }
            }
            }
        }
        {
            BaPhase<T> ph(PH_BA_IMU);
            for (const KImu &f : P.imus) {
                T r[15], Jpi[90], Jvi[135], Jpj[90], Jvj[135];
                imu(cur, f, r, Jpi, Jvi, Jpj, Jvj);
                if (f.huber > 0.0) {
                    T q = T(0.0);
                    for (int k = 0; k < 15; k++) q += r[k] * r[k];
                    const T sw = huber_sqrt_w(q, T(f.huber));
                    if (to_d(sw) < 1.0) {
                        for (int k = 0; k < 15; k++) r[k] = r[k] * sw;
                        for (int k = 0; k < 90; k++) Jpi[k] = Jpi[k] * sw, Jpj[k] = Jpj[k] * sw;
                        for (int k = 0; k < 135; k++) Jvi[k] = Jvi[k] * sw, Jvj[k] = Jvj[k] * sw;
                    }
                }
                const int cols[4] = {pose_col[f.ci], vb_col[f.vi], pose_col[f.cj], vb_col[f.vj]};
                const int dims[4] = {6, 9, 6, 9};
                const T *Js[4] = {Jpi, Jvi, Jpj, Jvj};
                acc_res_packed(S, Dc, gc, 15, r, 4, cols, dims, Js, dims);
            }
            for (const KZupt &z : P.zupts) {
                const T *v = cur.vb + 9 * z.vb;
                const T w = T(z.w);
                T r[3] = {w * v[0], w * v[1], w * v[2]};
                T J[27];
                for (int k = 0; k < 27; k++) J[k] = T(0.0);
                for (int k = 0; k < 3; k++) J[9 * k + k] = w;
                const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(z.huber));
                for (int k = 0; k < 3; k++) r[k] = r[k] * sw;
                for (int k = 0; k < 27; k++) J[k] = J[k] * sw;
                const int cols[1] = {vb_col[z.vb]}, dims[1] = {9};
                const T *Js[1] = {J};
                acc_res_packed(S, Dc, gc, 3, r, 1, cols, dims, Js, dims);
            }
            for (const KWheel &f : P.wheels) {
                T r[3], Jp[18], Jv[27];
                wheel(cur, f, r, Jp, Jv);
                const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
                for (int k = 0; k < 3; k++) r[k] = r[k] * sw;
                for (int k = 0; k < 18; k++) Jp[k] = Jp[k] * sw;
                for (int k = 0; k < 27; k++) Jv[k] = Jv[k] * sw;
                const int cols[2] = {pose_col[f.cam], vb_col[f.vb]}, dims[2] = {6, 9};
                const T *Js[2] = {Jp, Jv};
                acc_res_packed(S, Dc, gc, 3, r, 2, cols, dims, Js, dims);
            }
            for (const KImuRot &f : P.imu_rots) acc_imu_rot(f);
            for (const KWheelRel &f : P.wrels) acc_wrel(f);
        }
        for (int i = 0; i < N; i++) {
            gmax = vmax(gmax, vabs(gc[i]));
            Dc[i] = clampd(Dc[i]);
            S[pack_idx(i, i)] += Dc[i] * mu;
            rhs[i] -= gc[i];
        }
        *gmax_out = gmax;

        // Solve packed lower-triangle S with Jacobi scaling + skyline envelope LDL^T
        {
            BaPhase<T> ph(PH_BA_SOLVE);
            if (N > 0) {
                for (int i = 0; i < N; i++) {
                    const T d = S[pack_idx(i, i)];
                    if (!(d > T(0.0))) return false;
                    sc[i] = T(1.0) / vsqrt(d);
                }
                for (int i = 0; i < N; i++) {
                    const size_t ri = (size_t)i * (size_t)(i + 1) / 2;
                    int e = i;
                    for (int j = 0; j < i; j++)
                        if (to_d(S[ri + j]) != 0.0) {
                            e = j;
                            break;
                        }
                    env[i] = e;
                    for (int j = e; j <= i; j++) S[ri + j] = S[ri + j] * sc[i] * sc[j];
                }
                if (ldlt_factor_env_packed(N, S, env, finv, ftmp, fd) != 0) return false;
                if (only_sigma) {
                    for (int v = 0; v < nv; v++) {
                        const int col = vb_col[v];
                        Pout.vbs[v].has_sigma_ba = false;
                        if (col < 0) continue;
                        bool ok_v = true;
                        for (int k = 0; k < 3; k++) {
                            for (int i = 0; i < N; i++) dc[i] = T(0.0);
                            const int idx = col + 3 + k;
                            dc[idx] = T(1.0);
                            ldlt_solve_env_packed(N, S, env, finv, dc);
                            const double var = to_d(sc[idx]) * to_d(sc[idx]) * to_d(dc[idx]);
                            if (var > 0.0 && std::isfinite(var)) {
                                Pout.vbs[v].sigma_ba[k] = std::sqrt(var);
                            } else {
                                Pout.vbs[v].sigma_ba[k] = 0.0;
                                ok_v = false;
                            }
                        }
                        Pout.vbs[v].has_sigma_ba = ok_v;
                    }
                    return true;
                }
                for (int i = 0; i < N; i++) dc[i] = rhs[i] * sc[i];
                ldlt_solve_env_packed(N, S, env, finv, dc);
                for (int i = 0; i < N; i++) dc[i] = dc[i] * sc[i];
            }
        }
        if (only_sigma) return true;

        // Pass 2: Streaming point back-substitution + apply into cand + model cost change
        return backsub_apply(mu, Pout, model, step_norm, x_norm);
    }

    // Factor once for Powell Dogleg: computes lightly-damped GN step (dc_gn) and Cauchy step (dc_sd)
    // in Jacobi-scaled coordinates, returning their scaled norms so rejected steps reuse both in O(N).
    // mq = {c0, g.sd, g.gn, sd'S sd}: reduced-space quadratic so any blend a*sd + b*gn gets the exact
    // (damped) model c0 - g.d - 0.5 d'S d; c0 = 0.5 gp'Hpp^-1 gp is the point-only gain.
    bool factor_dogleg(T mu_gn, T *gmax_out, T *gn_norm_s, T *sd_norm_s, T *mq)
    {
        for (int i = 0; i < 4; i++) mq[i] = T(0.0);
        if (N <= 0) {
            *gmax_out = T(0.0), *gn_norm_s = T(0.0), *sd_norm_s = T(0.0);
            return true;
        }
        const size_t n_pack = (size_t)N * (size_t)(N + 1) / 2;
        for (size_t i = 0; i < n_pack; i++) S[i] = T(0.0);
        for (int i = 0; i < N; i++) gc[i] = T(0.0), Dc[i] = T(0.0), rhs[i] = T(0.0);
        T gmax = T(0.0);
        {
            PhaseScope ph(PH_BA_SCHUR);
            for (int p = 0; p < np; p++) {
                T Hpp_p[9] = {}, gp_p[3] = {}, Dp_p[3] = {}, Hi_p[9] = {};
                int nl = 0;
                const int hc = pd == 1 ? pose_col[phost[p]] : -1;
                if (hc >= 0) {
                    lcol[0] = hc;
                    for (int k = 0; k < 6 * pd; k++) wtmp[k] = T(0.0);
                    nl = 1;
                }
                for (int j = pbeg[p]; j < pbeg[p + 1]; j++) {
                    if (!obs_active(j)) continue;
                    T r[2], Jt[12], Jh[12], Jp[6];
                    if (!vis(cur, p, j, r, Jt, pd == 1 ? Jh : nullptr, Jp)) continue;
                    const T w = huber_sqrt_w(r[0] * r[0] + r[1] * r[1], delta);
                    if (w < T(1.0)) {
                        r[0] = r[0] * w, r[1] = r[1] * w;
                        for (int k = 0; k < 12; k++) Jt[k] = Jt[k] * w;
                        if (pd == 1)
                            for (int k = 0; k < 12; k++) Jh[k] = Jh[k] * w;
                        for (int k = 0; k < 2 * pd; k++) Jp[k] = Jp[k] * w;
                    }
                    for (int a = 0; a < pd; a++) {
                        gp_p[a] += Jp[a] * r[0] + Jp[pd + a] * r[1];
                        for (int b = 0; b < pd; b++) Hpp_p[a * pd + b] += Jp[a] * Jp[b] + Jp[pd + a] * Jp[pd + b];
                    }
                    const int tc = pose_col[ocam[j]];
                    if (tc >= 0) {
                        for (int a = 0; a < 6; a++) {
                            const T j0 = Jt[a], j1 = Jt[6 + a];
                            gc[tc + a] += j0 * r[0] + j1 * r[1];
                            Dc[tc + a] += j0 * j0 + j1 * j1;
                            const size_t ri = (size_t)(tc + a) * (size_t)(tc + a + 1) / 2 + (size_t)tc;
                            for (int b = 0; b <= a; b++) S[ri + b] += j0 * Jt[b] + j1 * Jt[6 + b];
                        }
                        int slot = -1;
                        for (int s = 0; s < nl; s++)
                            if (lcol[s] == tc) {
                                slot = s;
                                break;
                            }
                        if (slot < 0) {
                            slot = nl++;
                            lcol[slot] = tc;
                            T *ws = wtmp + (size_t)slot * 6 * pd;
                            for (int k = 0; k < 6 * pd; k++) ws[k] = T(0.0);
                        }
                        T *ws = wtmp + (size_t)slot * 6 * pd;
                        for (int a = 0; a < 6; a++) {
                            const T j0 = Jt[a], j1 = Jt[6 + a];
                            for (int b = 0; b < pd; b++) ws[a * pd + b] += j0 * Jp[b] + j1 * Jp[pd + b];
                        }
                    }
                    if (hc >= 0) {
                        for (int a = 0; a < 6; a++) {
                            const T j0 = Jh[a], j1 = Jh[6 + a];
                            gc[hc + a] += j0 * r[0] + j1 * r[1];
                            Dc[hc + a] += j0 * j0 + j1 * j1;
                            const size_t ri = (size_t)(hc + a) * (size_t)(hc + a + 1) / 2 + (size_t)hc;
                            for (int b = 0; b <= a; b++) S[ri + b] += j0 * Jh[b] + j1 * Jh[6 + b];
                        }
                        if (tc >= 0 && tc != hc) {
                            const int r0 = tc > hc ? tc : hc, c0 = tc > hc ? hc : tc;
                            const T *Jr = tc > hc ? Jt : Jh, *Jc = tc > hc ? Jh : Jt;
                            for (int a = 0; a < 6; a++) {
                                const size_t ri = (size_t)(r0 + a) * (size_t)(r0 + a + 1) / 2 + (size_t)c0;
                                const T j0 = Jr[a], j1 = Jr[6 + a];
                                for (int b = 0; b < 6; b++) S[ri + b] += j0 * Jc[b] + j1 * Jc[6 + b];
                            }
                        }
                        T *ws = wtmp;
                        for (int a = 0; a < 6; a++) ws[a] += Jh[a] * Jp[0] + Jh[6 + a] * Jp[1];
                    }
                }
                for (int a = 0; a < pd; a++) {
                    gmax = vmax(gmax, vabs(gp_p[a]));
                    Dp_p[a] = clampd(Hpp_p[a * pd + a]);
                    if (gp_all) gp_all[p * pd + a] = gp_p[a], Dp_all[p * pd + a] = Dp_p[a];
                }
                if (pd == 1) {
                    const T h = Hpp_p[0] + Dp_p[0] * mu_gn;
                    if (!(h > T(0.0))) return false;
                    Hi_p[0] = T(1.0) / h;
                } else {
                    for (int a = 0; a < 3; a++) Hpp_p[4 * a] += Dp_p[a] * mu_gn;
                    if (!inv3_spd(Hpp_p, Hi_p)) return false;
                }
                T hgp[3] = {};
                for (int a = 0; a < pd; a++)
                    for (int b = 0; b < pd; b++) hgp[a] += Hi_p[a * pd + b] * gp_p[b];
                for (int a = 0; a < pd; a++) mq[0] += T(0.5) * gp_p[a] * hgp[a];
                for (int s = 0; s < nl; s++) {
                    const int ci = lcol[s];
                    const T *wi = wtmp + (size_t)s * 6 * pd;
                    T wih[18] = {};
                    for (int a = 0; a < 6; a++) {
                        for (int k = 0; k < pd; k++) {
                            T v = T(0.0);
                            for (int b = 0; b < pd; b++) v += wi[a * pd + b] * Hi_p[b * pd + k];
                            wih[a * pd + k] = v;
                        }
                        T rg = T(0.0);
                        for (int b = 0; b < pd; b++) rg += wi[a * pd + b] * hgp[b];
                        rhs[ci + a] += rg;
                    }
                    for (int t = 0; t <= s; t++) {
                        const int cj = lcol[t];
                        const T *wj = wtmp + (size_t)t * 6 * pd;
                        if (ci == cj) {
                            for (int a = 0; a < 6; a++) {
                                const size_t ri = (size_t)(ci + a) * (size_t)(ci + a + 1) / 2 + (size_t)ci;
                                for (int b = 0; b <= a; b++) {
                                    T v = T(0.0);
                                    for (int k = 0; k < pd; k++) v += wih[a * pd + k] * wj[b * pd + k];
                                    S[ri + b] -= v;
                                }
                            }
                        } else if (ci > cj) {
                            for (int a = 0; a < 6; a++) {
                                const size_t ri = (size_t)(ci + a) * (size_t)(ci + a + 1) / 2 + (size_t)cj;
                                for (int b = 0; b < 6; b++) {
                                    T v = T(0.0);
                                    for (int k = 0; k < pd; k++) v += wih[a * pd + k] * wj[b * pd + k];
                                    S[ri + b] -= v;
                                }
                            }
                        } else {
                            for (int b = 0; b < 6; b++) {
                                const size_t ri = (size_t)(cj + b) * (size_t)(cj + b + 1) / 2 + (size_t)ci;
                                for (int a = 0; a < 6; a++) {
                                    T v = T(0.0);
                                    for (int k = 0; k < pd; k++) v += wih[a * pd + k] * wj[b * pd + k];
                                    S[ri + a] -= v;
                                }
                            }
                        }
                    }
                }
            }
        }
        {
            PhaseScope ph(PH_BA_IMU);
            for (const KImu &f : P.imus) {
                T r[15], Jpi[90], Jvi[135], Jpj[90], Jvj[135];
                imu(cur, f, r, Jpi, Jvi, Jpj, Jvj);
                if (f.huber > 0.0) {
                    T q = T(0.0);
                    for (int k = 0; k < 15; k++) q += r[k] * r[k];
                    const T sw = huber_sqrt_w(q, T(f.huber));
                    if (to_d(sw) < 1.0) {
                        for (int k = 0; k < 15; k++) r[k] = r[k] * sw;
                        for (int k = 0; k < 90; k++) Jpi[k] = Jpi[k] * sw, Jpj[k] = Jpj[k] * sw;
                        for (int k = 0; k < 135; k++) Jvi[k] = Jvi[k] * sw, Jvj[k] = Jvj[k] * sw;
                    }
                }
                const int cols[4] = {pose_col[f.ci], vb_col[f.vi], pose_col[f.cj], vb_col[f.vj]};
                const int dims[4] = {6, 9, 6, 9};
                const T *Js[4] = {Jpi, Jvi, Jpj, Jvj};
                acc_res_packed(S, Dc, gc, 15, r, 4, cols, dims, Js, dims);
            }
            for (const KZupt &f : P.zupts) {
                const int c = vb_col[f.vb];
                if (c < 0) continue;
                const T *v = cur.vb + 9 * f.vb;
                const T w = T(f.w);
                T r[3] = {w * v[0], w * v[1], w * v[2]};
                const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
                const T ww = w * sw;
                for (int k = 0; k < 3; k++) {
                    S[pack_idx(c + k, c + k)] += ww * ww;
                    Dc[c + k] += ww * ww;
                    gc[c + k] += ww * r[k] * sw;
                }
            }
            for (const KWheel &f : P.wheels) {
                T r[3], Jp[18], Jv[27];
                wheel(cur, f, r, Jp, Jv);
                const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
                for (int k = 0; k < 3; k++) r[k] = r[k] * sw;
                for (int k = 0; k < 18; k++) Jp[k] = Jp[k] * sw;
                for (int k = 0; k < 27; k++) Jv[k] = Jv[k] * sw;
                const int cols[2] = {pose_col[f.cam], vb_col[f.vb]}, dims[2] = {6, 9};
                const T *Js[2] = {Jp, Jv};
                acc_res_packed(S, Dc, gc, 3, r, 2, cols, dims, Js, dims);
            }
            for (const KImuRot &f : P.imu_rots) acc_imu_rot(f);
            for (const KWheelRel &f : P.wrels) acc_wrel(f);
        }
        for (int i = 0; i < N; i++) {
            gmax = vmax(gmax, vabs(gc[i]));
            Dc[i] = clampd(Dc[i]);
            S[pack_idx(i, i)] += Dc[i] * mu_gn;
            rhs[i] -= gc[i];
        }
        *gmax_out = gmax;

        {
            PhaseScope ph(PH_BA_SOLVE);
            for (int i = 0; i < N; i++) {
                const T d = S[pack_idx(i, i)];
                if (!(d > T(0.0))) return false;
                sc[i] = T(1.0) / vsqrt(d);
            }
            for (int i = 0; i < N; i++) {
                const size_t ri = (size_t)i * (size_t)(i + 1) / 2;
                int e = i;
                for (int j = 0; j < i; j++)
                    if (to_d(S[ri + j]) != 0.0) {
                        e = j;
                        break;
                    }
                env[i] = e;
                for (int j = e; j <= i; j++) S[ri + j] = S[ri + j] * sc[i] * sc[j];
            }
            // Cauchy step in Jacobi-scaled space BEFORE LDL^T overwrites S
            T gs2 = T(0.0), gSg = T(0.0);
            for (int i = 0; i < N; i++) {
                const T gi = -rhs[i] * sc[i];
                ftmp[i] = gi;
                gs2 += gi * gi;
            }
            for (int i = 0; i < N; i++) {
                const size_t ri = (size_t)i * (size_t)(i + 1) / 2;
                const T gi = ftmp[i];
                T row_s = S[ri + i] * gi;
                for (int j = env[i]; j < i; j++) {
                    const T s_ij = S[ri + j];
                    row_s += s_ij * ftmp[j];
                    gSg += s_ij * gi * ftmp[j];
                }
                gSg += gi * row_s;
            }
            const T alpha = (gSg > T(1e-30)) ? (gs2 / gSg) : T(1.0);
            for (int i = 0; i < N; i++) dc_sd[i] = -alpha * ftmp[i] * sc[i];
            *sd_norm_s = alpha * vsqrt(gs2);
            mq[1] = -alpha * gs2;      // g.sd
            mq[3] = alpha * alpha * gSg;  // sd'S sd

            if (ldlt_factor_env_packed(N, S, env, finv, ftmp, fd) != 0) return false;
            for (int i = 0; i < N; i++) dc_gn[i] = rhs[i] * sc[i];
            ldlt_solve_env_packed(N, S, env, finv, dc_gn);
            T gns2 = T(0.0);
            for (int i = 0; i < N; i++) {
                if (!is_finite(dc_gn[i])) return false;
                gns2 += dc_gn[i] * dc_gn[i];
                dc_gn[i] = dc_gn[i] * sc[i];
                mq[2] -= rhs[i] * dc_gn[i];  // g.gn (rhs = -g_reduced)
            }
            *gn_norm_s = vsqrt(gns2);
        }
        return true;
    }

    bool backsub_apply(T mu, KProblem &Pout, T *model, T *step_norm, T *x_norm, T *dd_out = nullptr)
    {
        // Pass 2: Streaming point back-substitution + apply into cand + model cost change
        {
            BaPhase<T> ph(PH_BA_BACKSUB);
            for (int i = 0; i < N; i++)
                if (!is_finite(dc[i])) return false;

            T gd = T(0.0), dd = T(0.0), sn = T(0.0), xn = T(0.0);
            for (int i = 0; i < N; i++) gd += gc[i] * dc[i], dd += Dc[i] * dc[i] * dc[i];

            for (int c = 0; c < nc; c++) {
                for (int k = 0; k < 9; k++) cand.R[9 * c + k] = cur.R[9 * c + k];
                for (int k = 0; k < 3; k++) cand.t[3 * c + k] = cur.t[3 * c + k];
                xn += T(1.0);
                for (int k = 0; k < 3; k++) xn += cur.t[3 * c + k] * cur.t[3 * c + k];
                const int col = pose_col[c];
                if (col < 0) continue;
                for (int k = 0; k < 3; k++) cand.t[3 * c + k] = cur.t[3 * c + k] + dc[col + k];
                rotate_right(cand.R + 9 * c, dc + col + 3);
                for (int k = 0; k < 6; k++) sn += dc[col + k] * dc[col + k];
            }
            for (int v = 0; v < nv; v++) {
                const int col = vb_col[v];
                for (int k = 0; k < 9; k++) {
                    const T d = col >= 0 ? dc[col + k] : T(0.0);
                    cand.vb[9 * v + k] = cur.vb[9 * v + k] + d;
                    sn += d * d;
                    xn += cur.vb[9 * v + k] * cur.vb[9 * v + k];
                }
            }

            if (use_bblk) {
                // Fast cached factored back-substitution: u = Jt * dc_a (2-vec), b_p -= Jp^T * u,
                // then b_p -= gp, dp_p = Hi_p * b_p (bit-exact with legacy Pass-2, zero relinearization).
                for (int p = 0; p < np; p++) {
                    T b0 = T(0.0), b1 = T(0.0), b2 = T(0.0);
                    for (int e = bs_beg[p]; e < bs_beg[p + 1]; e++) {
                        const T *__restrict__ Jd = bs_J + (size_t)e * 18;
                        const T *__restrict__ dci = dc + pose_base + 6 * (int)bs_ia[e];
                        T u0 = T(0.0), u1 = T(0.0);
                        for (int a = 0; a < 6; a++) {
                            const T d = dci[a];
                            u0 += Jd[a] * d;
                            u1 += Jd[6 + a] * d;
                        }
                        b0 -= Jd[12] * u0 + Jd[15] * u1;
                        b1 -= Jd[13] * u0 + Jd[16] * u1;
                        b2 -= Jd[14] * u0 + Jd[17] * u1;
                    }
                    b0 -= bs_gp[3 * p + 0];
                    b1 -= bs_gp[3 * p + 1];
                    b2 -= bs_gp[3 * p + 2];
                    const T *__restrict__ Hi = bs_Hi + (size_t)p * 6;
                    const T h00 = Hi[0], h01 = Hi[1], h02 = Hi[2], h11 = Hi[3], h12 = Hi[4], h22 = Hi[5];
                    const T dp_p[3] = {
                        h00 * b0 + h01 * b1 + h02 * b2,
                        h01 * b0 + h11 * b1 + h12 * b2,
                        h02 * b0 + h12 * b1 + h22 * b2,
                    };
                    for (int a = 0; a < 3; a++) {
                        if (!is_finite(dp_p[a])) return false;
                        gd += bs_gp[3 * p + a] * dp_p[a];
                        dd += bs_Dp[3 * p + a] * dp_p[a] * dp_p[a];
                        const T cur_x = cur.X[3 * p + a];
                        const T x = cur_x + dp_p[a];
                        const T d = x - cur_x;
                        sn += d * d;
                        xn += cur_x * cur_x;
                        cand.X[3 * p + a] = x;
                    }
                    const double tr = to_d(h00) + to_d(h11) + to_d(h22);
                    Pout.pts[p].sigma = tr > 0.0 ? std::sqrt(tr) : 0.0;
                }
            } else {
            // Re-stream each point on stack to compute dp_p without storing Wt/Hpp/Hinv/gp/dp
            for (int p = 0; p < np; p++) {
                T Hpp_p[9] = {}, gp_p[3] = {}, b_p[3] = {}, Dp_p[3] = {}, Hi_p[9] = {}, dp_p[3] = {};
                const int hc = pd == 1 ? pose_col[phost[p]] : -1;
                for (int j = pbeg[p]; j < pbeg[p + 1]; j++) {
                    if (!obs_active(j)) continue;
                    T r[2], Jt[12], Jh[12], Jp[6];
                    if (!vis(cur, p, j, r, Jt, pd == 1 ? Jh : nullptr, Jp)) continue;
                    const T w = huber_sqrt_w(r[0] * r[0] + r[1] * r[1], delta);
                    if (w < T(1.0)) {
                        r[0] = r[0] * w, r[1] = r[1] * w;
                        for (int k = 0; k < 12; k++) Jt[k] = Jt[k] * w;
                        if (pd == 1)
                            for (int k = 0; k < 12; k++) Jh[k] = Jh[k] * w;
                        for (int k = 0; k < 2 * pd; k++) Jp[k] = Jp[k] * w;
                    }
                    for (int a = 0; a < pd; a++) {
                        gp_p[a] += Jp[a] * r[0] + Jp[pd + a] * r[1];
                        for (int b = 0; b < pd; b++) Hpp_p[a * pd + b] += Jp[a] * Jp[b] + Jp[pd + a] * Jp[pd + b];
                    }
                    const int tc = pose_col[ocam[j]];
                    if (tc >= 0) {
                        // Jt * dc_t (2-vector), then Jp^T * (Jt * dc_t)
                        T u0 = T(0.0), u1 = T(0.0);
                        for (int a = 0; a < 6; a++) u0 += Jt[a] * dc[tc + a], u1 += Jt[6 + a] * dc[tc + a];
                        for (int b = 0; b < pd; b++) b_p[b] -= Jp[b] * u0 + Jp[pd + b] * u1;
                    }
                    if (hc >= 0) {
                        T u0 = T(0.0), u1 = T(0.0);
                        for (int a = 0; a < 6; a++) u0 += Jh[a] * dc[hc + a], u1 += Jh[6 + a] * dc[hc + a];
                        for (int b = 0; b < pd; b++) b_p[b] -= Jp[b] * u0 + Jp[pd + b] * u1;
                    }
                }
                for (int a = 0; a < pd; a++) {
                    b_p[a] -= gp_p[a];
                    Dp_p[a] = clampd(Hpp_p[a * pd + a]);
                }
                if (pd == 1) {
                    const T h = Hpp_p[0] + Dp_p[0] * mu;
                    if (!(h > T(0.0))) return false;
                    Hi_p[0] = T(1.0) / h;
                    dp_p[0] = Hi_p[0] * b_p[0];
                } else {
                    for (int a = 0; a < 3; a++) Hpp_p[4 * a] += Dp_p[a] * mu;
                    if (!inv3_spd(Hpp_p, Hi_p)) return false;
                    for (int k = 0; k < 3; k++) {
                        T s_ = T(0.0);
                        for (int q = 0; q < 3; q++) s_ += Hi_p[3 * k + q] * b_p[q];
                        dp_p[k] = s_;
                    }
                }
                double tr = 0.0;
                for (int a = 0; a < pd; a++) {
                    if (!is_finite(dp_p[a])) return false;
                    gd += gp_p[a] * dp_p[a];
                    dd += Dp_p[a] * dp_p[a] * dp_p[a];
                    T x = cur.X[p * pd + a] + dp_p[a];
                    if (pd == 1 && x < rho_min) x = rho_min;
                    const T d = x - cur.X[p * pd + a];
                    sn += d * d;
                    xn += cur.X[p * pd + a] * cur.X[p * pd + a];
                    cand.X[p * pd + a] = x;
                    tr += to_d(Hi_p[a * pd + a]);
                }
                Pout.pts[p].sigma = tr > 0.0 ? std::sqrt(tr) : 0.0;
            }
            }
            *model = -T(0.5) * gd + T(0.5) * mu * dd;
            if (dd_out) *dd_out = dd;
            *step_norm = vsqrt(sn);
            *x_norm = vsqrt(xn);
        }
        solved_once = true;
        return true;
    }

    // ---- full-space Powell dogleg (Ceres-style: trust region over cameras AND points) ----------
    // After factor_dogleg: point GN steps dp_gn = (Hpp + mu Dp)^-1 (-gp - W^T dc_gn) and the Cauchy
    // curvature |J v|^2, v = g / diag(J^T J), over every residual. Outputs g.gn, |gn|_D^2, g.v.
    bool prep_full(T mu, KProblem &Pout, T *jv2_out, T *G2_out, T *gn2_out, T *gDg_out)
    {
        PhaseScope ph(PH_BA_BACKSUB);
        T jv2 = T(0.0), G2 = T(0.0), gn2 = T(0.0), gDg = T(0.0);
        for (int i = 0; i < N; i++) {
            if (!is_finite(dc_gn[i])) return false;
            G2 += gc[i] * dc_gn[i], gn2 += Dc[i] * dc_gn[i] * dc_gn[i], gDg += gc[i] * gc[i] / Dc[i];
        }
        for (int p = 0; p < np; p++) {
            T Hpp_p[9] = {}, b_p[3] = {}, Hi_p[9] = {}, vp[3] = {}, dp_p[3] = {};
            const T *gp = gp_all + (size_t)p * pd, *Dp = Dp_all + (size_t)p * pd;
            for (int a = 0; a < pd; a++) vp[a] = gp[a] / Dp[a];
            const int hc = pd == 1 ? pose_col[phost[p]] : -1;
            for (int j = pbeg[p]; j < pbeg[p + 1]; j++) {
                if (!obs_active(j)) continue;
                T r[2], Jt[12], Jh[12], Jp[6];
                if (!vis(cur, p, j, r, Jt, pd == 1 ? Jh : nullptr, Jp)) continue;
                const T w = huber_sqrt_w(r[0] * r[0] + r[1] * r[1], delta);
                if (w < T(1.0)) {
                    for (int k = 0; k < 12; k++) Jt[k] = Jt[k] * w;
                    if (pd == 1)
                        for (int k = 0; k < 12; k++) Jh[k] = Jh[k] * w;
                    for (int k = 0; k < 2 * pd; k++) Jp[k] = Jp[k] * w;
                }
                for (int a = 0; a < pd; a++)
                    for (int b = 0; b < pd; b++) Hpp_p[a * pd + b] += Jp[a] * Jp[b] + Jp[pd + a] * Jp[pd + b];
                T u0 = T(0.0), u1 = T(0.0), q0 = T(0.0), q1 = T(0.0);  // J dc_gn (camera part), J v
                for (int b = 0; b < pd; b++) q0 += Jp[b] * vp[b], q1 += Jp[pd + b] * vp[b];
                const int cols[2] = {pose_col[ocam[j]], hc};
                const T *Js[2] = {Jt, Jh};
                for (int s = 0; s < 2; s++) {
                    const int c = cols[s];
                    if (c < 0) continue;
                    for (int a = 0; a < 6; a++) {
                        const T va = gc[c + a] / Dc[c + a];
                        u0 += Js[s][a] * dc_gn[c + a], u1 += Js[s][6 + a] * dc_gn[c + a];
                        q0 += Js[s][a] * va, q1 += Js[s][6 + a] * va;
                    }
                }
                for (int b = 0; b < pd; b++) b_p[b] -= Jp[b] * u0 + Jp[pd + b] * u1;
                jv2 += q0 * q0 + q1 * q1;
            }
            for (int a = 0; a < pd; a++) b_p[a] -= gp[a];
            if (pd == 1) {
                const T h = Hpp_p[0] + Dp[0] * mu;
                if (!(h > T(0.0))) return false;
                Hi_p[0] = T(1.0) / h;
                dp_p[0] = Hi_p[0] * b_p[0];
            } else {
                for (int a = 0; a < 3; a++) Hpp_p[4 * a] += Dp[a] * mu;
                if (!inv3_spd(Hpp_p, Hi_p)) return false;
                for (int k = 0; k < 3; k++) dp_p[k] = Hi_p[3 * k] * b_p[0] + Hi_p[3 * k + 1] * b_p[1] + Hi_p[3 * k + 2] * b_p[2];
            }
            double tr = 0.0;
            for (int a = 0; a < pd; a++) {
                if (!is_finite(dp_p[a])) return false;
                dp_gn[(size_t)p * pd + a] = dp_p[a];
                G2 += gp[a] * dp_p[a], gn2 += Dp[a] * dp_p[a] * dp_p[a], gDg += gp[a] * vp[a];
                tr += to_d(Hi_p[a * pd + a]);
            }
            Pout.pts[p].sigma = tr > 0.0 ? std::sqrt(tr) : 0.0;
        }
        {
            PhaseScope ph2(PH_BA_IMU);
            auto vv = [&](int col, int k) { return col >= 0 ? gc[col + k] / Dc[col + k] : T(0.0); };
            for (const KImu &f : P.imus) {
                T r[15], Jpi[90], Jvi[135], Jpj[90], Jvj[135];
                imu(cur, f, r, Jpi, Jvi, Jpj, Jvj);
                T sw = T(1.0);
                if (f.huber > 0.0) {
                    T q = T(0.0);
                    for (int k = 0; k < 15; k++) q += r[k] * r[k];
                    sw = huber_sqrt_w(q, T(f.huber));
                }
                const int cols[4] = {pose_col[f.ci], vb_col[f.vi], pose_col[f.cj], vb_col[f.vj]};
                const int dims[4] = {6, 9, 6, 9};
                const T *Js[4] = {Jpi, Jvi, Jpj, Jvj};
                for (int i = 0; i < 15; i++) {
                    T u = T(0.0);
                    for (int b = 0; b < 4; b++)
                        if (cols[b] >= 0)
                            for (int k = 0; k < dims[b]; k++) u += Js[b][i * dims[b] + k] * vv(cols[b], k);
                    if (f.huber > 0.0) u = u * sw;
                    jv2 += u * u;
                }
            }
            for (const KImuRot &f : P.imu_rots) {
                T r[3], Jpi[18], Jvi[27], Jpj[18];
                imu_rot(cur, f, r, Jpi, Jvi, Jpj);
                const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
                const int ci = pose_col[f.ci], cj = pose_col[f.cj], vi = f.vi >= 0 ? vb_col[f.vi] : -1;
                for (int i = 0; i < 3; i++) {
                    T u = T(0);
                    for (int k = 0; k < 6; k++) u += Jpi[6 * i + k] * vv(ci, k) + Jpj[6 * i + k] * vv(cj, k);
                    if (vi >= 0)
                        for (int k = 6; k < 9; k++) u += Jvi[9 * i + k] * vv(vi, k);
                    u = u * sw;
                    jv2 += u * u;
                }
            }
            for (const KZupt &f : P.zupts) {
                const int c = vb_col[f.vb];
                if (c < 0) continue;
                const T *v = cur.vb + 9 * f.vb;
                const T w = T(f.w);
                const T sw = huber_sqrt_w(w * w * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]), T(f.huber));
                for (int k = 0; k < 3; k++) {
                    const T u = w * sw * vv(c, k);
                    jv2 += u * u;
                }
            }
            for (const KWheel &f : P.wheels) {
                T r[3], Jp[18], Jv[27];
                wheel(cur, f, r, Jp, Jv);
                const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
                const int pc = pose_col[f.cam], vc = vb_col[f.vb];
                for (int i = 0; i < 3; i++) {
                    T u = T(0.0);
                    for (int k = 0; k < 6; k++) u += Jp[6 * i + k] * vv(pc, k);
                    for (int k = 0; k < 9; k++) u += Jv[9 * i + k] * vv(vc, k);
                    u = u * sw;
                    jv2 += u * u;
                }
            }
            for (const KWheelRel &f : P.wrels) {
                T r[3], Jpi[18], Jpj[18];
                wrel(cur, f, r, Jpi, Jpj);
                const T sw = huber_sqrt_w(r[0] * r[0] + r[1] * r[1] + r[2] * r[2], T(f.huber));
                const int ci = pose_col[f.ci], cj = pose_col[f.cj];
                for (int i = 0; i < 3; i++) {
                    T u = T(0.0);
                    for (int k = 0; k < 6; k++) u += Jpi[6 * i + k] * vv(ci, k) + Jpj[6 * i + k] * vv(cj, k);
                    u = u * sw;
                    jv2 += u * u;
                }
            }
        }
        *jv2_out = jv2, *G2_out = G2, *gn2_out = gn2, *gDg_out = gDg;
        return is_finite(jv2) && is_finite(G2) && is_finite(gn2);
    }

    // cand = cur + wa * sd + wb * gn over all parameters (sd = -alpha g / diag(J^T J))
    bool apply_full(T wa, T wb, T alpha, T *step_norm, T *x_norm)
    {
        PhaseScope ph(PH_BA_BACKSUB);
        for (int i = 0; i < N; i++) {
            dc[i] = -wa * alpha * gc[i] / Dc[i] + wb * dc_gn[i];
            if (!is_finite(dc[i])) return false;
        }
        T sn = T(0.0), xn = T(0.0);
        for (int c = 0; c < nc; c++) {
            for (int k = 0; k < 9; k++) cand.R[9 * c + k] = cur.R[9 * c + k];
            for (int k = 0; k < 3; k++) cand.t[3 * c + k] = cur.t[3 * c + k];
            xn += T(1.0);
            for (int k = 0; k < 3; k++) xn += cur.t[3 * c + k] * cur.t[3 * c + k];
            const int col = pose_col[c];
            if (col < 0) continue;
            for (int k = 0; k < 3; k++) cand.t[3 * c + k] = cur.t[3 * c + k] + dc[col + k];
            rotate_right(cand.R + 9 * c, dc + col + 3);
            for (int k = 0; k < 6; k++) sn += dc[col + k] * dc[col + k];
        }
        for (int v = 0; v < nv; v++) {
            const int col = vb_col[v];
            for (int k = 0; k < 9; k++) {
                const T d = col >= 0 ? dc[col + k] : T(0.0);
                cand.vb[9 * v + k] = cur.vb[9 * v + k] + d;
                sn += d * d;
                xn += cur.vb[9 * v + k] * cur.vb[9 * v + k];
            }
        }
        for (size_t i = 0; i < (size_t)np * pd; i++) {
            const T d = -wa * alpha * gp_all[i] / Dp_all[i] + wb * dp_gn[i];
            if (!is_finite(d)) return false;
            T x = cur.X[i] + d;
            if (pd == 1 && x < rho_min) x = rho_min;
            const T dx = x - cur.X[i];
            sn += dx * dx;
            xn += cur.X[i] * cur.X[i];
            cand.X[i] = x;
        }
        *step_norm = vsqrt(sn);
        *x_norm = vsqrt(xn);
        return true;
    }
};

template <class T>
St<T> alloc_state(Arena &a, int nc, int nv, int np, int pd)
{
    St<T> s;
    s.R = a.array<T>(9 * nc), s.t = a.array<T>(3 * nc), s.vb = a.array<T>(9 * nv), s.X = a.array<T>((size_t)pd * np);
    return s;
}

}  // namespace

template <class T>
KResult ba_solve(KProblem &P, const KOptions &opt)
{
    KResult res;
    Ba<T> B(P);
    B.nc = (int)P.cams.size(), B.nv = (int)P.vbs.size(), B.np = (int)P.pts.size(), B.no = (int)P.obs.size(), B.pd = P.point_dim;
    const int nc = B.nc, nv = B.nv, np = B.np, no = B.no, pd = B.pd;
    // reduced system layout: free velocity / bias blocks (9, block-tridiagonal) first,
    // then free poses (6, dense covisibility) so envelope LDL^T keeps the vb rows banded.
    int N = 0, n_vb_free = 0, n_pf = 0;
    for (int v = 0; v < nv; v++)
        if (P.vbs[v].free) N += 9, n_vb_free++;
    for (int c = 0; c < nc; c++)
        if (P.cams[c].pose_free) N += 6, n_pf++;
    B.N = N;
    B.n_pf = n_pf;
    B.pose_base = 9 * n_vb_free;
    B.use_bblk = (!opt.dogleg && pd == 3 && n_pf > 0 && n_pf <= 32);
    res.n_dim = N;
    int no_free = 0;
    for (const KObs &o : P.obs)
        if (P.cams[o.cam].pose_free) no_free++;
    B.no_free = no_free;
    const bool any_right = std::any_of(P.obs.begin(), P.obs.end(), [](const KObs &o) { return o.right != 0; });
    const int max_pobs = std::min(no, any_right ? 2 * nc : nc);  // stereo: left + right per camera
    const size_t n_pack = (size_t)N * (size_t)(N + 1) / 2;
    size_t obs_bytes = 0;
    // M7-11a compact streaming arena layout (no Hcc/Wt/Hpp/Hinv/gp/Dp/Wh/dp/opt/owt/os!)
    auto layout = [&](Arena &a) {
        B.cur = alloc_state<T>(a, nc, nv, np, pd);
        B.cand = alloc_state<T>(a, nc, nv, np, pd);
        B.pbeg = a.array<int>(np + 1);
        B.phost = pd == 1 ? a.array<int>(np) : nullptr;
        B.pb = pd == 1 ? a.array<T>(3 * (size_t)np) : nullptr;
        B.pose_col = a.array<int>(nc), B.vb_col = a.array<int>(nv), B.env = a.array<int>(N);
        B.S = a.array<T>(n_pack);
        B.gc = a.array<T>(N), B.Dc = a.array<T>(N), B.rhs = a.array<T>(N), B.sc = a.array<T>(N);
        B.ftmp = a.array<T>(N), B.fd = a.array<T>(N), B.finv = a.array<T>(N), B.dc = a.array<T>(N);
        if (opt.dogleg) B.dc_gn = a.array<T>(N), B.dc_sd = a.array<T>(N);
        if (opt.dogleg && opt.dl_full && N > 0)
            B.gp_all = a.array<T>((size_t)np * pd), B.Dp_all = a.array<T>((size_t)np * pd), B.dp_gn = a.array<T>((size_t)np * pd);
        B.lcol = a.array<int>(max_pobs + 1);
        B.wtmp = a.array<T>((size_t)(max_pobs + 1) * 6 * pd);
        if (B.use_bblk) {
            const size_t n_blk = (size_t)n_pf * (size_t)(n_pf + 1) / 2;
            B.pose_idx = a.array<int>(nc);
            B.Bblk = a.array<T>(n_blk * 36);
            B.vtmp = a.array<T>((size_t)(max_pobs + 1) * 18);
            B.bs_beg = a.array<int>(np + 1);
            B.bs_gp = a.array<T>((size_t)np * 3);
            B.bs_Dp = a.array<T>((size_t)np * 3);
            B.bs_Hi = a.array<T>((size_t)np * 6);
        }
        const size_t before_obs = a.used;
        B.ocam = a.array<uint16_t>(no);
        B.oact_oct = a.array<uint8_t>(no);
        B.ou = a.array<T>(no), B.ov = a.array<T>(no);
        if (B.use_bblk) {
            B.bs_ia = a.array<uint8_t>(no_free + 1);
            B.bs_J = a.array<T>((size_t)(no_free + 1) * 18);
        }
        obs_bytes = a.used - before_obs;
    };
    Arena dry;
    dry.init(nullptr, std::numeric_limits<size_t>::max() / 2);
    layout(dry);
    Arena &A = global_arena(dry.used + 4096);
    const size_t mark = A.mark();
    const size_t peak0 = A.peak;
    A.reset_peak();
    layout(A);
    res.arena_bytes = A.peak - mark;
    res.idm_bytes = res.arena_bytes > obs_bytes ? (res.arena_bytes - obs_bytes) : 0;
    if (A.peak > kstats().arena_peak) kstats().arena_peak = A.peak;
    A.peak = std::max(A.peak, peak0);

    B.fx = T(P.fx), B.fy = T(P.fy), B.cx = T(P.cx), B.cy = T(P.cy), B.delta = T(P.huber), B.rho_min = T(P.rho_min);
    for (int k = 0; k < 9; k++) B.Rrl[k] = T(P.R_rl[k]);
    for (int k = 0; k < 3; k++) B.trl[k] = T(P.t_rl[k]);
    {
        int col = 0;
        for (int v = 0; v < nv; v++) {
            B.vb_col[v] = P.vbs[v].free ? col : -1;
            if (P.vbs[v].free) col += 9;
        }
        int pidx = 0;
        for (int c = 0; c < nc; c++) {
            B.pose_col[c] = P.cams[c].pose_free ? col : -1;
            if (B.pose_idx) B.pose_idx[c] = P.cams[c].pose_free ? pidx++ : -1;
            if (P.cams[c].pose_free) col += 6;
        }
    }
    // local origin: first free camera centre (else first camera)
    {
        int c0 = 0;
        for (int c = 0; c < nc; c++)
            if (P.cams[c].pose_free) {
                c0 = c;
                break;
            }
        if (nc > 0) {
            const KCam &k = P.cams[c0];
            for (int i = 0; i < 3; i++) B.o[i] = -(k.R[i] * k.t[0] + k.R[3 + i] * k.t[1] + k.R[6 + i] * k.t[2]);
        }
    }
    for (int c = 0; c < nc; c++) {
        const KCam &k = P.cams[c];
        for (int i = 0; i < 9; i++) B.cur.R[9 * c + i] = T(k.R[i]);
        for (int i = 0; i < 3; i++)  // t' = t + R o
            B.cur.t[3 * c + i] = T(k.t[i] + k.R[3 * i] * B.o[0] + k.R[3 * i + 1] * B.o[1] + k.R[3 * i + 2] * B.o[2]);
    }
    for (int v = 0; v < nv; v++)
        for (int i = 0; i < 9; i++) B.cur.vb[9 * v + i] = T(P.vbs[v].x[i]);
    for (int p = 0; p < np; p++) {
        const KPoint &q = P.pts[p];
        if (pd == 3) {
            for (int i = 0; i < 3; i++) B.cur.X[3 * p + i] = T(q.X[i] - B.o[i]);
        } else {
            B.cur.X[p] = T(q.rho);
            B.phost[p] = q.host;
            for (int i = 0; i < 3; i++) B.pb[3 * p + i] = T(q.b[i]);
        }
    }
    for (int p = 0; p <= np; p++) B.pbeg[p] = 0;
    for (const KObs &o : P.obs) B.pbeg[o.pt + 1]++;
    for (int p = 0; p < np; p++) B.pbeg[p + 1] += B.pbeg[p];
    double os_lut_d[64];
    B.n_os_lut = 0;
    for (int j = 0; j < no; j++) {
        const KObs &o = P.obs[j];
        B.ocam[j] = (uint16_t)o.cam;
        B.ou[j] = T(o.u), B.ov[j] = T(o.v);
        int oi = -1;
        for (int k = 0; k < B.n_os_lut; k++)
            if (std::abs(os_lut_d[k] - o.inv_s) <= 1e-12) {
                oi = k;
                break;
            }
        if (oi < 0 && B.n_os_lut < 64) {
            oi = B.n_os_lut++;
            os_lut_d[oi] = o.inv_s;
            B.os_lut[oi] = T(o.inv_s);
        }
        if (oi < 0) oi = 0;
        B.oact_oct[j] = (uint8_t)((o.active ? 0x80u : 0x00u) | (o.right ? 0x40u : 0x00u) | (uint8_t)oi);
    }

    T cost;
    if (!B.cost(B.cur, &cost)) {
        res.message = "initial cost not evaluable";
        A.release(mark);
        return res;
    }
    res.cost0 = to_d(cost);
    T radius = T(opt.initial_radius), decrease = T(2.0);
    int invalid_run = 0;
    res.usable = true;
    res.message = "max iterations";
    // Closed-form op estimate per iteration for max_ops budget (matches f32/f64/f32c identically)
    const long long ops_per_iter =
        (long long)no * (pd == 3 ? 450 : 520) + (long long)no_free * (pd == 3 ? 900 : 350) + (long long)N * N * N / 6 + 1;
    long long ops_est = 0;
    if (opt.dogleg) {
        // Powell Dogleg trust-region: factors Schur/LDLT ONCE per accepted state; rejected steps
        // shrink trust radius delta and re-blend h_sd / h_gn in O(N) without re-factoring S.
        // GN damping: a near-singular point block (low-parallax Hpp) fails the factorization; shrinking
        // delta alone never changes it, so raise mu_gn and refactor (decays back after accepted steps)
        const T mu_gn_min = T(1e-6), mu_gn_max = T(1e2);
        T mu_gn = mu_gn_min;
        T delta = T(1e2);
        bool need_factor = true, delta_set = false;
        int reject_run = 0;
        T gn_norm = T(0.0), sd_norm = T(0.0), gmax = T(0.0), mq[4] = {};
        // full-space mode: trust region in D = diag(J^T J) norm over all parameters; exact quadratic model
        // from scalars fG = {g.sd, g.gn}, fQ = {sd'H sd, sd'H gn, gn'H gn}, fSG = <sd, gn>_D
        const bool full = opt.dl_full && N > 0;
        T alpha = T(0.0), gn2 = T(0.0), fG1 = T(0.0), fG2 = T(0.0), fQ11 = T(0.0), fQ12 = T(0.0), fQ22 = T(0.0), fSG = T(0.0);
        while (res.iterations < opt.max_iters) {
            if (opt.max_ops > 0 && res.iterations > 0 && ops_est >= opt.max_ops) {
                res.message = "max ops";
                break;
            }
            res.iterations++;
            if (need_factor) {
                ops_est += ops_per_iter;
                res.dl[0]++;
                bool fok = B.factor_dogleg(mu_gn, &gmax, &gn_norm, &sd_norm, mq);
                if (gmax <= T(opt.gradient_tol)) {
                    res.message = "gradient tolerance";
                    break;
                }
                if (fok && full) {
                    T jv2 = T(0.0), gDg = T(0.0);
                    fok = B.prep_full(mu_gn, P, &jv2, &fG2, &gn2, &gDg);
                    if (fok) {
                        alpha = jv2 > T(1e-30) ? gDg / jv2 : T(0.0);
                        gn_norm = vsqrt(gn2), sd_norm = alpha * vsqrt(gDg);
                        fG1 = -alpha * gDg, fQ11 = alpha * gDg;
                        fQ22 = -fG2 - mu_gn * gn2;
                        fQ12 = alpha * gDg + mu_gn * alpha * fG2;
                        fSG = -alpha * fG2;
                    }
                }
                if (!fok) {
                    res.invalid++;
                    if (++invalid_run >= opt.max_invalid) {
                        res.usable = false;
                        res.message = "too many consecutive invalid steps";
                        break;
                    }
                    delta = delta * T(0.25);
                    mu_gn = vmin(mu_gn_max, mu_gn * T(10.0));
                    continue;
                }
                need_factor = false;
                if (!delta_set && gn_norm > T(0.0)) {
                    delta_set = true;
                    if (opt.dl_init == 1) delta = vmax(T(1e-3), T(0.1) * gn_norm);
                    else if (opt.dl_init == 2) delta = T(opt.dl_init_radius);
                    else delta = vmax(T(1.0), gn_norm);
                }
            }
            T step_s_norm = T(0.0), wa = T(0.0), wb = T(0.0);  // dc = wa*sd + wb*gn
            const bool pure_gn = gn_norm <= delta;
            T model = T(0.0), sn = T(0.0), xn = T(0.0), dd = T(0.0);
            bool bok = false;
            if (full) {
                if (pure_gn) wb = T(1.0), step_s_norm = gn_norm;
                else if (sd_norm >= delta && sd_norm > T(0.0)) wa = delta / sd_norm, step_s_norm = delta;
                else {
                    const T sd2 = sd_norm * sd_norm;
                    const T a = gn2 - T(2.0) * fSG + sd2, b = fSG - sd2, c = sd2 - delta * delta;
                    const T disc = vmax(T(0.0), b * b - a * c);
                    const T beta = a > T(1e-30) ? ((-b + vsqrt(disc)) / a) : T(0.0);
                    wa = T(1.0) - beta, wb = beta, step_s_norm = delta;
                }
                bok = B.apply_full(wa, wb, alpha, &sn, &xn);
                model = -(wa * fG1 + wb * fG2) - T(0.5) * (wa * wa * fQ11 + T(2.0) * wa * wb * fQ12 + wb * wb * fQ22);
            } else {
                if (pure_gn) {
                    for (int i = 0; i < N; i++) B.dc[i] = B.dc_gn[i];
                    step_s_norm = gn_norm;
                    wb = T(1.0);
                } else if (sd_norm >= delta && sd_norm > T(0.0)) {
                    const T k = delta / sd_norm;
                    for (int i = 0; i < N; i++) B.dc[i] = k * B.dc_sd[i];
                    step_s_norm = delta;
                    wa = k;
                } else {
                    T a = T(0.0), b = T(0.0), c = sd_norm * sd_norm - delta * delta;
                    for (int i = 0; i < N; i++) {
                        const T inv_sc = T(1.0) / B.sc[i];
                        const T s_i = B.dc_sd[i] * inv_sc;
                        const T d_i = (B.dc_gn[i] - B.dc_sd[i]) * inv_sc;
                        a += d_i * d_i;
                        b += s_i * d_i;
                    }
                    const T disc = vmax(T(0.0), b * b - a * c);
                    const T beta = a > T(1e-30) ? ((-b + vsqrt(disc)) / a) : T(0.0);
                    for (int i = 0; i < N; i++) B.dc[i] = B.dc_sd[i] + beta * (B.dc_gn[i] - B.dc_sd[i]);
                    step_s_norm = delta;
                    wa = T(1.0) - beta, wb = beta;
                }
                bok = B.backsub_apply(mu_gn, P, &model, &sn, &xn, &dd);
                // backsub's -0.5 g.d + 0.5 mu d'Dd identity holds only for the pure GN step; SD / blended
                // steps need the full quadratic (S gn = -g gives gn'S gn = -g.gn, sd'S gn = -g.sd)
                if (bok && !pure_gn)
                    model = mq[0] - (wa * mq[1] + wb * mq[2]) - T(0.5) * (wa * wa * mq[3] - T(2.0) * wa * wb * mq[1] - wb * wb * mq[2]) +
                            T(0.5) * mu_gn * dd;
            }
            const int kind = pure_gn ? 0 : (wb > T(0.0) ? 1 : 2);
            res.dl[1 + kind]++;
            if (!bok || !(model > T(0.0)) || !is_finite(model)) {
                delta = delta * T(0.5);
                if (delta < T(1e-8)) {
                    res.message = "radius underflow";
                    break;
                }
                continue;
            }
            invalid_run = 0;
            if (opt.model_stop > 0.0 && model <= T(opt.model_stop) * cost) {
                res.message = "model stop";
                break;
            }
            if (sn <= T(opt.parameter_tol) * (xn + T(opt.parameter_tol))) {
                res.message = "parameter tolerance";
                break;
            }
            T new_cost;
            const bool valid = B.cost(B.cand, &new_cost);
            if (valid) {
                const T change = cost - new_cost;
                if (vabs(change) <= T(opt.function_tol) * cost) {
                    res.message = "function tolerance";
                    break;
                }
            }
            const T quality = valid ? (cost - new_cost) / model : T(-1.0);
            const bool accept = valid && quality > T(kMinRelDecrease);
            T cam2 = T(0.0);
            for (int i = 0; i < N; i++) cam2 += B.dc[i] * B.dc[i];
            const T pt2 = vmax(T(0.0), sn * sn - cam2);
            if (accept) res.dl[kind == 0 ? 4 : 5]++;
            else {
                if (!(quality > T(0.0))) res.dl[6]++;
                if (pt2 > cam2) res.dl[7]++;
                if (res.successful == 0 && res.dl[1] + res.dl[2] + res.dl[3] == 1) res.dl[8]++;
            }
            if (opt.dl_trace)
                std::fprintf(stderr, "dlit %d %c d %.3g gn %.3g sd %.3g rho %.3g cam %.3g pt %.3g mu %.1e %s\n", res.iterations, "GBS"[kind],
                             to_d(delta), to_d(gn_norm), to_d(sd_norm), to_d(quality), std::sqrt(to_d(cam2)), std::sqrt(to_d(pt2)),
                             to_d(mu_gn), accept ? "acc" : "rej");
            if (accept) {
                std::swap(B.cur, B.cand);
                cost = new_cost;
                if (quality > T(0.75)) delta = vmax(delta, T(opt.dl_grow) * step_s_norm);
                else if (quality < T(0.25)) delta = delta * T(0.5);
                if (delta > T(kMaxRadius)) delta = T(kMaxRadius);
                mu_gn = vmax(mu_gn_min, mu_gn * T(0.1));
                res.successful++;
                need_factor = true;
                reject_run = 0;
            } else {
                delta = delta * T(0.5);
                if (delta < T(1e-8)) {
                    res.message = "radius underflow";
                    break;
                }
                // delta only bounds the camera step; points still take the back-substituted Newton step
                // with mu_gn damping, so a bad low-parallax point keeps failing. Raise mu_gn and refactor.
                if (opt.dl_rej_raise > 0 && ++reject_run >= opt.dl_rej_raise) {
                    mu_gn = vmin(mu_gn_max, vmax(T(opt.dl_mu_floor), mu_gn * T(10.0)));
                    need_factor = true;
                    reject_run = 0;
                    res.dl[9]++;
                }
            }
        }
    } else while (res.iterations < opt.max_iters) {
        if (opt.max_ops > 0 && res.iterations > 0 && ops_est >= opt.max_ops) {
            res.message = "max ops";
            break;
        }
        res.iterations++;
        ops_est += ops_per_iter;
        T model = T(0.0), gmax = T(0.0), sn = T(0.0), xn = T(0.0);
        const bool ok = B.solve_streaming(radius, P, &model, &gmax, &sn, &xn);
        if (gmax <= T(opt.gradient_tol)) {
            res.message = "gradient tolerance";
            break;
        }
        if (!ok || !(model > T(0.0)) || !is_finite(model)) {
            res.invalid++;
            if (++invalid_run >= opt.max_invalid) {
                res.usable = false;
                res.message = "too many consecutive invalid steps";
                break;
            }
            radius = radius / decrease, decrease = decrease * T(2.0);
            continue;
        }
        invalid_run = 0;
        if (opt.model_stop > 0.0 && model <= T(opt.model_stop) * cost) {
            res.message = "model stop";
            break;
        }
        if (sn <= T(opt.parameter_tol) * (xn + T(opt.parameter_tol))) {
            res.message = "parameter tolerance";
            break;
        }
        T new_cost;
        const bool valid = B.cost(B.cand, &new_cost);
        if (valid) {
            const T change = cost - new_cost;
            if (vabs(change) <= T(opt.function_tol) * cost) {
                res.message = "function tolerance";
                break;
            }
        }
        const T quality = valid ? (cost - new_cost) / model : T(-1.0);
        if (valid && quality > T(kMinRelDecrease)) {
            std::swap(B.cur, B.cand);
            cost = new_cost;
            const T q2 = T(2.0) * quality - T(1.0);
            radius = radius / vmax(T(1.0 / 3.0), T(1.0) - q2 * q2 * q2);
            if (radius > T(kMaxRadius)) radius = T(kMaxRadius);
            decrease = T(2.0);
            res.successful++;
        } else {
            radius = radius / decrease, decrease = decrease * T(2.0);
            if (radius < T(kMinRadius)) {
                res.message = "radius underflow";
                break;
            }
        }
    }
    res.cost1 = to_d(cost);
    if (opt.compute_ba_sigma && res.usable && N > 0) {
        T m_, g_, s_, x_;
        B.solve_streaming(T(1e6), P, &m_, &g_, &s_, &x_, true);
    }
    // write back (world frame)
    for (int c = 0; c < nc; c++) {
        KCam &k = P.cams[c];
        if (!k.pose_free) continue;
        for (int i = 0; i < 9; i++) k.R[i] = to_d(B.cur.R[9 * c + i]);
        for (int i = 0; i < 3; i++)  // t = t' - R o
            k.t[i] = to_d(B.cur.t[3 * c + i]) - (k.R[3 * i] * B.o[0] + k.R[3 * i + 1] * B.o[1] + k.R[3 * i + 2] * B.o[2]);
    }
    for (int v = 0; v < nv; v++)
        if (P.vbs[v].free)
            for (int i = 0; i < 9; i++) P.vbs[v].x[i] = to_d(B.cur.vb[9 * v + i]);
    for (int p = 0; p < np; p++) {
        if (pd == 3)
            for (int i = 0; i < 3; i++) P.pts[p].X[i] = to_d(B.cur.X[3 * p + i]) + B.o[i];
        else P.pts[p].rho = to_d(B.cur.X[p]);
    }
    A.release(mark);
    return res;
}

// ---- pose-only ---------------------------------------------------------------------------
namespace {
template <class T>
struct Po {
    const KPoseProblem &P;
    int n;
    T fx, fy, cx, cy, delta;
    T *X, *u, *v, *s;
    unsigned char *act, *bo;  // bo: 1 bearing-only, 2 stereo right observation
    T R[9], t[3], Rc[9], tc[3];
    T Rrl[9], trl[3];
    T H[36], g[6], D[6], d[6];
    KPosePrior pr;  // prior with the centre in the local frame
    bool has_prior = false;
    explicit Po(const KPoseProblem &p) : P(p) {}

    bool res(const T *R_, const T *t_, int i, T *r, T *J) const
    {
        const T *Xw = X + 3 * i;
        T Xc[3];
        mv(R_, Xw, Xc);
        const bool is_bo = bo && bo[i] == 1;
        const bool rt = bo && bo[i] == 2;
        if (!is_bo)
            for (int k = 0; k < 3; k++) Xc[k] = Xc[k] + t_[k];
        if (!(Xc[2] > T(1e-9))) return false;
        if (rt) {
            T Xr[3];
            mv(Rrl, Xc, Xr);
            for (int k = 0; k < 3; k++) Xc[k] = Xr[k] + trl[k];
            if (!(Xc[2] > T(1e-9))) return false;
        }
        T P2[6];
        visual_residual(P.spherical, fx, fy, cx, cy, Xc, u[i], v[i], s[i], r, J ? P2 : nullptr);
        if (!J) return true;
        if (rt) {
            T Q[6];
            for (int a = 0; a < 2; a++)
                for (int k = 0; k < 3; k++) Q[3 * a + k] = P2[3 * a] * Rrl[k] + P2[3 * a + 1] * Rrl[3 + k] + P2[3 * a + 2] * Rrl[6 + k];
            for (int k = 0; k < 6; k++) P2[k] = Q[k];
        }
        T PR[6], Sx[9];
        for (int a = 0; a < 2; a++)
            for (int k = 0; k < 3; k++) PR[3 * a + k] = P2[3 * a] * R_[k] + P2[3 * a + 1] * R_[3 + k] + P2[3 * a + 2] * R_[6 + k];
        skew(Xw, Sx);
        for (int a = 0; a < 2; a++)
            for (int k = 0; k < 3; k++) {
                J[6 * a + k] = is_bo ? T(0.0) : P2[3 * a + k];
                J[6 * a + 3 + k] = -(PR[3 * a] * Sx[k] + PR[3 * a + 1] * Sx[3 + k] + PR[3 * a + 2] * Sx[6 + k]);
            }
        return true;
    }
    // prior residual r[6], J (6x6)
    void prior(const T *R_, const T *t_, T *r, T *J) const
    {
        const KPosePrior &q = pr;
        T Rp[9], M[9], er[3], c[3];
        for (int k = 0; k < 9; k++) Rp[k] = T(q.R[k]);
        mtm(Rp, R_, M);
        so3_log(M, er);
        mtv(R_, t_, c);
        for (int k = 0; k < 3; k++) c[k] = -c[k];
        const T wr = T(q.wr), wp = T(q.wp);
        for (int k = 0; k < 3; k++) r[k] = wr * er[k], r[3 + k] = wp * (c[k] - T(q.c[k]));
        if (!J) return;
        T Se[9], Sc[9];
        skew(er, Se);
        skew(c, Sc);
        for (int i = 0; i < 3; i++)
            for (int k = 0; k < 3; k++) {
                J[6 * i + k] = T(0.0);
                J[6 * i + 3 + k] = wr * (T(i == k ? 1.0 : 0.0) + T(0.5) * Se[3 * i + k]);
                J[6 * (3 + i) + k] = -wp * R_[3 * k + i];
                J[6 * (3 + i) + 3 + k] = wp * Sc[3 * i + k];
            }
    }
    bool cost(const T *R_, const T *t_, T *out) const
    {
        T total = T(0.0);
        for (int i = 0; i < n; i++) {
            if (!act[i]) continue;
            T r[2];
            if (!res(R_, t_, i, r, nullptr)) return false;
            total += huber_rho(r[0] * r[0] + r[1] * r[1], delta);
        }
        if (has_prior) {
            T r[6];
            prior(R_, t_, r, nullptr);
            for (int k = 0; k < 6; k++) total += r[k] * r[k];
        }
        *out = T(0.5) * total;
        return is_finite(*out);
    }
    void linearize()
    {
        for (int k = 0; k < 36; k++) H[k] = T(0.0);
        for (int k = 0; k < 6; k++) g[k] = T(0.0);
        for (int i = 0; i < n; i++) {
            if (!act[i]) continue;
            T r[2], J[12];
            if (!res(R, t, i, r, J)) continue;
            const T w = huber_sqrt_w(r[0] * r[0] + r[1] * r[1], delta);
            if (w < T(1.0)) {
                r[0] = r[0] * w, r[1] = r[1] * w;
                for (int k = 0; k < 12; k++) J[k] = J[k] * w;
            }
            for (int a = 0; a < 6; a++) {
                g[a] += J[a] * r[0] + J[6 + a] * r[1];
                for (int b = a; b < 6; b++) H[6 * a + b] += J[a] * J[b] + J[6 + a] * J[6 + b];
            }
        }
        if (has_prior) {
            T r[6], J[36];
            prior(R, t, r, J);
            for (int a = 0; a < 6; a++) {
                T s_ = T(0.0);
                for (int k = 0; k < 6; k++) s_ += J[6 * k + a] * r[k];
                g[a] += s_;
                for (int b = a; b < 6; b++) {
                    T h = T(0.0);
                    for (int k = 0; k < 6; k++) h += J[6 * k + a] * J[6 * k + b];
                    H[6 * a + b] += h;
                }
            }
        }
        for (int a = 0; a < 6; a++) D[a] = clampd(H[7 * a]);
    }
};
}  // namespace

template <class T>
KResult pose_solve(KPoseProblem &P, const KOptions &opt)
{
    PhaseScope ph(PH_POSE_ONLY);
    KResult res;
    Po<T> B(P);
    B.n = (int)P.obs.size();
    const int n = B.n;
    Arena &A = global_arena(size_t(n) * 64 + 4096);
    const size_t mark = A.mark();
    B.X = A.array<T>(3 * (size_t)n), B.u = A.array<T>(n), B.v = A.array<T>(n), B.s = A.array<T>(n);
    B.act = A.array<unsigned char>(n);
    B.bo = A.array<unsigned char>(n);
    res.arena_bytes = A.used - mark;
    if (A.peak > kstats().arena_peak) kstats().arena_peak = A.peak;
    res.n_dim = 6;
    B.fx = T(P.fx), B.fy = T(P.fy), B.cx = T(P.cx), B.cy = T(P.cy), B.delta = T(P.huber);
    for (int k = 0; k < 9; k++) B.Rrl[k] = T(P.R_rl[k]);
    for (int k = 0; k < 3; k++) B.trl[k] = T(P.t_rl[k]);
    // local origin at the camera centre: X' = X - c, t' = t + R c = 0 (bearing-only: X is unit dir, unshifted)
    double c[3];
    for (int i = 0; i < 3; i++) c[i] = -(P.R[i] * P.t[0] + P.R[3 + i] * P.t[1] + P.R[6 + i] * P.t[2]);
    for (int i = 0; i < n; i++) {
        B.bo[i] = (unsigned char)(P.obs[i].bearing_only ? 1 : P.obs[i].right ? 2 : 0);
        for (int k = 0; k < 3; k++) B.X[3 * i + k] = T(P.obs[i].bearing_only ? P.obs[i].X[k] : (P.obs[i].X[k] - c[k]));
        B.u[i] = T(P.obs[i].u), B.v[i] = T(P.obs[i].v), B.s[i] = T(P.obs[i].inv_s), B.act[i] = (unsigned char)(P.obs[i].active != 0);
    }
    for (int k = 0; k < 9; k++) B.R[k] = T(P.R[k]);
    for (int k = 0; k < 3; k++) B.t[k] = T(P.t[k] + P.R[3 * k] * c[0] + P.R[3 * k + 1] * c[1] + P.R[3 * k + 2] * c[2]);
    B.pr = P.prior;
    for (int k = 0; k < 3; k++) B.pr.c[k] = P.prior.c[k] - c[k];
    B.has_prior = P.prior.wr > 0 && P.prior.wp > 0;

    T cost;
    if (!B.cost(B.R, B.t, &cost)) {
        res.message = "initial cost not evaluable";
        A.release(mark);
        return res;
    }
    res.cost0 = to_d(cost);
    B.linearize();
    T radius = T(opt.initial_radius), decrease = T(2.0);
    int invalid_run = 0;
    res.usable = true;
    res.message = "max iterations";
    while (res.iterations < opt.max_iters) {
        res.iterations++;
        const T mu = T(1.0) / radius;
        T M[36], inv_d[6], tmp[6], dd_[6];
        for (int k = 0; k < 36; k++) M[k] = B.H[k];
        for (int a = 0; a < 6; a++) M[7 * a] += B.D[a] * mu, B.d[a] = -B.g[a];
        bool ok = ldlt_factor(6, M, inv_d, tmp, dd_) == 0;
        T model = T(0.0);
        if (ok) {
            ldlt_solve(6, M, inv_d, B.d);
            T gd = T(0.0), dd = T(0.0);
            for (int a = 0; a < 6; a++) gd += B.g[a] * B.d[a], dd += B.D[a] * B.d[a] * B.d[a], ok = ok && is_finite(B.d[a]);
            model = -T(0.5) * gd + T(0.5) * mu * dd;
        }
        if (!ok || !(model > T(0.0))) {
            res.invalid++;
            if (++invalid_run >= opt.max_invalid) {
                res.usable = false;
                res.message = "too many consecutive invalid steps";
                break;
            }
            radius = radius / decrease, decrease = decrease * T(2.0);
            continue;
        }
        invalid_run = 0;
        for (int k = 0; k < 9; k++) B.Rc[k] = B.R[k];
        for (int k = 0; k < 3; k++) B.tc[k] = B.t[k] + B.d[k];
        rotate_right(B.Rc, B.d + 3);
        T sn = T(0.0), xn = T(1.0);
        for (int a = 0; a < 6; a++) sn += B.d[a] * B.d[a];
        for (int k = 0; k < 3; k++) xn += B.t[k] * B.t[k];
        if (vsqrt(sn) <= T(opt.parameter_tol) * (vsqrt(xn) + T(opt.parameter_tol))) {
            res.message = "parameter tolerance";
            break;
        }
        T new_cost;
        const bool valid = B.cost(B.Rc, B.tc, &new_cost);
        if (valid && vabs(cost - new_cost) <= T(opt.function_tol) * cost) {
            res.message = "function tolerance";
            break;
        }
        const T quality = valid ? (cost - new_cost) / model : T(-1.0);
        if (valid && quality > T(kMinRelDecrease)) {
            for (int k = 0; k < 9; k++) B.R[k] = B.Rc[k];
            for (int k = 0; k < 3; k++) B.t[k] = B.tc[k];
            cost = new_cost;
            const T q2 = T(2.0) * quality - T(1.0);
            radius = radius / vmax(T(1.0 / 3.0), T(1.0) - q2 * q2 * q2);
            if (radius > T(kMaxRadius)) radius = T(kMaxRadius);
            decrease = T(2.0);
            res.successful++;
            B.linearize();
            T gm = T(0.0);
            for (int a = 0; a < 6; a++) gm = vmax(gm, vabs(B.g[a]));
            if (gm <= T(opt.gradient_tol)) {
                res.message = "gradient tolerance";
                break;
            }
        } else {
            radius = radius / decrease, decrease = decrease * T(2.0);
            if (radius < T(kMinRadius)) {
                res.message = "radius underflow";
                break;
            }
        }
    }
    res.cost1 = to_d(cost);
    for (int k = 0; k < 9; k++) P.R[k] = to_d(B.R[k]);
    for (int k = 0; k < 3; k++) P.t[k] = to_d(B.t[k]) - (P.R[3 * k] * c[0] + P.R[3 * k + 1] * c[1] + P.R[3 * k + 2] * c[2]);
    A.release(mark);
    return res;
}

// ---- test hooks ------------------------------------------------------------------------
namespace {
template <class T>
struct Hook {
    std::vector<T> R, t, vb, X, ou, ov, pb;
    std::vector<uint16_t> ocam;
    std::vector<uint8_t> oact_oct;
    std::vector<int> phost;
    Ba<T> B;
    explicit Hook(const KProblem &P) : B(P)
    {
        const int nc = (int)P.cams.size(), nv = (int)P.vbs.size(), np = (int)P.pts.size(), no = (int)P.obs.size(), pd = P.point_dim;
        B.nc = nc, B.nv = nv, B.np = np, B.no = no, B.pd = pd;
        B.fx = T(P.fx), B.fy = T(P.fy), B.cx = T(P.cx), B.cy = T(P.cy), B.delta = T(P.huber), B.rho_min = T(P.rho_min);
        R.resize(9 * nc + 1), t.resize(3 * nc + 1), vb.resize(9 * nv + 1), X.resize(pd * np + 1), pb.resize(3 * np + 1), phost.resize(np + 1);
        for (int c = 0; c < nc; c++) {
            for (int k = 0; k < 9; k++) R[9 * c + k] = T(P.cams[c].R[k]);
            for (int k = 0; k < 3; k++) t[3 * c + k] = T(P.cams[c].t[k]);
        }
        for (int v = 0; v < nv; v++)
            for (int k = 0; k < 9; k++) vb[9 * v + k] = T(P.vbs[v].x[k]);
        for (int p = 0; p < np; p++) {
            if (pd == 3)
                for (int k = 0; k < 3; k++) X[3 * p + k] = T(P.pts[p].X[k]);
            else X[p] = T(P.pts[p].rho);
            for (int k = 0; k < 3; k++) pb[3 * p + k] = T(P.pts[p].b[k]);
            phost[p] = P.pts[p].host;
        }
        ou.resize(no + 1), ov.resize(no + 1), ocam.resize(no + 1), oact_oct.resize(no + 1);
        double lut_d[64];
        B.n_os_lut = 0;
        for (int j = 0; j < no; j++) {
            ou[j] = T(P.obs[j].u), ov[j] = T(P.obs[j].v), ocam[j] = (uint16_t)P.obs[j].cam;
            int oi = -1;
            for (int k = 0; k < B.n_os_lut; k++)
                if (std::abs(lut_d[k] - P.obs[j].inv_s) <= 1e-12) { oi = k; break; }
            if (oi < 0 && B.n_os_lut < 64) { oi = B.n_os_lut++; lut_d[oi] = P.obs[j].inv_s; B.os_lut[oi] = T(P.obs[j].inv_s); }
            oact_oct[j] = (uint8_t)(0x80u | (P.obs[j].right ? 0x40u : 0x00u) | (uint8_t)(oi >= 0 ? oi : 0));
        }
        for (int k = 0; k < 9; k++) B.Rrl[k] = T(P.R_rl[k]);
        for (int k = 0; k < 3; k++) B.trl[k] = T(P.t_rl[k]);
        B.cur.R = R.data(), B.cur.t = t.data(), B.cur.vb = vb.data(), B.cur.X = X.data();
        B.ou = ou.data(), B.ov = ov.data(), B.ocam = ocam.data(), B.oact_oct = oact_oct.data();
        B.phost = phost.data(), B.pb = pb.data();
    }
};
}  // namespace

template <class T>
bool ba_eval_vis(const KProblem &P, int obs, double *r, double *Jt, double *Jh, double *Jp)
{
    Hook<T> h(P);
    T r_[2], Jt_[12], Jh_[12], Jp_[6];
    if (!h.B.vis(h.B.cur, P.obs[obs].pt, obs, r_, Jt_, Jh_, Jp_)) return false;
    for (int k = 0; k < 2; k++) r[k] = to_d(r_[k]);
    for (int k = 0; k < 12; k++) Jt[k] = to_d(Jt_[k]);
    if (P.point_dim == 1)
        for (int k = 0; k < 12; k++) Jh[k] = to_d(Jh_[k]);
    for (int k = 0; k < 2 * P.point_dim; k++) Jp[k] = to_d(Jp_[k]);
    return true;
}

template <class T>
void ba_eval_imu(const KProblem &P, int f, double *r, double *J)
{
    Hook<T> h(P);
    T r_[15], Jpi[90], Jvi[135], Jpj[90], Jvj[135];
    h.B.imu(h.B.cur, P.imus[f], r_, Jpi, Jvi, Jpj, Jvj);
    for (int i = 0; i < 15; i++) {
        r[i] = to_d(r_[i]);
        for (int k = 0; k < 6; k++) J[30 * i + k] = to_d(Jpi[6 * i + k]), J[30 * i + 15 + k] = to_d(Jpj[6 * i + k]);
        for (int k = 0; k < 9; k++) J[30 * i + 6 + k] = to_d(Jvi[9 * i + k]), J[30 * i + 21 + k] = to_d(Jvj[9 * i + k]);
    }
}

template <class T>
void ba_eval_imu_rot(const KProblem &P, int f, double *r, double *J)
{
    Hook<T> h(P);
    T rr[3], Jpi[18], Jvi[27], Jpj[18];
    h.B.imu_rot(h.B.cur, P.imu_rots[f], rr, Jpi, Jvi, Jpj);
    for (int i = 0; i < 3; i++) {
        r[i] = to_d(rr[i]);
        for (int k = 0; k < 6; k++) J[21 * i + k] = to_d(Jpi[6 * i + k]), J[21 * i + 15 + k] = to_d(Jpj[6 * i + k]);
        for (int k = 0; k < 9; k++) J[21 * i + 6 + k] = to_d(Jvi[9 * i + k]);
    }
}

template <class T>
void ba_eval_wheel(const KProblem &P, int f, double *r, double *J)
{
    Hook<T> h(P);
    T r_[3], Jp[18], Jv[27];
    h.B.wheel(h.B.cur, P.wheels[f], r_, Jp, Jv);
    for (int i = 0; i < 3; i++) {
        r[i] = to_d(r_[i]);
        for (int k = 0; k < 6; k++) J[15 * i + k] = to_d(Jp[6 * i + k]);
        for (int k = 0; k < 9; k++) J[15 * i + 6 + k] = to_d(Jv[9 * i + k]);
    }
}

template <class T>
void ba_eval_wrel(const KProblem &P, int f, double *r, double *J)
{
    Hook<T> h(P);
    T r_[3], Jpi[18], Jpj[18];
    h.B.wrel(h.B.cur, P.wrels[f], r_, Jpi, Jpj);
    for (int i = 0; i < 3; i++) {
        r[i] = to_d(r_[i]);
        for (int k = 0; k < 6; k++) J[12 * i + k] = to_d(Jpi[6 * i + k]), J[12 * i + 6 + k] = to_d(Jpj[6 * i + k]);
    }
}

template bool ba_eval_vis<double>(const KProblem &, int, double *, double *, double *, double *);
template bool ba_eval_vis<float>(const KProblem &, int, double *, double *, double *, double *);
template void ba_eval_imu<double>(const KProblem &, int, double *, double *);
template void ba_eval_imu<float>(const KProblem &, int, double *, double *);
template void ba_eval_imu_rot<double>(const KProblem &, int, double *, double *);
template void ba_eval_imu_rot<float>(const KProblem &, int, double *, double *);
template void ba_eval_wheel<double>(const KProblem &, int, double *, double *);
template void ba_eval_wheel<float>(const KProblem &, int, double *, double *);
template void ba_eval_wrel<double>(const KProblem &, int, double *, double *);
template void ba_eval_wrel<float>(const KProblem &, int, double *, double *);

template KResult ba_solve<float>(KProblem &, const KOptions &);
template KResult ba_solve<double>(KProblem &, const KOptions &);
template KResult ba_solve<cfloat>(KProblem &, const KOptions &);
template KResult pose_solve<float>(KPoseProblem &, const KOptions &);
template KResult pose_solve<double>(KPoseProblem &, const KOptions &);
template KResult pose_solve<cfloat>(KPoseProblem &, const KOptions &);

}  // namespace kern
}  // namespace ls
