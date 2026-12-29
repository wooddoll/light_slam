#include "kernel/gba_kernel.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "kernel/real.h"
#include "kernel/small.h"

namespace ls {
namespace kern {

namespace {

// Invert symmetric 3x3 stored as {a00, a01, a02, a11, a12, a22}. Returns false if non-SPD / singular.
template <class T>
inline bool sym3_inv(const T a[6], T inv[6])
{
    const T a00 = a[0], a01 = a[1], a02 = a[2], a11 = a[3], a12 = a[4], a22 = a[5];
    const T c00 = a11 * a22 - a12 * a12;
    const T c01 = a02 * a12 - a01 * a22;
    const T c02 = a01 * a12 - a02 * a11;
    const T c11 = a00 * a22 - a02 * a02;
    const T c12 = a01 * a02 - a00 * a12;
    const T c22 = a00 * a11 - a01 * a01;
    const T det = a00 * c00 + a01 * c01 + a02 * c02;
    if (!(a00 > T(0.0)) || !(c22 > T(0.0)) || !(det > T(1e-24)) || !is_finite(det)) return false;
    const T id = T(1.0) / det;
    inv[0] = c00 * id;
    inv[1] = c01 * id;
    inv[2] = c02 * id;
    inv[3] = c11 * id;
    inv[4] = c12 * id;
    inv[5] = c22 * id;
    return true;
}

template <class T>
inline void sym3_mv(const T a[6], const T x[3], T y[3])
{
    y[0] = a[0] * x[0] + a[1] * x[1] + a[2] * x[2];
    y[1] = a[1] * x[0] + a[3] * x[1] + a[4] * x[2];
    y[2] = a[2] * x[0] + a[4] * x[1] + a[5] * x[2];
}

template <class T>
inline T clamp_diag(T d)
{
    const T lo = T(1e-6), hi = T(1e32);
    if (d < lo) return lo;
    if (d > hi) return hi;
    return d;
}

template <class T>
inline void huber_eval(T r0, T r1, T delta, T &rho, T &w)
{
    const T s2 = r0 * r0 + r1 * r1;
    const T d2 = delta * delta;
    if (delta <= T(0.0) || s2 <= d2) {
        rho = s2;
        w = T(1.0);
    } else {
        const T s = vsqrt(s2);
        rho = T(2.0) * delta * s - d2;
        w = delta / s;
    }
}

template <class T>
struct CamState {
    T R[9];
    T t[3];
    T Rp[9];
    T cp[3];
    int free_idx = -1;
};

template <class T>
struct ObsData {
    int cam = -1;
    int free_idx = -1;
    T u = T(0.0), v = T(0.0), inv_s = T(1.0);
};

template <class T>
inline void visual_residual(bool spherical, T fx, T fy, T cx, T cy, const T X[3],
                            T u, T v, T scale, T *r, T J[6])
{
    if (!spherical) {
        const T iz = T(1.0) / X[2];
        r[0] = (fx * X[0] * iz + cx - u) * scale;
        r[1] = (fy * X[1] * iz + cy - v) * scale;
        if (J) {
            J[0] = fx * iz * scale, J[1] = T(0.0), J[2] = -fx * X[0] * iz * iz * scale;
            J[3] = T(0.0), J[4] = fy * iz * scale, J[5] = -fy * X[1] * iz * iz * scale;
        }
        return;
    }
    const T bx = (u - cx) / fx, by = (v - cy) / fy;
    const T bl = vsqrt(bx * bx + by * by + T(1.0));
    const T ox = bx / bl, oy = by / bl, oz = T(1.0) / bl;
    T e1x = oz, e1z = -ox;
    const T exn = vsqrt(e1x * e1x + e1z * e1z);
    if (exn > T(1e-9)) e1x /= exn, e1z /= exn;
    else e1x = T(1.0), e1z = T(0.0);
    const T e2x = oy * e1z, e2y = oz * e1x - ox * e1z, e2z = -oy * e1x;
    const T nl = vsqrt(X[0] * X[0] + X[1] * X[1] + X[2] * X[2]);
    const T nx = X[0] / nl, ny = X[1] / nl, nz = X[2] / nl;
    const T fs = vsqrt(fx * fy) * scale;
    r[0] = (e1x * nx + e1z * nz) * fs;
    r[1] = (e2x * nx + e2y * ny + e2z * nz) * fs;
    if (!J) return;
    const T in = T(1.0) / nl;
    for (int k = 0; k < 3; k++) {
        const T nk = k == 0 ? nx : (k == 1 ? ny : nz);
        const T d0 = (T(k == 0 ? 1.0 : 0.0) - nx * nk) * in;
        const T d1 = (T(k == 1 ? 1.0 : 0.0) - ny * nk) * in;
        const T d2 = (T(k == 2 ? 1.0 : 0.0) - nz * nk) * in;
        J[k] = (e1x * d0 + e1z * d2) * fs;
        J[3 + k] = (e2x * d0 + e2y * d1 + e2z * d2) * fs;
    }
}

// Evaluate total cost (0.5 * sum rho + prior) without building Jacobians.
template <class T>
double eval_cost(const std::vector<CamState<T>> &cams, const std::vector<T> &pts,
                 const std::vector<int> &pt_off, const std::vector<ObsData<T>> &obs,
                 bool spherical, T fx, T fy, T cx, T cy, T huber, T wr, T wp, int *n_behind)
{
    double cost = 0.0;
    int behind = 0;
    const int np = (int)pt_off.size() - 1;
    for (int p = 0; p < np; p++) {
        const T *X = &pts[3 * p];
        for (int oi = pt_off[p]; oi < pt_off[p + 1]; oi++) {
            const ObsData<T> &o = obs[oi];
            const CamState<T> &c = cams[o.cam];
            T Xc[3];
            mv(c.R, X, Xc);
            Xc[0] += c.t[0];
            Xc[1] += c.t[1];
            Xc[2] += c.t[2];
            if (Xc[2] <= T(1e-6)) {
                behind++;
                continue;
            }
            T r[2];
            visual_residual<T>(spherical, fx, fy, cx, cy, Xc, o.u, o.v, o.inv_s, r, nullptr);
            T rho, w;
            huber_eval(r[0], r[1], huber, rho, w);
            cost += 0.5 * (double)rho;
        }
    }
    if (wr > T(0.0) && wp > T(0.0)) {
        for (const auto &c : cams) {
            if (c.free_idx < 0) continue;
            T Rrel[9], er[3], center[3];
            mtm(c.Rp, c.R, Rrel);
            so3_log(Rrel, er);
            mtv(c.R, c.t, center);
            double e2 = 0.0;
            for (int k = 0; k < 3; k++) {
                const double rr = (double)(wr * er[k]);
                const double rp = (double)(wp * (-center[k] - c.cp[k]));
                e2 += rr * rr + rp * rp;
            }
            cost += 0.5 * e2;
        }
    }
    if (n_behind) *n_behind = behind;
    return cost;
}

}  // namespace

template <class T, int CDOF>
KGbaResult gba_solve_impl(KGbaProblem &prob, const KGbaOptions &opt)
{
    static_assert(CDOF == 6 || CDOF == 4, "cam_dof must be 4 or 6");
    constexpr int CBLK = CDOF * CDOF;
    constexpr int EBLK = CDOF * 3;
    KGbaResult res;
    const int nc = (int)prob.cams.size();
    const int np = (int)prob.pts.size();
    const int no = (int)prob.obs.size();
    if (nc < 2 || np == 0 || no == 0) {
        res.message = "empty problem";
        return res;
    }

    // Local origin shift (first camera center) so float32 keeps sub-mm precision far from origin
    double orig[3] = {0.0, 0.0, 0.0};
    {
        const auto &c0 = prob.cams[0];
        for (int i = 0; i < 3; i++)
            orig[i] = -(c0.R[i] * c0.t[0] + c0.R[3 + i] * c0.t[1] + c0.R[6 + i] * c0.t[2]);
    }

    std::vector<CamState<T>> cams(nc);
    int nf = 0;
    for (int i = 0; i < nc; i++) {
        const auto &sc = prob.cams[i];
        CamState<T> &dc = cams[i];
        for (int k = 0; k < 9; k++) {
            dc.R[k] = T(sc.R[k]);
            dc.Rp[k] = T(sc.Rp[k]);
        }
        // t_local = t + R * orig
        for (int r = 0; r < 3; r++) {
            const double tl = sc.t[r] + sc.R[3 * r] * orig[0] + sc.R[3 * r + 1] * orig[1] + sc.R[3 * r + 2] * orig[2];
            dc.t[r] = T(tl);
            dc.cp[r] = T(sc.cp[r] - orig[r]);
        }
        dc.free_idx = sc.fixed ? -1 : nf++;
    }
    if (nf == 0) {
        res.message = "no free cameras";
        return res;
    }

    std::vector<T> pts(3 * np);
    for (int p = 0; p < np; p++) {
        pts[3 * p + 0] = T(prob.pts[p].X[0] - orig[0]);
        pts[3 * p + 1] = T(prob.pts[p].X[1] - orig[1]);
        pts[3 * p + 2] = T(prob.pts[p].X[2] - orig[2]);
    }

    // Group observations by point (counting sort — O(no + np), deterministic order)
    std::vector<int> pt_off(np + 1, 0);
    for (int i = 0; i < no; i++) {
        const int p = prob.obs[i].pt;
        const int c = prob.obs[i].cam;
        if (p >= 0 && p < np && c >= 0 && c < nc) pt_off[p + 1]++;
    }
    for (int p = 0; p < np; p++) pt_off[p + 1] += pt_off[p];
    const int n_valid_obs = pt_off[np];
    if (n_valid_obs < 10) {
        res.message = "too few obs";
        return res;
    }
    std::vector<ObsData<T>> obs(n_valid_obs);
    std::vector<int> cur_off = pt_off;
    for (int i = 0; i < no; i++) {
        const int p = prob.obs[i].pt;
        const int c = prob.obs[i].cam;
        if (p < 0 || p >= np || c < 0 || c >= nc) continue;
        ObsData<T> &d = obs[cur_off[p]++];
        d.cam = c;
        d.free_idx = cams[c].free_idx;
        d.u = T(prob.obs[i].u);
        d.v = T(prob.obs[i].v);
        d.inv_s = T(prob.obs[i].inv_s);
    }

    const T fx = T(prob.fx), fy = T(prob.fy), cx = T(prob.cx), cy = T(prob.cy);
    const T huber = T(prob.huber);
    const T wr = T(prob.prior_wr), wp = T(prob.prior_wp);

    // DDR working buffers: O(nf + np + n_valid_obs)
    std::vector<T> Hcc(CBLK * nf);           // CDOF x CDOF per free camera (undamped)
    std::vector<T> gc(CDOF * nf);            // RHS (-J^T w r) per free camera
    std::vector<T> Hpp(6 * np);              // symmetric 3x3 per point (undamped)
    std::vector<T> gp(3 * np);               // RHS per point
    std::vector<T> E(EBLK * n_valid_obs);    // CDOF x 3 cross block per obs (only used when free_idx >= 0)
    std::vector<uint8_t> obs_ok(n_valid_obs, 0);

    // Damped / Schur-PCG buffers
    std::vector<T> Cinv(6 * np);             // inverse damped 3x3 per point
    std::vector<uint8_t> pt_ok(np, 0);
    std::vector<T> Hcc_d(CBLK * nf);         // damped CDOF x CDOF per free camera
    std::vector<T> D_schur(CBLK * nf);       // factored CDOF x CDOF Schur-Jacobi preconditioner per free camera
    std::vector<T> D_invd(CDOF * nf);        // LDLT inv_d per free camera
    std::vector<T> b_schur(CDOF * nf);       // Schur RHS
    std::vector<T> pcg_x(CDOF * nf), pcg_r(CDOF * nf), pcg_z(CDOF * nf), pcg_p(CDOF * nf), pcg_Ap(CDOF * nf);
    std::vector<T> dx_p(3 * np);

    std::vector<CamState<T>> trial_cams(nc);
    std::vector<T> trial_pts(3 * np);

    res.idm_bytes = (size_t)nf * (CBLK * 2 + CDOF * 7) * sizeof(T);
    res.work_bytes = res.idm_bytes + (size_t)np * (6 * 2 + 3 * 3) * sizeof(T) +
                     (size_t)n_valid_obs * (EBLK * sizeof(T) + sizeof(ObsData<T>) + 1);

    double cost = eval_cost(cams, pts, pt_off, obs, prob.spherical, fx, fy, cx, cy, huber, wr, wp, nullptr);
    res.cost0 = cost;
    res.cost1 = cost;
    if (!std::isfinite(cost)) {
        res.message = "non-finite initial cost";
        return res;
    }

    double radius = opt.initial_radius;
    int invalid_streak = 0;
    bool need_lin = true;

    for (int iter = 0; iter < opt.max_iters; iter++) {
        res.iterations++;

        if (need_lin) {
            std::fill(Hcc.begin(), Hcc.end(), T(0.0));
            std::fill(gc.begin(), gc.end(), T(0.0));
            std::fill(Hpp.begin(), Hpp.end(), T(0.0));
            std::fill(gp.begin(), gp.end(), T(0.0));
            std::fill(obs_ok.begin(), obs_ok.end(), 0);

            for (int p = 0; p < np; p++) {
                const T *X = &pts[3 * p];
                T *Hp = &Hpp[6 * p];
                T *bp = &gp[3 * p];
                for (int oi = pt_off[p]; oi < pt_off[p + 1]; oi++) {
                    const ObsData<T> &o = obs[oi];
                    const CamState<T> &c = cams[o.cam];
                    T Xc[3];
                    mv(c.R, X, Xc);
                    Xc[0] += c.t[0];
                    Xc[1] += c.t[1];
                    Xc[2] += c.t[2];
                    if (Xc[2] <= T(1e-6)) continue;
                    T rv[2], P2[6];
                    visual_residual(prob.spherical, fx, fy, cx, cy, Xc, o.u, o.v, o.inv_s, rv, P2);
                    const T r0 = rv[0], r1 = rv[1];
                    T rho, w;
                    huber_eval(r0, r1, huber, rho, w);
                    const T j00 = P2[0], j01 = P2[1], j02 = P2[2];
                    const T j10 = P2[3], j11 = P2[4], j12 = P2[5];

                    // Jp (2x3) = J_proj * R
                    T Jp[6];
                    Jp[0] = j00 * c.R[0] + j01 * c.R[3] + j02 * c.R[6];
                    Jp[1] = j00 * c.R[1] + j01 * c.R[4] + j02 * c.R[7];
                    Jp[2] = j00 * c.R[2] + j01 * c.R[5] + j02 * c.R[8];
                    Jp[3] = j10 * c.R[0] + j11 * c.R[3] + j12 * c.R[6];
                    Jp[4] = j10 * c.R[1] + j11 * c.R[4] + j12 * c.R[7];
                    Jp[5] = j10 * c.R[2] + j11 * c.R[5] + j12 * c.R[8];

                    // Hpp += Jp^T w Jp, gp -= Jp^T w r
                    Hp[0] += w * (Jp[0] * Jp[0] + Jp[3] * Jp[3]);
                    Hp[1] += w * (Jp[0] * Jp[1] + Jp[3] * Jp[4]);
                    Hp[2] += w * (Jp[0] * Jp[2] + Jp[3] * Jp[5]);
                    Hp[3] += w * (Jp[1] * Jp[1] + Jp[4] * Jp[4]);
                    Hp[4] += w * (Jp[1] * Jp[2] + Jp[4] * Jp[5]);
                    Hp[5] += w * (Jp[2] * Jp[2] + Jp[5] * Jp[5]);
                    bp[0] -= w * (Jp[0] * r0 + Jp[3] * r1);
                    bp[1] -= w * (Jp[1] * r0 + Jp[4] * r1);
                    bp[2] -= w * (Jp[2] * r0 + Jp[5] * r1);

                    obs_ok[oi] = 1;
                    const int fi = o.free_idx;
                    if (fi < 0) continue;

                    // Jc (2 x CDOF): [J_proj, -Jp * skew(X)] (4-DoF keeps [dt_xyz, world dtheta_z])
                    T Jc[2 * CDOF];
                    if constexpr (CDOF == 6) {
                        Jc[0] = j00; Jc[1] = j01; Jc[2] = j02;
                        Jc[3] = Jp[2] * X[1] - Jp[1] * X[2];
                        Jc[4] = Jp[0] * X[2] - Jp[2] * X[0];
                        Jc[5] = Jp[1] * X[0] - Jp[0] * X[1];
                        Jc[6] = j10; Jc[7] = j11; Jc[8] = j12;
                        Jc[9]  = Jp[5] * X[1] - Jp[4] * X[2];
                        Jc[10] = Jp[3] * X[2] - Jp[5] * X[0];
                        Jc[11] = Jp[4] * X[0] - Jp[3] * X[1];
                    } else {
                        Jc[0] = j00; Jc[1] = j01; Jc[2] = j02;
                        Jc[3] = Jp[1] * X[0] - Jp[0] * X[1];
                        Jc[4] = j10; Jc[5] = j11; Jc[6] = j12;
                        Jc[7] = Jp[4] * X[0] - Jp[3] * X[1];
                    }

                    T *Hc = &Hcc[CBLK * fi];
                    T *bc = &gc[CDOF * fi];
                    for (int a = 0; a < CDOF; a++) {
                        bc[a] -= w * (Jc[a] * r0 + Jc[CDOF + a] * r1);
                        for (int b = a; b < CDOF; b++)
                            Hc[CDOF * a + b] += w * (Jc[a] * Jc[b] + Jc[CDOF + a] * Jc[CDOF + b]);
                    }
                    // E[oi] (CDOF x 3) = Jc^T w Jp
                    T *Eo = &E[EBLK * oi];
                    for (int a = 0; a < CDOF; a++)
                        for (int b = 0; b < 3; b++)
                            Eo[3 * a + b] = w * (Jc[a] * Jp[b] + Jc[CDOF + a] * Jp[3 + b]);
                }
            }

            // Soft PosePriorCost on free cameras
            if (wr > T(0.0) && wp > T(0.0)) {
                for (const auto &c : cams) {
                    const int fi = c.free_idx;
                    if (fi < 0) continue;
                    T Rrel[9], er[3], center[3], ec[3], E_sk[9], C_sk[9];
                    mtm(c.Rp, c.R, Rrel);
                    so3_log(Rrel, er);
                    mtv(c.R, c.t, center);
                    center[0] = -center[0];
                    center[1] = -center[1];
                    center[2] = -center[2];
                    for (int k = 0; k < 3; k++) ec[k] = center[k] - c.cp[k];
                    skew(er, E_sk);
                    skew(center, C_sk);

                    T *Hc = &Hcc[CBLK * fi];
                    T *bc = &gc[CDOF * fi];
                    if constexpr (CDOF == 6) {
                        // Jr (3x3 in cols 3..5) = wr * (I + 0.5 * skew(er))
                        T Jr[9];
                        for (int k = 0; k < 9; k++) Jr[k] = wr * (T((k % 4 == 0) ? 1.0 : 0.0) + T(0.5) * E_sk[k]);
                        // Jp_pr (3x6) = [-wp * R^T, wp * skew(center)]
                        T Jpr[18];
                        for (int a = 0; a < 3; a++) {
                            for (int b = 0; b < 3; b++) {
                                Jpr[6 * a + b] = -wp * c.R[3 * b + a];
                                Jpr[6 * a + 3 + b] = wp * C_sk[3 * a + b];
                            }
                        }
                        // Rotation prior (cols 3..5)
                        for (int a = 0; a < 3; a++) {
                            T s = T(0.0);
                            for (int r = 0; r < 3; r++) s += Jr[3 * r + a] * (wr * er[r]);
                            bc[3 + a] -= s;
                            for (int b = a; b < 3; b++) {
                                T h = T(0.0);
                                for (int r = 0; r < 3; r++) h += Jr[3 * r + a] * Jr[3 * r + b];
                                Hc[6 * (3 + a) + (3 + b)] += h;
                            }
                        }
                        // Position prior (cols 0..5)
                        for (int a = 0; a < 6; a++) {
                            T s = T(0.0);
                            for (int r = 0; r < 3; r++) s += Jpr[6 * r + a] * (wp * ec[r]);
                            bc[a] -= s;
                            for (int b = a; b < 6; b++) {
                                T h = T(0.0);
                                for (int r = 0; r < 3; r++) h += Jpr[6 * r + a] * Jpr[6 * r + b];
                                Hc[6 * a + b] += h;
                            }
                        }
                    } else {
                        // 4-DoF: rotation prior on world yaw col 3 = Jr[:, 2] = wr * [0.5*er[1], -0.5*er[0], 1]
                        const T jrz[3] = {wr * T(0.5) * E_sk[2], wr * T(0.5) * E_sk[5], wr};
                        T sr = T(0.0), hr = T(0.0);
                        for (int r = 0; r < 3; r++) {
                            sr += jrz[r] * (wr * er[r]);
                            hr += jrz[r] * jrz[r];
                        }
                        bc[3] -= sr;
                        Hc[4 * 3 + 3] += hr;
                        // Position prior (3x4): [-wp * R^T, wp * skew(center)[:, 2]]
                        T Jpr[12];
                        for (int a = 0; a < 3; a++) {
                            for (int b = 0; b < 3; b++) Jpr[4 * a + b] = -wp * c.R[3 * b + a];
                            Jpr[4 * a + 3] = wp * C_sk[3 * a + 2];
                        }
                        for (int a = 0; a < 4; a++) {
                            T s = T(0.0);
                            for (int r = 0; r < 3; r++) s += Jpr[4 * r + a] * (wp * ec[r]);
                            bc[a] -= s;
                            for (int b = a; b < 4; b++) {
                                T h = T(0.0);
                                for (int r = 0; r < 3; r++) h += Jpr[4 * r + a] * Jpr[4 * r + b];
                                Hc[4 * a + b] += h;
                            }
                        }
                    }
                }
            }

            // Fill lower triangles of Hcc
            for (int fi = 0; fi < nf; fi++) {
                T *Hc = &Hcc[CBLK * fi];
                for (int a = 0; a < CDOF; a++)
                    for (int b = 0; b < a; b++) Hc[CDOF * a + b] = Hc[CDOF * b + a];
            }
            need_lin = false;
        }

        const T lam = T(1.0 / radius);

        // 1) Damp Hpp and invert 3x3 blocks
        for (int p = 0; p < np; p++) {
            const T *Hp = &Hpp[6 * p];
            T Hd[6] = {Hp[0] + lam * clamp_diag(Hp[0]), Hp[1], Hp[2],
                       Hp[3] + lam * clamp_diag(Hp[3]), Hp[4],
                       Hp[5] + lam * clamp_diag(Hp[5])};
            pt_ok[p] = sym3_inv(Hd, &Cinv[6 * p]) ? 1 : 0;
        }

        // 2) Build damped Hcc_d, Schur RHS b_schur, and CDOF x CDOF Schur-Jacobi preconditioner D_schur
        for (int fi = 0; fi < nf; fi++) {
            const T *Hc = &Hcc[CBLK * fi];
            T *Hd = &Hcc_d[CBLK * fi];
            T *Ds = &D_schur[CBLK * fi];
            for (int k = 0; k < CBLK; k++) Hd[k] = Hc[k];
            for (int a = 0; a < CDOF; a++) Hd[CDOF * a + a] += lam * clamp_diag(Hc[CDOF * a + a]);
            for (int k = 0; k < CBLK; k++) Ds[k] = Hd[k];
            for (int a = 0; a < CDOF; a++) b_schur[CDOF * fi + a] = gc[CDOF * fi + a];
        }

        for (int p = 0; p < np; p++) {
            if (!pt_ok[p]) continue;
            const T *Ci = &Cinv[6 * p];
            T Cg[3];
            sym3_mv(Ci, &gp[3 * p], Cg);
            for (int oi = pt_off[p]; oi < pt_off[p + 1]; oi++) {
                if (!obs_ok[oi]) continue;
                const int fi = obs[oi].free_idx;
                if (fi < 0) continue;
                const T *Eo = &E[EBLK * oi];
                T *bs = &b_schur[CDOF * fi];
                T *Ds = &D_schur[CBLK * fi];
                // tmp = Eo * Ci (CDOF x 3)
                T EC[EBLK];
                for (int a = 0; a < CDOF; a++) {
                    const T e0 = Eo[3 * a], e1 = Eo[3 * a + 1], e2 = Eo[3 * a + 2];
                    bs[a] -= e0 * Cg[0] + e1 * Cg[1] + e2 * Cg[2];
                    EC[3 * a + 0] = e0 * Ci[0] + e1 * Ci[1] + e2 * Ci[2];
                    EC[3 * a + 1] = e0 * Ci[1] + e1 * Ci[3] + e2 * Ci[4];
                    EC[3 * a + 2] = e0 * Ci[2] + e1 * Ci[4] + e2 * Ci[5];
                }
                // Ds -= EC * Eo^T (upper triangle)
                for (int a = 0; a < CDOF; a++) {
                    for (int b = a; b < CDOF; b++) {
                        Ds[CDOF * a + b] -= EC[3 * a] * Eo[3 * b] + EC[3 * a + 1] * Eo[3 * b + 1] +
                                            EC[3 * a + 2] * Eo[3 * b + 2];
                    }
                }
            }
        }

        // Factor CDOF x CDOF Schur-Jacobi blocks (fallback to damped Hcc_d block if indefinite)
        for (int fi = 0; fi < nf; fi++) {
            T *Ds = &D_schur[CBLK * fi];
            T tmpc[CDOF], dc_buf[CDOF];
            if (ldlt_factor(CDOF, Ds, &D_invd[CDOF * fi], tmpc, dc_buf) != 0) {
                const T *Hd = &Hcc_d[CBLK * fi];
                for (int k = 0; k < CBLK; k++) Ds[k] = Hd[k];
                if (ldlt_factor(CDOF, Ds, &D_invd[CDOF * fi], tmpc, dc_buf) != 0) {
                    for (int k = 0; k < CBLK; k++) Ds[k] = T(0.0);
                    for (int a = 0; a < CDOF; a++) D_invd[CDOF * fi + a] = T(1.0) / clamp_diag(Hd[CDOF * a + a]);
                }
            }
        }

        // Matrix-free Schur matvec: y = (Hcc_d - E C^-1 E^T) x
        auto apply_S = [&](const std::vector<T> &x, std::vector<T> &y) {
            for (int fi = 0; fi < nf; fi++) {
                const T *Hd = &Hcc_d[CBLK * fi];
                const T *xi = &x[CDOF * fi];
                T *yi = &y[CDOF * fi];
                for (int a = 0; a < CDOF; a++) {
                    T s = T(0.0);
                    for (int b = 0; b < CDOF; b++) s += Hd[CDOF * a + b] * xi[b];
                    yi[a] = s;
                }
            }
            for (int p = 0; p < np; p++) {
                if (!pt_ok[p]) continue;
                T u[3] = {T(0.0), T(0.0), T(0.0)};
                for (int oi = pt_off[p]; oi < pt_off[p + 1]; oi++) {
                    if (!obs_ok[oi]) continue;
                    const int fi = obs[oi].free_idx;
                    if (fi < 0) continue;
                    const T *Eo = &E[EBLK * oi];
                    const T *xi = &x[CDOF * fi];
                    for (int a = 0; a < CDOF; a++) {
                        const T xa = xi[a];
                        u[0] += Eo[3 * a + 0] * xa;
                        u[1] += Eo[3 * a + 1] * xa;
                        u[2] += Eo[3 * a + 2] * xa;
                    }
                }
                T v[3];
                sym3_mv(&Cinv[6 * p], u, v);
                for (int oi = pt_off[p]; oi < pt_off[p + 1]; oi++) {
                    if (!obs_ok[oi]) continue;
                    const int fi = obs[oi].free_idx;
                    if (fi < 0) continue;
                    const T *Eo = &E[EBLK * oi];
                    T *yi = &y[CDOF * fi];
                    for (int a = 0; a < CDOF; a++)
                        yi[a] -= Eo[3 * a] * v[0] + Eo[3 * a + 1] * v[1] + Eo[3 * a + 2] * v[2];
                }
            }
        };

        auto apply_M = [&](const std::vector<T> &r, std::vector<T> &z) {
            for (int fi = 0; fi < nf; fi++) {
                T *zi = &z[CDOF * fi];
                for (int a = 0; a < CDOF; a++) zi[a] = r[CDOF * fi + a];
                ldlt_solve(CDOF, &D_schur[CBLK * fi], &D_invd[CDOF * fi], zi);
            }
        };

        // 3) Preconditioned Conjugate Gradient (double dot products for stability in float32)
        const int ncam_dim = CDOF * nf;
        std::fill(pcg_x.begin(), pcg_x.end(), T(0.0));
        pcg_r = b_schur;
        double b_norm2 = 0.0;
        for (int i = 0; i < ncam_dim; i++) b_norm2 += (double)b_schur[i] * (double)b_schur[i];
        if (!(b_norm2 > 0.0) || !std::isfinite(b_norm2)) {
            res.usable = true;
            res.message = "zero gradient";
            break;
        }
        const double r_stop2 = opt.pcg_tol * opt.pcg_tol * b_norm2;

        apply_M(pcg_r, pcg_z);
        pcg_p = pcg_z;
        double rz = 0.0;
        for (int i = 0; i < ncam_dim; i++) rz += (double)pcg_r[i] * (double)pcg_z[i];

        for (int k = 0; k < opt.max_pcg_iters; k++) {
            res.pcg_iters_total++;
            apply_S(pcg_p, pcg_Ap);
            double pAp = 0.0;
            for (int i = 0; i < ncam_dim; i++) pAp += (double)pcg_p[i] * (double)pcg_Ap[i];
            if (!(pAp > 1e-24) || !std::isfinite(pAp)) break;
            const double alpha = rz / pAp;
            double r_norm2 = 0.0;
            for (int i = 0; i < ncam_dim; i++) {
                pcg_x[i] += T(alpha) * pcg_p[i];
                pcg_r[i] -= T(alpha) * pcg_Ap[i];
                r_norm2 += (double)pcg_r[i] * (double)pcg_r[i];
            }
            if (r_norm2 <= r_stop2 || !std::isfinite(r_norm2)) break;
            apply_M(pcg_r, pcg_z);
            double rz_new = 0.0;
            for (int i = 0; i < ncam_dim; i++) rz_new += (double)pcg_r[i] * (double)pcg_z[i];
            if (!(rz_new > 0.0) || !std::isfinite(rz_new)) break;
            const double beta = rz_new / rz;
            for (int i = 0; i < ncam_dim; i++) pcg_p[i] = pcg_z[i] + T(beta) * pcg_p[i];
            rz = rz_new;
        }

        // 4) Back-substitution for point updates
        for (int p = 0; p < np; p++) {
            if (!pt_ok[p]) {
                dx_p[3 * p] = dx_p[3 * p + 1] = dx_p[3 * p + 2] = T(0.0);
                continue;
            }
            T rhs[3] = {gp[3 * p], gp[3 * p + 1], gp[3 * p + 2]};
            for (int oi = pt_off[p]; oi < pt_off[p + 1]; oi++) {
                if (!obs_ok[oi]) continue;
                const int fi = obs[oi].free_idx;
                if (fi < 0) continue;
                const T *Eo = &E[EBLK * oi];
                const T *xi = &pcg_x[CDOF * fi];
                for (int a = 0; a < CDOF; a++) {
                    const T xa = xi[a];
                    rhs[0] -= Eo[3 * a + 0] * xa;
                    rhs[1] -= Eo[3 * a + 1] * xa;
                    rhs[2] -= Eo[3 * a + 2] * xa;
                }
            }
            sym3_mv(&Cinv[6 * p], rhs, &dx_p[3 * p]);
        }

        // Model decrease: 0.5 * (dx^T (g + lam * D * dx))
        double model_dec = 0.0;
        for (int fi = 0; fi < nf; fi++) {
            const T *Hc = &Hcc[CBLK * fi];
            for (int a = 0; a < CDOF; a++) {
                const double x = (double)pcg_x[CDOF * fi + a];
                const double d = (double)(lam * clamp_diag(Hc[CDOF * a + a]));
                model_dec += x * ((double)gc[CDOF * fi + a] + d * x);
            }
        }
        for (int p = 0; p < np; p++) {
            if (!pt_ok[p]) continue;
            const T *Hp = &Hpp[6 * p];
            const double diag[3] = {(double)clamp_diag(Hp[0]), (double)clamp_diag(Hp[3]), (double)clamp_diag(Hp[5])};
            for (int a = 0; a < 3; a++) {
                const double x = (double)dx_p[3 * p + a];
                model_dec += x * ((double)gp[3 * p + a] + (double)lam * diag[a] * x);
            }
        }
        model_dec *= 0.5;

        // 5) Trial state & step acceptance
        trial_cams = cams;
        bool finite_step = true;
        for (int i = 0; i < nc; i++) {
            const int fi = trial_cams[i].free_idx;
            if (fi < 0) continue;
            const T *dx = &pcg_x[CDOF * fi];
            for (int a = 0; a < CDOF; a++)
                if (!is_finite(dx[a])) finite_step = false;
            if (!finite_step) break;
            trial_cams[i].t[0] += dx[0];
            trial_cams[i].t[1] += dx[1];
            trial_cams[i].t[2] += dx[2];
            if constexpr (CDOF == 6) {
                rotate_right(trial_cams[i].R, dx + 3);
            } else {
                const T dth[3] = {T(0.0), T(0.0), dx[3]};
                rotate_right(trial_cams[i].R, dth);
            }
        }
        for (int i = 0; i < 3 * np && finite_step; i++) {
            if (!is_finite(dx_p[i])) finite_step = false;
            trial_pts[i] = pts[i] + dx_p[i];
        }

        const double trial_cost = finite_step
                                      ? eval_cost(trial_cams, trial_pts, pt_off, obs, prob.spherical, fx, fy, cx, cy, huber, wr, wp, nullptr)
                                      : 1e300;
        const double actual_dec = cost - trial_cost;
        if (finite_step && std::isfinite(trial_cost) && model_dec > 0.0 && actual_dec > 0.0) {
            const double rho = actual_dec / model_dec;
            if (rho > 1e-3) {
                cams.swap(trial_cams);
                pts.swap(trial_pts);
                cost = trial_cost;
                res.successful++;
                invalid_streak = 0;
                need_lin = true;
                const double t = 2.0 * rho - 1.0;
                radius = std::min(1e16, radius / std::max(1.0 / 3.0, 1.0 - t * t * t));
                if (actual_dec <= opt.function_tol * cost) {
                    res.usable = true;
                    res.message = "function_tol";
                    break;
                }
                continue;
            }
        }
        radius *= 0.5;
        invalid_streak++;
        if (invalid_streak >= opt.max_invalid || radius < 1e-12) {
            res.usable = res.successful > 0;
            res.message = res.usable ? "radius_min" : "no_step";
            break;
        }
    }

    res.cost1 = cost;
    if (!res.usable && res.successful > 0 && std::isfinite(cost) && cost <= res.cost0) {
        res.usable = true;
        res.message = "max_iters";
    }

    if (res.usable) {
        for (int i = 0; i < nc; i++) {
            if (cams[i].free_idx < 0) continue;
            auto &dc = prob.cams[i];
            for (int k = 0; k < 9; k++) dc.R[k] = (double)cams[i].R[k];
            // t_world = t_local - R * orig
            for (int r = 0; r < 3; r++) {
                dc.t[r] = (double)cams[i].t[r] -
                          (dc.R[3 * r] * orig[0] + dc.R[3 * r + 1] * orig[1] + dc.R[3 * r + 2] * orig[2]);
            }
        }
        for (int p = 0; p < np; p++) {
            prob.pts[p].X[0] = (double)pts[3 * p + 0] + orig[0];
            prob.pts[p].X[1] = (double)pts[3 * p + 1] + orig[1];
            prob.pts[p].X[2] = (double)pts[3 * p + 2] + orig[2];
        }
    }
    return res;
}

template <class T>
KGbaResult gba_solve(KGbaProblem &prob, const KGbaOptions &opt)
{
    if (opt.cam_dof == 4) return gba_solve_impl<T, 4>(prob, opt);
    return gba_solve_impl<T, 6>(prob, opt);
}

template KGbaResult gba_solve<float>(KGbaProblem &, const KGbaOptions &);
template KGbaResult gba_solve<double>(KGbaProblem &, const KGbaOptions &);

}  // namespace kern
}  // namespace ls
