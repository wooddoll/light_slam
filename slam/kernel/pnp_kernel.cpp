// Ported from vio_test core/src/pnp.cpp (commit 7c6288e, Lambda Twist P3P, Persson & Nordberg 2018).
// Pure C++17 standalone 6-DoF Lambda Twist P3P + MSAC RANSAC kernel.
#include "pnp_kernel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <vector>

namespace ls {
namespace kern {

namespace {

inline double dot3(const double *a, const double *b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline void cross3(const double *a, const double *b, double *c)
{
    c[0] = a[1] * b[2] - a[2] * b[1];
    c[1] = a[2] * b[0] - a[0] * b[2];
    c[2] = a[0] * b[1] - a[1] * b[0];
}

inline void sub3(const double *a, const double *b, double *c)
{
    c[0] = a[0] - b[0];
    c[1] = a[1] - b[1];
    c[2] = a[2] - b[2];
}

inline void scale3(double *a, double s)
{
    a[0] *= s;
    a[1] *= s;
    a[2] *= s;
}

inline double det3(const double *M)
{
    return M[0] * (M[4] * M[8] - M[5] * M[7]) - M[1] * (M[3] * M[8] - M[5] * M[6]) +
           M[2] * (M[3] * M[7] - M[4] * M[6]);
}

// Quadratic form a^T M b, M symmetric 3x3
inline double qform(const double *M, const double *a, const double *b)
{
    double Mb[3];
    for (int i = 0; i < 3; i++) Mb[i] = M[3 * i] * b[0] + M[3 * i + 1] * b[1] + M[3 * i + 2] * b[2];
    return dot3(a, Mb);
}

// One real root of c3 x^3 + c2 x^2 + c1 x + c0 (|c3| not small against the rest), polished by
// Newton. With three real roots the one nearest zero is taken: the degenerate conic then stays
// closest to the leading pencil member, which the caller pairs with the farther member.
double cubic_root(double c3, double c2, double c1, double c0)
{
    constexpr double kTwoPiOver3 = 2.0943951023931954923;
    const double a = c2 / c3, b = c1 / c3, c = c0 / c3;
    const double Q = (a * a - 3.0 * b) / 9.0;
    const double Rr = (2.0 * a * a * a - 9.0 * a * b + 27.0 * c) / 54.0;
    const double Q3 = Q * Q * Q, R2 = Rr * Rr;
    const double a3 = a / 3.0;
    double x;
    if (R2 < Q3) {  // three real roots (Q > 0)
        const double sq = std::sqrt(Q);
        double ct = Rr / (sq * sq * sq);
        if (ct > 1.0) ct = 1.0;
        if (ct < -1.0) ct = -1.0;
        const double th = std::atan2(std::sqrt(1.0 - ct * ct), ct) / 3.0;
        const double m2 = -2.0 * sq;
        const double x0 = m2 * std::cos(th) - a3;
        const double x1 = m2 * std::cos(th + kTwoPiOver3) - a3;
        const double x2 = m2 * std::cos(th - kTwoPiOver3) - a3;
        x = x0;
        if (std::abs(x1) < std::abs(x)) x = x1;
        if (std::abs(x2) < std::abs(x)) x = x2;
    } else {
        const double s = std::sqrt(R2 - Q3) + std::abs(Rr);
        double A = std::cbrt(s);
        if (Rr > 0.0) A = -A;
        const double B = std::abs(A) > 0.0 ? Q / A : 0.0;
        x = A + B - a3;
    }
    for (int it = 0; it < 5; it++) {
        const double f = ((x + a) * x + b) * x + c;
        const double df = (3.0 * x + 2.0 * a) * x + b;
        if (!(std::abs(df) > 1e-30)) break;
        const double step = f / df;
        x -= step;
        if (std::abs(step) <= 1e-15 * (1.0 + std::abs(x))) break;
    }
    return x;
}

// Unit vector spanning the null space of a rank-2 symmetric 3x3 (largest cross of two rows);
// returns the squared norm of that cross product before normalization.
double null_vec(const double *M, double *e)
{
    double c[3][3];
    cross3(M, M + 3, c[0]);
    cross3(M, M + 6, c[1]);
    cross3(M + 3, M + 6, c[2]);
    double best = dot3(c[0], c[0]);
    int k = 0;
    for (int i = 1; i < 3; i++) {
        const double n = dot3(c[i], c[i]);
        if (n > best) best = n, k = i;
    }
    if (!(best > 0.0)) {
        e[0] = 1.0, e[1] = 0.0, e[2] = 0.0;
        return best;
    }
    const double inv = 1.0 / std::sqrt(best);
    for (int i = 0; i < 3; i++) e[i] = c[k][i] * inv;
    return best;
}

struct P3PCtx {
    double y[3][3], x[3][3];
    double a12, a13, a23, b12, b13, b23, kscale;
    double Xinv[9];  // inverse of [d12 d13 d12 x d13] (columns)
    int count;
    double (*R)[9];
    double (*t)[3];
};

// Depth ray w (direction of lambda) -> scaled, refined depths -> pose.
void add_ray(P3PCtx &c, const double *w)
{
    if (c.count >= 4) return;
    const double q12 = w[0] * w[0] + w[1] * w[1] + c.b12 * w[0] * w[1];
    const double q13 = w[0] * w[0] + w[2] * w[2] + c.b13 * w[0] * w[2];
    const double q23 = w[1] * w[1] + w[2] * w[2] + c.b23 * w[1] * w[2];
    const double num = c.a12 * q12 + c.a13 * q13 + c.a23 * q23;
    const double den = q12 * q12 + q13 * q13 + q23 * q23;
    if (!(num > 0.0) || !(den > 1e-30)) return;
    double k = std::sqrt(num / den);
    if (w[0] + w[1] + w[2] < 0.0) k = -k;
    double L[3] = {w[0] * k, w[1] * k, w[2] * k};
    if (!(L[0] > 0.0 && L[1] > 0.0 && L[2] > 0.0)) return;

    // Gauss-Newton on the three distance equations
    for (int it = 0; it < 5; it++) {
        const double r0 = L[0] * L[0] + L[1] * L[1] + c.b12 * L[0] * L[1] - c.a12;
        const double r1 = L[0] * L[0] + L[2] * L[2] + c.b13 * L[0] * L[2] - c.a13;
        const double r2 = L[1] * L[1] + L[2] * L[2] + c.b23 * L[1] * L[2] - c.a23;
        if (std::abs(r0) + std::abs(r1) + std::abs(r2) < 1e-12) break;
        const double J[9] = {2.0 * L[0] + c.b12 * L[1], 2.0 * L[1] + c.b12 * L[0], 0.0,
                             2.0 * L[0] + c.b13 * L[2], 0.0, 2.0 * L[2] + c.b13 * L[0],
                             0.0, 2.0 * L[1] + c.b23 * L[2], 2.0 * L[2] + c.b23 * L[1]};
        const double dJ = det3(J);
        if (!(std::abs(dJ) > 1e-14)) break;
        const double id = 1.0 / dJ;
        const double mr0 = -r0, mr1 = -r1, mr2 = -r2;
        const double M0[9] = {mr0, J[1], J[2], mr1, J[4], J[5], mr2, J[7], J[8]};
        const double M1[9] = {J[0], mr0, J[2], J[3], mr1, J[5], J[6], mr2, J[8]};
        const double M2[9] = {J[0], J[1], mr0, J[3], J[4], mr1, J[6], J[7], mr2};
        L[0] += det3(M0) * id;
        L[1] += det3(M1) * id;
        L[2] += det3(M2) * id;
    }
    if (!(L[0] > 0.0 && L[1] > 0.0 && L[2] > 0.0)) return;
    {
        const double r0 = L[0] * L[0] + L[1] * L[1] + c.b12 * L[0] * L[1] - c.a12;
        const double r1 = L[0] * L[0] + L[2] * L[2] + c.b13 * L[0] * L[2] - c.a13;
        const double r2 = L[1] * L[1] + L[2] * L[2] + c.b23 * L[1] * L[2] - c.a23;
        if (std::abs(r0) + std::abs(r1) + std::abs(r2) > 1e-6 * (1.0 + c.a13 + c.a23)) return;
    }

    // Camera points, then R = [Y12 Y13 Y12xY13] [d12 d13 d12xd13]^-1, t = Y1 - R x1
    double Y[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) Y[i][j] = c.y[i][j] * L[i] * c.kscale;
    double cA[3], cB[3], cC[3];
    sub3(Y[0], Y[1], cA);
    sub3(Y[0], Y[2], cB);
    cross3(cA, cB, cC);
    double *R = c.R[c.count];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) R[3 * i + j] = cA[i] * c.Xinv[j] + cB[i] * c.Xinv[3 + j] + cC[i] * c.Xinv[6 + j];

    // Re-orthonormalize rows to stay strictly on SO(3)
    double *r0 = R, *r1 = R + 3, *r2 = R + 6;
    const double n0 = dot3(r0, r0);
    if (!(n0 > 0.0)) return;
    scale3(r0, 1.0 / std::sqrt(n0));
    const double d01 = dot3(r0, r1);
    for (int i = 0; i < 3; i++) r1[i] -= d01 * r0[i];
    const double n1 = dot3(r1, r1);
    if (!(n1 > 0.0)) return;
    scale3(r1, 1.0 / std::sqrt(n1));
    cross3(r0, r1, r2);

    double *t = c.t[c.count];
    for (int i = 0; i < 3; i++) t[i] = Y[0][i] - (R[3 * i] * c.x[0][0] + R[3 * i + 1] * c.x[0][1] + R[3 * i + 2] * c.x[0][2]);
    c.count++;
}

// Cut the plane through the origin with normal v with the conic C, add the rays.
void cut_plane(P3PCtx &c, const double *v, const double *C)
{
    const double av[3] = {std::abs(v[0]), std::abs(v[1]), std::abs(v[2])};
    const int ax = av[0] <= av[1] && av[0] <= av[2] ? 0 : (av[1] <= av[2] ? 1 : 2);
    double e[3] = {0.0, 0.0, 0.0};
    e[ax] = 1.0;
    double u1[3], u2[3];
    cross3(v, e, u1);
    const double nu1 = dot3(u1, u1);
    if (!(nu1 > 0.0)) return;
    scale3(u1, 1.0 / std::sqrt(nu1));
    cross3(v, u1, u2);
    const double nu2 = dot3(u2, u2);
    if (!(nu2 > 0.0)) return;
    scale3(u2, 1.0 / std::sqrt(nu2));

    const double A = qform(C, u1, u1), B = qform(C, u1, u2), Cc = qform(C, u2, u2);
    double disc = B * B - A * Cc;
    const double tol = 1e-4 * (B * B + std::abs(A * Cc));
    if (disc < -tol) return;
    if (disc < 0.0) disc = 0.0;
    const double sq = std::sqrt(disc);
    const double q = B >= 0.0 ? -(B + sq) : -(B - sq);
    const bool dbl = !(sq > 0.0);
    double w[3];
    if (std::abs(A) >= std::abs(Cc)) {
        if (!(std::abs(A) > 0.0)) return;
        const double t1 = q / A;
        for (int i = 0; i < 3; i++) w[i] = t1 * u1[i] + u2[i];
        add_ray(c, w);
        if (!dbl && std::abs(q) > 0.0) {
            const double t2 = Cc / q;
            for (int i = 0; i < 3; i++) w[i] = t2 * u1[i] + u2[i];
            add_ray(c, w);
        }
    } else {
        const double s1 = q / Cc;
        for (int i = 0; i < 3; i++) w[i] = u1[i] + s1 * u2[i];
        add_ray(c, w);
        if (!dbl && std::abs(q) > 0.0) {
            const double s2 = A / q;
            for (int i = 0; i < 3; i++) w[i] = u1[i] + s2 * u2[i];
            add_ray(c, w);
        }
    }
}

struct SplitMix64 {
    uint64_t state;
    explicit SplitMix64(uint64_t seed) : state(seed) {}
    uint64_t next()
    {
        uint64_t z = (state += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    int uniform(int n) { return static_cast<int>(next() % static_cast<uint64_t>(n)); }
};

int score_msac(const PnpObs *obs, int n, const PnpParams &p, const double R[9], const double t[3],
               double thr2, double *out_cost, uint8_t *inliers)
{
    int sup = 0;
    double cost = 0.0;
    for (int i = 0; i < n; i++) {
        const double X = obs[i].X[0], Y = obs[i].X[1], Z = obs[i].X[2];
        const double xc0 = R[0] * X + R[1] * Y + R[2] * Z + t[0];
        const double xc1 = R[3] * X + R[4] * Y + R[5] * Z + t[1];
        const double xc2 = R[6] * X + R[7] * Y + R[8] * Z + t[2];
        bool inl = false;
        if (xc2 > p.min_depth) {
            const double inv_z = 1.0 / xc2;
            const double du = p.fx * (xc0 * inv_z) + p.cx - obs[i].u;
            const double dv = p.fy * (xc1 * inv_z) + p.cy - obs[i].v;
            const double e2 = du * du + dv * dv;
            if (e2 <= thr2) {
                inl = true;
                sup++;
                cost += e2;
            } else {
                cost += thr2;
            }
        } else {
            cost += thr2;
        }
        if (inliers) inliers[i] = inl ? 1 : 0;
    }
    *out_cost = cost;
    return sup;
}

int ransac_needed(double w, int max_iters)
{
    const double w4 = w * w * w * w;
    if (w4 >= 1.0) return 1;
    if (w4 < 1e-9) return max_iters;
    constexpr double kLog1mConf = -9.2103403719761827;  // log(1 - 0.9999)
    const double denom = std::log(1.0 - w4);
    if (!(denom < -1e-12)) return max_iters;
    const double need = std::ceil(kLog1mConf / denom);
    if (need >= static_cast<double>(max_iters)) return max_iters;
    return std::max(1, static_cast<int>(need));
}

}  // namespace

int p3p_lambda_twist(const double y[3][3], const double x[3][3], double R[4][9], double t[4][3])
{
    P3PCtx c;
    std::memcpy(c.y, y, sizeof(c.y));
    std::memcpy(c.x, x, sizeof(c.x));
    c.count = 0;
    c.R = R;
    c.t = t;

    double d12[3], d13[3], d23[3], nx[3];
    sub3(x[0], x[1], d12);
    sub3(x[0], x[2], d13);
    sub3(x[1], x[2], d23);
    const double A12 = dot3(d12, d12), A13 = dot3(d13, d13), A23 = dot3(d23, d23);
    cross3(d12, d13, nx);
    const double detX = dot3(nx, nx);
    if (!(detX > 1e-10 * A12 * A13)) return 0;  // collinear or degenerate world points

    const double idet = 1.0 / detX;
    cross3(d13, nx, c.Xinv);
    cross3(nx, d12, c.Xinv + 3);
    for (int i = 0; i < 3; i++) c.Xinv[6 + i] = nx[i];
    for (int i = 0; i < 9; i++) c.Xinv[i] *= idet;

    const double s = 1.0 / A12;
    c.kscale = std::sqrt(A12);
    c.a12 = 1.0, c.a13 = A13 * s, c.a23 = A23 * s;
    c.b12 = -2.0 * dot3(y[0], y[1]);
    c.b13 = -2.0 * dot3(y[0], y[2]);
    c.b23 = -2.0 * dot3(y[1], y[2]);

    const double a12 = c.a12, a13 = c.a13, a23 = c.a23;
    const double h12 = c.b12 * 0.5, h13 = c.b13 * 0.5, h23 = c.b23 * 0.5;
    const double D1[9] = {a13 - a12, a13 * h12, -(a12 * h13), a13 * h12, a13, 0.0, -(a12 * h13), 0.0, -a12};
    const double D2[9] = {a23, 0.0, a23 * h13, 0.0, -a13, -(a13 * h23), a23 * h13, -(a13 * h23), a23 - a13};
    double Dp[9], Dm[9];
    for (int i = 0; i < 9; i++) Dp[i] = D1[i] + D2[i], Dm[i] = D1[i] - D2[i];

    const double c3 = det3(D2), c0 = det3(D1), p1 = det3(Dp), m1 = det3(Dm);
    const double c2 = (p1 + m1) * 0.5 - c0, c1 = (p1 - m1) * 0.5 - c3;
    double D0[9];
    const double *C;
    if (std::abs(c3) >= std::abs(c0)) {
        if (!(std::abs(c3) > 0.0)) return 0;
        const double g = cubic_root(c3, c2, c1, c0);
        for (int i = 0; i < 9; i++) D0[i] = D1[i] + g * D2[i];
        C = std::abs(g) > 1.0 ? D1 : D2;
    } else {
        const double mu = cubic_root(c0, c1, c2, c3);
        for (int i = 0; i < 9; i++) D0[i] = mu * D1[i] + D2[i];
        C = std::abs(mu) > 1.0 ? D2 : D1;
    }

    double e3[3];
    double fro = 0.0;
    for (int i = 0; i < 9; i++) fro += D0[i] * D0[i];
    const double n3 = null_vec(D0, e3);
    const double T = D0[0] + D0[4] + D0[8];
    const double Mm = D0[0] * D0[4] - D0[1] * D0[1] + D0[0] * D0[8] - D0[2] * D0[2] + D0[4] * D0[8] - D0[5] * D0[5];
    if (!(n3 > 1e-16 * (fro * fro))) {  // rank 1: D0 = sigma e e^T, one plane e^T L = 0
        int k = 0;
        double best = dot3(D0, D0);
        for (int i = 1; i < 3; i++) {
            const double nn = dot3(D0 + 3 * i, D0 + 3 * i);
            if (nn > best) best = nn, k = i;
        }
        double v[3] = {D0[3 * k], D0[3 * k + 1], D0[3 * k + 2]};
        cut_plane(c, v, C);
        return c.count;
    }
    if (Mm > 1e-9 * (T * T)) {  // definite on the complement of e3: L ~ e3 only
        add_ray(c, e3);
        return c.count;
    }

    double disc = T * T - 4.0 * Mm;
    if (disc < 0.0) disc = 0.0;
    const double sq = std::sqrt(disc);
    double s1 = (T + sq) * 0.5, s2 = (T - sq) * 0.5;
    if (std::abs(s2) > std::abs(s1)) std::swap(s1, s2);
    if (!(std::abs(s1) > 0.0)) return c.count;

    double Ms[9], e1[3], e2[3];
    for (int i = 0; i < 9; i++) Ms[i] = D0[i];
    Ms[0] -= s1, Ms[4] -= s1, Ms[8] -= s1;
    null_vec(Ms, e1);
    cross3(e3, e1, e2);

    const double r = -s2 / s1;
    if (!(r > 1e-10)) {  // sigma2 ~ 0: one plane e1^T L = 0
        cut_plane(c, e1, C);
        return c.count;
    }

    const double ss = std::sqrt(r);
    double v[3];
    for (int i = 0; i < 3; i++) v[i] = e1[i] - ss * e2[i];
    cut_plane(c, v, C);
    for (int i = 0; i < 3; i++) v[i] = e1[i] + ss * e2[i];
    cut_plane(c, v, C);
    return c.count;
}

int pnp_ransac_6dof(const PnpObs *obs, int n, const PnpParams &p, double R_cw[9], double t_cw[3], uint8_t *inliers)
{
    if (inliers && n > 0) std::memset(inliers, 0, static_cast<size_t>(n));
    if (!obs || n < 4 || n < p.min_inliers || !R_cw || !t_cw) return 0;
    if (!(p.fx > 0.0 && p.fy > 0.0 && p.reproj_px > 0.0 && p.max_iters > 0)) return 0;

    std::vector<std::array<double, 3>> bearings(static_cast<size_t>(n));
    const double inv_fx = 1.0 / p.fx;
    const double inv_fy = 1.0 / p.fy;
    for (int i = 0; i < n; i++) {
        const double bx = (obs[i].u - p.cx) * inv_fx;
        const double by = (obs[i].v - p.cy) * inv_fy;
        const double inv_n = 1.0 / std::sqrt(bx * bx + by * by + 1.0);
        bearings[i] = {bx * inv_n, by * inv_n, inv_n};
    }

    const double thr2 = p.reproj_px * p.reproj_px;
    const double check_thr2 = 4.0 * thr2;
    const double f_mean = 0.5 * (p.fx + p.fy);
    const double ang_thr = std::min(0.05, 5.0 * p.reproj_px / f_mean);
    const double sep = 1.0 - 0.5 * ang_thr * ang_thr;

    SplitMix64 rng(p.rng_seed);
    bool has_best = false;
    double best_R[9] = {};
    double best_t[3] = {};
    double best_cost = 1e300;
    int best_support = 0;

    const int min_iters = std::min(p.max_iters, 50);
    int need = p.max_iters;

    for (int it = 0; it < p.max_iters && (it < min_iters || it < need); it++) {
        int id[4];
        for (int k = 0; k < 4; k++) {
            for (;;) {
                id[k] = rng.uniform(n);
                bool dup = false;
                for (int j = 0; j < k; j++) dup |= (id[j] == id[k]);
                if (!dup) break;
            }
        }

        double yy[3][3], xx[3][3];
        for (int k = 0; k < 3; k++) {
            const auto &b = bearings[id[k]];
            yy[k][0] = b[0], yy[k][1] = b[1], yy[k][2] = b[2];
            xx[k][0] = obs[id[k]].X[0], xx[k][1] = obs[id[k]].X[1], xx[k][2] = obs[id[k]].X[2];
        }

        bool too_close = false;
        for (int a = 0; a < 3 && !too_close; a++)
            for (int b = a + 1; b < 3; b++)
                if (dot3(yy[a], yy[b]) > sep) too_close = true;
        if (too_close) continue;

        double Rs[4][9], ts[4][3];
        const int ns = p3p_lambda_twist(yy, xx, Rs, ts);
        if (ns <= 0) continue;

        const PnpObs &chk = obs[id[3]];
        bool improved = false;
        for (int s = 0; s < ns; s++) {
            const double *R = Rs[s];
            const double *t = ts[s];
            const double xc2 = R[6] * chk.X[0] + R[7] * chk.X[1] + R[8] * chk.X[2] + t[2];
            if (!(xc2 > p.min_depth)) continue;
            const double xc0 = R[0] * chk.X[0] + R[1] * chk.X[1] + R[2] * chk.X[2] + t[0];
            const double xc1 = R[3] * chk.X[0] + R[4] * chk.X[1] + R[5] * chk.X[2] + t[1];
            const double inv_z = 1.0 / xc2;
            const double du = p.fx * (xc0 * inv_z) + p.cx - chk.u;
            const double dv = p.fy * (xc1 * inv_z) + p.cy - chk.v;
            if (du * du + dv * dv > check_thr2) continue;

            double cost = 0.0;
            const int sup = score_msac(obs, n, p, R, t, thr2, &cost, nullptr);
            if (!has_best || cost < best_cost || (cost == best_cost && sup > best_support)) {
                has_best = true;
                best_cost = cost;
                best_support = sup;
                std::memcpy(best_R, R, sizeof(best_R));
                std::memcpy(best_t, t, sizeof(best_t));
                improved = true;
            }
        }
        if (improved) need = ransac_needed(static_cast<double>(best_support) / static_cast<double>(n), p.max_iters);
    }

    if (!has_best || best_support < p.min_inliers) return 0;

    std::memcpy(R_cw, best_R, sizeof(best_R));
    std::memcpy(t_cw, best_t, sizeof(best_t));
    double final_cost = 0.0;
    return score_msac(obs, n, p, best_R, best_t, thr2, &final_cost, inliers);
}

}  // namespace kern
}  // namespace ls
