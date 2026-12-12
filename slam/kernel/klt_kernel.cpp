#include "kernel/klt_kernel.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "kernel/arena.h"
#include "kernel/opcount.h"

namespace ls {
namespace kern {

void klt_build_pyr(const uint8_t *img, int w, int h, int stride, int max_level, KltPyr *out, bool count_ops)
{
    if (!img || w <= 0 || h <= 0) {
        out->clear();
        return;
    }
    const int L = std::min(std::max(max_level, 0), kKltMaxLevels - 1);
    int nl = 0;
    size_t total = 0;
    int cw = w, ch = h;
    for (int l = 0; l <= L; l++) {
        if (l > 0 && (cw < 16 || ch < 16)) break;
        out->w[l] = cw;
        out->h[l] = ch;
        out->off[l] = total;
        total += (size_t)cw * (size_t)ch;
        nl++;
        cw /= 2;
        ch /= 2;
    }
    out->n_levels = nl;
    if (out->buf.size() < total) out->buf.resize(total);

    // Level 0 copy (handles arbitrary row stride)
    uint8_t *dst0 = out->buf.data();
    if (stride == w) {
        std::memcpy(dst0, img, (size_t)w * (size_t)h);
    } else {
        for (int y = 0; y < h; y++) std::memcpy(dst0 + (size_t)y * w, img + (size_t)y * stride, (size_t)w);
    }

    // Levels 1..nl-1: 2x2 box average with rounding (vio_test sparse_align.cpp, commit 7c6288e)
    unsigned long long ops_add = 0;
    for (int l = 1; l < nl; l++) {
        const uint8_t *src = out->buf.data() + out->off[l - 1];
        uint8_t *dst = out->buf.data() + out->off[l];
        const int sw = out->w[l - 1];
        const int dw = out->w[l], dh = out->h[l];
        for (int y = 0; y < dh; y++) {
            const uint8_t *r0 = src + (size_t)(2 * y) * sw;
            const uint8_t *r1 = r0 + sw;
            uint8_t *d = dst + (size_t)y * dw;
            for (int x = 0; x < dw; x++) {
                const int s = (int)r0[2 * x] + (int)r0[2 * x + 1] + (int)r1[2 * x] + (int)r1[2 * x + 1] + 2;
                d[x] = (uint8_t)(s >> 2);
            }
        }
        ops_add += (unsigned long long)dw * (unsigned long long)dh * 4ULL;
    }
    if (count_ops) g_ops[PH_KLT_PYR].add += ops_add;
}

namespace {

inline bool inside(const KltLevel &im, float x, float y, float margin)
{
    return x >= margin && y >= margin && x < (float)(im.w - 1) - margin && y < (float)(im.h - 1) - margin;
}

inline float sample_bilinear(const KltLevel &im, float x, float y)
{
    const int x0 = (int)x;
    const int y0 = (int)y;
    const float ax = x - (float)x0;
    const float ay = y - (float)y0;
    const uint8_t *r0 = im.data + (size_t)y0 * im.stride + x0;
    const uint8_t *r1 = r0 + im.stride;
    const float v0 = (float)r0[0] + ax * ((float)r0[1] - (float)r0[0]);
    const float v1 = (float)r1[0] + ax * ((float)r1[1] - (float)r1[0]);
    return v0 + ay * (v1 - v0);
}

// 4x4 SPD Cholesky solve (A lower triangle stored in row-major 4x4, solves A x = b in place)
inline bool chol4_solve(const float A[16], const float b[4], float x[4])
{
    float L[16] = {};
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j <= i; j++) {
            float s = A[4 * i + j];
            for (int k = 0; k < j; k++) s -= L[4 * i + k] * L[4 * j + k];
            if (i == j) {
                if (!(s > 1e-12f) || !std::isfinite(s)) return false;
                L[4 * i + i] = std::sqrt(s);
            } else {
                L[4 * i + j] = s / L[4 * j + j];
            }
        }
    }
    float y[4];
    for (int i = 0; i < 4; i++) {
        float s = b[i];
        for (int k = 0; k < i; k++) s -= L[4 * i + k] * y[k];
        y[i] = s / L[4 * i + i];
    }
    for (int i = 3; i >= 0; i--) {
        float s = y[i];
        for (int k = i + 1; k < 4; k++) s -= L[4 * k + i] * x[k];
        x[i] = s / L[4 * i + i];
    }
    return std::isfinite(x[0]) && std::isfinite(x[1]) && std::isfinite(x[2]) && std::isfinite(x[3]);
}

constexpr int kMaxPatchPx = 21 * 21;
constexpr int kMaxPadPx = 23 * 23;

struct PatchWork {
    float Ipad[kMaxPadPx];
    float Iref[kMaxPatchPx];
    float gx[kMaxPatchPx];
    float gy[kMaxPatchPx];
    float Icur[kMaxPatchPx];
};

bool track_one_level(const KltLevel &prev, const KltLevel &cur, float x0, float y0, float *x1, float *y1, int half, const KltOptions &opt,
                     PatchWork &W, unsigned long long *ops)
{
    const float margin_ref = (float)half + 1.001f;
    const float margin_cur = (float)half + 0.001f;
    if (!inside(prev, x0, y0, margin_ref)) return false;

    const int side = 2 * half + 1;
    const int pad = side + 2;
    const int np = side * side;
    const float inv_np = 1.0f / (float)np;
    const float gain = (opt.photo == KltPhoto::None) ? opt.gain : 1.0f;

    // 1. Sample padded reference patch once with constant bilinear weights, then central diffs
    {
        const int ix = (int)std::floor(x0);
        const int iy = (int)std::floor(y0);
        const float ax = x0 - (float)ix;
        const float ay = y0 - (float)iy;
        const float w00 = (1.0f - ax) * (1.0f - ay) * gain;
        const float w10 = ax * (1.0f - ay) * gain;
        const float w01 = (1.0f - ax) * ay * gain;
        const float w11 = ax * ay * gain;
        const int h1 = half + 1;
        for (int dy = -h1; dy <= h1; dy++) {
            const uint8_t *r0 = prev.data + (size_t)(iy + dy) * prev.stride + (ix - h1);
            const uint8_t *r1 = r0 + prev.stride;
            float *dst = W.Ipad + (dy + h1) * pad;
            for (int k = 0; k < pad; k++)
                dst[k] = w00 * (float)r0[k] + w10 * (float)r0[k + 1] + w01 * (float)r1[k] + w11 * (float)r1[k + 1];
        }
    }
    float sum_ref = 0.0f;
    int idx = 0;
    for (int y = 1; y <= side; y++) {
        const float *rm = W.Ipad + (y - 1) * pad;
        const float *rc = W.Ipad + y * pad;
        const float *rp = W.Ipad + (y + 1) * pad;
        for (int x = 1; x <= side; x++) {
            const float v = rc[x];
            W.Iref[idx] = v;
            W.gx[idx] = 0.5f * (rc[x + 1] - rc[x - 1]);
            W.gy[idx] = 0.5f * (rp[x] - rm[x]);
            sum_ref += v;
            idx++;
        }
    }
    if (ops) *ops += (unsigned long long)pad * (unsigned long long)pad * 7ULL + (unsigned long long)np * 4ULL;

    // Mean normalization (Basalt-style): exact multiplicative gain invariance
    float inv_mean_ref = 1.0f;
    if (opt.photo == KltPhoto::MeanNorm) {
        const float mean_ref = sum_ref * inv_np;
        if (mean_ref < 5.0f) return false;
        inv_mean_ref = 1.0f / mean_ref;
        for (int k = 0; k < np; k++) {
            W.Iref[k] *= inv_mean_ref;
            W.gx[k] *= inv_mean_ref;
            W.gy[k] *= inv_mean_ref;
        }
        if (ops) *ops += (unsigned long long)np * 3ULL;
    }

    // 2. Build constant 2x2 (or 4x4 affine) Hessian
    float h00 = 0.0f, h01 = 0.0f, h11 = 0.0f;
    for (int k = 0; k < np; k++) {
        h00 += W.gx[k] * W.gx[k];
        h01 += W.gx[k] * W.gy[k];
        h11 += W.gy[k] * W.gy[k];
    }
    if (ops) *ops += (unsigned long long)np * 6ULL;

    // Minimum eigenvalue texture gate (matches OpenCV minEigThreshold scaling)
    const float tr = h00 + h11;
    const float det2 = h00 * h11 - h01 * h01;
    const float disc = std::max(0.0f, tr * tr - 4.0f * det2);
    const float min_eig = 0.5f * (tr - std::sqrt(disc)) * inv_np;
    // Scale threshold when intensities are in [0, 255] vs mean-normalized [~1]
    const float eig_scale = (opt.photo == KltPhoto::MeanNorm) ? (1.0f / (128.0f * 128.0f)) : 1.0f;
    if (!(det2 > 1e-12f) || min_eig < opt.min_eig * 255.0f * 255.0f * eig_scale * 0.01f) return false;

    float inv_det2 = 1.0f / det2;
    float H4[16] = {};
    if (opt.photo == KltPhoto::Affine) {
        // State: [du_s, dv_s, da, db] where du = du_s / (1 + a), dv = dv_s / (1 + a),
        // model: I_cur(p) ~ (1 + a) * I_ref + b, residual r = I_cur - ((1 + a) * I_ref + b),
        // Jacobian wrt (du_s, dv_s, da, db): [gx, gy, -I_ref, -1].
        H4[0] = h00;
        H4[1] = H4[4] = h01;
        H4[5] = h11;
        float h02 = 0.0f, h12 = 0.0f, h22 = 0.0f, h03 = 0.0f, h13 = 0.0f, h23 = 0.0f;
        for (int k = 0; k < np; k++) {
            const float ir = -W.Iref[k];
            h02 += W.gx[k] * ir;
            h12 += W.gy[k] * ir;
            h22 += ir * ir;
            h03 -= W.gx[k];
            h13 -= W.gy[k];
            h23 -= ir;
        }
        // Tiny Tikhonov prior on (da, db) so flat/uniform patches stay SPD
        H4[2] = H4[8] = h02;
        H4[3] = H4[12] = h03;
        H4[6] = H4[9] = h12;
        H4[7] = H4[13] = h13;
        H4[10] = h22 + 1.0f * (float)np;
        H4[11] = H4[14] = h23;
        H4[15] = (float)np + 1e-3f * (float)np;
        if (ops) *ops += (unsigned long long)np * 12ULL;
    }

    // 3. Gauss-Newton iterations
    float cx = *x1, cy = *y1;
    float a = 0.0f, b = 0.0f;  // affine brightness params (used only when Affine)
    const float eps2 = opt.eps * opt.eps;
    for (int it = 0; it < opt.max_iters; it++) {
        if (!inside(cur, cx, cy, margin_cur)) return false;
        const int ix = (int)std::floor(cx);
        const int iy = (int)std::floor(cy);
        const float ax = cx - (float)ix;
        const float ay = cy - (float)iy;
        const float w00 = (1.0f - ax) * (1.0f - ay);
        const float w10 = ax * (1.0f - ay);
        const float w01 = (1.0f - ax) * ay;
        const float w11 = ax * ay;
        float sum_cur = 0.0f;
        int k = 0;
        for (int dy = -half; dy <= half; dy++) {
            const uint8_t *r0 = cur.data + (size_t)(iy + dy) * cur.stride + (ix - half);
            const uint8_t *r1 = r0 + cur.stride;
            for (int x = 0; x < side; x++) {
                const float v = w00 * (float)r0[x] + w10 * (float)r0[x + 1] + w01 * (float)r1[x] + w11 * (float)r1[x + 1];
                W.Icur[k++] = v;
                sum_cur += v;
            }
        }
        if (ops) *ops += (unsigned long long)np * 7ULL;

        float du = 0.0f, dv = 0.0f;
        if (opt.photo == KltPhoto::MeanNorm) {
            const float mean_cur = sum_cur * inv_np;
            if (mean_cur < 5.0f) return false;
            const float inv_mc = 1.0f / mean_cur;
            float g0 = 0.0f, g1 = 0.0f;
            for (int i = 0; i < np; i++) {
                const float r = W.Icur[i] * inv_mc - W.Iref[i];
                g0 += W.gx[i] * r;
                g1 += W.gy[i] * r;
            }
            du = -(h11 * g0 - h01 * g1) * inv_det2;
            dv = -(-h01 * g0 + h00 * g1) * inv_det2;
            if (ops) *ops += (unsigned long long)np * 6ULL + 8ULL;
        } else if (opt.photo == KltPhoto::Affine) {
            float g[4] = {};
            for (int i = 0; i < np; i++) {
                const float ir = W.Iref[i];
                const float r = W.Icur[i] - ((1.0f + a) * ir + b);
                g[0] += W.gx[i] * r;
                g[1] += W.gy[i] * r;
                g[2] -= ir * r;
                g[3] -= r;
            }
            // Add prior gradient on (a, b)
            g[2] += 1.0f * (float)np * a;
            g[3] += 1e-3f * (float)np * b;
            float rhs[4] = {-g[0], -g[1], -g[2], -g[3]};
            float dx4[4];
            if (!chol4_solve(H4, rhs, dx4)) return false;
            const float inv_1pa = 1.0f / std::max(0.25f, 1.0f + a);
            du = dx4[0] * inv_1pa;
            dv = dx4[1] * inv_1pa;
            a = std::max(-0.75f, std::min(3.0f, a + dx4[2]));
            b = std::max(-128.0f, std::min(128.0f, b + dx4[3]));
            if (ops) *ops += (unsigned long long)np * 12ULL + 60ULL;
        } else {
            float g0 = 0.0f, g1 = 0.0f;
            for (int i = 0; i < np; i++) {
                const float r = W.Icur[i] - W.Iref[i];
                g0 += W.gx[i] * r;
                g1 += W.gy[i] * r;
            }
            du = -(h11 * g0 - h01 * g1) * inv_det2;
            dv = -(-h01 * g0 + h00 * g1) * inv_det2;
            if (ops) *ops += (unsigned long long)np * 5ULL + 8ULL;
        }

        if (!std::isfinite(du) || !std::isfinite(dv)) return false;
        cx += du;
        cy += dv;
        if (du * du + dv * dv < eps2) break;
    }

    if (!inside(cur, cx, cy, margin_cur)) return false;
    *x1 = cx;
    *y1 = cy;
    return true;
}

}  // namespace

void klt_track_points(const KltPyr &prev, const KltPyr &cur, const KltPt *pts0, KltPt *pts1, uint8_t *status, int n, bool use_init,
                      const KltOptions &opt)
{
    if (n <= 0) return;
    if (prev.empty() || cur.empty()) {
        std::memset(status, 0, (size_t)n);
        return;
    }
    const int nl = std::min({prev.n_levels, cur.n_levels, opt.max_level + 1});
    const int win = std::max(5, std::min(21, opt.win | 1));
    const int half = win / 2;

    PatchWork W;
    unsigned long long ops = 0;
    unsigned long long *ops_ptr = opt.count_ops ? &ops : nullptr;

    for (int i = 0; i < n; i++) {
        const float x0_0 = pts0[i].x, y0_0 = pts0[i].y;
        float x1_0 = use_init ? pts1[i].x : x0_0;
        float y1_0 = use_init ? pts1[i].y : y0_0;
        if (!std::isfinite(x0_0) || !std::isfinite(y0_0) || !std::isfinite(x1_0) || !std::isfinite(y1_0)) {
            status[i] = 0;
            continue;
        }
        bool ok = true;
        // Coarse-to-fine pyramid propagation
        const float s_top = 1.0f / (float)(1 << (nl - 1));
        float cx = (x1_0 + 0.5f) * s_top - 0.5f;
        float cy = (y1_0 + 0.5f) * s_top - 0.5f;

        for (int l = nl - 1; l >= 0; l--) {
            const float sl = 1.0f / (float)(1 << l);
            const float rx = (x0_0 + 0.5f) * sl - 0.5f;
            const float ry = (y0_0 + 0.5f) * sl - 0.5f;
            if (l > 0 && !inside(prev.level(l), rx, ry, (float)half + 1.001f)) {
                // Skip coarse level near image border rather than dropping valid border features
                cx = (cx + 0.5f) * 2.0f - 0.5f;
                cy = (cy + 0.5f) * 2.0f - 0.5f;
                continue;
            }
            if (!track_one_level(prev.level(l), cur.level(l), rx, ry, &cx, &cy, half, opt, W, ops_ptr)) {
                ok = false;
                break;
            }
            if (l > 0) {
                cx = (cx + 0.5f) * 2.0f - 0.5f;
                cy = (cy + 0.5f) * 2.0f - 0.5f;
            }
        }
        status[i] = ok ? 1 : 0;
        if (ok) pts1[i] = {cx, cy};
    }

    if (opt.count_ops) g_ops[PH_KLT_TRACK].other += ops;
}

void klt_track_fb(const KltPyr &prev, const KltPyr &cur, const KltPt *pts0, KltPt *pts1, uint8_t *status, int n, bool use_init,
                  const KltOptions &opt, float fb_thresh, int fb_levels)
{
    klt_track_points(prev, cur, pts0, pts1, status, n, use_init, opt);
    if (!(fb_thresh > 0.0f) || n <= 0) return;

    // Compact surviving points in Arena (zero heap allocation in hot path)
    Arena &A = global_arena();
    const size_t mark = A.mark();
    int *idx = A.array<int>(n);
    KltPt *b_src = A.array<KltPt>(n);
    KltPt *b_dst = A.array<KltPt>(n);
    uint8_t *bst = A.array<uint8_t>(n);
    int m = 0;
    for (int i = 0; i < n; i++) {
        if (!status[i]) continue;
        idx[m] = i;
        b_src[m] = pts1[i];
        b_dst[m] = pts0[i];
        bst[m] = 0;
        m++;
    }
    if (m == 0) {
        A.release(mark);
        return;
    }

    KltOptions bopt = opt;
    if (fb_levels >= 0) bopt.max_level = std::min(fb_levels, opt.max_level);
    // Reverse gain for backward pass if photo == None
    if (bopt.photo == KltPhoto::None && opt.gain > 0.0f) bopt.gain = 1.0f / opt.gain;
    klt_track_points(cur, prev, b_src, b_dst, bst, m, true, bopt);

    const float fb2 = fb_thresh * fb_thresh;
    for (int k = 0; k < m; k++) {
        const int i = idx[k];
        if (!bst[k]) {
            status[i] = 0;
            continue;
        }
        const float dx = b_dst[k].x - pts0[i].x;
        const float dy = b_dst[k].y - pts0[i].y;
        if (dx * dx + dy * dy > fb2) status[i] = 0;
    }
    A.release(mark);
}

}  // namespace kern
}  // namespace ls
