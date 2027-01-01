#include "kernel/feat_kernel.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>

#include "kernel/arena.h"
#include "kernel/opcount.h"

namespace ls {
namespace kern {

namespace {

// Clean-room deterministic 256-pair upright BRIEF-G II pattern in [-15, 15]^2
// (isotropic Gaussian N(0, (31/5)^2), Box-Muller with fixed xorshift64 seed, non-degenerate pairs).
struct BriefPattern {
    int8_t dx1[256], dy1[256], dx2[256], dy2[256];
    BriefPattern()
    {
        uint64_t s = 0x9E3779B97F4A7C15ULL;
        auto next_u = [&]() -> double {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            return ((double)(s >> 11) + 0.5) * (1.0 / 9007199254740992.0);
        };
        auto next_g = [&]() -> int8_t {
            constexpr double kSigma = 31.0 / 5.0;
            const double u1 = std::max(1e-12, next_u());
            const double u2 = next_u();
            const double z = std::sqrt(-2.0 * std::log(u1)) * std::cos(6.28318530717958647692 * u2);
            const int v = (int)std::lround(z * kSigma);
            return (int8_t)std::max(-15, std::min(15, v));
        };
        for (int i = 0; i < 256; i++) {
            int8_t x1, y1, x2, y2;
            do {
                x1 = next_g(), y1 = next_g(), x2 = next_g(), y2 = next_g();
            } while ((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) < 9);  // >= 3 px separation
            dx1[i] = x1, dy1[i] = y1, dx2[i] = x2, dy2[i] = y2;
        }
    }
};

const BriefPattern &brief_pattern()
{
    static const BriefPattern p;
    return p;
}

// Bilinear resize from src (sw x sh, stride sstr) to dst (dw x dh, contiguous)
void resize_bilinear(const uint8_t *src, int sw, int sh, int sstr, uint8_t *dst, int dw, int dh, unsigned long long *ops)
{
    const float sx = (float)sw / (float)dw;
    const float sy = (float)sh / (float)dh;
    for (int y = 0; y < dh; y++) {
        float fy = ((float)y + 0.5f) * sy - 0.5f;
        if (fy < 0.0f) fy = 0.0f;
        if (fy > (float)(sh - 1)) fy = (float)(sh - 1);
        const int y0 = std::min((int)fy, sh - 2);
        const float ay = fy - (float)y0;
        const uint8_t *r0 = src + (size_t)y0 * sstr;
        const uint8_t *r1 = r0 + sstr;
        uint8_t *out = dst + (size_t)y * dw;
        for (int x = 0; x < dw; x++) {
            float fx = ((float)x + 0.5f) * sx - 0.5f;
            if (fx < 0.0f) fx = 0.0f;
            if (fx > (float)(sw - 1)) fx = (float)(sw - 1);
            const int x0 = std::min((int)fx, sw - 2);
            const float ax = fx - (float)x0;
            const float v0 = (float)r0[x0] + ax * ((float)r0[x0 + 1] - (float)r0[x0]);
            const float v1 = (float)r1[x0] + ax * ((float)r1[x0 + 1] - (float)r1[x0]);
            const int v = (int)(v0 + ay * (v1 - v0) + 0.5f);
            out[x] = (uint8_t)std::max(0, std::min(255, v));
        }
    }
    if (ops) *ops += (unsigned long long)dw * (unsigned long long)dh * 7ULL;
}

// Separable 5x5 binomial Gaussian blur ([1, 4, 6, 4, 1] / 16) using Arena temp buffer
void blur5x5(const uint8_t *src, int w, int h, int stride, uint8_t *dst, uint16_t *tmp, unsigned long long *ops)
{
    // Horizontal pass into uint16_t tmp (sum * 16)
    for (int y = 0; y < h; y++) {
        const uint8_t *s = src + (size_t)y * stride;
        uint16_t *t = tmp + (size_t)y * w;
        if (w < 5) {
            for (int x = 0; x < w; x++) t[x] = (uint16_t)(s[x] * 16);
            continue;
        }
        t[0] = (uint16_t)(11 * s[0] + 4 * s[1] + s[2]);
        t[1] = (uint16_t)(5 * s[0] + 6 * s[1] + 4 * s[2] + s[3]);
        for (int x = 2; x < w - 2; x++)
            t[x] = (uint16_t)(s[x - 2] + 4 * s[x - 1] + 6 * s[x] + 4 * s[x + 1] + s[x + 2]);
        t[w - 2] = (uint16_t)(s[w - 4] + 4 * s[w - 3] + 6 * s[w - 2] + 5 * s[w - 1]);
        t[w - 1] = (uint16_t)(s[w - 3] + 4 * s[w - 2] + 11 * s[w - 1]);
    }
    // Vertical pass (/ 256 with rounding)
    for (int y = 0; y < h; y++) {
        const int y0 = std::max(0, y - 2), y1 = std::max(0, y - 1);
        const int y3 = std::min(h - 1, y + 1), y4 = std::min(h - 1, y + 2);
        const uint16_t *r0 = tmp + (size_t)y0 * w;
        const uint16_t *r1 = tmp + (size_t)y1 * w;
        const uint16_t *r2 = tmp + (size_t)y * w;
        const uint16_t *r3 = tmp + (size_t)y3 * w;
        const uint16_t *r4 = tmp + (size_t)y4 * w;
        uint8_t *d = dst + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            const uint32_t v = (uint32_t)r0[x] + 4u * r1[x] + 6u * r2[x] + 4u * r3[x] + r4[x] + 128u;
            d[x] = (uint8_t)(v >> 8);
        }
    }
    if (ops) *ops += (unsigned long long)w * (unsigned long long)h * 16ULL;
}

// Separable 3x3 binomial blur ([1, 2, 1] / 4) using Arena temp buffer (pure add/shift)
void blur3x3(const uint8_t *src, int w, int h, int stride, uint8_t *dst, uint16_t *tmp, unsigned long long *ops)
{
    for (int y = 0; y < h; y++) {
        const uint8_t *s = src + (size_t)y * stride;
        uint16_t *t = tmp + (size_t)y * w;
        if (w < 3) {
            for (int x = 0; x < w; x++) t[x] = (uint16_t)(s[x] * 4);
            continue;
        }
        t[0] = (uint16_t)(3 * s[0] + s[1]);
        for (int x = 1; x < w - 1; x++) t[x] = (uint16_t)(s[x - 1] + 2 * s[x] + s[x + 1]);
        t[w - 1] = (uint16_t)(s[w - 2] + 3 * s[w - 1]);
    }
    for (int y = 0; y < h; y++) {
        const uint16_t *r0 = tmp + (size_t)std::max(0, y - 1) * w;
        const uint16_t *r1 = tmp + (size_t)y * w;
        const uint16_t *r2 = tmp + (size_t)std::min(h - 1, y + 1) * w;
        uint8_t *d = dst + (size_t)y * w;
        for (int x = 0; x < w; x++) d[x] = (uint8_t)(((uint32_t)r0[x] + 2u * r1[x] + r2[x] + 8u) >> 4);
    }
    if (ops) *ops += (unsigned long long)w * (unsigned long long)h * 8ULL;
}

// Compute 256-bit BRIEF descriptor at integer pixel (ix, iy) on blurred image using pattern P
inline void compute_brief(const uint8_t *blur, int w, int ix, int iy, const BriefPattern &P, uint8_t desc[32])
{
    const uint8_t *center = blur + (size_t)iy * w + ix;
    for (int b = 0; b < 32; b++) {
        uint8_t byte = 0;
        const int base = b * 8;
        for (int k = 0; k < 8; k++) {
            const int i = base + k;
            const uint8_t v1 = center[(int)P.dy1[i] * w + (int)P.dx1[i]];
            const uint8_t v2 = center[(int)P.dy2[i] * w + (int)P.dx2[i]];
            if (v1 < v2) byte |= (uint8_t)(1u << k);
        }
        desc[b] = byte;
    }
}

inline void compute_brief_kb4(const uint8_t *blur, int w, int h, int stride, int ix, int iy, const BriefPattern &P,
                             float fx, float fy, float cx, float cy, const float d[4], uint8_t desc[32])
{
    auto sample = [&](float x, float y) -> float {
        const int x0 = std::max(0, std::min(w - 2, (int)std::floor(x)));
        const int y0 = std::max(0, std::min(h - 2, (int)std::floor(y)));
        const float ax = std::max(0.0f, std::min(1.0f, x - (float)x0));
        const float ay = std::max(0.0f, std::min(1.0f, y - (float)y0));
        const uint8_t *p = blur + (size_t)y0 * stride + x0;
        const float a = (float)p[0] + ax * (float)(p[1] - p[0]);
        const float b = (float)p[stride] + ax * (float)(p[stride + 1] - p[stride]);
        return a + ay * (b - a);
    };
    auto to_rect = [&](float x, float y, float &rx, float &ry) {
        const float mx = (x - cx) / fx, my = (y - cy) / fy;
        const float td = std::hypot(mx, my);
        if (td < 1e-6f) {
            rx = cx, ry = cy;
            return;
        }
        float th = td;
        for (int i = 0; i < 15; i++) {
            const float t2 = th * th, t4 = t2 * t2;
            const float f = th * (1.0f + d[0] * t2 + d[1] * t4 + d[2] * t4 * t2 + d[3] * t4 * t4) - td;
            const float df = 1.0f + t2 * (3.0f * d[0] + t2 * (5.0f * d[1] + t2 * (7.0f * d[2] + 9.0f * t2 * d[3])));
            if (!(df > 1e-6f)) break;
            const float step = f / df;
            th = std::max(0.0f, std::min(1.569f, th - step));
            if (std::abs(step) < 1e-7f) break;
        }
        const float s = std::tan(th) / td;
        rx = fx * mx * s + cx, ry = fy * my * s + cy;
    };
    auto to_raw = [&](float x, float y, float &rx, float &ry) {
        const float mx = (x - cx) / fx, my = (y - cy) / fy;
        const float r = std::hypot(mx, my);
        if (r < 1e-6f) {
            rx = cx, ry = cy;
            return;
        }
        const float th = std::atan(r);
        const float t2 = th * th, t4 = t2 * t2;
        const float td = th * (1.0f + d[0] * t2 + d[1] * t4 + d[2] * t4 * t2 + d[3] * t4 * t4);
        const float s = td / r;
        rx = fx * mx * s + cx, ry = fy * my * s + cy;
    };
    float rcx, rcy;
    to_rect((float)ix, (float)iy, rcx, rcy);
    for (int b = 0; b < 32; b++) {
        uint8_t byte = 0;
        for (int k = 0; k < 8; k++) {
            const int i = b * 8 + k;
            float x1, y1, x2, y2;
            to_raw(rcx + (float)P.dx1[i], rcy + (float)P.dy1[i], x1, y1);
            to_raw(rcx + (float)P.dx2[i], rcy + (float)P.dy2[i], x2, y2);
            if (sample(x1, y1) < sample(x2, y2)) byte |= (uint8_t)(1u << k);
        }
        desc[b] = byte;
    }
}

struct BriefLevel {
    std::unique_ptr<uint8_t[]> storage;
    const uint8_t *pixels = nullptr;
    int w = 0, h = 0, stride = 0;
};

// Many BRIEF pairs share an endpoint. Interpolate each distinct offset once per keypoint.
struct BriefSamples {
    int8_t dx[512], dy[512];
    uint16_t first[256], second[256];
    int count = 0, extent = 0;

    explicit BriefSamples(const BriefPattern &pat)
    {
        constexpr int radius = 22, width = 2 * radius + 1;
        uint16_t indices[width * width] = {};
        auto add = [&](int x, int y) {
            uint16_t &id = indices[(y + radius) * width + x + radius];
            if (id == 0) {
                dx[count] = (int8_t)x;
                dy[count] = (int8_t)y;
                extent = std::max({extent, std::abs(x), std::abs(y)});
                id = (uint16_t)++count;
            }
            return (uint16_t)(id - 1);
        };
        for (int i = 0; i < 256; i++) {
            first[i] = add(pat.dx1[i], pat.dy1[i]);
            second[i] = add(pat.dx2[i], pat.dy2[i]);
        }
    }
};

bool compute_brief_spherical(const std::vector<BriefLevel> &pyr, int level, float scale, float log_step,
                             const FeatOptions &opt, const BriefSamples &pat, FeatKp &kp)
{
    const float mx = (kp.x - opt.cam_cx) / opt.cam_fx;
    const float my = (kp.y - opt.cam_cy) / opt.cam_fy;
    const float td = std::sqrt(mx * mx + my * my);
    const float *d = opt.cam_d;
    float radial = 1.0f, tangent = 1.0f;
    float ax = 0.0f, ay = 0.0f;
    if (td > 1e-6f) {
        // Invert the forward-facing branch of the KB4 angle polynomial.
        constexpr float max_theta = 1.57079632679f;
        float theta = std::min(td, max_theta);
        bool converged = false;
        for (int i = 0; i < 15; i++) {
            const float t2 = theta * theta;
            const float projected = theta * (1.0f + t2 * (d[0] + t2 * (d[1] + t2 * (d[2] + t2 * d[3]))));
            radial = 1.0f + t2 * (3.0f * d[0] + t2 * (5.0f * d[1] + t2 * (7.0f * d[2] + t2 * 9.0f * d[3])));
            if (!(radial > 1e-6f)) return false;
            const float error = projected - td;
            if (std::abs(error) < 1e-6f) {
                converged = true;
                break;
            }
            const float next = std::clamp(theta - error / radial, 0.0f, max_theta);
            if (next == theta) break;
            theta = next;
        }
        if (!converged) return false;
        tangent = td / std::sin(theta);
        ax = mx / td;
        ay = my / td;
    }

    if (!opt.kb4_spherical_patch) {
        radial = 1.0f;
        tangent = 1.0f;
    }
    // A raw octave at the rim is effectively coarser by log(1/radial)/log(scale).
    // Invert that mapping to find the closest active image octave for the desired angular patch.
    int sample_level = level;
    if (level > 0 && log_step > 0.0f) {
        const float offset = std::clamp(-std::log(radial) / log_step, 0.0f, (float)level);
        sample_level -= (int)std::lround(offset);
    }
    const BriefLevel &src = pyr[sample_level];
    const float sx = (float)src.w / pyr[0].w;
    const float sy = (float)src.h / pyr[0].h;
    const float x = (kp.x + 0.5f) * sx - 0.5f;
    const float y = (kp.y + 0.5f) * sy - 0.5f;

    // Parallel-transport the camera X/Y axes to the unit ray along its meridian.
    // In that basis J = diag(fx,fy) [t I + (r-t) a a^T] diag(1/fx,1/fy).
    // r = d(theta_d)/d(theta), t = theta_d/sin(theta), a = radial direction in the image.
    const float delta = radial - tangent;
    const float xy = delta * ax * ay;
    const float j00 = scale * sx * (tangent + delta * ax * ax);
    const float j01 = scale * sx * xy * (opt.cam_fx / opt.cam_fy);
    const float j10 = scale * sy * xy * (opt.cam_fy / opt.cam_fx);
    const float j11 = scale * sy * (tangent + delta * ay * ay);
    const float rx = pat.extent * (std::abs(j00) + std::abs(j01));
    const float ry = pat.extent * (std::abs(j10) + std::abs(j11));
    // Keep a pixel of slack for bilinear taps and float rounding at the footprint boundary.
    if (!(x - rx >= 1.0f && y - ry >= 1.0f && x + rx < src.w - 2 && y + ry < src.h - 2))
        return false;

    // Quantize the affine warp once, then use 8-bit bilinear weights in the hot loop.
    // Keep the interpolated values at full precision for the BRIEF comparisons.
    constexpr int frac_bits = 12, one = 1 << frac_bits;
    const int xq = (int)std::lround(x * one), yq = (int)std::lround(y * one);
    const int j00q = (int)std::lround(j00 * one), j01q = (int)std::lround(j01 * one);
    const int j10q = (int)std::lround(j10 * one), j11q = (int)std::lround(j11 * one);
    auto sample = [&](int dx, int dy) {
        const int u = xq + j00q * dx + j01q * dy, v = yq + j10q * dx + j11q * dy;
        const int fx = (u >> (frac_bits - 8)) & 255, fy = (v >> (frac_bits - 8)) & 255;
        const uint8_t *p = src.pixels + (size_t)(v >> frac_bits) * src.stride + (u >> frac_bits);
        const int a = p[0] * 256 + fx * (p[1] - p[0]);
        const int b = p[src.stride] * 256 + fx * (p[src.stride + 1] - p[src.stride]);
        return a * 256 + fy * (b - a);
    };
    int values[512];
    for (int i = 0; i < pat.count; i++) values[i] = sample(pat.dx[i], pat.dy[i]);
    for (int b = 0; b < 32; b++) {
        uint8_t byte = 0;
        for (int k = 0; k < 8; k++) {
            const int i = b * 8 + k;
            if (values[pat.first[i]] < values[pat.second[i]]) byte |= (uint8_t)(1u << k);
        }
        kp.desc[b] = byte;
    }
    return true;
}

inline BriefPattern rotate_brief_pattern(const BriefPattern &src, float angle_rad, int max_off)
{
    BriefPattern dst;
    const float c = std::cos(angle_rad), s = std::sin(angle_rad);
    auto clamp_i8 = [&](float v) -> int8_t {
        int iv = (int)std::lround(v);
        if (iv < -max_off) iv = -max_off;
        if (iv > max_off) iv = max_off;
        return (int8_t)iv;
    };
    for (int i = 0; i < 256; i++) {
        const float x1 = (float)src.dx1[i], y1 = (float)src.dy1[i];
        const float x2 = (float)src.dx2[i], y2 = (float)src.dy2[i];
        dst.dx1[i] = clamp_i8(c * x1 - s * y1);
        dst.dy1[i] = clamp_i8(s * x1 + c * y1);
        dst.dx2[i] = clamp_i8(c * x2 - s * y2);
        dst.dy2[i] = clamp_i8(s * x2 + c * y2);
    }
    return dst;
}

struct Cand {
    float resp;
    int16_t x, y;
};

// Shi-Tomasi lambda_min (or Harris) at a single pixel (x, y) using 3x3 Sobel + 3x3 box sum.
// Requires x in [2, w-3], y in [2, h-3].
inline float corner_score_at(const uint8_t *im, int stride, int x, int y, bool use_harris)
{
    float sxx = 0.0f, sxy = 0.0f, syy = 0.0f;
    for (int dy = -1; dy <= 1; dy++) {
        const uint8_t *rm = im + (size_t)(y + dy - 1) * stride;
        const uint8_t *rc = im + (size_t)(y + dy) * stride;
        const uint8_t *rp = im + (size_t)(y + dy + 1) * stride;
        for (int dx = -1; dx <= 1; dx++) {
            const int u = x + dx;
            const float gx = (float)(rm[u + 1] + 2 * rc[u + 1] + rp[u + 1] - rm[u - 1] - 2 * rc[u - 1] - rp[u - 1]);
            const float gy = (float)(rp[u - 1] + 2 * rp[u] + rp[u + 1] - rm[u - 1] - 2 * rm[u] - rm[u + 1]);
            sxx += gx * gx;
            sxy += gx * gy;
            syy += gy * gy;
        }
    }
    const float tr = sxx + syy;
    if (use_harris) {
        const float det = sxx * syy - sxy * sxy;
        return det - 0.04f * tr * tr;
    }
    const float diff = sxx - syy;
    return 0.5f * (tr - std::sqrt(diff * diff + 4.0f * sxy * sxy));
}

// 2x2 box-average downsample src (sw x sh, stride sstr) to dst (dw x dh, contiguous)
void downsample2x(const uint8_t *src, int sw, int sh, int sstr, uint8_t *dst, int dw, int dh, unsigned long long *ops)
{
    (void)sw;
    (void)sh;
    for (int y = 0; y < dh; y++) {
        const uint8_t *r0 = src + (size_t)(2 * y) * sstr;
        const uint8_t *r1 = r0 + sstr;
        uint8_t *d = dst + (size_t)y * dw;
        for (int x = 0; x < dw; x++) {
            const int sx = 2 * x;
            d[x] = (uint8_t)(((unsigned)r0[sx] + (unsigned)r0[sx + 1] + (unsigned)r1[sx] + (unsigned)r1[sx + 1] + 2u) >> 2);
        }
    }
    if (ops) *ops += (unsigned long long)dw * (unsigned long long)dh * 4ULL;
}

// Spatial grid NMS shared by full Shi-Tomasi and FAST-9+Shi-Tomasi detectors
void nms_grid_select(const std::vector<Cand> &cands, int w, int h, int max_n, float min_dist, const FeatTrack *tracks, int n_tracks,
                     float inv_scale, float mask_cx, float mask_cy, float mask_r, float grid_valid_roi, Arena &A, std::vector<Cand> *out)
{
    const size_t mark = A.mark();
    const int cell = std::max(1, (int)std::ceil(min_dist));
    const int gw = (w + cell - 1) / cell;
    const int gh = (h + cell - 1) / cell;
    const float md2 = min_dist * min_dist;
    const size_t n_cells = (size_t)gw * (size_t)gh;
    const int max_pts = std::max(1, n_tracks + max_n);
    int *head = A.array<int>(n_cells);
    std::memset(head, -1, n_cells * sizeof(int));
    int *nxt = A.array<int>((size_t)max_pts);
    float *px = A.array<float>((size_t)max_pts);
    float *py = A.array<float>((size_t)max_pts);
    int n_pt = 0;

    auto blocked = [&](float x, float y) -> bool {
        const int cx = std::max(0, std::min(gw - 1, (int)(x / cell)));
        const int cy = std::max(0, std::min(gh - 1, (int)(y / cell)));
        for (int dy = -1; dy <= 1; dy++) {
            const int ny = cy + dy;
            if (ny < 0 || ny >= gh) continue;
            for (int dx = -1; dx <= 1; dx++) {
                const int nx = cx + dx;
                if (nx < 0 || nx >= gw) continue;
                for (int id = head[(size_t)ny * gw + nx]; id >= 0; id = nxt[id]) {
                    const float rx = x - px[id], ry = y - py[id];
                    if (rx * rx + ry * ry < md2) return true;
                }
            }
        }
        return false;
    };
    auto mark_pt = [&](float x, float y) {
        if (n_pt >= max_pts) return;
        const int cx = std::max(0, std::min(gw - 1, (int)(x / cell)));
        const int cy = std::max(0, std::min(gh - 1, (int)(y / cell)));
        const size_t ci = (size_t)cy * gw + cx;
        px[n_pt] = x;
        py[n_pt] = y;
        nxt[n_pt] = head[ci];
        head[ci] = n_pt++;
    };

    for (int i = 0; i < n_tracks; i++) {
        const float tx = tracks[i].x * inv_scale;
        const float ty = tracks[i].y * inv_scale;
        if (tx >= 0.0f && ty >= 0.0f && tx < (float)w && ty < (float)h) mark_pt(tx, ty);
    }

    const bool use_circle = mask_r > 0.0f;
    const float mcx = mask_cx * inv_scale;
    const float mcy = mask_cy * inv_scale;
    const float mr = mask_r * inv_scale;

    out->reserve((size_t)max_n);
    std::vector<char> used(cands.size(), 0);
    if (grid_valid_roi > 0.0f && use_circle) {
        constexpr int GX = 8, GY = 6, NC = GX * GY;
        const float x0 = std::max(0.0f, mcx - mr);
        const float y0 = std::max(0.0f, mcy - mr);
        const float rw = std::max(1.0f, std::min((float)w - 1.0f, mcx + mr) - x0);
        const float rh = std::max(1.0f, std::min((float)h - 1.0f, mcy + mr) - y0);
        const int grid_n = std::max(1, std::min(max_n, (int)std::lround(max_n * grid_valid_roi)));
        const int cell_cap = std::max(1, (int)std::ceil(1.5f * (float)grid_n / (float)NC));
        std::vector<int> cell_n(NC, 0);
        for (size_t i = 0; i < cands.size() && (int)out->size() < grid_n; i++) {
            const Cand &c = cands[i];
            const float fx = (float)c.x, fy = (float)c.y;
            if (used[i] || blocked(fx, fy)) continue;
            const int gx = std::max(0, std::min(GX - 1, (int)((fx - x0) * GX / rw)));
            const int gy = std::max(0, std::min(GY - 1, (int)((fy - y0) * GY / rh)));
            const int ci = gy * GX + gx;
            if (cell_n[ci] >= cell_cap) continue;
            mark_pt(fx, fy);
            out->push_back(c);
            used[i] = 1;
            cell_n[ci]++;
        }
    }
    for (size_t i = 0; i < cands.size() && (int)out->size() < max_n; i++) {
        const Cand &c = cands[i];
        const float fx = (float)c.x, fy = (float)c.y;
        if (used[i] || blocked(fx, fy)) continue;
        mark_pt(fx, fy);
        out->push_back(c);
    }
    A.release(mark);
}

// Clean-room FAST-9 pre-filter + Shi-Tomasi lambda_min scoring at FAST candidates only
void detect_fast_level(const uint8_t *im, int w, int h, int stride, int max_n, int fast_th, float quality, float min_dist, int border,
                       const FeatTrack *tracks, int n_tracks, float inv_scale, float mask_cx, float mask_cy, float mask_r,
                       float grid_valid_roi, bool use_harris, Arena &A, std::vector<Cand> *out, unsigned long long *ops)
{
    out->clear();
    const int margin = std::max(border, 3);
    if (w <= 2 * margin + 2 || h <= 2 * margin + 2 || max_n <= 0) return;

    static constexpr int dx16[16] = {0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3, -3, -3, -2, -1};
    static constexpr int dy16[16] = {-3, -3, -2, -1, 0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3};
    int off[16];
    for (int k = 0; k < 16; k++) off[k] = dy16[k] * stride + dx16[k];
    const int o0 = off[0], o4 = off[4], o8 = off[8], o12 = off[12];

    const bool use_circle = mask_r > 0.0f;
    const float mcx = mask_cx * inv_scale;
    const float mcy = mask_cy * inv_scale;
    const float mr = mask_r * inv_scale;
    const float mr2 = mr > 0.0f ? mr * mr : -1.0f;

    auto has9 = [](uint32_t m) -> bool {
        m |= (m << 16);
        m &= (m >> 1);
        m &= (m >> 2);
        m &= (m >> 4);
        return (m & (m >> 1)) != 0;
    };

    std::vector<Cand> cands;
    cands.reserve(4096);
    float max_r = 0.0f;
    auto run_pass = [&](int th) {
        cands.clear();
        max_r = 0.0f;
        unsigned long long n_pass_compass = 0, n_fast_hit = 0;
        for (int y = margin; y < h - margin; y++) {
            const uint8_t *rc = im + (size_t)y * stride;
            const float dy = (float)y - mcy;
            const float dy2 = dy * dy;
            for (int x = margin; x < w - margin; x++) {
                if (use_circle) {
                    const float dx = (float)x - mcx;
                    if (dx * dx + dy2 > mr2) continue;
                }
                const uint8_t *p = rc + x;
                const int c = (int)p[0];
                const int hi = c + th;
                const int lo = c - th;
                const int p0 = (int)p[o0], p4 = (int)p[o4], p8 = (int)p[o8], p12 = (int)p[o12];
                const int nb = (p0 > hi) + (p4 > hi) + (p8 > hi) + (p12 > hi);
                const int nd = (p0 < lo) + (p4 < lo) + (p8 < lo) + (p12 < lo);
                if (nb < 3 && nd < 3) continue;
                n_pass_compass++;
                uint32_t mb = 0, md = 0;
                if (nb >= 3) {
                    for (int k = 0; k < 16; k++)
                        if ((int)p[off[k]] > hi) mb |= (1u << k);
                }
                if (nd >= 3) {
                    for (int k = 0; k < 16; k++)
                        if ((int)p[off[k]] < lo) md |= (1u << k);
                }
                if (!(has9(mb) || has9(md))) continue;
                n_fast_hit++;
                const float lam = corner_score_at(im, stride, x, y, use_harris);
                if (lam > 0.0f) {
                    cands.push_back({lam, (int16_t)x, (int16_t)y});
                    if (lam > max_r) max_r = lam;
                }
            }
        }
        if (ops) {
            const unsigned long long n_px = (unsigned long long)(w - 2 * margin) * (unsigned long long)(h - 2 * margin);
            *ops += n_px * 6ULL + n_pass_compass * 20ULL + n_fast_hit * (use_harris ? 120ULL : 136ULL);
        }
    };

    run_pass(fast_th);
    if ((int)cands.size() < max_n * 2 && fast_th > 6) {
        const int th2 = std::max(5, fast_th / 3);
        if (th2 < fast_th) run_pass(th2);
    }

    const float thresh = max_r * quality;
    if (!(thresh > 0.0f) || cands.empty()) return;
    cands.erase(std::remove_if(cands.begin(), cands.end(), [thresh](const Cand &c) { return c.resp < thresh; }), cands.end());
    std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) {
        if (a.resp != b.resp) return a.resp > b.resp;
        return a.y != b.y ? a.y < b.y : a.x < b.x;
    });
    nms_grid_select(cands, w, h, max_n, min_dist, tracks, n_tracks, inv_scale, mask_cx, mask_cy, mask_r, grid_valid_roi, A, out);
}

// Separable Shi-Tomasi (3x3 Sobel + 3x3 box sum -> lambda_min) + 3x3 local max + grid NMS
void detect_gftt_level(const uint8_t *im, int w, int h, int stride, int max_n, float quality, float min_dist, int border,
                       const FeatTrack *tracks, int n_tracks, float inv_scale, float mask_cx, float mask_cy, float mask_r,
                       float grid_valid_roi, bool use_harris, Arena &A, std::vector<Cand> *out, unsigned long long *ops)
{
    out->clear();
    const int margin = std::max(border, 2);
    if (w <= 2 * margin + 2 || h <= 2 * margin + 2 || max_n <= 0) return;

    const size_t mark = A.mark();
    const size_t np = (size_t)w * (size_t)h;
    // Row-wise separable 3x3 box sum of (Ix^2, Ix*Iy, Iy^2):
    // First compute per-pixel horizontal 3-tap sums into 3 float arrays, then vertical 3-tap sum.
    float *hxx = A.array<float>(np);
    float *hxy = A.array<float>(np);
    float *hyy = A.array<float>(np);
    float *resp = A.array<float>(np);
    std::memset(resp, 0, np * sizeof(float));

    // Step 1: Sobel gradients + horizontal 3-tap box sum for rows [margin-1 .. h-margin]
    const int y_beg = std::max(1, margin - 1);
    const int y_end = std::min(h - 1, h - margin + 1);
    const int x_beg = std::max(1, margin - 1);
    const int x_end = std::min(w - 1, w - margin + 1);

    float *row_xx = A.array<float>((size_t)w);
    float *row_xy = A.array<float>((size_t)w);
    float *row_yy = A.array<float>((size_t)w);
    // with margin 2 the box sum reads columns 0 and w-1, which have no Sobel gradient
    std::memset(row_xx, 0, (size_t)w * sizeof(float));
    std::memset(row_xy, 0, (size_t)w * sizeof(float));
    std::memset(row_yy, 0, (size_t)w * sizeof(float));

    for (int y = y_beg; y < y_end; y++) {
        const uint8_t *rm = im + (size_t)(y - 1) * stride;
        const uint8_t *rc = im + (size_t)y * stride;
        const uint8_t *rp = im + (size_t)(y + 1) * stride;
        const int gx0 = std::max(1, x_beg - 1);
        const int gx1 = std::min(w - 1, x_end + 1);
        for (int x = gx0; x < gx1; x++) {
            const float gx = (float)(rm[x + 1] + 2 * rc[x + 1] + rp[x + 1] - rm[x - 1] - 2 * rc[x - 1] - rp[x - 1]);
            const float gy = (float)(rp[x - 1] + 2 * rp[x] + rp[x + 1] - rm[x - 1] - 2 * rm[x] - rm[x + 1]);
            row_xx[x] = gx * gx;
            row_xy[x] = gx * gy;
            row_yy[x] = gy * gy;
        }
        float *oxx = hxx + (size_t)y * w;
        float *oxy = hxy + (size_t)y * w;
        float *oyy = hyy + (size_t)y * w;
        for (int x = x_beg; x < x_end; x++) {
            oxx[x] = row_xx[x - 1] + row_xx[x] + row_xx[x + 1];
            oxy[x] = row_xy[x - 1] + row_xy[x] + row_xy[x + 1];
            oyy[x] = row_yy[x - 1] + row_yy[x] + row_yy[x + 1];
        }
    }

    // Step 2: Vertical 3-tap box sum + Shi-Tomasi lambda_min
    const bool use_circle = mask_r > 0.0f;
    const float mcx = mask_cx * inv_scale;
    const float mcy = mask_cy * inv_scale;
    const float mr = mask_r * inv_scale;
    const float mr2 = mr > 0.0f ? mr * mr : -1.0f;
    float max_r = 0.0f;
    for (int y = margin; y < h - margin; y++) {
        const float *xx0 = hxx + (size_t)(y - 1) * w, *xx1 = hxx + (size_t)y * w, *xx2 = hxx + (size_t)(y + 1) * w;
        const float *xy0 = hxy + (size_t)(y - 1) * w, *xy1 = hxy + (size_t)y * w, *xy2 = hxy + (size_t)(y + 1) * w;
        const float *yy0 = hyy + (size_t)(y - 1) * w, *yy1 = hyy + (size_t)y * w, *yy2 = hyy + (size_t)(y + 1) * w;
        float *ro = resp + (size_t)y * w;
        const float dy = (float)y - mcy;
        const float dy2 = dy * dy;
        for (int x = margin; x < w - margin; x++) {
            if (use_circle) {
                const float dx = (float)x - mcx;
                if (dx * dx + dy2 > mr2) continue;
            }
            const float sxx = xx0[x] + xx1[x] + xx2[x];
            const float sxy = xy0[x] + xy1[x] + xy2[x];
            const float syy = yy0[x] + yy1[x] + yy2[x];
            const float tr = sxx + syy;
            float lam;
            if (use_harris) {
                const float det = sxx * syy - sxy * sxy;
                lam = det - 0.04f * tr * tr;
            } else {
                const float diff = sxx - syy;
                lam = 0.5f * (tr - std::sqrt(diff * diff + 4.0f * sxy * sxy));
            }
            ro[x] = lam;
            if (lam > max_r) max_r = lam;
        }
    }
    if (ops) *ops += (unsigned long long)(w - 2 * margin) * (unsigned long long)(h - 2 * margin) * (use_harris ? 18ULL : 28ULL);

    const float thresh = max_r * quality;
    if (!(thresh > 0.0f)) {
        A.release(mark);
        return;
    }

    // Step 3: 3x3 local maximum suppression
    std::vector<Cand> cands;
    cands.reserve(2048);
    for (int y = margin; y < h - margin; y++) {
        const float *rm = resp + (size_t)(y - 1) * w;
        const float *rc = resp + (size_t)y * w;
        const float *rp = resp + (size_t)(y + 1) * w;
        for (int x = margin; x < w - margin; x++) {
            const float v = rc[x];
            if (v < thresh) continue;
            if (v >= rm[x - 1] && v >= rm[x] && v >= rm[x + 1] && v >= rc[x - 1] && v > rc[x + 1] &&
                v >= rp[x - 1] && v >= rp[x] && v >= rp[x + 1]) {
                cands.push_back({v, (int16_t)x, (int16_t)y});
            }
        }
    }

    // Sort descending (tie-break deterministically by y, x)
    std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) {
        if (a.resp != b.resp) return a.resp > b.resp;
        return a.y != b.y ? a.y < b.y : a.x < b.x;
    });

    // Step 4: Spatial grid NMS with min_dist (Arena flat linked list, zero heap allocs)
    const int cell = std::max(1, (int)std::ceil(min_dist));
    const int gw = (w + cell - 1) / cell;
    const int gh = (h + cell - 1) / cell;
    const float md2 = min_dist * min_dist;
    const size_t n_cells = (size_t)gw * (size_t)gh;
    const int max_pts = std::max(1, n_tracks + max_n);
    int *head = A.array<int>(n_cells);
    std::memset(head, -1, n_cells * sizeof(int));
    int *nxt = A.array<int>((size_t)max_pts);
    float *px = A.array<float>((size_t)max_pts);
    float *py = A.array<float>((size_t)max_pts);
    int n_pt = 0;

    auto blocked = [&](float x, float y) -> bool {
        const int cx = std::max(0, std::min(gw - 1, (int)(x / cell)));
        const int cy = std::max(0, std::min(gh - 1, (int)(y / cell)));
        for (int dy = -1; dy <= 1; dy++) {
            const int ny = cy + dy;
            if (ny < 0 || ny >= gh) continue;
            for (int dx = -1; dx <= 1; dx++) {
                const int nx = cx + dx;
                if (nx < 0 || nx >= gw) continue;
                for (int id = head[(size_t)ny * gw + nx]; id >= 0; id = nxt[id]) {
                    const float rx = x - px[id], ry = y - py[id];
                    if (rx * rx + ry * ry < md2) return true;
                }
            }
        }
        return false;
    };
    auto mark_pt = [&](float x, float y) {
        if (n_pt >= max_pts) return;
        const int cx = std::max(0, std::min(gw - 1, (int)(x / cell)));
        const int cy = std::max(0, std::min(gh - 1, (int)(y / cell)));
        const size_t ci = (size_t)cy * gw + cx;
        px[n_pt] = x;
        py[n_pt] = y;
        nxt[n_pt] = head[ci];
        head[ci] = n_pt++;
    };

    for (int i = 0; i < n_tracks; i++) {
        const float tx = tracks[i].x * inv_scale;
        const float ty = tracks[i].y * inv_scale;
        if (tx >= 0.0f && ty >= 0.0f && tx < (float)w && ty < (float)h) mark_pt(tx, ty);
    }

    out->reserve((size_t)max_n);
    std::vector<char> used(cands.size(), 0);
    if (grid_valid_roi > 0.0f && use_circle) {
        constexpr int GX = 8, GY = 6, NC = GX * GY;
        const float x0 = std::max(0.0f, mcx - mr);
        const float y0 = std::max(0.0f, mcy - mr);
        const float rw = std::max(1.0f, std::min((float)w - 1.0f, mcx + mr) - x0);
        const float rh = std::max(1.0f, std::min((float)h - 1.0f, mcy + mr) - y0);
        const int grid_n = std::max(1, std::min(max_n, (int)std::lround(max_n * grid_valid_roi)));
        const int cell_cap = std::max(1, (int)std::ceil(1.5f * (float)grid_n / (float)NC));
        std::vector<int> cell_n(NC, 0);
        for (size_t i = 0; i < cands.size() && (int)out->size() < grid_n; i++) {
            const Cand &c = cands[i];
            const float fx = (float)c.x, fy = (float)c.y;
            if (used[i] || blocked(fx, fy)) continue;
            const int gx = std::max(0, std::min(GX - 1, (int)((fx - x0) * GX / rw)));
            const int gy = std::max(0, std::min(GY - 1, (int)((fy - y0) * GY / rh)));
            const int ci = gy * GX + gx;
            if (cell_n[ci] >= cell_cap) continue;
            mark_pt(fx, fy);
            out->push_back(c);
            used[i] = 1;
            cell_n[ci]++;
        }
    }
    for (size_t i = 0; i < cands.size() && (int)out->size() < max_n; i++) {
        const Cand &c = cands[i];
        const float fx = (float)c.x, fy = (float)c.y;
        if (used[i] || blocked(fx, fy)) continue;
        mark_pt(fx, fy);
        out->push_back(c);
    }

    A.release(mark);
}

}  // namespace

void feat_extract_gftt_brief(const uint8_t *img, int w, int h, int stride, const FeatOptions &opt,
                             const FeatTrack *tracks, int n_tracks, std::vector<FeatKp> *out)
{
    out->clear();
    if (!img || w <= 0 || h <= 0) return;

    const int L = std::max(1, opt.levels);
    const int need = std::max(0, opt.n - n_tracks);
    double wsum = 0.0;
    std::vector<double> wt(L);
    for (int l = 0; l < L; l++) {
        const int oct = l * opt.level_step;
        wt[l] = std::pow((double)opt.scale, -2.0 * oct);
        wsum += wt[l];
    }

    // Reserve Arena for largest level (level 0: 3*np floats + resp + blur + tmp <= ~20*w*h bytes)
    const size_t min_cap = (size_t)w * (size_t)h * 24ULL + 65536ULL;
    Arena &A = global_arena(min_cap);
    const size_t mark0 = A.mark();

    unsigned long long ops_det = 0, ops_desc = 0;
    unsigned long long *p_det = opt.count_ops ? &ops_det : nullptr;
    unsigned long long *p_desc = opt.count_ops ? &ops_desc : nullptr;

    // Precompute rotated BRIEF pattern once per image if gravity-aligned angle is non-zero
    BriefPattern rot_pat;
    const BriefPattern *pat_ptr = &brief_pattern();
    if (opt.brief_angle != 0.0f) {
        rot_pat = rotate_brief_pattern(*pat_ptr, opt.brief_angle, std::max(1, opt.border - 1));
        pat_ptr = &rot_pat;
    }

    out->reserve((size_t)(n_tracks + need));
    std::vector<Cand> cands;
    const bool subpixel = (opt.kb4_spherical_patch || opt.kb4_match) && opt.cam_fx > 0.0f && opt.cam_fy > 0.0f;
    const float log_step = subpixel ? opt.level_step * std::log(opt.scale) : 0.0f;
    std::vector<BriefLevel> brief_pyr(subpixel ? L : 0);
    std::optional<BriefSamples> rotated_samples;
    const BriefSamples *samples = nullptr;
    if (subpixel) {
        static const BriefSamples upright(brief_pattern());
        samples = &upright;
        if (opt.brief_angle != 0.0f) samples = &rotated_samples.emplace(*pat_ptr);
    }

    for (int l = 0; l < L; l++) {
        const int oct = l * opt.level_step;
        const float sc = (float)std::pow((double)opt.scale, (double)oct);
        const float inv_sc = 1.0f / sc;
        const int lw = (oct == 0) ? w : (int)std::lround((double)w * inv_sc);
        const int lh = (oct == 0) ? h : (int)std::lround((double)h * inv_sc);
        if (lw <= 2 * opt.border + 2 || lh <= 2 * opt.border + 2) continue;

        const size_t mark_l = A.mark();
        const uint8_t *lim = img;
        int lstr = stride;
        if (oct > 0) {
            uint8_t *buf = A.array<uint8_t>((size_t)lw * (size_t)lh);
            resize_bilinear(img, w, h, stride, buf, lw, lh, p_det);
            lim = buf;
            lstr = lw;
        }

        // Detect new corners at this level
        const int nl = need > 0 ? std::max(1, (int)std::lround((double)need * wt[l] / wsum)) : 0;
        cands.clear();
        if (nl > 0) {
            const bool use_ds = ((opt.det_ds == 1 && oct == 0) || opt.det_ds >= 2) && lw >= 64 && lh >= 64;
            if (opt.fast_th > 0) {
                detect_fast_level(lim, lw, lh, lstr, nl, opt.fast_th, opt.quality, opt.min_dist, opt.border, tracks, n_tracks, inv_sc,
                                  opt.mask_cx, opt.mask_cy, opt.mask_r, opt.grid_valid_roi, opt.use_harris, A, &cands, p_det);
            } else if (use_ds) {
                const int dw = lw / 2, dh = lh / 2;
                const size_t mark_ds = A.mark();
                uint8_t *ds = A.array<uint8_t>((size_t)dw * (size_t)dh);
                downsample2x(lim, lw, lh, lstr, ds, dw, dh, p_det);
                detect_gftt_level(ds, dw, dh, dw, nl, opt.quality, opt.min_dist * 0.5f, (opt.border + 1) / 2, tracks, n_tracks,
                                  inv_sc * 0.5f, opt.mask_cx, opt.mask_cy, opt.mask_r, opt.grid_valid_roi, opt.use_harris, A, &cands, p_det);
                // Snap each half-res corner to the exact full-res peak in its 4x4 neighborhood
                const int bm = std::max(opt.border, 2);
                for (Cand &c : cands) {
                    const int x0 = std::max(bm, 2 * (int)c.x - 1);
                    const int x1 = std::min(lw - 1 - bm, 2 * (int)c.x + 2);
                    const int y0 = std::max(bm, 2 * (int)c.y - 1);
                    const int y1 = std::min(lh - 1 - bm, 2 * (int)c.y + 2);
                    int bx = std::max(bm, std::min(lw - 1 - bm, 2 * (int)c.x));
                    int by = std::max(bm, std::min(lh - 1 - bm, 2 * (int)c.y));
                    float br = -1.0f;
                    for (int yy = y0; yy <= y1; yy++) {
                        for (int xx = x0; xx <= x1; xx++) {
                            const float r = corner_score_at(lim, lstr, xx, yy, opt.use_harris);
                            if (r > br) br = r, bx = xx, by = yy;
                        }
                    }
                    c.x = (int16_t)bx;
                    c.y = (int16_t)by;
                    c.resp = br > 0.0f ? br : c.resp;
                }
                if (p_det) *p_det += (unsigned long long)cands.size() * 16ULL * (opt.use_harris ? 120ULL : 136ULL);
                A.release(mark_ds);
            } else {
                detect_gftt_level(lim, lw, lh, lstr, nl, opt.quality, opt.min_dist, opt.border, tracks, n_tracks, inv_sc,
                                  opt.mask_cx, opt.mask_cy, opt.mask_r, opt.grid_valid_roi, opt.use_harris, A, &cands, p_det);
            }
        }

        // Blur active level once for upright 256-bit BRIEF (or skip if blur_size == 0)
        const bool keep_blur = subpixel && opt.kb4_spherical_patch && need > 0 && l + 1 < L;
        const bool need_blur = keep_blur || !cands.empty() || (oct == 0 && n_tracks > 0);
        if (need_blur) {
            const uint8_t *blur = lim;
            int bstr = lstr;
            if (opt.blur_size > 0) {
                const size_t pixels = (size_t)lw * lh;
                uint8_t *bb;
                if (keep_blur) {
                    brief_pyr[l].storage.reset(new uint8_t[pixels]);
                    bb = brief_pyr[l].storage.get();
                } else {
                    bb = A.array<uint8_t>(pixels);
                }
                uint16_t *tmp = A.array<uint16_t>((size_t)lw * (size_t)lh);
                if (opt.blur_size == 3) blur3x3(lim, lw, lh, lstr, bb, tmp, p_desc);
                else blur5x5(lim, lw, lh, lstr, bb, tmp, p_desc);
                blur = bb;
                bstr = lw;
            } else if (keep_blur && oct > 0) {
                const size_t pixels = (size_t)lw * lh;
                brief_pyr[l].storage.reset(new uint8_t[pixels]);
                std::memcpy(brief_pyr[l].storage.get(), lim, pixels);
                blur = brief_pyr[l].storage.get();
            }
            if (subpixel) {
                brief_pyr[l].pixels = blur;
                brief_pyr[l].w = lw;
                brief_pyr[l].h = lh;
                brief_pyr[l].stride = bstr;
            }

            auto describe = [&](FeatKp &kp, int ix, int iy) {
                if (subpixel) {
                    if (!compute_brief_spherical(brief_pyr, l, sc, log_step, opt, *samples, kp)) return;
                } else if (opt.kb4_patch) {
                    compute_brief_kb4(blur, lw, lh, bstr, ix, iy, *pat_ptr, opt.cam_fx * inv_sc, opt.cam_fy * inv_sc,
                                     opt.cam_cx * inv_sc, opt.cam_cy * inv_sc, opt.cam_d, kp.desc);
                } else {
                    compute_brief(blur, bstr, ix, iy, *pat_ptr, kp.desc);
                }
                out->push_back(kp);
                if (p_desc) *p_desc += subpixel ? 256ULL + 18ULL * samples->count : 256ULL;
            };

            // Surviving tracks at octave 0
            if (oct == 0 && n_tracks > 0) {
                const float tr_r = opt.mask_r;
                const float tr_r2 = tr_r > 0.0f ? tr_r * tr_r : -1.0f;
                for (int i = 0; i < n_tracks; i++) {
                    const int ix = (int)std::lround(tracks[i].x);
                    const int iy = (int)std::lround(tracks[i].y);
                    if (ix < opt.border || iy < opt.border || ix >= lw - opt.border || iy >= lh - opt.border) continue;
                    if (opt.mask_r > 0.0f) {
                        const float dx = tracks[i].x - opt.mask_cx, dy = tracks[i].y - opt.mask_cy;
                        if (dx * dx + dy * dy > tr_r2) continue;
                    }
                    FeatKp kp;
                    kp.x = tracks[i].x;
                    kp.y = tracks[i].y;
                    kp.size = 31.0f;
                    kp.response = 0.0f;
                    kp.octave = 0;
                    kp.track_id = i;
                    describe(kp, ix, iy);
                }
            }

            // Newly detected corners at octave oct
            for (const Cand &c : cands) {
                FeatKp kp;
                kp.x = (float)c.x * sc;
                kp.y = (float)c.y * sc;
                if (subpixel) {
                    kp.x = ((float)c.x + 0.5f) * ((float)w / lw) - 0.5f;
                    kp.y = ((float)c.y + 0.5f) * ((float)h / lh) - 0.5f;
                }
                kp.size = 31.0f * sc;
                kp.response = c.resp;
                kp.octave = oct;
                kp.track_id = -1;
                describe(kp, c.x, c.y);
            }
        }

        A.release(mark_l);
    }

    A.release(mark0);
    if (opt.count_ops) {
        g_ops[PH_FEAT_DETECT].other += ops_det;
        g_ops[PH_FEAT_DESC].other += ops_desc;
    }
}

}  // namespace kern
}  // namespace ls
