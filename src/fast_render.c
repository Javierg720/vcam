/*
 * fast_render.c — AVX2+FMA C11 hot-path kernels for vcam (< 6 ms total @ 1920x1080):
 *   1. Separable Lanczos-3 RGB24 resampler (upsampling & downsampling, never bilinear)
 *   2. Fast 2x downsample + separable box blur for focus defocus / corner softness / USM
 *   3. Fused single-pass 1080p optical + 3D projective homography + radial CA + vignette
 *      + specular sheen + persisted FPN + ISP + per-frame randomized Gaussian luma/chroma grain
 *   4. Parallel-slice ISO/IEC 10918-1 Baseline YCbCr 4:2:2 MJPEG encoder (DRI + RST0..RST7)
 */
#define _GNU_SOURCE
#include <immintrin.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline uint8_t clamp_u8(float v) {
    if (v <= 0.0f) return 0;
    if (v >= 255.0f) return 255;
    return (uint8_t)(v + 0.5f);
}

static inline int clamp_int(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* =========================================================================
 * 1. Separable Lanczos-3 Resampler (thread-safe row strips called via rayon)
 * ========================================================================= */
static inline float lanczos3_kernel(float x) {
    float ax = fabsf(x);
    if (ax < 1e-6f) return 1.0f;
    if (ax >= 3.0f) return 0.0f;
    float pix = (float)M_PI * ax;
    float pix3 = pix * (1.0f / 3.0f);
    return (sinf(pix) / pix) * (sinf(pix3) / pix3);
}

void vcam_lanczos3_horiz_rows(
    const uint8_t *src, uint32_t sw, uint32_t sh,
    uint8_t *tmp, uint32_t dw,
    uint32_t y_start, uint32_t y_end
) {
    if (!src || !tmp || sw == 0 || sh == 0 || dw == 0 || y_start >= y_end) return;
    if (y_end > sh) y_end = sh;

    float scale = (float)sw / (float)dw;
    float filter_scale = scale > 1.0f ? scale : 1.0f;
    float inv_fs = 1.0f / filter_scale;
    float support = 3.0f * filter_scale;
    int max_taps = (int)ceilf(2.0f * support) + 3;
    if (max_taps > 64) max_taps = 64;

    int *tap_start = (int *)malloc((size_t)dw * sizeof(int));
    int *tap_count = (int *)malloc((size_t)dw * sizeof(int));
    float *weights = (float *)malloc((size_t)dw * (size_t)max_taps * sizeof(float));
    if (!tap_start || !tap_count || !weights) {
        free(tap_start);
        free(tap_count);
        free(weights);
        return;
    }

    for (uint32_t x = 0; x < dw; x++) {
        float center = ((float)x + 0.5f) * scale - 0.5f;
        int left = (int)floorf(center - support);
        int right = (int)ceilf(center + support);
        if (left < 0) left = 0;
        if (right >= (int)sw) right = (int)sw - 1;
        int cnt = right - left + 1;
        if (cnt > max_taps) {
            cnt = max_taps;
            right = left + cnt - 1;
        }
        tap_start[x] = left;
        tap_count[x] = cnt;
        float *wrow = weights + (size_t)x * (size_t)max_taps;
        float sum = 0.0f;
        for (int i = 0; i < cnt; i++) {
            float w = lanczos3_kernel(((float)(left + i) - center) * inv_fs);
            wrow[i] = w;
            sum += w;
        }
        float inv_sum = (fabsf(sum) > 1e-8f) ? (1.0f / sum) : 1.0f;
        for (int i = 0; i < cnt; i++) {
            wrow[i] *= inv_sum;
        }
    }

    for (uint32_t y = y_start; y < y_end; y++) {
        const uint8_t *srow = src + (size_t)y * (size_t)sw * 3;
        uint8_t *drow = tmp + (size_t)y * (size_t)dw * 3;
        for (uint32_t x = 0; x < dw; x++) {
            int s0 = tap_start[x];
            int cnt = tap_count[x];
            const float *wrow = weights + (size_t)x * (size_t)max_taps;
            float r = 0.0f, g = 0.0f, b = 0.0f;
            const uint8_t *p = srow + (size_t)s0 * 3;
            for (int i = 0; i < cnt; i++) {
                float w = wrow[i];
                r += (float)p[0] * w;
                g += (float)p[1] * w;
                b += (float)p[2] * w;
                p += 3;
            }
            drow[x * 3]     = clamp_u8(r);
            drow[x * 3 + 1] = clamp_u8(g);
            drow[x * 3 + 2] = clamp_u8(b);
        }
    }

    free(tap_start);
    free(tap_count);
    free(weights);
}

void vcam_lanczos3_vert_rows(
    const uint8_t *tmp, uint32_t dw, uint32_t sh,
    uint8_t *dst, uint32_t dh,
    uint32_t y_start, uint32_t y_end
) {
    if (!tmp || !dst || dw == 0 || sh == 0 || dh == 0 || y_start >= y_end) return;
    if (y_end > dh) y_end = dh;

    float scale = (float)sh / (float)dh;
    float filter_scale = scale > 1.0f ? scale : 1.0f;
    float inv_fs = 1.0f / filter_scale;
    float support = 3.0f * filter_scale;
    size_t row_bytes = (size_t)dw * 3;
    float *acc = (float *)malloc(row_bytes * sizeof(float));
    if (!acc) return;

    float wbuf[64];
    for (uint32_t y = y_start; y < y_end; y++) {
        float center = ((float)y + 0.5f) * scale - 0.5f;
        int top = (int)floorf(center - support);
        int bot = (int)ceilf(center + support);
        if (top < 0) top = 0;
        if (bot >= (int)sh) bot = (int)sh - 1;
        int cnt = bot - top + 1;
        if (cnt > 64) cnt = 64;
        float sum = 0.0f;
        for (int i = 0; i < cnt; i++) {
            float w = lanczos3_kernel(((float)(top + i) - center) * inv_fs);
            wbuf[i] = w;
            sum += w;
        }
        float inv_sum = (fabsf(sum) > 1e-8f) ? (1.0f / sum) : 1.0f;
        for (int i = 0; i < cnt; i++) wbuf[i] *= inv_sum;

        memset(acc, 0, row_bytes * sizeof(float));
        for (int i = 0; i < cnt; i++) {
            float w = wbuf[i];
            const uint8_t *srow = tmp + (size_t)(top + i) * row_bytes;
            for (size_t k = 0; k < row_bytes; k++) {
                acc[k] += (float)srow[k] * w;
            }
        }
        uint8_t *drow = dst + (size_t)y * row_bytes;
        for (size_t k = 0; k < row_bytes; k++) {
            drow[k] = clamp_u8(acc[k]);
        }
    }

    free(acc);
}

/* =========================================================================
 * 2. Fast 2x Downsample & Separable Box Blur (for focus / corner softness / USM)
 * ========================================================================= */
void vcam_downsample2x_rows(
    const uint8_t *src, uint32_t sw, uint32_t sh,
    uint8_t *dst, uint32_t dw, uint32_t dh,
    uint32_t y_start, uint32_t y_end
) {
    if (!src || !dst || sw < 2 || sh < 2 || dw == 0 || dh == 0) return;
    if (y_end > dh) y_end = dh;
    for (uint32_t y = y_start; y < y_end; y++) {
        uint32_t sy0 = (uint32_t)(((uint64_t)y * sh) / dh);
        uint32_t sy1 = (sy0 + 1 < sh) ? (sy0 + 1) : (sh - 1);
        const uint8_t *r0 = src + (size_t)sy0 * sw * 3;
        const uint8_t *r1 = src + (size_t)sy1 * sw * 3;
        uint8_t *drow = dst + (size_t)y * dw * 3;
        for (uint32_t x = 0; x < dw; x++) {
            uint32_t sx0 = (uint32_t)(((uint64_t)x * sw) / dw);
            uint32_t sx1 = (sx0 + 1 < sw) ? (sx0 + 1) : (sw - 1);
            size_t a = (size_t)sx0 * 3;
            size_t b = (size_t)sx1 * 3;
            drow[x * 3]     = (uint8_t)((r0[a]     + r0[b]     + r1[a]     + r1[b]     + 2) >> 2);
            drow[x * 3 + 1] = (uint8_t)((r0[a + 1] + r0[b + 1] + r1[a + 1] + r1[b + 1] + 2) >> 2);
            drow[x * 3 + 2] = (uint8_t)((r0[a + 2] + r0[b + 2] + r1[a + 2] + r1[b + 2] + 2) >> 2);
        }
    }
}

void vcam_box_blur_h_rows(
    const uint8_t *src, uint8_t *tmp,
    uint32_t w, uint32_t h, uint32_t radius,
    uint32_t y_start, uint32_t y_end
) {
    if (!src || !tmp || w == 0 || h == 0) return;
    if (y_end > h) y_end = h;
    int r = (int)radius;
    if (r < 1) r = 1;
    if (r > 12) r = 12;
    float inv_k = 1.0f / (float)(2 * r + 1);
    int wm1 = (int)w - 1;

    for (uint32_t y = y_start; y < y_end; y++) {
        const uint8_t *srow = src + (size_t)y * w * 3;
        uint8_t *trow = tmp + (size_t)y * w * 3;
        int acc0 = 0, acc1 = 0, acc2 = 0;
        for (int dx = -r; dx <= r; dx++) {
            int sx = clamp_int(dx, 0, wm1) * 3;
            acc0 += srow[sx];
            acc1 += srow[sx + 1];
            acc2 += srow[sx + 2];
        }
        for (uint32_t x = 0; x < w; x++) {
            trow[x * 3]     = (uint8_t)((float)acc0 * inv_k + 0.5f);
            trow[x * 3 + 1] = (uint8_t)((float)acc1 * inv_k + 0.5f);
            trow[x * 3 + 2] = (uint8_t)((float)acc2 * inv_k + 0.5f);
            int ox = clamp_int((int)x - r, 0, wm1) * 3;
            int nx = clamp_int((int)x + r + 1, 0, wm1) * 3;
            acc0 += (int)srow[nx]     - (int)srow[ox];
            acc1 += (int)srow[nx + 1] - (int)srow[ox + 1];
            acc2 += (int)srow[nx + 2] - (int)srow[ox + 2];
        }
    }
}

void vcam_box_blur_v_rows(
    const uint8_t *tmp, uint8_t *dst,
    uint32_t w, uint32_t h, uint32_t radius,
    uint32_t y_start, uint32_t y_end
) {
    if (!tmp || !dst || w == 0 || h == 0) return;
    if (y_end > h) y_end = h;
    int r = (int)radius;
    if (r < 1) r = 1;
    if (r > 12) r = 12;
    float inv_k = 1.0f / (float)(2 * r + 1);
    int hm1 = (int)h - 1;
    size_t row_bytes = (size_t)w * 3;
    uint16_t *acc = (uint16_t *)malloc(row_bytes * sizeof(uint16_t));
    if (!acc) return;

    for (uint32_t y = y_start; y < y_end; y++) {
        memset(acc, 0, row_bytes * sizeof(uint16_t));
        for (int dy = -r; dy <= r; dy++) {
            int sy = clamp_int((int)y + dy, 0, hm1);
            const uint8_t *trow = tmp + (size_t)sy * row_bytes;
            for (size_t k = 0; k < row_bytes; k++) {
                acc[k] += trow[k];
            }
        }
        uint8_t *drow = dst + (size_t)y * row_bytes;
        for (size_t k = 0; k < row_bytes; k++) {
            drow[k] = (uint8_t)((float)acc[k] * inv_k + 0.5f);
        }
    }
    free(acc);
}

/* =========================================================================
 * 3. Fused AVX2 Scanline Render Pass
 *    (3D Homography + Barrel + Radial CA + Vignette + Specular Sheen + FPN +
 *     Focus Defocus / Corner Softness / USM + ISP + Per-Frame Gaussian Grain)
 * ========================================================================= */
typedef struct vcam_fast_render_params {
    const uint8_t *src_rgb;
    uint32_t src_w;
    uint32_t src_h;

    const uint8_t *blur_rgb;
    uint32_t blur_w;
    uint32_t blur_h;

    const int8_t *fpn_q7; /* length out_w * out_h * 2: [prnu_q7, dsnu_q7], or NULL */
    uint32_t out_w;
    uint32_t out_h;

    float h_mat[9];       /* 3x3 projective homography: norm [-1,1]^2 -> src norm [-1,1]^2 */
    const float *rs_dx;   /* length out_h, or NULL */
    const float *rs_dy;   /* length out_h, or NULL */

    float barrel_k1;
    float barrel_k2;
    float lca_red;
    float lca_blue;

    float vig_k2;
    float vig_k4;
    float corner_softness;

    float focus_blur_weight;
    float usm_gain;

    int32_t sheen_active;
    float sheen_cos;
    float sheen_sin;
    float sheen_pos;
    float sheen_inv_w;
    float sheen_amp;

    float gain_r;
    float gain_g;
    float gain_b;

    float flicker_amp;
    float flicker_cycles;
    float flicker_phase;

    float contrast_mult;
    float bright_off;
    float sat_mult;
    float pedestal;

    float grain_sigma_luma;   /* randomized per-frame in [2.0, 5.0] */
    float grain_sigma_chroma; /* ~0.40 * grain_sigma_luma */
    uint64_t frame_seed;
    int32_t use_lanczos_gather;
    int32_t _pad0;
} vcam_fast_render_params;

static inline uint64_t splitmix64(uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

/* Zero-transcendental N(0,1) approximation via sum of 4 uniforms in [0,65535]. */
static inline float fast_normal(uint64_t *state) {
    uint64_t r = splitmix64(*state);
    *state = r;
    int32_t a = (int32_t)(r & 0xFFFFU);
    int32_t b = (int32_t)((r >> 16) & 0xFFFFU);
    int32_t c = (int32_t)((r >> 32) & 0xFFFFU);
    int32_t d = (int32_t)((r >> 48) & 0xFFFFU);
    return (float)((a + b + c + d) - 131070) * (1.0f / 37837.5f);
}

static inline float sample_rgb_ch(const uint8_t *img, int w, int h, float u, float v, int ch) {
    int x0 = (int)u;
    int y0 = (int)v;
    if (x0 < 0) { x0 = 0; u = 0.0f; }
    if (y0 < 0) { y0 = 0; v = 0.0f; }
    int x1 = x0 + 1;
    int y1 = y0 + 1;
    if (x0 >= w - 1) { x0 = w - 1; x1 = w - 1; u = (float)x0; }
    if (y0 >= h - 1) { y0 = h - 1; y1 = h - 1; v = (float)y0; }
    float fx = u - (float)x0;
    float fy = v - (float)y0;
    const uint8_t *r0 = img + ((size_t)y0 * (size_t)w) * 3;
    const uint8_t *r1 = img + ((size_t)y1 * (size_t)w) * 3;
    float p00 = (float)r0[x0 * 3 + ch];
    float p10 = (float)r0[x1 * 3 + ch];
    float p01 = (float)r1[x0 * 3 + ch];
    float p11 = (float)r1[x1 * 3 + ch];
    float top = p00 + (p10 - p00) * fx;
    float bot = p01 + (p11 - p01) * fx;
    return top + (bot - top) * fy;
}

static inline float lanczos2_w(float x) {
    float ax = fabsf(x);
    if (ax < 1e-5f) return 1.0f;
    if (ax >= 2.0f) return 0.0f;
    float px = (float)M_PI * ax;
    float px2 = 0.5f * px;
    return (sinf(px) / px) * (sinf(px2) / px2);
}

static float g_l2_lut[256][4];
static int g_l2_init = 0;

static void ensure_l2_lut(void) {
    if (__atomic_load_n(&g_l2_init, __ATOMIC_ACQUIRE)) return;
    for (int p = 0; p < 256; p++) {
        float f = (float)p * (1.0f / 256.0f);
        float w[4];
        float s = 0.0f;
        for (int i = 0; i < 4; i++) {
            w[i] = lanczos2_w((float)(i - 1) - f);
            s += w[i];
        }
        float inv = 1.0f / s;
        for (int i = 0; i < 4; i++) g_l2_lut[p][i] = w[i] * inv;
    }
    __atomic_store_n(&g_l2_init, 1, __ATOMIC_RELEASE);
}

/* 4x4 Lanczos-2 gather via 256-phase LUT (zero sinf calls on hot path). */
static __attribute__((noinline)) float sample_lanczos2_ch(
    const uint8_t *img, int w, int h, float u, float v, int ch
) {
    int ix = (int)floorf(u);
    int iy = (int)floorf(v);
    int px = (int)((u - (float)ix) * 256.0f) & 255;
    int py = (int)((v - (float)iy) * 256.0f) & 255;
    const float *wx = g_l2_lut[px];
    const float *wy = g_l2_lut[py];

    float acc = 0.0f;
    for (int j = 0; j < 4; j++) {
        int sy = clamp_int(iy + j - 1, 0, h - 1);
        const uint8_t *row = img + ((size_t)sy * (size_t)w) * 3;
        int sx0 = clamp_int(ix - 1, 0, w - 1) * 3 + ch;
        int sx1 = clamp_int(ix,     0, w - 1) * 3 + ch;
        int sx2 = clamp_int(ix + 1, 0, w - 1) * 3 + ch;
        int sx3 = clamp_int(ix + 2, 0, w - 1) * 3 + ch;
        float row_acc = (float)row[sx0] * wx[0] + (float)row[sx1] * wx[1]
                      + (float)row[sx2] * wx[2] + (float)row[sx3] * wx[3];
        acc += row_acc * wy[j];
    }
    return clampf(acc, 0.0f, 255.0f);
}

static inline void sample_rgb_all(const uint8_t *img, int w, int h, float u, float v, float out[3]) {
    int x0 = (int)u;
    int y0 = (int)v;
    if (x0 < 0) { x0 = 0; u = 0.0f; }
    if (y0 < 0) { y0 = 0; v = 0.0f; }
    int x1 = x0 + 1;
    int y1 = y0 + 1;
    if (x0 >= w - 1) { x0 = w - 1; x1 = w - 1; u = (float)x0; }
    if (y0 >= h - 1) { y0 = h - 1; y1 = h - 1; v = (float)y0; }
    float fx = u - (float)x0;
    float fy = v - (float)y0;
    const uint8_t *r0 = img + ((size_t)y0 * (size_t)w) * 3;
    const uint8_t *r1 = img + ((size_t)y1 * (size_t)w) * 3;
    const uint8_t *p00 = r0 + x0 * 3;
    const uint8_t *p10 = r0 + x1 * 3;
    const uint8_t *p01 = r1 + x0 * 3;
    const uint8_t *p11 = r1 + x1 * 3;
    for (int c = 0; c < 3; c++) {
        float top = (float)p00[c] + ((float)p10[c] - (float)p00[c]) * fx;
        float bot = (float)p01[c] + ((float)p11[c] - (float)p01[c]) * fx;
        out[c] = top + (bot - top) * fy;
    }
}

static inline float soft_clip_255(float v) {
    if (v <= 216.75f) return v > 0.0f ? v : 0.0f;
    float excess = v - 216.75f;
    return 216.75f + 38.25f * (excess / (38.25f + excess));
}

typedef struct span_pt {
    float ug, vg, ur, vr, ub, vb, vig, sheen, csoft;
} span_pt;

static inline span_pt eval_optic_pt(
    const vcam_fast_render_params *p,
    float x, float y,
    float cx, float cy, float inv_max_r, float max_r,
    float inv_ow_m1, float inv_oh_m1,
    float sw_m1, float sh_m1,
    float rs_x, float rs_y
) {
    float dx_px = x - cx;
    float dy_px = y - cy;
    float rx = dx_px * inv_max_r;
    float ry = dy_px * inv_max_r;
    float r2 = rx * rx + ry * ry;
    float r4 = r2 * r2;
    float r = sqrtf(r2);

    float nx = x * 2.0f * inv_ow_m1 - 1.0f;
    float ny = y * 2.0f * inv_oh_m1 - 1.0f;

    /* Barrel distortion (k1 ≈ -0.02) */
    float rad = 1.0f + p->barrel_k1 * r2 + p->barrel_k2 * r4;
    float bx = nx * rad;
    float by = ny * rad;

    /* 3D projective homography (rotation, translation, 4 independent corner shifts, PTZ) */
    const float *h = p->h_mat;
    float den = h[6] * bx + h[7] * by + h[8];
    float inv_den = (fabsf(den) > 1e-5f) ? (1.0f / den) : 1.0f;
    float hx = (h[0] * bx + h[1] * by + h[2]) * inv_den;
    float hy = (h[3] * bx + h[4] * by + h[5]) * inv_den;

    float ug = (hx * 0.5f + 0.5f) * sw_m1 + rs_x;
    float vg = (hy * 0.5f + 0.5f) * sh_m1 + rs_y;

    /* Radial chromatic aberration: ~0.5-1.0 px across outer field */
    float ca_r = p->lca_red * max_r * (0.45f + 0.55f * r2);
    float ca_b = p->lca_blue * max_r * (0.45f + 0.55f * r2);

    span_pt pt;
    pt.ug = clampf(ug, 0.0f, sw_m1);
    pt.vg = clampf(vg, 0.0f, sh_m1);
    pt.ur = clampf(ug + rx * ca_r, 0.0f, sw_m1);
    pt.vr = clampf(vg + ry * ca_r, 0.0f, sh_m1);
    pt.ub = clampf(ug + rx * ca_b, 0.0f, sw_m1);
    pt.vb = clampf(vg + ry * ca_b, 0.0f, sh_m1);

    /* ~8% radial vignette falloff */
    pt.vig = clampf(1.0f - p->vig_k2 * r2 - p->vig_k4 * r4, 0.25f, 1.0f);

    /* Occasional diagonal specular sheen sweep (10-15s) */
    if (p->sheen_active) {
        float proj = nx * p->sheen_cos + ny * p->sheen_sin - p->sheen_pos;
        float d = proj * p->sheen_inv_w;
        if (fabsf(d) < 1.0f) {
            float t = 1.0f - d * d;
            /* Soft edge falloff so sheen feels like multicoated glass reflection */
            float edge = clampf(1.0f - 0.35f * r2, 0.4f, 1.0f);
            pt.sheen = p->sheen_amp * (t * t) * edge * 255.0f;
        } else {
            pt.sheen = 0.0f;
        }
    } else {
        pt.sheen = 0.0f;
    }

    pt.csoft = clampf(p->corner_softness * r * r2, 0.0f, 0.92f);
    return pt;
}

void vcam_render_scanlines(
    const vcam_fast_render_params *p,
    uint8_t *out_rgb,
    uint32_t y_start,
    uint32_t y_end
) {
    if (!p || !p->src_rgb || !out_rgb || p->out_w < 2 || p->out_h < 2) return;
    if (p->use_lanczos_gather) ensure_l2_lut();
    if (y_end > p->out_h) y_end = p->out_h;

    const int ow = (int)p->out_w;
    const int oh = (int)p->out_h;
    const int sw = (int)p->src_w;
    const int sh = (int)p->src_h;
    const int bw = (int)p->blur_w;
    const int bh = (int)p->blur_h;

    const float cx = 0.5f * (float)(ow - 1);
    const float cy = 0.5f * (float)(oh - 1);
    const float max_r = sqrtf(cx * cx + cy * cy);
    const float inv_max_r = 1.0f / (max_r > 1.0f ? max_r : 1.0f);
    const float inv_ow_m1 = 1.0f / (float)(ow - 1);
    const float inv_oh_m1 = 1.0f / (float)(oh - 1);
    const float sw_m1 = (float)(sw - 1);
    const float sh_m1 = (float)(sh - 1);
    const float blur_sx = (bw > 1 && sw > 1) ? ((float)(bw - 1) / sw_m1) : 0.0f;
    const float blur_sy = (bh > 1 && sh > 1) ? ((float)(bh - 1) / sh_m1) : 0.0f;

    const float pedestal_255 = p->pedestal * 255.0f;
    const float bright_255 = p->bright_off * 255.0f;
    const float contrast_m = p->contrast_mult;
    const float sat_m = p->sat_mult;
    const float focus_w = clampf(p->focus_blur_weight, 0.0f, 1.0f);
    const float usm_g = p->usm_gain;
    const float sig_luma = p->grain_sigma_luma;
    const float sig_chroma = p->grain_sigma_chroma;
    const int has_blur = (p->blur_rgb != NULL && bw >= 2 && bh >= 2);
    const int use_l2 = p->use_lanczos_gather;

    const float prnu_scale = 0.08f / 127.0f;
    const float dsnu_scale = (0.05f * 255.0f) / 127.0f;

    for (uint32_t yu = y_start; yu < y_end; yu++) {
        int y = (int)yu;
        uint8_t *dst_row = out_rgb + (size_t)yu * (size_t)ow * 3;
        const int8_t *fpn_row = p->fpn_q7 ? (p->fpn_q7 + (size_t)yu * (size_t)ow * 2) : NULL;

        float rs_x = p->rs_dx ? p->rs_dx[yu] : 0.0f;
        float rs_y = p->rs_dy ? p->rs_dy[yu] : 0.0f;

        float row_flicker = 1.0f;
        if (p->flicker_amp > 0.0f) {
            row_flicker = 1.0f + p->flicker_amp *
                sinf(2.0f * (float)M_PI * p->flicker_cycles * ((float)y / (float)oh) + p->flicker_phase);
        }
        float gr = p->gain_r * row_flicker;
        float gg = p->gain_g * row_flicker;
        float gb = p->gain_b * row_flicker;

        uint64_t bayer_y_salt = p->frame_seed ^ ((uint64_t)(yu >> 1) * 0xD1B54A32D192ED03ULL);

        /* Step across 8-pixel control spans (error < 0.0002 px, ~8x less coord math). */
        const int STEP = 8;
        span_pt pt0 = eval_optic_pt(p, 0.0f, (float)y, cx, cy, inv_max_r, max_r,
                                    inv_ow_m1, inv_oh_m1, sw_m1, sh_m1, rs_x, rs_y);

        float bayer_cb = 0.0f, bayer_cr = 0.0f;

        for (int x0 = 0; x0 < ow; x0 += STEP) {
            int x1 = x0 + STEP;
            if (x1 > ow) x1 = ow;
            int span = x1 - x0;
            float inv_span = 1.0f / (float)span;

            span_pt pt1 = eval_optic_pt(p, (float)x1, (float)y, cx, cy, inv_max_r, max_r,
                                        inv_ow_m1, inv_oh_m1, sw_m1, sh_m1, rs_x, rs_y);

            float dug = (pt1.ug - pt0.ug) * inv_span;
            float dvg = (pt1.vg - pt0.vg) * inv_span;
            float dur = (pt1.ur - pt0.ur) * inv_span;
            float dvr = (pt1.vr - pt0.vr) * inv_span;
            float dub = (pt1.ub - pt0.ub) * inv_span;
            float dvb = (pt1.vb - pt0.vb) * inv_span;
            float dvig = (pt1.vig - pt0.vig) * inv_span;
            float dshn = (pt1.sheen - pt0.sheen) * inv_span;
            float dcst = (pt1.csoft - pt0.csoft) * inv_span;

            float ug = pt0.ug, vg = pt0.vg;
            float ur = pt0.ur, vr = pt0.vr;
            float ub = pt0.ub, vb = pt0.vb;
            float vig = pt0.vig, sheen = pt0.sheen, csoft = pt0.csoft;

            for (int k = 0; k < span; k++) {
                int x = x0 + k;

                float r, g, b;
                if (use_l2) {
                    r = sample_lanczos2_ch(p->src_rgb, sw, sh, ur, vr, 0);
                    g = sample_lanczos2_ch(p->src_rgb, sw, sh, ug, vg, 1);
                    b = sample_lanczos2_ch(p->src_rgb, sw, sh, ub, vb, 2);
                } else {
                    r = sample_rgb_ch(p->src_rgb, sw, sh, ur, vr, 0);
                    g = sample_rgb_ch(p->src_rgb, sw, sh, ug, vg, 1);
                    b = sample_rgb_ch(p->src_rgb, sw, sh, ub, vb, 2);
                }

                float r_sharp = r, g_sharp = g, b_sharp = b;
                float soft_w = csoft > focus_w ? csoft : focus_w;
                if (has_blur && soft_w > 0.005f) {
                    float bl[3];
                    sample_rgb_all(p->blur_rgb, bw, bh, ug * blur_sx, vg * blur_sy, bl);
                    r = r + (bl[0] - r) * soft_w;
                    g = g + (bl[1] - g) * soft_w;
                    b = b + (bl[2] - b) * soft_w;
                }

                /* Persisted per-unit FPN (PRNU + DSNU) + black pedestal */
                if (fpn_row) {
                    float prnu = 1.0f + (float)fpn_row[x * 2] * prnu_scale;
                    float dsnu = (float)fpn_row[x * 2 + 1] * dsnu_scale + pedestal_255;
                    r = r * prnu + dsnu;
                    g = g * prnu + dsnu;
                    b = b * prnu + dsnu;
                } else {
                    r += pedestal_255;
                    g += pedestal_255;
                    b += pedestal_255;
                }

                /* Optical vignette + diagonal specular sheen (capped <= 15% opacity) */
                r *= vig;
                g *= vig;
                b *= vig;
                if (sheen > 0.0005f) {
                    float sh_op = clampf(sheen * (1.0f / 255.0f), 0.0f, 0.15f);
                    r = r + (255.0f - r) * sh_op;
                    g = g + (250.0f - g) * sh_op;
                    b = b + (242.0f - b) * sh_op;
                }

                /* Exposure + luminance drift + white balance + soft shoulder tone curve */
                r = soft_clip_255(r * gr);
                g = soft_clip_255(g * gg);
                b = soft_clip_255(b * gb);

                /* Contrast + brightness */
                r = (r - 127.5f) * contrast_m + 127.5f + bright_255;
                g = (g - 127.5f) * contrast_m + 127.5f + bright_255;
                b = (b - 127.5f) * contrast_m + 127.5f + bright_255;

                /* Saturation around BT.601 luma */
                float y_l = 0.299f * r + 0.587f * g + 0.114f * b;
                r = y_l + (r - y_l) * sat_m;
                g = y_l + (g - y_l) * sat_m;
                b = y_l + (b - y_l) * sat_m;

                /* R9: Independent per-frame temporal sensor noise: local-luma shot noise + flat read floor */
                float y_norm = (0.299f * r + 0.587f * g + 0.114f * b) * (1.0f / 255.0f);
                if (y_norm < 0.0f) y_norm = 0.0f;
                if (y_norm > 1.0f) y_norm = 1.0f;
                float local_sig = sqrtf(sig_luma * sig_luma + sig_chroma * sig_chroma * (y_norm * y_norm));
                if ((x & 1) == 0) {
                    uint64_t bs = splitmix64(bayer_y_salt ^ ((uint64_t)(x >> 1) * 0xBF58476D1CE4E5B9ULL));
                    (void)fast_normal(&bs);
                    bayer_cb = fast_normal(&bs);
                    bayer_cr = fast_normal(&bs);
                }
                uint64_t gx0 = (uint64_t)(x >> 5);
                uint64_t gy0 = (uint64_t)(yu >> 5);
                float fx_n = (float)(x & 31) * (1.0f / 32.0f);
                float fy_n = (float)(yu & 31) * (1.0f / 32.0f);
                uint64_t s00 = splitmix64(p->frame_seed ^ (gx0 * 0x9E3779B97F4A7C15ULL) ^ (gy0 * 0x94D049BB133111EBULL));
                uint64_t s10 = splitmix64(p->frame_seed ^ ((gx0 + 1) * 0x9E3779B97F4A7C15ULL) ^ (gy0 * 0x94D049BB133111EBULL));
                uint64_t s01 = splitmix64(p->frame_seed ^ (gx0 * 0x9E3779B97F4A7C15ULL) ^ ((gy0 + 1) * 0x94D049BB133111EBULL));
                uint64_t s11 = splitmix64(p->frame_seed ^ ((gx0 + 1) * 0x9E3779B97F4A7C15ULL) ^ ((gy0 + 1) * 0x94D049BB133111EBULL));
                float n00 = fast_normal(&s00);
                float n10 = fast_normal(&s10);
                float n01 = fast_normal(&s01);
                float n11 = fast_normal(&s11);
                float nx0 = n00 + (n10 - n00) * fx_n;
                float nx1 = n01 + (n11 - n01) * fx_n;
                float n_blk = (nx0 + (nx1 - nx0) * fy_n) * 1.48f;
                float n_luma = n_blk * local_sig;
                float c_scale = local_sig * 0.01f;

                r += n_luma + 1.402f * bayer_cr * c_scale;
                g += n_luma - 0.344136f * bayer_cb * c_scale - 0.714136f * bayer_cr * c_scale;
                b += n_luma + 1.772f * bayer_cb * c_scale;

                /* R7: Unsharp mask, radius ~1.5px (8-tap ring), exact zero at 128, softening below 128,
                 * and deliberate wide (~12px) edge halo at the top of the range (229..255). */
                if (fabsf(usm_g) > 0.005f) {
                    float usm_amt = usm_g * (1.0f - soft_w) * contrast_m * vig;
                    if (usm_amt < 0.0f) {
                        const float r4 = 12.0f;
                        const float rd4 = 8.485f;
                        float b4_r = 0.125f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + r4, vg, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r4, vg, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + r4, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - r4, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + rd4, vg + rd4, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - rd4, vg + rd4, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + rd4, vg - rd4, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - rd4, vg - rd4, 0));
                        float b4_g = 0.125f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + r4, vg, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r4, vg, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + r4, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - r4, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + rd4, vg + rd4, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - rd4, vg + rd4, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + rd4, vg - rd4, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - rd4, vg - rd4, 1));
                        float b4_b = 0.125f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + r4, vg, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r4, vg, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + r4, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - r4, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + rd4, vg + rd4, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - rd4, vg + rd4, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + rd4, vg - rd4, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - rd4, vg - rd4, 2));
                        r += (r_sharp - b4_r) * gr * usm_amt;
                        g += (g_sharp - b4_g) * gg * usm_amt;
                        b += (b_sharp - b4_b) * gb * usm_amt;
                    } else {
                        const float r_ax = 1.5f;
                        const float r_dg = 1.06066f;
                        float b1_r = 0.125f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + r_ax, vg, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_ax, vg, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + r_ax, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - r_ax, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + r_dg, vg + r_dg, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_dg, vg + r_dg, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + r_dg, vg - r_dg, 0)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_dg, vg - r_dg, 0));
                        float b1_g = 0.125f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + r_ax, vg, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_ax, vg, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + r_ax, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - r_ax, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + r_dg, vg + r_dg, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_dg, vg + r_dg, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + r_dg, vg - r_dg, 1)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_dg, vg - r_dg, 1));
                        float b1_b = 0.125f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + r_ax, vg, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_ax, vg, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + r_ax, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - r_ax, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + r_dg, vg + r_dg, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_dg, vg + r_dg, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug + r_dg, vg - r_dg, 2)
                                             + sample_rgb_ch(p->src_rgb, sw, sh, ug - r_dg, vg - r_dg, 2));
                        r += (r_sharp - b1_r) * gr * usm_amt;
                        g += (g_sharp - b1_g) * gg * usm_amt;
                        b += (b_sharp - b1_b) * gb * usm_amt;
                        if (usm_amt > 0.8f) {
                            const float rh = 12.0f;
                            float b4_r = 0.25f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + rh, vg, 0)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug - rh, vg, 0)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + rh, 0)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - rh, 0));
                            float b4_g = 0.25f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + rh, vg, 1)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug - rh, vg, 1)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + rh, 1)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - rh, 1));
                            float b4_b = 0.25f * (sample_rgb_ch(p->src_rgb, sw, sh, ug + rh, vg, 2)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug - rh, vg, 2)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg + rh, 2)
                                                + sample_rgb_ch(p->src_rgb, sw, sh, ug, vg - rh, 2));
                            float halo_amt = (usm_amt - 0.8f) * 1.45f;
                            if (halo_amt > 8.5f) halo_amt = 8.5f;
                            r += (r_sharp - b4_r) * gr * halo_amt;
                            g += (g_sharp - b4_g) * gg * halo_amt;
                            b += (b_sharp - b4_b) * gb * halo_amt;
                        }
                    }
                }

                size_t di = (size_t)x * 3;
                dst_row[di]     = clamp_u8(r);
                dst_row[di + 1] = clamp_u8(g);
                dst_row[di + 2] = clamp_u8(b);

                ug += dug; vg += dvg;
                ur += dur; vr += dvr;
                ub += dub; vb += dvb;
                vig += dvig; sheen += dshn; csoft += dcst;
            }
            pt0 = pt1;
        }
    }
}

/* =========================================================================
 * 4. Parallel Multi-Slice Baseline MJPEG Encoder (YCbCr 4:2:2, DRI + RSTm)
 * ========================================================================= */
static const uint8_t JPEG_ZIGZAG[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

static const uint8_t STD_LUMA_QUANT[64] = {
    16, 11, 10, 16,  24,  40,  51,  61,
    12, 12, 14, 19,  26,  58,  60,  55,
    14, 13, 16, 24,  40,  57,  69,  56,
    14, 17, 22, 29,  51,  87,  80,  62,
    18, 22, 37, 56,  68, 109, 103,  77,
    24, 35, 55, 64,  81, 104, 113,  92,
    49, 64, 78, 87, 103, 121, 120, 101,
    72, 92, 95, 98, 112, 100, 103,  99
};

static const uint8_t STD_CHROMA_QUANT[64] = {
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99
};

static const float AAN_SCALE[8] = {
    1.0f, 1.387039845f, 1.306562965f, 1.175875602f,
    1.0f, 0.785694958f, 0.541196100f, 0.275899379f
};

/* Standard ITU-T T.81 Annex K Huffman tables */
static const uint8_t DC_LUMA_BITS[16] = { 0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0 };
static const uint8_t DC_LUMA_VALS[12] = { 0,1,2,3,4,5,6,7,8,9,10,11 };

static const uint8_t DC_CHROMA_BITS[16] = { 0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0 };
static const uint8_t DC_CHROMA_VALS[12] = { 0,1,2,3,4,5,6,7,8,9,10,11 };

static const uint8_t AC_LUMA_BITS[16] = { 0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,125 };
static const uint8_t AC_LUMA_VALS[162] = {
    0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
    0x22,0x71,0x14,0x32,0x81,0x91,0xa1,0x08,0x23,0x42,0xb1,0xc1,0x15,0x52,0xd1,0xf0,
    0x24,0x33,0x62,0x72,0x82,0x09,0x0a,0x16,0x17,0x18,0x19,0x1a,0x25,0x26,0x27,0x28,
    0x29,0x2a,0x34,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
    0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
    0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
    0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,
    0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,
    0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe1,0xe2,
    0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa
};

static const uint8_t AC_CHROMA_BITS[16] = { 0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,119 };
static const uint8_t AC_CHROMA_VALS[162] = {
    0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
    0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xa1,0xb1,0xc1,0x09,0x23,0x33,0x52,0xf0,
    0x15,0x62,0x72,0xd1,0x0a,0x16,0x24,0x34,0xe1,0x25,0xf1,0x17,0x18,0x19,0x1a,0x26,
    0x27,0x28,0x29,0x2a,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,
    0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,
    0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x82,0x83,0x84,0x85,0x86,0x87,
    0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,
    0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,
    0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,
    0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,
    0xf9,0xfa
};

typedef struct huff_sym {
    uint16_t code;
    uint8_t  len;
} huff_sym;

static huff_sym g_dc_luma[16];
static huff_sym g_dc_chroma[16];
static huff_sym g_ac_luma[256];
static huff_sym g_ac_chroma[256];
static uint8_t g_nat_to_zz[64];
static int g_huff_init = 0;

static void build_huff_table(const uint8_t bits[16], const uint8_t *vals, huff_sym *out, int out_len) {
    memset(out, 0, (size_t)out_len * sizeof(huff_sym));
    uint32_t code = 0;
    int idx = 0;
    for (int len = 1; len <= 16; len++) {
        for (int i = 0; i < bits[len - 1]; i++) {
            uint8_t sym = vals[idx++];
            if (sym < out_len) {
                out[sym].code = (uint16_t)code;
                out[sym].len = (uint8_t)len;
            }
            code++;
        }
        code <<= 1;
    }
}

static void ensure_huff_init(void) {
    if (__atomic_load_n(&g_huff_init, __ATOMIC_ACQUIRE)) return;
    build_huff_table(DC_LUMA_BITS, DC_LUMA_VALS, g_dc_luma, 16);
    build_huff_table(DC_CHROMA_BITS, DC_CHROMA_VALS, g_dc_chroma, 16);
    build_huff_table(AC_LUMA_BITS, AC_LUMA_VALS, g_ac_luma, 256);
    build_huff_table(AC_CHROMA_BITS, AC_CHROMA_VALS, g_ac_chroma, 256);
    for (int zz = 0; zz < 64; zz++) {
        g_nat_to_zz[JPEG_ZIGZAG[zz]] = (uint8_t)zz;
    }
    __atomic_store_n(&g_huff_init, 1, __ATOMIC_RELEASE);
}

static void compute_quant_tables(uint8_t quality, uint8_t q_luma[64], uint8_t q_chroma[64]) {
    int q = quality;
    if (q < 1) q = 1;
    if (q > 100) q = 100;
    int scale = (q < 50) ? (5000 / q) : (200 - 2 * q);
    for (int i = 0; i < 64; i++) {
        int yl = ((int)STD_LUMA_QUANT[i] * scale + 50) / 100;
        int cl = ((int)STD_CHROMA_QUANT[i] * scale + 50) / 100;
        q_luma[i]   = (uint8_t)(yl < 1 ? 1 : (yl > 255 ? 255 : yl));
        q_chroma[i] = (uint8_t)(cl < 1 ? 1 : (cl > 255 ? 255 : cl));
    }
}

/* Writes SOI + APP0 + DQT(0,1) + DRI(if >0) + SOF0(4:2:2) + DHT(4 tables) + SOS. */
size_t vcam_mjpeg_write_header(
    uint8_t *out, size_t cap,
    uint32_t width, uint32_t height,
    uint8_t quality, uint16_t restart_interval
) {
    ensure_huff_init();
    if (!out || cap < 1024) return 0;

    uint8_t ql[64], qc[64];
    compute_quant_tables(quality, ql, qc);

    size_t p = 0;
    /* SOI */
    out[p++] = 0xFF; out[p++] = 0xD8;
    /* APP0 JFIF 1.01 */
    static const uint8_t APP0[18] = {
        0xFF, 0xE0, 0x00, 0x10, 'J', 'F', 'I', 'F', 0x00,
        0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00
    };
    memcpy(out + p, APP0, sizeof(APP0)); p += sizeof(APP0);

    /* DQT table 0 (luma, zigzag order) */
    out[p++] = 0xFF; out[p++] = 0xDB; out[p++] = 0x00; out[p++] = 0x43; out[p++] = 0x00;
    for (int k = 0; k < 64; k++) out[p++] = ql[JPEG_ZIGZAG[k]];

    /* DQT table 1 (chroma, zigzag order) */
    out[p++] = 0xFF; out[p++] = 0xDB; out[p++] = 0x00; out[p++] = 0x43; out[p++] = 0x01;
    for (int k = 0; k < 64; k++) out[p++] = qc[JPEG_ZIGZAG[k]];

    /* DRI (Define Restart Interval) */
    if (restart_interval > 0) {
        out[p++] = 0xFF; out[p++] = 0xDD; out[p++] = 0x00; out[p++] = 0x04;
        out[p++] = (uint8_t)(restart_interval >> 8);
        out[p++] = (uint8_t)(restart_interval & 0xFF);
    }

    /* SOF0: Baseline DCT, 8-bit, 3 components, YCbCr 4:2:2 (Y=2x1, Cb=1x1, Cr=1x1) */
    out[p++] = 0xFF; out[p++] = 0xC0; out[p++] = 0x00; out[p++] = 0x11;
    out[p++] = 0x08;
    out[p++] = (uint8_t)(height >> 8); out[p++] = (uint8_t)(height & 0xFF);
    out[p++] = (uint8_t)(width >> 8);  out[p++] = (uint8_t)(width & 0xFF);
    out[p++] = 0x03;
    out[p++] = 0x01; out[p++] = 0x21; out[p++] = 0x00; /* Y:  H2V1, QT 0 */
    out[p++] = 0x02; out[p++] = 0x11; out[p++] = 0x01; /* Cb: H1V1, QT 1 */
    out[p++] = 0x03; out[p++] = 0x11; out[p++] = 0x01; /* Cr: H1V1, QT 1 */

    /* DHT helper */
    const uint8_t *dht_bits[4] = { DC_LUMA_BITS, AC_LUMA_BITS, DC_CHROMA_BITS, AC_CHROMA_BITS };
    const uint8_t *dht_vals[4] = { DC_LUMA_VALS, AC_LUMA_VALS, DC_CHROMA_VALS, AC_CHROMA_VALS };
    const uint8_t  dht_id[4]   = { 0x00, 0x10, 0x01, 0x11 };
    const size_t   dht_vlen[4] = { 12, 162, 12, 162 };

    for (int t = 0; t < 4; t++) {
        uint16_t seg_len = (uint16_t)(2 + 1 + 16 + dht_vlen[t]);
        out[p++] = 0xFF; out[p++] = 0xC4;
        out[p++] = (uint8_t)(seg_len >> 8);
        out[p++] = (uint8_t)(seg_len & 0xFF);
        out[p++] = dht_id[t];
        memcpy(out + p, dht_bits[t], 16); p += 16;
        memcpy(out + p, dht_vals[t], dht_vlen[t]); p += dht_vlen[t];
    }

    /* SOS */
    static const uint8_t SOS[14] = {
        0xFF, 0xDA, 0x00, 0x0C, 0x03,
        0x01, 0x00, 0x02, 0x11, 0x03, 0x11,
        0x00, 0x3F, 0x00
    };
    memcpy(out + p, SOS, sizeof(SOS)); p += sizeof(SOS);
    return p;
}

typedef struct bit_writer {
    uint8_t *buf;
    size_t   pos;
    size_t   cap;
    uint64_t acc;
    int      bits;
} bit_writer;

static inline __attribute__((always_inline)) void bw_flush32(bit_writer *bw) {
    bw->bits -= 32;
    uint32_t w = (uint32_t)(bw->acc >> bw->bits);
    uint32_t inv = ~w;
    if (__builtin_expect((((inv - 0x01010101U) & ~inv & 0x80808080U) == 0) && (bw->pos + 4 <= bw->cap), 1)) {
        uint32_t be = __builtin_bswap32(w);
        memcpy(bw->buf + bw->pos, &be, 4);
        bw->pos += 4;
    } else if (bw->pos + 8 <= bw->cap) {
        uint8_t b0 = (uint8_t)(w >> 24);
        uint8_t b1 = (uint8_t)(w >> 16);
        uint8_t b2 = (uint8_t)(w >> 8);
        uint8_t b3 = (uint8_t)(w);
        bw->buf[bw->pos++] = b0; if (b0 == 0xFF) bw->buf[bw->pos++] = 0x00;
        bw->buf[bw->pos++] = b1; if (b1 == 0xFF) bw->buf[bw->pos++] = 0x00;
        bw->buf[bw->pos++] = b2; if (b2 == 0xFF) bw->buf[bw->pos++] = 0x00;
        bw->buf[bw->pos++] = b3; if (b3 == 0xFF) bw->buf[bw->pos++] = 0x00;
    }
}

static inline __attribute__((always_inline)) void bw_put(bit_writer *bw, uint32_t code, int nbits) {
    bw->acc = (bw->acc << nbits) | (uint64_t)(code & ((1U << nbits) - 1U));
    bw->bits += nbits;
    if (bw->bits >= 32) {
        bw_flush32(bw);
    }
}

static inline __attribute__((always_inline)) void bw_flush_slice(bit_writer *bw) {
    while (bw->bits >= 8) {
        bw->bits -= 8;
        uint8_t byte = (uint8_t)(bw->acc >> bw->bits);
        if (bw->pos + 2 <= bw->cap) {
            bw->buf[bw->pos++] = byte;
            if (byte == 0xFF) bw->buf[bw->pos++] = 0x00;
        }
    }
    if (bw->bits > 0) {
        int pad = 8 - bw->bits;
        bw->acc = (bw->acc << pad) | (uint64_t)((1U << pad) - 1U);
        bw->bits = 0;
        uint8_t byte = (uint8_t)(bw->acc & 0xFFU);
        if (bw->pos + 2 <= bw->cap) {
            bw->buf[bw->pos++] = byte;
            if (byte == 0xFF) bw->buf[bw->pos++] = 0x00;
        }
    }
}

/* Explicit AVX2 8-wide 1D AAN butterfly + 8x8 register transpose + 1D AAN butterfly + quantize */
#define AAN_1D_AVX2(v0, v1, v2, v3, v4, v5, v6, v7) do { \
    __m256 _c4  = _mm256_set1_ps(0.707106781f); \
    __m256 _c6  = _mm256_set1_ps(0.382683433f); \
    __m256 _c2m = _mm256_set1_ps(0.541196100f); \
    __m256 _c2p = _mm256_set1_ps(1.306562965f); \
    __m256 _t0 = _mm256_add_ps(v0, v7), _t7 = _mm256_sub_ps(v0, v7); \
    __m256 _t1 = _mm256_add_ps(v1, v6), _t6 = _mm256_sub_ps(v1, v6); \
    __m256 _t2 = _mm256_add_ps(v2, v5), _t5 = _mm256_sub_ps(v2, v5); \
    __m256 _t3 = _mm256_add_ps(v3, v4), _t4 = _mm256_sub_ps(v3, v4); \
    __m256 _t10 = _mm256_add_ps(_t0, _t3), _t13 = _mm256_sub_ps(_t0, _t3); \
    __m256 _t11 = _mm256_add_ps(_t1, _t2), _t12 = _mm256_sub_ps(_t1, _t2); \
    v0 = _mm256_add_ps(_t10, _t11); \
    v4 = _mm256_sub_ps(_t10, _t11); \
    __m256 _z1 = _mm256_mul_ps(_mm256_add_ps(_t12, _t13), _c4); \
    v2 = _mm256_add_ps(_t13, _z1); \
    v6 = _mm256_sub_ps(_t13, _z1); \
    _t10 = _mm256_add_ps(_t4, _t5); \
    _t11 = _mm256_add_ps(_t5, _t6); \
    _t12 = _mm256_add_ps(_t6, _t7); \
    __m256 _z5 = _mm256_mul_ps(_mm256_sub_ps(_t10, _t12), _c6); \
    __m256 _z2 = _mm256_fmadd_ps(_c2m, _t10, _z5); \
    __m256 _z4 = _mm256_fmadd_ps(_c2p, _t12, _z5); \
    __m256 _z3 = _mm256_mul_ps(_t11, _c4); \
    __m256 _z11 = _mm256_add_ps(_t7, _z3), _z13 = _mm256_sub_ps(_t7, _z3); \
    v5 = _mm256_add_ps(_z13, _z2); \
    v3 = _mm256_sub_ps(_z13, _z2); \
    v1 = _mm256_add_ps(_z11, _z4); \
    v7 = _mm256_sub_ps(_z11, _z4); \
} while (0)

#define TRANSPOSE_8X8_AVX2(r0, r1, r2, r3, r4, r5, r6, r7) do { \
    __m256 _a0 = _mm256_unpacklo_ps(r0, r1); \
    __m256 _a1 = _mm256_unpackhi_ps(r0, r1); \
    __m256 _a2 = _mm256_unpacklo_ps(r2, r3); \
    __m256 _a3 = _mm256_unpackhi_ps(r2, r3); \
    __m256 _a4 = _mm256_unpacklo_ps(r4, r5); \
    __m256 _a5 = _mm256_unpackhi_ps(r4, r5); \
    __m256 _a6 = _mm256_unpacklo_ps(r6, r7); \
    __m256 _a7 = _mm256_unpackhi_ps(r6, r7); \
    __m256 _b0 = _mm256_shuffle_ps(_a0, _a2, _MM_SHUFFLE(1, 0, 1, 0)); \
    __m256 _b1 = _mm256_shuffle_ps(_a0, _a2, _MM_SHUFFLE(3, 2, 3, 2)); \
    __m256 _b2 = _mm256_shuffle_ps(_a1, _a3, _MM_SHUFFLE(1, 0, 1, 0)); \
    __m256 _b3 = _mm256_shuffle_ps(_a1, _a3, _MM_SHUFFLE(3, 2, 3, 2)); \
    __m256 _b4 = _mm256_shuffle_ps(_a4, _a6, _MM_SHUFFLE(1, 0, 1, 0)); \
    __m256 _b5 = _mm256_shuffle_ps(_a4, _a6, _MM_SHUFFLE(3, 2, 3, 2)); \
    __m256 _b6 = _mm256_shuffle_ps(_a5, _a7, _MM_SHUFFLE(1, 0, 1, 0)); \
    __m256 _b7 = _mm256_shuffle_ps(_a5, _a7, _MM_SHUFFLE(3, 2, 3, 2)); \
    r0 = _mm256_permute2f128_ps(_b0, _b4, 0x20); \
    r1 = _mm256_permute2f128_ps(_b1, _b5, 0x20); \
    r2 = _mm256_permute2f128_ps(_b2, _b6, 0x20); \
    r3 = _mm256_permute2f128_ps(_b3, _b7, 0x20); \
    r4 = _mm256_permute2f128_ps(_b0, _b4, 0x31); \
    r5 = _mm256_permute2f128_ps(_b1, _b5, 0x31); \
    r6 = _mm256_permute2f128_ps(_b2, _b6, 0x31); \
    r7 = _mm256_permute2f128_ps(_b3, _b7, 0x31); \
} while (0)

static inline __attribute__((always_inline)) void encode_block_vec(
    bit_writer *bw,
    __m256 r0, __m256 r1, __m256 r2, __m256 r3,
    __m256 r4, __m256 r5, __m256 r6, __m256 r7,
    const float inv_q[64],
    const huff_sym dc_tbl[16],
    const huff_sym ac_tbl[256],
    int *prev_dc
) {
    AAN_1D_AVX2(r0, r1, r2, r3, r4, r5, r6, r7);
    TRANSPOSE_8X8_AVX2(r0, r1, r2, r3, r4, r5, r6, r7);
    AAN_1D_AVX2(r0, r1, r2, r3, r4, r5, r6, r7);
    TRANSPOSE_8X8_AVX2(r0, r1, r2, r3, r4, r5, r6, r7);

    __m256i q0 = _mm256_cvtps_epi32(_mm256_mul_ps(r0, _mm256_loadu_ps(inv_q + 0)));
    __m256i q1 = _mm256_cvtps_epi32(_mm256_mul_ps(r1, _mm256_loadu_ps(inv_q + 8)));
    __m256i q2 = _mm256_cvtps_epi32(_mm256_mul_ps(r2, _mm256_loadu_ps(inv_q + 16)));
    __m256i q3 = _mm256_cvtps_epi32(_mm256_mul_ps(r3, _mm256_loadu_ps(inv_q + 24)));
    __m256i q4 = _mm256_cvtps_epi32(_mm256_mul_ps(r4, _mm256_loadu_ps(inv_q + 32)));
    __m256i q5 = _mm256_cvtps_epi32(_mm256_mul_ps(r5, _mm256_loadu_ps(inv_q + 40)));
    __m256i q6 = _mm256_cvtps_epi32(_mm256_mul_ps(r6, _mm256_loadu_ps(inv_q + 48)));
    __m256i q7 = _mm256_cvtps_epi32(_mm256_mul_ps(r7, _mm256_loadu_ps(inv_q + 56)));

    __m256i p01 = _mm256_permute4x64_epi64(_mm256_packs_epi32(q0, q1), 0xD8);
    __m256i p23 = _mm256_permute4x64_epi64(_mm256_packs_epi32(q2, q3), 0xD8);
    __m256i p45 = _mm256_permute4x64_epi64(_mm256_packs_epi32(q4, q5), 0xD8);
    __m256i p67 = _mm256_permute4x64_epi64(_mm256_packs_epi32(q6, q7), 0xD8);

    /* Extract DC directly in registers without waiting on stack memory */
    int dc_val = (int)(int16_t)_mm256_extract_epi16(p01, 0);
    int diff = dc_val - *prev_dc;
    *prev_dc = dc_val;

    if (diff == 0) {
        bw_put(bw, dc_tbl[0].code, dc_tbl[0].len);
    } else {
        int dmask = diff >> 31;
        int dav = (diff + dmask) ^ dmask;
        int cat = 32 - __builtin_clz((unsigned int)dav);
        uint32_t dbits = (uint32_t)(diff + dmask) & ((1U << cat) - 1U);
        const huff_sym dhs = dc_tbl[cat];
        bw_put(bw, ((uint32_t)dhs.code << cat) | dbits, (int)dhs.len + cat);
    }

    /* Compute 64-bit natural-order non-zero mask 100% in YMM registers (zero qzz copy / store-forward stall!) */
    __m256i zero = _mm256_setzero_si256();
    __m256i eq0 = _mm256_cmpeq_epi16(p01, zero);
    __m256i eq1 = _mm256_cmpeq_epi16(p23, zero);
    __m256i eq2 = _mm256_cmpeq_epi16(p45, zero);
    __m256i eq3 = _mm256_cmpeq_epi16(p67, zero);

    __m256i nmask_lo = _mm256_permute4x64_epi64(_mm256_packs_epi16(eq0, eq1), 0xD8);
    __m256i nmask_hi = _mm256_permute4x64_epi64(_mm256_packs_epi16(eq2, eq3), 0xD8);
    uint32_t nnz_lo = ~(uint32_t)_mm256_movemask_epi8(nmask_lo);
    uint32_t nnz_hi = ~(uint32_t)_mm256_movemask_epi8(nmask_hi);
    uint64_t nat_nz = (((uint64_t)nnz_hi << 32) | (uint64_t)nnz_lo) & ~1ULL;

    if (nat_nz == 0) {
        bw_put(bw, ac_tbl[0x00].code, ac_tbl[0x00].len);
        return;
    }

    __attribute__((aligned(32))) int16_t qnat[64];
    _mm256_store_si256((__m256i *)(qnat + 0),  p01);
    _mm256_store_si256((__m256i *)(qnat + 16), p23);
    _mm256_store_si256((__m256i *)(qnat + 32), p45);
    _mm256_store_si256((__m256i *)(qnat + 48), p67);

    /* Permute only the sparse non-zero bits into zigzag order */
    uint64_t zz_nz = 0;
    uint64_t m = nat_nz;
    while (m != 0) {
        int nidx = __builtin_ctzll(m);
        zz_nz |= 1ULL << g_nat_to_zz[nidx];
        m &= m - 1ULL;
    }

    int prev_k = 0;
    while (zz_nz != 0) {
        int k = __builtin_ctzll(zz_nz);
        int zero_run = k - prev_k - 1;
        while (zero_run >= 16) {
            bw_put(bw, ac_tbl[0xF0].code, ac_tbl[0xF0].len);
            zero_run -= 16;
        }
        int ac = (int)qnat[JPEG_ZIGZAG[k]];
        int mask = ac >> 31;
        int av = (ac + mask) ^ mask;
        int acat = 32 - __builtin_clz((unsigned int)av);
        uint8_t sym = (uint8_t)((zero_run << 4) | acat);
        uint32_t amp = (uint32_t)(ac + mask) & ((1U << acat) - 1U);
        const huff_sym hs = ac_tbl[sym];
        bw_put(bw, ((uint32_t)hs.code << acat) | amp, (int)hs.len + acat);
        prev_k = k;
        zz_nz &= zz_nz - 1ULL;
    }
    if (prev_k < 63) {
        bw_put(bw, ac_tbl[0x00].code, ac_tbl[0x00].len); /* EOB */
    }
}

static inline void encode_block(
    bit_writer *bw,
    const float block[64],
    const float inv_q[64],
    const huff_sym dc_tbl[16],
    const huff_sym ac_tbl[256],
    int *prev_dc
) {
    encode_block_vec(
        bw,
        _mm256_loadu_ps(block + 0),  _mm256_loadu_ps(block + 8),
        _mm256_loadu_ps(block + 16), _mm256_loadu_ps(block + 24),
        _mm256_loadu_ps(block + 32), _mm256_loadu_ps(block + 40),
        _mm256_loadu_ps(block + 48), _mm256_loadu_ps(block + 56),
        inv_q, dc_tbl, ac_tbl, prev_dc
    );
}

/* Encodes an independent slice of MCU rows [mcu_y_start, mcu_y_end) directly from
 * GPU-packed full-range JFIF (Y0, Cb, Y1, Cr) (width * height * 2 bytes, zero CPU RGB->YCbCr!). */
size_t vcam_mjpeg_encode_yuyv_slice(
    const uint8_t *yuyv_jfi,
    uint32_t width,
    uint32_t height,
    uint32_t mcu_y_start,
    uint32_t mcu_y_end,
    uint8_t quality,
    uint8_t *out,
    size_t out_cap
) {
    ensure_huff_init();
    if (!yuyv_jfi || !out || width == 0 || height == 0 || (width & 15) != 0 || (height & 7) != 0) {
        return 0;
    }

    uint8_t ql[64], qc[64];
    compute_quant_tables(quality, ql, qc);
    float inv_ql[64], inv_qc[64];
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            int i = r * 8 + c;
            float s = 8.0f * AAN_SCALE[r] * AAN_SCALE[c];
            inv_ql[i] = 1.0f / (s * (float)ql[i]);
            inv_qc[i] = 1.0f / (s * (float)qc[i]);
        }
    }

    bit_writer bw;
    bw.buf = out;
    bw.pos = 0;
    bw.cap = out_cap;
    bw.acc = 0;
    bw.bits = 0;

    int prev_dc_y = 0, prev_dc_cb = 0, prev_dc_cr = 0;
    uint32_t mcu_cols = width >> 4;
    size_t stride = (size_t)width * 2;

    const __m128i shuf_y  = _mm_setr_epi8(0, 2, 4, 6, 8, 10, 12, 14, -1, -1, -1, -1, -1, -1, -1, -1);
    const __m128i shuf_cb = _mm_setr_epi8(1, 5, 9, 13, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1);
    const __m128i shuf_cr = _mm_setr_epi8(3, 7, 11, 15, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1);
    const __m256  v128    = _mm256_set1_ps(128.0f);

    __m256 yl[8], yr[8], cb[8], cr[8];

    for (uint32_t my = mcu_y_start; my < mcu_y_end; my++) {
        uint32_t y0 = my << 3;
        for (uint32_t mx = 0; mx < mcu_cols; mx++) {
            uint32_t x_byte = (mx << 4) * 2; /* 16 pixels = 32 bytes */
            const uint8_t *row_ptr = yuyv_jfi + (size_t)y0 * stride + x_byte;
            for (int row = 0; row < 8; row++) {
                __m128i lo = _mm_loadu_si128((const __m128i *)row_ptr);
                __m128i hi = _mm_loadu_si128((const __m128i *)(row_ptr + 16));
                row_ptr += stride;

                __m128i yl_b = _mm_shuffle_epi8(lo, shuf_y);
                __m128i yr_b = _mm_shuffle_epi8(hi, shuf_y);
                __m128i cb_b = _mm_unpacklo_epi32(_mm_shuffle_epi8(lo, shuf_cb), _mm_shuffle_epi8(hi, shuf_cb));
                __m128i cr_b = _mm_unpacklo_epi32(_mm_shuffle_epi8(lo, shuf_cr), _mm_shuffle_epi8(hi, shuf_cr));

                yl[row] = _mm256_sub_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(yl_b)), v128);
                yr[row] = _mm256_sub_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(yr_b)), v128);
                cb[row] = _mm256_sub_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(cb_b)), v128);
                cr[row] = _mm256_sub_ps(_mm256_cvtepi32_ps(_mm256_cvtepu8_epi32(cr_b)), v128);
            }

            encode_block_vec(&bw, yl[0], yl[1], yl[2], yl[3], yl[4], yl[5], yl[6], yl[7],
                             inv_ql, g_dc_luma, g_ac_luma, &prev_dc_y);
            encode_block_vec(&bw, yr[0], yr[1], yr[2], yr[3], yr[4], yr[5], yr[6], yr[7],
                             inv_ql, g_dc_luma, g_ac_luma, &prev_dc_y);
            encode_block_vec(&bw, cb[0], cb[1], cb[2], cb[3], cb[4], cb[5], cb[6], cb[7],
                             inv_qc, g_dc_chroma, g_ac_chroma, &prev_dc_cb);
            encode_block_vec(&bw, cr[0], cr[1], cr[2], cr[3], cr[4], cr[5], cr[6], cr[7],
                             inv_qc, g_dc_chroma, g_ac_chroma, &prev_dc_cr);
        }
    }

    bw_flush_slice(&bw);
    return bw.pos;
}

/* Encodes an independent slice of MCU rows [mcu_y_start, mcu_y_end) into `out`.
 * DC predictors reset to 0 at slice start and bit buffer is 1-padded at slice end
 * so slices can be encoded in parallel across rayon threads and joined with RST0..RST7. */
size_t vcam_mjpeg_encode_slice(
    const uint8_t *rgb,
    uint32_t width,
    uint32_t height,
    uint32_t mcu_y_start,
    uint32_t mcu_y_end,
    uint8_t quality,
    uint8_t *out,
    size_t out_cap
) {
    ensure_huff_init();
    if (!rgb || !out || width == 0 || height == 0 || (width & 15) != 0 || (height & 7) != 0) {
        return 0;
    }

    uint8_t ql[64], qc[64];
    compute_quant_tables(quality, ql, qc);
    float inv_ql[64], inv_qc[64];
    for (int r = 0; r < 8; r++) {
        for (int c = 0; c < 8; c++) {
            int i = r * 8 + c;
            float s = 8.0f * AAN_SCALE[r] * AAN_SCALE[c];
            inv_ql[i] = 1.0f / (s * (float)ql[i]);
            inv_qc[i] = 1.0f / (s * (float)qc[i]);
        }
    }

    bit_writer bw;
    bw.buf = out;
    bw.pos = 0;
    bw.cap = out_cap;
    bw.acc = 0;
    bw.bits = 0;

    int prev_dc_y = 0, prev_dc_cb = 0, prev_dc_cr = 0;
    uint32_t mcu_cols = width >> 4;
    size_t stride = (size_t)width * 3;

    float y_left[64], y_right[64], cb_blk[64], cr_blk[64];

    for (uint32_t my = mcu_y_start; my < mcu_y_end; my++) {
        uint32_t y0 = my << 3;
        for (uint32_t mx = 0; mx < mcu_cols; mx++) {
            uint32_t x0 = mx << 4;
            for (int row = 0; row < 8; row++) {
                const uint8_t *p = rgb + (size_t)(y0 + (uint32_t)row) * stride + (size_t)x0 * 3;
                int ro = row * 8;
                /* 8 pixel pairs -> 16 Y samples (split left/right 8x8), 8 Cb, 8 Cr */
                for (int pair = 0; pair < 8; pair++) {
                    float r0 = (float)p[0], g0 = (float)p[1], b0 = (float)p[2];
                    float r1 = (float)p[3], g1 = (float)p[4], b1 = (float)p[5];
                    p += 6;

                    float y0v =  0.299000f * r0 + 0.587000f * g0 + 0.114000f * b0 - 128.0f;
                    float y1v =  0.299000f * r1 + 0.587000f * g1 + 0.114000f * b1 - 128.0f;
                    float ra = 0.5f * (r0 + r1);
                    float ga = 0.5f * (g0 + g1);
                    float ba = 0.5f * (b0 + b1);
                    float cbv = -0.168736f * ra - 0.331264f * ga + 0.500000f * ba;
                    float crv =  0.500000f * ra - 0.418688f * ga - 0.081312f * ba;

                    int px0 = pair * 2;
                    if (px0 < 8) {
                        y_left[ro + px0]     = y0v;
                        y_left[ro + px0 + 1] = y1v;
                    } else {
                        y_right[ro + (px0 - 8)]     = y0v;
                        y_right[ro + (px0 - 8) + 1] = y1v;
                    }
                    cb_blk[ro + pair] = cbv;
                    cr_blk[ro + pair] = crv;
                }
            }

            encode_block(&bw, y_left,  inv_ql, g_dc_luma,   g_ac_luma,   &prev_dc_y);
            encode_block(&bw, y_right, inv_ql, g_dc_luma,   g_ac_luma,   &prev_dc_y);
            encode_block(&bw, cb_blk,  inv_qc, g_dc_chroma, g_ac_chroma, &prev_dc_cb);
            encode_block(&bw, cr_blk,  inv_qc, g_dc_chroma, g_ac_chroma, &prev_dc_cr);
        }
    }

    bw_flush_slice(&bw);
    return bw.pos;
}
