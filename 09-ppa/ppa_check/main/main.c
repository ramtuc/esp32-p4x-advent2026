/*
 * ppa_bench の続き。PPA について 3 つのことを確かめる。画像はすべて PSRAM に置く。液晶もカメラも使わない。
 *
 * A. NON_BLOCKING: ppa_do_scale_rotate_mirror() が戻るまでの時間、終わるまでの時間、
 *    その間に CPU が回せた計算の回数（PPA が動いていないときと比べる）
 * B. 結果の違いの原因: CPU 版に「TRM 40.5.1.1 の式（切り捨て）」の YUV -> RGB と
 *    「画素の中心を基準に位置を取り、混ぜた結果を切り捨てる」拡大縮小と、それを 8 ビットに広げて混ぜて四捨五入する形、
 *    さらに 4 つの積の下位 4 ビットを切り捨ててから足す形を足し、PPA と全画素で比べる。
 *    ppa_bench と同じ画像と、乱数の画像の 2 つで比べる。拡大縮小は、乱数の画像でほかの倍率（1/16 刻み）も比べる
 * C. PPA の出力を 16 進の行で PC に送る（PC 側で PNG にする）
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "driver/ppa.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"

#define W 1024
#define H 600
#define REPEAT 10
#define ALIGN 128  // L1・L2 のキャッシュラインに合わせる（出力バッファの決まり）

static ppa_client_handle_t s_srm, s_srm_nb;

static void *alloc_psram(size_t size)
{
    size = (size + ALIGN - 1) & ~(ALIGN - 1);
    void *p = heap_caps_aligned_calloc(ALIGN, 1, size, MALLOC_CAP_SPIRAM);
    if (p == NULL) {
        printf("alloc %u failed\n", (unsigned)size);
        abort();
    }
    return p;
}

/* ---------- 入力の画像（ppa_bench と同じ） ---------- */

static inline uint16_t rgb565(uint32_t r, uint32_t g, uint32_t b)
{
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static void make_rgb565(uint16_t *p)
{
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x++) {
            uint8_t r = (uint8_t)(x * 255 / (W - 1));
            uint8_t g = (uint8_t)(y * 255 / (H - 1));
            uint8_t b = (uint8_t)(((x / 64) ^ (y / 64)) & 1 ? 200 : 40);
            *p++ = rgb565(r, g, b);
        }
    }
}

static void make_uyvy(uint8_t *p)
{
    for (int y = 0; y < H; y++) {
        for (int x = 0; x < W; x += 2) {
            *p++ = (uint8_t)(16 + (y * 224) / (H - 1));
            *p++ = (uint8_t)(16 + (x * 219) / (W - 1));
            *p++ = (uint8_t)(240 - (y * 224) / (H - 1));
            *p++ = (uint8_t)(16 + ((x + 1) * 219) / (W - 1));
        }
    }
}

static uint32_t s_rnd = 0x12345678;
static inline uint32_t xorshift32(void)
{
    uint32_t x = s_rnd;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return s_rnd = x;
}

static void make_random(void *p, size_t bytes)
{
    uint32_t *q = p;
    for (size_t i = 0; i < bytes / 4; i++) {
        q[i] = xorshift32();
    }
}

/* ---------- CPU 版（ppa_bench と同じもの） ---------- */

// 左上を基準に位置を取り、混ぜた結果を四捨五入する（16.16 の固定小数点、重みは 256 段）
static void cpu_scale_origin(const uint16_t *src, int sw, int sh, uint16_t *dst, int dw, int dh)
{
    uint32_t fx = ((uint32_t)sw << 16) / dw;
    uint32_t fy = ((uint32_t)sh << 16) / dh;
    for (int y = 0; y < dh; y++) {
        uint32_t syf = y * fy;
        int y0 = syf >> 16;
        int y1 = y0 + 1 < sh ? y0 + 1 : y0;
        uint32_t wy = (syf >> 8) & 0xFF;
        for (int x = 0; x < dw; x++) {
            uint32_t sxf = x * fx;
            int x0 = sxf >> 16;
            int x1 = x0 + 1 < sw ? x0 + 1 : x0;
            uint32_t wx = (sxf >> 8) & 0xFF;
            uint16_t p00 = src[y0 * sw + x0], p01 = src[y0 * sw + x1], p10 = src[y1 * sw + x0], p11 = src[y1 * sw + x1];
            uint32_t out = 0;
            static const uint32_t shift[3] = {11, 5, 0};
            static const uint32_t mask[3] = {0x1F, 0x3F, 0x1F};
            for (int c = 0; c < 3; c++) {
                uint32_t a = (p00 >> shift[c]) & mask[c], b = (p01 >> shift[c]) & mask[c];
                uint32_t cc = (p10 >> shift[c]) & mask[c], d = (p11 >> shift[c]) & mask[c];
                uint32_t top = a * (256 - wx) + b * wx;
                uint32_t bot = cc * (256 - wx) + d * wx;
                uint32_t v = (top * (256 - wy) + bot * wy + 32768) >> 16;
                out |= v << shift[c];
            }
            dst[y * dw + x] = (uint16_t)out;
        }
    }
}

static inline uint8_t clamp8(int v)
{
    return v < 0 ? 0 : (v > 255 ? 255 : (uint8_t)v);
}

// BT.601・limited range の整数の近似（四捨五入の +128 を入れる）
static void cpu_uyvy_approx(const uint8_t *src, uint16_t *dst, int n)
{
    for (int i = 0; i < n; i += 2) {
        int u = src[0] - 128, y0 = src[1] - 16, v = src[2] - 128, y1 = src[3] - 16;
        src += 4;
        int rv = 409 * v, guv = -100 * u - 208 * v, bu = 516 * u;
        int c0 = 298 * y0, c1 = 298 * y1;
        dst[i] = rgb565(clamp8((c0 + rv + 128) >> 8), clamp8((c0 + guv + 128) >> 8), clamp8((c0 + bu + 128) >> 8));
        dst[i + 1] = rgb565(clamp8((c1 + rv + 128) >> 8), clamp8((c1 + guv + 128) >> 8), clamp8((c1 + bu + 128) >> 8));
    }
}

/* ---------- B で足す CPU 版 ---------- */

// 画素の中心を基準に位置を取る: 入力の位置 = (出力の位置 + 0.5) * 入力 / 出力 - 0.5
// 端より外は端の画素。混ぜた結果は切り捨てる。RGB565 の 5・6 ビットのまま混ぜる
static void center_axis(int n_in, int n_out, int16_t *i0, int16_t *i1, uint16_t *w)
{
    for (int i = 0; i < n_out; i++) {
        int64_t p = ((int64_t)(2 * i + 1) * n_in * 65536) / (2 * n_out) - 32768;
        if (p < 0) {
            p = 0;
        }
        int a = (int)(p >> 16);
        uint32_t ww = (uint32_t)(p >> 8) & 0xFF;
        if (a >= n_in - 1) {
            a = n_in - 1;
            ww = 0;
        }
        i0[i] = a;
        i1[i] = a + 1 < n_in ? a + 1 : a;
        w[i] = ww;
    }
}

static int16_t s_x0[W], s_x1[W], s_y0[H], s_y1[H];
static uint16_t s_wx[W], s_wy[H];

static void cpu_scale_center(const uint16_t *src, int sw, int sh, uint16_t *dst, int dw, int dh)
{
    center_axis(sw, dw, s_x0, s_x1, s_wx);
    center_axis(sh, dh, s_y0, s_y1, s_wy);
    static const uint32_t shift[3] = {11, 5, 0};
    static const uint32_t mask[3] = {0x1F, 0x3F, 0x1F};
    for (int y = 0; y < dh; y++) {
        uint32_t wy = s_wy[y];
        const uint16_t *r0 = src + s_y0[y] * sw, *r1 = src + s_y1[y] * sw;
        for (int x = 0; x < dw; x++) {
            uint32_t wx = s_wx[x];
            uint16_t p00 = r0[s_x0[x]], p01 = r0[s_x1[x]], p10 = r1[s_x0[x]], p11 = r1[s_x1[x]];
            uint32_t out = 0;
            for (int c = 0; c < 3; c++) {
                uint32_t a = (p00 >> shift[c]) & mask[c], b = (p01 >> shift[c]) & mask[c];
                uint32_t cc = (p10 >> shift[c]) & mask[c], d = (p11 >> shift[c]) & mask[c];
                uint32_t v = (a * (256 - wx) * (256 - wy) + b * wx * (256 - wy) + cc * (256 - wx) * wy + d * wx * wy) >> 16;
                out |= v << shift[c];
            }
            dst[y * dw + x] = (uint16_t)out;
        }
    }
}

// 上と同じ位置の取り方で、色を 8 ビットに広げて（下位は 0 で埋める）混ぜ、四捨五入してから RGB565 に戻す
// （TRM 40.4 の「SRM は入力を ARGB8888 に変えてから処理する」に合わせた形。乱数の画像の結果から見つけた）
// drop: 4 つの積（色 × 重み）それぞれの、足す前に切り捨てる下位のビット数。0 なら切り捨てない。
//       4 にすると、試したすべての倍率（1/16〜16 倍の 54 種類）で PPA と全画素が一致した
static void cpu_scale_center8(const uint16_t *src, int sw, int sh, uint16_t *dst, int dw, int dh, int drop)
{
    center_axis(sw, dw, s_x0, s_x1, s_wx);
    center_axis(sh, dh, s_y0, s_y1, s_wy);
    static const uint32_t shift[3] = {11, 5, 0};
    static const uint32_t mask[3] = {0x1F, 0x3F, 0x1F};
    static const uint32_t up[3] = {3, 2, 3};  // 8 ビットに広げるときに左へずらす数
    for (int y = 0; y < dh; y++) {
        uint32_t wy = s_wy[y];
        const uint16_t *r0 = src + s_y0[y] * sw, *r1 = src + s_y1[y] * sw;
        for (int x = 0; x < dw; x++) {
            uint32_t wx = s_wx[x];
            uint16_t p00 = r0[s_x0[x]], p01 = r0[s_x1[x]], p10 = r1[s_x0[x]], p11 = r1[s_x1[x]];
            uint32_t out = 0;
            for (int c = 0; c < 3; c++) {
                uint32_t a = ((p00 >> shift[c]) & mask[c]) << up[c], b = ((p01 >> shift[c]) & mask[c]) << up[c];
                uint32_t cc = ((p10 >> shift[c]) & mask[c]) << up[c], d = ((p11 >> shift[c]) & mask[c]) << up[c];
                uint32_t sum = ((a * (256 - wx) * (256 - wy)) >> drop) + ((b * wx * (256 - wy)) >> drop)
                               + ((cc * (256 - wx) * wy) >> drop) + ((d * wx * wy) >> drop);
                uint32_t v8 = (sum + (32768 >> drop)) >> (16 - drop);
                out |= (v8 >> up[c]) << shift[c];
            }
            dst[y * dw + x] = (uint16_t)out;
        }
    }
}

// TRM v1.0 40.5.1.1 の BT.601・limited range の式（256 で割るところは切り捨て）
//   R = (298Y + 409V - 56906) / 256
//   G = (298Y - 100U - 208V + 34707) / 256
//   B = (298Y + 516U - 70836) / 256
static void cpu_uyvy_trm(const uint8_t *src, uint16_t *dst, int n)
{
    for (int i = 0; i < n; i += 2) {
        int u = src[0], y0 = src[1], v = src[2], y1 = src[3];
        src += 4;
        int ys[2] = {y0, y1};
        for (int k = 0; k < 2; k++) {
            int c = 298 * ys[k];
            dst[i + k] = rgb565(clamp8((c + 409 * v - 56906) >> 8),
                                clamp8((c - 100 * u - 208 * v + 34707) >> 8),
                                clamp8((c + 516 * u - 70836) >> 8));
        }
    }
}

/* ---------- PPA ---------- */

static ppa_srm_oper_config_t srm_config(const void *in, int iw, int ih, ppa_srm_color_mode_t icm,
                                        void *out, int ow, int oh, size_t out_size,
                                        ppa_srm_rotation_angle_t rot, float scale, ppa_trans_mode_t mode)
{
    ppa_srm_oper_config_t c = {
        .in = {
            .buffer = in, .pic_w = iw, .pic_h = ih, .block_w = iw, .block_h = ih,
            .srm_cm = icm, .yuv_range = PPA_COLOR_RANGE_LIMIT, .yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601,
        },
        .out = {
            .buffer = out, .buffer_size = (out_size + ALIGN - 1) & ~(ALIGN - 1),
            .pic_w = ow, .pic_h = oh, .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .rotation_angle = rot,
        .scale_x = scale,
        .scale_y = scale,
        .mode = mode,
    };
    return c;
}

static void ppa_srm_blocking(const void *in, int iw, int ih, ppa_srm_color_mode_t icm,
                             void *out, int ow, int oh, ppa_srm_rotation_angle_t rot, float scale)
{
    ppa_srm_oper_config_t c = srm_config(in, iw, ih, icm, out, ow, oh, (size_t)ow * oh * 2, rot, scale,
                                         PPA_TRANS_MODE_BLOCKING);
    ESP_ERROR_CHECK(ppa_do_scale_rotate_mirror(s_srm, &c));
}

/* ---------- 比べる ---------- */

// どれかの色が tol より大きく違う画素の数
static int diff565(const uint16_t *a, const uint16_t *b, int n, int tol)
{
    int bad = 0;
    for (int i = 0; i < n; i++) {
        int dr = (int)((a[i] >> 11) & 0x1F) - (int)((b[i] >> 11) & 0x1F);
        int dg = (int)((a[i] >> 5) & 0x3F) - (int)((b[i] >> 5) & 0x3F);
        int db = (int)(a[i] & 0x1F) - (int)(b[i] & 0x1F);
        if (dr > tol || dr < -tol || dg > tol || dg < -tol || db > tol || db < -tol) {
            bad++;
        }
    }
    return bad;
}

static void check(const char *name, const uint16_t *ppa, const uint16_t *cpu, int n)
{
    printf("check %-34s diff(=0:%d, >1:%d / %d)\n", name, diff565(ppa, cpu, n, 0), diff565(ppa, cpu, n, 1), n);
    vTaskDelay(1);
}

// 乱数の画像で、倍率 k/16 ごとに PPA と CPU 版（積を切り捨てない／下位 4 ビットを切り捨てる）を比べる。
// 入力の幅と高さは、出力がちょうど整数になるよう 16 の倍数にする
static void sweep_scales(const uint16_t *rnd, uint16_t *ppa, uint16_t *cpu)
{
    static const int extra[] = {56, 64, 88, 100, 128, 256};  // 3 倍より上は、いくつかだけ
    const int n_extra = sizeof(extra) / sizeof(extra[0]);
    int scales = 0, total = 0, total0 = 0, total4 = 0;
    for (int i = 1; i <= 48 + n_extra; i++) {
        int k = i <= 48 ? i : extra[i - 49];
        int iw = k <= 16 ? W : 16 * (W / k), ih = k <= 16 ? 16 * (H / 16) : 16 * (H / k);
        int ow = iw / 16 * k, oh = ih / 16 * k;
        ppa_srm_blocking(rnd, iw, ih, PPA_SRM_COLOR_MODE_RGB565, ppa, ow, oh, PPA_SRM_ROTATION_ANGLE_0, k / 16.0f);
        cpu_scale_center8(rnd, iw, ih, cpu, ow, oh, 0);
        int d0 = diff565(ppa, cpu, ow * oh, 0);
        vTaskDelay(1);
        cpu_scale_center8(rnd, iw, ih, cpu, ow, oh, 4);
        int d4 = diff565(ppa, cpu, ow * oh, 0);
        printf("sweep x%-7.4f %4dx%-3d -> %4dx%-3d  drop0:%-6d drop4:%-6d / %d\n", k / 16.0, iw, ih, ow, oh, d0, d4, ow * oh);
        vTaskDelay(1);
        scales++;
        total += ow * oh;
        total0 += d0;
        total4 += d4;
    }
    printf("sweep total %d scales  drop0:%d drop4:%d / %d\n", scales, total0, total4, total);
}

/* ---------- A. NON_BLOCKING ---------- */

static volatile bool s_done;
static volatile int64_t s_t_done;

// 終わったときに呼ばれる。割り込みの中で呼ばれるので、短く書く
static bool IRAM_ATTR on_done(ppa_client_handle_t client, ppa_event_data_t *event_data, void *user_data)
{
    s_t_done = esp_timer_get_time();
    s_done = true;
    return false;
}

// CPU だけで回る計算（メモリをほとんど使わない）。1 回 = xorshift を 16 回
static uint32_t IRAM_ATTR work_compute(uint32_t *iters, uint32_t limit)
{
    uint32_t x = 0x9E3779B9, n = 0;
    while (!s_done && n < limit) {
        for (int k = 0; k < 16; k++) {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
        }
        n++;
    }
    *iters = n;
    return x;
}

// PSRAM を順に読む計算。1 回 = 32 バイト（キャッシュラインの半分）を読んで足す
static uint32_t IRAM_ATTR work_psram(const uint32_t *buf, uint32_t words, uint32_t *iters, uint32_t limit)
{
    uint32_t sum = 0, n = 0, i = 0;
    while (!s_done && n < limit) {
        const uint32_t *p = buf + i;
        sum += p[0] + p[1] + p[2] + p[3] + p[4] + p[5] + p[6] + p[7];
        i += 8;
        if (i >= words) {
            i = 0;
        }
        n++;
    }
    *iters = n;
    return sum;
}

static volatile uint32_t s_sink;

static void test_nonblocking(const uint16_t *src565, uint16_t *out, const uint32_t *psram_load, uint32_t load_words)
{
    ppa_srm_oper_config_t nb = srm_config(src565, W, H, PPA_SRM_COLOR_MODE_RGB565, out, H, W, (size_t)W * H * 2,
                                          PPA_SRM_ROTATION_ANGLE_90, 1.0f, PPA_TRANS_MODE_NON_BLOCKING);
    int64_t t0, t1;
    uint32_t it;

    // 比べる基準: BLOCKING の時間
    ppa_srm_blocking(src565, W, H, PPA_SRM_COLOR_MODE_RGB565, out, H, W, PPA_SRM_ROTATION_ANGLE_90, 1.0f);
    t0 = esp_timer_get_time();
    for (int r = 0; r < REPEAT; r++) {
        ppa_srm_blocking(src565, W, H, PPA_SRM_COLOR_MODE_RGB565, out, H, W, PPA_SRM_ROTATION_ANGLE_90, 1.0f);
    }
    double t_block = (double)(esp_timer_get_time() - t0) / REPEAT;

    for (int mode = 0; mode < 3; mode++) {
        // mode 0: 戻ったらすぐ完了を待つだけ（何もしない）
        // mode 1: 待つ間に work_compute、mode 2: 待つ間に work_psram
        double sum_ret = 0, sum_done = 0, sum_iter = 0;
        for (int r = 0; r <= REPEAT; r++) {
            s_done = false;
            t0 = esp_timer_get_time();
            ESP_ERROR_CHECK(ppa_do_scale_rotate_mirror(s_srm_nb, &nb));
            t1 = esp_timer_get_time();
            it = 0;
            if (mode == 1) {
                s_sink += work_compute(&it, UINT32_MAX);
            } else if (mode == 2) {
                s_sink += work_psram(psram_load, load_words, &it, UINT32_MAX);
            }
            while (!s_done) {
            }
            if (r == 0) {
                continue;  // 1 回目は捨てる
            }
            sum_ret += (double)(t1 - t0);
            sum_done += (double)(s_t_done - t0);
            sum_iter += it;
        }
        const char *name[3] = {"wait only", "compute loop", "psram read loop"};
        printf("nb rotate90 %-16s return %8.1f us  done %8.1f us  work %10.0f iter (blocking %8.1f us)\n",
               name[mode], sum_ret / REPEAT, sum_done / REPEAT, sum_iter / REPEAT, t_block);
    }

    // PPA が動いていないときに、同じ計算が 1 µs に何回回るか（回数を決めて時間を測る）
    s_done = false;
    for (int mode = 1; mode < 3; mode++) {
        const uint32_t limit = mode == 1 ? 200000 : 400000;
        double sum_t = 0;
        for (int r = 0; r <= REPEAT; r++) {
            t0 = esp_timer_get_time();
            if (mode == 1) {
                s_sink += work_compute(&it, limit);
            } else {
                s_sink += work_psram(psram_load, load_words, &it, limit);
            }
            t1 = esp_timer_get_time();
            if (r > 0) {
                sum_t += (double)(t1 - t0);
            }
        }
        printf("alone %-16s %u iter in %8.1f us = %.4f iter/us\n",
               mode == 1 ? "compute loop" : "psram read loop", (unsigned)limit, sum_t / REPEAT, limit / (sum_t / REPEAT));
    }
}

/* ---------- C. 16 進で送る ---------- */

// 画像を送るときは USB Serial/JTAG のドライバで書く。PC が読むまで待つので、取りこぼさない
// （ドライバを入れる前の printf の経路は、送れないと少し待ってから捨てる）
static void usj_out(const char *s, size_t len)
{
    while (len > 0) {
        int n = usb_serial_jtag_write_bytes(s, len, portMAX_DELAY);
        if (n > 0) {
            s += n;
            len -= n;
        }
    }
}

static void usj_driver_start(void)
{
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(200));
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.tx_buffer_size = 16384;
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&cfg));
    usb_serial_jtag_vfs_use_driver();
}

static void dump(const char *name, const void *buf, int w, int h, int bpp)
{
    const uint8_t *p = buf;
    size_t len = (size_t)w * h * bpp;
    uint32_t fnv = 2166136261u;  // FNV-1a（PC で同じ計算をして、取りこぼしを見つける）
    for (size_t i = 0; i < len; i++) {
        fnv = (fnv ^ p[i]) * 16777619u;
    }
    char head[96];
    int hl = snprintf(head, sizeof(head), "IMG %s %d %d %d\n", name, w, h, bpp);
    usj_out(head, hl);
    static const char hex[] = "0123456789abcdef";
    char line[129 + 1];
    for (size_t off = 0; off < len; off += 64) {
        size_t m = len - off < 64 ? len - off : 64;
        for (size_t k = 0; k < m; k++) {
            line[2 * k] = hex[p[off + k] >> 4];
            line[2 * k + 1] = hex[p[off + k] & 15];
        }
        line[2 * m] = '\n';
        usj_out(line, 2 * m + 1);
    }
    hl = snprintf(head, sizeof(head), "END %s %u %08" PRIx32 "\n", name, (unsigned)len, fnv);
    usj_out(head, hl);
}

/* ---------- 本体 ---------- */

static void run(void *arg)
{
    // J19（USB Serial/JTAG）は、PC がポートを開き直すまでの出力が捨てられるので待つ
    vTaskDelay(pdMS_TO_TICKS(4000));

    const int n = W * H, hn = (W / 2) * (H / 2);
    uint16_t *src565 = alloc_psram(n * 2);
    uint8_t *uyvy = alloc_psram(n * 2);
    uint16_t *half = alloc_psram(hn * 2);
    uint16_t *ppa_rot = alloc_psram(n * 2);
    uint16_t *ppa_half = alloc_psram(hn * 2);
    uint16_t *ppa_x2 = alloc_psram(n * 2);
    uint16_t *ppa_yuv = alloc_psram(n * 2);
    uint16_t *cpu_x2 = alloc_psram(n * 2);
    uint16_t *cpu_yuv = alloc_psram(n * 2);
    uint16_t *tmp = alloc_psram(n * 2);
    uint16_t *rnd565 = alloc_psram(n * 2);
    uint16_t *rndhalf = alloc_psram(hn * 2);
    uint8_t *rnduyvy = alloc_psram(n * 2);
    uint32_t *load = alloc_psram(4 * 1024 * 1024);

    make_rgb565(src565);
    make_uyvy(uyvy);
    make_random(rnd565, n * 2);
    make_random(rndhalf, hn * 2);
    make_random(rnduyvy, n * 2);
    make_random(load, 4 * 1024 * 1024);
    printf("ppa_check: image %dx%d, buffers in PSRAM\n", W, H);

    /* B. 同じ画像（ppa_bench と同じ） */
    ppa_srm_blocking(src565, W, H, PPA_SRM_COLOR_MODE_RGB565, ppa_rot, H, W, PPA_SRM_ROTATION_ANGLE_90, 1.0f);
    ppa_srm_blocking(src565, W, H, PPA_SRM_COLOR_MODE_RGB565, ppa_half, W / 2, H / 2, PPA_SRM_ROTATION_ANGLE_0, 0.5f);
    memcpy(half, ppa_half, hn * 2);
    ppa_srm_blocking(half, W / 2, H / 2, PPA_SRM_COLOR_MODE_RGB565, ppa_x2, W, H, PPA_SRM_ROTATION_ANGLE_0, 2.0f);
    ppa_srm_blocking(uyvy, W, H, PPA_SRM_COLOR_MODE_YUV422_UYVY, ppa_yuv, W, H, PPA_SRM_ROTATION_ANGLE_0, 1.0f);

    cpu_scale_origin(src565, W, H, tmp, W / 2, H / 2);
    check("bench half  origin+round (bench)", ppa_half, tmp, hn);
    cpu_scale_center(src565, W, H, tmp, W / 2, H / 2);
    check("bench half  center+floor", ppa_half, tmp, hn);
    cpu_scale_center8(src565, W, H, tmp, W / 2, H / 2, 0);
    check("bench half  center+8bit+round", ppa_half, tmp, hn);
    cpu_scale_center8(src565, W, H, tmp, W / 2, H / 2, 4);
    check("bench half  center+8bit+drop4", ppa_half, tmp, hn);
    cpu_scale_origin(half, W / 2, H / 2, cpu_x2, W, H);
    check("bench x2    origin+round (bench)", ppa_x2, cpu_x2, n);
    cpu_scale_center(half, W / 2, H / 2, tmp, W, H);
    check("bench x2    center+floor", ppa_x2, tmp, n);
    cpu_scale_center8(half, W / 2, H / 2, tmp, W, H, 0);
    check("bench x2    center+8bit+round", ppa_x2, tmp, n);
    cpu_scale_center8(half, W / 2, H / 2, tmp, W, H, 4);
    check("bench x2    center+8bit+drop4", ppa_x2, tmp, n);
    cpu_uyvy_approx(uyvy, cpu_yuv, n);
    check("bench yuv   approx+round (bench)", ppa_yuv, cpu_yuv, n);
    cpu_uyvy_trm(uyvy, tmp, n);
    check("bench yuv   trm+floor", ppa_yuv, tmp, n);

    /* B. 乱数の画像（隣の画素と値が大きく違うので、位置と丸めの違いがはっきり出る） */
    uint16_t *o = alloc_psram(n * 2);
    uint16_t *o_x2 = alloc_psram(n * 2);
    uint16_t *o_075 = alloc_psram(768 * 450 * 2);
    uint16_t *o_yuv = alloc_psram(n * 2);
    ppa_srm_blocking(rnd565, W, H, PPA_SRM_COLOR_MODE_RGB565, o, W / 2, H / 2, PPA_SRM_ROTATION_ANGLE_0, 0.5f);
    cpu_scale_origin(rnd565, W, H, tmp, W / 2, H / 2);
    check("random half origin+round", o, tmp, hn);
    cpu_scale_center(rnd565, W, H, tmp, W / 2, H / 2);
    check("random half center+floor", o, tmp, hn);
    cpu_scale_center8(rnd565, W, H, tmp, W / 2, H / 2, 0);
    check("random half center+8bit+round", o, tmp, hn);
    cpu_scale_center8(rnd565, W, H, tmp, W / 2, H / 2, 4);
    check("random half center+8bit+drop4", o, tmp, hn);
    ppa_srm_blocking(rndhalf, W / 2, H / 2, PPA_SRM_COLOR_MODE_RGB565, o_x2, W, H, PPA_SRM_ROTATION_ANGLE_0, 2.0f);
    cpu_scale_origin(rndhalf, W / 2, H / 2, tmp, W, H);
    check("random x2   origin+round", o_x2, tmp, n);
    cpu_scale_center(rndhalf, W / 2, H / 2, tmp, W, H);
    check("random x2   center+floor", o_x2, tmp, n);
    cpu_scale_center8(rndhalf, W / 2, H / 2, tmp, W, H, 0);
    check("random x2   center+8bit+round", o_x2, tmp, n);
    cpu_scale_center8(rndhalf, W / 2, H / 2, tmp, W, H, 4);
    check("random x2   center+8bit+drop4", o_x2, tmp, n);
    ppa_srm_blocking(rnd565, W, H, PPA_SRM_COLOR_MODE_RGB565, o_075, 768, 450, PPA_SRM_ROTATION_ANGLE_0, 0.75f);
    cpu_scale_origin(rnd565, W, H, tmp, 768, 450);
    check("random x0.75 origin+round", o_075, tmp, 768 * 450);
    cpu_scale_center(rnd565, W, H, tmp, 768, 450);
    check("random x0.75 center+floor", o_075, tmp, 768 * 450);
    cpu_scale_center8(rnd565, W, H, tmp, 768, 450, 0);
    check("random x0.75 center+8bit+round", o_075, tmp, 768 * 450);
    cpu_scale_center8(rnd565, W, H, tmp, 768, 450, 4);
    check("random x0.75 center+8bit+drop4", o_075, tmp, 768 * 450);
    ppa_srm_blocking(rnduyvy, W, H, PPA_SRM_COLOR_MODE_YUV422_UYVY, o_yuv, W, H, PPA_SRM_ROTATION_ANGLE_0, 1.0f);
    cpu_uyvy_approx(rnduyvy, tmp, n);
    check("random yuv  approx+round", o_yuv, tmp, n);
    cpu_uyvy_trm(rnduyvy, tmp, n);
    check("random yuv  trm+floor", o_yuv, tmp, n);
    sweep_scales(rnd565, o, tmp);

    /* A. NON_BLOCKING */
    test_nonblocking(src565, o, load, 4 * 1024 * 1024 / 4);

    /* C. 画像を送る（乱数の画像も送り、違う画素を PC で調べる） */
    usj_driver_start();
    dump("src565", src565, W, H, 2);
    dump("ppa_rot90", ppa_rot, H, W, 2);
    dump("ppa_half", ppa_half, W / 2, H / 2, 2);
    dump("ppa_x2", ppa_x2, W, H, 2);
    dump("cpu_x2", cpu_x2, W, H, 2);
    dump("uyvy", uyvy, W, H, 2);
    dump("ppa_yuv", ppa_yuv, W, H, 2);
    dump("cpu_yuv", cpu_yuv, W, H, 2);
    dump("rnd565", rnd565, W, H, 2);
    dump("rndhalf", rndhalf, W / 2, H / 2, 2);
    dump("rnduyvy", rnduyvy, W, H, 2);
    dump("ppa_rnd_x2", o_x2, W, H, 2);
    dump("ppa_rnd_075", o_075, 768, 450, 2);
    dump("ppa_rnd_yuv", o_yuv, W, H, 2);

    usj_out("done\n", 5);
    vTaskDelay(pdMS_TO_TICKS(500));
    vTaskDelete(NULL);
}

void app_main(void)
{
    ppa_client_config_t srm = {.oper_type = PPA_OPERATION_SRM};
    ESP_ERROR_CHECK(ppa_register_client(&srm, &s_srm));
    ppa_client_config_t srm_nb = {.oper_type = PPA_OPERATION_SRM, .max_pending_trans_num = 1};
    ESP_ERROR_CHECK(ppa_register_client(&srm_nb, &s_srm_nb));
    ppa_event_callbacks_t cbs = {.on_trans_done = on_done};
    ESP_ERROR_CHECK(ppa_client_register_event_callbacks(s_srm_nb, &cbs));
    // CPU の測定がほかのタスクに割り込まれにくいよう、優先度を上げて core 0 で動かす（ppa_bench と同じ）
    xTaskCreatePinnedToCore(run, "run", 8192, NULL, 10, NULL, 0);
}
