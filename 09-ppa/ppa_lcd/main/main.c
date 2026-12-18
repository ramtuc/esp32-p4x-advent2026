/*
 * PPA の出力を、7 型の液晶（EK79007、1024×600、MIPI DSI）のフレームバッファに直接書く。
 * ESP32-P4X-Function-EV-Board と、付属の液晶（アダプタ基板つき）で動かす。
 *
 * 配線: アダプタ基板の J3 とボードの MIPI DSI を FFC でつなぐ。
 *       ジャンパ線は GPIO27 → RST_LCD、GPIO26 → PWM。
 *       液晶の 5V は、アダプタ基板の USB Type-C か、ボードの 5V・GND から入れる
 *
 * 画面の割り付け。どれも PPA が、フレームバッファの中の決めた場所に書く（CPU は画素を写さない）
 *   全体                   塗りつぶし（灰色）
 *   A (0, 0)     512×300   入力（RGB565、1024×600）を 1/2 に縮小
 *   B (0, 300)   512×300   入力（YUV422、1024×600）を RGB565 に変えて 1/2 に縮小
 *   C (512, 0)   300×512   入力（RGB565）を 1/2 に縮小して、反時計回りに 90° 回転
 *   D (812, 0)   212×600   入力（RGB565）の真ん中の 106×300 を 2 倍に拡大
 * C の下（300×88）には、塗りつぶしの灰色が残る
 *
 * 液晶を動かす前と、液晶が表示を続けている間とで、PPA の時間（回転 90° と YUV422 → RGB565、1024×600）も比べる。
 * 液晶のドライバは、フレームバッファを PSRAM から 1 秒に 60 回読むので、PPA と PSRAM を取り合う
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_err.h"
#include "esp_ldo_regulator.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_ek79007.h"
#include "driver/gpio.h"
#include "driver/ppa.h"

#define W 1024  // 液晶の幅。入力の画像も同じ大きさ
#define H 600
#define FB_SIZE ((size_t)W * H * 2)  // RGB565 のフレームバッファの大きさ
#define ALIGN 128  // L1・L2 のキャッシュラインに合わせる
#define REPEAT 10

#define PIN_LCD_RST 27  // アダプタ基板の RST_LCD
#define PIN_LCD_BL  26  // アダプタ基板の PWM（バックライト）

static ppa_client_handle_t s_srm, s_fill;
static uint16_t *s_fb;  // 液晶のドライバが PSRAM に確保したフレームバッファ

/* ---------- 入力の画像（ppa_bench と同じ） ---------- */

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

/* ---------- 液晶 ---------- */

static esp_lcd_panel_handle_t lcd_init(void)
{
    // バックライトは、絵を書き終わるまで消しておく
    gpio_config_t bl = {.pin_bit_mask = 1ULL << PIN_LCD_BL, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&bl));
    gpio_set_level(PIN_LCD_BL, 0);

    // MIPI DSI の PHY の電源。チップの中の LDO の 3 番（VO3）から 2.5V を出す
    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = {.chan_id = 3, .voltage_mv = 2500};
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_cfg, &ldo));

    // データのレーンは 2 本、1 本あたり 1000Mbps
    esp_lcd_dsi_bus_handle_t bus = NULL;
    esp_lcd_dsi_bus_config_t bus_cfg = {.bus_id = 0, .num_data_lanes = 2, .lane_bit_rate_mbps = 1000};
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bus_cfg, &bus));

    // 液晶のコントローラにコマンドを送る口
    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_dbi_io_config_t dbi_cfg = EK79007_PANEL_IO_DBI_CONFIG();
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_dbi(bus, &dbi_cfg, &io));

    // 1024×600・60Hz。フレームバッファ（RGB565、1 枚）は、ドライバが PSRAM に確保する
    esp_lcd_dpi_panel_config_t dpi_cfg = EK79007_1024_600_PANEL_60HZ_CONFIG_CF(LCD_COLOR_FMT_RGB565);
    ek79007_vendor_config_t vendor = {.mipi_config = {.dsi_bus = bus, .dpi_config = &dpi_cfg}};
    esp_lcd_panel_dev_config_t dev_cfg = {
        .reset_gpio_num = PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    esp_lcd_panel_handle_t panel = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_panel_ek79007(io, &dev_cfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    return panel;
}

/* ---------- PPA ---------- */

typedef struct {
    const char *name;
    const void *in;                 // 入力の画像（1024×600）
    ppa_srm_color_mode_t in_cm;
    int in_x, in_y, in_w, in_h;     // 入力のうち、処理する範囲
    float scale;
    ppa_srm_rotation_angle_t rot;
    int x, y, w, h;                 // フレームバッファの中の、書く場所と大きさ
} tile_t;

// フレームバッファの中の四角い範囲の FNV-1a（PC で作った画像と照らすため）
static uint32_t fnv_rect(int x, int y, int w, int h)
{
    uint32_t fnv = 2166136261u;
    for (int j = y; j < y + h; j++) {
        const uint8_t *p = (const uint8_t *)(s_fb + j * W + x);
        for (int i = 0; i < w * 2; i++) {
            fnv = (fnv ^ p[i]) * 16777619u;
        }
    }
    return fnv;
}

// 出力先はフレームバッファ。書く場所は out の block_offset_x・block_offset_y で決める
static void srm_to_fb(const tile_t *t)
{
    ppa_srm_oper_config_t c = {
        .in = {
            .buffer = t->in, .pic_w = W, .pic_h = H,
            .block_w = t->in_w, .block_h = t->in_h, .block_offset_x = t->in_x, .block_offset_y = t->in_y,
            .srm_cm = t->in_cm, .yuv_range = PPA_COLOR_RANGE_LIMIT, .yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601,
        },
        .out = {
            .buffer = s_fb, .buffer_size = FB_SIZE,
            .pic_w = W, .pic_h = H, .block_offset_x = t->x, .block_offset_y = t->y,
            .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .rotation_angle = t->rot,
        .scale_x = t->scale,
        .scale_y = t->scale,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    ESP_ERROR_CHECK(ppa_do_scale_rotate_mirror(s_srm, &c));
    printf("%-24s -> (%3d, %3d) %4dx%-3d  fnv=%08" PRIx32 "\n", t->name, t->x, t->y, t->w, t->h, fnv_rect(t->x, t->y, t->w, t->h));
}

static void fill_fb(uint8_t r, uint8_t g, uint8_t b)
{
    ppa_fill_oper_config_t c = {
        .out = {
            .buffer = s_fb, .buffer_size = FB_SIZE,
            .pic_w = W, .pic_h = H, .fill_cm = PPA_FILL_COLOR_MODE_RGB565,
        },
        .fill_block_w = W,
        .fill_block_h = H,
        .fill_argb_color = {.a = 0xFF, .r = r, .g = g, .b = b},
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    ESP_ERROR_CHECK(ppa_do_fill(s_fill, &c));
    printf("%-24s -> (%3d, %3d) %4dx%-3d  fnv=%08" PRIx32 "\n", "fill gray", 0, 0, W, H, fnv_rect(0, 0, W, H));
}

/* ---------- 時間を測る（ppa_bench と同じ処理。出力は画面に出さない別のバッファ） ---------- */

// 1 回目は捨てて、続く REPEAT 回の平均（µs）
static double time_srm(const void *in, ppa_srm_color_mode_t in_cm, void *out, int ow, int oh, ppa_srm_rotation_angle_t rot)
{
    ppa_srm_oper_config_t c = {
        .in = {
            .buffer = in, .pic_w = W, .pic_h = H, .block_w = W, .block_h = H,
            .srm_cm = in_cm, .yuv_range = PPA_COLOR_RANGE_LIMIT, .yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601,
        },
        .out = {
            .buffer = out, .buffer_size = FB_SIZE,
            .pic_w = ow, .pic_h = oh, .srm_cm = PPA_SRM_COLOR_MODE_RGB565,
        },
        .rotation_angle = rot,
        .scale_x = 1.0f,
        .scale_y = 1.0f,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    int64_t t0 = 0;
    for (int r = 0; r <= REPEAT; r++) {
        if (r == 1) {
            t0 = esp_timer_get_time();
        }
        ESP_ERROR_CHECK(ppa_do_scale_rotate_mirror(s_srm, &c));
    }
    return (double)(esp_timer_get_time() - t0) / REPEAT;
}

static void measure(const char *when, const uint16_t *src565, const uint8_t *uyvy, void *out)
{
    double t_rot = time_srm(src565, PPA_SRM_COLOR_MODE_RGB565, out, H, W, PPA_SRM_ROTATION_ANGLE_90);
    double t_yuv = time_srm(uyvy, PPA_SRM_COLOR_MODE_YUV422_UYVY, out, W, H, PPA_SRM_ROTATION_ANGLE_0);
    printf("time %-8s rotate90 565 %8.1f us (%5.1f fps)  uyvy->565 %8.1f us (%5.1f fps)\n",
           when, t_rot, 1e6 / t_rot, t_yuv, 1e6 / t_yuv);
}

void app_main(void)
{
    // J19（USB Serial/JTAG）は、PC がポートを開き直すまでの出力が捨てられるので待つ
    vTaskDelay(pdMS_TO_TICKS(3000));

    ppa_client_config_t srm = {.oper_type = PPA_OPERATION_SRM};
    ppa_client_config_t fill = {.oper_type = PPA_OPERATION_FILL};
    ESP_ERROR_CHECK(ppa_register_client(&srm, &s_srm));
    ESP_ERROR_CHECK(ppa_register_client(&fill, &s_fill));

    uint16_t *src565 = alloc_psram((size_t)W * H * 2);
    uint8_t *uyvy = alloc_psram((size_t)W * H * 2);
    uint16_t *tmp = alloc_psram(FB_SIZE);
    make_rgb565(src565);
    make_uyvy(uyvy);

    // 液晶を動かす前の PPA の時間
    measure("lcd off", src565, uyvy, tmp);

    esp_lcd_panel_handle_t panel = lcd_init();
    void *fb = NULL;
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_get_frame_buffer(panel, 1, &fb));
    s_fb = fb;
    printf("ppa_lcd: panel %dx%d RGB565, frame buffer %p (%u bytes)\n", W, H, fb, (unsigned)FB_SIZE);

    const tile_t tiles[] = {
        {"A scale 1/2",            src565, PPA_SRM_COLOR_MODE_RGB565,      0,   0,   W,   H,   0.5f, PPA_SRM_ROTATION_ANGLE_0,  0,   0,   512, 300},
        {"B yuv422->565 + 1/2",    uyvy,   PPA_SRM_COLOR_MODE_YUV422_UYVY, 0,   0,   W,   H,   0.5f, PPA_SRM_ROTATION_ANGLE_0,  0,   300, 512, 300},
        {"C scale 1/2 + rotate90", src565, PPA_SRM_COLOR_MODE_RGB565,      0,   0,   W,   H,   0.5f, PPA_SRM_ROTATION_ANGLE_90, 512, 0,   300, 512},
        {"D center 106x300 x2",    src565, PPA_SRM_COLOR_MODE_RGB565,      459, 150, 106, 300, 2.0f, PPA_SRM_ROTATION_ANGLE_0,  812, 0,   212, 600},
    };
    fill_fb(0x40, 0x40, 0x40);
    for (int i = 0; i < sizeof(tiles) / sizeof(tiles[0]); i++) {
        srm_to_fb(&tiles[i]);
    }

    // フレームバッファそのものを渡すと、ドライバは写さずに、キャッシュの書き戻しだけをする
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, 0, W, H, s_fb));
    printf("frame buffer fnv=%08" PRIx32 "\n", fnv_rect(0, 0, W, H));

    gpio_set_level(PIN_LCD_BL, 1);
    printf("backlight on (GPIO%d = High)\n", PIN_LCD_BL);

    // 液晶が表示を続けている間の PPA の時間
    measure("lcd on", src565, uyvy, tmp);
    printf("done\n");
}
