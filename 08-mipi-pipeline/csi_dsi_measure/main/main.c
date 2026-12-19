// カメラ（SC2336）→ MIPI CSI → ISP → フレームバッファ → MIPI DSI → 7 インチ液晶を、
// バッファの渡し方を変えて測定する。ESP32-P4X-Function-EV-Board、ESP-IDF v6.0.3
//
//   A. direct: カメラの映像を、表示中のフレームバッファに直接書き込む（コピーなし、バッファ 1 枚）
//   B. copy:   カメラ専用のバッファに書き込み、1 フレームごとに CPU でフレームバッファへコピーする
//   C. flip:   フレームバッファ 2 枚（ダブルバッファ）。表示していないほうに書き込み、書き終わったら表示するバッファを切り替える
//   D. loop:   液晶に黒と白い帯を交互に表示し、それがカメラの画像に現れるまでの時間を測る
//              （カメラを液晶に向けておく。白い帯の位置・露光時間・ゲインは、写り具合を見てプログラムが選ぶ）
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_cache.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_sensor.h"
#include "esp_cam_sensor_detect.h"
#include "esp_heap_caps.h"
#include "esp_lcd_ek79007.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_ldo_regulator.h"
#include "esp_random.h"
#include "esp_sccb_i2c.h"
#include "esp_sccb_intf.h"
#include "esp_timer.h"

#define W 1024
#define H 600
#define FB_SIZE ((size_t)W * H * 2)  // RGB565

#define PIN_LCD_RST 27
#define PIN_LCD_BL  26
#define PIN_CAM_SDA 7
#define PIN_CAM_SCL 8

#define CAM_FORMAT "MIPI_2lane_24Minput_RAW8_1024x600_30fps"
#define CSI_LANE_MBPS 200

// D. loop の設定（idf.py -D LOOP_TRIALS=200 のように、ビルド時に変更できる）
#ifndef LOOP_ROW0
#define LOOP_ROW0 -1       // 白くする液晶の行の範囲（LOOP_ROW0 以上、LOOP_ROW1 未満）。
#endif                     // LOOP_ROW0 が -1 なら、40 行の帯を順に表示して、カメラにもっともよく写る帯を選ぶ
#ifndef LOOP_ROW1
#define LOOP_ROW1 H
#endif
#ifndef LOOP_EXPOSURE
#define LOOP_EXPOSURE 30   // 露光時間（行数）。1 行は 33.333 µs。白が飽和する場合は、ここから半分ずつ短くする
#endif
#ifndef LOOP_GAIN
#define LOOP_GAIN -1       // ゲインテーブルのインデックス。-1 なら、白が飽和しない範囲でもっとも大きいインデックスを選ぶ
#endif
#ifndef LOOP_TRIALS
#define LOOP_TRIALS 600
#endif
#ifndef DUMP_FRAME
#define DUMP_FRAME 0
#endif

/* ---------- 統計 ---------- */

typedef struct {
    int64_t sum;
    int32_t min, max;
    uint32_t n;
} stat_t;

static inline void stat_add(stat_t *s, int32_t v)
{
    if (s->n == 0 || v < s->min) {
        s->min = v;
    }
    if (s->n == 0 || v > s->max) {
        s->max = v;
    }
    s->sum += v;
    s->n++;
}

static void stat_print(const char *name, stat_t *s, bool as_rate)
{
    stat_t c = *s;
    memset(s, 0, sizeof(*s));
    if (c.n == 0) {
        printf("  %-12s no data\n", name);
        return;
    }
    double avg = (double)c.sum / c.n;
    if (as_rate) {
        printf("  %-12s n=%" PRIu32 " avg=%.1f us (%.3f Hz) min=%" PRId32 " max=%" PRId32 "\n", name, c.n, avg, 1e6 / avg, c.min, c.max);
    } else {
        printf("  %-12s n=%" PRIu32 " avg=%.1f us min=%" PRId32 " max=%" PRId32 "\n", name, c.n, avg, c.min, c.max);
    }
}

/* ---------- 共有変数 ---------- */

typedef enum { MODE_DIRECT, MODE_COPY, MODE_FLIP, MODE_LOOP } pipe_mode_t;

static volatile pipe_mode_t s_mode = MODE_DIRECT;
static volatile bool s_hold;       // true の間、映像を止める（カメラには、表示していないバッファに書き込ませる）
static esp_lcd_panel_handle_t s_panel;
static uint8_t *s_fb[2];           // 液晶ドライバのフレームバッファ（2 枚）
static uint8_t *s_cam_buf;         // カメラ専用のバッファ
static volatile int s_front;       // 液晶に表示しているバッファの番号
static int s_csi_idx;              // CSI が書き込んでいるバッファの番号（flip のとき）
static TaskHandle_t s_frame_task;

static volatile int64_t s_csi_end_time, s_dsi_time;
static uint8_t *volatile s_csi_end_buf;
static volatile uint32_t s_csi_frames, s_csi_errors, s_csi_err_bits;
static stat_t s_csi_span, s_dsi_span, s_work, s_flip_wait, s_msync, s_band;

static volatile bool s_flip_mark;  // flip: 次の DSI の 1 画面の開始時に、切り替えまでの時間を記録する
static volatile int64_t s_flip_from;
static volatile bool s_t0_mark;    // loop: 次の DSI の 1 画面の開始時刻を s_t0 に入れる
static volatile int64_t s_t0;

#define PHASE_N 96
static int32_t s_phase[PHASE_N];
static volatile uint32_t s_phase_n = PHASE_N;

#define BANDS 12
#define REC_N 32
typedef struct {
    int64_t t_end;
    uint16_t band[BANDS];  // 帯ごとの緑の平均（0〜63）の 256 倍
    uint8_t gmax;          // サンプリングした画素の緑の最大値（63 なら飽和）
    uint32_t nsat;         // 緑が SAT_LEVEL 以上の画素数（サンプリングは 1 画素おき）
} rec_t;
#define SAT_LEVEL 56
#define STRIPE_H 40
static rec_t s_rec[REC_N];
static volatile uint32_t s_rec_w;

/* ---------- 液晶 ---------- */

static bool on_dsi_frame(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata, void *ctx)
{
    int64_t t = esp_timer_get_time();
    if (s_dsi_time != 0) {
        stat_add(&s_dsi_span, (int32_t)(t - s_dsi_time));
    }
    s_dsi_time = t;
    if (s_flip_mark) {
        stat_add(&s_flip_wait, (int32_t)(t - s_flip_from));
        s_flip_mark = false;
    }
    if (s_t0_mark) {
        s_t0 = t;
        s_t0_mark = false;
    }
    return false;
}

static void lcd_init(void)
{
    gpio_config_t bl = {.pin_bit_mask = 1ULL << PIN_LCD_BL, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&bl));
    gpio_set_level(PIN_LCD_BL, 0);

    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = {.chan_id = 3, .voltage_mv = 2500};
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_cfg, &ldo));

    esp_lcd_dsi_bus_handle_t bus = NULL;
    esp_lcd_dsi_bus_config_t bus_cfg = {.bus_id = 0, .num_data_lanes = 2, .lane_bit_rate_mbps = 1000};
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bus_cfg, &bus));

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_dbi_io_config_t dbi_cfg = EK79007_PANEL_IO_DBI_CONFIG();
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_dbi(bus, &dbi_cfg, &io));

    // フレームバッファを 2 枚、ドライバに確保させる
    esp_lcd_dpi_panel_config_t dpi_cfg = EK79007_1024_600_PANEL_60HZ_CONFIG_CF(LCD_COLOR_FMT_RGB565);
    dpi_cfg.num_fbs = 2;
    ek79007_vendor_config_t vendor = {.mipi_config = {.dsi_bus = bus, .dpi_config = &dpi_cfg}};
    esp_lcd_panel_dev_config_t dev_cfg = {
        .reset_gpio_num = PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = &vendor,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ek79007(io, &dev_cfg, &s_panel));

    void *fb0 = NULL, *fb1 = NULL;
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_get_frame_buffer(s_panel, 2, &fb0, &fb1));
    s_fb[0] = fb0;
    s_fb[1] = fb1;

    esp_lcd_dpi_panel_event_callbacks_t cbs = {.on_frame_buf_complete = on_dsi_frame};
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_register_event_callbacks(s_panel, &cbs, NULL));
}

// 液晶に表示するバッファを選ぶ。フレームバッファそのものを渡すと、ドライバはコピーせずに、次の 1 画面からそのバッファを表示する
static void show(int idx)
{
    ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(s_panel, 0, 0, W, H, s_fb[idx]));
    s_front = idx;
}

/* ---------- カメラセンサ ---------- */

static esp_cam_sensor_device_t *sensor_detect(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_CAM_SDA,
        .scl_io_num = PIN_CAM_SCL,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t i2c = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c));

    esp_cam_sensor_config_t cam_cfg = {.reset_pin = -1, .pwdn_pin = -1, .xclk_pin = -1};
    for (esp_cam_sensor_detect_fn_t *p = &__esp_cam_sensor_detect_fn_array_start; p < &__esp_cam_sensor_detect_fn_array_end; p++) {
        if (p->port != ESP_CAM_SENSOR_MIPI_CSI) {
            continue;
        }
        sccb_i2c_config_t sccb_cfg = {
            .scl_speed_hz = 100 * 1000,
            .device_address = p->sccb_addr,
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        };
        ESP_ERROR_CHECK(sccb_new_i2c_io(i2c, &sccb_cfg, &cam_cfg.sccb_handle));
        cam_cfg.sensor_port = p->port;
        esp_cam_sensor_device_t *cam = p->detect(&cam_cfg);
        if (cam != NULL) {
            printf("sensor: %s  addr=0x%02x  pid=0x%04x\n", esp_cam_sensor_get_name(cam), p->sccb_addr, cam->id.pid);
            return cam;
        }
        ESP_ERROR_CHECK(esp_sccb_del_i2c_io(cam_cfg.sccb_handle));
    }
    return NULL;
}

static const esp_cam_sensor_format_t *sensor_start(esp_cam_sensor_device_t *cam, const char *name)
{
    esp_cam_sensor_format_array_t arr = {0};
    ESP_ERROR_CHECK(esp_cam_sensor_query_format(cam, &arr));
    const esp_cam_sensor_format_t *use = NULL;
    for (uint32_t i = 0; i < arr.count; i++) {
        if (strcmp(arr.format_array[i].name, name) == 0) {
            use = &arr.format_array[i];
        }
    }
    if (use == NULL) {
        return NULL;
    }
    ESP_ERROR_CHECK(esp_cam_sensor_set_format(cam, use));
    int on = 1;
    ESP_ERROR_CHECK(esp_cam_sensor_ioctl(cam, ESP_CAM_SENSOR_IOC_S_STREAM, &on));
    return use;
}

/* ---------- CSI と ISP ---------- */

static esp_cam_ctlr_handle_t s_csi;
static isp_proc_handle_t s_isp;
static uint32_t s_gain_r = 256, s_gain_b = 256;

// 次のフレームをどこに書き込むかを、CSI ドライバが問い合わせてくる（割り込みの中）
static bool on_get_new_trans(esp_cam_ctlr_handle_t h, esp_cam_ctlr_trans_t *trans, void *ctx)
{
    uint8_t *buf;
    switch (s_mode) {
    case MODE_DIRECT:
        s_csi_idx = s_hold ? 1 - s_front : s_front;
        buf = s_fb[s_csi_idx];
        break;
    case MODE_FLIP:
        s_csi_idx ^= 1;  // 今書き終えたバッファではないほう
        buf = s_fb[s_csi_idx];
        break;
    default:
        buf = s_hold ? s_fb[1 - s_front] : s_cam_buf;
        break;
    }
    trans->buffer = buf;
    trans->buflen = FB_SIZE;
    return false;
}

// 1 フレームの書き込みが完了した（割り込みの中）
static bool on_trans_finished(esp_cam_ctlr_handle_t h, esp_cam_ctlr_trans_t *trans, void *ctx)
{
    int64_t t = esp_timer_get_time();
    if (s_csi_end_time != 0) {
        stat_add(&s_csi_span, (int32_t)(t - s_csi_end_time));
    }
    s_csi_end_time = t;
    s_csi_end_buf = trans->buffer;
    s_csi_frames++;
    if (s_phase_n < PHASE_N) {
        s_phase[s_phase_n++] = (int32_t)(t - s_dsi_time);
    }
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_frame_task, &woken);
    return woken == pdTRUE;
}

static bool on_csi_error(esp_cam_ctlr_handle_t h, const esp_cam_ctlr_error_event_data_t *edata, void *ctx)
{
    s_csi_errors++;
    s_csi_err_bits |= edata->csi_host_err_evts;
    return false;
}

static void csi_isp_init(void)
{
    esp_cam_ctlr_csi_config_t csi_cfg = {
        .ctlr_id = 0,
        .h_res = W,
        .v_res = H,
        .data_lane_num = 2,
        .lane_bit_rate_mbps = CSI_LANE_MBPS,
        .input_data_color_type = CAM_CTLR_COLOR_RGB565,
        .output_data_color_type = CAM_CTLR_COLOR_RGB565,
        .queue_items = 1,
        .bk_buffer_dis = 1,  // 予備のバッファ（1 フレーム分）をドライバに確保させない
    };
    ESP_ERROR_CHECK(esp_cam_new_csi_ctlr(&csi_cfg, &s_csi));
    esp_cam_ctlr_evt_cbs_t cbs = {
        .on_get_new_trans = on_get_new_trans,
        .on_trans_finished = on_trans_finished,
        .on_error = on_csi_error,
    };
    ESP_ERROR_CHECK(esp_cam_ctlr_register_event_callbacks(s_csi, &cbs, NULL));
    ESP_ERROR_CHECK(esp_cam_ctlr_enable(s_csi));

    esp_isp_processor_cfg_t isp_cfg = {
        .clk_hz = 80 * 1000 * 1000,
        .input_data_source = ISP_INPUT_DATA_SOURCE_CSI,
        .input_data_color_type = ISP_COLOR_RAW8,
        .output_data_color_type = ISP_COLOR_RGB565,
        .h_res = W,
        .v_res = H,
        .bayer_order = COLOR_RAW_ELEMENT_ORDER_BGGR,
    };
    ESP_ERROR_CHECK(esp_isp_new_processor(&isp_cfg, &s_isp));
    ESP_ERROR_CHECK(esp_isp_enable(s_isp));

    // 色ごとのゲイン（ホワイトバランス）。256 が 1 倍
    esp_isp_wbg_config_t wbg_cfg = {0};
    ESP_ERROR_CHECK(esp_isp_wbg_configure(s_isp, &wbg_cfg));
    ESP_ERROR_CHECK(esp_isp_wbg_enable(s_isp));
}

// 画像全体を平均するとグレーになると仮定して、赤と青のゲインを緑に合わせる（csi_dsi と同じ）
static void white_balance_update(const uint8_t *fb)
{
    ESP_ERROR_CHECK(esp_cache_msync((void *)fb, FB_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_M2C));
    const uint16_t *px = (const uint16_t *)fb;
    uint32_t r = 0, g = 0, b = 0;
    for (int y = 0; y < H; y += 8) {
        for (int x = 0; x < W; x += 8) {
            uint16_t v = px[y * W + x];
            r += (v >> 11) << 1;
            g += (v >> 5) & 63;
            b += (v & 31) << 1;
        }
    }
    if (r == 0 || b == 0) {
        return;
    }
    s_gain_r = s_gain_r * g / r;
    s_gain_b = s_gain_b * g / b;
    s_gain_r = s_gain_r < 256 ? 256 : (s_gain_r > 1023 ? 1023 : s_gain_r);
    s_gain_b = s_gain_b < 256 ? 256 : (s_gain_b > 1023 ? 1023 : s_gain_b);
    isp_wbg_gain_t gain = {.gain_r = s_gain_r, .gain_g = 256, .gain_b = s_gain_b};
    ESP_ERROR_CHECK(esp_isp_wbg_set_wb_gain(s_isp, gain));
    printf("  wb: mean r=%.1f g=%.1f b=%.1f -> gain r=%.2f b=%.2f\n", r / 9600.0, g / 9600.0, b / 9600.0, s_gain_r / 256.0, s_gain_b / 256.0);
}

/* ---------- 1 フレームごとの処理（タスク） ---------- */

static void frame_task(void *arg)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t_end = s_csi_end_time;
        uint8_t *buf = s_csi_end_buf;
        switch (s_mode) {
        case MODE_COPY: {
            // カメラ専用のバッファを渡すと、ドライバが CPU でフレームバッファへコピーする
            int64_t t1 = esp_timer_get_time();
            esp_lcd_panel_draw_bitmap(s_panel, 0, 0, W, H, buf);
            stat_add(&s_work, (int32_t)(esp_timer_get_time() - t1));
            break;
        }
        case MODE_FLIP: {
            // フレームバッファそのものを渡すと、コピーせずに、次の 1 画面からそのバッファを表示する
            int64_t t1 = esp_timer_get_time();
            esp_lcd_panel_draw_bitmap(s_panel, 0, 0, W, H, buf);
            stat_add(&s_work, (int32_t)(esp_timer_get_time() - t1));
            s_front = (buf == s_fb[1]) ? 1 : 0;
            s_flip_from = t_end;
            s_flip_mark = true;
            break;
        }
        case MODE_LOOP: {
            if (buf != s_cam_buf) {
                break;
            }
            // DMA が書き込んだメモリを CPU から読む前に、キャッシュに残っている古い内容を破棄する
            int64_t t1 = esp_timer_get_time();
            esp_cache_msync(buf, FB_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
            int64_t t2 = esp_timer_get_time();
            rec_t *r = &s_rec[s_rec_w % REC_N];
            r->t_end = t_end;
            const uint16_t *px = (const uint16_t *)buf;
            uint32_t gmax = 0, nsat = 0;
            for (int b = 0; b < BANDS; b++) {
                uint32_t sum = 0, n = 0;
                for (int y = b * (H / BANDS); y < (b + 1) * (H / BANDS); y += 2) {
                    const uint16_t *row = px + y * W;
                    for (int x = 0; x < W; x += 2) {
                        uint32_t g = (row[x] >> 5) & 63;
                        sum += g;
                        n++;
                        if (g > gmax) {
                            gmax = g;
                        }
                        if (g >= SAT_LEVEL) {
                            nsat++;
                        }
                    }
                }
                r->band[b] = (uint16_t)(sum * 256 / n);
            }
            r->gmax = (uint8_t)gmax;
            r->nsat = nsat;
            s_rec_w++;
            stat_add(&s_msync, (int32_t)(t2 - t1));
            stat_add(&s_band, (int32_t)(esp_timer_get_time() - t2));
            break;
        }
        default:
            break;
        }
    }
}

/* ---------- 画像を 16 進数のテキストで PC に送る ---------- */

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

__attribute__((unused)) static void dump(const char *name, const void *buf, int w, int h, int bpp)
{
    const uint8_t *p = buf;
    size_t len = (size_t)w * h * bpp;
    uint32_t fnv = 2166136261u;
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

/* ---------- 測定 ---------- */

static void stats_reset(void)
{
    memset(&s_csi_span, 0, sizeof(s_csi_span));
    memset(&s_dsi_span, 0, sizeof(s_dsi_span));
    memset(&s_work, 0, sizeof(s_work));
    memset(&s_flip_wait, 0, sizeof(s_flip_wait));
}

static void set_mode(pipe_mode_t m)
{
    s_mode = m;
    vTaskDelay(pdMS_TO_TICKS(300));  // 次のフレームから反映されるので、少し待つ
    stats_reset();
}

static void rec_last(rec_t *out)
{
    uint32_t w;
    do {
        w = s_rec_w;
        *out = s_rec[(w - 1) % REC_N];
    } while (w != s_rec_w);
}

static void print_bands(const char *label, const rec_t *r)
{
    printf("  %-6s", label);
    for (int b = 0; b < BANDS; b++) {
        printf(" %5u", r->band[b]);
    }
    printf("\n");
}

// フレームバッファ 1 を、黒の中に白い帯（row0 以上、row1 未満の行）がある画像にする。フレームバッファ 0 を表示している間に呼ぶ
static void fill_stripe(int row0, int row1)
{
    memset(s_fb[1], 0x00, FB_SIZE);
    memset(s_fb[1] + (size_t)row0 * W * 2, 0xff, (size_t)(row1 - row0) * W * 2);
    ESP_ERROR_CHECK(esp_cache_msync(s_fb[1], FB_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_C2M));
}

// 40 行の白い帯を上から順に表示し、カメラの画像の明るさがもっとも大きく変化する帯の、先頭の行を返す
static int find_stripe(void)
{
    rec_t dark, bright;
    show(0);
    vTaskDelay(pdMS_TO_TICKS(300));
    rec_last(&dark);
    int best_row = 0, best = -1;
    for (int row = 0; row + STRIPE_H <= H; row += STRIPE_H) {
        fill_stripe(row, row + STRIPE_H);
        show(1);
        vTaskDelay(pdMS_TO_TICKS(200));
        rec_last(&bright);
        show(0);
        vTaskDelay(pdMS_TO_TICKS(100));
        int step = 0;
        for (int i = 0; i < BANDS; i++) {
            int d = (int)bright.band[i] - (int)dark.band[i];
            if (d > step) {
                step = d;
            }
        }
        printf(" stripe rows %d..%d: step %d\n", row, row + STRIPE_H - 1, step);
        if (step > best) {
            best = step;
            best_row = row;
        }
    }
    return best_row;
}

// 露光時間とゲインを設定し、黒と白い帯を表示したときの帯ごとの明るさを出力する。
// 白い帯を表示したときに増えた「飽和に近い画素」の数を返す（部屋の照明など、黒のときから明るい部分は数えない）
static unsigned probe(esp_cam_sensor_device_t *cam, uint32_t ex, uint32_t gi)
{
    ESP_ERROR_CHECK(esp_cam_sensor_set_para_value(cam, ESP_CAM_SENSOR_EXPOSURE_VAL, &ex, sizeof(ex)));
    ESP_ERROR_CHECK(esp_cam_sensor_set_para_value(cam, ESP_CAM_SENSOR_GAIN, &gi, sizeof(gi)));
    rec_t dark, bright;
    show(0);
    vTaskDelay(pdMS_TO_TICKS(300));
    rec_last(&dark);
    show(1);
    vTaskDelay(pdMS_TO_TICKS(300));
    rec_last(&bright);
    show(0);
    printf(" probe exposure=%" PRIu32 " lines gain_index=%" PRIu32 " max: black %u white %u, bright pixels: black %" PRIu32 " white %" PRIu32 "\n",
           ex, gi, dark.gmax, bright.gmax, dark.nsat, bright.nsat);
    print_bands("black", &dark);
    print_bands("white", &bright);
    return bright.nsat > dark.nsat ? (unsigned)(bright.nsat - dark.nsat) : 0;
}

// カメラの画像の、行ごとの緑の平均（0〜63）の 16 倍を出力する（白い帯が画像のどの行に写っているかを確認する）
static void print_rows(const char *label)
{
    ESP_ERROR_CHECK(esp_cache_msync(s_cam_buf, FB_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_M2C));
    const uint16_t *px = (const uint16_t *)s_cam_buf;
    printf("R,%s", label);
    for (int y = 0; y < H; y++) {
        uint32_t sum = 0;
        for (int x = 0; x < W; x += 2) {
            sum += (px[y * W + x] >> 5) & 63;
        }
        printf(",%u", (unsigned)(sum * 16 / (W / 2)));
    }
    printf("\n");
}

static void measure_loop(esp_cam_sensor_device_t *cam)
{
    printf("[D] loop\n");
    set_mode(MODE_LOOP);  // カメラはカメラ専用のバッファへ。フレームバッファは 0 = 黒、1 = 黒の中に白い帯
    memset(s_fb[0], 0x00, FB_SIZE);
    ESP_ERROR_CHECK(esp_cache_msync(s_fb[0], FB_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_C2M));
    show(0);
    vTaskDelay(pdMS_TO_TICKS(100));

    uint32_t ex = LOOP_EXPOSURE;
    uint32_t g0 = 0;
    ESP_ERROR_CHECK(esp_cam_sensor_set_para_value(cam, ESP_CAM_SENSOR_EXPOSURE_VAL, &ex, sizeof(ex)));
    ESP_ERROR_CHECK(esp_cam_sensor_set_para_value(cam, ESP_CAM_SENSOR_GAIN, &g0, sizeof(g0)));

    // 白い帯の位置を決める
    int row0 = LOOP_ROW0, row1 = LOOP_ROW1;
    if (row0 < 0) {
        row0 = find_stripe();
        row1 = row0 + STRIPE_H;
    }
    fill_stripe(row0, row1);
    printf(" white rows %d..%d\n", row0, row1 - 1);

    // 白い帯が飽和しない露光時間とゲインを選ぶ。
    // まずゲインを最小にして、飽和しなくなるまで露光時間を半分にする。次に、飽和しない範囲でゲインを上げる
    int gi_use = LOOP_GAIN;
    if (gi_use < 0) {
        while (probe(cam, ex, 0) > 30 && ex > 8) {
            ex = ex / 2 < 8 ? 8 : ex / 2;
        }
        static const uint32_t gains[] = {24, 48, 72, 96, 120, 144, 168, 192};
        gi_use = 0;
        for (size_t i = 0; i < sizeof(gains) / sizeof(gains[0]); i++) {
            if (probe(cam, ex, gains[i]) > 30) {
                break;
            }
            gi_use = (int)gains[i];
        }
    }
    uint32_t gi_set = (uint32_t)gi_use;
    ESP_ERROR_CHECK(esp_cam_sensor_set_para_value(cam, ESP_CAM_SENSOR_EXPOSURE_VAL, &ex, sizeof(ex)));
    ESP_ERROR_CHECK(esp_cam_sensor_set_para_value(cam, ESP_CAM_SENSOR_GAIN, &gi_set, sizeof(gi_set)));
    vTaskDelay(pdMS_TO_TICKS(300));
    stat_print("msync", &s_msync, false);
    stat_print("bands", &s_band, false);

    // 黒のときと白い帯のときの、行ごとの明るさ
    print_rows("black");
    show(1);
    vTaskDelay(pdMS_TO_TICKS(300));
    print_rows("white");
    show(0);
    vTaskDelay(pdMS_TO_TICKS(300));

    // 黒と白い帯を切り替え、切り替えた 1 画面の開始（t0）の前後のフレームを出力する
    printf(" trials exposure=%" PRIu32 " lines gain_index=%d\n", ex, gi_use);
    static rec_t snap[REC_N];
    for (int trial = 0; trial < LOOP_TRIALS; trial++) {
        vTaskDelay(pdMS_TO_TICKS(200 + esp_random() % 100));
        int target = (trial & 1) ? 0 : 1;
        s_t0 = 0;
        show(target);
        int64_t t_call = esp_timer_get_time();
        s_t0_mark = true;
        vTaskDelay(pdMS_TO_TICKS(300));
        uint32_t w;
        do {
            w = s_rec_w;
            memcpy(snap, s_rec, sizeof(snap));
        } while (w != s_rec_w);
        int64_t t0 = s_t0;
        printf("T,%d,%d,%" PRId64 ",%" PRId32 "\n", trial, target, t0, (int32_t)(t0 - t_call));
        for (uint32_t k = 0; k < REC_N; k++) {
            const rec_t *r = &snap[(w + k) % REC_N];  // 古い順
            int64_t dt = r->t_end - t0;
            if (r->t_end == 0 || dt < -80000 || dt > 260000) {
                continue;
            }
            printf("F,%d,%" PRId32, trial, (int32_t)dt);
            for (int i = 0; i < BANDS; i++) {
                printf(",%u", r->band[i]);
            }
            printf("\n");
        }
    }
    show(0);
}

static void run(void *arg)
{
    // J19（USB Serial/JTAG）は、PC がポートを開き直すまでの出力が破棄されるので待つ
    vTaskDelay(pdMS_TO_TICKS(4000));
    usj_driver_start();

    lcd_init();
    s_cam_buf = heap_caps_aligned_calloc(64, 1, FB_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    if (s_cam_buf == NULL) {
        printf("no memory\ndone\n");
        vTaskDelete(NULL);
    }
    printf("buffers: fb0 %p, fb1 %p, cam %p, %u bytes each\n", s_fb[0], s_fb[1], s_cam_buf, (unsigned)FB_SIZE);

    esp_cam_sensor_device_t *cam = sensor_detect();
    if (cam == NULL) {
        printf("sensor: not found\ndone\n");
        vTaskDelete(NULL);
    }
    const esp_cam_sensor_format_t *fmt = sensor_start(cam, CAM_FORMAT);
    if (fmt == NULL) {
        printf("sensor: format not found\ndone\n");
        vTaskDelete(NULL);
    }
    const esp_cam_sensor_isp_info_v1_t *ii = &fmt->isp_info->isp_v1_info;
    printf("sensor: %s, pclk %d Hz, hts %d, vts %d, tline %" PRIu32 " ns, exp_def %" PRIu32 "\n",
           fmt->name, ii->pclk, ii->hts, ii->vts, ii->tline_ns, ii->exp_def);

    xTaskCreatePinnedToCore(frame_task, "frame", 4096, NULL, 10, &s_frame_task, 1);
    csi_isp_init();
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_cam_ctlr_start(s_csi));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    gpio_set_level(PIN_LCD_BL, 1);
    printf("pipeline started, free psram %u bytes\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    vTaskDelay(pdMS_TO_TICKS(1000));

    // A. 直接書き込み
    printf("[A] direct\n");
    set_mode(MODE_DIRECT);
    for (int i = 0; i < 5; i++) {
        white_balance_update(s_fb[0]);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
#if DUMP_FRAME
    // 映像を止めて、フレームバッファの 1 枚を PC に送る
    s_hold = true;
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(esp_cache_msync(s_fb[0], FB_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_M2C));
    dump("direct", s_fb[0], W, H, 2);
    s_hold = false;
    vTaskDelay(pdMS_TO_TICKS(300));
#endif
    s_phase_n = 0;  // カメラの書き込み完了が、DSI の 1 画面の開始から何 µs 後か
    vTaskDelay(pdMS_TO_TICKS(PHASE_N * 34));
    printf("  phase:");
    for (uint32_t i = 0; i < s_phase_n; i += 4) {
        printf(" %" PRId32, s_phase[i]);
    }
    printf("\n");
    stats_reset();
    vTaskDelay(pdMS_TO_TICKS(10000));
    stat_print("csi", &s_csi_span, true);
    stat_print("dsi", &s_dsi_span, true);

    // B. CPU コピー
    printf("[B] copy\n");
    set_mode(MODE_COPY);
    vTaskDelay(pdMS_TO_TICKS(10000));
    stat_print("csi", &s_csi_span, true);
    stat_print("dsi", &s_dsi_span, true);
    stat_print("copy", &s_work, false);

    // C. ダブルバッファ（2 枚を切り替える）
    printf("[C] flip\n");
    set_mode(MODE_FLIP);
    vTaskDelay(pdMS_TO_TICKS(10000));
    stat_print("csi", &s_csi_span, true);
    stat_print("dsi", &s_dsi_span, true);
    stat_print("flip call", &s_work, false);
    stat_print("flip wait", &s_flip_wait, false);

    // D. 液晶 → カメラの時間
    measure_loop(cam);
    printf("csi frames=%" PRIu32 " errors=%" PRIu32 " (bits 0x%" PRIx32 ")\n", s_csi_frames, s_csi_errors, s_csi_err_bits);

    printf("done\n");
    vTaskDelete(NULL);
}

void app_main(void)
{
    xTaskCreatePinnedToCore(run, "run", 8192, NULL, 5, NULL, 0);
}
