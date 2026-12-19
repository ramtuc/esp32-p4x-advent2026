// カメラ（SC2336）→ MIPI CSI → ISP → フレームバッファ → MIPI DSI → 7 インチ液晶
// ESP32-P4X-Function-EV-Board、ESP-IDF v6.0.3
//
// カメラの映像を、液晶ドライバのフレームバッファに DMA で直接書き込む（コピーしない）。
// 5 秒ごとに、カメラのフレーム周期と液晶のリフレッシュ周期を表示する。
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/isp.h"
#include "esp_cache.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_csi.h"
#include "esp_cam_sensor.h"
#include "esp_cam_sensor_detect.h"
#include "esp_lcd_ek79007.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_ldo_regulator.h"
#include "esp_sccb_i2c.h"
#include "esp_sccb_intf.h"
#include "esp_timer.h"

#define W 1024
#define H 600
#define FB_SIZE ((size_t)W * H * 2)  // RGB565 は 1 画素 2 バイト

#define PIN_LCD_RST 27  // 液晶アダプタ基板の RST_LCD
#define PIN_LCD_BL  26  // 液晶アダプタ基板の PWM（バックライト）
#define PIN_CAM_SDA 7   // カメラの設定用の I2C（SCCB）
#define PIN_CAM_SCL 8

#define CAM_FORMAT "MIPI_2lane_24Minput_RAW8_1024x600_30fps"
#define CSI_LANE_MBPS 200

/* ---------- 周期の記録（割り込みの中から呼ぶ） ---------- */

typedef struct {
    int64_t last;
    int64_t sum;
    int32_t min, max;
    uint32_t n;
} span_t;

static inline void span_add(span_t *s, int64_t now)
{
    if (s->last != 0) {
        int32_t d = (int32_t)(now - s->last);
        if (s->n == 0 || d < s->min) {
            s->min = d;
        }
        if (s->n == 0 || d > s->max) {
            s->max = d;
        }
        s->sum += d;
        s->n++;
    }
    s->last = now;
}

static void span_print(const char *name, span_t *s)
{
    span_t c = *s;  // 割り込みと競合するが、目安の表示なのでコピーするだけにする
    s->sum = 0;
    s->n = 0;
    if (c.n == 0) {
        printf("%s: no frame\n", name);
        return;
    }
    double avg = (double)c.sum / c.n;
    printf("%s: n=%" PRIu32 " avg=%.1f us (%.3f Hz) min=%" PRId32 " max=%" PRId32 "\n",
           name, c.n, avg, 1e6 / avg, c.min, c.max);
}

/* ---------- 液晶（MIPI DSI） ---------- */

static esp_lcd_panel_handle_t s_panel;
static uint8_t *s_fb;  // 液晶ドライバが PSRAM に確保したフレームバッファ
static span_t s_dsi_span;

// DSI が 1 画面分を送り終えるたびに呼ばれる（割り込みの中）
static bool on_dsi_frame(esp_lcd_panel_handle_t panel, esp_lcd_dpi_panel_event_data_t *edata, void *ctx)
{
    span_add(&s_dsi_span, esp_timer_get_time());
    return false;
}

static void lcd_init(void)
{
    // バックライトは、映像が出るまで消しておく
    gpio_config_t bl = {.pin_bit_mask = 1ULL << PIN_LCD_BL, .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&bl));
    gpio_set_level(PIN_LCD_BL, 0);

    // MIPI PHY の電源。チップ内蔵の LDO のチャンネル 3（VO3）から 2.5V を出力する。DSI と CSI で共通
    esp_ldo_channel_handle_t ldo = NULL;
    esp_ldo_channel_config_t ldo_cfg = {.chan_id = 3, .voltage_mv = 2500};
    ESP_ERROR_CHECK(esp_ldo_acquire_channel(&ldo_cfg, &ldo));

    // データレーンは 2 本、1 本あたり 1000Mbps
    esp_lcd_dsi_bus_handle_t bus = NULL;
    esp_lcd_dsi_bus_config_t bus_cfg = {.bus_id = 0, .num_data_lanes = 2, .lane_bit_rate_mbps = 1000};
    ESP_ERROR_CHECK(esp_lcd_new_dsi_bus(&bus_cfg, &bus));

    // 液晶コントローラへコマンドを送るための IO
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
    ESP_ERROR_CHECK(esp_lcd_new_panel_ek79007(io, &dev_cfg, &s_panel));

    // フレームバッファのアドレスを取得する。カメラの映像は、ここに直接書き込ませる
    void *fb = NULL;
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_get_frame_buffer(s_panel, 1, &fb));
    s_fb = fb;

    esp_lcd_dpi_panel_event_callbacks_t cbs = {.on_frame_buf_complete = on_dsi_frame};
    ESP_ERROR_CHECK(esp_lcd_dpi_panel_register_event_callbacks(s_panel, &cbs, NULL));
}

/* ---------- カメラセンサ（I2C で設定する） ---------- */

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

    // esp_cam_sensor は、menuconfig で有効にしたセンサごとの検出関数を 1 つの配列にまとめている。
    // 配列を順に試し、I2C のアドレスから応答があり、ID が一致したセンサを使う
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

// 出力フォーマットを名前で選び、センサに映像の出力を開始させる
static bool sensor_start(esp_cam_sensor_device_t *cam, const char *name)
{
    esp_cam_sensor_format_array_t arr = {0};
    ESP_ERROR_CHECK(esp_cam_sensor_query_format(cam, &arr));
    for (uint32_t i = 0; i < arr.count; i++) {
        const esp_cam_sensor_format_t *f = &arr.format_array[i];
        if (strcmp(f->name, name) == 0) {
            ESP_ERROR_CHECK(esp_cam_sensor_set_format(cam, f));
            int on = 1;
            ESP_ERROR_CHECK(esp_cam_sensor_ioctl(cam, ESP_CAM_SENSOR_IOC_S_STREAM, &on));
            printf("sensor: %s\n", f->name);
            return true;
        }
    }
    return false;
}

/* ---------- CSI と ISP ---------- */

static esp_cam_ctlr_handle_t s_csi;
static isp_proc_handle_t s_isp;
static span_t s_csi_span;
static volatile uint32_t s_csi_errors;

// 次のフレームをどこに書き込むかを、CSI ドライバが問い合わせてくる（割り込みの中）。
// 液晶のフレームバッファそのものを返す
static bool on_get_new_trans(esp_cam_ctlr_handle_t h, esp_cam_ctlr_trans_t *trans, void *ctx)
{
    trans->buffer = s_fb;
    trans->buflen = FB_SIZE;
    return false;
}

// 1 フレームの書き込みが完了した（割り込みの中）
static bool on_trans_finished(esp_cam_ctlr_handle_t h, esp_cam_ctlr_trans_t *trans, void *ctx)
{
    span_add(&s_csi_span, esp_timer_get_time());
    return false;
}

static bool on_csi_error(esp_cam_ctlr_handle_t h, const esp_cam_ctlr_error_event_data_t *edata, void *ctx)
{
    s_csi_errors++;
    return false;
}

static void csi_isp_init(void)
{
    // CSI: 2 レーンで受信する。
    // input / output は「ISP を通ったあとの映像を、メモリに書き込む前に変換するか」の指定。
    // ISP が RGB565 に変換するので、両方 RGB565（変換なし）にする。
    // input をセンサのフォーマット（RAW8）にすると、ESP-IDF v6.0.3 では ESP_ERR_NOT_SUPPORTED で止まる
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

    // ISP: センサの RAW8（ベイヤー配列は BGGR）を RGB565 に変換する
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

/* ---------- ホワイトバランス ---------- */

static uint32_t s_gain_r = 256, s_gain_b = 256;

// 画像全体を平均するとグレーになると仮定して、赤と青のゲインを緑に合わせる
static void white_balance_update(void)
{
    // DMA が書き込んだメモリを CPU から読む前に、キャッシュに残っている古い内容を破棄する
    ESP_ERROR_CHECK(esp_cache_msync(s_fb, FB_SIZE, ESP_CACHE_MSYNC_FLAG_DIR_M2C));
    const uint16_t *px = (const uint16_t *)s_fb;
    uint32_t r = 0, g = 0, b = 0;
    for (int y = 0; y < H; y += 8) {
        for (int x = 0; x < W; x += 8) {
            uint16_t v = px[y * W + x];
            r += (v >> 11) << 1;  // 赤と青は 5 ビットなので、緑の 6 ビットにそろえる
            g += (v >> 5) & 63;
            b += (v & 31) << 1;
        }
    }
    if (r == 0 || b == 0) {
        return;
    }
    // 読んだ画像には現在のゲインが掛かっているので、比を掛けて補正する。1〜4 倍に収める
    s_gain_r = s_gain_r * g / r;
    s_gain_b = s_gain_b * g / b;
    s_gain_r = s_gain_r < 256 ? 256 : (s_gain_r > 1023 ? 1023 : s_gain_r);
    s_gain_b = s_gain_b < 256 ? 256 : (s_gain_b > 1023 ? 1023 : s_gain_b);
    isp_wbg_gain_t gain = {.gain_r = s_gain_r, .gain_g = 256, .gain_b = s_gain_b};
    ESP_ERROR_CHECK(esp_isp_wbg_set_wb_gain(s_isp, gain));
}

/* ---------- メイン ---------- */

void app_main(void)
{
    lcd_init();
    printf("lcd: frame buffer %p, %u bytes\n", s_fb, (unsigned)FB_SIZE);

    esp_cam_sensor_device_t *cam = sensor_detect();
    if (cam == NULL) {
        printf("sensor: not found\n");
        return;
    }
    if (!sensor_start(cam, CAM_FORMAT)) {
        printf("sensor: format not found\n");
        return;
    }
    csi_isp_init();

    // 液晶をリセットし、カメラの取り込みを開始してから、液晶を初期化して映像を表示する
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_cam_ctlr_start(s_csi));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    gpio_set_level(PIN_LCD_BL, 1);
    printf("pipeline started\n");

    // ここから先、CPU は映像データを転送しない。1 秒ごとにホワイトバランスを調整し、5 秒ごとに周期を表示するだけ
    for (int sec = 1;; sec++) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        white_balance_update();
        if (sec % 5 == 0) {
            span_print("csi", &s_csi_span);
            span_print("dsi", &s_dsi_span);
            printf("wb gain r=%.2f b=%.2f, csi errors=%" PRIu32 "\n", s_gain_r / 256.0, s_gain_b / 256.0, s_csi_errors);
        }
    }
}
