/*
 * esp32_spi_slave: ESP32-S3 を SPI スレーブ（DMA）にして、SPI マスタ（Raspberry Pi 5 の上の Elixir）と
 * フレームをやり取りする。ESP-IDF v6.0 の spi_slave ドライバを使う。
 *
 * ピン（ESPr Developer S3 Type-C のシルクの番号 = GPIO の番号。menuconfig の "SPI slave link" で変えられる）:
 *   CS = 10、MOSI = 11、SCLK = 12、MISO = 13（SPI2 の IO_MUX のピン）、ハンドシェイク = 14
 *
 * 1 回の転送（CS が Low の間）で、マスタとスレーブがフレームを 1 つずつ同時に送る（全二重）。
 *   - スレーブは、送るフレームを転送の前に用意しておく。だから、ある問い合わせへの返事は「次の転送」で出ていく。
 *   - 用意ができたらハンドシェイクを High にし、転送が終わったら Low に戻す。マスタは High を見てから始める。
 *   - 転送の長さはマスタが決める（4 バイトの倍数、16〜4096 バイト）。スレーブはいつも 4096 バイトまで受ける構えで待つ。
 *
 * フレーム（数値はリトルエンディアン）:
 *   0   magic   0x5A 0xA5
 *   2   type    下の TYPE_*
 *   3   flags   いまは 0
 *   4   seq     送る側の通し番号（16 ビット）
 *   6   ack     相手から最後に正しく受け取ったフレームの seq（まだ無いときは 0xFFFF）
 *   8   len     ペイロードのバイト数
 *   10  rsv     0
 *   12  payload len バイト
 *   12+len  crc32   先頭から payload の終わりまでの CRC-32（zlib や Erlang の :erlang.crc32/1 と同じ計算）
 *   そのあと転送の終わりまでは 0 で埋める
 *
 * このファイルのタスク（リンク）はコア 1 で動く。1 kHz の制御のループ（control.c）はコア 0 で動き、
 * リンクとは control.h の関数だけでやり取りする。
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/spi_slave.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "control.h"

#define LINK_HOST       SPI2_HOST
#define PIN_CS          CONFIG_LINK_PIN_CS
#define PIN_MOSI        CONFIG_LINK_PIN_MOSI
#define PIN_SCLK        CONFIG_LINK_PIN_SCLK
#define PIN_MISO        CONFIG_LINK_PIN_MISO
#define PIN_HANDSHAKE   CONFIG_LINK_PIN_HANDSHAKE

#define FRAME_MAX       4096            /* 1 回の転送の上限（バイト） */
#define HDR_LEN         12
#define CRC_LEN         4
#define PAYLOAD_MAX     (FRAME_MAX - HDR_LEN - CRC_LEN)

#define MAGIC0          0x5A
#define MAGIC1          0xA5
#define ACK_NONE        0xFFFF

/* マスタ → スレーブ */
#define TYPE_NOP        0x00            /* 用事なし（前の問い合わせの返事を受け取るための転送） */
#define TYPE_ECHO       0x01            /* ペイロードをそのまま返してもらう */
#define TYPE_STATUS     0x02            /* スレーブのカウンタを返してもらう */
#define TYPE_FAULT      0x03            /* わざと壊す（下の FAULT_*） */
#define TYPE_SYNC       0x04            /* 状態をそろえ直す（ペイロードの 4 バイトをそのまま返す） */
#define TYPE_CONFIG     0x05            /* 制御の設定（ctl_config_t、20 バイト）。返事は、いま効いている設定 */
#define TYPE_CONTROL    0x06            /* 制御の状態・周期のずれを返してもらう（ペイロード: what、set） */
/* スレーブ → マスタ（問い合わせの type に 0x80 を足したもの） */
#define TYPE_REPLY      0x80
#define TYPE_NAK        0xFF            /* 前の転送で受けたフレームが壊れていた（ペイロード 1 バイト = 理由） */

#define NAK_BAD_LEN     1               /* 転送の長さがフレームとして合わない */
#define NAK_BAD_MAGIC   2
#define NAK_BAD_CRC     3

/* TYPE_FAULT のペイロード: kind（1 バイト）、count（2 バイト）、param（2 バイト） */
#define FAULT_NONE      0
#define FAULT_CORRUPT   1               /* 次の count 個のフレームの 1 ビットを反転して送る */
#define FAULT_STALL     2               /* 次の count 回、用意の前に param ミリ秒待つ（ハンドシェイクが遅れる） */
#define FAULT_RESTART   3               /* 返事を渡したあと esp_restart() で再起動する */

static const char *TAG = "link";
static const char *TAG_CTL = "ctl";

#define EVENT_POLL_MS   10              /* 制御のループの出来事を見に行く間隔 */

typedef struct __attribute__((packed)) {
    uint8_t  magic0;
    uint8_t  magic1;
    uint8_t  type;
    uint8_t  flags;
    uint16_t seq;
    uint16_t ack;
    uint16_t len;
    uint16_t rsv;
} frame_hdr_t;
_Static_assert(sizeof(frame_hdr_t) == HDR_LEN, "frame header must be 12 bytes");

/* TYPE_STATUS への返事のペイロード（28 バイト） */
typedef struct __attribute__((packed)) {
    uint32_t uptime_ms;
    uint32_t trans_total;               /* 起動してからの転送の回数 */
    uint32_t rx_ok;                     /* 正しく受けたフレーム */
    uint32_t rx_bad_crc;
    uint32_t rx_bad_magic;
    uint32_t rx_bad_len;
    uint16_t last_bytes;                /* 直前の転送の長さ（バイト） */
    uint8_t  reset_reason;              /* esp_reset_reason() の値 */
    uint8_t  fault_kind;                /* いま仕掛けてある FAULT_*（無ければ 0） */
} status_payload_t;
_Static_assert(sizeof(status_payload_t) == 28, "status payload must be 28 bytes");

typedef struct __attribute__((packed)) {
    uint8_t  kind;
    uint16_t count;
    uint16_t param;
} fault_payload_t;
_Static_assert(sizeof(fault_payload_t) == 5, "fault payload must be 5 bytes");

static struct {
    uint32_t trans_total;
    uint32_t rx_ok;
    uint32_t rx_bad_crc;
    uint32_t rx_bad_magic;
    uint32_t rx_bad_len;
    uint16_t last_bytes;
} s_stats;

static struct {
    uint8_t  kind;
    uint16_t count;
    uint16_t param;
    bool     hold;                      /* FAULT への返事のフレームは、壊さずに渡す */
} s_fault;

static uint16_t s_tx_seq;               /* 次に送るフレームの seq */
static uint16_t s_ack = ACK_NONE;       /* マスタから最後に正しく受けたフレームの seq */
static size_t   s_tx_dirty;             /* 送信バッファの、0 でない部分の長さ */

/* 送るフレームの用意ができ、マスタの転送を待ち始めたところで呼ばれる（割り込みの中） */
static void post_setup_cb(spi_slave_transaction_t *trans)
{
    gpio_set_level(PIN_HANDSHAKE, 1);
}

/* 転送が終わった（CS が High に戻った）ところで呼ばれる（割り込みの中） */
static void post_trans_cb(spi_slave_transaction_t *trans)
{
    gpio_set_level(PIN_HANDSHAKE, 0);
}

/* 送信バッファにフレームを組み立てる。payload は tx の中（tx + HDR_LEN）を指していてもよい */
static size_t build_frame(uint8_t *tx, uint8_t type, const void *payload, uint16_t len)
{
    frame_hdr_t *h = (frame_hdr_t *)tx;
    h->magic0 = MAGIC0;
    h->magic1 = MAGIC1;
    h->type = type;
    h->flags = 0;
    h->seq = s_tx_seq++;
    h->ack = s_ack;
    h->len = len;
    h->rsv = 0;
    if (len > 0 && payload != tx + HDR_LEN) {
        memmove(tx + HDR_LEN, payload, len);
    }
    uint32_t crc = esp_rom_crc32_le(0, tx, HDR_LEN + len);
    memcpy(tx + HDR_LEN + len, &crc, CRC_LEN);

    size_t used = HDR_LEN + len + CRC_LEN;
    if (used < s_tx_dirty) {
        memset(tx + used, 0, s_tx_dirty - used);    /* 前のフレームの残りを消す */
    }
    s_tx_dirty = used;
    return used;
}

/* 受けた n バイトをフレームとして調べる。正しければ 0、壊れていれば NAK_* を返す */
static uint8_t check_frame(const uint8_t *rx, size_t n)
{
    const frame_hdr_t *h = (const frame_hdr_t *)rx;
    if (n < HDR_LEN + CRC_LEN || (n % 4) != 0) {
        return NAK_BAD_LEN;
    }
    if (h->magic0 != MAGIC0 || h->magic1 != MAGIC1) {
        return NAK_BAD_MAGIC;
    }
    if ((size_t)HDR_LEN + h->len + CRC_LEN > n) {
        return NAK_BAD_LEN;
    }
    uint32_t crc;
    memcpy(&crc, rx + HDR_LEN + h->len, CRC_LEN);
    if (crc != esp_rom_crc32_le(0, rx, HDR_LEN + h->len)) {
        return NAK_BAD_CRC;
    }
    return 0;
}

/* 受けたフレーム（正しいもの）に応じて、次の転送で送る返事を tx に組み立てる */
static void handle_frame(const uint8_t *rx, uint8_t *tx)
{
    const frame_hdr_t *h = (const frame_hdr_t *)rx;
    const uint8_t *payload = rx + HDR_LEN;
    s_ack = h->seq;

    switch (h->type) {
    case TYPE_ECHO:
        build_frame(tx, TYPE_ECHO | TYPE_REPLY, payload, h->len);
        break;

    case TYPE_STATUS: {
        status_payload_t st = {
            .uptime_ms = (uint32_t)(esp_timer_get_time() / 1000),
            .trans_total = s_stats.trans_total,
            .rx_ok = s_stats.rx_ok,
            .rx_bad_crc = s_stats.rx_bad_crc,
            .rx_bad_magic = s_stats.rx_bad_magic,
            .rx_bad_len = s_stats.rx_bad_len,
            .last_bytes = s_stats.last_bytes,
            .reset_reason = (uint8_t)esp_reset_reason(),
            .fault_kind = s_fault.count > 0 ? s_fault.kind : FAULT_NONE,
        };
        build_frame(tx, TYPE_STATUS | TYPE_REPLY, &st, sizeof(st));
        break;
    }

    case TYPE_FAULT:
        if (h->len == sizeof(fault_payload_t)) {
            fault_payload_t f;
            memcpy(&f, payload, sizeof(f));
            s_fault.kind = f.kind;
            s_fault.count = (f.kind == FAULT_RESTART) ? 1 : f.count;
            s_fault.param = f.param;
            s_fault.hold = true;
            ESP_LOGW(TAG, "fault: kind=%u count=%u param=%u", f.kind, s_fault.count, f.param);
        }
        build_frame(tx, TYPE_FAULT | TYPE_REPLY, payload, h->len);
        break;

    case TYPE_SYNC:
        /* 通し番号を 0 から数え直す。仕掛けてあった故障も取り消す */
        s_tx_seq = 0;
        s_fault.count = 0;
        build_frame(tx, TYPE_SYNC | TYPE_REPLY, payload, h->len);
        ESP_LOGI(TAG, "sync (master seq=%u)", h->seq);
        break;

    case TYPE_CONFIG: {
        /* 受け取れない値なら、設定は前のまま。返事には、いま効いている設定を入れる（マスタが見比べる） */
        ctl_config_t cfg;
        if (h->len == sizeof(cfg)) {
            memcpy(&cfg, payload, sizeof(cfg));
            if (!ctl_set_config(&cfg)) {
                ESP_LOGW(TAG, "config rejected (gen=%" PRIu32 ")", cfg.gen);
            }
        }
        ctl_get_config(&cfg);
        build_frame(tx, TYPE_CONFIG | TYPE_REPLY, &cfg, sizeof(cfg));
        break;
    }

    case TYPE_CONTROL: {
        /* 返事のペイロード: what、set、0、0 のあとに中身（最大 40 バイト。64 バイトの転送に収まる） */
        uint8_t body[4 + 40] = {0};
        body[0] = h->len >= 1 ? payload[0] : CTL_Q_STATE;
        body[1] = h->len >= 2 ? (payload[1] & 1) : CTL_SET_LINKED;
        size_t n = ctl_query(body[0], body[1], body + 4);
        build_frame(tx, TYPE_CONTROL | TYPE_REPLY, body, (uint16_t)(4 + n));
        break;
    }

    case TYPE_NOP:
    default:
        build_frame(tx, TYPE_NOP | TYPE_REPLY, NULL, 0);
        break;
    }
}

/* 仕掛けてある故障を、これから送るフレーム（tx）に効かせる */
static void apply_fault(uint8_t *tx)
{
    if (s_fault.count == 0) {
        return;
    }
    if (s_fault.hold) {
        s_fault.hold = false;           /* FAULT への返事そのものは、いつもどおり渡す */
        return;
    }
    s_fault.count--;

    switch (s_fault.kind) {
    case FAULT_CORRUPT:
        tx[HDR_LEN] ^= 0x01;            /* ペイロードの先頭（len が 0 なら CRC の先頭）の 1 ビット */
        break;
    case FAULT_STALL:
        vTaskDelay(pdMS_TO_TICKS(s_fault.param));
        break;
    case FAULT_RESTART:
        ESP_LOGW(TAG, "restart by request");
        vTaskDelay(pdMS_TO_TICKS(20));  /* 上の 1 行が UART から出きるのを待つ */
        esp_restart();
        break;
    default:
        s_fault.count = 0;
        break;
    }
}

static void link_task(void *arg)
{
    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = PIN_MISO,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = FRAME_MAX,
    };
    spi_slave_interface_config_t slvcfg = {
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .flags = 0,
        .post_setup_cb = post_setup_cb,
        .post_trans_cb = post_trans_cb,
    };
    /* 出力だが、入力も有効にしておく（ピンのレベルを gpio_get_level() で読み返してログに出すため） */
    gpio_config_t hs_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pin_bit_mask = BIT64(PIN_HANDSHAKE),
    };
    gpio_config(&hs_conf);
    gpio_set_level(PIN_HANDSHAKE, 0);

    /* マスタがつながっていない・まだ起動していない間、CS を High（選ばれていない）にしておく */
    gpio_set_pull_mode(PIN_CS, GPIO_PULLUP_ONLY);

    /* SPI の割り込みは、この関数を呼んだコア（このタスクのコア）で動く */
    ESP_ERROR_CHECK(spi_slave_initialize(LINK_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO));

    /* DMA で使うバッファは、DMA が届くメモリに、4 バイト境界で取る */
    uint8_t *tx = spi_bus_dma_memory_alloc(LINK_HOST, FRAME_MAX, 0);
    uint8_t *rx = spi_bus_dma_memory_alloc(LINK_HOST, FRAME_MAX, 0);
    assert(tx && rx);
    memset(tx, 0, FRAME_MAX);

    /* 最初の転送で送るフレーム（まだ何も受けていないので ack は 0xFFFF） */
    build_frame(tx, TYPE_NOP | TYPE_REPLY, NULL, 0);

    while (1) {
        apply_fault(tx);

        spi_slave_transaction_t t = {
            .length = FRAME_MAX * 8,    /* ここまで受けられる、という上限。実際の長さはマスタが決める */
            .tx_buffer = tx,
            .rx_buffer = rx,
        };
        /* マスタが転送を終えるまで戻ってこない。待っている間、ハンドシェイクは High */
        esp_err_t err = spi_slave_transmit(LINK_HOST, &t, portMAX_DELAY);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "spi_slave_transmit: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        size_t n = t.trans_len / 8;     /* 実際にやり取りしたバイト数 */
        s_stats.trans_total++;
        s_stats.last_bytes = (uint16_t)n;

        uint8_t bad = (t.trans_len % 8) ? NAK_BAD_LEN : check_frame(rx, n);
        if (bad == 0) {
            s_stats.rx_ok++;
            ctl_link_kick();            /* 制御のループに「マスタは生きている」と知らせる */
            handle_frame(rx, tx);
        } else {
            if (bad == NAK_BAD_CRC) {
                s_stats.rx_bad_crc++;
            } else if (bad == NAK_BAD_MAGIC) {
                s_stats.rx_bad_magic++;
            } else {
                s_stats.rx_bad_len++;
            }
            /* 壊れていたことを次の転送で知らせる。ack は、最後に正しく受けた seq のまま */
            build_frame(tx, TYPE_NAK, &bad, 1);
        }
    }
}

static void print_control_events(void)
{
    ctl_event_t ev;
    while (ctl_pop_event(&ev)) {
        switch (ev.kind) {
        case CTL_EV_LINK_LOST:
            ESP_LOGW(TAG_CTL, "link lost -> failsafe (output 0)");
            break;
        case CTL_EV_LINK_BACK:
            ESP_LOGI(TAG_CTL, "link back (still failsafe, waiting for a config)");
            break;
        case CTL_EV_CONFIG:
            ESP_LOGI(TAG_CTL, "config gen=%" PRIu32 " -> running", ev.gen);
            break;
        default:
            break;
        }
    }
}

/* 制御の状態と、周期のずれの集計（リンクがある間・失っている間の 2 組）を表示する */
static void print_control_stats(void)
{
    static const char *const names[2] = {"linked", "lost"};
    ctl_state_t st;
    ctl_query(CTL_Q_STATE, 0, (uint8_t *)&st);
    ESP_LOGI(TAG_CTL, "gen=%" PRIu32 " failsafe=%d link=%d y=%d u=%d (x1000) loops=%" PRIu32 " overruns=%" PRIu32,
             st.config.gen, (st.flags & CTL_FLAG_FAILSAFE) != 0, (st.flags & CTL_FLAG_LINK) != 0,
             (int)(st.y * 1000.0f), (int)(st.u * 1000.0f), st.loops, st.overruns);

    for (int set = 0; set < 2; set++) {
        ctl_timing_t t;
        ctl_query(CTL_Q_TIMING, (uint8_t)set, (uint8_t *)&t);
        if (t.count == 0) {
            continue;
        }
        uint32_t dev = (uint32_t)((uint64_t)t.dev_sum_us * 100 / t.count);
        uint32_t lat = (uint32_t)((uint64_t)t.latency_sum_us * 100 / t.count);
        ESP_LOGI(TAG_CTL, "%s: n=%" PRIu32 " period %u..%u us, mean |dev| %" PRIu32 ".%02" PRIu32
                 " us, wake latency mean %" PRIu32 ".%02" PRIu32 " max %u us",
                 names[set], t.count, t.period_min_us, t.period_max_us,
                 dev / 100, dev % 100, lat / 100, lat % 100, t.latency_max_us);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "SPI slave link: CS=%d MOSI=%d SCLK=%d MISO=%d HS=%d, reset reason=%d",
             PIN_CS, PIN_MOSI, PIN_SCLK, PIN_MISO, PIN_HANDSHAKE, (int)esp_reset_reason());

    /* 1 kHz の制御のループはコア 0（タイマの割り込みもコア 0） */
    ctl_start();
    ESP_LOGI(TAG_CTL, "1 kHz control loop on core 0, output 0 until the first config");

    /* 転送はコア 1 のタスクで回す（SPI の割り込みもコア 1 になる）。表示はコア 0 のこのタスク */
    xTaskCreatePinnedToCore(link_task, "link", 4096, NULL, 10, NULL, 1);

    /* 最初のフレームの用意ができていれば、ハンドシェイクは High になっている */
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "waiting for the master: handshake=%d", gpio_get_level(PIN_HANDSHAKE));

    uint32_t last_total = 0;
    uint32_t waited_ms = 0;
    uint32_t ctl_waited_ms = 0;
    while (1) {
        /* 制御のループの中で起きた出来事を表示する（ループの中では表示しない） */
        vTaskDelay(pdMS_TO_TICKS(EVENT_POLL_MS));
        print_control_events();

        ctl_waited_ms += EVENT_POLL_MS;
        if (ctl_waited_ms >= CONFIG_CTL_STATS_PERIOD_MS) {
            ctl_waited_ms = 0;
            print_control_stats();
        }

        waited_ms += EVENT_POLL_MS;
        if (waited_ms < CONFIG_LINK_STATS_PERIOD_MS) {
            continue;
        }
        waited_ms = 0;
        if (s_stats.trans_total != last_total) {
            last_total = s_stats.trans_total;
            ESP_LOGI(TAG, "trans=%" PRIu32 " ok=%" PRIu32 " bad_crc=%" PRIu32 " bad_magic=%" PRIu32
                     " bad_len=%" PRIu32 " last=%u bytes",
                     s_stats.trans_total, s_stats.rx_ok, s_stats.rx_bad_crc, s_stats.rx_bad_magic,
                     s_stats.rx_bad_len, s_stats.last_bytes);
        }
    }
}
