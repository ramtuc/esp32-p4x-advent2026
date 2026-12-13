/*
 * TWAI（CAN）の 1 マスタ＋スレーブ（2 台まで）。ESP-IDF v6.0.3 の新しいドライバ esp_twai を使う
 * ESP32-S3（ESPr Developer S3 Type-C）と ESP32-P4（ESP32-P4X-Function-EV-Board）で同じソース
 * 記事の 3 ノードでは、マスタが ESPr、スレーブ 2 が P4X。スレーブ 1 は Arduino UNO Q（../../unoq_can_slave）
 *
 * 役割は menuconfig の「CAN node」で選ぶ:
 *   - マスタ: 100ms ごとに問い合わせ（ID 0x100）を出し、スレーブの返事（0x200〜0x20F）を受けた順に並べる。
 *     問い合わせのすぐ後ろに、ID 0x101 のフレームを続けて送る（既定は 3 つ。下の「返事をそろえる」）
 *   - スレーブ: 問い合わせだけを受け（受け入れフィルタ）、0x200 + スレーブの番号で返事をする
 *   - セルフテスト: トランシーバなしで 1 枚で試す。TX と RX を同じピンにし、自分の送ったフレームを受ける
 *
 * 返事をそろえる:
 *   バス調停は、2 つ以上のノードが「同じビットで」送り始めたときだけ起きる。
 *   バスがあいているときに送信を頼むと、いちばん反応の速いノードが先に送り始めてしまい、調停にならない。
 *   バスが使用中の間に送信を頼まれたノードは、バスがあくのを待ち、あいた所で全員が同時に送り始める。
 *   そこで、マスタは問い合わせ（0x100）に続けて 0x101 をいくつか送ってバスをふさぎ、
 *   スレーブは問い合わせを受けてから決まった時間（問い合わせのデータで配る）だけ待って、0x101 の途中で送信を頼む。
 *   0x101 の数は、いちばん反応の遅いスレーブが送信を頼み終わるまでバスがふさがっているように決める
 *   （250 kbit/s で、0x101 は次のフレームまでの間を入れて 1 つ約 0.45ms。Arduino UNO Q は問い合わせに気づくまで
 *   最大 1.1ms ほどかかったので、3 つにした）。
 *
 * 問い合わせ（0x100、8 バイト）: [0..1] 通し番号、[2] 返事をするスレーブ（ビット 1・2 = スレーブ 1・2）、
 *                                 [3] 印の番号、[4..5] スレーブ 1・2 が返事を頼むまでの待ち時間（10µs 単位）、[6..7] 0
 * 返事（0x200 + スレーブの番号、8 バイト）: [0..1] 通し番号、[2] スレーブの番号、[3..6] 受けた問い合わせの数、
 *                                       [7] 問い合わせを受けてから送信を頼むまでにかかった時間（10µs 単位）
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"

#define POLL_ID        0x100
#define HOLD_ID        0x101
#define REPLY_BASE_ID  0x200
#define SLAVE_MAX      2       /* スレーブの数（番号は 1 から） */
#define HOLD_MAX       4       /* 問い合わせに続けて送る 0x101 の数の上限 */
#define TX_SLOTS       (1 + HOLD_MAX)   /* 送信フレームの置き場所の数（0 = 問い合わせ・返事、1〜 = 0x101） */

typedef struct {
    uint32_t id;
    uint8_t  len;
    uint8_t  data[TWAI_FRAME_MAX_LEN];
    int64_t  t_us;     /* 受けた時刻（esp_timer） */
} rx_msg_t;

typedef struct {
    int64_t t_us;      /* 状態が変わった時刻（esp_timer） */
    uint8_t old_sta;
    uint8_t new_sta;
} state_ev_t;

static QueueHandle_t s_rxq;
static QueueHandle_t s_stq;
static int64_t s_t_recover;

/* エラーの数（割り込みの中で数え、タスクで表示する） */
static volatile uint32_t s_n_arb, s_n_bit, s_n_stuff, s_n_form, s_n_ack, s_n_other;

/* 送信は非同期で、ドライバはフレームをコピーせずポインタで持つ（ESP-IDF の TWAI の説明
   「frame and buffer must remain valid until the transmission is actually complete」）。
   送り終わるまで消えないように、フレームとデータは static に置く */
static twai_frame_t s_tx_frame[TX_SLOTS];
static uint8_t s_tx_buf[TX_SLOTS][TWAI_FRAME_MAX_LEN];
static volatile int64_t s_t_tx_done[TX_SLOTS];   /* 送り終わった時刻（マスタが、返事までの時間の起点に使う） */

#if CONFIG_CAN_NODE_ROLE_MASTER && CONFIG_CAN_SCOPE_GPIO >= 0
/* オシロのトリガ用の合図。スレーブの返事が始まる直前（最後の 0x101 を送り終えたとき）に High にする。
   スレーブの TXD は、問い合わせと 0x101 の ACK でも 1 ビットだけ Low になるので、TXD の立ち下がりではトリガの位置が決まらない */
#define SCOPE_GPIO CONFIG_CAN_SCOPE_GPIO
static volatile int s_scope_slot;
#endif

static const char *state_name(twai_error_state_t s)
{
    static const char *names[] = {"error_active", "error_warning", "error_passive", "bus_off"};
    return (s <= TWAI_ERROR_BUS_OFF) ? names[s] : "?";
}

/* 受けたフレームを割り込みの中で取り出し、キューに入れる */
static bool IRAM_ATTR on_rx_done(twai_node_handle_t node, const twai_rx_done_event_data_t *edata, void *ctx)
{
    rx_msg_t m = {0};
    twai_frame_t f = {.buffer = m.data, .buffer_len = sizeof(m.data)};
    BaseType_t woken = pdFALSE;
    if (twai_node_receive_from_isr(node, &f) == ESP_OK) {
        m.id = f.header.id;
        m.len = twaifd_dlc2len(f.header.dlc);
        m.t_us = esp_timer_get_time();
        xQueueSendFromISR(s_rxq, &m, &woken);
    }
    return woken == pdTRUE;
}

static bool IRAM_ATTR on_tx_done(twai_node_handle_t node, const twai_tx_done_event_data_t *edata, void *ctx)
{
    int64_t now = esp_timer_get_time();
#ifdef SCOPE_GPIO
    if (edata->done_tx_frame == &s_tx_frame[s_scope_slot]) {
        gpio_set_level(SCOPE_GPIO, 1);
    }
#endif
    for (int i = 0; i < TX_SLOTS; i++) {
        if (edata->done_tx_frame == &s_tx_frame[i]) {
            s_t_tx_done[i] = now;
            break;
        }
    }
    return false;
}

/* エラーの状態が変わったとき（error_active → error_warning → error_passive → bus_off）。
   割り込みの中なので、時刻と一緒にキューに入れるだけにする */
static bool IRAM_ATTR on_state_change(twai_node_handle_t node, const twai_state_change_event_data_t *edata, void *ctx)
{
    state_ev_t e = {.t_us = esp_timer_get_time(), .old_sta = edata->old_sta, .new_sta = edata->new_sta};
    BaseType_t woken = pdFALSE;
    xQueueSendFromISR(s_stq, &e, &woken);
    return woken == pdTRUE;
}

/* バスのエラーと、調停に負けたとき（arb_lost）に呼ばれる。種類ごとに数えるだけ。
   調停に負けるのは CAN のふつうの動きだが、ドライバはこれも on_error で知らせ、bus_err_num に数える */
static bool IRAM_ATTR on_error(twai_node_handle_t node, const twai_error_event_data_t *edata, void *ctx)
{
    twai_error_flags_t f = edata->err_flags;
    if (f.arb_lost) {
        s_n_arb = s_n_arb + 1;
    } else if (f.bit_err) {
        s_n_bit = s_n_bit + 1;
    } else if (f.stuff_err) {
        s_n_stuff = s_n_stuff + 1;
    } else if (f.form_err) {
        s_n_form = s_n_form + 1;
    } else if (f.ack_err) {
        s_n_ack = s_n_ack + 1;
    } else {
        s_n_other = s_n_other + 1;
    }
    return false;
}

static twai_node_handle_t start_node(bool self_test)
{
    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = CONFIG_CAN_TX_GPIO,
            /* セルフテストは TX と RX を同じピンにして、出した信号をそのまま受ける */
            .rx = self_test ? CONFIG_CAN_TX_GPIO : CONFIG_CAN_RX_GPIO,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing.bitrate = CONFIG_CAN_BITRATE,
        .fail_retry_cnt = -1,          /* 調停に負けたら、送れるまで送り直す（CAN のふつうの動き） */
        .tx_queue_depth = 8,
        .flags.enable_self_test = self_test,   /* ほかのノードの ACK（受け取りの合図）がなくても送れたことにする */
        .flags.enable_loopback = self_test,    /* 自分が送ったフレームを自分でも受ける */
    };
    twai_node_handle_t node;
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &node));
    return node;
}

static void enable_node(twai_node_handle_t node)
{
    twai_event_callbacks_t cbs = {
        .on_tx_done = on_tx_done,
        .on_rx_done = on_rx_done,
        .on_state_change = on_state_change,
        .on_error = on_error,
    };
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node, &cbs, NULL));
    ESP_ERROR_CHECK(twai_node_enable(node));
}

/* 受け入れフィルタ（ID と mask。mask の 1 のビットだけ比べる）。ノードを有効にする前に設定する */
static void set_filter(twai_node_handle_t node, uint32_t id, uint32_t mask)
{
    twai_mask_filter_config_t f = {
        .id = id,
        .mask = mask,
        .is_ext = false,   /* 標準フォーマット（11 ビットの ID） */
    };
    ESP_ERROR_CHECK(twai_node_config_mask_filter(node, 0, &f));
    printf("filter: id=0x%03" PRIx32 " mask=0x%03" PRIx32 "\n", id, mask);
}

#if !CONFIG_CAN_NODE_ROLE_SELFTEST
/* 前に頼んだ送信がすべて終わっていて、次を頼めるか */
static bool tx_ready(twai_node_handle_t node)
{
    twai_node_status_t st;
    ESP_ERROR_CHECK(twai_node_get_info(node, &st, NULL));
    if (st.state == TWAI_ERROR_BUS_OFF) {
        return false;
    }
    return twai_node_transmit_wait_all_done(node, 0) == ESP_OK;
}
#endif

/* フレームを送信のキューに入れる（すぐ戻る）。slot は static の置き場所の番号 */
static esp_err_t send(twai_node_handle_t node, int slot, uint32_t id, const uint8_t *data, size_t len)
{
    memcpy(s_tx_buf[slot], data, len);
    s_tx_frame[slot] = (twai_frame_t) {
        .header.id = id,
        .header.dlc = len,
        .buffer = s_tx_buf[slot],
        .buffer_len = len,
    };
    s_t_tx_done[slot] = 0;
    esp_err_t err = twai_node_transmit(node, &s_tx_frame[slot], 0);
    if (err != ESP_OK) {
        printf("transmit 0x%03" PRIx32 " failed: %s\n", id, esp_err_to_name(err));
    }
    return err;
}

/* 状態の変化を表示する。バスオフになっていたら twai_node_recover() で戻す */
static void handle_state_events(twai_node_handle_t node)
{
    state_ev_t e;
    while (xQueueReceive(s_stq, &e, 0) == pdTRUE) {
        printf("state: %s -> %s (t=%lld us)\n", state_name(e.old_sta), state_name(e.new_sta), e.t_us);
        if (e.new_sta == TWAI_ERROR_BUS_OFF) {
            /* すぐには戻らない。ESP-IDF の説明では、11 ビット続く劣性（recessive）を 129 回見てから、
               コントローラが自分でバスに戻る */
            s_t_recover = esp_timer_get_time();
            esp_err_t err = twai_node_recover(node);
            printf("bus off -> twai_node_recover() %s (%lld us after bus_off)\n",
                   esp_err_to_name(err), s_t_recover - e.t_us);
        } else if (e.old_sta == TWAI_ERROR_BUS_OFF && e.new_sta == TWAI_ERROR_ACTIVE) {
            printf("recovered: %lld us after twai_node_recover()\n", e.t_us - s_t_recover);
        }
    }
}

static void print_info(twai_node_handle_t node)
{
    twai_node_status_t st;
    twai_node_record_t rec;
    ESP_ERROR_CHECK(twai_node_get_info(node, &st, &rec));
    printf("state=%s TEC=%u REC=%u bus_err=%" PRIu32 "\n",
           state_name(st.state), st.tx_error_count, st.rx_error_count, rec.bus_err_num);
}

/* エラーの数。arb_lost は調停に負けた回数で、エラーではない */
static void print_errors(void)
{
    printf("errors: arb_lost=%" PRIu32 " bit=%" PRIu32 " stuff=%" PRIu32 " form=%" PRIu32
           " ack=%" PRIu32 " other=%" PRIu32 "\n",
           s_n_arb, s_n_bit, s_n_stuff, s_n_form, s_n_ack, s_n_other);
}

#if CONFIG_CAN_NODE_ROLE_MASTER

#define ORDER_KINDS 8

typedef struct {
    uint32_t polls;                 /* 出した問い合わせの数 */
    uint32_t got[SLAVE_MAX + 1];    /* スレーブごとの、受けた返事の数 */
    uint32_t tx_busy;               /* 前の送信が終わっていなくて、問い合わせを出せなかった回数 */
    int      order_key[ORDER_KINDS];/* 返事の順（12 = スレーブ 1→2）と、その回数 */
    uint32_t order_cnt[ORDER_KINDS];
} stats_t;

static volatile bool s_mark_req;

#if CONFIG_CAN_MARK_GPIO >= 0
/* 印のボタン（ESPr は FLASH スイッチ = GPIO0）。押すと、ログに印を付けて集計を区切る */
static void button_task(void *arg)
{
    const gpio_num_t pin = CONFIG_CAN_MARK_GPIO;
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&io);
    int low = 0;
    for (;;) {
        if (gpio_get_level(pin) == 0) {
            if (++low == 2) {          /* 20ms 続けて Low なら「押した」 */
                s_mark_req = true;
            }
        } else {
            low = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
#endif

static void count_order(stats_t *s, int key)
{
    for (int i = 0; i < ORDER_KINDS; i++) {
        if (s->order_cnt[i] == 0 || s->order_key[i] == key) {
            s->order_key[i] = key;
            s->order_cnt[i]++;
            return;
        }
    }
}

static void print_stats(twai_node_handle_t node, const stats_t *s, int mark)
{
    printf("stat mark=%d polls=%" PRIu32, mark, s->polls);
    for (int i = 1; i <= SLAVE_MAX; i++) {
        printf(" slave%d=%" PRIu32, i, s->got[i]);
    }
    printf(" tx_busy=%" PRIu32 " | order", s->tx_busy);
    for (int i = 0; i < ORDER_KINDS && s->order_cnt[i]; i++) {
        printf(" [%d]=%" PRIu32, s->order_key[i], s->order_cnt[i]);
    }
    printf("\n");
    print_info(node);
    print_errors();
}

/* コンソールからの 1 行の指示（測定のとき、PC から設定を変えるため）
   m: 印 / h0〜h4: 続けて送る 0x101 の数（h0 = 送らない）/ e12: 返事をするスレーブ / d2=150: スレーブ 2 の待ち時間（µs）
   p100: 周期（ms）/ v0・v1: 毎回表示しない・する / s: 集計を表示 */
typedef struct {
    int hold;                       /* 問い合わせに続けて送る 0x101 の数（0〜HOLD_MAX） */
    bool verbose;
    bool show;
    uint8_t enable;                 /* ビット 1・2 = スレーブ 1・2 */
    uint8_t delay10[SLAVE_MAX + 1]; /* 10µs 単位 */
    int period_ms;
} master_cfg_t;

static void print_cfg(const master_cfg_t *c)
{
    printf("cfg hold=%d enable=0x%02x delay_us=", c->hold, c->enable);
    for (int i = 1; i <= SLAVE_MAX; i++) {
        printf("%s%d", i > 1 ? "," : "", c->delay10[i] * 10);
    }
    printf(" period_ms=%d verbose=%d\n", c->period_ms, c->verbose);
}

static void do_command(master_cfg_t *c, const char *line)
{
    switch (line[0]) {
    case 'm': s_mark_req = true; return;
    case 's': c->show = true; return;
    case 'h': {
        int v = atoi(line + 1);
        if (v >= 0 && v <= HOLD_MAX) c->hold = v;
        break;
    }
    case 'v': c->verbose = (line[1] == '1'); break;
    case 'p': {
        int v = atoi(line + 1);
        if (v >= 10 && v <= 5000) c->period_ms = v;
        break;
    }
    case 'e':
        c->enable = 0;
        for (const char *p = line + 1; *p; p++) {
            if (*p >= '1' && *p <= '0' + SLAVE_MAX) c->enable |= 1 << (*p - '0');
        }
        break;
    case 'd': {
        int n = line[1] - '0';
        if (n >= 1 && n <= SLAVE_MAX && line[2] == '=') {
            int us = atoi(line + 3);
            if (us >= 0 && us <= 2550) c->delay10[n] = us / 10;
        }
        break;
    }
    default: return;
    }
    print_cfg(c);
}

static void poll_console(master_cfg_t *c)
{
    static char line[24];
    static size_t n;
    char ch;
    /* UART のコンソールは、ドライバを入れていなければ、届いている分だけ読んですぐ戻る */
    while (read(STDIN_FILENO, &ch, 1) == 1) {
        if (ch == '\r' || ch == '\n') {
            line[n] = '\0';
            if (n) do_command(c, line);
            n = 0;
        } else if (n < sizeof(line) - 1) {
            line[n++] = ch;
        }
    }
}

static void run(twai_node_handle_t node)
{
    master_cfg_t c = {
        .hold = CONFIG_CAN_HOLD_FRAMES,
        .enable = (1 << (SLAVE_MAX + 1)) - 2,   /* 全スレーブ */
        .delay10 = {0, CONFIG_CAN_REPLY_DELAY1_US / 10, CONFIG_CAN_REPLY_DELAY2_US / 10},
        .period_ms = CONFIG_CAN_POLL_PERIOD_MS,
    };
    static stats_t st;
    uint16_t seq = 0;
    int mark = 0;

#if CONFIG_CAN_MARK_GPIO >= 0
    xTaskCreate(button_task, "button", 2048, NULL, 5, NULL);
#endif
#ifdef SCOPE_GPIO
    gpio_config_t scope_io = {.pin_bit_mask = 1ULL << SCOPE_GPIO, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&scope_io);
#endif
    print_cfg(&c);

    for (;;) {
        int64_t t_loop = esp_timer_get_time();
        poll_console(&c);
        handle_state_events(node);

        if (s_mark_req) {
            s_mark_req = false;
            printf("--- before mark %d ---\n", mark + 1);
            print_stats(node, &st, mark);
            mark++;
            memset(&st, 0, sizeof(st));
            printf("=== mark %d === (t=%lld us)\n", mark, esp_timer_get_time());
        }

        if (!tx_ready(node)) {
            /* バスオフか、前の問い合わせがまだ送り終わっていない（ACK が返ってこない、など） */
            st.tx_busy++;
        } else {
            rx_msg_t m;
            while (xQueueReceive(s_rxq, &m, 0) == pdTRUE) { }     /* 前の回の残りを捨てる */

#ifdef SCOPE_GPIO
            s_scope_slot = c.hold;      /* 最後に送るフレーム（0x101 を送らないときは問い合わせ） */
            gpio_set_level(SCOPE_GPIO, 0);
#endif
            uint8_t d[8] = {seq & 0xff, seq >> 8, c.enable, mark & 0xff};
            for (int i = 1; i <= SLAVE_MAX; i++) {
                d[3 + i] = c.delay10[i];
            }
            send(node, 0, POLL_ID, d, sizeof(d));
            for (int i = 1; i <= c.hold; i++) {
                /* 続けて送る 0x101。スレーブはフィルタで受けない（ACK だけ返す）。中身に意味はなく、
                   毎回同じ長さになるように同じデータにしてある。送信のキューに並び、前のフレームのすぐ後ろに出ていく */
                static const uint8_t h[8] = {0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55};
                send(node, i, HOLD_ID, h, sizeof(h));
            }
            st.polls++;

            /* 返事を受けた順に並べる（調停に勝った順）。そろうか、30ms たつまで待つ */
            int want = __builtin_popcount(c.enable);
            int n_got = 0, key = 0;
            int who[SLAVE_MAX] = {0};
            int64_t t_rx[SLAVE_MAX] = {0};
            uint8_t req10[SLAVE_MAX] = {0};
            int64_t deadline = esp_timer_get_time() + 30000;
            while (n_got < want) {
                int64_t rest = deadline - esp_timer_get_time();
                if (rest <= 0 || xQueueReceive(s_rxq, &m, pdMS_TO_TICKS(rest / 1000 + 1)) != pdTRUE) {
                    break;
                }
                int n = m.id - REPLY_BASE_ID;
                if (m.len < 8 || (m.data[0] | (m.data[1] << 8)) != seq || n < 1 || n > SLAVE_MAX) {
                    continue;
                }
                st.got[n]++;
                who[n_got] = n;
                t_rx[n_got] = m.t_us;
                req10[n_got] = m.data[7];
                key = key * 10 + n;
                n_got++;
            }
            count_order(&st, key);

            if (c.verbose || seq % 10 == 0) {
                /* 時間の起点: 0x101 を送るときは最後の 0x101 の送り終わり、送らないときは問い合わせの送り終わり */
                int64_t t0 = s_t_tx_done[c.hold];
                printf("poll %u: order", seq);
                for (int i = 0; i < n_got; i++) {
                    printf(" %d(+%lldus,req=%dus)", who[i], t0 ? t_rx[i] - t0 : -1, req10[i] * 10);
                }
                if (n_got == 0) {
                    printf(" none");
                }
                if (c.hold && s_t_tx_done[0] && s_t_tx_done[c.hold]) {
                    printf(" | 0x101 x%d done +%lldus after 0x100", c.hold, s_t_tx_done[c.hold] - s_t_tx_done[0]);
                }
                printf("\n");
            }
        }

        if (c.show || seq % 50 == 49) {
            c.show = false;
            print_stats(node, &st, mark);
        }
        seq++;

        int64_t rest = (int64_t)c.period_ms * 1000 - (esp_timer_get_time() - t_loop);
        if (rest > 0) {
            vTaskDelay(pdMS_TO_TICKS(rest / 1000));
        }
    }
}

#elif CONFIG_CAN_NODE_ROLE_SLAVE

static void run(twai_node_handle_t node)
{
    const int id = CONFIG_CAN_NODE_ID;
    uint32_t polls = 0, replies = 0, tx_busy = 0;
    int mark = 0;
    int64_t t_stat = esp_timer_get_time();
    for (;;) {
        rx_msg_t m;
        bool show = false;
        /* 問い合わせが来なくても 10ms ごとに状態の変化を見る（バスオフになったら、すぐ twai_node_recover() を呼ぶため） */
        if (xQueueReceive(s_rxq, &m, pdMS_TO_TICKS(10)) == pdTRUE && m.id == POLL_ID && m.len >= 8) {
            polls++;
            if (id <= SLAVE_MAX && (m.data[2] & (1 << id))) {
                if (!tx_ready(node)) {
                    tx_busy++;
                } else {
                    /* 問い合わせを受けた時刻（割り込みで取った時刻）から、決まった時間がたつまで待つ。
                       この間にマスタの 0x101 が始まるので、バスが使用中のうちに送信を頼むことになる */
                    int64_t t_req = m.t_us + m.data[3 + id] * 10;
                    while (esp_timer_get_time() < t_req) { }
                    int64_t took = (esp_timer_get_time() - m.t_us) / 10;
                    uint8_t d[8] = {m.data[0], m.data[1], id,
                                    polls & 0xff, (polls >> 8) & 0xff, (polls >> 16) & 0xff, polls >> 24,
                                    took > 255 ? 255 : took};
                    if (send(node, 0, REPLY_BASE_ID + id, d, sizeof(d)) == ESP_OK) {
                        replies++;
                    }
                }
            }
            if (m.data[3] != (mark & 0xff)) {
                mark = m.data[3];
                printf("=== mark %d === (t=%lld us)\n", mark, esp_timer_get_time());
                show = true;
            }
        }
        handle_state_events(node);
        /* 表示は返事を頼んだあと。次の問い合わせ（100ms 後）までに終わる */
        if (show || esp_timer_get_time() - t_stat >= 5000000) {
            t_stat = esp_timer_get_time();
            printf("slave %d: polls=%" PRIu32 " replies=%" PRIu32 " tx_busy=%" PRIu32 "\n", id, polls, replies, tx_busy);
            print_info(node);
            print_errors();
        }
    }
}

#else /* セルフテスト */

static void run(twai_node_handle_t node)
{
    /* マスタと同じフィルタ（0x200〜0x20F だけ受ける）で、いろいろな ID を送って受けたものを見る */
    const uint32_t ids[] = {0x100, 0x201, 0x202, 0x20F, 0x210, 0x305};
    for (int round = 0; round < 2; round++) {
        for (int i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) {
            uint8_t d[2] = {round, i};
            send(node, 0, ids[i], d, sizeof(d));
            /* 置き場所は 1 つなので、送り終わってから次を入れる */
            ESP_ERROR_CHECK(twai_node_transmit_wait_all_done(node, 1000));
        }
        vTaskDelay(pdMS_TO_TICKS(50));
        printf("round %d: sent", round);
        for (int i = 0; i < sizeof(ids) / sizeof(ids[0]); i++) printf(" 0x%03" PRIx32, ids[i]);
        printf("\n         received");
        rx_msg_t m;
        while (xQueueReceive(s_rxq, &m, 0) == pdTRUE) printf(" 0x%03" PRIx32, m.id);
        printf("\n");
    }
    print_info(node);
    print_errors();
    handle_state_events(node);
    printf("self test done\n");
    for (;;) vTaskDelay(portMAX_DELAY);
}

#endif

void app_main(void)
{
    /* USB Serial/JTAG のコンソール（P4 のボード）は、リセットのあと PC がポートを開き直すまでの表示が
       捨てられるので、少し待ってから始める */
    vTaskDelay(pdMS_TO_TICKS(2000));

    s_rxq = xQueueCreate(32, sizeof(rx_msg_t));
    s_stq = xQueueCreate(16, sizeof(state_ev_t));
#if CONFIG_CAN_NODE_ROLE_SELFTEST
    const bool self_test = true;
    printf("\nrole=self test, pin=GPIO%d, %d bit/s\n", CONFIG_CAN_TX_GPIO, CONFIG_CAN_BITRATE);
#else
    const bool self_test = false;
#if CONFIG_CAN_NODE_ROLE_MASTER
    printf("\nrole=master (%s), TX=GPIO%d RX=GPIO%d, %d bit/s\n", CONFIG_IDF_TARGET,
           CONFIG_CAN_TX_GPIO, CONFIG_CAN_RX_GPIO, CONFIG_CAN_BITRATE);
#else
    printf("\nrole=slave %d (%s), TX=GPIO%d RX=GPIO%d, %d bit/s\n", CONFIG_CAN_NODE_ID, CONFIG_IDF_TARGET,
           CONFIG_CAN_TX_GPIO, CONFIG_CAN_RX_GPIO, CONFIG_CAN_BITRATE);
#endif
#endif
    twai_node_handle_t node = start_node(self_test);

#if CONFIG_CAN_NODE_ROLE_SLAVE
    set_filter(node, POLL_ID, 0x7FF);              /* 0x100 だけ */
#else
    set_filter(node, REPLY_BASE_ID, 0x7F0);        /* 0x200〜0x20F */
#endif
    enable_node(node);
    run(node);
}
