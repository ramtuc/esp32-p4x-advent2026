/*
 * control: 1 kHz で回る制御のループ（コア 0）。
 *
 *   GPTimer（1 µs 刻み、1000 カウントで自動リロード）のアラームの割り込み
 *     → 制御のタスクを起こす（タスクの通知）
 *     → タスクが、模擬のプラント（1 次遅れ）と PI 制御を 1 回ぶん計算する
 *
 * 計算は、割り込みの中ではなくタスクでする（ESP-IDF の既定では、割り込みの中で float を使えない）。
 *
 * ループは、動くたびに自分の周期を測る:
 *   - 間隔: esp_timer_get_time() の、前の回との差（1000 µs が理想）
 *   - 遅れ: タイマのカウンタの値。アラームで 0 に戻るので、読んだ値が「アラームからいままで」の µs
 * どちらも ESP32 が自分のタイマで測った値。
 *
 * マスタから正しいフレームが failsafe_ms のあいだ届かなければ、リンク断とみなして、操作量を 0 に倒す
 * （フェイルセーフ）。ループは止めない。リンクが戻っても、設定がもう一度届くまでは 0 のまま。
 */
#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "control.h"

#define CTL_CORE            0
#define CTL_PRIORITY        20          /* SPI のリンクのタスク（10）より上 */
#define PIN_TICK            CONFIG_CTL_PIN_TICK
#define U_LIMIT             100.0f      /* 操作量の上限・下限 */
#define EVENT_QUEUE_LEN     16

/* 度数の表の区分の境目（µs）: 0、1、2〜4、5〜9、10〜19、20〜49、50〜99、100〜199、200〜499、500〜 */
static DRAM_ATTR const uint16_t s_edges[CTL_HIST_BINS - 1] = {1, 2, 5, 10, 20, 50, 100, 200, 500};

typedef struct {
    ctl_timing_t sum;
    uint32_t dev_hist[CTL_HIST_BINS];
    uint32_t lat_hist[CTL_HIST_BINS];
} timing_set_t;

static TaskHandle_t s_task;
static gptimer_handle_t s_timer;

/* 制御のタスク（コア 0）とリンクのタスク（コア 1）の両方が触る物は、このスピンロックで守る */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static ctl_config_t s_config = {
    .gen = 0, .target = 0.0f, .kp = 0.0f, .ki = 0.0f, .tau_ms = 200, .failsafe_ms = 300,
};
static float s_alpha = 1.0f / 200.0f;   /* 1 / tau_ms（ループの中で割り算をしないため、先に計算しておく） */
static float s_ki_dt;                   /* ki × 周期（秒） */
static uint32_t s_config_seq;           /* 設定が書きかわるたびに増える */
static ctl_state_t s_state;
static timing_set_t s_timing[2];
static ctl_event_t s_events[EVENT_QUEUE_LEN];
static uint32_t s_ev_head, s_ev_tail;

/* リンクのタスクが、正しいフレームを受けるたびに増やす（32 ビットの書き込み 1 回なので、ロックは要らない） */
static volatile uint32_t s_kick;

void ctl_link_kick(void)
{
    s_kick = s_kick + 1;
}

bool ctl_set_config(const ctl_config_t *cfg)
{
    if (cfg->gen == 0 || cfg->tau_ms == 0 || cfg->failsafe_ms < 10 ||
        !isfinite(cfg->target) || !isfinite(cfg->kp) || !isfinite(cfg->ki)) {
        return false;
    }
    float alpha = 1.0f / (float)cfg->tau_ms;
    float ki_dt = cfg->ki * (CTL_PERIOD_US / 1e6f);

    portENTER_CRITICAL(&s_mux);
    s_config = *cfg;
    s_alpha = alpha;
    s_ki_dt = ki_dt;
    s_config_seq++;
    portEXIT_CRITICAL(&s_mux);
    return true;
}

void ctl_get_config(ctl_config_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_config;
    portEXIT_CRITICAL(&s_mux);
}

size_t ctl_query(uint8_t what, uint8_t set, uint8_t *out)
{
    size_t n = 0;
    set &= 1;

    portENTER_CRITICAL(&s_mux);
    switch (what) {
    case CTL_Q_STATE:
        n = sizeof(s_state);
        memcpy(out, &s_state, n);
        break;
    case CTL_Q_TIMING:
        n = sizeof(s_timing[set].sum);
        memcpy(out, &s_timing[set].sum, n);
        break;
    case CTL_Q_DEV_HIST:
        n = sizeof(s_timing[set].dev_hist);
        memcpy(out, s_timing[set].dev_hist, n);
        break;
    case CTL_Q_LAT_HIST:
        n = sizeof(s_timing[set].lat_hist);
        memcpy(out, s_timing[set].lat_hist, n);
        break;
    case CTL_Q_RESET:
        memset(s_timing, 0, sizeof(s_timing));
        break;
    default:
        break;
    }
    portEXIT_CRITICAL(&s_mux);
    return n;
}

bool ctl_pop_event(ctl_event_t *ev)
{
    bool got = false;

    portENTER_CRITICAL(&s_mux);
    if (s_ev_tail != s_ev_head) {
        *ev = s_events[s_ev_tail % EVENT_QUEUE_LEN];
        s_ev_tail++;
        got = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return got;
}

/* タイマのアラームの割り込み（コア 0）。制御のタスクを起こすだけ */
static bool IRAM_ATTR on_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *arg)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &woken);
    return woken == pdTRUE;
}

static inline int IRAM_ATTR bin_of(uint32_t us)
{
    int i = 0;
    while (i < CTL_HIST_BINS - 1 && us >= s_edges[i]) {
        i++;
    }
    return i;
}

static inline uint16_t IRAM_ATTR sat16(uint32_t v)
{
    return v > 0xFFFF ? 0xFFFF : (uint16_t)v;
}

static inline float IRAM_ATTR clampf(float v, float limit)
{
    if (v > limit) {
        return limit;
    }
    if (v < -limit) {
        return -limit;
    }
    return v;
}

/* s_mux を取ってから呼ぶ */
static inline void IRAM_ATTR push_event(ctl_event_kind_t kind, int64_t now_us, uint32_t gen)
{
    ctl_event_t *ev = &s_events[s_ev_head % EVENT_QUEUE_LEN];
    ev->kind = kind;
    ev->time_ms = (uint32_t)(now_us / 1000);
    ev->gen = gen;
    s_ev_head++;
    if (s_ev_head - s_ev_tail > EVENT_QUEUE_LEN) {
        s_ev_tail = s_ev_head - EVENT_QUEUE_LEN;    /* あふれたら、古い物から捨てる */
    }
}

/* 1 kHz のループ。フラッシュのキャッシュの具合で待たされないように、内蔵 RAM に置く */
static void IRAM_ATTR control_loop(void)
{
    float y = 0.0f;                     /* プラントの出力 */
    float u = 0.0f;                     /* 操作量 */
    float integ = 0.0f;                 /* PI の積分の項 */
    bool failsafe = true;               /* 設定をもらうまでは、操作量 0 */
    bool link = false;
    uint32_t idle = UINT32_MAX;         /* 正しいフレームが届かないまま回ったループの回数 */
    uint32_t last_kick = s_kick;
    uint32_t seen_seq = 0;
    uint32_t loops = 0, overruns = 0;
    uint16_t failsafe_count = 0;
    int64_t prev = 0;

    while (1) {
        /* タイマのアラームを待つ。戻り値は、待っている間にたまっていたアラームの数 */
        uint32_t alarms = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (PIN_TICK >= 0) {
            gpio_set_level(PIN_TICK, loops & 1);    /* オシロで見れば 500 Hz の方形波 */
        }
        unsigned long long latency = 0;
        gptimer_get_raw_count(s_timer, &latency);
        int64_t now = esp_timer_get_time();
        overruns += alarms - 1;

        /* 設定を写す */
        portENTER_CRITICAL(&s_mux);
        ctl_config_t cfg = s_config;
        float alpha = s_alpha;
        float ki_dt = s_ki_dt;
        uint32_t seq = s_config_seq;
        portEXIT_CRITICAL(&s_mux);

        /* リンクの見張り。時間は、このループの回数で数える（1 回 = 1 ms） */
        uint32_t kick = s_kick;
        if (kick != last_kick) {
            last_kick = kick;
            idle = 0;
        } else if (idle != UINT32_MAX) {
            idle++;
        }
        bool link_now = idle < cfg.failsafe_ms;
        bool lost = link && !link_now;
        bool back = !link && link_now;
        bool configured = seq != seen_seq;
        link = link_now;
        seen_seq = seq;

        if (lost) {
            failsafe = true;
            failsafe_count++;
        }
        if (configured) {
            failsafe = false;           /* 設定が届いた = マスタが面倒を見られる状態に戻った */
        }

        /* PI 制御と、模擬のプラント（1 次遅れ） */
        if (failsafe) {
            u = 0.0f;
            integ = 0.0f;
        } else {
            float e = cfg.target - y;
            integ = clampf(integ + ki_dt * e, U_LIMIT);
            u = clampf(cfg.kp * e + integ, U_LIMIT);
        }
        y += alpha * (u - y);

        /* 状態と、周期のずれの集計を書く */
        uint32_t period = (uint32_t)(now - prev);
        uint32_t dev = period > CTL_PERIOD_US ? period - CTL_PERIOD_US : CTL_PERIOD_US - period;
        uint32_t lat = (uint32_t)latency;
        timing_set_t *t = &s_timing[link ? CTL_SET_LINKED : CTL_SET_LOST];
        loops++;

        portENTER_CRITICAL(&s_mux);
        s_state.config = cfg;
        s_state.flags = (failsafe ? CTL_FLAG_FAILSAFE : 0) | (link ? CTL_FLAG_LINK : 0);
        s_state.failsafe_count = failsafe_count;
        s_state.y = y;
        s_state.u = u;
        s_state.loops = loops;
        s_state.overruns = overruns;
        if (prev != 0) {
            if (t->sum.count == 0 || period < t->sum.period_min_us) {
                t->sum.period_min_us = sat16(period);
            }
            if (period > t->sum.period_max_us) {
                t->sum.period_max_us = sat16(period);
            }
            if (lat > t->sum.latency_max_us) {
                t->sum.latency_max_us = sat16(lat);
            }
            t->sum.count++;
            t->sum.dev_sum_us += dev;
            t->sum.latency_sum_us += lat;
            t->dev_hist[bin_of(dev)]++;
            t->lat_hist[bin_of(lat)]++;
        }
        if (lost) {
            push_event(CTL_EV_LINK_LOST, now, cfg.gen);
        }
        if (back) {
            push_event(CTL_EV_LINK_BACK, now, cfg.gen);
        }
        if (configured) {
            push_event(CTL_EV_CONFIG, now, cfg.gen);
        }
        portEXIT_CRITICAL(&s_mux);

        prev = now;
    }
}

static void control_task(void *arg)
{
    s_task = xTaskGetCurrentTaskHandle();

    if (PIN_TICK >= 0) {
        gpio_config_t tick_conf = {
            .intr_type = GPIO_INTR_DISABLE,
            .mode = GPIO_MODE_OUTPUT,
            .pin_bit_mask = BIT64(PIN_TICK),
        };
        gpio_config(&tick_conf);
    }

    /* タイマの割り込みは、gptimer_register_event_callbacks() を呼んだコア（このタスクのコア 0）に置かれる */
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,       /* 1 カウント = 1 µs */
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &s_timer));

    gptimer_event_callbacks_t cbs = {
        .on_alarm = on_alarm,
    };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(s_timer, &cbs, NULL));

    gptimer_alarm_config_t alarm_config = {
        .alarm_count = CTL_PERIOD_US,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(s_timer, &alarm_config));
    ESP_ERROR_CHECK(gptimer_enable(s_timer));
    ESP_ERROR_CHECK(gptimer_start(s_timer));

    control_loop();
}

void ctl_start(void)
{
    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL, CTL_PRIORITY, &s_task, CTL_CORE);
}
