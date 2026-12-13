/*
 * control: 1 kHz で回る制御のループ（コア 0）。SPI のリンク（コア 1）とは、下の関数だけでやり取りする。
 *
 * 制御の相手は、ESP32 の中の模擬のプラント（1 次遅れ）。PI 制御で、目標値に追従させる。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CTL_PERIOD_US       1000        /* ループの周期 */
#define CTL_HIST_BINS       10          /* 度数の表の区分の数 */

/* 設定。マスタから TYPE_CONFIG で届く 20 バイトと同じ並び */
typedef struct __attribute__((packed)) {
    uint32_t gen;                       /* 設定の世代。マスタが付ける通し番号（0 = まだ設定をもらっていない） */
    float    target;                    /* 目標値 */
    float    kp;                        /* 比例ゲイン */
    float    ki;                        /* 積分ゲイン（1/秒） */
    uint16_t tau_ms;                    /* 模擬のプラント（1 次遅れ）の時定数 */
    uint16_t failsafe_ms;               /* 正しいフレームがこの時間来なければ、リンク断とみなす */
} ctl_config_t;
_Static_assert(sizeof(ctl_config_t) == 20, "config must be 20 bytes");

#define CTL_FLAG_FAILSAFE   0x01        /* 操作量を 0 に倒している（設定が届くまで続く） */
#define CTL_FLAG_LINK       0x02        /* マスタから正しいフレームが届いている */

/* 制御の状態（40 バイト） */
typedef struct __attribute__((packed)) {
    ctl_config_t config;                /* いま効いている設定 */
    uint8_t  flags;                     /* CTL_FLAG_* */
    uint8_t  rsv;
    uint16_t failsafe_count;            /* リンク断でフェイルセーフに入った回数 */
    float    y;                         /* プラントの出力 */
    float    u;                         /* 操作量 */
    uint32_t loops;                     /* 起動してからループが回った回数 */
    uint32_t overruns;                  /* 前の回が終わる前に次の周期が来た回数 */
} ctl_state_t;
_Static_assert(sizeof(ctl_state_t) == 40, "state must be 40 bytes");

/* 周期のずれの集計（20 バイト）。時間は µs */
typedef struct __attribute__((packed)) {
    uint32_t count;                     /* 数えたループの回数 */
    uint16_t period_min_us;             /* 前の回からの間隔の最小（1000 が理想） */
    uint16_t period_max_us;             /* 同じく最大 */
    uint32_t dev_sum_us;                /* |間隔 − 1000| の合計（count で割ると平均） */
    uint16_t latency_max_us;            /* タイマのアラームからループが動き出すまでの遅れの最大 */
    uint16_t rsv;
    uint32_t latency_sum_us;            /* 同じ遅れの合計 */
} ctl_timing_t;
_Static_assert(sizeof(ctl_timing_t) == 20, "timing must be 20 bytes");

/* TYPE_CONTROL のペイロードの 1 バイト目 */
#define CTL_Q_STATE         0           /* 制御の状態（ctl_state_t） */
#define CTL_Q_TIMING        1           /* 周期のずれの集計（ctl_timing_t） */
#define CTL_Q_DEV_HIST      2           /* |間隔 − 1000| の度数（uint32_t × 10） */
#define CTL_Q_LAT_HIST      3           /* 遅れの度数（uint32_t × 10） */
#define CTL_Q_RESET         4           /* 集計を 0 に戻す */

/* 集計は 2 組: リンクがある間（0）と、リンクを失っている間（1） */
#define CTL_SET_LINKED      0
#define CTL_SET_LOST        1

/* ループの中で起きた出来事（表示は、ループの外のタスクが 10 ms おきに見に来てする） */
typedef enum {
    CTL_EV_LINK_LOST = 1,               /* リンク断 → フェイルセーフ */
    CTL_EV_LINK_BACK,                   /* 正しいフレームがまた届いた */
    CTL_EV_CONFIG,                      /* 設定を受け取った（フェイルセーフを解く） */
} ctl_event_kind_t;

typedef struct {
    ctl_event_kind_t kind;
    uint32_t time_ms;                   /* 起動してからの時間 */
    uint32_t gen;
} ctl_event_t;

/* 制御のタスクを作る（コア 0）。タイマの割り込みも、そのタスクが自分のコアに置く */
void ctl_start(void);

/* リンクのタスクが、正しいフレームを受けるたびに呼ぶ */
void ctl_link_kick(void);

/* 設定を渡す。値がおかしければ受け取らずに false を返す */
bool ctl_set_config(const ctl_config_t *cfg);

/* いま効いている設定 */
void ctl_get_config(ctl_config_t *out);

/* what（CTL_Q_*）と set（CTL_SET_*）に応じた中身を out に書き、バイト数を返す（最大 40） */
size_t ctl_query(uint8_t what, uint8_t set, uint8_t *out);

/* たまっている出来事を 1 つ取り出す。無ければ false */
bool ctl_pop_event(ctl_event_t *ev);
