/*
 * Arduino UNO Q のマイコン（STM32U585 の FDCAN1）を CAN のスレーブ 1（返事の ID は 0x201）にする
 * can_node（ESP-IDF の esp_twai）のスレーブと同じやり取りを、コアに入っている CAN ライブラリで書いたもの
 *
 * 前提: arduino:zephyr 1.1.0（CAN 1.0.0 を同梱）、Arduino_RouterBridge 0.4.4
 * 配線: D4（PA12 = FDCAN1_TX）→ トランシーバの TXD、D5（PA11 = FDCAN1_RX）← トランシーバの RXD
 *
 * 問い合わせ（0x100、8 バイト）: [0..1] 通し番号、[2] 返事をするスレーブ（ビット 1・2 = スレーブ 1・2）、
 *                                 [3] 印の番号、[4..5] スレーブ 1・2 が返事を頼むまでの待ち時間（10µs 単位）、[6..7] 0
 * 返事（0x200 + スレーブの番号、8 バイト）: [0..1] 通し番号、[2] スレーブの番号、[3..6] 受けた問い合わせの数、
 *                                       [7] 問い合わせを受けてから送信を頼むまでにかかった時間（10µs 単位）
 *
 * 状態は 5 秒ごとと印が変わったときに、Bridge.notify で Linux 側の Python に渡す（python/main.py が表示する）
 */
#include <Arduino_RouterBridge.h>
#include <CAN.h>

static const uint32_t POLL_ID = 0x100;
static const uint32_t REPLY_BASE_ID = 0x200;
static const uint8_t SLAVE_ID = 1;
static const CanBitRate BITRATE = CanBitRate::BR_250k;   // can_node の CONFIG_CAN_BITRATE と同じにする

// エラーカウンタと状態は Zephyr の can_get_state() で読む。CAN ライブラリと同じデバイス（zephyr,user の cans）
static const struct device *const can_dev = DEVICE_DT_GET(DT_PHANDLE_BY_IDX(DT_PATH(zephyr_user), cans, 0));

static bool begin_ok;
static uint32_t polls, replies, tx_err;
static uint8_t mark;
static uint32_t t_stat;

static void notify_status() {
  enum can_state state = CAN_STATE_STOPPED;
  struct can_bus_err_cnt cnt = {0, 0};
  const int rc = can_get_state(can_dev, &state, &cnt);
  // state: 0 = error_active、1 = error_warning、2 = error_passive、3 = bus_off、4 = stopped、-1 = 読めない・begin の失敗
  Bridge.notify("can_status", (int)mark, (int)polls, (int)replies, (int)tx_err,
                (rc == 0 && begin_ok) ? (int)state : -1, (int)cnt.tx_err_cnt, (int)cnt.rx_err_cnt);
}

void setup() {
  Bridge.begin();

  // 受け入れフィルタは begin の前に設定する。標準 ID の 11 ビットを全部比べ、問い合わせ（0x100）だけを受ける
  CAN.addReceiveFilter(POLL_ID, 0x7FF);
  begin_ok = CAN.begin(BITRATE);
  t_stat = millis();
}

void loop() {
  bool show = false;

  if (CAN.available()) {
    const uint32_t t_rx = micros();     // 受けたことに気づいた時刻
    const CanMsg msg = CAN.read();
    if (msg.isStandardId() && msg.getStandardId() == POLL_ID && msg.data_length >= 8) {
      polls++;
      if (msg.data[2] & (1 << SLAVE_ID)) {
        // 決まった時間がたつまで待ってから、送信を頼む。この間にマスタの 0x101 が始まるので、
        // バスが使用中のうちに頼むことになる
        const uint32_t wait_us = msg.data[3 + SLAVE_ID] * 10UL;
        while ((uint32_t)(micros() - t_rx) < wait_us) { }
        const uint32_t took = (uint32_t)(micros() - t_rx) / 10;
        const uint8_t d[8] = {
          msg.data[0], msg.data[1], SLAVE_ID,
          (uint8_t)polls, (uint8_t)(polls >> 8), (uint8_t)(polls >> 16), (uint8_t)(polls >> 24),
          (uint8_t)(took > 255 ? 255 : took)
        };
        // CAN.write は、送り終わるまで戻らない（調停に負けて順番を待つ間も）
        if (CAN.write(CanMsg(CanStandardId(REPLY_BASE_ID + SLAVE_ID), sizeof(d), d)) == 1) {
          replies++;
        } else {
          tx_err++;
        }
      }
      if (msg.data[3] != mark) {
        mark = msg.data[3];
        show = true;
      }
    }
  }

  // 知らせるのは返事を送ったあと。次の問い合わせ（100ms 後）までに終わる
  if (show || millis() - t_stat >= 5000) {
    t_stat = millis();
    notify_status();
  }
}
