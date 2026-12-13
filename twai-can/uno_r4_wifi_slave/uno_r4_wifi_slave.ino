/*
 * Arduino UNO R4 WiFi を CAN のスレーブ（ノード 1）にする
 * can_node（ESP-IDF の esp_twai）のスレーブと同じやり取りを、コアに入っている Arduino_CAN で書いたもの
 *
 * 前提: Arduino UNO R4 Boards（arduino:renesas_uno）1.5.2、Arduino_CAN 1.0.0（コアに同梱）
 * 配線: D10（CANTX0）→ トランシーバの TXD、D13（CANRX0）← トランシーバの RXD
 *
 * 問い合わせ（0x100、8 バイト）: [0..1] 通し番号、[2] 返事をするノード（ビット 1〜3 = ノード 1〜3）、
 *                                 [3] 印の番号、[4..6] ノード 1〜3 が返事を頼むまでの待ち時間（10µs 単位）、[7] 0
 * 返事（0x200 + ノード番号、8 バイト）: [0..1] 通し番号、[2] ノード番号、[3..6] 受けた問い合わせの数、
 *                                       [7] 問い合わせを受けてから送信を頼むまでにかかった時間（10µs 単位）
 */
#include <Arduino_CAN.h>

static const uint32_t POLL_ID = 0x100;
static const uint32_t REPLY_BASE_ID = 0x200;
static const uint8_t NODE_ID = 1;
static const CanBitRate BITRATE = CanBitRate::BR_250k;   // can_node の CONFIG_CAN_BITRATE と同じにする

static uint32_t polls, replies, tx_busy;
static uint8_t mark;
static uint32_t t_stat;

// エラーカウンタと状態は、RA4M1 の CAN のレジスタ（TECR・RECR・STR）から読む
static void print_status() {
  const uint8_t tec = R_CAN0->TECR;
  const uint8_t rec = R_CAN0->RECR;
  const char *state = "error_active";
  if (R_CAN0->STR_b.BOST) {
    state = "bus_off";
  } else if (R_CAN0->STR_b.EPST) {
    state = "error_passive";
  } else if (tec >= 96 || rec >= 96) {
    state = "error_warning";
  }
  int ev = 0;
  const bool has_ev = CAN.isError(ev);   // ドライバが知らせた最後のイベント（can_event_t の値）
  CAN.clearError();

  char buf[160];
  snprintf(buf, sizeof(buf), "node %u: polls=%lu replies=%lu tx_busy=%lu state=%s TEC=%u REC=%u event=%d",
           NODE_ID, polls, replies, tx_busy, state, tec, rec, has_ev ? ev : 0);
  Serial.println(buf);
}

void setup() {
  Serial.begin(115200);
  delay(2000);

  // 受け入れフィルタは begin の前に設定する。標準 ID の 11 ビットを全部比べ、問い合わせ（0x100）だけを受ける
  CAN.setFilterMask_Standard(0x1FFC0000);
  for (size_t mailbox = 0; mailbox < R7FA4M1_CAN::CAN_MAX_NO_STANDARD_MAILBOXES; mailbox++) {
    CAN.setFilterId_Standard(mailbox, POLL_ID);
  }

  if (!CAN.begin(BITRATE)) {
    Serial.println("CAN.begin failed");
    for (;;) { }
  }
  Serial.print("\nrole=slave ");
  Serial.print(NODE_ID);
  Serial.print(" (UNO R4 WiFi), TX=D10 RX=D13, ");
  Serial.print(static_cast<uint32_t>(BITRATE));
  Serial.println(" bit/s");
  t_stat = millis();
}

void loop() {
  bool show = false;

  if (CAN.available()) {
    const uint32_t t_rx = micros();     // 受けたことに気づいた時刻
    const CanMsg msg = CAN.read();
    if (msg.isStandardId() && msg.getStandardId() == POLL_ID && msg.data_length >= 8) {
      polls++;
      if (msg.data[2] & (1 << NODE_ID)) {
        // 決まった時間がたつまで待ってから、送信を頼む。この間にマスタの 0x101 が始まるので、
        // バスが使用中のうちに頼むことになる
        const uint32_t wait_us = msg.data[3 + NODE_ID] * 10UL;
        while (static_cast<uint32_t>(micros() - t_rx) < wait_us) { }
        const uint32_t took = static_cast<uint32_t>(micros() - t_rx) / 10;
        const uint8_t d[8] = {
          msg.data[0], msg.data[1], NODE_ID,
          static_cast<uint8_t>(polls), static_cast<uint8_t>(polls >> 8),
          static_cast<uint8_t>(polls >> 16), static_cast<uint8_t>(polls >> 24),
          static_cast<uint8_t>(took > 255 ? 255 : took)
        };
        // 送信のメールボックスは 1 つ。前の返事がまだ送り終わっていなければ、負の値が返る
        if (CAN.write(CanMsg(CanStandardId(REPLY_BASE_ID + NODE_ID), sizeof(d), d)) == 1) {
          replies++;
        } else {
          tx_busy++;
        }
      }
      if (msg.data[3] != mark) {
        mark = msg.data[3];
        Serial.print("=== mark ");
        Serial.print(mark);
        Serial.println(" ===");
        show = true;
      }
    }
  }

  // 表示は返事を頼んだあと。次の問い合わせ（100ms 後）までに終わる
  if (show || millis() - t_stat >= 5000) {
    t_stat = millis();
    print_status();
  }
}
