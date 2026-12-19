# esp32-p4x-advent2026

Qiita Advent Calendar 2026「ESP32」に書いた記事（ESP32-P4X-Function-EV-Board と ESP32-S3）のサンプルコードです。

- Qiita 記事（公開予定）: ESP-IDF v6.0.3 で開発環境を作る（ESP32-S3 と ESP32-P4X のマルチターゲット）
- Qiita 記事（公開予定）: ESP32-P4X の Hello World と基本入出力（HP/LP GPIO・I2C・SPI・UART）
- Qiita 記事（公開予定）: 【ESP32-S3】Deep Sleep と ULP RISC-V：タイマ・ボタン・加速度センサ LIS3DH の割り込みで起こす
- Qiita 記事（公開予定）: 【ESP32-S3／P4】TWAI/CAN で ESP32-S3・ESP32-P4・UNO Q を 1 本のバスに：バス調停をオシロで見る
- Qiita 記事（公開予定）: 【ESP32-S3 vs ESP32-P4】ESP-DSP で FFT の速さを測る：最適化版とベクトル命令の効き目、公表値とのずれの調査まで
- Qiita 記事（公開予定）: 【ESP32-P4X】カメラから液晶まで何 ms？ MIPI CSI → ISP → MIPI DSI をゼロコピーでつなぎ、バッファの渡し方 3 通りで遅延を測る
- Qiita 記事（公開予定）: 【ESP32-P4X】ハードウェアアクセラレータ PPA：回転・拡大縮小・色の変換を CPU と比べ、MIPI DSI の液晶に出す
- Qiita 記事（公開予定、Elixir のカレンダー）: ESP32（リアルタイム制御）× ラズパイ（Elixir）：高速SPI通信で繋ぐ堅牢な協調エッジシステム

## 動作を確認した環境

| 項目 | 内容 |
| --- | --- |
| ボード | ESP32-P4X-Function-EV-Board（基板のシルクは「ESP32-P4 Function_EV_Board V1.6」）、ESPr Developer S3 Type-C（ESP32-S3-WROOM-1-N16R8） |
| チップ | ESP32-P4 revision v3.2、Flash 16MB、PSRAM 32MB |
| ESP-IDF | v6.0.3 |
| PC | Windows 11、PowerShell |
| 接続 | J19（USB Serial/JTAG）の Type-C |

## 中身

| フォルダ | 内容 | 記事 |
| --- | --- | --- |
| `01-intro/hello_world` | ESP-IDF の `hello_world` を、1つのプロジェクトで ESP32-P4 と ESP32-S3 の両方にビルドできるようにしたもの（`CMakePresets.json` と `sdkconfig.defaults.<ターゲット>`） | ESP-IDF v6.0.3 の開発環境 |
| `02-basic-io/hello_usj` | J19（USB Serial/JTAG）をコンソールの主にして、Hello World と 1 行ずつのエコー | Hello World と基本入出力 |
| `02-basic-io/gpio_isr_blink` | BOOT ボタン（GPIO35）の割り込みで、HP GPIO（GPIO20）と LP GPIO（GPIO4）の LED を反転 | 同上 |
| `02-basic-io/i2c_lis3dh` | `i2c_master` で I2C バス（GPIO7/8）をスキャンし、LIS3DH を読む | 同上 |
| `02-basic-io/spi_lis3dh` | LIS3DH を SPI（GPIO マトリクス経由、5MHz、モード 3）で読む | 同上 |
| `02-basic-io/uart_echo` | UART1（GPIO21 TX / GPIO22 RX）をジャンパでループバック。RX にプルアップ | 同上 |
| `02-basic-io/io_voltage` | J1 の GPIO46〜48（VDD_IO_5）を High にして、LDO の VO4 を 3300mV にする前後の電圧を測る | 同上 |
| `02-basic-io/reset_usj.ttl` | Tera Term で COM を開いたまま RTS でリセットするマクロ（起動ログを頭から見る） | 同上 |
| `ulp-deep-sleep/sleep_wakeup` | ESP32-S3: Deep Sleep からタイマ（10 秒）と GPIO0（FLASH スイッチ、EXT1）で起こし、起きた理由と眠っていた時間を出す | Deep Sleep と ULP RISC-V |
| `ulp-deep-sleep/ulp_button_count` | ESP32-S3: ULP RISC-V が 20ms ごとに GPIO0 を見て、3 回押されたらメインの CPU を起こす | 同上 |
| `ulp-deep-sleep/lis3dh_wakeup` | ESP32-S3: LIS3DH（I2C）に動きの検知を INT1 に出す設定を入れ、INT1（EXT1）・GPIO0（EXT0）・タイマで Deep Sleep から起こす | 同上 |
| `twai-can/can_node` | ESP32-S3 と ESP32-P4: esp_twai（v6.0）で CAN の 1 マスタ＋スレーブ（250 kbit/s）。受け入れフィルタ、問い合わせ（0x100）に続けて 0x101 を 3 つ送って返事をそろえる（バス調停）、バスオフからの復帰。トランシーバなしのセルフテストも（ボードは `sdkconfig.esp32s3`・`sdkconfig.esp32p4`、役割は `sdkconfig.master`・`sdkconfig.slave1`・`sdkconfig.slave2`。下の「can_node のビルド」） | TWAI/CAN |
| `twai-can/unoq_can_slave` | Arduino UNO Q（Arduino App Lab の App）: マイコン（STM32U585）の FDCAN1 を、コアに入っている CAN ライブラリで `can_node` のスレーブ 1（返事の ID 0x201）にする。D4 が TX、D5 が RX。状態は Bridge で Python に渡して表示（arduino:zephyr 1.1.0、Arduino_RouterBridge 0.4.4） | 同上 |
| `elixir-spi/esp32_spi_slave` | ESP32-S3: `spi_slave`（DMA）とハンドシェイクの線で、SPI のマスタ（Raspberry Pi 5 の上の Elixir）とフレームをやり取りする（コア 1）。コア 0 では、GPTimer で 1 kHz の制御のループ（模擬のプラントを PI 制御）を回し、周期のずれを自分で数える。フレームが 300 ms 届かなければ、操作量を 0 にする（詳しくは `elixir-spi/README.md`） | ESP32 × ラズパイ（Elixir）の SPI |
| `elixir-spi/spi_link` | Raspberry Pi 5（Raspberry Pi OS）: Elixir 1.18 の mix プロジェクト。Circuits.SPI と Circuits.GPIO で SPI のマスタになり、フレームをバイナリのパターンマッチで読む。スーパーバイザ（`rest_for_one`）の下で、設定を渡し、状態を集め、設定が違っていれば送り直す | 同上 |
| `fft-s3-vs-p4/fft_bench` | ESP-DSP（1.8.2）の FFT（fc32 基数 2・4、sc16 基数 2、C の版と最適化版）のサイクル数を、合成の sin 波で 1024／4096 点。S3 と P4 のプリセット | ESP-DSP で FFT の速さを測る |
| `fft-s3-vs-p4/fft2r_check` | dsps_fft2r_fc32（1024 点）のサイクル数を、条件（割り込み・計る順・データと表の置き場所・クロック・入力の値）を 1 つずつ変えて計る。公表値とのずれを調べる | ESP-DSP で FFT の速さを測る |
| `fft-s3-vs-p4/spectrum_demo` | ボードの上で作った疑似信号（48kHz、440・1000・3300Hz と 5000・5040Hz の組、小さな雑音）を、窓 → FFT（fc32 基数 4・sc16）→ 並べ替え → dB まで計算し、スペクトル・ピーク・雑音の床・段ごとの時間を出す。S3 と P4 のプリセット | ESP-DSP で FFT の速さを測る |
| `06-ethernet-usb/eth_link` | EMAC と IP101（`espressif/ip101`）で Ethernet を起こし、PHY の ID・リンク・DHCP の IP を表示（MAC アドレスは出さない） | 有線通信（Ethernet と USB HS） |
| `06-ethernet-usb/eth_iperf` | Ethernet（EMAC と IP101）で IP アドレスを取り、J19 に iperf のコンソール（`espressif/iperf-cmd`、iperf 2 と互換）を開く。速さの設定は ESP-IDF の `examples/ethernet/iperf` と同じ | 有線通信（Ethernet と USB HS） |
| `08-mipi-pipeline/csi_dsi` | カメラ（SC2336、MIPI CSI）の映像を ISP で RGB565 に変換し、7 インチ液晶（EK79007、MIPI DSI）のフレームバッファに DMA で直接書き込む（ゼロコピー）。ホワイトバランスゲインで色を補正し、5 秒ごとにカメラのフレーム周期と液晶のリフレッシュ周期を表示する（`espressif/esp_cam_sensor` 1.7.0、`espressif/esp_lcd_ek79007` 2.0.2） | MIPI CSI/DSI ゼロコピーパイプライン |
| `08-mipi-pipeline/csi_dsi_measure` | 同じパイプラインで、バッファの渡し方を 3 通り（直接書き込み・CPU コピー・ダブルバッファ）に変えて、周期・コピーにかかる時間・切り替えの待ち時間を測る。続けて、液晶に黒と白い帯を交互に表示し、それがカメラの画像に現れるまでの時間を測る（`idf.py -D LOOP_TRIALS=600` などで設定） | 同上 |
| `09-ppa/ppa_bench` | PPA と CPU で、PSRAM 上の 1024×600 の画像の回転・拡大縮小・色の変換・塗りつぶしの時間を比べる | ハードウェアアクセラレータ PPA |
| `09-ppa/ppa_check` | PPA と CPU の結果の違いの原因を、CPU 側の計算を変えて全画素で比べて調べる（拡大縮小は 1/16〜16 倍の 54 種類の倍率、YUV422 → RGB565 は TRM の式）。`PPA_TRANS_MODE_NON_BLOCKING` で、PPA が動いている間に CPU が計算できる量も測る。最後に、PPA の出力の画像を J19 に 16 進で送る | 同上 |
| `09-ppa/ppa_lcd` | PPA の出力を、ボードに付属の 7 型の液晶（EK79007、1024×600、MIPI DSI）のフレームバッファに直接書く。縮小・色の変換・回転・拡大の結果を、書く場所をずらして 1 つの画面に並べる。液晶を動かす前と表示中とで、PPA の時間も比べる（`espressif/esp_lcd_ek79007` 2.0.2） | 同上 |

## ビルドと書き込み

```powershell
cd 01-intro/hello_world
idf.py --preset esp32p4 build              # ESP32-P4X（build/esp32p4 に出る）
idf.py --preset esp32p4 -p COM3 flash monitor
idf.py --preset esp32s3 -p COM5 flash monitor  # ESP32-S3
```

COM 番号は環境に合わせてください。

### can_node のビルド（ボードと役割の組み合わせ）

`twai-can/can_node` は、ボードのファイルと役割のファイルを `SDKCONFIG_DEFAULTS` に並べてビルドします。ビルドのディレクトリは組み合わせごとに分けます。

```powershell
cd twai-can/can_node
# ESPr Developer S3 Type-C をマスタに
idf.py -B build_s3_master -D SDKCONFIG=build_s3_master/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.esp32s3;sdkconfig.master" build
# ESP32-P4（チップ revision v3.x、P4X-Function-EV-Board など）をスレーブ 2 に
idf.py -B build_p4_slave2 -D SDKCONFIG=build_p4_slave2/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.esp32p4;sdkconfig.slave2" build
# ESPr Developer S3 Type-C でセルフテスト（役割のファイルを付けないと、既定のセルフテストになる）
idf.py -B build_s3_selftest -D SDKCONFIG=build_s3_selftest/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.esp32s3" build
```

記事の 3 ノードは、マスタが ESPr Developer S3 Type-C、スレーブ 1 が Arduino UNO Q（`twai-can/unoq_can_slave`）、スレーブ 2 が ESP32-P4X-Function-EV-Board です。

- TX・RX は既定で GPIO4・GPIO5、速さは 250 kbit/s（menuconfig の `CAN node`）
- マスタは既定で、問い合わせに続けて 0x101 を 3 つ送り、スレーブ 2 に 1150µs 待たせます。GPIO0（FLASH スイッチ）はログに印を付けるボタン、GPIO6 はオシロスコープのトリガ用の合図です
- スレーブの番号は 1・2 までです。`sdkconfig.slave3`（スレーブ 3）は、今のソースのままでは使えません
- `sdkconfig.slave3`、`sdkconfig.esp32p4_rev1`（チップ revision v1.x の ESP32-P4 用）、`twai-can/uno_r4_wifi_slave`（Arduino UNO R4 WiFi 用のスケッチ。コンパイルだけ確かめた物で、実機では動かしていません）は、記事では使っていません

## ライセンス

Apache License 2.0（`LICENSE`）。ただし ESP-IDF の例から持ってきたファイルは、そのファイルの先頭に書かれたライセンス（`hello_world_main.c` は CC0-1.0）に従います。
