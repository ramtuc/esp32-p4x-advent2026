# elixir-spi

Raspberry Pi 5 の上の Elixir（SPI のマスタ）と、ESP32-S3（SPI のスレーブ）を、ジャンパ線でつないでフレームをやり取りします。ESP32-S3 は 1 kHz の制御のループ（模擬のプラントを PI 制御）を自分で回し、Elixir は設定を渡し、状態を集め、設定が違っていれば送り直します。

| フォルダ | 内容 |
| --- | --- |
| `esp32_spi_slave` | ESP32-S3（ESPr Developer S3 Type-C）: ESP-IDF v6.0.3。コア 1 で `spi_slave` ドライバ（DMA。次の転送の用意ができたらハンドシェイクの線を High にする）、コア 0 で 1 kHz の制御のループ（GPTimer） |
| `spi_link` | Raspberry Pi 5（Raspberry Pi OS）: Elixir の mix プロジェクト。Circuits.SPI と Circuits.GPIO を使う |

## 配線

| 信号 | 向き | ESPr Developer S3 Type-C（シルク = GPIO） | Raspberry Pi 5（ピン番号、GPIO） |
| --- | --- | --- | --- |
| MOSI | Pi → ESP32 | 11 | 19（GPIO10） |
| MISO | ESP32 → Pi | 13 | 21（GPIO9） |
| SCLK | Pi → ESP32 | 12 | 23（GPIO11） |
| CS | Pi → ESP32 | 10 | 24（GPIO8、CE0） |
| ハンドシェイク | ESP32 → Pi | 14 | 22（GPIO25） |
| GND | — | GND | 6（GND） |

どちらも 3.3V の信号です。3.3V や 5V の電源の線は、ボードどうしでつなぎません。

## フレーム

1 回の転送（CS が Low の間）で、マスタとスレーブがフレームを 1 つずつ同時に送ります。数値はリトルエンディアンです。

| 位置 | 長さ | 中身 |
| --- | --- | --- |
| 0 | 2 | magic（0x5A 0xA5） |
| 2 | 1 | type |
| 3 | 1 | flags（0） |
| 4 | 2 | seq（送る側の通し番号） |
| 6 | 2 | ack（相手から最後に正しく受け取った seq。無ければ 0xFFFF） |
| 8 | 2 | len（ペイロードのバイト数） |
| 10 | 2 | 0 |
| 12 | len | ペイロード |
| 12 + len | 4 | CRC-32（先頭からペイロードの終わりまで） |

残りは、転送の終わりまで 0 で埋めます。転送の長さはマスタが決めます（4 バイトの倍数、最大 4096 バイト）。

| type | 向き | 意味 |
| --- | --- | --- |
| 0x00 | マスタ → スレーブ | 用事なし（前の問い合わせの返事を受け取るための転送） |
| 0x01 | マスタ → スレーブ | エコー（ペイロードをそのまま返す） |
| 0x02 | マスタ → スレーブ | 状態（スレーブのカウンタを返す） |
| 0x03 | マスタ → スレーブ | わざと壊す（フレームのビット反転・待たせる・再起動） |
| 0x04 | マスタ → スレーブ | 同期（通し番号を数え直す。ペイロードの 4 バイトをそのまま返す） |
| 0x05 | マスタ → スレーブ | 制御の設定（世代・目標値・Kp・Ki・プラントの時定数・フェイルセーフの時間、20 バイト）。返事は、いま効いている設定 |
| 0x06 | マスタ → スレーブ | 制御の状態・周期のずれを返してもらう（ペイロード 2 バイト: 何を、どの組の） |
| 0x80〜0x86 | スレーブ → マスタ | 上のそれぞれへの返事（0x80 を足した値） |
| 0xFF | スレーブ → マスタ | 前の転送で受けたフレームが壊れていた |

スレーブは送るフレームを転送の前に用意するので、問い合わせへの返事は次の転送で届きます。

## 制御のループ（ESP32-S3）

- GPTimer（1 µs 刻み、1000 カウントで自動リロード）のアラームの割り込みが、コア 0 のタスクを起こします。タスクは、模擬のプラント（1 次遅れ）と PI 制御を 1 回ぶん計算します。実物のセンサやモータはつないでいません。
- ループは、動くたびに自分の周期（前の回との間隔）と、アラームから動き出すまでの遅れを測って集計します。リンクがある間と、リンクを失っている間の 2 組です。ESP32 が自分のタイマで測った値です。
- マスタから正しいフレームが 300 ms（設定できる）届かなければ、操作量を 0 にします（フェイルセーフ）。ループは止めません。リンクが戻っても、設定（0x05）がもう一度届くまでは 0 のままです。
- 設定には、マスタが世代（通し番号）を付けます。ESP32 は起動すると世代 0（設定なし）に戻るので、マスタは状態を聞けば、送り直しが要ると分かります。
- ループが回るたびに、GPIO4 を反転します（オシロで見れば 500 Hz の方形波）。使わないときは、menuconfig の「SPI slave link」の「Control loop tick output」を -1 にします。

## ESP32-S3 側のビルドと書き込み

```powershell
cd elixir-spi\esp32_spi_slave
idf.py build
idf.py -p COM5 flash monitor
```

ピンは `idf.py menuconfig` の「SPI slave link」で変えられます。

## Raspberry Pi 5 側

Raspberry Pi OS（Debian 13 trixie）で、SPI を有効にして、Erlang と Elixir を入れます。

```bash
sudo raspi-config nonint do_spi 0
sudo apt install elixir erlang-dev erlang-ssl
mix local.hex --force
```

そのあと:

```bash
cd elixir-spi/spi_link
mix deps.get
mix test          # フレームの組み立てと読み解きのテスト（実機なしで動く）
iex -S mix
```

```elixir
SpiLink.status()                  # ESP32 のカウンタを聞く
SpiLink.echo("hello")             # 送ったものがそのまま返るか
SpiLink.inject(:corrupt, 2)       # 次の 2 個のフレームを壊して送らせる
SpiLink.inject(:restart)          # ESP32 を再起動させる
SpiLink.kill(:link)               # Link のプロセスを止める（スーパーバイザが作り直す）
SpiLink.stats()                   # マスタの側のカウンタ

SpiLink.set_target(20)            # 制御の目標値を変える（望む設定を書きかえて、ESP32 に送る）
SpiLink.set_gains(2.0, 20.0)      # PI 制御のゲイン（Kp、Ki）
SpiLink.control()                 # 制御の状態（目標値・プラントの出力・操作量・フェイルセーフ中か・世代）
SpiLink.timing()                  # ESP32 が測った、1 kHz のループの周期のずれ
SpiLink.timing(:reset)            # 集計を 0 に戻す

SpiLink.Bench.sweep()             # クロックを変えながら誤りと速さを数える
SpiLink.Bench.hold(25_000_000)    # 25 MHz で 60 秒流しつづける
SpiLink.SoftLoop.run(60)          # 比べるための測定: 同じ 1 kHz を Elixir のプロセスで回したときのずれ
```

起動すると、次のプロセスがスーパーバイザ（`:rest_for_one`）の下で動きます。

| プロセス | 役目 |
| --- | --- |
| `SpiLink.Stats` | 出来事を数える |
| `SpiLink.Desired` | ESP32 に持たせたい設定（目標値・ゲイン）を覚えておく |
| `SpiLink.Bus` | SPI のバスとハンドシェイクの線 |
| `SpiLink.Link` | フレームの決まり（通し番号・再送・同期） |
| `SpiLink.Monitor` | 1 秒おきに、リンクの状態を聞く |
| `SpiLink.Controller` | 100 ミリ秒おきに制御の状態を聞き、設定が望む物と違えば送り直す |
