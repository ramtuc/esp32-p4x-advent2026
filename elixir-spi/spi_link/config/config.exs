import Config

# mix test のときは、SPI や GPIO を開くプロセスを起動しない（Frame のテストだけなら実機が要らない）
config :spi_link, autostart: config_env() != :test

config :spi_link, :bus,
  # Raspberry Pi 5 の SPI0・CE0（GPIO8）
  bus: "spidev0.0",
  speed_hz: 1_000_000,
  # ハンドシェイクの線。Raspberry Pi OS では GPIO の名前で開ける（ピン番号 22 = GPIO25）
  handshake: "GPIO25",
  # :subscribe = 立ち上がりをメッセージで受ける、:poll = read で見張る
  handshake_mode: :subscribe

config :spi_link, :link,
  # 1 回の転送の長さ（バイト、4 の倍数）
  frame_size: 64,
  # スレーブの用意（ハンドシェイク）を待つ時間（ミリ秒）
  handshake_timeout: 200

config :spi_link, :monitor,
  # スレーブの状態を聞きに行く間隔（ミリ秒）
  interval: 1_000

# ESP32 に持たせたい設定の、起動したときの値
config :spi_link, :desired,
  # 目標値
  target: 10.0,
  # PI 制御のゲイン（ki は 1/秒）
  kp: 2.0,
  ki: 20.0,
  # 模擬のプラント（1 次遅れ）の時定数（ミリ秒）
  tau_ms: 200,
  # ESP32 が「リンク断」とみなすまでの時間（ミリ秒）
  failsafe_ms: 300

config :spi_link, :controller,
  # 制御の状態を聞きに行く間隔（ミリ秒）。ESP32 から見ると、これがマスタの生存の知らせになる
  interval: 100
