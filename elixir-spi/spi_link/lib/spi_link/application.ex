defmodule SpiLink.Application do
  @moduledoc false
  use Application

  @impl true
  def start(_type, _args) do
    children =
      if Application.get_env(:spi_link, :autostart, true) do
        [
          # 数えるだけ。ほかの子が落ちても、ここは残る
          SpiLink.Stats,
          # ESP32 に持たせたい設定（目標値・ゲイン）を覚えておく。ここも残る
          {SpiLink.Desired, Application.get_env(:spi_link, :desired, [])},
          # SPI のバスとハンドシェイクの線を持つ
          {SpiLink.Bus, Application.get_env(:spi_link, :bus, [])},
          # フレームの決まり（通し番号・再送・同期）。Bus を使う
          {SpiLink.Link, Application.get_env(:spi_link, :link, [])},
          # 決まった間隔で状態を聞く。Link を使う
          {SpiLink.Monitor, Application.get_env(:spi_link, :monitor, [])},
          # 制御の状態を聞き、ESP32 の設定が望む物と違えば送り直す。Link と Desired を使う
          {SpiLink.Controller, Application.get_env(:spi_link, :controller, [])}
        ]
      else
        []
      end

    # 子は、使われる側を先に並べてある。
    # :rest_for_one は、落ちた子と、それより後ろの子を作り直す:
    #   Bus が落ちた  → Bus・Link・Monitor・Controller を作り直す（Link は新しい Bus で同期からやり直す）
    #   Link が落ちた → Link・Monitor・Controller を作り直す（Bus はそのまま）
    # Stats と Desired は先頭にあるので、どちらのときも作り直されない
    # 10 秒のあいだに 10 回を超えて落ちたら、スーパーバイザ自身があきらめて止まる
    opts = [
      strategy: :rest_for_one,
      max_restarts: 10,
      max_seconds: 10,
      name: SpiLink.Supervisor
    ]

    Supervisor.start_link(children, opts)
  end
end
