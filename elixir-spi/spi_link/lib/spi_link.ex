defmodule SpiLink do
  @moduledoc """
  Raspberry Pi 5（SPI のマスタ）から、ESP32-S3（SPI のスレーブ）とフレームをやり取りする。
  ESP32 は 1 kHz の制御のループを自分で回していて、こちらは設定を渡し、状態を集める。

  `iex -S mix` で起動すると、次のプロセスがスーパーバイザの下で動く:

      SpiLink.Supervisor（:rest_for_one）
      ├── SpiLink.Stats       出来事を数える
      ├── SpiLink.Desired     ESP32 に持たせたい設定（目標値・ゲイン）を覚えておく
      ├── SpiLink.Bus         SPI のバスとハンドシェイクの線
      ├── SpiLink.Link        フレームの決まり（通し番号・再送・同期）
      ├── SpiLink.Monitor     1 秒おきに、リンクの状態を聞く
      └── SpiLink.Controller  100 ミリ秒おきに制御の状態を聞き、設定が違えば送り直す

  IEx から使う関数をここにまとめてある。
  """

  alias SpiLink.Controller
  alias SpiLink.Desired
  alias SpiLink.Frame
  alias SpiLink.Link

  @doc "ESP32 のカウンタ（起動してからの時間、転送の回数、受信の誤りの数など）を聞く"
  @spec status() :: {:ok, map()} | {:error, term()}
  def status do
    with {:ok, %Frame{payload: payload}} <- Link.request(:status) do
      Frame.decode_status(payload)
    end
  end

  @doc "`data` を送り、そのまま返ってくるか確かめる"
  @spec echo(binary()) :: :ok | {:error, term()}
  def echo(data) when is_binary(data) do
    case Link.request(:echo, data) do
      {:ok, %Frame{payload: ^data}} -> :ok
      {:ok, %Frame{}} -> {:error, :payload_mismatch}
      {:error, reason} -> {:error, reason}
    end
  end

  @doc """
  ESP32 に、わざと壊す指示を出す。

      SpiLink.inject(:corrupt, 2)       # 次の 2 個のフレームの 1 ビットを反転して送らせる
      SpiLink.inject(:stall, 1, 1000)   # 次の 1 回、用意の前に 1000 ミリ秒待たせる
      SpiLink.inject(:restart)          # ESP32 を再起動させる
  """
  @spec inject(:corrupt | :stall | :restart, 0..0xFFFF, 0..0xFFFF) :: :ok | {:error, term()}
  def inject(kind, count \\ 1, param \\ 0) do
    payload = Frame.fault_payload(kind, count, param)

    case Link.request(:fault, payload) do
      {:ok, %Frame{payload: ^payload}} -> :ok
      {:ok, %Frame{}} -> {:error, :payload_mismatch}
      {:error, reason} -> {:error, reason}
    end
  end

  @doc """
  制御の目標値を変える。

  望む設定（`SpiLink.Desired`）を書きかえて、すぐ ESP32 に送る。ESP32 が受け取れば `:ok`。
  いま届けられなくても、設定は残り、つながり次第 `SpiLink.Controller` が届ける。
  """
  @spec set_target(number()) :: :ok | {:error, term()}
  def set_target(target) when is_number(target) do
    Desired.put(%{target: target / 1})
    Controller.sync_now()
  end

  @doc "PI 制御のゲインを変える（`ki` は 1/秒）。返り値は `set_target/1` と同じ"
  @spec set_gains(number(), number()) :: :ok | {:error, term()}
  def set_gains(kp, ki) when is_number(kp) and is_number(ki) do
    Desired.put(%{kp: kp / 1, ki: ki / 1})
    Controller.sync_now()
  end

  @doc """
  ESP32 の制御のループの、いまの状態を聞く。

  `:target`（目標値）、`:y`（模擬のプラントの出力）、`:u`（操作量）、`:failsafe?`（操作量を 0 に
  倒しているか）、`:gen`（効いている設定の世代）、`:loops`（起動してからループが回った回数）など。
  """
  @spec control() :: {:ok, map()} | {:error, term()}
  def control do
    with {:ok, %Frame{payload: payload}} <- Link.request(:control, Frame.control_query(:state)),
         {:ok, control} <- Frame.decode_control(payload) do
      {:ok,
       control
       |> Map.drop([:config, :config_bin])
       |> Map.merge(control.config)}
    end
  end

  @doc """
  ESP32 が自分のタイマで測った、1 kHz のループの周期のずれ。

  リンクがある間（`:linked`）と、リンクを失っている間（`:lost`）の 2 組。それぞれ、回数・間隔の
  最小と最大・ずれの平均・ループが動き出すまでの遅れ・度数の表（区分は `SpiLink.Frame.hist_labels/0`）。

      SpiLink.timing()          # 聞く
      SpiLink.timing(:reset)    # 集計を 0 に戻す
  """
  @spec timing() :: {:ok, %{linked: map(), lost: map()}} | {:error, term()}
  def timing do
    with {:ok, linked} <- timing_set(:linked),
         {:ok, lost} <- timing_set(:lost) do
      {:ok, %{linked: linked, lost: lost}}
    end
  end

  @spec timing(:reset) :: :ok | {:error, term()}
  def timing(:reset) do
    with {:ok, %Frame{payload: payload}} <-
           Link.request(:control, Frame.control_query(:reset_timing)) do
      Frame.decode_control(payload)
    end
  end

  defp timing_set(set) do
    with {:ok, summary} <- control_query({:timing, set}),
         {:ok, period_hist} <- control_query({:period_hist, set}),
         {:ok, latency_hist} <- control_query({:latency_hist, set}) do
      {:ok, Map.merge(summary, %{period_hist: period_hist, latency_hist: latency_hist})}
    end
  end

  defp control_query(query) do
    with {:ok, %Frame{payload: payload}} <- Link.request(:control, Frame.control_query(query)) do
      Frame.decode_control(payload)
    end
  end

  @doc """
  プロセスを外から強制的に止める（スーパーバイザが作り直す様子を見るため）。

      SpiLink.kill(:link)
      SpiLink.kill(:bus)
  """
  @spec kill(:bus | :link | :monitor | :controller) :: true | {:error, :not_running}
  def kill(which) when which in [:bus, :link, :monitor, :controller] do
    module =
      case which do
        :bus -> SpiLink.Bus
        :link -> SpiLink.Link
        :monitor -> SpiLink.Monitor
        :controller -> SpiLink.Controller
      end

    case Process.whereis(module) do
      nil -> {:error, :not_running}
      pid -> Process.exit(pid, :kill)
    end
  end

  @doc "マスタの側のカウンタ（転送の回数、やり直しの回数、プロセスを起動した回数など）"
  @spec stats() :: map()
  def stats do
    SpiLink.Stats.get()
  end

  @doc "スーパーバイザの下で動いているプロセスの一覧（名前と pid）"
  @spec processes() :: [{module(), pid() | :undefined | :restarting}]
  def processes do
    for {id, pid, _type, _modules} <- Supervisor.which_children(SpiLink.Supervisor) do
      {id, pid}
    end
  end
end
