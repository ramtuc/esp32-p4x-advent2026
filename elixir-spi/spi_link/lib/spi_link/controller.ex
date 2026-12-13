defmodule SpiLink.Controller do
  @moduledoc """
  ESP32 の制御のループを見張るプロセス。

  決まった間隔（既定は 100 ミリ秒）で制御の状態を聞く。ESP32 から見ると、この問い合わせが
  「マスタは生きている」の知らせになる（途切れると、ESP32 は自分で操作量を 0 に倒す）。

  聞いた状態を、望む設定（`SpiLink.Desired`）と見比べる:

    * 同じ設定で動いている → 何もしない
    * ESP32 の世代が 0（再起動して、設定を忘れた）
    * フェイルセーフ中（リンクが切れていたので、操作量を 0 に倒している）
    * 世代や中身が、望む設定と違う
      → 設定を送り直す

  このプロセス自身は、覚えておかないと困る物を持たない。落ちて作り直されたら、また聞いて、
  違っていれば送り直すだけ。
  """
  use GenServer
  require Logger

  alias SpiLink.Desired
  alias SpiLink.Frame
  alias SpiLink.Link

  ## 外から呼ぶ関数

  def start_link(opts) do
    GenServer.start_link(__MODULE__, opts, name: __MODULE__)
  end

  @doc "最後に聞けた制御の状態（まだ無ければ nil）"
  def last do
    GenServer.call(__MODULE__, :last)
  end

  @doc """
  いますぐ状態を聞き、設定が違っていれば送る（次の間隔を待たない）。

  ESP32 が望む設定で動いていれば `:ok`。届けられなかったときは `{:error, reason}`
  （設定は `SpiLink.Desired` に残っているので、つながり次第、届く）。
  """
  @spec sync_now() :: :ok | {:error, term()}
  def sync_now do
    GenServer.call(__MODULE__, :sync_now, 10_000)
  end

  @doc "聞きに行くのを止める（測定のあいだ）"
  def pause do
    GenServer.call(__MODULE__, {:paused, true})
  end

  @doc "聞きに行くのを再開する"
  def resume do
    GenServer.call(__MODULE__, {:paused, false})
  end

  @doc """
  ESP32 から聞いた制御の状態（`control`）と、望む設定のバイナリ（`wanted`）を見比べて、
  何をするかを決める。プロセスの状態を使わない、ただの関数。
  """
  @spec decide(map(), binary()) ::
          :in_sync | {:resend, :esp32_restarted | :failsafe | :stale_config}
  # 関数の頭に同じ変数（wanted）を 2 回書くと、「2 つが同じ値のとき」だけこの節になる
  def decide(%{config_bin: wanted, failsafe?: false}, wanted), do: :in_sync
  def decide(%{config: %{gen: 0}}, _wanted), do: {:resend, :esp32_restarted}
  def decide(%{failsafe?: true}, _wanted), do: {:resend, :failsafe}
  def decide(%{}, _wanted), do: {:resend, :stale_config}

  ## コールバック

  @impl true
  def init(opts) do
    interval = Keyword.get(opts, :interval, 100)
    Process.send_after(self(), :tick, interval)
    {:ok, %{interval: interval, paused: false, last: nil, reachable: nil}}
  end

  @impl true
  def handle_call(:last, _from, state) do
    {:reply, state.last, state}
  end

  def handle_call(:sync_now, _from, state) do
    {result, state} = sync(state)
    {:reply, result, state}
  end

  def handle_call({:paused, paused}, _from, state) do
    {:reply, :ok, %{state | paused: paused}}
  end

  @impl true
  def handle_info(:tick, state) do
    Process.send_after(self(), :tick, state.interval)

    if state.paused do
      {:noreply, state}
    else
      {_result, state} = sync(state)
      {:noreply, state}
    end
  end

  ## 中だけで使う関数

  # 状態を聞いて、要るなら設定を送る
  defp sync(state) do
    desired = Desired.get()
    wanted = Frame.config_payload(desired)

    with {:ok, control} <- fetch_state(),
         :ok <- ensure_config(control, desired, wanted) do
      {:ok, %{state | last: control, reachable: true}}
    else
      {:error, reason} = error ->
        if state.reachable != false do
          Logger.warning("control: cannot reach the ESP32 (#{inspect(reason)})")
        end

        {error, %{state | reachable: false}}
    end
  end

  defp fetch_state do
    with {:ok, %Frame{payload: payload}} <- Link.request(:control, Frame.control_query(:state)) do
      Frame.decode_control(payload)
    end
  end

  defp ensure_config(control, desired, wanted) do
    case decide(control, wanted) do
      :in_sync ->
        :ok

      {:resend, why} ->
        Logger.warning("control: #{describe(why, control)} -> sending generation #{desired.gen}")
        send_config(desired, wanted)
    end
  end

  # ESP32 は、返事に「いま効いている設定」を入れてくる。送った物と同じなら、受け取られた
  defp send_config(desired, wanted) do
    case Link.request(:config, wanted) do
      {:ok, %Frame{payload: ^wanted}} ->
        Logger.info("control: generation #{desired.gen} accepted (target #{desired.target})")
        :ok

      {:ok, %Frame{}} ->
        Logger.error("control: the ESP32 rejected generation #{desired.gen}")
        {:error, :config_rejected}

      {:error, reason} ->
        {:error, reason}
    end
  end

  defp describe(:esp32_restarted, _control), do: "the ESP32 has no config (it restarted)"
  defp describe(:failsafe, _control), do: "the ESP32 is in failsafe (the link was lost)"

  defp describe(:stale_config, control),
    do: "the ESP32 runs generation #{control.config.gen}"
end
