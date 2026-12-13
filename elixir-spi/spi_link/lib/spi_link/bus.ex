defmodule SpiLink.Bus do
  @moduledoc """
  SPI のバスとハンドシェイクの線を持つプロセス。フレームの中身は知らない。

  ESP32（スレーブ）は、次の転送の用意ができるとハンドシェイクの線を High にし、転送が終わると
  Low に戻す。マスタは High になってから転送を始める。

  待ち方は 2 つ（`handshake_mode`）:

    * `:subscribe` - 立ち上がりを Circuits.GPIO からメッセージでもらう。立ち上がり 1 回が、
      転送 1 回ぶんの「どうぞ」になる。用意がまだのときに `transfer/2` が呼ばれたら、
      返事を保留にして（`{:noreply, state}`）、メッセージが来たところで転送して返事をする
    * `:poll` - `Circuits.GPIO.read/1` をくり返して High を待つ

  SPI の転送そのものが失敗したとき（`{:error, reason}`）は、想定していない故障なので、
  例外で落ちる。スーパーバイザが作り直し、`init/1` でデバイスを開き直す。
  """
  use GenServer
  require Logger

  alias Circuits.GPIO
  alias Circuits.SPI

  # 転送のあと、ハンドシェイクが Low に戻るのを待つ上限（:poll のときだけ使う）
  @fall_wait_us 2_000

  ## 外から呼ぶ関数

  def start_link(opts) do
    GenServer.start_link(__MODULE__, opts, name: __MODULE__)
  end

  @doc """
  `tx` を送り、同じ長さの受信データを返す。スレーブの用意を `timeout` ミリ秒まで待つ。
  """
  @spec transfer(binary(), pos_integer()) ::
          {:ok, binary()} | {:error, :handshake_timeout | :busy}
  def transfer(tx, timeout \\ 200) when is_binary(tx) do
    GenServer.call(__MODULE__, {:transfer, tx, timeout}, timeout + 5_000)
  end

  @doc "SPI のクロックを変える（バスを開き直す）"
  @spec set_speed(pos_integer()) :: :ok | {:error, term()}
  def set_speed(speed_hz) when is_integer(speed_hz) and speed_hz > 0 do
    GenServer.call(__MODULE__, {:set_speed, speed_hz})
  end

  @doc "ハンドシェイクの待ち方を変える"
  @spec set_handshake_mode(:subscribe | :poll) :: :ok | {:error, term()}
  def set_handshake_mode(mode) when mode in [:subscribe, :poll] do
    GenServer.call(__MODULE__, {:set_handshake_mode, mode})
  end

  @doc "いまの設定（クロック、待ち方、ハンドシェイクのレベル）"
  def info do
    GenServer.call(__MODULE__, :info)
  end

  ## コールバック

  @impl true
  def init(opts) do
    bus_name = Keyword.get(opts, :bus, "spidev0.0")
    speed_hz = Keyword.get(opts, :speed_hz, 1_000_000)
    hs_spec = Keyword.get(opts, :handshake, "GPIO25")
    hs_mode = Keyword.get(opts, :handshake_mode, :subscribe)

    # on_busy: :take_over は、落ちる前のプロセスが開いていたハンドルが残っていても取り直す指定。
    # pull_mode: :pulldown は、ESP32 がリセット中で線を駆動していない間を Low に見せるため
    with {:ok, spi} <- SPI.open(bus_name, mode: 0, speed_hz: speed_hz),
         {:ok, hs} <- GPIO.open(hs_spec, :input, pull_mode: :pulldown, on_busy: :take_over) do
      SpiLink.Stats.bump(:bus_starts)

      state =
        %{
          spi: spi,
          bus_name: bus_name,
          speed_hz: speed_hz,
          hs: hs,
          hs_ref: nil,
          hs_mode: :poll,
          # スレーブの用意ができている（まだ使っていない立ち上がりがある）
          ready?: false,
          # ハンドシェイクを待っている呼び出し: {from, tx, timer, token}
          waiting: nil
        }

      case apply_handshake_mode(state, hs_mode) do
        {:ok, state} -> {:ok, state}
        {:error, reason} -> {:stop, {:handshake_subscribe_failed, reason}}
      end
    else
      {:error, reason} -> {:stop, {:open_failed, reason}}
    end
  end

  @impl true
  def handle_call({:transfer, _tx, _timeout}, _from, %{waiting: waiting} = state)
      when waiting != nil do
    {:reply, {:error, :busy}, state}
  end

  def handle_call({:transfer, tx, timeout}, from, %{hs_mode: :subscribe} = state) do
    # 立ち上がりを受け取っていても、いま Low なら、そのあとで ESP32 がリセットされている。
    # その「どうぞ」は使わずに、次の立ち上がりを待つ
    if state.ready? and GPIO.read(state.hs) == 1 do
      {:reply, do_transfer(state, tx), %{state | ready?: false}}
    else
      # まだ用意ができていない。返事は保留にして、立ち上がりのメッセージを待つ
      token = make_ref()
      timer = Process.send_after(self(), {:handshake_timeout, token}, timeout)
      {:noreply, %{state | ready?: false, waiting: {from, tx, timer, token}}}
    end
  end

  def handle_call({:transfer, tx, timeout}, _from, %{hs_mode: :poll} = state) do
    deadline = now_us() + timeout * 1_000

    reply =
      case wait_level(state.hs, 1, deadline) do
        :ok ->
          result = do_transfer(state, tx)

          # ESP32 が Low に戻す前に次の呼び出しが来ると、前の転送の High を見てしまう。
          # Low に戻るのを見届けてから返す
          wait_level(state.hs, 0, now_us() + @fall_wait_us)
          result

        :timeout ->
          SpiLink.Stats.bump(:handshake_timeouts)
          {:error, :handshake_timeout}
      end

    {:reply, reply, state}
  end

  def handle_call({:set_speed, speed_hz}, _from, state) do
    :ok = SPI.close(state.spi)

    case SPI.open(state.bus_name, mode: 0, speed_hz: speed_hz) do
      {:ok, spi} ->
        {:reply, :ok, %{state | spi: spi, speed_hz: speed_hz}}

      {:error, reason} ->
        {:stop, {:open_failed, reason}, {:error, reason}, state}
    end
  end

  def handle_call({:set_handshake_mode, mode}, _from, state) do
    case apply_handshake_mode(state, mode) do
      {:ok, state} -> {:reply, :ok, state}
      {:error, reason} -> {:reply, {:error, reason}, state}
    end
  end

  def handle_call(:info, _from, state) do
    info = %{
      bus: state.bus_name,
      speed_hz: state.speed_hz,
      spi_config: SPI.config(state.spi),
      handshake_mode: state.hs_mode,
      handshake_level: GPIO.read(state.hs),
      ready?: state.ready?
    }

    {:reply, info, state}
  end

  @impl true
  # ハンドシェイクの立ち上がり。待っている呼び出しがあれば、ここで転送して返事をする
  def handle_info({:circuits_gpio, %{ref: ref, value: 1}}, %{hs_ref: ref} = state)
      when ref != nil do
    case state.waiting do
      nil ->
        {:noreply, %{state | ready?: true}}

      {from, tx, timer, _token} ->
        Process.cancel_timer(timer)
        GenServer.reply(from, do_transfer(state, tx))
        {:noreply, %{state | waiting: nil, ready?: false}}
    end
  end

  # 待ち時間が切れた。立ち上がりのメッセージを取りこぼしたときのために、いまのレベルも見る
  def handle_info({:handshake_timeout, token}, %{waiting: {from, tx, _timer, token}} = state) do
    if GPIO.read(state.hs) == 1 do
      GenServer.reply(from, do_transfer(state, tx))
    else
      SpiLink.Stats.bump(:handshake_timeouts)
      GenServer.reply(from, {:error, :handshake_timeout})
    end

    {:noreply, %{state | waiting: nil, ready?: false}}
  end

  # 取り消したあとに届いた古いタイマや、待ち方を変える前の知らせは捨てる
  def handle_info(_other, state) do
    {:noreply, state}
  end

  ## 中だけで使う関数

  defp do_transfer(state, tx) do
    case SPI.transfer(state.spi, tx) do
      {:ok, rx} ->
        SpiLink.Stats.bump(:transfers)
        {:ok, rx}

      {:error, reason} ->
        raise "SPI transfer failed: #{inspect(reason)}"
    end
  end

  # いまと同じ待ち方なら、何もしない
  defp apply_handshake_mode(%{hs_mode: mode} = state, mode) do
    {:ok, state}
  end

  defp apply_handshake_mode(state, :subscribe) do
    with {:ok, ref} <- GPIO.subscribe(state.hs, trigger: :rising) do
      # 申し込む前から High だった分は、メッセージが来ない。レベルを読んで補う
      {:ok, %{state | hs_mode: :subscribe, hs_ref: ref, ready?: GPIO.read(state.hs) == 1}}
    end
  end

  defp apply_handshake_mode(state, :poll) do
    _ = GPIO.unsubscribe(state.hs)
    {:ok, %{state | hs_mode: :poll, hs_ref: nil, ready?: false}}
  end

  defp wait_level(hs, level, deadline) do
    cond do
      GPIO.read(hs) == level -> :ok
      now_us() >= deadline -> :timeout
      true -> wait_level(hs, level, deadline)
    end
  end

  defp now_us, do: System.monotonic_time(:microsecond)
end
