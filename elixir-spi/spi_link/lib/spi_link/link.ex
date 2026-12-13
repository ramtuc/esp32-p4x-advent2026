defmodule SpiLink.Link do
  @moduledoc """
  フレームのやり取りの決まり（通し番号・返事の照合・再送）を受け持つプロセス。

  全二重の SPI では、スレーブは送るフレームを転送の前に用意しておく。だから、問い合わせへの
  返事は「次の転送」で届く。`request/3` は 2 回転送する:

      1 回目  マスタ: 問い合わせ（seq = n）      スレーブ: 前の転送への返事（ここでは使わない）
      2 回目  マスタ: :nop（seq = n + 1）       スレーブ: 問い合わせへの返事（ack = n）

  うまくいかなかったときの扱い:

    * 受けたフレームが壊れていた（CRC が合わない）、スレーブから :nak が返った
      → 同じ問い合わせをやり直す（`@attempts` 回まで）。プロセスは落とさない
    * ハンドシェイクが来ない → やり直さずに `{:error, :handshake_timeout}` を返す
    * 失敗が `@max_fails` 回続いた → 状態が信用できないので、`:link_lost` で落ちる。
      スーパーバイザが作り直し、`:syncing` から始める

  `:syncing` の間は、乱数 4 バイトを `:sync` で送り、同じ 4 バイトが返ってくるまで
  `@sync_interval` ミリ秒おきにくり返す。返ってきたら `:up` になる。
  """
  use GenServer
  require Logger
  import Bitwise

  alias SpiLink.Bus
  alias SpiLink.Frame
  alias SpiLink.Stats

  @attempts 3
  @max_fails 3
  @sync_interval 500
  # :sync は、いつも短い転送で送る（ヘッダ 12 + 乱数 4 + CRC 4 = 20 バイトが入る長さ）
  @sync_size 32

  ## 外から呼ぶ関数

  def start_link(opts) do
    GenServer.start_link(__MODULE__, opts, name: __MODULE__)
  end

  @doc """
  問い合わせを送り、返事のフレームを返す。

  `type` は `:echo`・`:status`・`:fault`・`:config`・`:control` のどれか。返事は `{:ok, %SpiLink.Frame{}}`。
  同期が済んでいない間は `{:error, :link_down}`。
  """
  @spec request(Frame.request_type(), binary()) :: {:ok, Frame.t()} | {:error, term()}
  def request(type, payload \\ <<>>) when type in [:echo, :status, :fault, :config, :control] do
    GenServer.call(__MODULE__, {:request, type, payload}, 10_000)
  end

  @doc "`:up`（やり取りできる）か `:syncing`（同期をやり直している）か"
  @spec mode() :: :up | :syncing
  def mode do
    GenServer.call(__MODULE__, :mode)
  end

  @doc "1 回の転送の長さ（バイト、4 の倍数）を変える"
  @spec set_frame_size(pos_integer()) :: :ok
  def set_frame_size(size) when is_integer(size) and rem(size, 4) == 0 and size >= 16 do
    GenServer.call(__MODULE__, {:set_frame_size, size})
  end

  ## コールバック

  @impl true
  def init(opts) do
    Stats.bump(:link_starts)

    state = %{
      mode: :syncing,
      # 次に送るフレームの seq
      seq: 0,
      # 失敗が続いた回数
      fails: 0,
      frame_size: Keyword.get(opts, :frame_size, 64),
      handshake_timeout: Keyword.get(opts, :handshake_timeout, 200)
    }

    # init/1 はすぐ返し、同期は handle_continue/2 でやる（スーパーバイザを待たせない）
    {:ok, state, {:continue, :sync}}
  end

  @impl true
  def handle_continue(:sync, state) do
    {:noreply, try_sync(state)}
  end

  @impl true
  def handle_info(:sync, %{mode: :syncing} = state) do
    {:noreply, try_sync(state)}
  end

  def handle_info(_other, state) do
    {:noreply, state}
  end

  @impl true
  def handle_call({:request, _type, _payload}, _from, %{mode: :syncing} = state) do
    {:reply, {:error, :link_down}, state}
  end

  def handle_call({:request, type, payload}, _from, %{mode: :up} = state) do
    {result, state} = attempt(state, type, payload, @attempts)

    case result do
      {:ok, _frame} ->
        {:reply, result, %{state | fails: 0}}

      {:error, reason} ->
        fails = state.fails + 1
        Stats.bump(:failed_requests)

        if fails >= @max_fails do
          Logger.error("link lost (#{inspect(reason)}, #{fails} failures in a row)")
          # 呼び出し元には返事をしてから落ちる
          {:stop, :link_lost, result, %{state | fails: fails}}
        else
          {:reply, result, %{state | fails: fails}}
        end
    end
  end

  def handle_call(:mode, _from, state) do
    {:reply, state.mode, state}
  end

  def handle_call({:set_frame_size, size}, _from, state) do
    {:reply, :ok, %{state | frame_size: size}}
  end

  ## 中だけで使う関数

  # 問い合わせを 1 回やってみる。壊れていたら、残りの回数だけやり直す
  defp attempt(state, type, payload, attempts_left) do
    seq = state.seq
    state = %{state | seq: next_seq(seq, 2)}

    case exchange(state, type, seq, payload, state.frame_size) do
      {:ok, %Frame{type: {:reply, ^type}, ack: ^seq} = reply} ->
        {{:ok, reply}, state}

      {:error, :handshake_timeout} = error ->
        # スレーブが応えていない。ビットの誤りではないので、やり直さない
        {error, state}

      other ->
        Stats.bump(classify(other))

        if attempts_left > 1 do
          Stats.bump(:retries)
          attempt(state, type, payload, attempts_left - 1)
        else
          {{:error, classify(other)}, state}
        end
    end
  end

  # 2 回転送して、2 回目に受けたフレーム（問い合わせへの返事のはず）を返す
  defp exchange(state, type, seq, payload, size) do
    request = Frame.encode(%Frame{type: type, seq: seq, payload: payload}, size)
    fetch = Frame.encode(%Frame{type: :nop, seq: next_seq(seq, 1)}, size)

    with {:ok, _previous} <- Bus.transfer(request, state.handshake_timeout),
         {:ok, rx} <- Bus.transfer(fetch, state.handshake_timeout) do
      Frame.decode(rx)
    end
  end

  # うまくいかなかった理由を、数えるための名前にする
  # マスタが受けたフレームが壊れていた（MISO の側）
  defp classify({:error, reason}) when reason in [:bad_crc, :bad_magic, :bad_length], do: :rx_bad
  # スレーブが受けたフレームが壊れていた（MOSI の側）
  defp classify({:ok, %Frame{type: :nak}}), do: :nak
  # CRC は合っているが、待っていた返事ではない
  defp classify({:ok, %Frame{}}), do: :unexpected_reply
  defp classify({:error, _reason}), do: :bus_error

  # seq は 16 ビットで一周する
  defp next_seq(seq, step), do: seq + step &&& 0xFFFF

  defp try_sync(state) do
    # 前の同期の返事と取り違えないように、毎回ちがう 4 バイトを送る
    nonce = <<:rand.uniform(0x1_0000_0000) - 1::32>>

    case exchange(state, :sync, 0, nonce, @sync_size) do
      {:ok, %Frame{type: {:reply, :sync}, payload: ^nonce}} ->
        Logger.info("link up")
        Stats.bump(:syncs)
        # :sync が seq 0、そのあとの :nop が seq 1 を使った
        %{state | mode: :up, seq: 2, fails: 0}

      other ->
        Logger.debug("sync failed: #{inspect(other, limit: 5)}")
        Process.send_after(self(), :sync, @sync_interval)
        state
    end
  end
end
