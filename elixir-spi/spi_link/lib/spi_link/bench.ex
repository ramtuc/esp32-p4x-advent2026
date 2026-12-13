defmodule SpiLink.Bench do
  @moduledoc """
  測定用。`:echo` のフレームを続けて流し、誤りと速さを数える。

  Link を通さずに Bus を直接使う。転送のたびに新しい `:echo` を送り、同じ転送で届く
  「1 つ前の `:echo` への返事」を確かめる（返事を取りに行くだけの `:nop` の転送がない）。

      SpiLink.Bench.run(1000, 1024)       # 1024 バイトの転送を 1000 回
      SpiLink.Bench.sweep()               # クロックを変えながら run/2
      SpiLink.Bench.hold(25_000_000, 60)  # 25 MHz で 60 秒流しつづける
      SpiLink.Bench.sweep_hold()          # 全部のクロックを 60 秒ずつ

  測っている間は、Monitor と Controller の問い合わせを止める。ESP32 から見ると、`:echo` の
  フレームが届きつづけているので、リンクは生きたまま（制御のループは、いまの設定で回りつづける）。
  """
  import Bitwise

  alias SpiLink.Bus
  alias SpiLink.Controller
  alias SpiLink.Frame
  alias SpiLink.Monitor
  alias SpiLink.Stats

  # Raspberry Pi 5 の SPI0 は、200 MHz を偶数で割ったクロックしか出せない（ドライバは、頼んだ値を
  # 超えない一番近い値にする）。ちょうど出せる値を並べてある
  @speeds [
    1_000_000,
    2_000_000,
    5_000_000,
    10_000_000,
    12_500_000,
    16_666_667,
    20_000_000,
    25_000_000,
    33_333_334,
    50_000_000
  ]

  # 状態（:status）を聞くときに戻す、確実に通るクロック
  @safe_speed 1_000_000

  # hold/3 が、時間を見る合間に続けて流す転送の回数
  @hold_chunk 200

  # 誤りの中身を残しておく件数（先頭から）
  @max_errors 100

  @doc """
  長さ `size` バイトの転送を `count` 回行い、結果を map で返す。

    * `:ok` - 返事が、送ったものと一致した
    * `:rx_bad` - マスタが受けたフレームが壊れていた（MISO の側の誤り）
    * `:nak` - スレーブが受けたフレームが壊れていた（MOSI の側の誤り）
    * `:mismatch` - CRC は合っているが、送ったものと違う
    * `:timeout` - ハンドシェイクが来なかった
    * `:errors` - 誤りが出た転送の中身（何回目か、始めてからのミリ秒、種類など。先頭の 100 件）
  """
  @spec run(pos_integer(), pos_integer(), pos_integer()) :: map()
  def run(count, size, timeout \\ 200)
      when is_integer(count) and count > 0 and rem(size, 4) == 0 and size >= 20 do
    quiet(fn -> run_count(count, size, timeout) end)
  end

  @doc """
  クロックを変えながら `run/2` をくり返す。前後で ESP32 の側のカウンタも読み、
  スレーブが数えた受信の誤り（`slave_rx_bad`）と転送の回数（`slave_trans`）を足して返す。
  """
  @spec sweep([pos_integer()], pos_integer(), pos_integer()) :: [map()]
  def sweep(speeds \\ @speeds, count \\ 1000, size \\ 1024) do
    for speed <- speeds do
      result = at_speed(speed, fn -> run_count(count, size, 200) end)
      IO.puts(format(result))
      result
    end
  end

  @doc """
  クロックを `speed_hz` にして、`seconds` 秒のあいだ `:echo` を流しつづける。終わったら 1 MHz に戻す。
  """
  @spec hold(pos_integer(), pos_integer(), pos_integer()) :: map()
  def hold(speed_hz, seconds \\ 60, size \\ 1024)
      when is_integer(speed_hz) and speed_hz > 0 and is_integer(seconds) and seconds > 0 and
             rem(size, 4) == 0 and size >= 20 do
    result = at_speed(speed_hz, fn -> run_for(seconds, size, 200) end)
    IO.puts(format(result))
    result
  end

  @doc "クロックを変えながら `hold/3` をくり返す"
  @spec sweep_hold([pos_integer()], pos_integer(), pos_integer()) :: [map()]
  def sweep_hold(speeds \\ @speeds, seconds \\ 60, size \\ 1024) do
    for speed <- speeds, do: hold(speed, seconds, size)
  end

  @doc "結果 1 件を 1 行の文字列にする"
  def format(result) do
    "#{result.speed_hz} Hz: ok=#{result.ok} rx_bad=#{result.rx_bad} nak=#{result.nak} " <>
      "mismatch=#{result.mismatch} timeout=#{result.timeout} " <>
      "slave_rx_bad=#{inspect(result.slave_rx_bad)} " <>
      "#{result.transfers_per_s} transfers/s #{result.kbytes_per_s} kB/s " <>
      "(master_trans=#{inspect(result.master_trans)} slave_trans=#{inspect(result.slave_trans)})"
  end

  # Monitor と Controller を止めて fun を実行し、再開する
  defp quiet(fun) do
    Monitor.pause()
    Controller.pause()

    try do
      fun.()
    after
      Controller.resume()
      Monitor.resume()
    end
  end

  # クロックを speed にして fun を実行し、1 MHz に戻す。前後で、スレーブのカウンタと、
  # 制御のループの周期のずれ（ESP32 が測った値）を読む
  defp at_speed(speed, fun) do
    quiet(fn ->
      before = counters()
      timing_reset = SpiLink.timing(:reset)
      :ok = Bus.set_speed(speed)
      result = fun.()
      :ok = Bus.set_speed(@safe_speed)
      timing = if timing_reset == :ok, do: SpiLink.timing(), else: {:error, timing_reset}
      later = counters()

      Map.merge(result, %{
        speed_hz: speed,
        slave_rx_bad: diff(later.slave_rx_bad, before.slave_rx_bad),
        # 前後の問い合わせの分も入るが、マスタとスレーブで同じだけ増える。
        # 2 つが同じなら、スレーブが受けそこねた転送は無い
        slave_trans: diff(later.slave_trans, before.slave_trans),
        master_trans: diff(later.master_trans, before.master_trans),
        timing: timing
      })
    end)
  end

  defp run_count(count, size, timeout) do
    started = now_us()
    acc = stream(new_acc(started), count, size, timeout)
    elapsed_us = now_us() - started

    # 0 回目は送るだけなので、転送の回数は count + 1
    summary(acc, count, count + 1, size, elapsed_us)
  end

  # seconds 秒たつまで、@hold_chunk 回ずつ流す
  defp run_for(seconds, size, timeout) do
    started = now_us()
    deadline = started + seconds * 1_000_000
    {acc, chunks} = run_until(new_acc(started), 0, deadline, size, timeout)
    elapsed_us = now_us() - started

    summary(acc, chunks * @hold_chunk, chunks * (@hold_chunk + 1), size, elapsed_us)
  end

  defp run_until(acc, chunks, deadline, size, timeout) do
    if now_us() >= deadline do
      {acc, chunks}
    else
      acc = stream(acc, @hold_chunk, size, timeout)
      run_until(acc, chunks + 1, deadline, size, timeout)
    end
  end

  # :echo を count + 1 回流して、数えた結果を返す。
  # 0 回目は送るだけ（確かめる返事がまだ無い）。返事を数えるのは 1〜count 回目
  defp stream(acc, count, size, timeout) do
    payload_len = size - Frame.overhead()

    # ペイロードは、先頭 4 バイトが回数、残りは乱数（1 回の stream のあいだ同じもの）
    filler = :rand.bytes(payload_len - 4)

    {acc, _previous} =
      Enum.reduce(0..count, {acc, nil}, fn i, {acc, previous} ->
        seq = i &&& 0xFFFF
        payload = <<i::32, filler::binary>>
        tx = Frame.encode(%Frame{type: :echo, seq: seq, payload: payload}, size)
        acc = %{acc | n: acc.n + 1}

        case Bus.transfer(tx, timeout) do
          {:ok, rx} ->
            {judge(acc, rx, previous), {seq, payload}}

          {:error, reason} ->
            # 次の転送で届くのは、この回への返事ではない
            {note(acc, :timeout, fn -> %{reason: reason} end), nil}
        end
      end)

    acc
  end

  # n = 始めてからの転送の回数、errors = 誤りの中身（新しい物が先頭）
  defp new_acc(started) do
    %{ok: 0, rx_bad: 0, nak: 0, mismatch: 0, timeout: 0, n: 0, errors: [], started: started}
  end

  # judged = 返事を確かめた回数、transfers = 転送の回数
  defp summary(acc, judged, transfers, size, elapsed_us) do
    acc
    |> Map.take([:ok, :rx_bad, :nak, :mismatch, :timeout])
    |> Map.merge(%{
      count: judged,
      size: size,
      elapsed_ms: div(elapsed_us, 1000),
      transfers_per_s: round(transfers * 1_000_000 / elapsed_us),
      # 片方向の、フレーム全体（ヘッダと CRC を含む）の速さ
      kbytes_per_s: round(transfers * size * 1_000 / elapsed_us),
      errors: Enum.reverse(acc.errors)
    })
  end

  defp now_us, do: System.monotonic_time(:microsecond)

  # 最初の転送では、確かめる相手がない
  defp judge(acc, _rx, nil), do: acc

  defp judge(acc, rx, {seq, payload}) do
    case Frame.decode(rx) do
      {:ok, %Frame{type: {:reply, :echo}, ack: ^seq, payload: ^payload}} ->
        %{acc | ok: acc.ok + 1}

      {:ok, %Frame{type: :nak, payload: reason}} ->
        note(acc, :nak, fn -> %{reason: reason} end)

      {:ok, %Frame{} = frame} ->
        # CRC は合っている。どの回への返事が届いたのかを残す
        note(acc, :mismatch, fn ->
          %{
            type: frame.type,
            seq: frame.seq,
            ack: frame.ack,
            expected_ack: seq,
            echo_of: echo_index(frame.payload),
            expected_echo_of: echo_index(payload)
          }
        end)

      {:error, reason} ->
        note(acc, :rx_bad, fn -> Map.put(compare(rx, payload), :reason, reason) end)
    end
  end

  # 数える。中身は、先頭の @max_errors 件だけ残す（detail は、残すときだけ計算する）
  defp note(acc, kind, detail) do
    acc = Map.update!(acc, kind, &(&1 + 1))

    if length(acc.errors) < @max_errors do
      entry =
        Map.merge(detail.(), %{
          kind: kind,
          # 始めてから何回目の転送か、何ミリ秒たっていたか
          n: acc.n,
          t_ms: div(now_us() - acc.started, 1000)
        })

      # config の bench_verbose: true で、誤りが出たその場で 1 行出す（長い測定の途中経過を見るため）
      if Application.get_env(:spi_link, :bench_verbose, false) do
        IO.puts("bench error: #{inspect(entry, limit: :infinity)}")
      end

      %{acc | errors: [entry | acc.errors]}
    else
      acc
    end
  end

  defp echo_index(<<i::32, _rest::binary>>), do: i
  defp echo_index(_payload), do: nil

  # 受けたバイト列のペイロードの所を、届くはずだった物と比べる
  defp compare(rx, expected) do
    len = byte_size(expected)

    case rx do
      <<head::binary-size(12), got::binary-size(len), _rest::binary>> ->
        pairs = Enum.zip(:binary.bin_to_list(got), :binary.bin_to_list(expected))
        diffs = for {{a, b}, i} <- Enum.with_index(pairs), a != b, do: {i, bxor(a, b)}

        %{
          head: Base.encode16(head),
          bad_bytes: length(diffs),
          bad_bits: diffs |> Enum.map(fn {_i, x} -> popcount(x) end) |> Enum.sum(),
          first_bad: Enum.take(diffs, 4)
        }

      _short ->
        %{head: Base.encode16(binary_part(rx, 0, min(12, byte_size(rx))))}
    end
  end

  defp popcount(0), do: 0
  defp popcount(x), do: (x &&& 1) + popcount(x >>> 1)

  # スレーブのカウンタと、マスタが数えた転送の回数（聞けなかったら nil）
  defp counters do
    case SpiLink.status() do
      {:ok, status} ->
        %{
          slave_rx_bad: status.rx_bad_crc + status.rx_bad_magic + status.rx_bad_len,
          slave_trans: status.trans_total,
          master_trans: Map.get(Stats.get(), :transfers, 0)
        }

      {:error, _reason} ->
        %{slave_rx_bad: nil, slave_trans: nil, master_trans: nil}
    end
  end

  defp diff(nil, _before), do: nil
  defp diff(_after, nil), do: nil
  defp diff(later, before), do: later - before
end
