defmodule SpiLink.Frame do
  @moduledoc """
  SPI の 1 回の転送で送るフレームを、組み立てる・読み解く。プロセスを持たない、ただの関数の集まり。

  フレームの形（数値はリトルエンディアン。ESP32 側の `spi_slave_link_main.c` と同じ）:

      0       magic    0x5A 0xA5
      2       type     下の表
      3       flags    いまは 0
      4       seq      送る側の通し番号（16 ビット）
      6       ack      相手から最後に正しく受け取ったフレームの seq（まだ無いときは 0xFFFF）
      8       len      ペイロードのバイト数
      10      rsv      0
      12      payload  len バイト
      12+len  crc32    先頭から payload の終わりまでの CRC-32
      そのあと転送の終わりまでは 0 で埋める

  type:

      マスタ → スレーブ   0x00 :nop    0x01 :echo    0x02 :status    0x03 :fault    0x04 :sync
                          0x05 :config（制御の設定）    0x06 :control（制御の状態・周期のずれ）
      スレーブ → マスタ   上に 0x80 を足したもの（{:reply, :echo} など）、0xFF :nak
  """

  @header_len 12
  @crc_len 4
  @ack_none 0xFFFF

  defstruct type: :nop, flags: 0, seq: 0, ack: @ack_none, payload: <<>>

  @type request_type :: :nop | :echo | :status | :fault | :sync | :config | :control

  @typedoc "制御の設定。`gen` は設定の世代（マスタが付ける通し番号。ESP32 は起動すると 0 に戻る）"
  @type config :: %{
          gen: pos_integer(),
          target: float(),
          kp: float(),
          ki: float(),
          tau_ms: pos_integer(),
          failsafe_ms: pos_integer()
        }

  @typedoc "周期のずれの集計の組。リンクがある間（`:linked`）と、リンクを失っている間（`:lost`）"
  @type timing_set :: :linked | :lost
  @type frame_type :: request_type() | {:reply, request_type()} | :nak | {:unknown, byte()}
  @type t :: %__MODULE__{
          type: frame_type(),
          flags: byte(),
          seq: 0..0xFFFF,
          ack: 0..0xFFFF,
          payload: binary()
        }

  @doc "ヘッダと CRC を合わせた長さ（バイト）。転送の長さからこれを引いた分がペイロードに使える"
  def overhead, do: @header_len + @crc_len

  @doc "「まだ何も受け取っていない」ときの ack の値"
  def ack_none, do: @ack_none

  @doc """
  フレームを、長さ `size` バイトのバイナリにする。`size` は 4 の倍数（ESP32 の DMA の決まり）。
  """
  @spec encode(t(), pos_integer()) :: binary()
  def encode(%__MODULE__{} = frame, size)
      when is_integer(size) and rem(size, 4) == 0 and size >= @header_len + @crc_len do
    len = byte_size(frame.payload)

    if @header_len + len + @crc_len > size do
      raise ArgumentError, "payload (#{len} bytes) does not fit in a #{size}-byte transfer"
    end

    body =
      <<0x5A, 0xA5, type_to_byte(frame.type), frame.flags, frame.seq::little-16,
        frame.ack::little-16, len::little-16, 0::16, frame.payload::binary>>

    crc = :erlang.crc32(body)
    pad = size - byte_size(body) - @crc_len

    <<body::binary, crc::little-32, 0::size(pad)-unit(8)>>
  end

  @doc """
  受け取ったバイナリを読み解く。

  1 つ目の節は、magic・ヘッダ・ペイロード・CRC を 1 つのパターンで切り出す。`len` はパターンの
  途中で決まり、すぐ後ろの `binary-size(len)` で使われる。
  """
  @spec decode(binary()) :: {:ok, t()} | {:error, :bad_magic | :bad_length | :bad_crc}
  def decode(
        <<0x5A, 0xA5, type, flags, seq::little-16, ack::little-16, len::little-16, _rsv::16,
          payload::binary-size(len), crc::little-32, _pad::binary>> = bin
      ) do
    if :erlang.crc32(binary_part(bin, 0, @header_len + len)) == crc do
      {:ok,
       %__MODULE__{
         type: type_from_byte(type),
         flags: flags,
         seq: seq,
         ack: ack,
         payload: payload
       }}
    else
      {:error, :bad_crc}
    end
  end

  # magic は合っているのに上の形にならない = len が残りの長さに収まらない
  def decode(<<0x5A, 0xA5, _rest::binary>>), do: {:error, :bad_length}
  def decode(bin) when is_binary(bin), do: {:error, :bad_magic}

  @doc "`:status` への返事のペイロード（28 バイト）を map にする"
  @spec decode_status(binary()) :: {:ok, map()} | {:error, :bad_status}
  def decode_status(
        <<uptime_ms::little-32, trans_total::little-32, rx_ok::little-32, rx_bad_crc::little-32,
          rx_bad_magic::little-32, rx_bad_len::little-32, last_bytes::little-16, reset_reason,
          fault_kind>>
      ) do
    {:ok,
     %{
       uptime_ms: uptime_ms,
       trans_total: trans_total,
       rx_ok: rx_ok,
       rx_bad_crc: rx_bad_crc,
       rx_bad_magic: rx_bad_magic,
       rx_bad_len: rx_bad_len,
       last_bytes: last_bytes,
       reset_reason: reset_reason,
       fault: fault_from_byte(fault_kind)
     }}
  end

  def decode_status(_other), do: {:error, :bad_status}

  @doc """
  `:fault`（わざと壊す）のペイロードを作る。

    * `:corrupt` - 次の `count` 個のフレームの 1 ビットを反転して送らせる
    * `:stall` - 次の `count` 回、用意の前に `param` ミリ秒待たせる
    * `:restart` - 返事を渡したあと、ESP32 を再起動させる
  """
  @spec fault_payload(:corrupt | :stall | :restart, 0..0xFFFF, 0..0xFFFF) :: binary()
  def fault_payload(kind, count \\ 1, param \\ 0) do
    <<fault_to_byte(kind), count::little-16, param::little-16>>
  end

  @doc """
  制御の設定を、`:config` のペイロード（20 バイト）にする。

  ESP32 は、制御の状態の返事（`decode_control/1` の `:config_bin`）に、いま効いている設定を
  同じ 20 バイトで入れてくる。望む設定と同じかどうかは、このバイナリどうしを比べれば分かる。
  """
  @spec config_payload(config()) :: binary()
  def config_payload(%{gen: gen, target: target, kp: kp, ki: ki} = config) do
    <<gen::little-32, target::little-float-32, kp::little-float-32, ki::little-float-32,
      config.tau_ms::little-16, config.failsafe_ms::little-16>>
  end

  @doc "`config_payload/1` の逆。`:config` への返事（いま効いている設定）を map にする"
  @spec decode_config(binary()) :: {:ok, config()} | {:error, :bad_config}
  def decode_config(
        <<gen::little-32, target::little-float-32, kp::little-float-32, ki::little-float-32,
          tau_ms::little-16, failsafe_ms::little-16>>
      ) do
    {:ok, %{gen: gen, target: target, kp: kp, ki: ki, tau_ms: tau_ms, failsafe_ms: failsafe_ms}}
  end

  def decode_config(_other), do: {:error, :bad_config}

  @doc """
  `:control`（制御の状態・周期のずれを聞く）のペイロードを作る。

    * `:state` - 制御の状態
    * `{:timing, set}` - 周期のずれの集計
    * `{:period_hist, set}` - 周期のずれ（|間隔 − 1000 µs|）の度数
    * `{:latency_hist, set}` - タイマのアラームからループが動き出すまでの遅れの度数
    * `:reset_timing` - 集計を 0 に戻す
  """
  @spec control_query(
          :state
          | :reset_timing
          | {:timing | :period_hist | :latency_hist, timing_set()}
        ) :: binary()
  def control_query(:state), do: <<0, 0>>
  def control_query({:timing, set}), do: <<1, set_to_byte(set)>>
  def control_query({:period_hist, set}), do: <<2, set_to_byte(set)>>
  def control_query({:latency_hist, set}), do: <<3, set_to_byte(set)>>
  def control_query(:reset_timing), do: <<4, 0>>

  @doc """
  `:control` への返事のペイロードを読み解く。先頭の 1 バイト（何への返事か）で節が分かれる。
  """
  @spec decode_control(binary()) ::
          {:ok, map()} | {:ok, [non_neg_integer()]} | :ok | {:error, :bad_control}
  # 制御の状態。flags は、下のビットから failsafe、link
  def decode_control(
        <<0, _set, 0, 0, config_bin::binary-size(20), _::6, link::1, failsafe::1, _rsv,
          failsafe_count::little-16, y::little-float-32, u::little-float-32, loops::little-32,
          overruns::little-32>>
      ) do
    with {:ok, config} <- decode_config(config_bin) do
      {:ok,
       %{
         config: config,
         config_bin: config_bin,
         failsafe?: failsafe == 1,
         link?: link == 1,
         failsafe_count: failsafe_count,
         y: y,
         u: u,
         loops: loops,
         overruns: overruns
       }}
    else
      _error -> {:error, :bad_control}
    end
  end

  # 周期のずれの集計。時間は µs
  def decode_control(
        <<1, set, 0, 0, count::little-32, period_min::little-16, period_max::little-16,
          dev_sum::little-32, latency_max::little-16, _rsv::16, latency_sum::little-32>>
      ) do
    {:ok,
     %{
       set: set_from_byte(set),
       count: count,
       period_min_us: period_min,
       period_max_us: period_max,
       mean_dev_us: mean(dev_sum, count),
       latency_mean_us: mean(latency_sum, count),
       latency_max_us: latency_max
     }}
  end

  # 度数の表。32 ビットの数が 10 個並んでいるので、内包表記で 1 つずつ取り出す
  def decode_control(<<what, _set, 0, 0, bins::binary-size(40)>>) when what in [2, 3] do
    {:ok, for(<<n::little-32 <- bins>>, do: n)}
  end

  def decode_control(<<4, _set, 0, 0>>), do: :ok
  def decode_control(_other), do: {:error, :bad_control}

  @doc "度数の表の区分（µs）。`decode_control/1` が返すリストと同じ順"
  @spec hist_labels() :: [String.t()]
  def hist_labels do
    ["0", "1", "2-4", "5-9", "10-19", "20-49", "50-99", "100-199", "200-499", "500-"]
  end

  @doc "度数の表の区分の境目（µs）。`us` がどの区分に入るかを 0 から数えて返す"
  @spec hist_bin(non_neg_integer()) :: 0..9
  def hist_bin(us) when is_integer(us) and us >= 0 do
    Enum.count([1, 2, 5, 10, 20, 50, 100, 200, 500], &(us >= &1))
  end

  defp mean(_sum, 0), do: nil
  defp mean(sum, count), do: Float.round(sum / count, 3)

  defp set_to_byte(:linked), do: 0
  defp set_to_byte(:lost), do: 1

  defp set_from_byte(0), do: :linked
  defp set_from_byte(_), do: :lost

  defp type_to_byte(:nop), do: 0x00
  defp type_to_byte(:echo), do: 0x01
  defp type_to_byte(:status), do: 0x02
  defp type_to_byte(:fault), do: 0x03
  defp type_to_byte(:sync), do: 0x04
  defp type_to_byte(:config), do: 0x05
  defp type_to_byte(:control), do: 0x06
  defp type_to_byte({:reply, type}), do: 0x80 + type_to_byte(type)
  defp type_to_byte(:nak), do: 0xFF

  defp type_from_byte(0x00), do: :nop
  defp type_from_byte(0x01), do: :echo
  defp type_from_byte(0x02), do: :status
  defp type_from_byte(0x03), do: :fault
  defp type_from_byte(0x04), do: :sync
  defp type_from_byte(0x05), do: :config
  defp type_from_byte(0x06), do: :control
  defp type_from_byte(0xFF), do: :nak
  defp type_from_byte(byte) when byte in 0x80..0x86, do: {:reply, type_from_byte(byte - 0x80)}
  defp type_from_byte(byte), do: {:unknown, byte}

  defp fault_to_byte(:corrupt), do: 1
  defp fault_to_byte(:stall), do: 2
  defp fault_to_byte(:restart), do: 3

  defp fault_from_byte(0), do: :none
  defp fault_from_byte(1), do: :corrupt
  defp fault_from_byte(2), do: :stall
  defp fault_from_byte(3), do: :restart
  defp fault_from_byte(byte), do: {:unknown, byte}
end
