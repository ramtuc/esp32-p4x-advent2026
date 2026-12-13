defmodule SpiLink.FrameTest do
  use ExUnit.Case, async: true

  alias SpiLink.Frame

  # Python の zlib.crc32 で作った見本（Elixir とは別の実装の CRC-32 と合うことを確かめる）
  # type = :echo、seq = 1、ack = 0xFFFF、payload = "hello"、長さ 32 バイト
  @echo_hello Base.decode16!("5AA501000100FFFF0500000068656C6C6FF5CBFBA50000000000000000000000")
  # type = {:reply, :nop}、seq = 0、ack = 0xFFFF、payload なし、長さ 16 バイト
  @idle_reply Base.decode16!("5AA580000000FFFF00000000490716E5")

  describe "encode/2" do
    test "見本と同じバイト列になる" do
      frame = %Frame{type: :echo, seq: 1, payload: "hello"}
      assert Frame.encode(frame, 32) == @echo_hello

      frame = %Frame{type: {:reply, :nop}, seq: 0}
      assert Frame.encode(frame, 16) == @idle_reply
    end

    test "長さは指定したとおりで、余りは 0 で埋まる" do
      bin = Frame.encode(%Frame{type: :status, seq: 7}, 64)
      assert byte_size(bin) == 64
      assert binary_part(bin, 16, 48) == :binary.copy(<<0>>, 48)
    end

    test "ペイロードが入りきらないときは例外" do
      assert_raise ArgumentError, fn ->
        Frame.encode(%Frame{type: :echo, payload: :binary.copy("x", 49)}, 64)
      end
    end
  end

  describe "decode/1" do
    test "見本を読み解ける" do
      assert {:ok, %Frame{type: :echo, seq: 1, ack: 0xFFFF, payload: "hello"}} =
               Frame.decode(@echo_hello)

      assert {:ok, %Frame{type: {:reply, :nop}, seq: 0, payload: ""}} = Frame.decode(@idle_reply)
    end

    test "encode したものは decode で元に戻る" do
      frame = %Frame{type: {:reply, :echo}, seq: 0xFFFE, ack: 0x1234, payload: <<1, 2, 3, 4>>}
      assert Frame.decode(Frame.encode(frame, 64)) == {:ok, frame}
    end

    test "1 ビットでも変わると :bad_crc" do
      <<head::binary-size(12), byte, rest::binary>> = @echo_hello
      broken = <<head::binary, Bitwise.bxor(byte, 0x01), rest::binary>>
      assert Frame.decode(broken) == {:error, :bad_crc}
    end

    test "magic が違うと :bad_magic" do
      assert Frame.decode(:binary.copy(<<0>>, 64)) == {:error, :bad_magic}
      assert Frame.decode(:binary.copy(<<0xFF>>, 64)) == {:error, :bad_magic}
    end

    test "len が残りの長さに収まらないと :bad_length" do
      <<head::binary-size(8), _len::16, rest::binary>> = @echo_hello
      broken = <<head::binary, 0xFFFF::16, rest::binary>>
      assert Frame.decode(broken) == {:error, :bad_length}
    end
  end

  describe "decode_status/1" do
    test "28 バイトを map にする" do
      payload =
        <<1000::little-32, 20::little-32, 18::little-32, 1::little-32, 0::little-32, 1::little-32,
          64::little-16, 1, 0>>

      assert {:ok, status} = Frame.decode_status(payload)
      assert status.uptime_ms == 1000
      assert status.trans_total == 20
      assert status.rx_ok == 18
      assert status.rx_bad_crc == 1
      assert status.rx_bad_len == 1
      assert status.last_bytes == 64
      assert status.reset_reason == 1
      assert status.fault == :none
    end

    test "長さが違うと :bad_status" do
      assert Frame.decode_status(<<1, 2, 3>>) == {:error, :bad_status}
    end
  end

  test "fault_payload/3 は 5 バイト" do
    assert Frame.fault_payload(:stall, 1, 1000) == <<2, 1, 0, 0xE8, 0x03>>
    assert Frame.fault_payload(:restart) == <<3, 1, 0, 0, 0>>
  end

  # 下の見本は、Python の struct.pack で作った（C の構造体と同じ並び）
  # struct.pack("<IfffHH", 3, 10.0, 2.0, 20.0, 200, 300)
  @config %{gen: 3, target: 10.0, kp: 2.0, ki: 20.0, tau_ms: 200, failsafe_ms: 300}
  @config_bin Base.decode16!("0300000000002041000000400000A041C8002C01")

  describe "制御の設定" do
    test "config_payload/1 は見本と同じ 20 バイト" do
      assert Frame.config_payload(@config) == @config_bin
    end

    test "decode_config/1 で元に戻る" do
      assert Frame.decode_config(@config_bin) == {:ok, @config}
      assert Frame.decode_config(<<1, 2, 3>>) == {:error, :bad_config}
    end

    test ":config と :control のフレームを組み立てて、読み解ける" do
      frame = %Frame{type: :config, seq: 9, payload: @config_bin}
      assert <<0x5A, 0xA5, 0x05, _rest::binary>> = bin = Frame.encode(frame, 64)
      assert Frame.decode(bin) == {:ok, frame}

      reply = %Frame{type: {:reply, :control}, seq: 1, ack: 9, payload: <<4, 0, 0, 0>>}
      assert <<0x5A, 0xA5, 0x86, _rest::binary>> = bin = Frame.encode(reply, 64)
      assert Frame.decode(bin) == {:ok, reply}
    end
  end

  describe "decode_control/1" do
    test "制御の状態（flags = 0x02: リンクあり、フェイルセーフではない）" do
      payload =
        Base.decode16!(
          "000000000300000000002041000000400000A041C8002C01" <>
            "02000100000018410000444140E2010000000000"
        )

      assert {:ok, control} = Frame.decode_control(payload)
      assert control.config == @config
      assert control.config_bin == @config_bin
      assert control.link? == true
      assert control.failsafe? == false
      assert control.failsafe_count == 1
      assert control.y == 9.5
      assert control.u == 12.25
      assert control.loops == 123_456
      assert control.overruns == 0
    end

    test "フェイルセーフ中（flags = 0x01）" do
      payload =
        <<0, 0, 0, 0, @config_bin::binary, 0x01, 0, 2::little-16, 0.0::little-float-32,
          0.0::little-float-32, 5000::little-32, 0::little-32>>

      assert {:ok, %{failsafe?: true, link?: false, failsafe_count: 2}} =
               Frame.decode_control(payload)
    end

    test "周期のずれの集計" do
      payload = Base.decode16!("01010000E8030000E603EB03FA0000000E00000028230000")

      assert Frame.decode_control(payload) ==
               {:ok,
                %{
                  set: :lost,
                  count: 1000,
                  period_min_us: 998,
                  period_max_us: 1003,
                  mean_dev_us: 0.25,
                  latency_mean_us: 9.0,
                  latency_max_us: 14
                }}
    end

    test "度数の表は 10 個の数のリスト" do
      bins = for n <- 1..10, into: <<>>, do: <<n * 100::little-32>>

      assert Frame.decode_control(<<2, 0, 0, 0, bins::binary>>) ==
               {:ok, [100, 200, 300, 400, 500, 600, 700, 800, 900, 1000]}
    end

    test "集計を 0 に戻す指示への返事と、形が違うもの" do
      assert Frame.decode_control(<<4, 0, 0, 0>>) == :ok
      assert Frame.decode_control(<<9, 9>>) == {:error, :bad_control}
    end
  end

  test "control_query/1" do
    assert Frame.control_query(:state) == <<0, 0>>
    assert Frame.control_query({:timing, :lost}) == <<1, 1>>
    assert Frame.control_query({:period_hist, :linked}) == <<2, 0>>
    assert Frame.control_query({:latency_hist, :lost}) == <<3, 1>>
    assert Frame.control_query(:reset_timing) == <<4, 0>>
  end

  test "hist_bin/1 は、ESP32 の側と同じ区分" do
    assert Enum.map(
             [0, 1, 2, 4, 5, 9, 10, 19, 20, 49, 50, 99, 100, 199, 200, 499, 500, 9999],
             &Frame.hist_bin/1
           ) ==
             [0, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9]

    assert length(Frame.hist_labels()) == 10
  end
end
