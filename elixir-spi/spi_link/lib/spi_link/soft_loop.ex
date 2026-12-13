defmodule SpiLink.SoftLoop do
  @moduledoc """
  比べるための測定。ESP32 の制御のループと同じ 1 kHz の周期を、Elixir のプロセスで回して、
  周期のずれを数える。

      SpiLink.SoftLoop.run(60)

  `Process.send_after/4` に `abs: true` を付けて、1 ミリ秒ごとの時刻を指定して自分に `:tick` を
  送る。届いたら `System.monotonic_time/1` で時刻を読み、前の回との間隔と、指定した時刻からの
  遅れを数える。集計の形は、ESP32 の側（`SpiLink.timing/0`）と同じ。
  """
  alias SpiLink.Frame

  @period_us 1_000

  @doc """
  `seconds` 秒のあいだ回して、集計を返す。

    * `:count` - 回った回数
    * `:missed` - 起きたときに、次の時刻をもう過ぎていた回数（その分の周期は飛ばす）
    * `:period_min_us`・`:period_max_us`・`:mean_dev_us` - 前の回からの間隔と、1000 µs からのずれ
    * `:latency_mean_us`・`:latency_max_us` - 指定した時刻から、起きるまでの遅れ
    * `:period_hist`・`:latency_hist` - 度数の表（区分は `SpiLink.Frame.hist_labels/0`）
  """
  @spec run(pos_integer(), keyword()) :: map()
  def run(seconds, opts \\ []) when is_integer(seconds) and seconds > 0 do
    priority = Keyword.get(opts, :priority, :normal)

    task =
      Task.async(fn ->
        Process.flag(:priority, priority)
        measure(seconds)
      end)

    Task.await(task, seconds * 1_000 + 10_000)
  end

  defp measure(seconds) do
    first_ms = System.monotonic_time(:millisecond) + 2
    Process.send_after(self(), :tick, first_ms, abs: true)

    loop(%{
      deadline_ms: first_ms,
      stop_ms: first_ms + seconds * 1_000,
      prev_us: nil,
      count: 0,
      missed: 0,
      period_min: nil,
      period_max: 0,
      dev_sum: 0,
      latency_max: 0,
      latency_sum: 0,
      period_hist: List.duplicate(0, 10),
      latency_hist: List.duplicate(0, 10)
    })
  end

  defp loop(state) do
    receive do
      :tick ->
        now_us = System.monotonic_time(:microsecond)
        now_ms = Integer.floor_div(now_us, 1_000)
        state = record(state, now_us)

        # 次の時刻。もう過ぎていたら、その分は飛ばして数える
        next_ms = state.deadline_ms + 1
        skipped = max(now_ms + 1 - next_ms, 0)
        next_ms = next_ms + skipped
        state = %{state | deadline_ms: next_ms, prev_us: now_us, missed: state.missed + skipped}

        if next_ms >= state.stop_ms do
          finish(state)
        else
          Process.send_after(self(), :tick, next_ms, abs: true)
          loop(state)
        end
    end
  end

  # 最初の回は、前の回が無いので数えない
  defp record(%{prev_us: nil} = state, _now_us), do: state

  defp record(state, now_us) do
    period = now_us - state.prev_us
    dev = abs(period - @period_us)
    latency = max(now_us - state.deadline_ms * 1_000, 0)

    %{
      state
      | count: state.count + 1,
        period_min: min(state.period_min || period, period),
        period_max: max(state.period_max, period),
        dev_sum: state.dev_sum + dev,
        latency_max: max(state.latency_max, latency),
        latency_sum: state.latency_sum + latency,
        period_hist: List.update_at(state.period_hist, Frame.hist_bin(dev), &(&1 + 1)),
        latency_hist: List.update_at(state.latency_hist, Frame.hist_bin(latency), &(&1 + 1))
    }
  end

  defp finish(state) do
    %{
      count: state.count,
      missed: state.missed,
      period_min_us: state.period_min,
      period_max_us: state.period_max,
      mean_dev_us: mean(state.dev_sum, state.count),
      latency_mean_us: mean(state.latency_sum, state.count),
      latency_max_us: state.latency_max,
      period_hist: state.period_hist,
      latency_hist: state.latency_hist
    }
  end

  defp mean(_sum, 0), do: nil
  defp mean(sum, count), do: Float.round(sum / count, 3)
end
