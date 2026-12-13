defmodule SpiLink.Desired do
  @moduledoc """
  ESP32 に持たせたい設定（目標値・ゲインなど）を覚えておくプロセス（Agent）。

  スーパーバイザの子の先頭のほうに置く。Bus や Link、Controller が落ちて作り直されても、
  このプロセスはそのままなので、「何を設定してあったか」が残る。ESP32 が再起動して設定を
  忘れたときも、ここにある物を送り直せばよい。

  設定を変えるたびに、世代（`gen`）を 1 つ進める。ESP32 は受け取った設定を世代ごと覚えていて、
  状態を聞かれると返してくる。
  """
  use Agent

  @defaults %{target: 0.0, kp: 2.0, ki: 20.0, tau_ms: 200, failsafe_ms: 300}
  @keys Map.keys(@defaults)

  def start_link(opts) do
    config =
      @defaults
      |> Map.merge(Map.new(Keyword.take(opts, @keys)))
      |> Map.put(:gen, 1)

    Agent.start_link(fn -> config end, name: __MODULE__)
  end

  @doc "いまの望む設定"
  @spec get() :: SpiLink.Frame.config()
  def get do
    Agent.get(__MODULE__, & &1)
  end

  @doc "設定の一部を変えて、世代を進める。新しい設定を返す"
  @spec put(map()) :: SpiLink.Frame.config()
  def put(changes) when is_map(changes) do
    changes = Map.take(changes, @keys)

    Agent.get_and_update(__MODULE__, fn config ->
      config = config |> Map.merge(changes) |> Map.update!(:gen, &next_gen/1)
      {config, config}
    end)
  end

  # 世代は 32 ビット。0 は「ESP32 がまだ設定をもらっていない」の意味なので、飛ばす
  defp next_gen(0xFFFF_FFFF), do: 1
  defp next_gen(gen), do: gen + 1
end
