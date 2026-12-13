defmodule SpiLink.Stats do
  @moduledoc """
  出来事を数えるだけのプロセス（Agent）。

  スーパーバイザの子の先頭に置く。Bus や Link が落ちて作り直されても、このプロセスは
  そのままなので、数字（何回作り直したか、誤りが何回あったか）が残る。
  """
  use Agent

  def start_link(_opts) do
    Agent.start_link(fn -> %{} end, name: __MODULE__)
  end

  @doc "`key` のカウンタを `n` 増やす"
  def bump(key, n \\ 1) do
    Agent.update(__MODULE__, fn counts -> Map.update(counts, key, n, &(&1 + n)) end)
  end

  @doc "いまの数字を map で返す"
  def get do
    Agent.get(__MODULE__, & &1)
  end

  @doc "数字を全部 0 に戻す"
  def reset do
    Agent.update(__MODULE__, fn _counts -> %{} end)
  end
end
