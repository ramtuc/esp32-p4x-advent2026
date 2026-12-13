defmodule SpiLink.Monitor do
  @moduledoc """
  決まった間隔で ESP32 の状態（`:status`）を聞きに行くプロセス。

  つながっている・切れた・戻った、の変わり目をログに出す。測定のあいだは `pause/0` で止める。
  """
  use GenServer
  require Logger

  def start_link(opts) do
    GenServer.start_link(__MODULE__, opts, name: __MODULE__)
  end

  @doc "最後に取れた状態（まだ無ければ nil）"
  def last do
    GenServer.call(__MODULE__, :last)
  end

  @doc "聞きに行くのを止める"
  def pause do
    GenServer.call(__MODULE__, {:paused, true})
  end

  @doc "聞きに行くのを再開する"
  def resume do
    GenServer.call(__MODULE__, {:paused, false})
  end

  @impl true
  def init(opts) do
    interval = Keyword.get(opts, :interval, 1_000)
    Process.send_after(self(), :poll, interval)
    {:ok, %{interval: interval, paused: false, last: nil, alive: nil}}
  end

  @impl true
  def handle_call(:last, _from, state) do
    {:reply, state.last, state}
  end

  def handle_call({:paused, paused}, _from, state) do
    {:reply, :ok, %{state | paused: paused}}
  end

  @impl true
  def handle_info(:poll, state) do
    Process.send_after(self(), :poll, state.interval)

    if state.paused do
      {:noreply, state}
    else
      {:noreply, poll(state)}
    end
  end

  defp poll(state) do
    case SpiLink.status() do
      {:ok, status} ->
        if state.alive != true do
          Logger.info(
            "ESP32 is answering: uptime #{status.uptime_ms} ms, " <>
              "reset reason #{status.reset_reason}"
          )
        end

        %{state | last: status, alive: true}

      {:error, reason} ->
        if state.alive != false do
          Logger.warning("ESP32 is not answering: #{inspect(reason)}")
        end

        %{state | alive: false}
    end
  end
end
