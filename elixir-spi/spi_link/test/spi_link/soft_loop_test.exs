defmodule SpiLink.SoftLoopTest do
  use ExUnit.Case, async: true

  alias SpiLink.SoftLoop

  test "1 秒回すと、数えた回数と飛ばした回数の合計が、ほぼ 1000 になる" do
    result = SoftLoop.run(1)

    assert (result.count + result.missed) in 990..1000
    assert Enum.sum(result.period_hist) == result.count
    assert Enum.sum(result.latency_hist) == result.count
    assert result.period_min_us <= result.period_max_us
  end
end
