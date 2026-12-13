defmodule SpiLink.DesiredTest do
  use ExUnit.Case

  alias SpiLink.Desired

  setup do
    start_supervised!({Desired, target: 10.0, kp: 2.0})
    :ok
  end

  test "起動したときは、渡した値と既定の値で、世代は 1" do
    assert Desired.get() ==
             %{gen: 1, target: 10.0, kp: 2.0, ki: 20.0, tau_ms: 200, failsafe_ms: 300}
  end

  test "変えるたびに世代が進む" do
    assert %{gen: 2, target: 25.0, kp: 2.0} = Desired.put(%{target: 25.0})
    assert %{gen: 3, target: 25.0, kp: 1.0, ki: 5.0} = Desired.put(%{kp: 1.0, ki: 5.0})
    assert Desired.get().gen == 3
  end

  test "知らないキーは捨てる（世代は外から書きかえられない）" do
    assert %{gen: 2} = config = Desired.put(%{gen: 100, unknown: 1})
    refute Map.has_key?(config, :unknown)
  end
end
