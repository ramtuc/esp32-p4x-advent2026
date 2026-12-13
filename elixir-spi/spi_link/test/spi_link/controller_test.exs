defmodule SpiLink.ControllerTest do
  use ExUnit.Case, async: true

  alias SpiLink.Controller
  alias SpiLink.Frame

  @config %{gen: 3, target: 10.0, kp: 2.0, ki: 20.0, tau_ms: 200, failsafe_ms: 300}
  @wanted Frame.config_payload(@config)

  # ESP32 から聞いた制御の状態の形（decide/2 が見る所だけ）
  defp control(config, failsafe?) do
    %{config: config, config_bin: Frame.config_payload(config), failsafe?: failsafe?}
  end

  describe "decide/2" do
    test "望む設定で動いていれば、何もしない" do
      assert Controller.decide(control(@config, false), @wanted) == :in_sync
    end

    test "世代が 0 なら、ESP32 は再起動している" do
      restarted = %{@config | gen: 0, target: 0.0, kp: 0.0, ki: 0.0}
      assert Controller.decide(control(restarted, true), @wanted) == {:resend, :esp32_restarted}
    end

    test "設定は同じでも、フェイルセーフ中なら送り直す" do
      assert Controller.decide(control(@config, true), @wanted) == {:resend, :failsafe}
    end

    test "世代が古ければ送り直す" do
      assert Controller.decide(control(%{@config | gen: 2}, false), @wanted) ==
               {:resend, :stale_config}
    end

    test "世代が同じでも、中身が違えば送り直す" do
      assert Controller.decide(control(%{@config | target: 11.0}, false), @wanted) ==
               {:resend, :stale_config}
    end
  end
end
