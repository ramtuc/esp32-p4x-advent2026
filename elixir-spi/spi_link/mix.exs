defmodule SpiLink.MixProject do
  use Mix.Project

  def project do
    [
      app: :spi_link,
      version: "0.1.0",
      elixir: "~> 1.14",
      start_permanent: Mix.env() == :prod,
      deps: deps()
    ]
  end

  def application do
    [
      extra_applications: [:logger],
      mod: {SpiLink.Application, []}
    ]
  end

  defp deps do
    [
      # Linux の spidev（/dev/spidev0.0）で SPI のマスタになる
      {:circuits_spi, "~> 2.2"},
      # ハンドシェイクの線を読む。立ち上がりをメッセージで受ける subscribe/2 は 2.3 から
      {:circuits_gpio, "~> 2.3"}
    ]
  end
end
