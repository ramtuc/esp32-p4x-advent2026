# UNO Q（CAN のスレーブ 1）の状態を、App Lab のコンソールの Python のタブに出す
# スケッチが 5 秒ごとと印が変わったときに Bridge.notify("can_status", ...) で知らせてくる

from arduino.app_utils import *
import time

STATES = {0: "error_active", 1: "error_warning", 2: "error_passive", 3: "bus_off", 4: "stopped", -1: "?"}
last_mark = None


def on_status(mark: int, polls: int, replies: int, tx_err: int, state: int, tec: int, rec: int):
    global last_mark
    if mark != last_mark:
        last_mark = mark
        print(f"=== mark {mark} ===", flush=True)
    print(f"{time.strftime('%H:%M:%S')} slave 1: polls={polls} replies={replies} tx_err={tx_err} "
          f"state={STATES.get(state, state)} TEC={tec} REC={rec}", flush=True)


Bridge.provide("can_status", on_status)
print("role=slave 1 (UNO Q), TX=D4 RX=D5, 250000 bit/s", flush=True)
App.run()
