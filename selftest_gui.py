# -*- coding: utf-8 -*-
"""无硬件自测：用 gimbal_gui 里的模拟固件验证命令/状态往返。

    python selftest_gui.py

它不打开窗口，只跑 GimbalController 与协议层：连接、RELEASE/TRACK、
SET_TARGET、位置收敛、限位、SET_DELTA 微调、急停锁存、恢复。
"""

from __future__ import annotations

import queue
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import gimbal_gui as G

FAILS = []


def check(name: str, ok: bool, detail: str = "") -> None:
    print(("PASS " if ok else "FAIL ") + name + (("  " + detail) if detail else ""))
    if not ok:
        FAILS.append(name)


class Harness:
    def __init__(self) -> None:
        self.events: "queue.Queue[G.UiEvent]" = queue.Queue()
        self.sim = G.SimulatedFirmware()
        self.sim.start()
        self.ctl = G.GimbalController(
            on_event=self.events.put, port=None, transport=self.sim.client_transport()
        )

    def wait(self, kind: str, timeout: float = 3.0, pred=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            try:
                event = self.events.get(timeout=0.05)
            except queue.Empty:
                continue
            if event.kind == kind and (pred is None or pred(event)):
                return event
        return None

    def wait_status(self, pred, timeout: float = 5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            status = self.ctl.status
            if status is not None and pred(status):
                return status
            time.sleep(0.02)
        return None


def main() -> int:
    h = Harness()
    h.ctl.connect()

    event = h.wait("ready", 3.0)
    check(
        "READY received",
        event is not None and event.payload.version == (2, 2),
        "" if event is None else "v%d.%d" % event.payload.version,
    )
    check("connected flag", h.ctl.connected)

    try:
        h.ctl._client.set_velocity(10, 0, 0)
        check("chassis command refused", False, "no exception")
    except Exception as exc:
        check("chassis command refused", type(exc).__name__ == "WrongLinkError", type(exc).__name__)

    h.ctl.release()
    event = h.wait("ack", 2.0, lambda e: "RELEASE" in e.text)
    check("RELEASE ack", event is not None and "ACCEPTED" in event.text, "" if event is None else event.text)

    h.ctl.track()
    event = h.wait("ack", 2.0, lambda e: "TRACK" in e.text)
    check("TRACK ack", event is not None and "ACCEPTED" in event.text, "" if event is None else event.text)

    h.ctl.send_target(5000, 6000)
    event = h.wait("ack", 2.0, lambda e: "SET_TARGET(5000, 6000)" in e.text)
    check("SET_TARGET accepted", event is not None and "ACCEPTED" in event.text, "" if event is None else event.text)
    status = h.wait_status(lambda s: abs(s.pan - 5000) <= 15 and abs(s.tilt - 6000) <= 15)
    check("ramped to target", status is not None, "" if status is None else "pan=%d tilt=%d" % (status.pan, status.tilt))

    h.ctl.send_target(20000, -1000)
    event = h.wait("ack", 2.0, lambda e: "SET_TARGET(9000, 0)" in e.text)
    check("GUI clamps before sending", event is not None and "ACCEPTED" in event.text, "" if event is None else event.text)
    status = h.wait_status(lambda s: s.pan == 9000 and s.tilt == 0)
    check("clamped position reached", status is not None, "" if status is None else "pan=%d tilt=%d" % (status.pan, status.tilt))

    raw = h.ctl._client.set_target(20000, -1000)
    check("firmware reports CLAMPED for raw out-of-range", raw.clamped, G.ack_text(raw))

    h.ctl.jog(-80, -80)
    event = h.wait("ack", 2.0, lambda e: "SET_TARGET(8920, 0)" in e.text)
    check("jog -> absolute target", event is not None, "" if event is None else event.text)

    h.ctl.estop()
    status = h.wait_status(lambda s: (s.flags & 0x02) != 0)
    check(
        "estop latched in firmware",
        status is not None,
        "" if status is None else "state=%s flags=0x%02x" % (G.gimbal_state_name(status.gimbal_state), status.flags),
    )
    try:
        h.ctl._client.set_target(1000, 1000)
        check("motion blocked after estop", False, "no exception")
    except Exception as exc:
        check("motion blocked after estop", "Sequence" in type(exc).__name__, type(exc).__name__)

    h.ctl.recover()
    event = h.wait("ack", 3.0, lambda e: "恢复" in e.text)
    check("recover acks", event is not None, "" if event is None else event.text)
    h.ctl.send_target(1000, 2000)
    event = h.wait("ack", 3.0, lambda e: "SET_TARGET(1000, 2000)" in e.text)
    check("motion after recover", event is not None and "ACCEPTED" in event.text, "" if event is None else event.text)

    h.ctl.disconnect()
    check("disconnect clean", not h.ctl.connected)
    h.sim.stop()

    # ---- cross-axis trim: static step per reversal + fading transient ----
    trim = G.PanTrim()
    trim.enabled = True
    trim.static = 250        # 2.5 deg plateau
    trim.transient = 100     # 1 deg overshoot at the peak
    trim.rise = 50           # ramp up over 0.5 deg of travel
    trim.fall = 50           # then settle back over the next 0.5 deg
    trim.limit = 500
    trim.sync(4500)
    check("trim: first leg ramps to the plateau", trim.command(0, 6500) == (250, 250, 250))
    check("trim: same direction adds nothing", trim.command(0, 8000) == (250, 0, 250))
    result = trim.command(0, 7950)          # reversal: carries +250, ramps down
    check("trim: reversal is continuous", (result[1], result[2]) == (-350, -100), str(result))
    result = trim.command(0, 7940)          # 0.1 deg further: through the peak
    check("trim: profile comes down through the peak", (result[1], result[2]) == (20, -80), str(result))
    result = trim.command(0, 7900)          # 1.0 deg: settled
    check("trim: reaches the settled value", (result[1], result[2]) == (80, 0), str(result))
    check("trim: stays there", trim.command(0, 7000)[2] == 0)
    result = trim.command(0, 8000)          # reversal back up
    check("trim: next reversal ramps again", result[2] == 250, str(result))

    trim = G.PanTrim()
    trim.enabled = True
    trim.static = 300
    trim.transient = 300
    trim.rise = 50
    trim.fall = 50
    trim.limit = 100
    trim.sync(0)
    trim.command(0, 1000)
    result = trim.command(0, 950)
    check("trim: limit caps the total", abs(result[2]) <= 100 and abs(trim.trim) <= 100, str(result))

    trim = G.PanTrim()
    trim.enabled = True
    trim.static = 250
    trim.transient = 0
    trim.rise = 900
    trim.fall = 0
    trim.sync(4500)
    trim.command(0, 6500)
    check("trim: a 0.05 deg jitter is ignored", trim.command(0, 6505)[2] == 250)

    # ---- manual calibration: feed back the ideal correction profile ----
    rec = G.CalibRecorder()
    rec.start()
    rec.record(0, 4500, 0)                      # first command only sets the baseline
    for travel, pan in ((25, 300), (50, 350), (75, 300), (100, 250), (125, 250)):
        rec.record(pan, 4500 + travel, 0)       # going up, correcting by hand
    for travel, pan in ((25, -50), (50, -100), (75, -50), (100, 0)):
        rec.record(pan, 4625 - travel, 0)       # reversed, correcting the other way
    fitted = rec.fit()
    check("calib: two segments", fitted["runs"] == 2, str(fitted["runs"]))
    check("calib: recovers the static error", abs(fitted["static"] - 250) <= 5, "%.0f" % fitted["static"])
    check("calib: recovers the transient peak", abs(fitted["transient"] - 100) <= 5, "%.0f" % fitted["transient"])
    check("calib: recovers the rise distance", abs(fitted["rise"] - 50) <= 5, "%.0f" % fitted["rise"])
    check("calib: recovers the fall distance", abs(fitted["fall"] - 50) <= 5, "%.0f" % fitted["fall"])

    print()
    print("RESULT: %d failure(s)" % len(FAILS))
    for name in FAILS:
        print("  - " + name)
    return 1 if FAILS else 0


if __name__ == "__main__":
    raise SystemExit(main())
