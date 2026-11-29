"""云台调试 GUI（PI 侧）—— 只发送云台（gimbal）指令。

Run:
    python gimbal_gui.py --port COM7            # 连板子（默认就是 COM7 / 115200）
    python gimbal_gui.py --simulate             # 无硬件自测：内置模拟固件

这是 PI 侧工具：它通过随工程复制的 sdk/（Fusai 协议 v2.2 的 PI 链路）只下发
SET_TARGET / SET_DELTA / SET_TARGET_STREAM / SET_MODE / HEARTBEAT 这些云台指令，
不会也不能发底盘或机械臂指令（SDK 会先用 WrongLinkError 拒绝）。

界面按固件的三条硬约束设计：

  * 心跳 500 ms 超时后固件把云台冻结在原位。FusaiClient 自带 100 ms 自动心跳，
    这里不重复实现。
  * SET_TARGET 是带序号的事务，同一条链路共用一个序号流，序号由 SDK 维护；
    界面只给目标角度，绝不自己拼帧。
  * 急停 SET_MODE(3) 会锁存，必须先 RELEASE 再 TRACK 才能恢复运动；
    界面上的“恢复”按钮就是这两步。
"""

from __future__ import annotations

import argparse
import queue
import struct
import sys
import threading
import time
import traceback
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Optional, Sequence, Tuple

import tkinter as tk
from tkinter import ttk

# ---------------------------------------------------------------------------
# Bundled SDK (copied next to this file into sdk/)
# ---------------------------------------------------------------------------

SDK_SRC = Path(__file__).resolve().parent / "sdk" / "src"
if SDK_SRC.is_dir() and str(SDK_SRC) not in sys.path:
    sys.path.insert(0, str(SDK_SRC))

from fusai_sdk import (  # noqa: E402  (import after the sys.path fix)
    Ack,
    AckFlags,
    Command,
    ErrorCode,
    FrameDecoder,
    FusaiClient,
    GimbalState,
    GimbalStatus,
    Link,
    Mode,
    Owner,
    Ready,
    ReadyTimeout,
    StatusFlags,
    TransportError,
    encode_frame,
)

# ---------------------------------------------------------------------------
# Machine limits: keep in sync with Core/Inc/app/app_config.h
# ---------------------------------------------------------------------------

PAN_MIN = -9000      # 0.01 deg, APP_GIMBAL_PAN_MIN
PAN_MAX = 9000       # 0.01 deg, APP_GIMBAL_PAN_MAX
TILT_MIN = 0         # 0.01 deg, APP_GIMBAL_TILT_MIN
TILT_MAX = 9000      # 0.01 deg, APP_GIMBAL_TILT_MAX
MAX_DELTA = 80       # 0.01 deg per SET_DELTA axis, PROTO_DELTA_LIMIT

# The servo on this bench turns the opposite way from the protocol's +pan, so the
# UI works in its own "pan grows to the right" space and flips once, here. The
# checkbox on the angle row can flip it live; the wire frames and the log keep the
# protocol's own sign so a captured trace still matches STATUS/ACK.
PAN_INVERT_DEFAULT = True

DEFAULT_PORT = "COM7"
DEFAULT_BAUD = 115200
STREAM_PERIOD_S = 0.06      # coalesced SET_TARGET rate while dragging (~16 Hz)
PAD_SIZE = 240
PAD_MARGIN = 14


def deg(value: int) -> float:
    """0.01 degree units to degrees."""

    return value / 100.0


def clamp(value: int, minimum: int, maximum: int) -> int:
    return max(minimum, min(maximum, int(value)))


def flags_text(flags: int) -> str:
    """Decode GIMBAL_STATUS flags, keeping unknown bits visible."""

    names = []
    for bit, name in (
        (int(StatusFlags.EMERGENCY), "EMERGENCY"),
        (int(StatusFlags.PI_HEARTBEAT_OK), "PI_HB_OK"),
        (int(StatusFlags.CHASSIS_STOPPED), "CHASSIS_STOPPED"),
        (int(StatusFlags.BT_HEARTBEAT_OK), "BT_HB_OK"),
        (int(StatusFlags.PI_LINK_LOST), "PI_LINK_LOST"),
        (int(StatusFlags.BT_LINK_LOST), "BT_LINK_LOST"),
    ):
        if flags & bit:
            names.append(name)
    known = 0x02 | 0x04 | 0x08 | 0x10 | 0x20 | 0x40
    if flags & ~known & 0xFF:
        names.append("0x%02x" % (flags & 0xFF))
    return "|".join(names) if names else "-"


def ack_text(ack: Ack) -> str:
    parts = []
    if ack.accepted:
        parts.append("ACCEPTED")
    if ack.rejected:
        parts.append("REJECTED")
    if ack.clamped:
        parts.append("CLAMPED")
    if ack.at_target:
        parts.append("AT_TARGET")
    return "|".join(parts) if parts else "flags=0x%02x" % ack.flags


def owner_name(owner: int) -> str:
    try:
        return Owner(owner).name
    except ValueError:
        return "0x%02x" % owner


def gimbal_state_name(state: int) -> str:
    try:
        return GimbalState(state).name
    except ValueError:
        return "0x%02x" % state


def error_name(code: int) -> str:
    try:
        return ErrorCode(code).name
    except ValueError:
        return "0x%02x" % code


# ---------------------------------------------------------------------------
# Cross-axis trim: a vertical move drags the pan axis sideways
# ---------------------------------------------------------------------------


class PanTrim:
    """Compensates the pan offset that a tilt *direction change* leaves behind.

    A calibration run is the authority here.  Six sweeps of one bench gave, in
    order: no correction at the turn, a correction growing roughly linearly with
    the tilt travelled since the turn, and a plateau of 3.5 deg (350 units) that
    the operator stopped adding to once the picture was straight again.  So the
    per-segment profile *starts at zero* and ramps up; it is not a step at the
    reversal, which the previous model assumed and which over-corrected.

    Piecewise linear through three points, in the tilt travelled d since the
    last reversal (all values in pan units, magnitude, applied with the sign of
    the travel direction):

        d = 0            -> 0
        d = rise         -> static + transient      (the peak)
        d = rise + fall  -> static                  (the settled value)
        beyond           -> static

    transient = 0 turns it into a plain ramp to the plateau, which is what the
    measured data showed; a positive transient adds the overshoot the operator
    described earlier ("comes up, then recovers a bit").

    The running compensation is

        trim = carried plateau  +  dir * profile(d)

    where the carried plateau is the settled value of the segments already done
    (added at each reversal with the *old* direction, so the output stays
    continuous through the turn, exactly like the operator's own handle).  The
    direction is classified with a small deadband so jitter cannot fire a step,
    and the total is clamped to +/-limit so a mistuned value cannot over-correct.
    """

    DEADBAND = 10   # 0.1 degree of tilt: below this the direction is not judged

    def __init__(self) -> None:
        self.enabled = False
        self.static = 350           # settled offset, pan units (3.5 deg)
        self.transient = 0          # extra above the plateau at the peak
        self.rise = 900             # tilt units to reach the peak (9 deg)
        self.fall = 100             # tilt units to settle back to static
        self.limit = 500            # |trim| cap, pan units
        self.accumulate = True
        self.trim = 0.0             # carried settled compensation, UI pan units
        self.direction: Optional[int] = None        # +1 up, -1 down
        self._last_tilt: Optional[int] = None
        self._reversal_tilt: Optional[int] = None   # tilt where it last turned
        self._last_total = 0.0

    def sync(self, tilt: Optional[int] = None) -> None:
        """Re-baseline here: the next leg ramps from zero, like a reversal."""

        self._last_tilt = tilt
        self._reversal_tilt = tilt
        self.direction = None
        self._last_total = self.trim

    def reset(self) -> None:
        self.trim = 0.0
        self._last_tilt = None
        self._reversal_tilt = None
        self.direction = None
        self._last_total = 0.0

    def profile(self, travelled: int) -> float:
        """Compensation magnitude at this tilt travel, in pan units (>= 0)."""

        if not self.enabled:
            return 0.0
        peak = max(0.0, float(self.static) + float(self.transient))
        settled = max(0.0, float(self.static))
        rise = max(1, int(self.rise))
        fall = max(0, int(self.fall))
        d = max(0, travelled)

        if d < rise:
            return peak * (float(d) / float(rise))
        past = d - rise
        if fall <= 0:
            return peak
        if past < fall:
            return peak + (settled - peak) * (float(past) / float(fall))
        return settled

    def command(self, pan: int, tilt: int) -> Tuple[int, int, int]:
        """Return (pan_to_send, change_since_last_command, trim_total), UI units."""

        if self._last_tilt is None:
            self._last_tilt = tilt
            self._reversal_tilt = tilt
            total = self._last_total = self.trim
            return int(round(pan + total)), 0, int(round(total))

        delta_tilt = tilt - self._last_tilt
        if abs(delta_tilt) >= self.DEADBAND:
            direction = 1 if delta_tilt > 0 else -1
            if self.direction is not None and direction != self.direction:
                # Reversal: the segment that just ended stays at its settled
                # value (old direction!), so the output is continuous through the
                # turn and the new segment ramps up from zero.
                self._reversal_tilt = self._last_tilt
                if self.enabled and self.static:
                    settled = float(self.static * self.direction)
                    self.trim = self.trim + settled if self.accumulate else settled
                    limit = max(0, self.limit)
                    self.trim = max(-limit, min(limit, self.trim))
            self.direction = direction
            self._last_tilt = tilt

        travelled = 0
        if self._reversal_tilt is not None:
            travelled = abs(tilt - self._reversal_tilt)
        total = self.trim + float(self.direction or 1) * self.profile(travelled)
        limit = max(0, self.limit)
        total = max(-limit, min(limit, total))
        delta = total - self._last_total
        self._last_total = total
        return int(round(pan + total)), int(round(delta)), int(round(total))


# ---------------------------------------------------------------------------
# Manual calibration run: the operator walks a straight line, we fit the model
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class CalibSample:
    direction: int      # +1 up, -1 down, 0 before the first vertical move
    tilt: int           # UI tilt when the command went out
    d_tilt: int         # tilt change of this command
    pan: int            # UI pan that was commanded
    d_pan: int          # pan change of this command (the operator's correction)
    travel: int         # tilt travelled since the last reversal
    trim: int           # compensation that was active (0 while measuring)


class CalibRecorder:
    """Turns a manual "walk straight" run into the trim parameters.

    With the compensation off the operator drives the tilt and corrects pan by
    hand so the picture stays on a vertical line.  What they correct is minus the
    physical error, so the running sum of their pan corrections *is* the
    compensation profile the trim should apply, as a function of the tilt
    travelled since the reversal.  Fit that profile with the same triangle the
    trim uses and the four numbers drop out.
    """

    DEADBAND = 10       # 0.1 degree: below this it is not a vertical move

    def __init__(self) -> None:
        self.active = False
        self.samples: "list[CalibSample]" = []
        self._last_tilt: Optional[int] = None
        self._last_pan: Optional[int] = None
        self._direction = 0
        self._travel = 0

    def start(self) -> None:
        self.active = True
        self.samples.clear()
        self._last_tilt = None
        self._last_pan = None
        self._direction = 0
        self._travel = 0

    def stop(self) -> None:
        self.active = False

    def record(self, pan: int, tilt: int, trim: int) -> Optional[CalibSample]:
        if not self.active:
            return None
        if self._last_tilt is None:
            self._last_tilt, self._last_pan = tilt, pan
            return None

        d_tilt = tilt - self._last_tilt
        d_pan = pan - self._last_pan
        vertical = abs(d_tilt) >= self.DEADBAND
        if vertical:
            direction = 1 if d_tilt > 0 else -1
            if direction != self._direction:
                self._direction = direction
                self._travel = abs(d_tilt)
            else:
                self._travel += abs(d_tilt)

        self._last_tilt, self._last_pan = tilt, pan
        if not vertical and d_pan == 0:
            return None

        sample = CalibSample(self._direction, tilt, d_tilt, pan, d_pan, self._travel, trim)
        self.samples.append(sample)
        return sample

    def segments(self) -> "list[list[Tuple[int, int]]]":
        """Per direction run: [(travel, cumulative pan correction)], signed up-positive."""

        runs: "list[list[Tuple[int, int]]]" = []
        cumulative = 0
        last_direction = None
        for sample in self.samples:
            if sample.direction == 0:
                continue
            if sample.direction != last_direction:
                cumulative = 0
                last_direction = sample.direction
                runs.append([])
            cumulative += sample.d_pan * sample.direction
            runs[-1].append((sample.travel, cumulative))
        return [run for run in runs if run]

    @staticmethod
    def _profile(run: "list[Tuple[int, int]]", base: float) -> "Tuple[float, float, float]":
        """(overshoot above the plateau, rise distance, fall distance) for one run."""

        extras = [(travel, cum - base) for travel, cum in run]
        if not extras:
            return 0.0, 0.0, 0.0

        peak_travel, peak_extra = max(extras, key=lambda item: item[1])

        if peak_extra <= 0:
            # No overshoot: the correction is a ramp (slope * d) that saturates at
            # the plateau.  Search the rise that minimises the squared error over
            # the whole run: a line through the origin alone is biased by the
            # saturated tail, which is the majority of the samples.
            if base <= 0:
                return 0.0, 0.0, 0.0
            limit = int(run[-1][0]) + 200
            best_rise = 0.0
            best_error = None
            for candidate in range(10, max(200, limit), 10):
                error = 0.0
                scale = 1.0 / float(candidate)
                for travel, cum in run:
                    model = base * (1.0 if travel >= candidate else travel * scale)
                    delta = cum - model
                    error += delta * delta
                if best_error is None or error < best_error:
                    best_error = error
                    best_rise = float(candidate)
            return 0.0, best_rise, 0.0

        # Overshoot: peak at its travel, then back to the plateau.  Doubling the
        # distance to the half-peak sample is exact for a linear fall.
        fall = 0.0
        for travel, extra in extras:
            if travel > peak_travel and extra <= 0.5 * peak_extra:
                fall = 2.0 * float(travel - peak_travel)
                break
        return float(peak_extra), float(peak_travel), max(0.0, fall)

    def fit(self) -> Optional[dict]:
        runs = self.segments()
        if not runs:
            return None

        statics: "list[float]" = []
        peaks: "list[float]" = []
        rises: "list[float]" = []
        falls: "list[float]" = []

        for run in runs:
            # First pass: the last command is the settled correction, unless the
            # transient had not come back to zero yet.
            base = float(run[-1][1])
            peak_extra, rise, fall = self._profile(run, base)

            if peak_extra > 0 and fall > 0:
                settled = [cum for travel, cum in run if travel >= rise + fall]
                if len(settled) >= 2:
                    base = sum(settled) / float(len(settled))
                    peak_extra, rise, fall = self._profile(run, base)

            statics.append(base)
            peaks.append(peak_extra)
            rises.append(rise)
            falls.append(fall)

        count = float(max(1, len(runs)))
        ordered = sorted(statics)
        median = ordered[len(ordered) // 2] if len(ordered) % 2 else (
            ordered[len(ordered) // 2 - 1] + ordered[len(ordered) // 2]) / 2.0
        return {
            # The plateau is the number that must not be dragged around by one
            # sweep that stopped early, hence the median, with its spread kept
            # for the operator to judge how consistent the run was.
            "static": median,
            "spread": (max(statics) - min(statics)) if statics else 0.0,
            "transient": sum(peaks) / count,
            "rise": sum(rises) / count,
            "fall": sum(falls) / count,
            "runs": len(runs),
            "samples": len(self.samples),
        }

    def to_csv(self, path: "Path") -> int:
        import csv

        fitted = self.fit()
        with open(path, "w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(["# calib", "direction", "tilt", "d_tilt", "pan", "d_pan", "travel", "trim"])
            if fitted is not None:
                writer.writerow([
                    "# fit",
                    "static=%.2f" % fitted["static"],
                    "transient=%.2f" % fitted["transient"],
                    "rise=%.2f" % fitted["rise"],
                    "fall=%.2f" % fitted["fall"],
                    "runs=%d" % fitted["runs"],
                    "samples=%d" % fitted["samples"],
                ])
            writer.writerow(["# units", "pan/tilt/travel/trim are 0.01 deg"])
            writer.writerow(["index", "direction", "tilt", "d_tilt", "pan", "d_pan", "travel", "trim"])
            for index, sample in enumerate(self.samples):
                writer.writerow([
                    index, sample.direction, sample.tilt, sample.d_tilt,
                    sample.pan, sample.d_pan, sample.travel, sample.trim,
                ])
        return len(self.samples)


# ---------------------------------------------------------------------------
# UI events: the controller hands these to the view, never tkinter objects
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class UiEvent:
    kind: str                       # log | ready | status | ack | error | link
    text: str = ""
    payload: Any = None


# ---------------------------------------------------------------------------
# Simulated firmware (--simulate only): same frames, limits and estop rules
# ---------------------------------------------------------------------------


class _PipeTransport:
    """One end of an in-process byte pipe so two threads can talk."""

    def __init__(self, rx: "queue.Queue[bytes]", tx: "queue.Queue[bytes]") -> None:
        self._rx = rx
        self._tx = tx
        self._open = False

    def open(self) -> None:
        self._open = True

    def read(self, size: int = 4096) -> bytes:
        if not self._open:
            raise TransportError("pipe closed")
        try:
            return self._rx.get(timeout=0.05)
        except queue.Empty:
            return b""

    def write(self, data: bytes) -> None:
        if not self._open:
            raise TransportError("pipe closed")
        self._tx.put(bytes(data))

    def close(self) -> None:
        self._open = False


class SimulatedFirmware(threading.Thread):
    """A miniature TestGimbal so the GUI can be exercised without the board.

    Same frames, 0.01 degree units, 500 ms heartbeat watchdog, 90 deg/s ramp,
    0.1 degree arrival tolerance, +/-0.8 degree SET_DELTA limit, and the same
    latched emergency stop as the firmware.
    """

    RAMP_PER_S = 9000.0
    ARRIVAL_TOLERANCE = 10
    HEARTBEAT_TIMEOUT_S = 0.5
    STATUS_PERIOD_S = 0.2

    def __init__(self) -> None:
        super().__init__(name="sim-firmware", daemon=True)
        self._to_host: "queue.Queue[bytes]" = queue.Queue()
        self._from_host: "queue.Queue[bytes]" = queue.Queue()
        self._stop = threading.Event()

        self._estop = False
        self._owner = int(Owner.NONE)
        self._state = int(GimbalState.IDLE)
        self._pan = 0.0
        self._tilt = 0.0
        self._target_pan = 0
        self._target_tilt = 0
        self._tracking = False
        self._seq_valid = False
        self._seq = 0
        self._ack_flags = 0
        self._errors = 0
        self._heartbeat_seen = False
        self._last_heartbeat = 0.0

    # -- transport -------------------------------------------------------
    def client_transport(self) -> _PipeTransport:
        return _PipeTransport(self._to_host, self._from_host)

    def stop(self) -> None:
        self._stop.set()

    # -- frame helpers ---------------------------------------------------
    def _send(self, cmd: int, data: bytes) -> None:
        self._to_host.put(encode_frame(int(cmd), bytes(data)))

    def _send_ready(self) -> None:
        self._send(int(Command.READY), struct.pack("<BBB", 2, 2, 0x01))

    def _send_ack(self, cmd: int, seq: int, flags: int) -> None:
        self._send(int(Command.ACK), struct.pack("<BBB", cmd, seq, flags))

    def _send_error(self, code: int, detail: int) -> None:
        self._send(int(Command.ERROR), struct.pack("<BB", code, detail))

    def _send_nack_busy(self, cmd: int, seq: int) -> None:
        self._send(int(Command.NACK_BUSY), struct.pack("<BBB", cmd, seq, self._owner))

    def _send_nack_seq_lost(self, cmd: int, expected: int) -> None:
        self._send(int(Command.NACK_SEQ_LOST), struct.pack("<BB", cmd, expected))

    def _send_status(self) -> None:
        flags = 0
        if self._estop:
            flags |= int(StatusFlags.EMERGENCY)
        if self._heartbeat_ok():
            flags |= int(StatusFlags.PI_HEARTBEAT_OK)
        else:
            flags |= int(StatusFlags.PI_LINK_LOST)
        self._send(
            int(Command.GIMBAL_STATUS),
            struct.pack(
                "<BBhhHB",
                self._state,
                self._owner,
                int(round(self._pan)),
                int(round(self._tilt)),
                self._errors & 0xFFFF,
                flags & 0xFF,
            ),
        )

    def _heartbeat_ok(self) -> bool:
        return (
            self._heartbeat_seen
            and (time.monotonic() - self._last_heartbeat) <= self.HEARTBEAT_TIMEOUT_S
        )

    def _at_target(self) -> bool:
        return (
            abs(self._pan - self._target_pan) <= self.ARRIVAL_TOLERANCE
            and abs(self._tilt - self._target_tilt) <= self.ARRIVAL_TOLERANCE
        )

    # -- arbitration -----------------------------------------------------
    def _admit(self, cmd: int, seq: int) -> bool:
        """Mirror the firmware admission: estop, other owner, sequence."""

        if self._estop:
            self._send_error(int(ErrorCode.STATE), cmd)
            return False
        if self._owner in (int(Owner.CHASSIS), int(Owner.ARM)):
            self._send_nack_busy(cmd, seq)
            return False
        if self._seq_valid:
            if seq == self._seq:
                self._send_ack(cmd, seq, self._ack_flags)
                return False
            if seq != ((self._seq + 1) & 0xFF):
                self._send_nack_seq_lost(cmd, (self._seq + 1) & 0xFF)
                return False
        self._seq_valid = True
        self._seq = seq
        self._owner = int(Owner.GIMBAL)
        self._state = int(GimbalState.TRACKING)
        self._tracking = True
        return True

    # -- commands --------------------------------------------------------
    def _handle_target(self, seq: int, pan: int, tilt: int) -> None:
        cmd = int(Command.SET_TARGET)
        if not self._admit(cmd, seq):
            return
        want_pan = clamp(pan, PAN_MIN, PAN_MAX)
        want_tilt = clamp(tilt, TILT_MIN, TILT_MAX)
        clamped = (want_pan != pan) or (want_tilt != tilt)
        self._target_pan = want_pan
        self._target_tilt = want_tilt
        flags = int(AckFlags.ACCEPTED)
        if clamped:
            flags |= int(AckFlags.CLAMPED)
        if self._at_target():
            flags |= int(AckFlags.AT_TARGET)
        self._ack_flags = flags
        self._send_ack(cmd, seq, flags)

    def _handle_delta(self, seq: int, dpan: int, dtilt: int) -> None:
        cmd = int(Command.SET_DELTA)
        if not self._admit(cmd, seq):
            return
        clamped = False
        if abs(dpan) > MAX_DELTA:
            dpan = clamp(dpan, -MAX_DELTA, MAX_DELTA)
            clamped = True
        if abs(dtilt) > MAX_DELTA:
            dtilt = clamp(dtilt, -MAX_DELTA, MAX_DELTA)
            clamped = True
        want_pan = self._target_pan + dpan
        want_tilt = self._target_tilt + dtilt
        new_pan = clamp(want_pan, PAN_MIN, PAN_MAX)
        new_tilt = clamp(want_tilt, TILT_MIN, TILT_MAX)
        if new_pan != want_pan or new_tilt != want_tilt:
            clamped = True
        self._target_pan = new_pan
        self._target_tilt = new_tilt
        flags = int(AckFlags.ACCEPTED)
        if clamped:
            flags |= int(AckFlags.CLAMPED)
        if self._at_target():
            flags |= int(AckFlags.AT_TARGET)
        self._ack_flags = flags
        self._send_ack(cmd, seq, flags)

    def _handle_stream(self, seq: int, points: Sequence[Tuple[int, int]]) -> None:
        cmd = int(Command.SET_TARGET_STREAM)
        if not self._admit(cmd, seq):
            return
        clamped = False
        first = None
        for pan, tilt in points:
            new_pan = clamp(pan, PAN_MIN, PAN_MAX)
            new_tilt = clamp(tilt, TILT_MIN, TILT_MAX)
            if new_pan != pan or new_tilt != tilt:
                clamped = True
            if first is None:
                first = (new_pan, new_tilt)
        if first is not None:
            self._target_pan, self._target_tilt = first
        flags = int(AckFlags.ACCEPTED)
        if clamped:
            flags |= int(AckFlags.CLAMPED)
        self._ack_flags = flags
        self._send_ack(cmd, seq, flags)

    def _handle_mode(self, mode: int) -> None:
        cmd = int(Command.SET_MODE)
        if mode == int(Mode.EMERGENCY_STOP):
            self._estop = True
            self._owner = int(Owner.ESTOP_FAULT)
            self._state = int(GimbalState.ESTOP)
            self._tracking = False
            self._seq_valid = False
            self._send_status()
            return
        if self._estop and mode != int(Mode.RELEASE):
            self._send_error(int(ErrorCode.STATE), cmd)
            return
        if mode == int(Mode.RELEASE):
            self._estop = False
            self._owner = int(Owner.NONE)
            self._state = int(GimbalState.IDLE)
            self._tracking = False
            self._seq_valid = False
            self._send_ack(cmd, 0, int(AckFlags.ACCEPTED))
            self._send_status()
            return
        if mode == int(Mode.TRACK_GIMBAL):
            self._owner = int(Owner.GIMBAL)
            self._state = int(GimbalState.TRACKING)
            self._tracking = True
            self._seq_valid = False
            self._send_ack(cmd, 0, int(AckFlags.ACCEPTED))
            self._send_status()
            return
        self._send_error(int(ErrorCode.WRONG_LINK), cmd)

    def _dispatch(self, cmd: int, data: bytes) -> None:
        if cmd == int(Command.HEARTBEAT):
            self._last_heartbeat = time.monotonic()
            self._heartbeat_seen = True
            return

        if cmd == int(Command.SET_TARGET) and len(data) == 6:
            seq, _coord, pan, tilt = struct.unpack("<BBhh", data)
            self._handle_target(seq, pan, tilt)
            return

        if cmd == int(Command.SET_DELTA) and len(data) == 5:
            seq, dpan, dtilt = struct.unpack("<Bhh", data)
            self._handle_delta(seq, dpan, dtilt)
            return

        if cmd == int(Command.SET_TARGET_STREAM) and len(data) >= 3:
            seq, _coord, count = struct.unpack("<BBB", data[:3])
            count = min(count, 10, (len(data) - 3) // 4)
            points = [
                (
                    struct.unpack_from("<h", data, 3 + 4 * i)[0],
                    struct.unpack_from("<h", data, 5 + 4 * i)[0],
                )
                for i in range(count)
            ]
            self._handle_stream(seq, points)
            return

        if cmd == int(Command.SET_MODE) and len(data) == 1:
            self._handle_mode(data[0])
            return

        if cmd in (
            int(Command.SET_VELOCITY),
            int(Command.SET_ARM_ANGLES),
            int(Command.GET_ARM_POSITIONS),
        ):
            self._send_error(int(ErrorCode.WRONG_LINK), cmd)
            return

        self._send_error(int(ErrorCode.UNKNOWN_COMMAND), cmd)

    # -- main loop -------------------------------------------------------
    def run(self) -> None:
        decoder = FrameDecoder()
        self._send_ready()
        last_status = 0.0
        last_tick = time.monotonic()

        while not self._stop.is_set():
            try:
                chunk = self._from_host.get(timeout=0.01)
            except queue.Empty:
                chunk = b""
            if chunk:
                for frame in decoder.feed_bytes(chunk):
                    try:
                        self._dispatch(frame.cmd, frame.data)
                    except Exception:
                        traceback.print_exc()

            now = time.monotonic()
            dt = now - last_tick
            last_tick = now
            if self._tracking and not self._estop and dt > 0:
                step = self.RAMP_PER_S * min(dt, 0.1)
                self._pan = _approach(self._pan, self._target_pan, step)
                self._tilt = _approach(self._tilt, self._target_tilt, step)

            if now - last_status >= self.STATUS_PERIOD_S:
                last_status = now
                self._send_status()

            time.sleep(0.01)


def _approach(actual: float, target: int, step: float) -> float:
    if actual < target:
        return min(actual + step, float(target))
    if actual > target:
        return max(actual - step, float(target))
    return actual


# ---------------------------------------------------------------------------
# Controller: serial and protocol only, no tkinter
# ---------------------------------------------------------------------------


class GimbalController:
    """Owns the FusaiClient plus one command worker and one streamer thread.

    The GUI calls the small command methods; none of them block it.  Commands
    run on the worker (the SDK waits up to command_timeout for an ACK) and the
    streamer sends the coalesced drag target at STREAM_PERIOD_S, so a fast
    mouse never floods the 115200 link.
    """

    def __init__(
        self,
        on_event: Callable[[UiEvent], None],
        port: Optional[str] = None,
        baud: int = DEFAULT_BAUD,
        transport: Any = None,
    ) -> None:
        self._on_event = on_event
        self.port = port
        self.baud = baud
        self._transport = transport
        self._client: Optional[FusaiClient] = None
        self._jobs: "queue.Queue[Optional[Callable[[], None]]]" = queue.Queue()
        self._worker: Optional[threading.Thread] = None
        self._streamer: Optional[threading.Thread] = None
        self._running = threading.Event()
        self._desired: Optional[Tuple[int, int]] = None
        self._desired_lock = threading.Lock()
        self._last_sent: Optional[Tuple[int, int]] = None
        self._ready: Optional[Ready] = None
        self._status: Optional[GimbalStatus] = None
        self._estop_latched = False

    # -- state -----------------------------------------------------------
    @property
    def ready(self) -> Optional[Ready]:
        return self._ready

    @property
    def status(self) -> Optional[GimbalStatus]:
        return self._status

    @property
    def connected(self) -> bool:
        return self._client is not None

    # -- lifecycle -------------------------------------------------------
    def connect(self) -> None:
        if self._worker is not None and self._worker.is_alive():
            return
        self._running.set()
        self._worker = threading.Thread(target=self._worker_loop, name="gimbal-commands", daemon=True)
        self._worker.start()
        self._streamer = threading.Thread(target=self._streamer_loop, name="gimbal-stream", daemon=True)
        self._streamer.start()
        self._jobs.put(self._open_client)

    def disconnect(self) -> None:
        self._running.clear()
        self._jobs.put(None)
        client = self._client
        self._client = None
        if client is not None:
            try:
                client.close()
            except Exception:
                pass
        for thread in (self._worker, self._streamer):
            if thread is not None and thread.is_alive():
                thread.join(timeout=1.5)
        self._worker = None
        self._streamer = None
        self._last_sent = None
        with self._desired_lock:
            self._desired = None

    def _open_client(self) -> None:
        try:
            client = FusaiClient(
                port=None if self._transport is not None else self.port,
                transport=self._transport,
                link=Link.PI,
                baudrate=self.baud,
                auto_heartbeat=True,
                heartbeat_interval=0.1,
                command_timeout=0.4,
                on_gimbal_status=self._on_gimbal_status,
                on_ready=self._on_ready,
                on_error=self._on_error,
            )
            # Publish before open(): the reader thread can deliver READY and
            # GIMBAL_STATUS while open() is still running, and a command button
            # pressed in that window must not see "not connected".
            self._client = client
            try:
                client.open()
            except Exception:
                self._client = None
                raise
            target = (
                "simulated firmware"
                if self._transport is not None
                else "%s @ %d 8N1" % (self.port, self.baud)
            )
            self._emit(UiEvent("link", "已连接 %s" % target))
            try:
                ready = client.wait_ready(timeout=2.0)
                self._ready = ready
                self._emit(UiEvent("ready", payload=ready))
            except ReadyTimeout:
                self._emit(
                    UiEvent(
                        "log",
                        "2 秒内没收到 READY。固件可能早就跑过了，心跳会触发它重发一次；"
                        "若始终收不到状态，先检查 TX/RX 是否交叉、COM 口是否选对。",
                    )
                )
        except Exception as exc:
            self._client = None
            self._emit(UiEvent("link", "连接失败: %s" % exc))

    # -- SDK callbacks (reader thread) -----------------------------------
    def _on_ready(self, ready: Ready) -> None:
        self._ready = ready
        self._emit(UiEvent("ready", payload=ready))

    def _on_gimbal_status(self, status: GimbalStatus) -> None:
        self._status = status
        self._emit(UiEvent("status", payload=status))

    def _on_error(self, event: Any) -> None:
        code = int(getattr(event, "code", 0))
        detail = int(getattr(event, "detail", 0))
        self._emit(UiEvent("error", "固件 ERROR %s detail=0x%02x" % (error_name(code), detail)))

    def _emit(self, event: UiEvent) -> None:
        try:
            self._on_event(event)
        except Exception:
            traceback.print_exc()

    # -- worker ----------------------------------------------------------
    def _worker_loop(self) -> None:
        while True:
            job = self._jobs.get()
            if job is None or not self._running.is_set():
                return
            try:
                job()
            except Exception as exc:
                self._emit(UiEvent("error", "命令失败: %s" % exc))

    def _submit(self, label: str, fn: Callable[[FusaiClient], Any]) -> None:
        if self._client is None:
            self._emit(UiEvent("error", "%s → 未连接" % label))
            return

        def run() -> None:
            client = self._client
            if client is None:
                return
            try:
                result = fn(client)
                if isinstance(result, Ack):
                    self._emit(UiEvent("ack", "%s → %s" % (label, ack_text(result))))
                else:
                    self._emit(UiEvent("log", "%s → ok" % label))
            except Exception as exc:
                self._emit(UiEvent("error", "%s → %s" % (label, exc)))

        self._jobs.put(run)

    # -- coalesced streaming ---------------------------------------------
    def _streamer_loop(self) -> None:
        while self._running.is_set():
            time.sleep(STREAM_PERIOD_S)
            if self._estop_latched:
                continue
            with self._desired_lock:
                desired = self._desired
            if desired is None or desired == self._last_sent:
                continue
            client = self._client
            if client is None:
                continue
            pan, tilt = desired
            self._last_sent = desired
            try:
                ack = client.set_target(pan, tilt)
                self._emit(
                    UiEvent(
                        "ack",
                        "SET_TARGET(%d, %d) → %s" % (pan, tilt, ack_text(ack)),
                    )
                )
            except Exception as exc:
                self._emit(UiEvent("error", "SET_TARGET(%d, %d) → %s" % (pan, tilt, exc)))

    # -- commands (called from the GUI thread) ---------------------------
    def set_target(self, pan: int, tilt: int) -> None:
        """Coalesced target for dragging / sliders."""

        with self._desired_lock:
            self._desired = (clamp(pan, PAN_MIN, PAN_MAX), clamp(tilt, TILT_MIN, TILT_MAX))

    def send_target(self, pan: int, tilt: int) -> None:
        """One immediate, acknowledged SET_TARGET (buttons, absolute entry)."""

        pan = clamp(pan, PAN_MIN, PAN_MAX)
        tilt = clamp(tilt, TILT_MIN, TILT_MAX)
        with self._desired_lock:
            self._desired = (pan, tilt)
        self._last_sent = (pan, tilt)
        self._submit("SET_TARGET(%d, %d)" % (pan, tilt), lambda c: c.set_target(pan, tilt))

    def jog(self, dpan: int, dtilt: int) -> None:
        """Relative step, clamped to the firmware hard +/-80 per axis."""

        dpan = clamp(dpan, -MAX_DELTA, MAX_DELTA)
        dtilt = clamp(dtilt, -MAX_DELTA, MAX_DELTA)
        with self._desired_lock:
            base = self._desired
        if base is None:
            status = self._status
            base = (status.pan, status.tilt) if status is not None else (0, (TILT_MIN + TILT_MAX) // 2)
        self.send_target(base[0] + dpan, base[1] + dtilt)

    def track(self) -> None:
        self._estop_latched = False
        self._last_sent = None
        self._submit("TRACK (SET_MODE 1)", lambda c: c.track_gimbal())

    def release(self) -> None:
        self._estop_latched = False
        self._last_sent = None
        self._submit("RELEASE (SET_MODE 0)", lambda c: c.release())

    def recover(self) -> None:
        """Leave the latched emergency stop: RELEASE then TRACK."""

        def run(client: FusaiClient) -> Any:
            client.release()
            time.sleep(0.05)
            # Returning the TRACK ack makes the log line say ACCEPTED, not just ok.
            return client.track_gimbal()

        self._estop_latched = False
        self._last_sent = None
        self._submit("恢复 (release + track)", lambda c: run(c))

    def estop(self) -> None:
        self._estop_latched = True
        with self._desired_lock:
            self._desired = None
        self._submit("急停 SET_MODE(3)", lambda c: c.emergency_stop())


# ---------------------------------------------------------------------------
# tkinter view
# ---------------------------------------------------------------------------


class GimbalGui:
    """Widgets plus one 25 ms pump that drains the controller event queue."""

    POLL_MS = 25

    def __init__(
        self,
        root: "tk.Tk",
        controller: GimbalController,
        args: argparse.Namespace,
        events: "queue.Queue[UiEvent]",
    ) -> None:
        self.root = root
        self.controller = controller
        self.args = args
        self._events = events
        self._syncing = False
        self._pad_dragging = False
        # UI pan space: positive means "to the right" as the operator sees it.
        self.invert_pan = tk.BooleanVar(value=PAN_INVERT_DEFAULT)
        self.trim = PanTrim()
        self.recorder = CalibRecorder()

        root.title("TestGimbal 云台调试 (PI 侧 / 只发云台指令)")
        root.minsize(1000, 880)
        self._build_connection()
        self._build_mode()
        self._build_angles()
        self._build_calibration()
        self._build_calibration_run()
        self._build_pad()
        self._build_status()
        self._build_log()
        self._bind_keys()

        self._set_connected(False)
        self._update_angle_labels()
        self._update_trim_label(0)
        self.root.after(self.POLL_MS, self._poll_events)
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)
        if args.auto_connect or args.simulate:
            self.root.after(150, self._connect)

    # -- layout ----------------------------------------------------------
    def _build_connection(self) -> None:
        frame = ttk.LabelFrame(self.root, text="连接")
        frame.pack(fill="x", padx=10, pady=(10, 4))

        ttk.Label(frame, text="串口").grid(row=0, column=0, padx=(8, 4), pady=6)
        self.port_var = tk.StringVar(value=self.args.port)
        self.port_box = ttk.Combobox(
            frame, textvariable=self.port_var, width=10, values=self._list_ports()
        )
        self.port_box.grid(row=0, column=1, padx=4)
        ttk.Button(frame, text="↻", width=3, command=self._refresh_ports).grid(
            row=0, column=2, padx=(0, 8)
        )

        ttk.Label(frame, text="波特率").grid(row=0, column=3, padx=(8, 4))
        self.baud_var = tk.StringVar(value=str(self.args.baud))
        ttk.Entry(frame, textvariable=self.baud_var, width=8).grid(row=0, column=4, padx=4)

        self.connect_btn = ttk.Button(frame, text="连接", command=self._connect)
        self.connect_btn.grid(row=0, column=5, padx=8)
        self.disconnect_btn = ttk.Button(frame, text="断开", command=self._disconnect)
        self.disconnect_btn.grid(row=0, column=6, padx=(0, 8))

        self.link_var = tk.StringVar(value="未连接")
        ttk.Label(frame, textvariable=self.link_var).grid(row=0, column=7, padx=8, sticky="w")

    def _build_mode(self) -> None:
        frame = ttk.LabelFrame(self.root, text="运动模式")
        frame.pack(fill="x", padx=10, pady=4)

        self.track_btn = ttk.Button(frame, text="跟踪 TRACK", command=self.controller.track)
        self.track_btn.grid(row=0, column=0, padx=8, pady=6)
        self.release_btn = ttk.Button(frame, text="释放 RELEASE", command=self.controller.release)
        self.release_btn.grid(row=0, column=1, padx=8)
        self.recover_btn = ttk.Button(
            frame, text="恢复 (release+track)", command=self.controller.recover
        )
        self.recover_btn.grid(row=0, column=2, padx=8)
        self.estop_btn = ttk.Button(frame, text="■ 急停 EMERGENCY", command=self.controller.estop)
        self.estop_btn.grid(row=0, column=3, padx=8)

        self.mode_var = tk.StringVar(value="state=-  owner=-")
        ttk.Label(frame, textvariable=self.mode_var).grid(row=0, column=4, padx=12, sticky="w")

    def _build_angles(self) -> None:
        frame = ttk.LabelFrame(self.root, text="目标角度（0.01°，拖动滑条即时连续下发）")
        frame.pack(fill="x", padx=10, pady=4)

        ttk.Label(frame, text="PAN").grid(row=0, column=0, padx=(8, 4), pady=(6, 0), sticky="e")
        self.pan_var = tk.DoubleVar(value=0.0)
        self.pan_scale = tk.Scale(
            frame,
            from_=PAN_MIN,
            to=PAN_MAX,
            orient="horizontal",
            resolution=10,
            showvalue=False,
            variable=self.pan_var,
            command=self._on_scale,
        )
        self.pan_scale.grid(row=0, column=1, sticky="ew", padx=4, pady=(6, 0))
        self.pan_label = ttk.Label(frame, text="+0.00°", width=10, anchor="e")
        self.pan_label.grid(row=0, column=2, padx=(4, 8), pady=(6, 0))

        ttk.Label(frame, text="TILT").grid(row=1, column=0, padx=(8, 4), pady=(4, 8), sticky="e")
        self.tilt_var = tk.DoubleVar(value=4500.0)
        self.tilt_scale = tk.Scale(
            frame,
            from_=TILT_MIN,
            to=TILT_MAX,
            orient="horizontal",
            resolution=10,
            showvalue=False,
            variable=self.tilt_var,
            command=self._on_scale,
        )
        self.tilt_scale.grid(row=1, column=1, sticky="ew", padx=4, pady=(4, 8))
        self.tilt_label = ttk.Label(frame, text="+45.00°", width=10, anchor="e")
        self.tilt_label.grid(row=1, column=2, padx=(4, 8), pady=(4, 8))
        frame.columnconfigure(1, weight=1)

        row = ttk.Frame(frame)
        row.grid(row=2, column=0, columnspan=3, sticky="w", padx=8, pady=(0, 8))
        ttk.Label(row, text="跳转").pack(side="left")
        self.goto_pan = tk.StringVar(value="0")
        self.goto_tilt = tk.StringVar(value="4500")
        ttk.Entry(row, textvariable=self.goto_pan, width=7).pack(side="left", padx=4)
        ttk.Entry(row, textvariable=self.goto_tilt, width=7).pack(side="left", padx=4)
        self.send_btn = ttk.Button(row, text="发送绝对目标", command=self._on_send_abs)
        self.send_btn.pack(side="left", padx=4)
        ttk.Button(row, text="中位 (0°,45°)", command=self._goto_center).pack(side="left", padx=8)
        ttk.Checkbutton(
            row, text="左右反向 (PAN)", variable=self.invert_pan, command=self._on_invert_changed
        ).pack(side="left", padx=(8, 0))
        ttk.Label(row, text="微调步长").pack(side="left", padx=(16, 2))
        self.step_var = tk.StringVar(value="0.5°")
        ttk.Combobox(
            row,
            textvariable=self.step_var,
            width=6,
            state="readonly",
            values=("0.1°", "0.5°", "1.0°", "2.0°"),
        ).pack(side="left")
        ttk.Label(row, text="  方向键微调，Esc 急停").pack(side="left", padx=8)

    def _build_calibration(self) -> None:
        frame = ttk.LabelFrame(self.root, text="误差校准：TILT 换向引起的 PAN 偏移补偿")
        frame.pack(fill="x", padx=10, pady=4)

        self.trim_enabled = tk.BooleanVar(value=False)
        ttk.Checkbutton(frame, text="启用补偿", variable=self.trim_enabled).grid(
            row=0, column=0, padx=(8, 12), pady=6, sticky="w"
        )

        ttk.Label(frame, text="静态误差°").grid(row=0, column=1, sticky="e")
        self.trim_static = tk.DoubleVar(value=3.50)
        tk.Spinbox(
            frame, textvariable=self.trim_static, from_=-45.0, to=45.0, increment=0.1,
            width=7, format="%.2f",
        ).grid(row=0, column=2, padx=4)

        ttk.Label(frame, text="瞬态峰值°").grid(row=0, column=3, padx=(12, 4), sticky="e")
        self.trim_transient = tk.DoubleVar(value=1.00)
        tk.Spinbox(
            frame, textvariable=self.trim_transient, from_=-45.0, to=45.0, increment=0.1,
            width=7, format="%.2f",
        ).grid(row=0, column=4, padx=4)

        ttk.Label(frame, text="↑上升行程°").grid(row=0, column=5, padx=(12, 4), sticky="e")
        self.trim_rise = tk.DoubleVar(value=8.10)
        tk.Spinbox(
            frame, textvariable=self.trim_rise, from_=0.00, to=45.0, increment=0.50,
            width=7, format="%.2f",
        ).grid(row=0, column=6, padx=4)

        ttk.Label(frame, text="↓恢复行程°").grid(row=0, column=7, padx=(12, 4), sticky="e")
        self.trim_fall = tk.DoubleVar(value=1.00)
        tk.Spinbox(
            frame, textvariable=self.trim_fall, from_=0.00, to=45.0, increment=0.50,
            width=7, format="%.2f",
        ).grid(row=0, column=8, padx=4)

        ttk.Label(frame, text="限幅°").grid(row=1, column=1, pady=(6, 0), sticky="e")
        self.trim_limit = tk.DoubleVar(value=5.00)
        tk.Spinbox(
            frame, textvariable=self.trim_limit, from_=0.00, to=45.0, increment=0.5,
            width=7, format="%.2f",
        ).grid(row=1, column=2, pady=(6, 0), padx=4)

        self.trim_accumulate = tk.BooleanVar(value=True)
        ttk.Checkbutton(frame, text="换向累加", variable=self.trim_accumulate).grid(
            row=1, column=3, pady=(6, 0), padx=(12, 4), sticky="w"
        )

        self.trim_var = tk.StringVar(value="trim +0.00°")
        ttk.Label(frame, textvariable=self.trim_var, width=20).grid(
            row=1, column=4, columnspan=2, pady=(6, 0), sticky="w", padx=4
        )
        ttk.Button(frame, text="清零 trim", command=self._reset_trim).grid(
            row=1, column=6, pady=(6, 0), padx=4
        )
        ttk.Button(frame, text="基准=当前角度", command=self._sync_trim).grid(
            row=1, column=7, pady=(6, 0), padx=4
        )

        ttk.Label(
            frame,
            text="换向时补偿从 0 开始，走「↑上升行程」线性长到「静态+瞬态（峰值）」，"
                 "再走「↓恢复行程」回落到静态；同向连动不再叠加，总计到限幅即停。"
                 "向上换向往右补、向下换向往左补。",
            foreground="#8899aa",
        ).grid(row=2, column=0, columnspan=9, sticky="w", padx=8, pady=(6, 6))

    def _build_calibration_run(self) -> None:
        frame = ttk.LabelFrame(self.root, text="测量：按住方向键让画面竖直走直线，再自动拟合上面的参数")
        frame.pack(fill="x", padx=10, pady=4)

        self.rec_btn = ttk.Button(frame, text="开始记录", command=self._toggle_recording)
        self.rec_btn.grid(row=0, column=0, padx=(8, 4), pady=6)
        self.csv_btn = ttk.Button(frame, text="导出 CSV", command=self._export_csv, state="disabled")
        self.csv_btn.grid(row=0, column=1, padx=4)

        self.rec_var = tk.StringVar(value="未记录")
        ttk.Label(frame, textvariable=self.rec_var).grid(row=0, column=2, padx=12, sticky="w")

        ttk.Label(
            frame,
            text="记录时补偿临时关闭：用 TILT 键上下走、用 PAN 键把画面保持竖直；"
                 "结束后用你按出来的 PAN 修正量拟合静态/峰值/上升/恢复。",
            foreground="#8899aa",
        ).grid(row=1, column=0, columnspan=3, sticky="w", padx=8, pady=(0, 6))

    def _record_calib(self, pan: int, tilt: int) -> None:
        sample = self.recorder.record(pan, tilt, int(round(self.trim.trim)))
        if sample is not None:
            self.rec_var.set(
                "记录中：样本 %d · 片段 %d"
                % (len(self.recorder.samples), len(self.recorder.segments()))
            )

    def _toggle_recording(self) -> None:
        if self.recorder.active:
            self._finish_recording()
            return
        self.recorder.start()
        self.trim_enabled.set(False)
        self.rec_btn.configure(text="结束并拟合")
        self.csv_btn.configure(state="normal")
        self.rec_var.set("记录中：样本 0 · 片段 0")
        self._log("开始测量：补偿已临时关闭。用方向键上下走，用 PAN 键把画面拉直，走 2~3 个来回。")

    def _finish_recording(self) -> None:
        self.recorder.stop()
        self.rec_btn.configure(text="开始记录")
        fitted = self.recorder.fit()
        if fitted is None:
            self.rec_var.set("没有可用数据：请上下各走一段")
            self._log("测量结束：没有可用数据（垂直行程不足或没有换向）")
            return

        static = max(0.0, fitted["static"]) / 100.0
        transient = max(0.0, fitted["transient"]) / 100.0
        rise = max(0.0, fitted["rise"]) / 100.0
        fall = max(0.0, fitted["fall"]) / 100.0
        self.trim_static.set(round(static, 2))
        self.trim_transient.set(round(transient, 2))
        self.trim_rise.set(round(rise, 2))
        self.trim_fall.set(round(fall, 2))
        spread = max(0.0, fitted.get("spread", 0.0)) / 100.0
        text = "拟合：静态 %.2f° ±%.2f° 峰值 %.2f° ↑%.2f° ↓%.2f°" % (
            static, spread, transient, rise, fall)
        self.rec_var.set(text + "（%d 片段 / %d 样本）" % (fitted["runs"], fitted["samples"]))
        self._log(text + "（%d 片段 %d 样本）" % (fitted["runs"], fitted["samples"]))
        if spread > 0.4:
            self._log("各段静差差异较大（±%.2f°）：多为某一段没走到位或按键步长过大；"
                      "建议用 0.1° 步长、每段都走满。" % spread)
        self._log("参数已写入上面的输入框；确认无误后再勾选“启用补偿”。")

    def _export_csv(self) -> None:
        if not self.recorder.samples:
            self._log("没有可导出的样本")
            return
        stamp = time.strftime("%Y%m%d_%H%M%S")
        path = Path(__file__).resolve().parent / ("calib_%s.csv" % stamp)
        count = self.recorder.to_csv(path)
        self._log("已导出 %d 个样本：%s" % (count, path))

    def _build_pad(self) -> None:
        frame = ttk.LabelFrame(self.root, text="摇杆：拖拽直接给目标角度（X = PAN，Y = TILT）")
        frame.pack(fill="both", expand=True, padx=10, pady=4)

        self.pad = tk.Canvas(
            frame,
            width=PAD_SIZE,
            height=PAD_SIZE,
            background="#101418",
            highlightthickness=1,
        )
        self.pad.pack(side="left", padx=10, pady=10)
        self.pad.bind("<Button-1>", self._on_pad_press)
        self.pad.bind("<B1-Motion>", self._on_pad_drag)
        self.pad.bind("<ButtonRelease-1>", self._on_pad_release)

        side = ttk.Frame(frame)
        side.pack(side="left", fill="both", expand=True, padx=10, pady=10)
        self.pad_info = tk.StringVar(value="拖拽或按方向键")
        ttk.Label(side, textvariable=self.pad_info, justify="left").pack(anchor="w")
        ttk.Separator(side, orient="horizontal").pack(fill="x", pady=8)
        ttk.Label(side, text="最新 GIMBAL_STATUS", font=("", 9, "bold")).pack(anchor="w")
        self.current_var = tk.StringVar(value="-")
        ttk.Label(side, textvariable=self.current_var, justify="left").pack(anchor="w", pady=(2, 0))
        ttk.Label(
            side,
            text="绿点 = 固件报告的当前位置（状态帧 1 Hz）\n蓝十字 = 本机目标",
            foreground="#8899aa",
        ).pack(anchor="w", pady=(8, 0))

    def _build_status(self) -> None:
        frame = ttk.LabelFrame(self.root, text="链路状态")
        frame.pack(fill="x", padx=10, pady=4)
        self.status_var = tk.StringVar(value="等待数据…")
        ttk.Label(frame, textvariable=self.status_var, justify="left").pack(
            anchor="w", padx=8, pady=6
        )

    def _build_log(self) -> None:
        frame = ttk.LabelFrame(self.root, text="日志")
        frame.pack(fill="both", expand=True, padx=10, pady=(4, 10))
        self.log = tk.Text(
            frame,
            height=5,
            state="disabled",
            wrap="none",
            background="#101418",
            foreground="#cfe3ff",
        )
        scroll = ttk.Scrollbar(frame, orient="vertical", command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        self.log.pack(side="left", fill="both", expand=True, padx=(8, 0), pady=8)
        scroll.pack(side="right", fill="y", padx=(0, 8), pady=8)

    # -- helpers ---------------------------------------------------------
    def _list_ports(self) -> Sequence[str]:
        try:
            from serial.tools import list_ports
        except Exception:
            return ()
        return [port.device for port in list_ports.comports()]

    def _refresh_ports(self) -> None:
        self.port_box.configure(values=self._list_ports())

    def _set_connected(self, connected: bool) -> None:
        state = "normal" if connected else "disabled"
        for widget in (
            self.track_btn,
            self.release_btn,
            self.recover_btn,
            self.estop_btn,
            self.send_btn,
        ):
            widget.configure(state=state)
        self.connect_btn.configure(state="disabled" if connected else "normal")
        self.disconnect_btn.configure(state="normal" if connected else "disabled")

    def _log(self, text: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        self.log.configure(state="normal")
        self.log.insert("end", "[%s] %s\n" % (stamp, text))
        total = int(self.log.index("end-1c").split(".")[0])
        if total > 420:
            self.log.delete("1.0", "%d.0" % (total - 300))
        self.log.see("end")
        self.log.configure(state="disabled")

    def _current_target(self) -> Tuple[int, int]:
        return int(round(self.pan_var.get())), int(round(self.tilt_var.get()))

    # -- pan direction ---------------------------------------------------
    def _pan_ui_to_wire(self, pan: int) -> int:
        """UI right-positive pan to the protocol's own sign."""

        return -int(pan) if self.invert_pan.get() else int(pan)

    def _pan_wire_to_ui(self, pan: int) -> int:
        """Protocol pan to the UI right-positive space (the transform inverts itself)."""

        return -int(pan) if self.invert_pan.get() else int(pan)

    # -- cross-axis trim --------------------------------------------------
    def _var_float(self, var: "tk.Variable", default: float) -> float:
        try:
            return float(var.get())
        except (tk.TclError, ValueError):
            return default

    def _current_trim(self) -> PanTrim:
        trim = self.trim
        trim.enabled = bool(self.trim_enabled.get())
        trim.static = int(round(self._var_float(self.trim_static, 0.0) * 100.0))
        trim.transient = int(round(self._var_float(self.trim_transient, 0.0) * 100.0))
        trim.rise = int(round(self._var_float(self.trim_rise, 0.0) * 100.0))
        trim.fall = int(round(self._var_float(self.trim_fall, 0.0) * 100.0))
        trim.limit = int(round(self._var_float(self.trim_limit, 0.0) * 100.0))
        trim.accumulate = bool(self.trim_accumulate.get())
        return trim

    def _update_trim_label(self, total: Optional[int] = None) -> None:
        value = int(round(self.trim.trim)) if total is None else int(total)
        self.trim_var.set("trim %+.2f°  (%d)" % (deg(value), value))

    def _log_comp(self, delta: int, total: int) -> None:
        self._log("PAN 补偿 %+.2f°（trim %+.2f°）" % (deg(delta), deg(total)))

    def _send_trimmed(self, pan: int, tilt: int, discrete: bool) -> None:
        """Run the reversal trim, then send: wire pan, UI tilt.

        discrete=True waits for an ACK (button, absolute entry, arrow key);
        discrete=False is the coalesced drag path of the controller.
        """

        trim = self._current_trim()
        pan_out, step, total = trim.command(pan, tilt)
        self._update_trim_label(total)
        if step:
            self._log_comp(step, total)
        if discrete:
            self.controller.send_target(self._pan_ui_to_wire(pan_out), tilt)
        else:
            self.controller.set_target(self._pan_ui_to_wire(pan_out), tilt)

    def _reset_trim(self) -> None:
        self.trim.reset()
        self._update_trim_label(0)
        self._log("PAN 补偿已清零")

    def _sync_trim(self) -> None:
        tilt = self._current_target()[1]
        self.trim.sync(tilt)
        self._log("补偿基准 = 当前 TILT %+.2f°（下一次动作从这里算 Δtilt）" % deg(tilt))

    def _on_invert_changed(self) -> None:
        """Keep the commanded pose while the axis meaning flips; send nothing."""

        self._syncing = True
        self.pan_var.set(-float(self._current_target()[0]))
        self._syncing = False
        self._update_angle_labels()
        if self.trim.trim:
            # The trim lives in the UI space, so it has to flip with the axis to
            # keep correcting the same physical direction.
            self.trim.trim = -self.trim.trim
            self._update_trim_label()
        self._log(
            "PAN 方向翻转：界面向右 = 云台向右（协议值取反，日志仍记协议原值）"
            if self.invert_pan.get()
            else "PAN 方向恢复协议正方向（界面右 = 协议 +PAN）"
        )

    # -- connection ------------------------------------------------------
    def _connect(self) -> None:
        port = self.port_var.get().strip()
        try:
            baud = int(self.baud_var.get().strip() or DEFAULT_BAUD)
        except ValueError:
            self._log("波特率必须是数字")
            return
        if not port and not self.args.simulate:
            self._log("请选择串口（或用 --simulate）")
            return
        self.controller.port = port or None
        self.controller.baud = baud
        self.controller.connect()
        self._set_connected(True)

    def _disconnect(self) -> None:
        self.controller.disconnect()
        self._set_connected(False)
        self.link_var.set("未连接")
        self._log("已断开")

    # -- angle controls --------------------------------------------------
    def _update_angle_labels(self) -> None:
        pan, tilt = self._current_target()
        self.pan_label.configure(text="%+.2f°" % deg(pan))
        self.tilt_label.configure(text="%+.2f°" % deg(tilt))

    def _on_scale(self, _value: str) -> None:
        self._update_angle_labels()
        if self._syncing:
            return
        self._send_trimmed(*self._current_target(), discrete=False)

    def _goto_center(self) -> None:
        self._apply_target(0, (TILT_MIN + TILT_MAX) // 2)

    def _apply_target(self, pan: int, tilt: int) -> None:
        pan = clamp(pan, PAN_MIN, PAN_MAX)
        tilt = clamp(tilt, TILT_MIN, TILT_MAX)
        self._syncing = True
        self.pan_var.set(float(pan))
        self.tilt_var.set(float(tilt))
        self._syncing = False
        self._update_angle_labels()
        self._record_calib(pan, tilt)
        self._send_trimmed(pan, tilt, discrete=True)

    def _on_send_abs(self) -> None:
        try:
            pan = int(float(self.goto_pan.get()))
            tilt = int(float(self.goto_tilt.get()))
        except ValueError:
            self._log("绝对目标必须是整数（0.01° 单位）")
            return
        self._apply_target(pan, tilt)

    def _step_units(self) -> int:
        try:
            return max(1, int(round(float(self.step_var.get().rstrip("°")) * 100)))
        except ValueError:
            return 50

    # -- pad -------------------------------------------------------------
    def _pad_to_angle(self, x: int, y: int) -> Tuple[int, int]:
        span = PAD_SIZE - 2 * PAD_MARGIN
        fx = min(1.0, max(0.0, (x - PAD_MARGIN) / span))
        fy = min(1.0, max(0.0, (y - PAD_MARGIN) / span))
        pan = int(round(PAN_MIN + fx * (PAN_MAX - PAN_MIN)))
        tilt = int(round(TILT_MAX - fy * (TILT_MAX - TILT_MIN)))
        return clamp(pan, PAN_MIN, PAN_MAX), clamp(tilt, TILT_MIN, TILT_MAX)

    def _angle_to_pad(self, pan: int, tilt: int) -> Tuple[float, float]:
        span = PAD_SIZE - 2 * PAD_MARGIN
        fx = (pan - PAN_MIN) / (PAN_MAX - PAN_MIN)
        fy = (tilt - TILT_MIN) / (TILT_MAX - TILT_MIN)
        return PAD_MARGIN + fx * span, PAD_MARGIN + (1.0 - fy) * span

    def _on_pad_press(self, event: "tk.Event") -> None:
        self._pad_dragging = True
        self._on_pad_drag(event)

    def _on_pad_drag(self, event: "tk.Event") -> None:
        if not self._pad_dragging:
            return
        pan, tilt = self._pad_to_angle(event.x, event.y)
        self.pad_info.set("目标 PAN %+.2f°   TILT %+.2f°" % (deg(pan), deg(tilt)))
        self._syncing = True
        self.pan_var.set(float(pan))
        self.tilt_var.set(float(tilt))
        self._syncing = False
        self._update_angle_labels()
        self._send_trimmed(pan, tilt, discrete=False)

    def _on_pad_release(self, _event: "tk.Event") -> None:
        self._pad_dragging = False

    def _draw_pad(self) -> None:
        self.pad.delete("all")
        edge = PAD_SIZE - PAD_MARGIN
        self.pad.create_rectangle(PAD_MARGIN, PAD_MARGIN, edge, edge, outline="#3a4650")
        self.pad.create_line(PAD_SIZE // 2, PAD_MARGIN, PAD_SIZE // 2, edge, fill="#243040")
        self.pad.create_line(PAD_MARGIN, PAD_SIZE // 2, edge, PAD_SIZE // 2, fill="#243040")

        status = self.controller.status
        if status is not None:
            ax, ay = self._angle_to_pad(self._pan_wire_to_ui(status.pan), status.tilt)
            self.pad.create_oval(ax - 5, ay - 5, ax + 5, ay + 5, fill="#39d353", outline="")

        pan, tilt = self._current_target()
        tx, ty = self._angle_to_pad(pan, tilt)
        self.pad.create_line(tx - 9, ty, tx + 9, ty, fill="#4aa3ff", width=2)
        self.pad.create_line(tx, ty - 9, tx, ty + 9, fill="#4aa3ff", width=2)

        # Orange tick: the pan actually on the wire after the trim correction.
        trim_units = int(round(self.trim.trim))
        if self.trim.enabled and abs(trim_units) >= 1:
            cx, _cy = self._angle_to_pad(clamp(pan + trim_units, PAN_MIN, PAN_MAX), tilt)
            self.pad.create_line(cx, ty - 12, cx, ty + 12, fill="#ffaa33", width=2)

    # -- keys ------------------------------------------------------------
    def _jog_ui(self, dpan_ui: int, dtilt_ui: int) -> None:
        """One absolute target per key press, so the per-move trim fires once."""

        pan, tilt = self._current_target()
        self._apply_target(pan + dpan_ui, tilt + dtilt_ui)

    def _bind_keys(self) -> None:
        self.root.bind("<Left>", lambda _e: self._jog_ui(-self._step_units(), 0))
        self.root.bind("<Right>", lambda _e: self._jog_ui(self._step_units(), 0))
        self.root.bind("<Up>", lambda _e: self._jog_ui(0, self._step_units()))
        self.root.bind("<Down>", lambda _e: self._jog_ui(0, -self._step_units()))
        self.root.bind("<Escape>", lambda _e: self.controller.estop())

    # -- event pump ------------------------------------------------------
    def _poll_events(self) -> None:
        latest_status: Optional[GimbalStatus] = None
        while True:
            try:
                event = self._events.get_nowait()
            except queue.Empty:
                break
            if event.kind == "status":
                latest_status = event.payload
            elif event.kind == "ready":
                ready: Ready = event.payload
                self.link_var.set("已连接 · READY v%d.%d" % (ready.version_major, ready.version_minor))
                self._log(
                    "READY v%d.%d flags=0x%02x has_gimbal=%s"
                    % (ready.version_major, ready.version_minor, ready.flags, ready.has_gimbal)
                )
            elif event.kind == "link":
                self._log(event.text)
                if "连接失败" in event.text:
                    self._set_connected(False)
                    self.link_var.set("未连接")
            elif event.kind in ("ack", "error", "log"):
                self._log(event.text)

        if latest_status is not None:
            self._apply_status(latest_status)
        self._draw_pad()
        self.root.after(self.POLL_MS, self._poll_events)

    def _apply_status(self, status: GimbalStatus) -> None:
        text = "state=%s  owner=%s  errors=%d  flags=%s" % (
            gimbal_state_name(status.gimbal_state),
            owner_name(status.owner),
            status.error_count,
            flags_text(status.flags),
        )
        self.mode_var.set(text)
        self.status_var.set("GIMBAL_STATUS  " + text)
        pan_ui = self._pan_wire_to_ui(status.pan)
        self.current_var.set(
            "PAN  %+.2f°  (raw %d)\nTILT %+.2f°  (%d)\n%s"
            % (deg(pan_ui), status.pan, deg(status.tilt), status.tilt, text)
        )

    def _on_close(self) -> None:
        try:
            self.controller.disconnect()
        except Exception:
            pass
        self.root.destroy()


# ---------------------------------------------------------------------------
# entry point
# ---------------------------------------------------------------------------


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="TestGimbal 云台调试 GUI（PI 侧，只发云台指令）")
    parser.add_argument("--port", default=DEFAULT_PORT, help="串口名，默认 COM7")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="波特率，默认 115200")
    parser.add_argument("--simulate", action="store_true", help="用内置模拟固件，不需要板子")
    parser.add_argument("--auto-connect", action="store_true", help="启动后自动连接")
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)

    events: "queue.Queue[UiEvent]" = queue.Queue()
    simulator: Optional[SimulatedFirmware] = None
    transport: Any = None
    if args.simulate:
        simulator = SimulatedFirmware()
        transport = simulator.client_transport()
        simulator.start()

    try:
        root = tk.Tk()
    except Exception as exc:
        print("无法创建窗口: %s" % exc, file=sys.stderr)
        return 1

    controller = GimbalController(
        on_event=events.put,
        port=None if simulator is not None else args.port,
        baud=args.baud,
        transport=transport,
    )
    gui = GimbalGui(root, controller, args, events)
    if simulator is not None:
        gui._log("模拟模式：内置固件模型（不需要板子）")

    try:
        root.mainloop()
    finally:
        if simulator is not None:
            simulator.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
