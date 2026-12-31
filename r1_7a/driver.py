# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""CAP driver for the Unitree R1-7A. No hardware access during import or creation."""

import math
import os
import re
import stat
import threading
import time
from contextlib import contextmanager
from contextvars import copy_context
from numbers import Real

from . import arm
from .arm import ZERO, cap_set_language_reader, integer, number, seven, tr
from .transport import Bus

STOP = [
    {"q": 0.0, "dq": 0.0, "tau": 0.0, "kp": 0.0, "kd": 0.0, "mode": 0} for _ in ZERO
]
FIELDS = (
    "q",
    "dq",
    "tau_est",
    "mode",
    "timeout",
    "error_code",
    "warning_code",
    "temp_winding",
    "temp_driver",
    "voltage",
    "seq",
    "age_s",
)
FRESH_S = 0.05
STILL = 0.05  # rad/s, checked on two consecutive Stop responses
TOLERANCE = 0.07  # SDK low-level creep completion threshold, rad


class Unconfirmed(RuntimeError):
    outcome_unknown = True


def normalize_port(port: str) -> str:
    if not isinstance(port, str) or not port.strip() or "\x00" in port:
        raise ValueError(tr("port"))
    cleaned = port.strip()
    win_candidate = cleaned.removeprefix("\\\\.\\")
    match = re.fullmatch(r"COM(\d+)", win_candidate, re.IGNORECASE)
    if match:
        num = int(match.group(1))
        if num < 1:
            raise ValueError(tr("com"))
        return f"COM{num}"
    if cleaned.startswith("/dev/") and ".." not in cleaned.split("/"):
        return os.path.realpath(cleaned)
    raise ValueError(tr("serial"))


def resource(config):
    backend = config.get("backend", arm.DEFAULTS["backend"])
    port = config.get("port", arm.DEFAULTS["port"])
    hand = config.get("hand")
    if hand not in arm.HANDS:
        raise ValueError(tr("hand"))
    if backend == "mock":
        if not isinstance(port, str):
            raise ValueError(tr("virtualBus"))
        return f"r1_7a:mock:{hand}:{port}"
    if backend != "serial":
        raise ValueError(tr("backend"))
    return "serial:" + normalize_port(port)


class MockBus:
    """Deterministic motor-frame loopback. No physics, wall-clock delays or hardware."""

    def __init__(self, calibration):
        self.rows = [
            {
                "q": -offset / (direction * scale),
                "dq": 0.0,
                "tau_est": 0.0,
                "mode": 0,
                "timeout": 0,
                "error_code": 0,
                "warning_code": 0,
                "temp_winding": 25,
                "temp_driver": 25,
                "voltage": 0.0,
                "seq": 1,
                "age_s": 0.0,
            }
            for direction, scale, offset in calibration
        ]

    def read(self):
        return [row.copy() for row in self.rows]

    def step(self, commands):
        for row, c in zip(self.rows, commands, strict=True):
            if c["mode"] and c["kp"]:
                row["q"] = c["q"]
            row.update(
                mode=c["mode"],
                seq=row["seq"] + 1,
                dq=c["dq"] if c["mode"] and c["kd"] else 0.0,
                tau_est=c["tau"] if c["mode"] else 0.0,
            )

    def clear(self):
        for row in self.rows:
            row.update(error_code=0, warning_code=0, timeout=0)

    def reset(self):
        self.clear()
        self.step(STOP)


class Arm:
    def __init__(self, config):
        unexpected = config.keys() - (arm.DEFAULTS.keys() | {"hand"})
        if unexpected:
            raise ValueError(tr("config", sorted(unexpected)))
        c = {**arm.DEFAULTS, **config}
        self.bus_id = resource(c)
        self.hand = c["hand"]
        self.names, self.limits, self.velocity, self.effort = arm.model(self.hand)
        self.mock = c["backend"] == "mock"
        self.port = c["port"]
        self.baud = integer(c["baud"], "baud", 1, 2**31 - 1)
        self.ids = [
            integer(i, "motor_id", 0, 14) for i in seven(c["motor_ids"], "motor_ids")
        ]
        if len(set(self.ids)) != 7:
            raise ValueError(tr("duplicateMotor"))
        if type(c["allow_motion"]) is not bool:
            raise ValueError(tr("allowMotion"))
        self.allow_motion = c["allow_motion"]
        self.rate = integer(c["rate_hz"], "rate_hz", 50, 100)
        self.kp = number(c["kp"], "kp", 1e-6, 60)
        self.kd = number(c["kd"], "kd", 0, 1)
        self.lead = number(c["lead"], "lead", 0.01, 0.1)
        self.max_error = number(c["max_error"], "max_error", 0.01, 0.6)
        self.speeds = [number(c["speed"], "speed", 0.01, 4)] * 4 + [
            number(c["wrist_speed"], "wrist_speed", 0.01, 6)
        ] * 3
        self.calib = arm.calibration(c["calibration"], hand=self.hand)
        self.gain = [d * scale for d, scale, _ in self.calib]
        self.bus = MockBus(self.calib) if self.mock else None
        self._last = self.bus.read() if self.mock else [None] * 7
        self._stamp = time.monotonic()
        self._checkpoint = None
        self._stream_lock = threading.RLock()
        self._stream_stop = None
        self._stream_fault = None
        self._deadline = 0.0
        self._remaining = 0

    @contextmanager
    def __cap_control__(self, checkpoint):
        self._checkpoint = checkpoint
        try:
            yield
        finally:
            self._checkpoint = None

    def _check(self):
        if self._checkpoint is not None:
            self._checkpoint()

    def info(self):
        return {
            "hand": self.hand,
            "backend": "mock" if self.mock else "serial",
            "allow_motion": self.allow_motion,
            "joints": self.names,
            "motor_ids": self.ids,
            "limits": self.limits,
            "velocity": self.velocity,
            "effort": self.effort,
            "speed": self.speeds,
            "rate_hz": self.rate,
            "calibration": self.calib,
        }

    def _feedback(self, motor=False):
        age = 0.0 if self.mock else time.monotonic() - self._stamp
        out = {key: [] for key in FIELDS}
        for i, row in enumerate(self._last):
            if row is not None:
                row = row.copy()
                row["age_s"] += age
                if not motor:
                    row["q"] = self.gain[i] * row["q"] + self.calib[i][2]
                    row["dq"] *= self.gain[i]
                    row["tau_est"] *= self.gain[i]
            for key in FIELDS:
                out[key].append(row[key] if row is not None else None)
        ready = [a is not None and a <= FRESH_S for a in out["age_s"]]
        return dict(
            out,
            ready=ready,
            fresh=all(ready),
            hand=self.hand,
            backend="mock" if self.mock else "serial",
            frame="motor" if motor else "urdf",
        )

    def state(self):
        return self._feedback()

    def motor_state(self):
        return self._feedback(motor=True)

    def demo_plan(self, start, margin=0.05):
        return arm.demo_plan(start, margin, self.names, self.limits)

    def _open_bus(self):
        if self._stream_stop:
            raise RuntimeError(tr("streamActive"))
        if not self.mock:
            # Open only inside CAP's exclusive section, even across two configurations.
            canonical = normalize_port(self.port)
            if "serial:" + canonical != self.bus_id:
                raise RuntimeError(tr("portChanged"))
            if os.name != "nt" and (
                not canonical.startswith("/dev/")
                or not stat.S_ISCHR(os.stat(canonical).st_mode)
            ):
                raise ValueError(tr("charDevice"))
            self.bus = Bus(canonical, self.baud, self.ids)
            self._last = [None] * 7

    def _close_bus(self):
        if not self.mock and self.bus is not None:
            bus, self.bus = self.bus, None
            bus.close()

    @contextmanager
    def _connected(self):
        self._open_bus()
        try:
            self._check()
            yield
        finally:
            self._close_bus()

    def _wait(self, seconds):
        if not self.mock and seconds > 0:
            time.sleep(seconds)

    def _exchange(self, commands, *, stopping=False):
        # A sticky "feedback ready" bit cannot prove that THIS frame was received.
        start = time.monotonic()
        try:
            before = self.bus.read()
        except OSError:
            if stopping:
                self.bus.step(STOP)
            raise
        if not stopping:
            self._check()
        self.bus.step(commands)
        while True:
            rows = self.bus.read()
            if any(
                row and not all(math.isfinite(v) for v in row.values()) for row in rows
            ):
                raise Unconfirmed(tr("finiteFeedback"))
            self._last = rows
            self._stamp = time.monotonic()
            missing = [
                self.names[i]
                for i, row in enumerate(rows)
                if not row
                or not 0 <= row["age_s"] <= FRESH_S
                or (before[i] and row["seq"] <= before[i]["seq"])
            ]
            if not missing:
                break
            if self.mock or self._stamp - start >= FRESH_S:
                raise Unconfirmed(tr("missingFeedback", ', '.join(missing)))
            self._wait(0.0003)
        self._wait(1 / self.rate - (time.monotonic() - start))
        state = self.state()
        if not state["fresh"]:
            raise Unconfirmed(tr("stale"))
        return state

    def _halt(self):
        stable = 0
        reason = tr("stillMoving")
        deadline = time.monotonic() + 0.5
        for _ in range(math.ceil(0.5 * self.rate)):
            if time.monotonic() >= deadline:
                break
            try:
                state = self._exchange(STOP, stopping=True)
            except Unconfirmed as exc:
                # Only Stop may be repeated on uncertain delivery.
                reason = str(exc)
                stable = 0
                continue
            if state["mode"] == [0] * 7 and max(map(abs, state["dq"])) <= STILL:
                stable += 1
                if stable == 2:
                    return dict(state, confirmed=True)
            else:
                stable = 0
        raise Unconfirmed(tr("stopUnconfirmed", reason))

    def stop(self):
        with self._stream_lock:
            if self._stream_stop:
                return self.stream_close()
        with self._connected():
            return self._halt()

    def verify(self):
        state = self.stop()
        return state["confirmed"] and not any(state["timeout"] + state["error_code"])

    def _healthy(self, state):
        for i, name in enumerate(self.names):
            if state["timeout"][i]:
                raise Unconfirmed(tr("motorTimeout", name))
            if state["error_code"][i]:
                raise RuntimeError(tr("motorFault", name, state['error_code'][i]))

    def _maintenance(self, reset):
        with self._connected():
            self._halt()
            try:
                self._check()
                if reset:
                    self.bus.reset()
                    self._wait(0.5)
                else:
                    self.bus.clear()
                    self._wait(0.1)
            finally:
                state = self._halt()
            self._healthy(state)
            return state

    def clear_faults(self):
        return self._maintenance(False)

    def reset_motors(self):
        return self._maintenance(True)

    def capture_zero(self, samples=20):
        samples = integer(samples, "samples", 2, 200)
        with self._connected():
            self._halt()
            readings = []
            for _ in range(samples):
                self._check()
                state = self._exchange(STOP, stopping=True)
                self._healthy(state)
                if any(state["mode"]) or max(map(abs, state["dq"])) > STILL:
                    raise ValueError(tr("support"))
                readings.append(self.motor_state()["q"])
            rows = []
            for (direction, scale, _), angles in zip(
                self.calib, zip(*readings), strict=True
            ):
                if (max(angles) - min(angles)) * scale > 0.01:
                    raise ValueError(tr("calibrationMotion"))
                rows.append(
                    [direction, scale, -direction * scale * math.fsum(angles) / samples]
                )
            return {"calibration": rows, "samples": samples, "hand": self.hand}

    def _start_motion(self):
        state = self._halt()
        self._healthy(state)
        # Allow small encoder/float errors at the physical endpoints only.
        start = []
        for name, q, (low, high) in zip(self.names, state["q"], self.limits, strict=True):
            if not low - 0.01 <= q <= high + 0.01:
                raise ValueError(tr("modelRange", name))
            start.append(min(high, max(low, q)))
        self._deadline = time.monotonic() + 300
        self._remaining = self.rate * 300
        return state, start

    @contextmanager
    def _motion(self):
        if not self.mock and not self.allow_motion:
            raise PermissionError(tr("disabled"))
        with self._connected():
            _, start = self._start_motion()
            try:
                yield start
            finally:
                # Includes task cancellation, a partial write, and tracking faults.
                self._halt()

    def _track(self, q, dq=ZERO, *, tau=ZERO, kp=None, kd=None, mode=None):
        if time.monotonic() >= self._deadline or self._remaining <= 0:
            raise Unconfirmed(tr("duration"))
        self._remaining -= 1
        kp = [self.kp] * 7 if kp is None else kp
        kd = [self.kd] * 7 if kd is None else kd
        mode = [1] * 7 if mode is None else mode
        previous = self.state()
        if not previous["fresh"]:
            raise Unconfirmed(tr("interval"))
        commands = []
        for i, gain in enumerate(self.gain):
            if not mode[i]:
                commands.append(STOP[i])
                continue
            if kp[i] and abs(q[i] - previous["q"][i]) > self.max_error:
                raise Unconfirmed(tr("commandLimit", self.names[i]))
            # ArmMotorBus applies the same signed gain to position, speed and torque.
            commands.append(
                {
                    "q": (q[i] - self.calib[i][2]) / gain,
                    "dq": dq[i] / gain,
                    "tau": tau[i] / gain,
                    "kp": kp[i],
                    "kd": kd[i],
                    "mode": 1,
                }
            )
        state = self._exchange(commands)
        self._healthy(state)
        for i, (low, high) in enumerate(self.limits):
            if state["mode"][i] != mode[i]:
                raise Unconfirmed(tr("mode", self.names[i]))
            measured = state["q"][i]
            if (
                not low - 0.01 <= measured <= high + 0.01
                or abs(state["dq"][i]) > self.velocity[i]
            ):
                raise Unconfirmed(tr("motionLimit", self.names[i]))
            if mode[i] and kp[i] and abs(measured - q[i]) > self.max_error:
                raise Unconfirmed(tr("tracking", self.names[i], self.max_error))
        return state

    def _repeat(self, q, duration, **kwargs):
        deadline = time.monotonic() + duration
        for _ in range(math.ceil(duration * self.rate)):
            self._track(q, **kwargs)
            if not self.mock and time.monotonic() >= deadline:
                break
        return self.state()

    def hold(self, duration_s):
        duration = number(duration_s, "duration_s", 0.001, 60)
        with self._motion() as start:
            return self._repeat(start, duration)

    def zero_torque(self, duration_s):
        duration = number(duration_s, "duration_s", 0.001, 60)
        with self._motion() as start:
            return self._repeat(start, duration, kp=ZERO, kd=ZERO)

    def _command(self, q, dq, tau, kp, kd, mode):
        q = arm.positions(q, self.names, self.limits)

        def per_joint(value, name):
            return [value] * 7 if isinstance(value, Real) else seven(value, name)

        dq = [number(v, "dq", -s, s) for v, s in zip(seven(dq, "dq"), self.speeds)]
        tau = [number(v, "tau", -t, t) for v, t in zip(seven(tau, "tau"), self.effort)]
        kp = [number(v, "kp", 0, self.kp) for v in per_joint(kp, "kp")]
        kd = [number(v, "kd", 0, self.kd) for v in per_joint(kd, "kd")]
        mode = [integer(v, "mode", 0, 1) for v in per_joint(mode, "mode")]
        return q, dq, tau, kp, kd, mode

    def step(self, q, dq, tau, kp, kd, duration_s, mode=1):
        duration = number(duration_s, "duration_s", 0.001, 1)
        q, dq, tau, kp, kd, mode = self._command(q, dq, tau, kp, kd, mode)
        with self._motion() as start:
            if any(
                mode[i] and kp[i] and abs(q[i] - start[i]) > self.lead for i in range(7)
            ):
                raise ValueError(tr("lead"))
            return self._repeat(q, duration, dq=dq, tau=tau, kp=kp, kd=kd, mode=mode)

    def _settle(self, target, hold):
        for _ in range(3 * self.rate):
            state = self._track(target)
            if all(abs(q - t) <= TOLERANCE for q, t in zip(state["q"], target)):
                final = self._repeat(target, hold)
                if any(abs(q - t) > TOLERANCE for q, t in zip(final["q"], target)):
                    raise Unconfirmed(tr("drift"))
                return final
        raise Unconfirmed(tr("timeout"))

    def home(self, hold_s=0.0):
        return self.goto(ZERO, hold_s)

    def goto(self, q, hold_s=0.0):
        goal = arm.positions(q, self.names, self.limits)
        hold = number(hold_s, "hold_s", 0, 60)
        with self._motion() as start:
            state = self._track(start)
            command = start.copy()
            # Pace the reference independently of the feedback-based lead limit.
            nominal = max(abs(a - b) / s for a, b, s in zip(start, goal, self.speeds))
            for _ in range(math.ceil((2 * nominal + 5) * self.rate)):
                for i, target in enumerate(goal):
                    measured = state["q"][i]
                    delta = self.speeds[i] / self.rate
                    value = min(command[i] + delta, max(command[i] - delta, target))
                    lead = min(self.lead, self.max_error)
                    value = min(measured + lead, max(measured - lead, value))
                    if abs(value - command[i]) > delta + 1e-9:
                        raise Unconfirmed(tr("speedLead", self.names[i]))
                    low, high = self.limits[i]
                    command[i] = min(high, max(low, value))
                if command == goal:
                    return self._settle(goal, hold)
                state = self._track(command)
            raise Unconfirmed(tr("jogTimeout"))

    def trajectory(self, waypoints):
        plan = arm.waypoints(waypoints, self.names, self.limits)
        with self._motion() as start:
            segments = []
            ticks = 1
            prev = start
            for goal, pause, factor in plan:
                speeds = [v * factor for v in self.speeds]
                count = arm.segment_ticks(prev, goal, speeds, self.rate)
                ticks += count + 1 + math.ceil(pause * self.rate)
                segments.append((prev, goal, pause, count))
                prev = goal
            if ticks > self._remaining:
                raise ValueError(tr("trajectoryTime"))
            self._track(start)
            for prev, goal, pause, count in segments:
                for q, dq in arm.cosine(prev, goal, count, self.rate):
                    self._track(q, dq)
                self._settle(goal, pause)
            return self.state()

    def _check_stream(self):
        if self._stream_checkpoint is not None:
            self._stream_checkpoint()
        if time.monotonic() >= self._stream_deadline:
            raise RuntimeError(tr("watchdog"))

    def _watchdog_loop(self, stop_event):
        while not stop_event.wait(1 / self.rate):
            with self._stream_lock:
                if stop_event.is_set():
                    return
                try:
                    self._check_stream()
                    continue
                except Exception as exc:  # noqa: BLE001 — any checkpoint failure must halt the stream
                    reason = tr("interrupted", exc)
                try:
                    self._teardown_stream(fault=reason)
                except Exception as exc:  # noqa: BLE001 — relay stop failure across the watchdog thread
                    self._stream_fault = tr("stopFailed", reason, exc)
                return

    def _teardown_stream(self, *, fault=None):
        with self._stream_lock:
            if not self._stream_stop:
                raise RuntimeError(self._stream_fault or tr("streamClosed"))
            self._stream_stop.set()
            self._stream_stop = None
            self._stream_checkpoint = None
            self._stream_fault = fault
            try:
                return self._halt()
            finally:
                self._close_bus()

    def stream_open(self, watchdog_s=0.25):
        watchdog = number(watchdog_s, "watchdog_s", 0.05, 1.0)
        if not self.mock and not self.allow_motion:
            raise PermissionError(tr("disabled"))
        with self._stream_lock:
            self._open_bus()
            try:
                self._check()
                state, _ = self._start_motion()
            except BaseException:
                self._close_bus()
                raise
            # The opener must stay authorized even between calls to stream_write.
            self._stream_checkpoint = self._checkpoint
            self._watchdog_s = watchdog
            self._stream_deadline = time.monotonic() + watchdog
            self._stream_fault = None
            self._stream_stop = threading.Event()
            thread = threading.Thread(
                target=copy_context().run,
                args=(self._watchdog_loop, self._stream_stop),
                name=f"r1-7a-watchdog-{self.hand}",
                daemon=True,
            )
            try:
                thread.start()
            except BaseException:
                self._teardown_stream()
                raise
            return dict(state, watchdog_s=watchdog, streaming=True)

    def stream_write(self, q, dq, tau, kp, kd, mode=1):
        with self._stream_lock:
            if not self._stream_stop:
                raise RuntimeError(self._stream_fault or tr("streamOpen"))
            try:
                q, dq, tau, kp, kd, mode = self._command(q, dq, tau, kp, kd, mode)
                self._check_stream()
                self._check()
                self._stream_deadline = time.monotonic() + self._watchdog_s
                state = self._track(q, dq, tau=tau, kp=kp, kd=kd, mode=mode)
                return dict(state, streaming=True)
            except BaseException as exc:
                self._teardown_stream(fault=str(exc))
                raise

    def stream_close(self):
        state = self._teardown_stream()
        return dict(state, streaming=False)

    def close(self):
        with self._stream_lock:
            if self._stream_stop:
                self._teardown_stream(fault=tr("closed"))
            self._close_bus()


create = Arm
