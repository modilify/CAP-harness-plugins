# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Read-only dm_debug snapshots and offline LeRobot joint conversions."""

import json
from contextlib import closing, suppress
from http.client import HTTPConnection, HTTPException
from math import isfinite
from numbers import Real
from socket import SHUT_RDWR
from threading import Timer
from time import time

import numpy as np


JOINTS = tuple(f"joint{i}" for i in range(1, 7))
_MOTORS = {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll"}
_MAX_AGE = 0.5


def finite(value):
    try:
        return isinstance(value, Real) and not isinstance(value, bool) and isfinite(value)
    except OverflowError:
        return False


def numbers(values, shape):
    # Keep mixed booleans and strings visible before conversion to float.
    array = np.asarray(values, dtype=object)
    if array.shape != shape or not all(map(finite, array.flat)):
        raise ValueError
    return array.astype(float)


def _read_state(port):
    # HTTPConnection uses neither environment proxies nor automatic redirects.
    with closing(HTTPConnection("127.0.0.1", port, timeout=0.5)) as client:
        client.request("GET", "/api/state", headers={"Connection": "close"})
        sock = client.sock

        def expire():
            # A socket timeout alone cannot bound a trickling response.
            with suppress(OSError):
                sock.shutdown(SHUT_RDWR)

        deadline = Timer(1.0, expire)
        deadline.start()
        try:
            with client.getresponse() as response:
                if (response.status != 200 or response.headers.get_content_type() != "application/json"
                        or response.length is None or not 0 < response.length <= 65536):
                    raise ValueError
                return json.loads(response.read().decode("utf-8"))
        finally:
            deadline.cancel()
            deadline.join()


class Telemetry:
    def __init__(self, port, mapping, limits, tr):
        if type(port) is not int or not 0 <= port <= 65535:
            raise ValueError(tr("telemetryPort"))
        self.port = port
        self.tr = tr
        self.limits = limits
        self.keys = ()
        if isinstance(mapping, dict) and not mapping:
            return
        try:
            if not isinstance(mapping, dict) or mapping.keys() - {
                "motor_names", "scale_deg_per_rad", "offset_deg", "motor_limits_deg", "j6_zero_offset_deg"
            }:
                raise ValueError
            names = mapping["motor_names"]
            j6 = mapping.get("j6_zero_offset_deg", 0)
            if (not isinstance(names, list) or len(names) != 6 or set(names) != _MOTORS
                    or not finite(j6) or j6 != 0):
                raise ValueError
            self.keys = tuple(name + ".pos" for name in names)
            self.scale = numbers(mapping["scale_deg_per_rad"], (6,))
            self.offset = numbers(mapping["offset_deg"], (6,))
            self.motor_limits = numbers(mapping["motor_limits_deg"], (6, 2))
            if np.any(self.scale == 0) or np.any(self.motor_limits[:, 0] >= self.motor_limits[:, 1]):
                raise ValueError
        except (KeyError, TypeError, ValueError):
            raise ValueError(tr("mapping")) from None

    def _convert(self, values, to_motors):
        if not self.keys:
            raise ValueError(self.tr("mapping"))
        try:
            with np.errstate(over="raise", invalid="raise"):
                if to_motors:
                    joints = numbers(values, (6,))
                    motors = joints * self.scale + self.offset
                else:
                    motors = numbers([values[key] for key in self.keys], (6,))
                    joints = (motors - self.offset) / self.scale
            for vector, bounds in ((joints, self.limits), (motors, self.motor_limits)):
                if np.any(vector < bounds[:, 0] - 1e-12) or np.any(vector > bounds[:, 1] + 1e-12):
                    raise ValueError
        except (KeyError, TypeError, IndexError, ValueError, FloatingPointError):
            raise ValueError(self.tr("motorRange")) from None
        return dict(zip(self.keys, motors.tolist())) if to_motors else joints.tolist()

    def to_motors(self, joints):
        return self._convert(joints, True)

    def from_motors(self, observation):
        return self._convert(observation, False)

    def telemetry(self, snapshot=None):
        live = snapshot is None
        if live:
            if not self.port:
                raise ValueError(self.tr("telemetryDisabled"))
            try:
                snapshot = _read_state(self.port)
            except (OSError, HTTPException, ValueError, RecursionError):
                raise RuntimeError(self.tr("telemetryRead")) from None
        try:
            if (not isinstance(snapshot, dict) or snapshot["type"] != "state"
                    or snapshot["connected"] is not True or type(snapshot["demo"]) is not bool
                    or snapshot.get("error") or not finite(snapshot["t"]) or snapshot["t"] <= 0
                    or not isinstance(snapshot["motors"], list) or len(snapshot["motors"]) != 6):
                raise ValueError
            # Saved snapshots describe freshness at capture, not the present.
            delay = time() - snapshot["t"] if live else 0.0
            rows = {m["name"]: m for m in snapshot["motors"]}
            result = []
            for name in JOINTS:
                m = rows[name]
                if (type(m["rx"]) is not int or m["rx"] <= 0 or type(m["enabled"]) is not bool
                        or type(m["err"]) is not int or not 0 <= m["err"] <= 15
                        or not all(finite(m[k]) for k in ("age", "q", "dq", "tau", "t_mos", "t_rotor"))
                        or delay < 0 or not 0 <= m["age"] <= _MAX_AGE - delay):
                    raise ValueError
                result.append(dict(name=name, position_rad=m["q"], velocity_rad_s=m["dq"],
                                   torque_nm=m["tau"], mos_c=m["t_mos"], rotor_c=m["t_rotor"],
                                   status=m["err"], enabled=m["enabled"], age_s=m["age"] + delay))
            return dict(demo=snapshot["demo"], timestamp_s=snapshot["t"], motors=result)
        except (KeyError, TypeError, ValueError):
            raise ValueError(self.tr("telemetryState")) from None
