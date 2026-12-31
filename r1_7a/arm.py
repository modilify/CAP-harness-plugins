# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""R1-7A model, calibration and offline motion planning. No SDK or serial access."""

import json
import math
import os
from functools import cache
from numbers import Real
from pathlib import Path
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent
CAP = json.loads((ROOT / "package.json").read_text(encoding="utf-8"))["cap"]
HANDS = {item["model"] for item in CAP["models"]}
DEFAULTS = {name: field["default"] for name, field in CAP["config"].items()}
ZERO = [0.0] * 7
_labels = json.loads((ROOT / "locales.json").read_text(encoding="utf-8"))


def _language():
    return os.getenv("CAP_LANGUAGE", "zh").lower().replace("_", "-").partition("-")[0]


def cap_set_language_reader(reader):
    global _language
    _language = reader


def tr(key, *args):
    return _labels.get(_language(), _labels["zh"])["driver." + key].format(*args)


@cache
def model(hand):
    doc = ElementTree.parse(ROOT / f"{hand}.xml")
    joints = doc.findall(".//joint")
    names = [j.attrib["name"] for j in joints]
    limits = [list(map(float, j.attrib["range"].split())) for j in joints]
    velocity = [float(j.attrib["user"]) for j in joints]
    effort = {a.attrib["joint"]: float(a.attrib["forcerange"].split()[1])
              for a in doc.findall("actuator/position")}
    return names, limits, velocity, [effort[name] for name in names]


def number(value, name, low, high):
    if (
        isinstance(value, bool)
        or not isinstance(value, Real)
        or not low <= value <= high
        or not math.isfinite(value)
    ):
        raise ValueError(tr("number", name, low, high))
    return float(value)


def integer(value, name, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(tr("integer", name, low, high))
    return value


def seven(values, name):
    # The CAP wire protocol can also supply NumPy arrays.
    if hasattr(values, "tolist"):
        values = values.tolist()
    if not isinstance(values, (list, tuple)) or len(values) != 7:
        raise ValueError(tr("seven", name))
    return values


def positions(values, names, limits):
    return [
        number(v, name, *limit)
        for v, name, limit in zip(seven(values, "q"), names, limits, strict=True)
    ]


def calibration(rows, hand):
    if rows == []:
        rows = (ROOT / f"config/joint_calib_{hand}.txt").read_text(encoding="utf-8")
    if isinstance(rows, str):
        table = [None] * 7
        for line in rows.splitlines():
            parts = line.partition("#")[0].split()
            if not parts:
                continue
            if len(parts) not in (3, 4):
                raise ValueError(tr("calibrationFormat"))
            i = integer(int(parts[0]), "joint", 0, 6)
            if table[i] is not None:
                raise ValueError(tr("calibrationDuplicate", i))
            table[i] = [
                float(parts[1]),
                float(parts[2]) if len(parts) == 4 else 1,
                float(parts[-1]),
            ]
        rows = table
    result = []
    for row in seven(rows, "calibration"):
        if not isinstance(row, (list, tuple)) or len(row) != 3:
            raise ValueError(tr("calibrationJoint"))
        direction, scale, offset = row
        if number(direction, "dir", -1, 1) not in (-1, 1):
            raise ValueError(tr("calibrationDirection"))
        result.append(
            [
                int(direction),
                number(scale, "scale", 1e-6, 1e6),
                number(offset, "offset", -1e6, 1e6),
            ]
        )
    return result


def demo_plan(start, margin, names, limits):
    """Segments actually executed by demo_arm_motion.cpp (its usage text differs)."""
    q = positions(start, names, limits)
    margin = number(margin, "margin", 0, 0.785)
    plan = []

    def segment(changes, pause=0.15, factor=1.0):
        for i, v in changes.items():
            q[i] = v
        plan.append({"q": q.copy(), "pause_s": pause, "speed": factor})

    segment({0: -2.7, 3: 1.0})
    for i in (6, 5, 4):
        low, high = limits[i]
        segment({i: low + margin}, 0.05)
        segment({i: high - margin}, 0.05)
        segment({i: 0.0})
    segment({1: 1.5, 3: 3.1})
    segment({0: 0.0, 1: 0.0, 3: 1.0}, factor=0.5)
    segment({0: 0.0, 1: 0.2})
    segment({3: 0.5}, factor=0.5)
    segment({4: limits[4][1] - margin})
    for _ in range(3):
        segment({3: 2.0}, 0.05, 0.5)
        segment({3: 0.5}, 0.05, 0.5)
    segment(dict(enumerate(ZERO)))
    return plan


def waypoints(values, names, limits):
    if hasattr(values, "tolist"):
        values = values.tolist()
    if not isinstance(values, (list, tuple)) or not 1 <= len(values) <= 128:
        raise ValueError(tr("waypoints"))
    result = []
    for point in values:
        if not isinstance(point, dict):
            point = {"q": point}
        if "q" not in point or point.keys() - {"q", "speed", "pause_s"}:
            raise ValueError(tr("waypoint"))
        result.append(
            (
                positions(point["q"], names, limits),
                number(point.get("pause_s", 0), "pause_s", 0, 60),
                number(point.get("speed", 1), "speed", 0.01, 1),
            )
        )
    return result


def segment_ticks(start, goal, speeds, rate):
    peak = max(abs(b - a) / v for a, b, v in zip(start, goal, speeds, strict=True))
    return math.ceil(rate * max(0.2, math.pi * peak / 2))


def cosine(start, goal, ticks, rate):
    delta = [b - a for a, b in zip(start, goal, strict=True)]
    for i in range(1, ticks):
        phase = math.pi * i / ticks
        blend = (1 - math.cos(phase)) / 2
        slope = 0.5 * math.pi * math.sin(phase) * rate / ticks
        yield [a + blend * d for a, d in zip(start, delta)], [slope * d for d in delta]
    yield goal, ZERO
