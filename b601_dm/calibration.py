# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Offline ASPIRE B601-DM conversions by axis name. No motor addresses or device I/O."""

import math

from .telemetry import JOINTS, finite, numbers


class Calibration:
    def __init__(self, config, limits, tr):
        self.tr = tr
        self.configured = False
        if isinstance(config, dict) and not config:
            return
        try:
            if (not isinstance(config, dict) or config["schema"] != "aspire/b601/calibration/1"
                    or config["calibrated"] is not True or set(config["joints"]) != set(JOINTS)):
                raise ValueError
            zero = config.get("j6_zero_offset_deg", 0)
            if not finite(zero):
                raise ValueError
            self.axes = []
            for name in JOINTS:
                row = config["joints"][name]
                direction, scale, offset = numbers([
                    row["direction"], row["scale_rad_per_motor_rad"], row["offset_rad"],
                ], (3,)).tolist()
                low, high = numbers(row["motor_limits_rad"], (2,)).tolist()
                if name == "joint6":
                    offset += math.radians(zero)
                if direction not in (-1, 1) or scale <= 0 or low >= high or not finite(offset):
                    raise ValueError
                self.axes.append((direction * scale, offset, low, high))
            self.limits = limits.tolist()

            grip = config["gripper"]
            direction, self.closed, self.open = numbers([
                grip["direction"], grip["closed_rad"], grip["open_rad"],
            ], (3,)).tolist()
            self.span = self.open - self.closed
            if direction not in (-1, 1) or not finite(self.span) or direction * self.span <= 0:
                raise ValueError
        except (KeyError, TypeError, ValueError, OverflowError):
            raise ValueError(tr("calibration")) from None
        self.configured = True

    def _convert(self, values, to_motor):
        if not self.configured:
            raise ValueError(self.tr("calibration"))
        try:
            if to_motor:
                joints, opening = values
                positions = numbers(joints, (6,)).tolist()
                if not finite(opening) or not 0 <= opening <= 1:
                    raise ValueError
                grip = self.open if opening == 1 else self.closed + float(opening) * self.span
            else:
                positions = numbers([values[name] for name in JOINTS], (6,)).tolist()
                grip = values["gripper"]
                if not finite(grip) or not min(self.closed, self.open) <= grip <= max(self.closed, self.open):
                    raise ValueError
                opening = (float(grip) - self.closed) / self.span

            result = []
            for value, axis, (lower, upper) in zip(positions, self.axes, self.limits):
                scale, offset, low, high = axis
                joint = value if to_motor else (value - offset) / scale
                motor = scale * value + offset if to_motor else value
                if not (lower - 1e-12 <= joint <= upper + 1e-12 and low <= motor <= high):
                    raise ValueError
                result.append(motor if to_motor else joint)
        except (KeyError, TypeError, ValueError, IndexError, OverflowError):
            raise ValueError(self.tr("motorRange")) from None
        if to_motor:
            return {**dict(zip(JOINTS, result)), "gripper": grip}
        return {"joints_rad": result, "opening": opening}

    def to_damiao(self, joints, opening):
        return self._convert((joints, opening), True)

    def from_damiao(self, positions_rad):
        return self._convert(positions_rad, False)
