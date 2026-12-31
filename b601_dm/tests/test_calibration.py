# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Synthetic per-arm calibrations for named Damiao angles, entirely offline."""

import math
import unittest

import numpy as np

from b601_dm import driver
from b601_dm.calibration import Calibration
from b601_dm.telemetry import JOINTS


LIMITS = np.array([[-2, 2], [-3, 0], [-3, 0], [-1, 1], [-1, 1], [-3, 3]])


def example():
    return {
        "schema": "aspire/b601/calibration/1",
        "calibrated": True,
        "j6_zero_offset_deg": 30,
        "joints": {
            name: {
                "direction": (-1) ** i,
                "scale_rad_per_motor_rad": 2,
                "offset_rad": 0.25,
                "motor_limits_rad": [-4, 4],
            }
            for i, name in enumerate(JOINTS)
        },
        "gripper": {"direction": -1, "closed_rad": 0.5, "open_rad": -1.5},
    }


class CalibrationTests(unittest.TestCase):
    def test_seven_channels_and_single_j6_offset(self):
        config = example()
        joints = [0.1, -0.4, -0.5, 0.6, -0.7, 0.2]
        cal = Calibration(config, LIMITS, str)
        self.assertTrue(cal.configured)
        angles = cal.to_damiao(joints, 0.75)
        self.assertEqual(set(angles), {*JOINTS, "gripper"})
        self.assertAlmostEqual(angles["joint1"], 0.45)
        self.assertAlmostEqual(angles["joint2"], 1.05)
        self.assertAlmostEqual(angles["joint6"], -0.4 + 0.25 + math.pi / 6)
        self.assertAlmostEqual(angles["gripper"], -1.0)
        for i, row in enumerate([*config["joints"].values(), config["gripper"]]):
            row.update(id=80 - i, master_id=200 + i)
        other = driver.create({"calibration": config})
        self.assertTrue(other.info()["calibration_configured"])
        self.assertEqual(other.to_damiao(joints, 0.75), angles)
        decoded = other.from_damiao(dict(reversed(angles.items())))
        np.testing.assert_allclose(decoded["joints_rad"], joints)
        self.assertEqual(decoded["opening"], 0.75)

    def test_independent_unit_with_reversed_gripper(self):
        config = example()
        first = Calibration(config, LIMITS, str)
        config["gripper"].update(direction=1, closed_rad=-0.4, open_rad=0.8)
        config["j6_zero_offset_deg"] = 0
        second = Calibration(config, LIMITS, str)
        self.assertEqual(first.to_damiao([0] * 6, 1)["gripper"], -1.5)
        for opening, expected in ((0, -0.4), (1, 0.8)):
            raw = second.to_damiao([0] * 6, opening)
            self.assertEqual(raw["joint6"], 0.25)
            self.assertEqual(raw["gripper"], expected)
            self.assertEqual(second.from_damiao(raw)["opening"], opening)

    def test_disabled_and_invalid_configuration(self):
        disabled = Calibration({}, LIMITS, str)
        self.assertFalse(disabled.configured)
        with self.assertRaisesRegex(ValueError, "calibration"):
            disabled.to_damiao([0] * 6, 1)
        with self.assertRaisesRegex(ValueError, "calibration"):
            disabled.from_damiao({})
        for invalid in (None, [], "file.json", {"schema": "bad"}, {"calibrated": False},
                        {"calibrated": 1}, {"joints": {}}, {"gripper": None}, {"j6_zero_offset_deg": True}):
            config = {**example(), **invalid} if isinstance(invalid, dict) else invalid
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "calibration"):
                Calibration(config, LIMITS, str)
        for change in ({"direction": 0}, {"direction": True}, {"scale_rad_per_motor_rad": -1},
                       {"scale_rad_per_motor_rad": 0}, {"motor_limits_rad": [1, 1]},
                       {"motor_limits_rad": [1, 0]}, {"offset_rad": math.nan}):
            config = example()
            config["joints"]["joint2"].update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "calibration"):
                Calibration(config, LIMITS, str)
        for change in ({"direction": 1}, {"direction": -2}, {"closed_rad": -1.5}, {"open_rad": None}):
            config = example()
            config["gripper"].update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "calibration"):
                Calibration(config, LIMITS, str)

    def test_both_coordinate_ranges_and_invalid_data(self):
        cal = Calibration(example(), LIMITS, str)
        zero = [0] * 6
        for bad in (True, math.inf, math.nan, "1", -0.1, 1.1, 10**500):
            with self.subTest(opening=bad), self.assertRaisesRegex(ValueError, "motorRange"):
                cal.to_damiao(zero, bad)
        for bad in ([], [0] * 7, [True, *zero[1:]], [2, *zero[1:]], [0, 0.1, *zero[2:]]):
            with self.subTest(joints=bad), self.assertRaisesRegex(ValueError, "motorRange"):
                cal.to_damiao(bad, 0)
        raw = cal.to_damiao(zero, 0)
        for bad in ({}, {"gripper": False}, {"gripper": -1.51}, {"joint1": 4.1},
                    {"joint2": 0}, {"joint6": math.inf}):
            with self.subTest(angles=bad), self.assertRaisesRegex(ValueError, "motorRange"):
                cal.from_damiao({**raw, **bad} if bad else {})
