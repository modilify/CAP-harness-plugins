# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Policy-facing units, instance isolation and agreement with the assembled model."""

import inspect
import json
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from b601_dm import driver

PACKAGE = Path(driver.__file__).parent
MANIFEST = json.loads((PACKAGE / "package.json").read_text(encoding="utf8"))["cap"]
ZERO = [0.] * 6
POSE = [.3, -.7, -.55, .1, -.25, .2]


class Arm(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.node = driver.create({})

    def test_declared_calls_and_default_config(self):
        config = {k: v["default"] for k, v in MANIFEST["config"].items()}
        self.assertEqual(self.node.info(), driver.create(config).info())
        for key, method in MANIFEST["methods"].items():
            self.assertEqual(method["access"], "shared")
            self.assertEqual(method["signature"], str(inspect.signature(getattr(self.node, key))))
        self.assertEqual(self.node.info()["zero_rad"], ZERO)
        self.assertEqual(self.node.info()["home_rad"], [0., -.496069, -.423466, -.072602, 0., 0.])
        self.assertAlmostEqual(self.node.info()["motor_envelope_rad"][0][1], np.deg2rad(150))
        with self.assertRaises(ValueError):
            self.node.telemetry()
        with self.assertRaises(ValueError):
            self.node.to_motors(ZERO)

    def test_fk_ik_roundtrip_and_unreachable(self):
        arm = self.node
        for angles in [POSE, [-.35, -1., -.8, .55, .23, 1.6], arm.info()["home_rad"]]:
            pose = arm.fk(angles)
            for target in (pose["quat_xyzw"], None):
                result = arm.ik(pose["xyz_m"], target, np.asarray(angles) + .03)
                self.assertTrue(result["converged"], result)
                actual = arm.fk(result["joints_rad"])
                np.testing.assert_allclose(actual["xyz_m"], pose["xyz_m"], atol=1e-5)
                if target:
                    self.assertAlmostEqual(abs(np.dot(actual["quat_xyzw"], target)), 1, places=7)
        unreachable = arm.ik([2, 0, 2])
        self.assertFalse(unreachable["converged"])
        self.assertGreater(unreachable["position_error_m"], 1)
        json.dumps(unreachable, allow_nan=False)

    def test_single_model_keeps_per_arm_home_and_rejects_other_profiles(self):
        self.assertEqual([entry["model"] for entry in MANIFEST["models"]], ["arm"])
        other = driver.create({"profile": "arm", "home_rad": POSE})
        self.assertEqual(other.info()["home_rad"], POSE)
        self.assertEqual(other.info()["tool_frame"], "tool0")
        self.assertNotEqual(other.info()["home_rad"], self.node.info()["home_rad"])
        self.assertAlmostEqual(other.targets(POSE, 1)["controls"]["gripper"], .0715)
        self.assertAlmostEqual(self.node.targets(POSE, 1)["controls"]["gripper"], .0715)
        self.assertEqual(other.fk(POSE), self.node.fk(POSE))
        self.assertTrue(other.ik(**other.fk(POSE))["converged"])
        for invalid in ({"profile": "dm"}, {"profile": "../arm"}, {"home_rad": [0, 1, 2, 3, 4, 5]}):
            with self.assertRaises(ValueError):
                driver.create(invalid)

    def test_aspire_recordings_preserve_model_angles_and_reject_faults(self):
        node = self.node
        sample = node.to_aspire(POSE, .45)
        self.assertEqual(sample["joint6.pos"], POSE[5])
        expected = node.targets(POSE, .45, "left")
        event = dict(kind="call.end", name="device.observe", ok=True, result=sample)
        self.assertEqual(node.from_aspire(event, "left"), expected)
        state = dict(alarm=False, raw_status=1, status=0)
        telemetry = {f"joint{i}": dict(state, position_rad=q, motor_position_rad=2*q)
                     for i, q in enumerate(POSE, 1)}
        telemetry["gripper"] = dict(state, opening=.45, motor_position_rad=-1)
        self.assertEqual(node.from_aspire(telemetry, "left"), expected)
        for invalid in (dict(event, name="device.send"), dict(event, ok=False), dict(event, kind="call.start"),
                        dict(telemetry, joint1=dict(state, alarm=True, position_rad=.1)),
                        dict(telemetry, gripper=dict(state, raw_status=8, opening=.5)),
                        {"gripper.pos": 0}, dict(sample, **{"joint3.pos": True})):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                node.from_aspire(invalid)

    def test_plan_blocks_self_collision_even_within_joint_limits(self):
        goal = [0, 0, 0, 1.5, 0, 0]
        self.assertTrue(self.node.diagnostics(goal)["contacts"])
        with self.assertRaises(ValueError):
            self.node.plan(self.node.info()["home_rad"], goal)

    def test_jacobian_and_concurrent_calls(self):
        arm = self.node
        diagnostics = arm.diagnostics(POSE)
        jac = np.asarray(diagnostics["jacobian"])
        self.assertEqual(jac.shape, (6, 6))
        self.assertEqual(len(diagnostics["gravity_nm"]), 6)
        self.assertEqual(arm.diagnostics(ZERO)["contacts"], [])
        self.assertEqual(len(diagnostics["singular_values"]), 6)
        step = 1e-6
        for i, delta in enumerate(step * np.eye(6)):
            a, b = arm.fk(POSE - delta), arm.fk(POSE + delta)
            diff = np.subtract(b["xyz_m"], a["xyz_m"])
            qa, qb = (Rotation.from_quat(item["quat_xyzw"]) for item in (a, b))
            numeric = np.r_[diff, (qb * qa.inv()).as_rotvec()] / (2 * step)
            np.testing.assert_allclose(numeric, jac[:, i], atol=1e-7)
        with ThreadPoolExecutor(4) as pool:
            results = list(pool.map(arm.fk, [ZERO, POSE] * 30))
        self.assertEqual(results, [arm.fk(ZERO), arm.fk(POSE)] * 30)

    def test_quintic_reaches_exact_targets_with_limits(self):
        arm = driver.create({"joint_speed_rad_s": .5, "joint_accel_rad_s2": .8, "opening_speed_s": .25})
        goal = arm.info()["home_rad"]
        dt = .01
        path = arm.plan(ZERO, goal, .2, .7, dt, "A")
        self.assertAlmostEqual(path["duration_s"], len(path["controls"]) * dt)
        self.assertEqual(path["controls"][-1], arm.targets(goal, .7, "A")["controls"])
        samples = [arm.targets(ZERO, .2, "A")["controls"], *path["controls"]]
        q = np.array([list(row.values()) for row in samples])
        v = np.diff(q, axis=0) / dt
        self.assertLessEqual(abs(v[:, :6]).max(), .5)
        self.assertLessEqual(abs(np.diff(v[:, :6], axis=0) / dt).max(), .8)
        self.assertLessEqual(abs(v[:, 6]).max(), .25 * .0715)
        self.assertEqual(len(arm.plan(goal, goal)["controls"]), 1)
        with self.assertRaises(ValueError):
            driver.create({"joint_speed_rad_s": .001}).plan(ZERO, goal)

    def test_namespaced_targets_and_unclipped_feedback(self):
        arm = self.node
        a = arm.targets(POSE, .64, "A")
        b = arm.targets(ZERO, .12, "B")
        self.assertEqual(len(a["controls"]), 7)
        self.assertEqual(len(a["positions"]), 8)
        self.assertAlmostEqual(a["controls"]["A/gripper"], .64 * .0715)
        state = {**a["positions"], **b["positions"]}
        self.assertEqual(arm.observe(state, "A")["joints_rad"], POSE)
        self.assertAlmostEqual(arm.observe(state, "B")["opening"], .12)
        self.assertEqual(arm.observe(state, "A")["xyz_m"], arm.fk(POSE)["xyz_m"])
        state["A/joint2"] = 1e-4
        self.assertEqual(arm.observe(state, "A")["joints_rad"][1], 1e-4)
        self.assertFalse(arm.observe(state, "A")["within_limits"])
        with self.assertRaises(ValueError):
            arm.observe(state, "C")

    def test_bad_inputs(self):
        for bad in (True, "1", None, float("nan"), float("inf"), 10**500):
            with self.subTest(value=bad):
                with self.assertRaises(ValueError):
                    self.node.fk([bad, *POSE[1:]])
                with self.assertRaises(ValueError):
                    driver.create({"joint_speed_rad_s": bad})
        for args in (([1, 2],), ([2.81, *ZERO[1:]],), (POSE, -1), (POSE, 1.01), (POSE, 0, "A/B")):
            with self.assertRaises(ValueError):
                self.node.targets(*args)
        with self.assertRaises(ValueError):
            self.node.ik([0, 0, 0], [0, 0, 0, 0])
        with self.assertRaises(ValueError):
            self.node.fk(ZERO, "world")
        with self.assertRaises(ValueError):
            self.node.plan(POSE, ZERO, dt_s=0)
