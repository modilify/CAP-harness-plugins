# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Exercise the driver with the in-memory bus and no CAP Harness installation."""

import inspect
import json
import os
import select
import sys
import unittest
from pathlib import Path
from unittest.mock import patch
from xml.etree import ElementTree

import numpy as np

from r1_7a import driver, protocol as proto

PLUGIN = Path(__file__).resolve().parents[1]
CAP = json.loads((PLUGIN / "package.json").read_text(encoding="utf-8"))["cap"]
ZERO = [0.0] * 7
POSE = [0.02, 0.1, 0.03, 0.08, 0.01, -0.02, 0.04]


class R1Driver(unittest.TestCase):
    def setUp(self):
        self.arm = driver.create({"hand": "right"})
        self.addCleanup(self.arm.close)

    def test_release_assets_match_both_mjcf_mesh_references(self):
        assets = {path for path in CAP["release"]["assets"] if path.endswith(".stl")}
        referenced = {
            mesh.attrib["file"]
            for entry in CAP["models"]
            for mesh in ElementTree.parse(PLUGIN / (entry["model"] + ".xml")).findall("asset/mesh")
        }
        self.assertEqual(assets, referenced)

    def test_combined_package_selects_the_declared_model_before_checking_positions(self):
        left = driver.create({"hand": "left"})
        self.addCleanup(left.close)
        self.assertEqual(left.info()["calibration"][0][0], 1)
        pose = [*ZERO]
        pose[3] = left.info()["limits"][3][1]
        with self.assertRaises(ValueError):
            self.arm.demo_plan(pose)
        self.assertTrue(left.demo_plan(pose))
        np.testing.assert_allclose(left.trajectory([pose])["q"], pose)

    def test_invalid_stream_input_halts_and_close_reports_stop_failure(self):
        self.arm.stream_open()
        self.arm.stream_write(ZERO, ZERO, ZERO, 0, 0)
        with self.assertRaises(ValueError):
            self.arm.stream_write([], ZERO, ZERO, 0, 0)
        self.assertEqual(self.arm.state()["mode"], [0] * 7)
        self.arm.stream_open()
        with (
            patch.object(self.arm, "_halt", side_effect=OSError("stop failed")),
            self.assertRaisesRegex(OSError, "stop failed"),
        ):
            self.arm.close()

    def test_each_hand_binds_the_correct_model_limits_and_calibration(self):
        for model in CAP["models"]:
            side = model["model"]
            with self.subTest(side=side):
                arm = driver.create({"hand": side})
                info = arm.info()
                self.assertEqual(info["hand"], side)
                self.assertEqual(info["backend"], "mock")
                self.assertEqual(
                    info["limits"][3][1], 3.1416 if side == "left" else 3.1415
                )
                self.assertEqual(info["calibration"][0][0], 1 if side == "left" else -1)
                self.assertEqual(info["motor_ids"], list(range(7)))
                for name, method in CAP["methods"].items():
                    self.assertEqual(
                        str(inspect.signature(getattr(arm, name))), method["signature"]
                    )
                for name in CAP["onRelease"].values():
                    self.assertEqual(str(inspect.signature(getattr(arm, name))), "()")
                np.testing.assert_allclose(arm.goto(POSE)["q"], POSE)
                np.testing.assert_allclose(arm.home()["q"], ZERO, atol=1e-12)
                arm.close()

    def test_calibration_both_formats_and_mixed_control(self):
        lines = ["0 -1 2 0.25"] + [f"{i} 1 0" for i in range(1, 7)]
        arm = driver.create({"hand": "right", "calibration": "\n".join(reversed(lines))})
        self.assertEqual(arm.motor_state()["q"][0], 0.125)
        with patch.object(arm.bus, "step", wraps=arm.bus.step) as send:
            result = arm.step(
                POSE, [0.1] * 7, [1] * 7, 10, 0.5, 0.01, mode=[1, 1, 1, 1, 1, 1, 0]
            )
            (commands,) = next(
                c.args for c in send.call_args_list if c.args[0][0]["mode"]
            )
        self.assertAlmostEqual(commands[0]["q"], (POSE[0] - 0.25) / -2)
        self.assertAlmostEqual(commands[0]["dq"], -0.05)
        self.assertAlmostEqual(commands[0]["tau"], -0.5)
        self.assertEqual(commands[6], driver.STOP[6])
        np.testing.assert_allclose(result["q"], POSE[:6] + [0])
        self.assertEqual(result["dq"][0], 0.1)
        self.assertEqual(result["tau_est"][0], 1)
        self.assertEqual(arm.state()["mode"], [0] * 7)
        before = arm.info()["calibration"]
        captured = arm.capture_zero()["calibration"]
        self.assertAlmostEqual(captured[0][2], 0.25 - POSE[0])
        self.assertEqual(arm.info()["calibration"], before)
        arm.close()

    def test_serial_read_and_invalid_arguments_cannot_activate_or_release_motors(self):
        with self.assertRaises(ValueError):
            driver.resource({"backend": "serial", "hand": "right"})
        config = {"backend": "serial", "hand": "right", "port": "COM6"}
        with patch.object(driver, "Bus") as bus:
            arm = driver.create(config)
            self.assertFalse(arm.state()["fresh"])
            self.assertEqual(arm.motor_state()["q"], [None] * 7)
            with self.assertRaises(PermissionError):
                arm.home()
            for bad in ([0] * 6, [False] * 7, [float("nan")] * 7, [4] * 7, ["1"] * 7):
                with self.assertRaises(ValueError):
                    arm.goto(bad)
            with self.assertRaises(ValueError):
                arm.trajectory([POSE, [100] * 7])
            with self.assertRaises(ValueError):
                arm.step(ZERO, ZERO, [11] * 7, 0, 0, 0.1)
            arm.close()
            bus.assert_not_called()
        self.assertEqual(
            driver.resource(config),
            driver.resource({**config, "baud": 1234, "kp": 40}),
        )
        self.assertEqual(
            driver.resource({"hand": "right", "backend": "serial", "port": r"\\.\com6"}),
            "serial:COM6",
        )
        self.assertEqual(
            driver.resource({"hand": "right", "backend": "serial", "port": "COM6"}),
            "serial:COM6",
        )
        foc = bytes.fromhex("fcee922021000020000001020000430000020000000399b219d2")
        stop = bytes.fromhex("fcee00000000000000000000000000000000000000000f54264e")
        fb_foc = proto.parse_feedback(foc)
        fb_stop = proto.parse_feedback(stop)
        self.assertIsNotNone(fb_foc)
        self.assertEqual((fb_foc.motor_id, fb_foc.mode, fb_foc.timeout, fb_foc.temp_driver, fb_foc.temp_winding), (2, 1, 1, 32, 33))
        self.assertIsNotNone(fb_stop)
        self.assertEqual((fb_stop.motor_id, fb_stop.mode), (0, 0))
        self.assertIsNone(proto.parse_feedback(foc[:-1] + b"\x00"))
        self.assertEqual(proto.control_packet(2, 0, False)[:3], bytes((0xFE, 0xEE, 0x02)))
        self.assertEqual(proto.control_packet(2, 1, True)[:3], bytes((0xFE, 0xEE, 0x92)))
        self.assertEqual(proto.clear_packet(3)[:3], bytes((0xFE, 0xEE, 0x63)))
        self.assertEqual(proto.reset_packet(4)[:3], bytes((0xFE, 0xEE, 0x74)))
        self.assertNotEqual(driver.resource(config), driver.resource({"hand": "right"}))
        for invalid in (
            {"backend": "automatic"},
            {"motor_ids": [0] * 7},
            {"hand": "unknown"},
            {"calibration": "0 1 0\n" * 7},
            {"calibration": [[1, 0, 0]] * 7},
            {"speed": float("inf")},
            {"rate_hz": True},
            {"allow_motion": "true"},
        ):
            with self.assertRaises(ValueError):
                driver.create({"hand": "right", **invalid})

    def test_holds_creep_demo_and_maintenance(self):
        with patch.object(self.arm.bus, "step", wraps=self.arm.bus.step) as send:
            feedback = self.arm.goto(np.array(POSE), hold_s=0.02)
            commands = [c.args[0] for c in send.call_args_list]
        np.testing.assert_allclose(feedback["q"], POSE)
        self.assertEqual(commands[:2], [driver.STOP] * 2)
        self.assertEqual(commands[-2:], [driver.STOP] * 2)
        refs = [frame[1]["q"] for frame in commands if frame[1]["mode"]]
        self.assertLessEqual(max(abs(np.diff(refs))), 0.003001)
        np.testing.assert_allclose(self.arm.hold(0.05)["q"], POSE)
        np.testing.assert_allclose(self.arm.zero_torque(0.02)["q"], POSE)
        plan = self.arm.demo_plan(POSE)
        self.assertEqual(len(plan), 22)
        self.assertEqual(plan[1]["q"][6], -1.571 + 0.05)
        self.assertEqual(plan[-1]["q"], ZERO)
        quick = driver.create({"hand": "right", "speed": 4, "wrist_speed": 6})
        np.testing.assert_allclose(quick.trajectory(plan)["q"], ZERO, atol=1e-12)
        quick.close()
        self.arm.bus.rows[1]["error_code"] = 8
        self.assertFalse(self.arm.verify())
        with self.assertRaisesRegex(RuntimeError, "J2"):
            self.arm.hold(1)
        self.assertTrue(self.arm.clear_faults()["confirmed"])
        self.assertTrue(self.arm.reset_motors()["confirmed"])
        self.assertTrue(self.arm.verify())

    def test_cached_missing_or_moving_feedback_cannot_confirm_stop(self):
        for fault in ("seq", "missing", "stale", "moving"):
            with self.subTest(fault=fault):
                original = self.arm.bus.read

                def read(original=original, fault=fault):
                    rows = original()
                    if fault == "missing":
                        rows[2] = None
                    else:
                        key, value = {
                            "seq": ("seq", 30),
                            "stale": ("age_s", 3),
                            "moving": ("dq", 0.4),
                        }[fault]
                        rows[2][key] = value
                    return rows

                with patch.object(self.arm.bus, "read", read):
                    with self.assertRaises(driver.Unconfirmed) as failure:
                        self.arm.stop()
                    self.assertTrue(failure.exception.outcome_unknown)

    def test_stalling_tracking_or_failed_foc_never_replays(self):
        for fault in ("lost", "stalled", "timeout", "io"):
            with self.subTest(fault=fault):
                original = self.arm.bus.step
                frames = []

                def inject(commands, original=original, frames=frames, fault=fault):
                    frames.append(commands)
                    original(commands)
                    if commands[0]["mode"]:
                        row = self.arm.bus.rows[0]
                        if fault == "lost":
                            row["seq"] -= 1
                        elif fault == "stalled":
                            row["q"] += 1
                        elif fault == "timeout":
                            row["timeout"] = 1
                        else:
                            raise OSError("partial write")

                with (
                    patch.object(self.arm.bus, "step", inject),
                    self.assertRaises((driver.Unconfirmed, OSError)),
                ):
                    self.arm.hold(0.2)
                self.assertEqual(sum(f[0]["mode"] for f in frames), 1)
                self.assertEqual(frames[-2:], [driver.STOP] * 2)
                self.arm.bus = driver.MockBus(self.arm.calib)

    def test_continuous_stream_open_write_close_and_watchdog(self):
        opened = self.arm.stream_open(watchdog_s=0.15)
        self.assertTrue(opened["streaming"])
        self.assertEqual(opened["mode"], [0] * 7)
        q = list(opened["q"])
        s1 = self.arm.stream_write(q, [0.0] * 7, [0.2] * 7, 0.0, 0.2)
        s2 = self.arm.stream_write(q, [0.0] * 7, [0.1] * 7, 0.0, 0.2)
        self.assertTrue(s1["streaming"] and s2["streaming"])
        self.assertEqual(s1["mode"], [1] * 7)
        closed = self.arm.stream_close()
        self.assertFalse(closed["streaming"])
        self.assertTrue(closed["confirmed"])
        self.assertEqual(closed["mode"], [0] * 7)

        # Calling stream_write after close fails cleanly.
        with self.assertRaises(RuntimeError):
            self.arm.stream_write(q, [0.0] * 7, [0.0] * 7, 0.0, 0.0)

        # Watchdog auto-halts when caller stops feeding.
        self.arm.stream_open(watchdog_s=0.08)
        halted = self.arm._stream_stop
        self.arm.stream_write(q, [0.0] * 7, [0.0] * 7, 0.0, 0.0)
        self.assertTrue(halted.wait(0.18))
        with self.assertRaises(RuntimeError) as error:
            self.arm.stream_write(q, [0.0] * 7, [0.0] * 7, 0.0, 0.0)
        tr = driver.tr
        self.assertEqual(str(error.exception), tr("interrupted", tr("watchdog")))
        self.assertEqual(self.arm.state()["mode"], [0] * 7)

        # stop() tears down an active stream cleanly.
        self.arm.stream_open(watchdog_s=0.25)
        stopped = self.arm.stop()
        self.assertTrue(stopped["confirmed"])
        self.assertEqual(stopped["mode"], [0] * 7)

    def test_late_write_cannot_refresh_an_expired_watchdog(self):
        with self.arm._stream_lock, patch.object(driver, "time") as clock:
            clock.monotonic.return_value = 1.0
            self.arm.stream_open(watchdog_s=0.1)
            clock.monotonic.return_value = 1.2
            with (
                patch.object(self.arm.bus, "step", wraps=self.arm.bus.step) as send,
                self.assertRaises(RuntimeError) as error,
            ):
                self.arm.stream_write(ZERO, ZERO, ZERO, 0, 0)
            self.assertEqual(str(error.exception), driver.tr("watchdog"))
            self.assertEqual([call.args[0] for call in send.call_args_list], [driver.STOP] * 2)
            self.assertEqual(self.arm.state()["mode"], [0] * 7)


class SerialTransport(unittest.TestCase):
    def test_transport_failure_preserves_original_backend_error(self):
        from r1_7a import transport

        with (
            patch.object(sys, "platform", "win32"),
            patch.object(transport, "_FtdiStream", side_effect=OSError("D2XX failed")),
            patch.object(transport, "_PySerialStream") as other,
        ):
            with self.assertRaisesRegex(OSError, "D2XX failed"):
                transport._open_stream("COM1", 115200)
            other.assert_not_called()

    @unittest.skipUnless(sys.platform == "darwin", "macOS R1-7A serial transport")
    def test_mac_serial_transport_round_trip(self):
        from r1_7a.transport import _open_stream

        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        stream = _open_stream(os.ttyname(slave), 115200)
        self.addCleanup(stream.close)
        os.write(master, b"ping")
        self.assertEqual(stream.read(4), b"ping")
        self.assertEqual(stream.write(b"pong"), 4)
        self.assertTrue(select.select([master], [], [], 1)[0])
        self.assertEqual(os.read(master, 4), b"pong")
