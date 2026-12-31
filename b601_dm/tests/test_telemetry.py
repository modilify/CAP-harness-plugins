# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

import json
import unittest
from http.server import BaseHTTPRequestHandler, HTTPServer
from threading import Thread
from time import time
from unittest.mock import patch

import numpy as np

from b601_dm.telemetry import Telemetry


LIMITS = np.array([[-2, 2], [-3, 0], [-3, 0], [-1, 1], [-1, 1], [-3, 3]])
MAPPING = {
    "motor_names": ["shoulder_lift", "shoulder_pan", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll"],
    "scale_deg_per_rad": [-50, 50, 50, 50, 50, 50],
    "offset_deg": [5, 0, 0, 0, 0, 0],
    "motor_limits_deg": [[-60, 60]] * 6,
}


def create(port=0, mapping=MAPPING):
    return Telemetry(port, mapping, LIMITS, str)


def snapshot():
    return dict(type="state", connected=True, demo=True, t=time(), logs=["private"], motors=[
        dict(name=f"joint{i}", q=i / 10, dq=.2, tau=.3, t_mos=35., t_rotor=30.,
             age=.01, err=i, rx=2, enabled=False, id=i, params={}) for i in range(6, 0, -1)
    ])


class Conversion(unittest.TestCase):
    def test_reordered_signed_mapping_without_gripper_command(self):
        node = create()
        joints = np.array([.5, -.3, -.4, 0, .6, .7])
        motors = node.to_motors(joints)
        self.assertEqual(motors["shoulder_lift.pos"], -20)
        self.assertEqual(motors["shoulder_pan.pos"], -15)
        self.assertEqual(len(motors), 6)
        np.testing.assert_allclose(node.from_motors({**motors, "gripper.pos": -42}), joints)

    def test_validate_measured_mapping_and_zero(self):
        for change in ({"motor_names": ["wrist_roll"] * 6}, {"scale_deg_per_rad": [0] * 6},
                       {"offset_deg": [False] + [0] * 5}, {"motor_limits_deg": [[1, 0]] * 6},
                       {"j6_zero_offset_deg": 180}, {"port": "unused"}):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "mapping"):
                create(mapping={**MAPPING, **change})
        with self.assertRaisesRegex(ValueError, "mapping"):
            create(mapping={}).to_motors([0] * 6)

    def test_both_domains_checked_in_both_directions(self):
        node = create()
        for invalid in ([2, 0], [True], ["0"], [float("nan")], [1.5], [0, .1], [10**500]):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "motorRange"):
                node.to_motors(invalid + [0] * 5)
        motors = node.to_motors([0] * 6)
        for invalid in ({}, {**motors, "wrist_roll.pos": 70}, {**motors, "shoulder_pan.pos": 1},
                        {**motors, "elbow_flex.pos": float("inf")}):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "motorRange"):
                node.from_motors(invalid)


class Feedback(unittest.TestCase):
    def test_no_io_for_disabled_or_supplied_snapshot(self):
        for port in (None, True, -1, 65536, "8787", 1.5):
            with self.subTest(port=port), self.assertRaisesRegex(ValueError, "telemetryPort"):
                create(port)
        with patch("b601_dm.telemetry.HTTPConnection") as client:
            with self.assertRaisesRegex(ValueError, "telemetryDisabled"):
                create().telemetry()
            result = create(8787, {}).telemetry({**snapshot(), "t": 1})
            client.assert_not_called()
        self.assertEqual(set(result), {"demo", "timestamp_s", "motors"})
        self.assertEqual(result["motors"][0], dict(name="joint1", position_rad=.1, velocity_rad_s=.2,
                                                  torque_nm=.3, mos_c=35., rotor_c=30., age_s=.01,
                                                  status=1, enabled=False))

    def test_reject_incomplete_stale_or_invalid_feedback(self):
        for change in ({"age": .501}, {"age": -1}, {"rx": 0}, {"rx": True}, {"name": "joint1"},
                       {"q": "0"}, {"dq": float("nan")}, {"err": 16}):
            state = snapshot()
            state["motors"][0].update(change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "telemetryState"):
                create().telemetry(state)
        for change in ({"connected": False}, {"motors": []}, {"demo": "false"}, {"error": "serial"}):
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, "telemetryState"):
                create().telemetry({**snapshot(), **change})

    def test_loopback_get_rejects_redirect_oversize_invalid_and_stale_data(self):
        requests = []

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                requests.append((self.command, self.path))
                payload = body if body is not None else json.dumps(snapshot()).encode()
                self.send_response(status)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)

            def log_message(self, *_):
                pass

        with HTTPServer(("127.0.0.1", 0), Handler) as server:
            thread = Thread(target=server.serve_forever, args=(.01,))
            thread.start()
            try:
                node = create(server.server_port)
                status, body = 200, None
                self.assertTrue(node.telemetry()["demo"])
                for status, body in ((302, b"redirect"), (200, b"x" * 65537), (200, b"{")):
                    with self.assertRaisesRegex(RuntimeError, "telemetryRead"):
                        node.telemetry()
                body = json.dumps({**snapshot(), "t": 1}).encode()
                with self.assertRaisesRegex(ValueError, "telemetryState"):
                    node.telemetry()
            finally:
                server.shutdown()
                thread.join()
        self.assertEqual(requests, [("GET", "/api/state")] * 5)
