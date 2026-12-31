# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""The Linux SDK transport is exercised with an isolated pseudo-terminal."""

import os
import select
import sys
import time
import unittest


@unittest.skipUnless(sys.platform == "linux", "requires the Linux SDK")
class TransportTest(unittest.TestCase):
    def setUp(self):
        from r1_7a.transport import Bus

        self.master, slave = os.openpty()
        self.addCleanup(self.disconnect)
        self.addCleanup(os.close, slave)
        self.ids = [2, 1, 0, 3, 4, 5, 6]
        self.bus = Bus(os.ttyname(slave), 6000000, self.ids)
        self.addCleanup(self.bus.close)

    def disconnect(self):
        if self.master is not None:
            os.close(self.master)
            self.master = None

    def test_disconnect(self):
        self.disconnect()
        with self.assertRaises(OSError):
            self.bus.step(
                [{"q": 0, "dq": 0, "tau": 0, "kp": 0, "kd": 0, "mode": 0}] * 7
            )

    def test_packets(self):
        self.assertEqual(self.bus.read(), [None] * 7)
        self.assertFalse(select.select([self.master], [], [], 0.02)[0])

        for flag in (0, 0x90, 0x60, 0x70):
            if flag == 0x60:
                self.bus.clear()
            elif flag == 0x70:
                self.bus.reset()
            else:
                command = {
                    "q": 0,
                    "dq": 0,
                    "tau": 0,
                    "kp": 0,
                    "kd": 0,
                    "mode": int(flag != 0),
                }
                self.bus.step([command] * 7)
            data = b""
            while len(data) < 140:
                self.assertTrue(select.select([self.master], [], [], 1)[0])
                data += os.read(self.master, 140 - len(data))
            for index, motor_id in enumerate(self.ids):
                self.assertEqual(
                    data[index * 20 : index * 20 + 3],
                    bytes((0xFE, 0xEE, flag | motor_id)),
                )
        self.bus.close()
        self.assertFalse(select.select([self.master], [], [], 0.02)[0])
        with self.assertRaises(OSError):
            self.bus.read()

    def test_async_feedback(self):
        # Synthetic SDK frames for motor 2 (FOC/timeout) and motor 0 (stop).
        foc = bytes.fromhex("fcee922021000020000001020000430000020000000399b219d2")
        stop = bytes.fromhex("fcee00000000000000000000000000000000000000000f54264e")
        bad_crc = foc[:-1] + b"\x00"
        os.write(self.master, foc[:5])
        os.write(self.master, foc[5:] + bad_crc + foc + stop)
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            rows = self.bus.read()
            if rows[2]:
                break
            time.sleep(0.001)
        else:
            self.fail("no feedback")
        self.assertIsNone(rows[1])
        self.assertEqual(rows[2]["mode"], 0)
        self.assertEqual(rows[2]["seq"], 1)
        for key, value in {
            "seq": 2,
            "mode": 1,
            "timeout": 1,
            "temp_driver": 32,
            "temp_winding": 33,
        }.items():
            self.assertEqual(rows[0][key], value)
        self.assertGreater(self.bus.read()[0]["age_s"], rows[0]["age_s"])
