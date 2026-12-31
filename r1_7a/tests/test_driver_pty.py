# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Linux integration test. The SDK talks only to a newly allocated pseudo-terminal."""

import os
import select
import sys
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor

from r1_7a import driver


def response(flag):
    # The command timeout bit enables the watchdog. A healthy reply clears it.
    body = bytes([flag & 0x7F]) + bytes(19)
    crc = 0xFFFFFFFF
    for offset in range(0, len(body), 4):
        crc ^= int.from_bytes(body[offset : offset + 4], "little")
        for _ in range(32):
            crc = ((crc << 1) ^ (0x04C11DB7 if crc >> 31 else 0)) & 0xFFFFFFFF
    return b"\xfc\xee" + body + crc.to_bytes(4, "little")


@unittest.skipUnless(sys.platform == "linux", "requires the Linux SDK")
class DriverPtyTest(unittest.TestCase):
    def setUp(self):
        self.master, slave = os.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, slave)
        self.arm = driver.create(
            {
                "hand": "right",
                "port": os.ttyname(slave),
                "backend": "serial",
                "allow_motion": True,
                "calibration": [[1, 1, 0]] * 7,
            }
        )
        self.addCleanup(self.arm.close)
        self.rounds = []
        self.drop = None
        done = threading.Event()
        pool = ThreadPoolExecutor(max_workers=1)
        self.addCleanup(pool.shutdown)
        replies = pool.submit(self.respond, done)
        self.addCleanup(replies.result)
        self.addCleanup(done.set)

    def respond(self, done):
        data = b""
        while not done.is_set():
            if not select.select([self.master], [], [], 0.01)[0]:
                continue
            data += os.read(self.master, 140 - len(data))
            if len(data) < 140:
                continue
            flag = data[2]
            self.assertIn(flag, (0, 0x90))
            for i in range(7):
                self.assertEqual(
                    data[20 * i : 20 * i + 3], bytes([0xFE, 0xEE, flag | i])
                )
            self.rounds.append(flag)
            # Withhold J7 only in the selected mode, leaving its old sample stale.
            count = 6 if self.drop == flag else 7
            os.write(self.master, b"".join(response(flag | i) for i in range(count)))
            data = b""

    def test_hold_and_stop(self):
        self.assertEqual(self.arm.state()["q"], [None] * 7)
        self.assertTrue(self.arm.stop()["confirmed"])
        self.assertEqual(self.rounds, [0, 0])
        self.rounds.clear()
        result = self.arm.hold(0.03)
        self.assertEqual(result["mode"], [1] * 7)
        self.assertEqual(result["timeout"], [0] * 7)
        self.assertEqual(self.rounds, [0, 0, 0x90, 0x90, 0x90, 0, 0])
        self.assertEqual(self.arm.state()["mode"], [0] * 7)
        self.assertTrue(self.arm.verify())

    def test_missing_foc_feedback_stops_without_retry(self):
        self.drop = 0x90
        with self.assertRaisesRegex(driver.Unconfirmed, "J7") as caught:
            self.arm.hold(0.1)
        self.assertTrue(caught.exception.outcome_unknown)
        self.assertEqual(self.rounds, [0, 0, 0x90, 0, 0])
        self.assertEqual(self.arm.state()["mode"], [0] * 7)

    def test_missing_stop_feedback_blocks_foc(self):
        self.drop = 0
        with self.assertRaisesRegex(driver.Unconfirmed, "J7"):
            self.arm.hold(0.03)
        self.assertTrue(self.rounds)
        self.assertNotIn(0x90, self.rounds)
