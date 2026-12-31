# Copyright (c) 2026 Modilify
# SPDX-License-Identifier: AGPL-3.0-only

"""Check release, recovery and access control against the CAP Harness runtime."""

import unittest
from unittest.mock import Mock, patch

from runtime.devices import Devices
from runtime.launcher._messages import t, use_language

from r1_7a.tests.test_driver import CAP, PLUGIN, POSE, ZERO

DRIVER = PLUGIN / "driver.py"


class BrokerTests(unittest.TestCase):
    def setUp(self):
        self.devices = Devices()
        self.addCleanup(self.devices.reload_modules, [])
        self.mod = self.devices.module(str(DRIVER))
        self.arm = self.mod.create({"hand": "right"})
        self.addCleanup(self.arm.close)

    def test_cached_driver_reads_the_current_request_language(self):
        errors = set()
        for language in ("zh", "en", "ja", "de", "fr", "es"):
            with use_language(language), self.assertRaises(ValueError) as error:
                self.arm.demo_plan([0])
            errors.add(str(error.exception))
        self.assertEqual(len(errors), 6)
        self.assertEqual(self.arm.info()["backend"], "mock")

    def session(self, *methods):
        driver = {
            **CAP,
            "source": "plugin:r1_7a/right",
            "path": str(DRIVER),
        }
        self.node = {
            "id": "arm",
            "kind": CAP["id"],
            "config": {"hand": "right"},
            "instance": "a",
            "enabled": ["state", "hold", "goto", "stop", *methods],
        }
        self.data = {
            "project": "test",
            "revision": "a",
            "drivers": {CAP["id"]: driver},
            "hardware": {"instances": [{"id": "a", "source": driver["source"]}]},
            "graph": {"nodes": [self.node]},
            "apis": ["arm." + p for p in self.node["enabled"]],
        }
        self.devices.configure(self.data)
        return self.devices.session(self.data)

    def test_release_hooks_only_run_after_claim(self):
        session = self.session()
        with self.assertRaises(ValueError):
            session.invoke("arm.goto", ([0] * 6,), {})
        session.close()
        self.assertFalse(session.releases)
        session = self.session()
        session.invoke("arm.goto", (POSE,), {})
        self.assertEqual(session.close(), [])
        self.assertTrue(session.releases[0]["stop_confirmed"])
        self.assertEqual(session.releases[0]["feedback"]["mode"], [0] * 7)

    def test_cancel_revoke_and_launcher_exit_interrupt_a_running_motion(self):
        for cause in ("cancel", "revoke", "exit"):
            with self.subTest(cause=cause):
                session = self.session()
                original = self.mod.MockBus.step
                frames = []

                def interrupt(
                    bus,
                    commands,
                    original=original,
                    frames=frames,
                    cause=cause,
                    session=session,
                ):
                    original(bus, commands)
                    if commands[0]["mode"]:
                        frames.append(commands)
                        if cause == "cancel":
                            session.cancel()
                        elif cause == "revoke":
                            self.node["enabled"].remove("hold")
                            self.data["apis"].remove("arm.hold")
                            self.devices.configure(self.data)
                        else:
                            session.process = Mock()
                            session.process.poll.return_value = 1

                with patch.object(self.mod.MockBus, "step", interrupt):
                    with self.assertRaises((InterruptedError, PermissionError)):
                        session.invoke("arm.hold", (1.0,), {})
                    self.assertEqual(session.close(), [])
                self.assertEqual(len(frames), 1)
                self.assertTrue(session.releases[0]["stop_confirmed"])

    def test_unknown_outcome_requires_verified_recovery_and_new_job(self):
        session = self.session()
        with patch.object(self.mod.MockBus, "step", side_effect=OSError("lost")):
            with self.assertRaises(OSError):
                session.invoke("arm.stop", (), {})
            self.assertFalse(session.invoke("arm.state", (), {})["mode"][0])
            with self.assertRaises(RuntimeError) as error:
                session.invoke("arm.stop", (), {})
            self.assertEqual(str(error.exception), t("device.recoveryRequired", "lost"))
            with self.assertRaises(OSError):
                self.devices.recover({**self.data, "node": "arm"})
        self.assertTrue(self.devices.recover({**self.data, "node": "arm"})["ok"])
        with self.assertRaises(RuntimeError) as error:
            session.invoke("arm.stop", (), {})
        self.assertEqual(str(error.exception), t("device.controlChanged"))
        session.close()
        fresh = self.devices.session(self.data)
        self.assertTrue(fresh.invoke("arm.stop", (), {})["confirmed"])
        fresh.close()

    def test_revoked_stream_open_blocks_a_subsequent_write(self):
        session = self.session("stream_open", "stream_write")
        self.addCleanup(session.close)
        session.invoke("arm.stream_open", (), {"watchdog_s": 1.0})
        self.node["enabled"].remove("stream_open")
        self.data["apis"].remove("arm.stream_open")
        self.devices.configure(self.data)
        with self.assertRaisesRegex((RuntimeError, PermissionError), "stream_open"):
            session.invoke("arm.stream_write", (ZERO, ZERO, ZERO, 0, 0), {})
        self.assertEqual(session.invoke("arm.state", (), {})["mode"], [0] * 7)
