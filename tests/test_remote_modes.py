from __future__ import annotations

import unittest
from unittest.mock import patch

from scripts.remote_control import RemoteControlServer


class FakeProcess:
    def __init__(self, *args, **kwargs):
        self.pid = 4321
        self.returncode = None

    def poll(self):
        return self.returncode

    def terminate(self):
        self.returncode = 0

    def wait(self, timeout=None):
        self.returncode = 0
        return self.returncode

    def kill(self):
        self.returncode = -9


class RemoteModeTests(unittest.TestCase):
    @patch("scripts.remote_control.subprocess.Popen", FakeProcess)
    def test_auto_stays_enabled_while_manual_overrides(self) -> None:
        server = RemoteControlServer(dry_run=True)

        self.assertTrue(server._process_command({"type": "arm"}))
        status = server._status()
        self.assertTrue(status["armed"])
        self.assertFalse(status["auto_active"])

        self.assertTrue(server._process_command({"type": "start_auto"}))
        status = server._status()
        self.assertFalse(status["manual_active"])
        self.assertTrue(status["auto_active"])
        self.assertEqual(status["control_mode"], "AUTO")

        self.assertTrue(server._process_command({"type": "press", "vx": 300, "wz": 0}))
        status = server._status()
        self.assertTrue(status["manual_active"])
        self.assertTrue(status["auto_active"])
        self.assertEqual(status["control_mode"], "MANUAL_OVERRIDE")

        self.assertTrue(server._process_command({"type": "release"}))
        status = server._status()
        self.assertFalse(status["manual_active"])
        self.assertTrue(status["auto_active"])
        self.assertEqual(status["control_mode"], "AUTO")
        server._safe_disarm("test cleanup", stop_auto=True)

    def test_press_requires_arm(self) -> None:
        server = RemoteControlServer(dry_run=True)

        self.assertFalse(server._process_command({"type": "press", "vx": 300, "wz": 0}))
        status = server._status()
        self.assertFalse(status["armed"])
        self.assertFalse(status["manual_active"])
        self.assertIn("not armed", status["last_error"])


if __name__ == "__main__":
    unittest.main()
