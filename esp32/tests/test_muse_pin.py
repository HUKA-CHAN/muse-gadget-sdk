# Boot PIN lock rules (muse_pin.c) through tests/muse_pin_harness.c.
from __future__ import annotations

import os
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parent
MUSE = ROOT / "components" / "muse"
LINK_SETUP = REPO / "xplat" / "mg_link_setup"


def build(tmp):
    exe = Path(tmp) / "pin"
    cc = shlex.split(os.environ.get("CC", "cc"))
    subprocess.run(cc + ["-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(MUSE),
                         "-I", str(LINK_SETUP / "include"),
                         "-I", str(LINK_SETUP / "src" / "crypto"),
                         str(ROOT / "tests" / "muse_pin_harness.c"),
                         str(MUSE / "muse_pin.c"),
                         str(LINK_SETUP / "src" / "crypto" / "mgls_crypto_builtin.c"),
                         str(LINK_SETUP / "src" / "crypto" / "mgls_uecc.c"),
                         "-lm", "-o", str(exe)],
                   check=True, capture_output=True, text=True)
    return exe


class PinTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.exe = build(cls.tmp.name)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_cmds(self, cmds):
        out = subprocess.run([str(self.exe)], input="\n".join(cmds) + "\n",
                             capture_output=True, text=True, check=True)
        return out.stdout.strip().splitlines()

    def test_first_boot_locked_until_set(self):
        lines = self.run_cmds(["init", "set 123456", "verify 123456"])
        self.assertEqual(lines[0], "locked=1 set=0 unreadable=0")
        self.assertEqual(lines[1], "ok=1 locked=0")
        self.assertTrue(lines[2].startswith("result=0 locked=0"))

    def test_wrong_waits(self):
        lines = self.run_cmds([
            "init", "set 123456",
            "verify 000000", "verify 000000", "verify 000000",
            "verify 123456",           # refused during the wait
            "advance_ms 30000",
            "verify 000000",           # 4th wrong: 60 s
            "advance_ms 60000",
            "verify 123456",           # right again, count cleared
            "store",
        ])
        self.assertIn("result=1", lines[2])   # WRONG
        self.assertIn("result=2", lines[4])   # WAIT (30 s)
        self.assertIn("wait_ms=30000", lines[4])
        self.assertIn("result=3", lines[5])   # WAITING
        self.assertIn("wait_ms=60000", lines[7])
        self.assertIn("result=0", lines[9])
        self.assertIn("tries=0", lines[10])

    def test_wait_schedule_and_gate(self):
        lines = self.run_cmds([
            "wait_s 0", "wait_s 2", "wait_s 3", "wait_s 4", "wait_s 5",
            "wait_s 6", "wait_s 7", "wait_s 20",
            "allowed device.health", "allowed device.power_off",
            "allowed device.restart", "allowed device.discover",
            "allowed device.speak", "allowed display.show_text",
            "allowed camera.capture", "allowed stackchan.face",
            "allowed firmware.update", "allowed device.guide",
        ])
        self.assertEqual(lines[:8], ["wait_s=0", "wait_s=0", "wait_s=30",
                                     "wait_s=60", "wait_s=120", "wait_s=240",
                                     "wait_s=300", "wait_s=300"])
        self.assertEqual(lines[8:12], ["allowed=1"] * 4)
        self.assertEqual(lines[12:], ["allowed=0"] * 6)

    def test_disable(self):
        lines = self.run_cmds(["init", "set 123456", "disable", "store"])
        self.assertEqual(lines[2], "locked=0 set=0")
        self.assertIn("on=0", lines[3])


if __name__ == "__main__":
    unittest.main()
