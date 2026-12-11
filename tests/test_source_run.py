"""Running from a source checkout (not the PyInstaller build), on Windows and elsewhere.

Data files (frf.key, box_codes.csv, dtcs.csv, the unlock patch.bin) live in the top-level
data/ and docs/ folders, and the compressor is built from lib/lzss/lzss.c, not shipped.
"""

import os
import subprocess
import sys
import unittest
from unittest import mock

from lib import constants, lzss_helper

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def norm(p):
    return os.path.normcase(os.path.normpath(p))


class TestInternalPath(unittest.TestCase):
    def assertSourcePath(self, platform):
        with mock.patch.object(sys, "platform", platform):
            for parts in (
                ("data", "dtcs.csv"),
                ("data", "box_codes.csv"),
                ("docs", "patch.bin"),
            ):
                path = constants.internal_path(*parts)
                self.assertEqual(norm(path), norm(os.path.join(REPO, *parts)))
                self.assertTrue(os.path.exists(path), path)

    def test_source_checkout_windows(self):
        self.assertSourcePath("win32")

    def test_source_checkout_unix(self):
        self.assertSourcePath("linux")

    def test_frozen_build_unchanged(self):
        with mock.patch.object(sys, "_MEIPASS", "bundle", create=True):
            with mock.patch.object(sys, "platform", "win32"):
                self.assertEqual(
                    norm(constants.internal_path("data", "frf.key")),
                    norm(os.path.join("bundle", "data", "frf.key")),
                )
            with mock.patch.object(sys, "platform", "darwin"):
                self.assertEqual(
                    norm(constants.internal_path("data", "frf.key")),
                    norm(os.path.join("bundle", os.path.pardir, "data", "frf.key")),
                )


class TestLzssHelper(unittest.TestCase):
    def test_missing_binary_says_how_to_build_it(self):
        with mock.patch.object(
            lzss_helper, "resource_path", return_value="/nonexistent/lzss.exe"
        ):
            with self.assertRaises(FileNotFoundError) as cm:
                lzss_helper.lzss_compress(b"\x00" * 16)
        self.assertIn("lzss.c", str(cm.exception))

    def test_compressor_failure_is_an_error(self):
        failed = subprocess.CompletedProcess(
            args=[], returncode=1, stdout=b"", stderr=b"boom"
        )
        with (
            mock.patch.object(lzss_helper.os.path, "isfile", return_value=True),
            mock.patch.object(lzss_helper.subprocess, "run", return_value=failed),
        ):
            with self.assertRaises(RuntimeError) as cm:
                lzss_helper.lzss_compress(b"\x00" * 16)
        self.assertIn("boom", str(cm.exception))


if __name__ == "__main__":
    unittest.main()
