"""Production LD2412 parser regression. No serial port and no hardware."""
import os
import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def compiler():
    named = os.environ.get("MWCP_GPP")
    if named and pathlib.Path(named).is_file():
        return named
    return shutil.which("clang++") or shutil.which("g++")


class LD2412ProtocolTest(unittest.TestCase):
    @unittest.skipUnless(compiler(), "clang++ or g++ required")
    def test_official_frames_through_production_parser(self):
        with tempfile.TemporaryDirectory() as tmp:
            exe = str(pathlib.Path(tmp) / "ld2412_frame_test.exe")
            cmd = [
                compiler(),
                "-std=c++14",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-D_USE_MATH_DEFINES",
                "-I",
                "protocol/cpp/ld2412_stubs",
                "-I",
                "components/ld2412",
                "-I",
                "components/mmwave_host",
                "protocol/cpp/ld2412_frame_test.cpp",
                "components/ld2412/ld2412.cpp",
                "-o",
                exe,
            ]
            built = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stderr[-2000:])
            ran = subprocess.run([exe], cwd=ROOT, capture_output=True, text=True)
        self.assertEqual(ran.returncode, 0, ran.stdout + ran.stderr)
        self.assertIn("ld2412 frame test passed", ran.stdout)
