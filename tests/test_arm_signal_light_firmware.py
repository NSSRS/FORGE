"""Compile and exercise the checked-in Arduino sketch using fake host IO."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class SignalLightFirmwareTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "requires g++")
    def test_sketch_and_header_with_fake_clock_serial_and_gpio(self):
        root = Path(__file__).resolve().parents[1]
        fixture = root / "tests/arduino"
        sketch = root / "src/arduino/arm_signal_light"
        with tempfile.TemporaryDirectory() as directory:
            binary = Path(directory) / "arm_signal_light_test"
            subprocess.run(
                ["g++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-pedantic",
                 "-I", str(fixture), "-I", str(sketch),
                 str(fixture / "arm_signal_light_test.cpp"), "-o", str(binary)],
                check=True, capture_output=True, text=True, timeout=30)
            result = subprocess.run([str(binary)], check=True, capture_output=True,
                                    text=True, timeout=5)
            self.assertIn("timeout checks passed", result.stdout)


if __name__ == "__main__":
    unittest.main()
