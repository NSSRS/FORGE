"""Standalone lamp test over a virtual serial port, without ROS or hardware."""
import source_paths
import contextlib
import importlib.util
import io
import os
from pathlib import Path
import subprocess
import sys
import time
import unittest
from unittest.mock import MagicMock, patch

from teleop import arm_signal_light_test as light


class LightCliTests(unittest.TestCase):
    def test_dry_run_does_not_load_serial(self):
        output = io.StringIO()
        with patch.dict(sys.modules, {"serial": None}), contextlib.redirect_stdout(output):
            self.assertEqual(light.main(["--dry-run"]), 0)
        for frame in ("A5 52 AD", "A5 47 B8", "A5 59 A6"):
            self.assertIn(frame, output.getvalue())
        self.assertIn("No serial device opened", output.getvalue())

    def test_requires_destination_and_finite_bounded_duration(self):
        for argv in ([], ["--dry-run", "--port", "unused"],
                     *(["--dry-run", "--seconds", value]
                       for value in ("0", "-1", "nan", "inf", "61"))):
            with self.subTest(argv=argv), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as result:
                    light.main(argv)
                self.assertEqual(result.exception.code, 2)

    def test_short_write_is_an_error(self):
        stream = MagicMock()
        stream.write.return_value = 2
        with self.assertRaisesRegex(OSError, "Incomplete"):
            light.write_color(stream, "G")

    @unittest.skipUnless(importlib.util.find_spec("serial"), "requires pyserial")
    def test_interrupt_and_serial_failure_request_red_and_close(self):
        for failure, expected in ((KeyboardInterrupt(), 130), (OSError("lost USB"), 1)):
            stream = MagicMock()
            stream.is_open = True
            stream.write.return_value = 3
            with self.subTest(failure=failure), \
                    patch("serial.Serial", return_value=stream) as constructor, \
                    patch.object(light, "send_for"), \
                    patch.object(light, "run_sequence", side_effect=failure), \
                    contextlib.redirect_stdout(io.StringIO()), \
                    contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(light.main(["--port", "/unused/fake"]), expected)
            self.assertTrue(constructor.call_args.kwargs["exclusive"])
            self.assertEqual(stream.port, "/unused/fake")
            stream.open.assert_called_once()
            stream.write.assert_called_once_with(bytes.fromhex("A5 52 AD"))
            stream.close.assert_called_once()

    @unittest.skipUnless(os.name == "posix" and importlib.util.find_spec("serial"),
                         "requires POSIX PTY and pyserial")
    def test_real_cli_frames_and_silence(self):
        import pty

        master, slave = pty.openpty()
        os.set_blocking(master, False)
        process = None
        samples = []
        root = Path(__file__).resolve().parents[1]
        try:
            process = subprocess.Popen(
                [sys.executable, str(root / "scripts/test_arm_signal_light.py"),
                 "--port", os.ttyname(slave), "--seconds", "0.12"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            deadline = time.monotonic() + 10

            def collect():
                try:
                    chunk = os.read(master, 4096)
                except BlockingIOError:
                    return
                if chunk:
                    samples.append((time.monotonic(), chunk))

            while process.poll() is None and time.monotonic() < deadline:
                collect()
                time.sleep(0.005)
            self.assertIsNotNone(process.poll(), "CLI did not finish its bounded sequence")
            collect()
            stdout, stderr = process.communicate(timeout=1)
            self.assertEqual(process.returncode, 0, stderr)
            data = b"".join(chunk for _, chunk in samples)
            self.assertEqual(len(data) % 3, 0)
            colors = []
            for offset in range(0, len(data), 3):
                header, color, complement = data[offset:offset + 3]
                self.assertEqual(header, 0xA5)
                self.assertEqual(complement, color ^ 0xFF)
                if not colors or colors[-1] != chr(color):
                    colors.append(chr(color))
            self.assertEqual(colors, ["R", "G", "Y", "G", "R"])
            # The final red must follow silence, not a stream of red frames.
            self.assertGreaterEqual(samples[-1][0] - samples[-2][0], 0.9)
            self.assertIn("no acknowledgement", stdout)
        finally:
            if process is not None:
                if process.poll() is None:
                    process.kill()
                process.communicate(timeout=2)
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
