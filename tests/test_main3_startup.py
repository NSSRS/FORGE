"""Fresh-process Qt resource/configuration regression; never opens a motor owner."""
import source_paths
import os
from pathlib import Path
import subprocess
import sys
import unittest


class Main3StartupTests(unittest.TestCase):
    def test_qt_after_model_imports_in_fresh_processes(self):
        root = Path(__file__).resolve().parents[1]
        code = '''
import mujoco
from controls.hardware import main_app
from PyQt5 import QtCore, QtWidgets
app = QtWidgets.QApplication(["FORGE startup regression"])
window = QtWidgets.QLabel("Startup regression: no hardware")
window.setWordWrap(True)
window.show()
QtCore.QTimer.singleShot(30, app.quit)
app.exec_()
print("QT_STARTUP_OK", flush=True)
'''
        env = dict(os.environ, QT_QPA_PLATFORM="offscreen",
                   PYTHONDONTWRITEBYTECODE="1", PYTHONPATH=os.pathsep.join(sys.path))
        # The failed wheel was sensitive to memory layout; avoid relying on an
        # already initialized QApplication or one successful startup.
        for trial in range(3):
            with self.subTest(trial=trial):
                result = subprocess.run([sys.executable, "-X", "faulthandler", "-c", code],
                                        cwd=root, env=env, text=True, capture_output=True,
                                        timeout=15)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn("QT_STARTUP_OK", result.stdout)


if __name__ == "__main__":
    unittest.main()
