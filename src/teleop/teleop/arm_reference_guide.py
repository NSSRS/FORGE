"""Operator-led disabled reference captures, with no motor owner at startup."""
import argparse
import json
from pathlib import Path

from PyQt5 import QtCore as C, QtWidgets as W

from controls.controller.reference_session import ReferenceSession
from motors.arm_reference import read_reference


NAMES = {2: "Shoulder", 3: "Driven crank", 4: "Forearm roll", 5: "Wrist bend", 6: "Tool roll"}
TITLES = {"CW": "Clockwise end", "CCW": "Counterclockwise end",
          "initial": "Initial alignment", "straight": "Straight wrist"}
INSTRUCTIONS = {
    2: "Identify the upper arm at the shoulder. Look from the output shaft toward the motor body.",
    3: "Identify the driven crank separately from the passive rod. Look from the output shaft toward the motor body.",
    4: "Identify the original forearm roll alignment mark. Check the actual cable winding. Do not assume a full turn is equivalent.",
    5: "Identify the straight wrist with the forearm roll and tool roll shafts in line, pointing the same way. Do not use a cable end.",
    6: "Identify the original tool roll alignment mark. Check the tool and cable routing. The fixed cable reference stays unchanged.",
}


class Reader(C.QThread):
    def __init__(self, parent, save, supported):
        super().__init__(parent)
        self.plan, self.port, self.save, self.supported = parent.session.plan, parent.port, save, supported
        self.error = self.result = None
        self.canceled = False

    def run(self):
        try:
            self.result = read_reference(self.plan, self.port, supported=self.supported,
                                         cancelled=self.isInterruptionRequested)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__


def label(text="", style="", wrap=True):
    item = W.QLabel(text)
    item.setTextFormat(C.Qt.PlainText)
    item.setWordWrap(wrap)
    item.setStyleSheet(style)
    return item


class Guide(W.QWidget):
    def __init__(self, session, port, previous=None):
        super().__init__()
        self.session, self.port = session, port
        self.index, self.reader, self.closing = 0, None, False
        self.setWindowTitle("FORGE   /   Arm calibration   •   Disabled reference guide")
        self.setStyleSheet("""
            QWidget { font: 15px 'DejaVu Sans'; color: #183649; background: #f4f7f9; }
            QLabel { background: transparent; }
            QFrame#rail { background: #112c3e; }
            QFrame#rail QLabel { color: #dfebf1; }
            QCheckBox { spacing: 10px; padding: 4px 0; }
            QCheckBox::indicator { width: 20px; height: 20px; }
            QPushButton { border: 1px solid #b6c9d4; border-radius: 6px; background: white;
                          color: #183649; font-weight: bold; padding: 10px 14px; }
            QPushButton:hover { border: 1px solid #04756e; background: #e6f4f2; }
            QPushButton#primary:enabled { background: #006b62; color: white; border-color: #006b62; }
            QPushButton#primary:hover:enabled { background: #00594f; }
            QPushButton:disabled { color: #6c808d; background: #e2eaee; border-color: #e2eaee; }
            QScrollArea { border: none; }
        """)
        outer = W.QHBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        rail = W.QFrame()
        rail.setObjectName("rail")
        rail.setFixedWidth(254)
        outer.addWidget(rail)
        nav = W.QVBoxLayout(rail)
        nav.setContentsMargins(17, 22, 17, 20)
        nav.setSpacing(6)
        nav.addWidget(label("FORGE    /    ARM", "font-size: 14px; font-weight:bold; padding: 6px;"))
        nav.addWidget(label("Calibration", "font-size: 25px; font-weight:bold; padding: 6px;"))
        nav.addSpacing(8)
        self.progress = label()
        nav.addWidget(self.progress)
        angle = session.record["a1_forward_raw_deg"]
        nav.addWidget(label(f"A1   Forward    {angle:+.3f}°\n        Kept from Dec 16", "font-size: 14px; padding: 8px;"))
        self.items = []
        for _ in self.session.steps:
            item = label(wrap=False)
            nav.addWidget(item)
            self.items.append(item)
        if session.a2_only:
            self.setWindowTitle("FORGE   /   DOF2 retake   •   Disabled reference guide")
            nav.addWidget(label("DOF2 only\n\nBoth endpoints are new. DOF1 and DOF3–6 stay in the original file. No direction is assumed.", "font-size: 14px; padding: 8px;"))
        nav.addStretch()
        nav.addWidget(label("OBSERVATION ONLY", "font-size: 12px; font-weight:bold;"))
        nav.addWidget(label("No jog, hold, homing, reset or motor parameter writes.", "font-size: 14px;"))
        scroll = W.QScrollArea()
        scroll.setWidgetResizable(True)
        outer.addWidget(scroll, 1)
        body = W.QWidget()
        body.setMinimumWidth(636)
        scroll.setWidget(body)
        layout = W.QVBoxLayout(body)
        layout.setContentsMargins(24, 20, 24, 18)
        layout.setSpacing(11)
        self.connection = label(style="font-size: 13px; color: #376275; font-weight: bold;")
        self.title = label(style="font-size: 25px; font-weight: bold;")
        self.guide = label(style="font-size: 16px;")
        self.alert = label(style="color: #78350b; background: #fff0d5; padding: 12px; border-radius: 6px;")
        for obj in (self.connection, self.title, self.guide, self.alert):
            layout.addWidget(obj)
        self.read_title = label(style="font-size: 13px; color: #486171; font-weight: bold;")
        layout.addWidget(self.read_title)
        angles = W.QHBoxLayout()
        angles.setSpacing(5)
        self.angles = [label(wrap=False) for _ in range(6)]
        for item in self.angles:
            item.setAlignment(C.Qt.AlignCenter)
            angles.addWidget(item, 1)
        layout.addLayout(angles)
        self.status = label(style="color: #15495f; padding: 4px 0; font-weight: bold;")
        self.status.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        layout.addWidget(self.status)
        self.help = label(style="font-size: 14px; color: #3d5361;")
        layout.addWidget(self.help)
        layout.addStretch()
        self.notice = label("Each read sends torque-disable frames for about 2 seconds, then disconnects. Keep everyone clear until it finishes.", "font-size: 14px;")
        layout.addWidget(self.notice)
        self.support = W.QCheckBox("Chassis secure, arm and tool supported against a drop, area clear.\nAll axes disabled and still. No other app owns the MC02.")
        self.ready = W.QCheckBox()
        for box in (self.support, self.ready):
            layout.addWidget(box)
            box.toggled.connect(self.controls)
        self.support.toggled.connect(lambda on: None if on else self.ready.setChecked(False))
        self.check = W.QPushButton("Read pose only")
        self.capture = W.QPushButton()
        self.capture.setObjectName("primary")
        self.cancel = W.QPushButton("Cancel read")
        self.back = W.QPushButton("Back")
        self.next = W.QPushButton("Next  →")
        self.next.setObjectName("primary")
        self.check.clicked.connect(lambda: self.begin(False))
        self.capture.clicked.connect(lambda: self.begin(True))
        self.back.clicked.connect(lambda: self.select(self.index-1))
        self.next.clicked.connect(lambda: self.select(self.index+1))
        self.cancel.clicked.connect(self.interrupt)
        actions = W.QHBoxLayout()
        for button in (self.back, self.check, self.capture, self.cancel, self.next):
            button.setAutoDefault(False)
            actions.addWidget(button)
        layout.addLayout(actions)
        self.footer = label(style="font-size: 13px; color: #4c6575;")
        self.footer.setTextInteractionFlags(C.Qt.TextSelectableByMouse)
        layout.addWidget(self.footer)
        self.show_pose(previous, historical=True)
        self.select(0)
        self.resize(1030, 720)

    def show_pose(self, raw, historical=False):
        self.raw = raw
        self.read_title.setText("NO READINGS   /   Confirm support to read a stationary pose" if raw is None else
            "PREVIOUS CHECK   /   Raw degrees   •   Historical only" if historical else
            "LAST READ   /   Raw degrees   •   Disconnected")
        warnings = self.session.warnings(raw) if raw else []
        self.alert.setText(("  •  ".join(warnings) + ". Keep the arm supported and disabled. Verify cable winding and encoder references before repositioning. Do not wrap or re-zero." if warnings else
            "Verify A4 winding and the encoder reference before repositioning. Use your site's energy-isolation procedure for physical adjustments. Never force a stop or pull a cable taut."))
        self.paint_angles()

    def paint_angles(self):
        for j, item in enumerate(self.angles, 1):
            q = self.raw[j-1] if self.raw else None
            lo, hi = self.session.mapping.raw_limits(j)
            check = self.session.mapping.review_reading(j, q) if q is not None else None
            outside = check and not check["reading_accepted"]
            near = check and check["status"] == "within_tolerance"
            bg, fg = (("#ffe3d9", "#86341c") if outside else
                      ("#e1e9fe", "#203c77") if near else ("#e2ebf0", "#24465a"))
            border = "#006b62" if self.index < len(self.session.steps) and j == self.session.steps[self.index][0] else bg
            item.setStyleSheet(f"font-size: 14px; font-weight: bold; background: {bg}; color: {fg}; border: 2px solid {border}; border-radius: 6px; padding: 7px 0;")
            item.setText(f"A{j}\n" + ("—" if q is None else f"{q:+.3f}"))
            detail = ""
            if check and check["excess_deg"]:
                label = "Within 1° reading tolerance" if near else "Cable limit" if check["status"] == "cable_limit" else "Beyond 1°"
                detail = f" {label} ({check['excess_deg']:.3f}° past {check['side']} bound)."
            item.setToolTip(f"Saved raw interval [{lo:+.3f}°, {hi:+.3f}°].{detail} Travel limits unchanged.")

    def navigation(self):
        count = len(self.session.record["selected"])
        self.progress.setText(f"  {count} of {len(self.session.steps)} new poses saved")
        for i, (j, k) in enumerate(self.session.steps):
            value = self.session.value(i)
            details = "   ·   " + f"{value:+.2f}°" if value is not None else ""
            self.items[i].setText(f"A{j}   {k.capitalize() if k.islower() else k}{details}")
            bg = "#126c68" if i == self.index else "transparent"
            self.items[i].setStyleSheet(f"background: {bg}; border-radius: 5px; font-size: 14px; padding: 9px;")
        file = self.session.path
        self.footer.setText(str(file) if file and file.exists() else
                            ("New file on first capture   /   build/arm_tests/a2-retake-…/references.json" if self.session.a2_only else
                             "New file on first capture   /   build/arm_tests/disabled-…/references.json"))

    def select(self, index):
        if self.reader or not 0 <= index <= len(self.session.steps):
            return
        if any(self.session.value(i) is None for i in range(index)):
            return
        self.index = index
        self.support.setChecked(False)
        self.ready.setChecked(False)
        self.connection.setText("DISCONNECTED    /    No background reads")
        self.connection.setToolTip(self.port)
        if self.session.a2_only and index == len(self.session.steps):
            self.title.setText("DOF2 retake saved")
            self.guide.setText("Both endpoints are saved in a separate file. The other joints, motor zeros and active mapping are unchanged.")
            pair = self.session.record["review"]["2"]
            self.status.setText(f"CW  {pair['cw_raw_deg']:+.3f}°     CCW  {pair['ccw_raw_deg']:+.3f}°     Span  {pair['span_deg']:.3f}°")
            self.help.setText("The readings retain the directions you identified. No mapping has been fitted or applied. You can close this window.")
        elif index == len(self.session.steps):
            self.title.setText("Reference captures complete")
            summary = ["Provisional comparison     /     Measured raw angles     /     Estimated model offset"]
            for axis in range(2, 7):
                review = self.session.record["review"][str(axis)]
                pair = "   to   ".join(f"{x:+.3f}°" for x in review["raw_deg"])
                offset = review["provisional_fit"]["offset_deg"]
                summary.append(f"A{axis}     {pair}      •      {offset:+.3f}°")
            flagged = sum(bool(r["cable_warnings"]) for r in self.session.record["captures"])
            summary.append(f"Captures with cable warnings, including retakes: {flagged}. No limits changed.")
            self.help.setText("\n".join(summary))
            self.guide.setText("Review the saved raw readings, cable warnings and provisional offsets before any powered test. No change has been applied to the robot.")
            self.status.setText("Seven poses saved. DOF1 is unchanged. You can close the guide.")
        else:
            j, kind = self.session.steps[index]
            arrow = {"CW": "   ↻", "CCW": "   ↺"}.get(kind, "")
            self.title.setText(f"DOF {j}   /   {NAMES[j]}   ·   {TITLES[kind]}{arrow}")
            self.help.setText("Set up the pose with the port closed. Follow your energy-isolation procedure and keep all links supported. Never force a stop or tension a cable.\n\nBlue marks readings up to 1° beyond a saved limit. Orange flags larger excesses or cable violations.")
            self.guide.setText(INSTRUCTIONS[j] + (" Record the usable end short of hard contact. Do not treat a resting position as an endpoint." if j in (2, 3) else ""))
            self.ready.setText(f"I have independently identified the A{j} {TITLES[kind].lower()}.")
            self.saved_status()
        self.paint_angles()
        self.navigation()
        self.controls()

    def saved_status(self):
        value = self.session.value(self.index)
        j, kind = self.session.steps[self.index]
        if value is None:
            if kind == "CCW":
                self.status.setText(f"Saved A{j} CW {self.session.value(self.index-1):+.3f}°. Capture the opposite usable end only when confirmed.")
            else:
                self.status.setText("Use “Read pose only” to inspect the encoders. When the reference is identified, “Capture” takes a new reading and saves it.")
        else:
            other = self.session.value(self.index-1) if kind == "CCW" else None
            extra = f"   •   Span {abs(value-other):.3f}°" if other is not None else ""
            self.status.setText(f"Saved A{j} {kind}  {value:+.3f}°{extra}. Select Next to continue.")

    def controls(self):
        busy, done = self.reader is not None, self.index == len(self.session.steps)
        saved = not done and self.session.value(self.index) is not None
        self.notice.setVisible(not done)
        self.support.setEnabled(not busy)
        self.ready.setEnabled(not busy and self.support.isChecked())
        self.back.setEnabled(not busy and self.index > 0)
        self.next.setEnabled(not busy and saved)
        self.next.setText("Review  →" if self.index == len(self.session.steps)-1 else "Next  →")
        self.check.setEnabled(not busy and self.support.isChecked())
        self.capture.setEnabled(not busy and self.support.isChecked() and self.ready.isChecked())
        if not done:
            j, kind = self.session.steps[self.index]
            self.capture.setText(("Retake" if saved else "Capture") + f" A{j} {kind}")
        for obj in (self.support, self.ready, self.check, self.capture, self.next):
            obj.setVisible(not done)
        self.cancel.setVisible(busy)

    def begin(self, save):
        if self.reader or self.index >= len(self.session.steps) or not self.support.isChecked() or (save and not self.ready.isChecked()):
            return
        if save and self.session.value(self.index) is not None:
            text = "Replace the selected reading? The original remains in the log."
            if self.session.steps[self.index][1] == "CW" and self.session.value(self.index+1) is not None:
                text += " The paired CCW reading must be captured again."
            if W.QMessageBox.question(self, "Retake reference", text, defaultButton=W.QMessageBox.No) != W.QMessageBox.Yes:
                return
        self.reader = Reader(self, save, self.support.isChecked())
        self.reader.finished.connect(self.finish)
        self.connection.setText("READING DISABLED FEEDBACK    /    Keep clear")
        self.status.setText("Checking six routes and two groups of eight stationary samples…")
        self.controls()
        self.reader.start()

    def interrupt(self):
        if self.reader:
            self.reader.canceled = True
            self.reader.requestInterruption()
            self.status.setText("Canceling. Wait for the controller connection to close.")

    def finish(self):
        worker, self.reader = self.reader, None
        self.support.setChecked(False)
        self.ready.setChecked(False)
        self.connection.setText("DISCONNECTED    /    No background reads")
        try:
            if worker.canceled or self.closing:
                raise ValueError("Read canceled.")
            if worker.error:
                self.read_title.setText("READ FAILED    /    Any angles below are from a previous check")
                raise ValueError(worker.error)
            result = worker.result
            self.show_pose(result["mean_raw_deg"])
            if worker.save:
                self.session.save(self.index, result)
                self.saved_status()
            else:
                self.status.setText(f"Six disabled axes verified. Peak age {result['peak_age_ms']:.1f} ms. No reference saved.")
        except Exception as exc:
            self.status.setText(f"No new capture saved. {exc}")
        finally:
            worker.deleteLater()
            self.navigation()
            self.controls()
            if self.closing:
                self.close()

    def closeEvent(self, event):
        if self.reader:
            self.closing = True
            self.interrupt()
            event.ignore()
        else:
            event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--disabled-guide", action="store_true", required=True)
    parser.add_argument("--a2-only", action="store_true", help="Record a separate CW and CCW pair without assuming encoder direction")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--last-check", type=Path, help="Display a previous disabled check as historical context only")
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[3]
    session = ReferenceSession(root, root / "build/arm_tests", a2_only=args.a2_only)
    previous = None
    if args.last_check:
        check = json.loads(args.last_check.read_text())
        rows = check.get("feedback", [])
        if (not check.get("passed") or not check.get("disable_acknowledged") or check.get("motor_parameter_writes")
                or check.get("plan") != session.plan or [r["joint"] for r in rows] != list(range(1,7))
                or any(r["enabled"] or r["status"] for r in rows)):
            parser.error("Use a successful six-axis disabled check with the remount profile.")
        previous = [r["raw_position_deg"] for r in rows]
    app = W.QApplication([])
    window = Guide(session, args.port, previous)
    window.show()
    return app.exec_()
