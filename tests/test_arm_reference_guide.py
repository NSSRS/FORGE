"""Offline remount guide checks. No serial ports."""
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
import source_paths
from PyQt5 import QtWidgets
from motors import arm_reference
from motors.arm_calibration import RawAngleLimitError
from motors.arm_position import JointPosition
from teleop.arm_widgets import JointPositionTable
from controls.controller.reference_session import ReferenceSession, STEPS
from teleop.arm_reference_guide import Guide

ROOT = Path(__file__).resolve().parents[1]
POSE = [-20., -143., 134., 142., -45., -28.]


class FakeReader:
    def __init__(self, plan, *, port, supported, refresh_disabled):
        assert port == "offline" and supported and refresh_disabled
        self.plan, self.q, self.count, self.closed = plan, POSE.copy(), 0, False
        self.evidence = dict(identity_verified=True, base_info=dict(build_id=123))

    def sample(self):
        self.count += 1
        return dict(source="disabled-refresh", host_received_monotonic_s=self.count*.1, fault=False,
                    generation=self.count, feedback=[dict(joint=i+1, enabled=False, feedback_valid=True,
                        status=0, velocity_rad_s=0., age_ms=5., raw_position_deg=q, raw_position_rad=math.radians(q),
                        **{k: self.plan["motors"][i][k] for k in ("can_id","feedback_id","bus")})
                        for i,q in enumerate(self.q)])

    def close(self):
        self.closed = True


def reading(q):
    return dict(port="offline", controller=dict(base_info=dict(build_id=123)),
                mean_raw_deg=q.copy(), peak_age_ms=2.)


class GuideTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.session = ReferenceSession(ROOT, temp.name)

    def run_reader(self, source, *, supported=True, cancelled=False):
        with patch.object(arm_reference, "ArmObservation", return_value=source) as factory, \
             patch.object(arm_reference.time, "sleep"), \
             patch.object(arm_reference.time, "monotonic", side_effect=lambda: source.count*.1):
            try:
                return arm_reference.read_reference(self.session.plan, "offline", supported=supported,
                                                    cancelled=lambda: cancelled)
            finally:
                if not supported or cancelled:
                    factory.assert_not_called()
                else:
                    factory.assert_called_once_with(self.session.plan, port="offline", supported=True, refresh_disabled=True)
                    self.assertTrue(source.closed)

    def test_reading_tolerance_both_bounds_preserves_raw_and_strict_motion(self):
        mapping = self.session.mapping
        for j in (1, 2, 3):
            lo, hi = mapping.raw_limits(j)
            for bound, sign in ((lo, -1), (hi, 1)):
                self.assertEqual(mapping.review_reading(j, bound)["status"], "in_range")
                for delta in (.5, 1., 1.000001):
                    q = bound + sign * delta
                    for value in (q, math.degrees(math.radians(q))):
                        with self.subTest(joint=j, value=value):
                            review = mapping.review_reading(j, value)
                            self.assertEqual(review["raw_deg"], value)
                            self.assertAlmostEqual(review["excess_deg"], delta)
                            self.assertEqual(review["reading_accepted"], delta <= 1.)
                            self.assertEqual(review["status"], "within_tolerance" if delta <= 1. else "outside_tolerance")
                            with self.assertRaises(RawAngleLimitError):
                                mapping.model(j, value)
        old_read = mapping.review_reading(2, -143.5017280468343)
        self.assertAlmostEqual(old_read["excess_deg"], 1.770385, places=6)
        self.assertFalse(old_read["reading_accepted"])

    def test_reading_allowance_excludes_cables_and_invalid_samples(self):
        m = self.session.mapping
        for j, (lo, hi) in ((4, m.a4_bounds), (5, m.raw_limits(5)), (6, m.a6_bounds)):
            for raw in (lo - .001, hi + .001):
                check = m.review_reading(j, raw)
                self.assertFalse(check["reading_accepted"])
                self.assertEqual(check["status"], "cable_limit")
        for raw in (math.nan, math.inf, -math.inf, None, True):
            with self.assertRaises(ValueError):
                m.review_reading(2, raw)

    def test_readout_and_saved_capture_distinguish_tolerated_feedback(self):
        m = self.session.mapping
        q = POSE.copy()
        q[1] = m.raw_limits(2)[0] - .5
        q[3] = -182.9535
        self.session.save(0, reading(q))
        capture = json.loads(self.session.path.read_text())["captures"][0]
        self.assertEqual(len(capture["reading_review"]), 6)
        self.assertEqual(capture["reading_review"][1], m.review_reading(2, q[1]))
        self.assertEqual(capture["mean_raw_deg"], q)
        guide = Guide(self.session, "offline", q)
        self.addCleanup(guide.close)
        self.assertIn("Within 1°", guide.angles[1].toolTip())
        table = JointPositionTable(reading_map=m)
        self.addCleanup(table.close)
        for delta, age, text in ((.5, 7, "Within 1°"), (1., 7, "Within 1°"),
                                 (1.1, 7, "Over 1°"), (-.1, 7, "In range"),
                                 (.5, 80, "—"), (.5, -1, "—")):
            row = JointPosition(2, math.radians(m.raw_limits(2)[0]-delta), 0., -9., 9., age, False)
            table.update_positions([row])
            self.assertEqual(table.item(1, 8).text(), text)
        table.update_positions([])
        self.assertEqual(table.item(1, 8).text(), "—")
        self.assertFalse(table.item(1, 8).toolTip())

    def test_two_windows_and_refusals(self):
        source = FakeReader(self.session.plan, port="offline", supported=True, refresh_disabled=True)
        with self.assertRaises(ValueError):
            self.run_reader(source, supported=False)
        with self.assertRaises(RuntimeError):
            self.run_reader(source, cancelled=True)
        result = self.run_reader(source)
        self.assertEqual(result["window_means_deg"], [POSE, POSE])
        self.assertEqual(len(result["samples"]), 16)
        for field,value in (("enabled", True), ("status",9), ("age_ms",80), ("can_id",6), ("velocity_rad_s",.04)):
            source = FakeReader(self.session.plan, port="offline", supported=True, refresh_disabled=True)
            def sample():
                data = FakeReader.sample(source)
                data["feedback"][1][field] = value
                return data
            source.sample = sample
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.run_reader(source)

    def wait_read(self, w):
        deadline = time.monotonic()+3
        while w.reader and time.monotonic() < deadline:
            self.app.processEvents()
            time.sleep(.005)
        self.assertIsNone(w.reader)

    @patch("teleop.arm_reference_guide.read_reference")
    def test_history_and_read_only_cannot_fill_a_step_then_full_flow(self, read):
        original = deepcopy(self.session.mapping.document)
        w = Guide(self.session, "offline", POSE)
        w.show()
        self.addCleanup(w.close)
        self.assertEqual(w.index, 0)
        self.assertIn("DOF 2", w.title.text())
        self.assertIn("A4", w.alert.text())
        self.assertFalse(w.next.isEnabled() or w.capture.isEnabled() or w.check.isEnabled())
        w.support.click()
        w.begin(True)
        read.assert_not_called()
        read.return_value = reading(POSE)
        w.check.click()
        self.wait_read(w)
        self.assertIsNone(self.session.path)
        self.assertFalse(w.support.isChecked())
        q = POSE.copy()
        for i, value in enumerate((-139., -4., 73., 150., -184., 8., 63.)):
            j, _ = STEPS[i]
            q[j-1] = value
            read.return_value = reading(q)
            w.support.click()
            w.ready.click()
            w.capture.click()
            self.wait_read(w)
            self.assertEqual(w.index, i)
            self.assertEqual(self.session.value(i), value, w.status.text())
            self.assertFalse(w.support.isChecked() or w.ready.isChecked())
            self.assertTrue(w.next.isEnabled())
            w.next.click()
        data = json.loads(self.session.path.read_text())
        self.assertEqual(w.index, 7)
        self.assertTrue(data["references_complete"])
        self.assertEqual(len(data["captures"]), 7)
        self.assertTrue(data["captures"][0]["cable_warnings"])
        self.assertEqual(data["a1_forward_raw_deg"], self.session.mapping.raw(1,0))
        self.assertFalse(data["motor_targets_sent"] or data["motor_parameter_writes"] or data["calibration_applied"])
        self.assertEqual(original, self.session.mapping.document)
        self.assertEqual(data["review"]["2"]["provisional_fit"]["gain"], -1.)
        self.assertEqual(data["review"]["5"]["model_deg"][0], self.session.mapping.model(5, original["a5_observations"]["straight_raw_deg"]))

    @patch("teleop.arm_reference_guide.read_reference")
    def test_a2_retake_preserves_labels_in_either_order_and_stops_after_pair(self, read):
        for cw, ccw in ((-143., -3.), (-3., -143.)):
            session = ReferenceSession(ROOT, self.session.directory, a2_only=True)
            w = Guide(session, "offline")
            self.addCleanup(w.close)
            w.show()
            for val in (cw, ccw):
                read.return_value = reading([0., val, *POSE[2:]])
                w.support.click()
                w.ready.click()
                w.capture.click()
                self.wait_read(w)
                w.next.click()
            self.assertIn("DOF2 retake saved", w.title.text())
            data = json.loads(session.path.read_text())
            self.assertEqual(data["review"]["2"]["raw_deg"], [cw, ccw])
            self.assertIsNone(data["review"]["2"]["provisional_fit"])
            self.assertTrue(data["a2_pair_complete"])
            self.assertFalse(data["references_complete"] or data["calibration_applied"])
            with self.assertRaises(ValueError):
                session.save(2, reading(POSE))
            session.save(0, reading([0., cw, *POSE[2:]]))
            self.assertFalse(session.record["a2_pair_complete"])
            with self.assertRaises(ValueError):
                session.save(1, reading([0., cw, *POSE[2:]]))

    def test_retake_invalidates_partner_and_failed_save_does_not_change_selected(self):
        s = self.session
        s.save(0, reading(POSE))
        for bad in (-143., -143.6, 217.):
            with self.assertRaises(ValueError):
                s.save(1, reading([0., bad, *POSE[2:]]))
        s.save(1, reading([0., -4., *POSE[2:]]))
        with patch("controls.controller.reference_session._write", side_effect=OSError("disk full")):
            with self.assertRaises(OSError):
                s.save(0, reading(POSE))
        self.assertEqual(s.value(1), -4.)
        s.save(0, reading(POSE))
        self.assertIsNone(s.value(1))
        self.assertEqual(len(s.record["captures"]), 3)
        self.assertEqual(s.record, json.loads(s.path.read_text()))
        with self.assertRaises(ValueError):
            s.save(2, reading(POSE))

    @patch("teleop.arm_reference_guide.read_reference")
    def test_error_and_cancel_never_save(self, read):
        w = Guide(self.session, "offline")
        self.addCleanup(w.close)
        read.side_effect = RuntimeError("Active controller")
        w.support.click()
        w.ready.click()
        w.capture.click()
        self.wait_read(w)
        self.assertIn("Active controller", w.status.text())
        read.side_effect = lambda *a, **kw: (time.sleep(.02), reading(POSE))[1]
        w.support.click()
        w.ready.click()
        w.capture.click()
        w.interrupt()
        self.wait_read(w)
        self.assertFalse(self.session.record["captures"])
        self.assertFalse(w.next.isEnabled())
