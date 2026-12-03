"""Emergency-stop contracts with offline owners and Qt; never hardware."""
import source_paths
from pathlib import Path
import unittest
from unittest.mock import Mock
from controls.hardware.weld_control import WeldController
from controls.hardware.weld_ports import SimulatedArm
from test_weld_hardware import Clock, FakeChassis


class SafetyChassis(FakeChassis):
    def __init__(self):
        super().__init__()
        self.latched = False
        self.reconnects = 0

    def emergency_stop(self):
        self.latched = True
        self.stop()

    def reconnect(self):
        self.check()
        self.latched = False
        self.reconnects += 1


class WeldSafetyTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.arm = SimulatedArm([0] * 6, clock=self.clock)
        self.chassis = SafetyChassis()
        self.gun_stop = Mock()
        self.c = WeldController(self.arm, self.chassis, clock=self.clock,
                                pose_check=lambda *a, **k: None, gun_stop=self.gun_stop)

    def test_estop_stops_all_owners_even_with_unselected_outputs(self):
        self.arm.enabled = True
        self.chassis.velocity(.01)
        self.c.plan = {"stale": True}
        self.c.state = "welding"
        self.c.emergency_stop()
        self.assertFalse(self.arm.enabled)
        self.assertTrue(self.chassis.latched)
        self.assertEqual(self.chassis.last_feed, 0)
        self.assertIsNone(self.c.plan)
        self.assertEqual(self.c.state, "estopped")
        self.assertEqual(self.c.signal_light, "R")
        self.gun_stop.assert_called_once_with()
        with self.assertRaises(ValueError):
            self.c.select(True, True)
        self.c.pause()
        self.c.tick()
        self.assertEqual(self.c.state, "estopped")

    def test_one_failed_stop_does_not_skip_other_outputs(self):
        self.arm.disable = Mock(side_effect=RuntimeError("arm transport failed"))
        self.gun_stop.side_effect = RuntimeError("gun transport failed")
        self.c.emergency_stop()
        self.assertTrue(self.chassis.latched)
        self.assertIn("arm transport failed", self.c.fault)
        self.assertIn("gun transport failed", self.c.fault)
        self.assertEqual(self.c.signal_light, "R")

    def test_reconnect_stays_disarmed_and_requires_new_plan(self):
        self.c.emergency_stop()
        self.c.reconnect(Path("unused-offline-evidence.json"))
        self.assertFalse(self.c.estopped)
        self.assertFalse(self.arm.enabled)
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.c.arm_holding)
        self.assertIsNone(self.c.plan)
        self.assertEqual(self.c.state, "idle")
        self.assertEqual(self.chassis.reconnects, 1)
        self.assertEqual(self.chassis.last_feed, 0)

    def test_failed_reconnect_relatches_every_owner(self):
        self.c.emergency_stop()
        self.chassis.error = True
        with self.assertRaises(RuntimeError):
            self.c.reconnect(Path("unused-offline-evidence.json"))
        self.assertTrue(self.c.estopped)
        self.assertTrue(self.chassis.latched)
        self.assertFalse(self.arm.enabled)
        self.assertEqual(self.c.signal_light, "R")

    def test_unconfirmed_gun_stop_keeps_reconnect_latched(self):
        self.gun_stop.side_effect = RuntimeError("arc-off acknowledgement missing")
        self.c.emergency_stop()
        with self.assertRaises(RuntimeError):
            self.c.reconnect(Path("unused-offline-evidence.json"))
        self.assertTrue(self.c.estopped)
        self.assertTrue(self.chassis.latched)
        self.assertFalse(self.arm.enabled)

    def test_chassis_only_reconnect_and_unconfigured_gun(self):
        c = WeldController(chassis=self.chassis)
        c.emergency_stop()
        self.assertFalse(c.events[-1]["gun_stop_configured"])
        c.reconnect(Path("unused-offline-evidence.json"))
        self.assertEqual(c.state, "idle")
        self.assertFalse(c.chassis_on)


if __name__ == "__main__":
    unittest.main()
