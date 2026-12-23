"""125%-rated welding limits through the real MC02 code with fake CAN motors."""
import source_paths
import ctypes
import json
import struct
import unittest
from unittest.mock import patch

from motors import arm_bench as bench, arm_position as position
from motors.arm import CAP_A1_WELD_TORQUE
from motors.arm_group_hold import ArmGroupHoldPort
from controls.controller.limits import WELD_RIG, arm_torque_trips, motor_constraints
import test_damiao_bench as routed


def weld_plan():
    return json.loads((routed.ROOT / 'src/robot_description/config' / WELD_RIG).read_text())


class WeldTorqueTests(unittest.TestCase):
    setUpClass = classmethod(routed.RoutedRoundTrip.setUpClass.__func__)
    tearDownClass = classmethod(routed.RoutedRoundTrip.tearDownClass.__func__)
    setUp = routed.RoutedRoundTrip.setUp
    tearDown = routed.RoutedRoundTrip.tearDown

    def fresh(self):
        self.bus.close()
        self.bus = routed.ArmBus(transport=routed.NativeTransport(self.lib))

    def port(self):
        self.lib.fake_torque_range.argtypes = [ctypes.c_uint, ctypes.c_float]
        plan = weld_plan()
        for i, motor in enumerate(plan['motors']):
            self.lib.fake_torque_range(i, motor['ranges']['tmax'])
        plan.update(fixture_confirmed=True, supported_confirmed=True)
        return ArmGroupHoldPort(plan, bus=self.bus, window_degrees=None)

    def test_125_percent_is_accepted_by_host_and_native_firmware_for_all_six(self):
        plan = weld_plan()
        bench.validate_plan(plan, all_motors=True)
        self.assertEqual(arm_torque_trips(plan), (31.25, 18.75, 18.75, 5.46875, 5.46875, 5.46875))
        self.assertTrue(self.bus.capabilities & CAP_A1_WELD_TORQUE)
        limits = motor_constraints(routed.ROOT, profile='weld', torque_trips_nm=arm_torque_trips(plan))
        for sign in (-1, 1):
            self.fresh()
            with patch.object(position, 'time', bench.time), self.port() as port:
                port.hold_all()
                self.lib.fake_torque_limit.restype = ctypes.c_float
                for slot, row in enumerate(limits['joints']):
                    self.assertEqual(self.lib.fake_torque_limit(slot), plan['motors'][slot]['torque_trip_nm'])
                    self.assertEqual(row['torque_budget_nm'], 1.25 * row['rated_output_torque_nm'])
                    self.lib.fake_torque(slot, sign * row['torque_budget_nm'])
                started = self.lib.fake_now()
                while self.lib.fake_now() - started < 30000:
                    self.lib.fake_advance(20)
                    port.poll()
                self.assertEqual([self.lib.fake_status(i) for i in range(6)], [1] * 6)
                for slot, row in enumerate(limits['joints']):
                    sample = port.report['motion_summary'][str(slot + 1)]['last_sample']
                    self.assertAlmostEqual(sample['torque_feedback_nm'], sign * row['torque_budget_nm'], delta=.03)
            self.assertEqual([self.lib.fake_status(i) for i in range(6)], [0] * 6)
            self.assertTrue(port.report['disable_acknowledged'])
            self.assertTrue(port.report['mode_restoration_verified'])

    def test_old_firmware_rejects_new_a1_trip_before_any_preflight_request(self):
        self.bus.capabilities &= ~CAP_A1_WELD_TORQUE
        with patch.object(self.bus, '_request', wraps=self.bus._request) as request:
            with self.assertRaisesRegex(RuntimeError, '0x08000000'):
                bench.preflight(self.bus, weld_plan()['motors'])
            with self.assertRaisesRegex(RuntimeError, '0x08000000'):
                self.bus.prepare_routed_bench(0, weld_plan()['motors'][0], -1, 1, 2)
            request.assert_not_called()
        legacy = json.loads((routed.ROOT / 'src/robot_description/config/arm_rig_a1_a6.json').read_text())
        self.bus.prepare_routed_bench(0, legacy['motors'][0], -1, 1, 2)

    def test_extended_a1_ceiling_is_route_specific_in_host_and_firmware(self):
        for slot, changes in ((0, {'torque_trip_nm': 31.251}), (1, {}),
                              (0, {'bus': 2}), (0, {'can_id': 2}), (0, {'feedback_id': 18})):
            self.fresh()
            motor = dict(weld_plan()['motors'][0], **changes)
            with self.subTest(slot=slot, changes=changes):
                with self.assertRaises(ValueError):
                    self.bus.prepare_routed_bench(slot, motor, -1, 1, 2)
                with self.assertRaises(RuntimeError):
                    self.bus._request(16, struct.pack('<BBHHBB4f', slot, motor['bus'],
                        motor['can_id'], motor['feedback_id'], 1, 2, -1, 1, 1.5, motor['torque_trip_nm']))

    def test_a1_feedback_range_must_exceed_extended_trip_in_host_and_firmware(self):
        self.lib.fake_torque_range.argtypes = [ctypes.c_uint, ctypes.c_float]
        for tmax in (25, 31.25):
            self.fresh()
            plan = weld_plan()
            motor = plan['motors'][0]
            motor['ranges']['tmax'] = tmax
            self.lib.fake_torque_range(0, tmax)
            with self.subTest(tmax=tmax):
                with self.assertRaisesRegex(ValueError, 'TMAX must exceed'):
                    bench.validate_plan(plan, all_motors=True)
                with self.assertRaisesRegex(ValueError, 'TMAX must exceed'):
                    self.bus.prepare_routed_bench(0, motor, -1, 1, 2)
                self.bus._request(16, struct.pack('<BBHHBB4f', 0, 1, 1, 17, 1, 1, -1, 1, 1.5, 31.25))
                self.bus.probe(0)
                self.lib.fake_advance(60)
                self.assertFalse(self.bus.state(0).registers & 4)
                with self.assertRaises(RuntimeError):
                    self.bus.enable(0)
                self.assertEqual([self.lib.fake_status(i) for i in range(6)], [0] * 6)

    def test_each_signed_trip_still_latches_and_disables_every_motor(self):
        for slot, motor in enumerate(weld_plan()['motors']):
            for sign in (-1, 1):
                self.fresh()
                with self.subTest(slot=slot, sign=sign), patch.object(position, 'time', bench.time), self.port() as port:
                    port.hold_all()
                    self.lib.fake_torque(slot, sign * (motor['torque_trip_nm'] + .1))
                    self.lib.fake_advance(10)
                    with self.assertRaisesRegex(RuntimeError, 'torque'):
                        port.poll()
                    fault = self.bus.fault_snapshot()
                    self.assertEqual((fault['reason'], fault['slot'], fault['torque_limit_nm']),
                                     (9, slot, motor['torque_trip_nm']))
                    self.assertTrue(port.recovery_required)
                    self.assertEqual([self.lib.fake_status(i) for i in range(6)], [0] * 6)


if __name__ == '__main__':
    unittest.main()
