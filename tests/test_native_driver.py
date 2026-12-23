"""Exercise the real C thread and ctypes ABI against a test-only fake bridge."""
import source_paths  # source-checkout package imports
import ctypes
import os
import time
import unittest
from motors import MotorBus, MotorConfig, MotorError
from motors.commissioning import BenchPlan, configs


@unittest.skipUnless(os.environ.get("ENCOS_TEST_LIBRARY"), "requires C fake-bridge test library")
class NativeTests(unittest.TestCase):
    def test_wall_per_id_caps_encode_exactly_and_trip_each_motor_in_both_directions(self):
        self.bus.close()
        self.fake.fake_slot_current_word.argtypes = [ctypes.c_int]
        self.fake.fake_slot_current.argtypes = [ctypes.c_int, ctypes.c_float]
        from motors.current_limits import current_trip_a
        from motors.torque_limits import resolve_drive_limits
        ids, slots = [4, 2, 1, 3], [4, 1, 0, 3]
        caps = resolve_drive_limits(ids, dict(limit_units='torque_nm', motor_model='EC-A4310-P2-36',
            max_torque_nm=20., torque_limit_motor_ids=[1, 2, 3, 4],
            torque_limits_nm=[20., 14., 16., 12.])).current_a
        configs = [MotorConfig(i, -720, 720, 5, caps[i]) for i in ids]
        for motor_id, slot in zip(ids, slots):
            for sign in (1, -1):
                with self.subTest(motor_id=motor_id, sign=sign), MotorBus(
                        configs, interface='forge-test-four', execute=True,
                        library=self.path, motor_slots=slots) as bus:
                    bus.wait_ready()
                    for i in ids:
                        bus.velocity(i, sign * 2.)
                    self.fake.fake_slot_current(slot, sign * (current_trip_a(caps[motor_id]) - .03))
                    time.sleep(.06)
                    bus.check()
                    for i, s in zip(ids, slots):
                        self.assertEqual(self.fake.fake_slot_current_word(s), round(caps[i] * 10))
                    self.assertEqual(self.fake.fake_slot_frames(2), 0)
                    self.assertEqual(self.fake.fake_slot_frames(5), 0)
                    self.fake.fake_slot_current(slot, sign * (current_trip_a(caps[motor_id]) + .03))
                    time.sleep(.06)
                    with self.assertRaisesRegex(MotorError, 'feedback/limit'):
                        bus.check()
                    for i, s in zip(ids, slots):
                        self.assertEqual(self.fake.fake_slot_current_word(s), round(caps[i] * 10))

    def setUp(self):
        self.path = os.environ["ENCOS_TEST_LIBRARY"]
        self.fake = ctypes.CDLL(self.path)
        self.fake.fake_fault.argtypes = [ctypes.c_int]
        self.configs = [MotorConfig(i, -180, 180, 5, 1) for i in (1, 2)]
        self.bus = MotorBus(self.configs, interface="forge-test", execute=True, library=self.path)
        self.addCleanup(self.bus.close)
        self.bus.wait_ready()

    def test_m1_weld_uses_two_amp_commands_in_both_directions_and_on_fault(self):
        self.bus.close()
        self.fake.fake_motor1_speed.argtypes = [ctypes.c_float]
        self.fake.fake_motor1_speed.restype = None
        plan = BenchPlan.single(1, 2.865)
        for sign in (1, -1):
            with MotorBus(configs(plan), interface='forge-test', execute=True, library=self.path,
                          motor_slots=plan.motor_slots) as bus:
                bus.wait_ready()
                bus.velocity(1, sign*plan.rpm)
                time.sleep(.08)
                self.assertEqual(self.fake.fake_moving_word(), 20)
                self.assertEqual(self.fake.fake_stopped_word(), -1)
                self.fake.fake_motor1_speed(sign*3.866)
                time.sleep(.08)
                with self.assertRaisesRegex(MotorError, 'feedback/limit'):
                    bus.check()
                self.assertEqual(self.fake.fake_stopped_word(), 20)
            self.assertGreaterEqual(self.fake.fake_clears(), 5)
            self.assertEqual(self.fake.fake_stopped_word(), 20)

    def test_weld_trip_6_confirmation(self):
        self.bus.close()
        self.fake.fake_peak_once.argtypes = [ctypes.c_float, ctypes.c_int]
        self.fake.fake_peak_once.restype = None
        self.fake.fake_motor1_speed.argtypes = [ctypes.c_float]
        self.fake.fake_motor1_speed.restype = None
        plan = BenchPlan.single(1, 2.865)
        for case, sign in [('hard', 1), ('hard', -1), ('pair', 1), ('pair', -1),
                           ('timeout', 1), ('wrong_way', 1), ('startup', -1)]:
            with self.subTest(case=case, sign=sign), MotorBus(
                    configs(plan), interface='forge-test', execute=True, library=self.path,
                    motor_slots=(0,), weld_trip_6=True) as bus:
                bus.wait_ready()
                with self.assertRaises(ValueError):
                    bus.position(1, 0.)
                with self.assertRaises(ValueError):
                    bus.velocity(1, 2.866)
                self.assertEqual(bus._backend.lib.encos_driver_command(bus._backend.handle, 1, 1, 0.), -1)
                bus.velocity(1, sign*(1. if case == 'startup' else plan.rpm))
                time.sleep(.08)
                self.assertEqual(self.fake.fake_moving_word(), 20)
                if case != 'startup':
                    self.fake.fake_peak_once(sign*4.153, 0)
                    time.sleep(.06)
                    bus.check()
                    bus.velocity(1, sign*plan.rpm)
                if case == 'pair':
                    self.fake.fake_motor1_speed(sign*3.866)
                else:
                    peak = 6.001 if case == 'hard' else -4.1 if case == 'wrong_way' else 4.1
                    self.fake.fake_peak_once(sign*peak, int(case == 'timeout'))
                time.sleep(.095)
                with self.assertRaisesRegex(MotorError, 'feedback/limit'):
                    bus.check()
                self.assertEqual(self.fake.fake_stopped_word(), 20)

    def test_estop_clears_outputs_and_reconnect_never_replays_commands(self):
        self.bus.velocity(1, 2)
        time.sleep(.05)
        self.bus.emergency_stop()
        self.assertGreater(self.fake.fake_zeros(), 0)
        self.assertGreaterEqual(self.fake.fake_clears(), 5)
        controls = self.fake.fake_controls()
        time.sleep(.02)
        self.assertEqual(self.fake.fake_controls(), controls)
        self.assertTrue(self.bus.snapshot()['output_shutdown'])
        with self.assertRaisesRegex(MotorError, 'E-stop'):
            self.bus.velocity(1, 1)
        self.bus.reconnect()
        self.assertEqual(self.fake.fake_controls(), 0)
        self.assertFalse(self.bus._active)
        self.assertIsNone(self.bus.state(1).velocity_rpm)
        time.sleep(.05)
        self.assertEqual(self.fake.fake_controls(), 0)
        self.bus.velocity(1, -1)
        time.sleep(.05)
        self.assertGreater(self.fake.fake_controls(), 0)

    def test_query_only_and_exclusive_owner(self):
        self.assertEqual(self.fake.fake_controls(), 0)
        self.assertIsNone(self.bus.state(1).current_a)
        with self.assertRaises(MotorError):
            MotorBus(self.configs, interface="forge-test", execute=True, library=self.path)

    def test_single_motor_sends_no_queries_or_commands_to_other_slots(self):
        self.bus.close()
        for motor, slot in ((1, 0), (2, 1), (3, 3), (4, 4)):
            with self.subTest(motor=motor):
                plan = BenchPlan.single(motor, 2.)
                with MotorBus(configs(plan), interface="forge-test-four", execute=True,
                              library=self.path, motor_slots=plan.motor_slots) as bus:
                    bus.wait_ready()
                    self.assertEqual(self.fake.fake_controls(), 0)
                    self.assertEqual([(m['motor_id'], m['slot']) for m in bus.snapshot()['motors']],
                                     [(motor, slot)])
                    for i in {1, 2, 3, 4} - {motor}:
                        with self.assertRaises(ValueError):
                            bus.velocity(i, 0.)
                    with self.assertRaises(ValueError):
                        bus.velocity(motor, 2.01)
                    for target in (0., 1., 0., -1., 0.):
                        bus.velocity(motor, target)
                        time.sleep(.04)
                        bus.check()
                self.assertGreater(self.fake.fake_slot_controls(slot), 0)
                self.assertGreater(self.fake.fake_zeros(), 0)
                self.assertGreaterEqual(self.fake.fake_clears(), 5)
                self.assertEqual([self.fake.fake_slot_frames(i) for i in range(6) if i != slot], [0]*5)

    def test_snapshot_is_read_only_and_retains_unknown_fields(self):
        sample = self.bus.snapshot()
        self.assertEqual(sample['api_version'], 1)
        self.assertEqual(sample['expected_wkc'], 3)
        self.assertGreater(sample['exchanges'], 0)
        self.assertFalse(sample['can_freshness_verified'])
        self.assertEqual([r['motor_id'] for r in sample['motors']], [1, 2])
        for row in sample['motors']:
            self.assertIsNotNone(row['position_observed_s'])
            self.assertIsNone(row['velocity_rpm'])
            self.assertIsNone(row['velocity_observed_s'])
            self.assertIsNone(row['current_a'])
            self.assertIsNone(row['electrical_observed_s'])
        for _ in range(20): self.bus.snapshot()
        self.assertEqual(self.fake.fake_controls(), 0)

    def test_snapshot_preserves_per_field_observation_times(self):
        self.bus.velocity(1, 1)
        time.sleep(.06)
        row = self.bus.snapshot()['motors'][0]
        self.assertNotEqual(row['position_observed_s'], row['velocity_observed_s'])
        self.assertEqual(row['electrical_observed_s'],
                         max(row['position_observed_s'], row['velocity_observed_s']))

    def test_snapshot_never_renews_lease_and_is_available_after_fault(self):
        self.bus.velocity(1, 1)
        deadline = time.monotonic() + .85
        while time.monotonic() < deadline:
            self.bus.snapshot()
            time.sleep(.02)
        sample = self.bus.snapshot()
        self.assertEqual(sample['fault'], 1)
        for _ in range(20): self.assertEqual(self.bus.snapshot()['exchanges'], sample['exchanges'])
        with self.assertRaises(MotorError): self.bus.velocity(1, 1)

    def test_snapshot_exposes_transport_fault_evidence(self):
        self.fake.fake_fault(1)
        time.sleep(.04)
        sample = self.bus.snapshot()
        self.assertEqual(sample['fault'], 2)
        self.assertGreater(sample['failed_exchanges'], 0)
        self.assertLess(sample['last_wkc'], sample['expected_wkc'])

    def test_bad_layout_rejected_and_owner_released(self):
        self.bus.close()
        with self.assertRaises(MotorError):
            MotorBus(self.configs, interface="forge-test-bad-layout", execute=True, library=self.path)
        with MotorBus(self.configs, interface="forge-test", execute=True, library=self.path) as b:
            b.wait_ready()

    def test_native_validation_cannot_be_bypassed_by_ctypes(self):
        native = self.bus._backend
        for motor_id, mode, target in [(1, 2, 6), (1, 1, 181), (1, 0, 0),
                                      (1, 2, float("nan")), (9, 2, 0)]:
            result = native.lib.encos_driver_command(native.handle, motor_id, mode, target)
            self.assertEqual(result, -1)
        self.assertEqual(self.fake.fake_controls(), 0)

    def test_four_wheel_feedback_trip_is_session_local_and_keeps_command_ceiling(self):
        self.bus.close()
        self.fake.fake_motor2_speed.argtypes = [ctypes.c_float]
        self.fake.fake_motor2_speed.restype = None
        plan = BenchPlan.fourth()
        # The final default session must still trip on the original motor 2 observation.
        for opt_in, sign in ((True, 1), (True, -1), (False, 1)):
            with self.subTest(opt_in=opt_in, sign=sign), MotorBus(
                    configs(plan), interface="forge-test-four", execute=True, library=self.path,
                    motor_slots=plan.motor_slots, ramp_trip_7=opt_in) as bus:
                bus.wait_ready()
                native = bus._backend
                self.assertEqual(native.lib.encos_driver_command(native.handle, 2, 2, sign * 5.01), -1)
                if opt_in:
                    self.assertEqual(native.lib.encos_driver_command(native.handle, 2, 1, 0), -1)
                for i in plan.motor_ids:
                    bus.velocity(i, sign * 5)
                speeds = (6.195566, 7., 7.001) if opt_in else (6., 6.195566)
                for speed in speeds:
                    self.fake.fake_motor2_speed(sign * speed)
                    deadline = time.monotonic() + .2
                    while time.monotonic() < deadline:
                        sample = bus.snapshot()
                        if sample['motors'][1]['velocity_rpm'] == ctypes.c_float(sign * speed).value:
                            break
                        time.sleep(.002)
                    else:
                        self.fail(f"Missing motor 2 speed {sign * speed}")
                    self.assertEqual(sample['fault'], 3 if speed == speeds[-1] else 0)
                with self.assertRaisesRegex(MotorError, 'Latched motor fault'):
                    bus.velocity(1, 0)
            self.assertGreater(self.fake.fake_zeros(), 0)
            self.assertGreaterEqual(self.fake.fake_clears(), 5)

    def test_independent_commands_and_feedback(self):
        for _ in range(8):
            self.bus.velocity(1, -2)
            self.bus.position(2, 15)
            time.sleep(.03)
        self.assertLess(self.bus.state(1).velocity_rpm, 0)
        self.assertEqual(self.bus.state(2).position_deg, 15)
        self.assertEqual(self.bus.state(1).temperature_c, 25)

    def test_four_independent_motors_and_reject_fifth(self):
        self.bus.close()
        configs = [MotorConfig(i, -180, 180, 5, 1) for i in (1, 2, 3, 4)]
        for simulate in (True, False):
            with self.subTest(simulate=simulate):
                with MotorBus(configs, simulate=simulate, interface="forge-test",
                              execute=True, library=self.path) as bus:
                    bus.wait_ready()
                    for _ in range(8):
                        bus.velocity(1, -2)
                        bus.position(2, 10)
                        bus.velocity(3, 2)
                        bus.position(4, -10)
                        time.sleep(.03)
                    self.assertLess(bus.state(1).velocity_rpm, 0)
                    self.assertGreater(bus.state(2).position_deg, 0)
                    self.assertGreater(bus.state(3).velocity_rpm, 0)
                    self.assertLess(bus.state(4).position_deg, 0)
                if not simulate:
                    from motors import _Config
                    five = configs + [MotorConfig(5, -180, 180, 5, 1)]
                    array = (_Config * 5)(*(_Config(**vars(c)) for c in five))
                    handle = bus._backend.lib.encos_driver_open(b"forge-test", array, 5)
                    if handle:
                        bus._backend.lib.encos_driver_close(handle)
                    self.assertFalse(handle)
                with self.assertRaises(ValueError):
                    MotorBus(configs + [MotorConfig(5, -180, 180, 5, 1)],
                             simulate=simulate, interface="forge-test", execute=True,
                             library=self.path)

    def test_three_motors_split_can_buses(self):
        self.bus.close()
        configs = [MotorConfig(i, -180, 180, 5, 1) for i in (1, 2, 3)]
        # Fake wiring only answers ID 3 on CAN2: old contiguous layout fails.
        with MotorBus(configs, interface="forge-test-can2", execute=True,
                      library=self.path) as bus:
            with self.assertRaisesRegex(MotorError, r"missing motor IDs: \[3\]"):
                bus.wait_ready(timeout=.15)
        with MotorBus(configs, interface="forge-test-can2", execute=True,
                      library=self.path, motor_slots=[0, 1, 3]) as bus:
            bus.wait_ready()
            self.assertEqual(self.fake.fake_controls(), 0)
            for target in (3, -3, 0):
                for _ in range(12):
                    for motor_id in (1, 2, 3):
                        bus.velocity(motor_id, target)
                    time.sleep(.02)
                self.assertAlmostEqual(bus.state(3).velocity_rpm, target, places=2)
            self.assertEqual(self.fake.fake_slot_controls(2), 0)
            self.assertEqual(self.fake.fake_slot_frames(2), 0)
            self.assertEqual(self.fake.fake_slot_frames(4), 0)
            self.assertGreater(self.fake.fake_slot_controls(3), 0)
            # Missing feedback must still latch; no watchdog extension.
            self.fake.fake_fault(2)
            for _ in range(30):
                if bus._backend.status():
                    break
                try:
                    for motor_id in (1, 2, 3):
                        bus.velocity(motor_id, 0)
                except MotorError:
                    break
                time.sleep(.02)
            self.assertEqual(bus._backend.status(), 3)
        self.assertGreater(self.fake.fake_clears(), 0)

    def test_four_motors_split_bus_requires_fourth_and_leaves_gap_empty(self):
        from motor_control.differential import DifferentialDrive
        self.bus.close()
        configs = [MotorConfig(i, -180, 180, 5, 2) for i in (1, 2, 3, 4)]
        with MotorBus(configs, interface='forge-test-can2', execute=True,
                      library=self.path, motor_slots=[0, 1, 3, 4]) as bus:
            with self.assertRaisesRegex(MotorError, r'missing motor IDs: \[4\]'):
                bus.wait_ready(timeout=.15)
            self.assertEqual(self.fake.fake_controls(), 0)
        drive = DifferentialDrive(max_velocity_rpm=5)
        with MotorBus(configs, interface='forge-test-four', execute=True,
                      library=self.path, motor_slots=[0, 1, 3, 4]) as bus:
            bus.wait_ready()
            self.assertEqual([m['slot'] for m in bus.snapshot()['motors']], [0, 1, 3, 4])
            for forward, yaw in ((.02, 0), (-.02, 0), (0, .07), (0, -.07), (0, 0)):
                targets = drive.mix(forward, yaw)
                for _ in range(12):
                    for i, rpm in zip((1, 2, 3, 4), targets): bus.velocity(i, rpm)
                    bus.check()
                    time.sleep(.02)
                for i, rpm in zip((1, 2, 3, 4), targets):
                    self.assertAlmostEqual(bus.state(i).velocity_rpm, rpm, places=2)
            self.assertEqual(self.fake.fake_slot_frames(2), 0)
            self.assertEqual(self.fake.fake_slot_frames(5), 0)
            self.assertGreater(self.fake.fake_slot_controls(4), 0)

    def test_invalid_slot_maps(self):
        self.bus.close()
        for slots in ([0], [0, 0], [0, 6], [0, -1], [0, True]):
            with self.subTest(slots=slots), self.assertRaises(ValueError):
                MotorBus(self.configs, simulate=True, motor_slots=slots)
        from motors import _Config
        array = (_Config * 2)(*(_Config(**vars(c)) for c in self.configs))
        opener = self.fake.encos_driver_open_mapped
        opener.argtypes = [ctypes.c_char_p, ctypes.POINTER(_Config), ctypes.c_size_t,
                           ctypes.POINTER(ctypes.c_uint8)]
        opener.restype = ctypes.c_void_p
        for slots in ((0, 0), (0, 6)):
            self.assertFalse(opener(b"forge-test", array, 2,
                                    (ctypes.c_uint8 * 2)(*slots)))

    def test_watchdog_runs_without_python_heartbeat(self):
        self.bus.velocity(1, 2)
        time.sleep(.35)
        self.assertEqual(self.bus._backend.status(), 1)
        self.assertGreater(self.fake.fake_zeros(), 0)
        with self.assertRaises(MotorError): self.bus.velocity(1, 2)

    def test_chassis_mapping_through_native_four_slot_bridge(self):
        from pathlib import Path
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/motor_control"))
        from motor_control.differential import DifferentialDrive

        self.bus.close()
        drive = DifferentialDrive(max_velocity_rpm=5)
        configs = [MotorConfig(i, -180, 180, 5, 1) for i in drive.motor_ids]
        with MotorBus(configs, interface="forge-test", execute=True, library=self.path) as bus:
            bus.wait_ready()
            for forward, yaw in ((0.01, 0), (0, 0.02), (0, -0.02), (0, 0)):
                targets = drive.mix(forward, yaw)
                for _ in range(12):
                    for motor_id, target in zip(drive.motor_ids, targets):
                        bus.velocity(motor_id, target)
                    time.sleep(.02)
                bus.check()
                for motor_id, target in zip(drive.motor_ids, targets):
                    self.assertAlmostEqual(bus.state(motor_id).velocity_rpm, target, delta=.11)

    def test_renewing_one_does_not_renew_other(self):
        self.bus.velocity(2, 1)
        for _ in range(4):
            self.bus.velocity(1, 1)
            time.sleep(.06)
        time.sleep(.06)
        self.assertEqual(self.bus._backend.status(), 1)

    def test_transport_failure_latches(self):
        self.bus.velocity(1, 1)
        self.fake.fake_fault(1)
        time.sleep(.04)
        self.assertEqual(self.bus._backend.status(), 2)
        self.fake.fake_fault(0)
        with self.assertRaises(MotorError): self.bus.velocity(1, 1)

    def test_missing_feedback_latches(self):
        self.bus.velocity(1, 1)
        self.fake.fake_fault(2)
        for _ in range(4):
            self.bus.velocity(1, 1)
            time.sleep(.06)
        time.sleep(.06)
        self.assertEqual(self.bus._backend.status(), 3)

    def test_idle_requery_after_clear_and_reject_frozen_position(self):
        # Unchanged stationary positions remain usable through successive clearing cycles.
        start = self.bus.snapshot()
        frames = self.fake.fake_slot_frames(1)
        time.sleep(.2)
        latest = self.bus.snapshot()
        queries = self.fake.fake_slot_frames(1) - frames
        ticks = latest['exchanges'] - start['exchanges']
        self.assertGreater(queries, 1)
        self.assertLessEqual(abs(2 * queries - ticks), 3)
        self.assertGreater(latest['motors'][1]['position_observed_s'],
                           start['motors'][1]['position_observed_s'])

        self.fake.fake_retain_reply(1, 0)
        time.sleep(.08)
        stamp = self.bus.snapshot()['motors'][1]['position_observed_s']
        time.sleep(.26)
        sample = self.bus.snapshot()
        self.assertEqual(sample['motors'][1]['position_observed_s'], stamp)
        self.assertGreater(sample['motors'][0]['position_observed_s'], stamp)
        with self.assertRaisesRegex(MotorError, r'missing motor IDs: \[2\]'):
            self.bus.wait_ready(timeout=.03)
        with self.assertRaises(MotorError):
            self.bus.velocity(2, 0)
        self.assertEqual(self.fake.fake_controls(), 0)
        self.fake.fake_retain_reply(-1, 0)
        self.bus.wait_ready()
        self.assertEqual(self.fake.fake_controls(), 0)

    def check_retained_control_feedback(self, both_types):
        for _ in range(6):
            self.bus.velocity(1, 0)
            self.bus.position(2, 0)
            time.sleep(.02)
        self.fake.fake_retain_reply(1, both_types)
        time.sleep(.04)
        frozen = self.bus.snapshot()
        deadline = time.monotonic() + .6
        while time.monotonic() < deadline:
            try:
                self.bus.velocity(1, 0)
                self.bus.position(2, 0)
            except MotorError:
                break
            time.sleep(.01)
        sample = self.bus.snapshot()
        self.assertEqual(sample['fault'], 3)
        self.assertGreater(sample['motors'][0]['electrical_observed_s'],
                           frozen['motors'][0]['electrical_observed_s'])
        for field in ('position_observed_s', 'velocity_observed_s', 'electrical_observed_s'):
            self.assertEqual(sample['motors'][1][field], frozen['motors'][1][field])
        self.assertEqual(sample['failed_exchanges'], 0)
        self.assertFalse(sample['can_freshness_verified'])
        self.fake.fake_retain_reply(-1, 0)
        with self.assertRaises(MotorError):
            self.bus.velocity(1, 0)

    def test_retained_control_reply_latches_with_other_motor_healthy(self):
        self.check_retained_control_feedback(0)

    def test_reordered_retained_ack_pair_cannot_renew_feedback(self):
        self.check_retained_control_feedback(1)

    def test_repeated_type_with_motor_error_trips_before_timeout(self):
        self.bus.velocity(1, 0)
        time.sleep(.06)
        self.fake.fake_retain_reply(0, 0)
        time.sleep(.04)
        self.fake.fake_fault(3)
        deadline = time.monotonic() + .1
        while not self.bus._backend.status() and time.monotonic() < deadline:
            time.sleep(.005)
        self.assertEqual(self.bus._backend.status(), 3)
        self.assertEqual(self.bus.state(1).error, 1)

    def test_even_cycle_sampling_keeps_both_stationary_control_fields_current(self):
        self.fake.fake_every_other_reply(1)
        stamps = {'position_observed_s': set(), 'velocity_observed_s': set()}
        for _ in range(35):
            self.bus.velocity(1, 0)
            time.sleep(.015)
            row = self.bus.snapshot()['motors'][0]
            for field in stamps:
                if row[field] is not None:
                    stamps[field].add(row[field])
        self.bus.check()
        for values in stamps.values():
            self.assertGreater(len(values), 5)

    def test_motor_fault_stops_all(self):
        self.bus.velocity(1, 1); self.bus.velocity(2, -1)
        self.fake.fake_fault(3)
        time.sleep(.05)
        self.assertEqual(self.bus._backend.status(), 3)
        self.assertGreater(self.fake.fake_zeros(), 0)

    def test_close_sends_zero_then_clears_and_releases(self):
        self.bus.velocity(1, 1)
        self.bus.close()
        self.assertGreater(self.fake.fake_zeros(), 0)
        self.assertGreaterEqual(self.fake.fake_clears(), 5)
        with MotorBus(self.configs, interface="forge-test", execute=True, library=self.path) as next_bus:
            next_bus.wait_ready()


if __name__ == "__main__": unittest.main()
