"""Combined wall + simulated-welder workflow, using existing fake motor owners."""
import source_paths
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_weld_panel import weld_app, QtWidgets, QtTest, QtCore


class UnifiedMainPanelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

    def setUp(self):
        from test_weld_panel import WeldPanelTests, ROOT
        original = weld_app.make_window
        def unified_window(args, *rest):
            args.motion_mode = "wall"
            args.welder = "simulated"
            args.chassis_profile = ROOT/'src/bringup/config/chassis_wall_test.yaml'
            return original(args, *rest)
        with patch.object(weld_app, "make_window", side_effect=unified_window):
            WeldPanelTests.setUp(self)
        self.c = self.window.worker.controller
        self.cell = self.window.worker.welder
        self.wall = self.window.worker.wall
        QtTest.QTest.qWait(30)
        self.set_foreground(True)
        self.wait(lambda: self.window.worker.motion_allowed())

    def tearDown(self):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.tearDown(self)

    def wait(self, predicate, seconds=4):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.wait(self, predicate, seconds)

    def set_foreground(self, active):
        from test_weld_panel import WeldPanelTests
        WeldPanelTests.set_foreground(self, active)

    def connect(self):
        self.window.worker.send('welder_connect')
        self.wait(lambda:self.cell.snapshot()['state']=='disarmed')

    def ready(self):
        from test_weld_panel import WeldPanelTests
        self.window.worker.send('wall_stage','combined')
        self.wait(lambda:self.c.arm_on and self.c.chassis_on)
        self.window.worker.send('calculate')
        self.wait(lambda:self.executor.future is not None)
        WeldPanelTests.finish_arm_plan(self)
        self.window.worker.send('initial')
        self.wait(lambda:self.c.state=='ready')

    def arm(self):
        self.window.worker.send('welder_arm')
        self.wait(lambda:self.cell.snapshot()['state']=='ready')

    def start(self):
        self.connect();self.ready();self.arm()
        self.window.worker.send('weld')
        self.wait(lambda:self.c.state=='welding')
        self.wait(lambda:self.c.chassis.last_feed>0)

    def test_one_application_has_wall_and_welder_tabs_disarmed(self):
        self.assertIn('MAIN 3.0',self.window.windowTitle())
        titles=[self.window.tabs.tabText(i) for i in range(self.window.tabs.count())]
        self.assertIn('Wall motion',titles)
        self.assertIn('Welding simulator',titles)
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.cell.snapshot()['armed'])
        self.assertEqual(self.c.chassis.last_feed,0)

    def test_arc_confirmation_starts_arm_and_auto_chassis_together(self):
        self.connect();self.ready();self.arm()
        self.assertEqual(self.c.chassis.last_feed,0)
        self.window.worker.send('weld')
        self.wait(lambda:self.cell.snapshot()['state']=='starting')
        self.assertEqual(self.c.state,'ready')
        self.assertEqual(self.c.chassis.last_feed,0)
        self.wait(lambda:self.c.state=='welding' and self.c.chassis.last_feed>0)
        self.assertEqual(self.wall.source,'auto')
        self.assertEqual(self.cell.snapshot()['desired'][0],3)

    def test_manual_override_keeps_weave_and_release_does_not_resume_feed(self):
        self.start()
        QtTest.QTest.keyPress(self.window.wall_panel.table,QtCore.Qt.Key_W)
        self.wait(lambda:self.wall.source=='wasd')
        self.assertEqual(self.c.state,'welding')
        self.assertTrue(self.cell.snapshot()['motion_permitted'])
        QtTest.QTest.keyRelease(self.window.wall_panel.table,QtCore.Qt.Key_W)
        self.wait(lambda:self.c.chassis.last_feed==0)
        self.assertEqual(self.wall.source,'wasd')
        self.window.worker.send('wall_resume')
        self.wait(lambda:self.wall.source=='auto' and self.c.chassis.last_feed>0)

    def test_arc_loss_invalidates_held_keys_and_reset_never_resumes(self):
        self.start()
        QtTest.QTest.keyPress(self.window.wall_panel.table,QtCore.Qt.Key_W)
        self.wait(lambda:self.wall.source=='wasd')
        self.window.worker.send('welder_inject','arc')
        self.wait(lambda:self.c.state=='paused' and self.c.chassis.last_feed==0)
        self.assertFalse(self.wall.intent.read()[1])
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.window.worker.send('welder_inject',None)
        self.window.worker.send('welder_connect')
        self.wait(lambda:self.cell.snapshot()['state']=='disarmed')
        QtTest.QTest.qWait(150)
        self.assertEqual(self.c.chassis.last_feed,0)
        self.assertNotEqual(self.c.state,'welding')

    def test_stage_change_cancels_pending_arc_start(self):
        self.connect();self.ready();self.arm()
        self.window.worker.send('weld')
        self.wait(lambda:self.cell.snapshot()['state']=='starting')
        self.window.worker.send('wall_stage','crawl')
        self.wait(lambda:self.wall.stage=='crawl')
        QtTest.QTest.qWait(180)
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.assertNotEqual(self.c.state,'welding')
        self.assertEqual(self.c.chassis.last_feed,0)

    def test_services_blocked_while_crawling_and_hold_clears_welding(self):
        self.connect()
        self.window.worker.send('wall_stage','crawl')
        self.wait(lambda:self.wall.stage=='crawl')
        self.window.worker.send('wall_crawl')
        self.wait(lambda:self.c.chassis.last_feed>0)
        self.window.worker.send('welder_service','wire_forward')
        self.wait(lambda:'Blocked' in self.c.message)
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.window.worker.send('wall_hold')
        self.wait(lambda:self.c.chassis.last_feed==0)
        self.wait(lambda:self.cell.snapshot()['motion_allowed'])
        self.window.worker.send('welder_service','wire_forward')
        self.wait(lambda:self.cell.snapshot()['service']=='wire_forward')
        self.window.worker.send('welder_release')
        self.wait(lambda:self.cell.snapshot()['service'] is None)

    def test_pause_and_estop_clear_both_subsystems(self):
        self.start()
        self.window.worker.send('pause')
        self.wait(lambda:self.c.state=='paused' and self.c.chassis.last_feed==0)
        self.assertTrue(self.c.arm_holding)
        self.assertEqual(self.cell.snapshot()['desired'][0],0)
        self.window.worker.send('estop')
        self.wait(lambda:self.c.estopped)
        self.assertTrue(self.cell.snapshot()['estopped'])
        self.window.worker.send('reset')
        self.wait(lambda:not self.c.estopped)
        self.assertFalse(self.c.arm_on or self.c.chassis_on or self.c.arm.enabled)
        self.assertIsNone(self.c.plan)


class MainOptionsTests(unittest.TestCase):
    def options(self,*args):
        from controls.hardware.main_options import parse_main_options
        return parse_main_options(list(args),Path(__file__).resolve().parents[1])

    def test_primary_defaults_include_both_workflows(self):
        args=self.options()
        self.assertEqual((args.motion_mode,args.welder),('wall','simulated'))
        self.assertEqual(args.chassis_profile.name,'chassis_wall_test.yaml')
        self.assertFalse(args.execute)
        self.assertEqual(args.max_speed_deg_s,100)
        self.assertEqual(args.prep_seconds,10)

    def test_standard_motion_uses_same_required_recovery_preset(self):
        args=self.options('--motion-mode','standard','--profile','weld','--welder','off')
        self.assertEqual((args.max_speed_deg_s,args.prep_seconds),(100,10))
        self.assertEqual(args.chassis_profile.name,'chassis_four_motor_bench.yaml')

    def test_hardware_rejects_simulated_welder_and_keeps_explicit_gates(self):
        for argv in (['--execute'],['--execute','--arm'],
                     ['--execute','--arm','--supported','--welder','simulated']):
            with self.subTest(argv=argv),self.assertRaises(SystemExit):self.options(*argv)
        args=self.options('--execute','--arm','--supported')
        self.assertEqual(args.welder,'off')

    def test_archived_main2_flag_cannot_override_simulation_guard(self):
        args=self.options('--main-2','--welder','off')
        self.assertEqual(args.welder,'simulated')
        with self.assertRaises(SystemExit):self.options('--main-2','--execute','--arm','--supported')


if __name__=='__main__':unittest.main()
