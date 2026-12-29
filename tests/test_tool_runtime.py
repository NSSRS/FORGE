"""Selection bootstrap and restart contracts without model owners or hardware."""
import source_paths
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from controls.tools import runtime
from controls.tools import standby as tool_standby


class ToolRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.environment = patch.dict(os.environ)
        self.environment.start()
        self.addCleanup(self.environment.stop)
        for key in ("FORGE_WELDING_GUN", "FORGE_GUN_SESSION_OPTIONS",
                    "FORGE_MODEL_DIR", "FORGE_TOOL_MANAGED_CONTEXT"):
            os.environ.pop(key, None)

    def test_default_air_and_water_overrides_preserve_common_arguments(self):
        argv = ["--simulate", "--arm", "--profile", "weld"]
        self.assertEqual(runtime.split_selection(argv), ("apg35f_air", argv, False))
        self.assertEqual(runtime.split_selection(["--gun", "apw503_water", *argv]),
                         ("apw503_water", argv, True))
        os.environ["FORGE_WELDING_GUN"] = "apw503_water"
        self.assertEqual(runtime.split_selection(argv), ("apw503_water", argv, False))
        self.assertEqual(runtime.split_selection(["--gun=apg35f_air", *argv]),
                         ("apg35f_air", argv, True))

    def test_air_response_rejected_before_model_or_owner_imports(self):
        with patch.object(runtime, "configure") as configure, \
             patch.object(runtime.importlib, "import_module") as imports:
            result = runtime.main(["--execute", "--arm",
                                   "--weld-response-profile", "water-v7.json"])
        self.assertEqual(result, 2)
        configure.assert_not_called()
        imports.assert_not_called()

    def test_mirror_uses_selected_geometry_without_injecting_motion_options(self):
        for args, expected in (([], "apg35f_air"), (["--gun", "apw503_water"], "apw503_water")):
            module = SimpleNamespace(main=lambda: sys.argv[1:])
            with self.subTest(gun=expected), patch.object(runtime, "configure") as configure, \
                    patch.object(runtime.importlib, "import_module", return_value=module):
                self.assertEqual(runtime.mirror_main([*args, "--simulate"]), ["--simulate"])
                configure.assert_called_once_with(expected, explicit=bool(args))

    def test_context_is_set_before_control_module_import(self):
        events = []
        module = SimpleNamespace(main=lambda argv: events.append(("main", argv)) or 0)
        with patch.object(runtime, "configure", side_effect=lambda *a, **k: events.append(("configure", a[0]))), \
             patch.object(runtime.importlib, "import_module", side_effect=lambda name: events.append(("import", name)) or module):
            runtime._run_selected("controls.hardware.weld_app", ["--simulate"])
        self.assertEqual(events[0], ("configure", "apg35f_air"))
        self.assertEqual([e[0] for e in events], ["configure", "import", "main"])
        self.assertIn("--output", events[-1][1])
        self.assertIn("--initial-pose", events[-1][1])
        self.assertIn("apg35f_air", events[-1][1][-1])
        self.assertNotIn("--execute", events[-1][1])

    def test_abbreviated_air_response_rejected_before_model_or_owner_imports(self):
        for option in ("--weld-response", "--weld-response=water-v7.json"):
            with self.subTest(option=option), \
                 patch.object(runtime, "configure") as configure, \
                 patch.object(runtime.importlib, "import_module") as imports:
                argv = ["--gun", "apg35f_air", "--execute", option]
                if "=" not in option:
                    argv.append("water-v7.json")
                self.assertEqual(runtime.main(argv), 2)
                configure.assert_not_called()
                imports.assert_not_called()

    def test_abbreviated_session_options_stay_with_their_gun(self):
        water = ["--gun", "apw503_water", "--simulate", "--weld-response=water.json",
                 "--sol", "water-solution.json", "--initial", "water-pose.json",
                 "--out", "previous.json"]
        air = runtime.arguments_for_switch(water, "apg35f_air")
        self.assertEqual(air, ["--gun", "apg35f_air", "--simulate"])
        restored = runtime.arguments_for_switch(air, "apw503_water")
        for value in ("water.json", "water-solution.json", "water-pose.json"):
            self.assertIn(value, restored)
        calls = []
        module = SimpleNamespace(main=lambda argv: calls.append(argv) or 0)
        with patch.object(runtime, "configure"), \
             patch.object(runtime.importlib, "import_module", return_value=module):
            runtime._run_selected("controls.hardware.weld_app",
                ["--gun", "apg35f_air", "--simulate", "--initial=air-pose.json",
                 "--out", "air-session.json"])
        self.assertEqual(calls, [["--simulate", "--initial=air-pose.json",
                                 "--out", "air-session.json"]])

    def test_legacy_explicit_model_override_is_preserved_without_selection(self):
        os.environ["FORGE_MODEL_DIR"] = "/legacy/custom-model"
        self.assertEqual(runtime.split_selection([]), ("apw503_water", [], False))
        with patch.dict(sys.modules, {"simulation.paths": None}), \
             patch.object(runtime, "materialize_model") as materialize:
            path = runtime.configure("apw503_water", explicit=False)
        self.assertEqual(path, Path("/legacy/custom-model").resolve())
        materialize.assert_not_called()

    def test_no_in_place_switch_after_model_import(self):
        with patch.dict(sys.modules, {"simulation.paths": SimpleNamespace(MODEL_DIR=Path("/old"))}), \
             patch.object(runtime, "materialize_model", return_value=Path("/new")):
            with self.assertRaisesRegex(RuntimeError, "fresh control session"):
                runtime.configure("apg35f_air")
        self.assertNotIn("FORGE_WELDING_GUN", os.environ)

    def test_switch_remembers_water_tuning_without_reusing_it_for_air(self):
        water = ["--gun", "apw503_water", "--execute", "--arm", "--supported",
                 "--weld-response-profile", "water-v7.json", "--solution=water-solution.json",
                 "--initial-pose", "water-standby.json",
                 "--output", "previous-session.json"]
        air = runtime.arguments_for_switch(water, "apg35f_air")
        self.assertNotIn("--weld-response-profile", air)
        self.assertNotIn("water-v7.json", air)
        self.assertFalse(any(a.startswith("--solution") for a in air))
        self.assertNotIn("--output", air)
        self.assertNotIn("water-standby.json", air)
        restored = runtime.arguments_for_switch(air, "apw503_water")
        self.assertIn("water-v7.json", restored)
        self.assertIn("water-solution.json", restored)
        self.assertIn("water-standby.json", restored)
        self.assertIn("--execute", restored)
        self.assertIn("--supported", restored)

    def test_air_explicit_standby_override_is_preserved(self):
        calls = []
        module = SimpleNamespace(main=lambda argv: calls.append(argv) or 0)
        with patch.object(runtime, "configure"), \
             patch.object(runtime.importlib, "import_module", return_value=module):
            runtime._run_selected("controls.hardware.weld_app",
                ["--gun", "apg35f_air", "--simulate", "--initial-pose", "reviewed-air.json"])
        self.assertEqual(calls[0].count("--initial-pose"), 1)
        self.assertEqual(calls[0][calls[0].index("--initial-pose") + 1], "reviewed-air.json")

    def test_mounted_report_and_case_follow_air_through_round_trip(self):
        from controls.tools.mounted_session import configure_runtime, ENVIRONMENT
        for report_args in (
            ["--mounted-recovery-report", "air-study.json", "--mount-case", "tilt_150_head_up"],
            ["--mounted-recovery-report=air-study.json", "--mount-case=tilt_150_head_up"],
        ):
            with self.subTest(report_args=report_args):
                os.environ.pop("FORGE_GUN_SESSION_OPTIONS", None)
                air = ["--gun", "apg35f_air", "--simulate", "--arm", "--chassis", *report_args]
                water = runtime.arguments_for_switch(air, "apw503_water")
                self.assertEqual(water, ["--gun", "apw503_water", "--simulate", "--arm", "--chassis"])
                os.environ[ENVIRONMENT] = "stale air context"
                self.assertIsNone(configure_runtime("apw503_water", water))
                self.assertNotIn(ENVIRONMENT, os.environ)
                restored = runtime.arguments_for_switch(water, "apg35f_air")
                self.assertIn("air-study.json", restored)
                self.assertIn("tilt_150_head_up", restored)
                self.assertEqual(restored.count("--mounted-recovery-report"), 1)

    def test_air_default_standby_uses_selected_operator_mapping(self):
        for mapping_args in (["--mapping", "operator-mapping.json"],
                             ["--mapping=operator-mapping.json"]):
            calls = []
            module = SimpleNamespace(main=lambda argv: calls.append(argv) or 0)
            with self.subTest(mapping_args=mapping_args), \
                 patch.object(runtime, "configure"), \
                 patch.object(runtime.importlib, "import_module", return_value=module), \
                 patch.object(tool_standby, "initial_pose_for_mapping",
                       return_value=Path("derived-air.json")) as standby:
                runtime._run_selected("controls.hardware.weld_app",
                    ["--gun", "apg35f_air", "--simulate", *mapping_args])
                standby.assert_called_once_with("operator-mapping.json")
                self.assertIn("derived-air.json", calls[0])
        with patch.object(runtime, "configure"), \
             patch.object(runtime.importlib, "import_module", return_value=module), \
             patch.object(tool_standby, "initial_pose_for_mapping") as standby:
            runtime._run_selected("controls.hardware.weld_app",
                ["--gun", "apg35f_air", "--simulate", "--mapping", "operator-mapping.json",
                 "--initial-pose", "explicit-air.json"])
            standby.assert_not_called()

    def test_demo_start_and_recorded_start_stay_with_their_gun(self):
        for start in (["--demo-initial"], ["--start-report", "water-start.json"]):
            with self.subTest(start=start):
                os.environ.pop("FORGE_GUN_SESSION_OPTIONS", None)
                water = ["--gun", "apw503_water", "--simulate", *start]
                air = runtime.arguments_for_switch(water, "apg35f_air")
                self.assertNotIn(start[0], air)
                restored = runtime.arguments_for_switch(air, "apw503_water")
                for token in start:
                    self.assertIn(token, restored)

    def test_water_standby_default_is_not_replaced(self):
        calls = []
        module = SimpleNamespace(main=lambda argv: calls.append(argv) or 0)
        with patch.object(runtime, "configure"), \
             patch.object(runtime.importlib, "import_module", return_value=module):
            runtime._run_selected("controls.hardware.weld_app", ["--gun", "apw503_water", "--simulate"])
        self.assertEqual(calls[0][0], "--simulate")
        self.assertNotIn("--initial-pose", calls[0])
        self.assertIn("/forge/main3/apw503_water/", calls[0][calls[0].index("--output") + 1])

    def test_failed_cleanup_never_restarts(self):
        with patch.object(runtime, "_run_selected", return_value=2), \
             patch("controls.tools.selection.consume_pending_tool", return_value="apg35f_air"), \
             patch.object(runtime.os, "execv") as execute:
            self.assertEqual(runtime.main(["--simulate"]), 2)
        execute.assert_not_called()

    def test_headless_audit_does_not_import_qt_selection(self):
        with patch.object(runtime, "_run_selected", return_value=0), \
             patch.dict(sys.modules, {"controls.tools.selection": None}), \
             patch.object(runtime.importlib, "import_module") as imports:
            self.assertEqual(runtime.main(["--audit"]), 0)
        imports.assert_not_called()

    def test_help_never_reads_mapping_or_creates_standby(self):
        calls = []
        module = SimpleNamespace(main=lambda argv: calls.append(argv) or 0)
        argv = ["--mapping", "/missing/operator-mapping.json", "--help"]
        with patch.object(runtime, "configure") as configure, \
             patch.object(runtime.importlib, "import_module", return_value=module), \
             patch.object(tool_standby, "initial_pose_for_mapping") as standby:
            self.assertEqual(runtime._run_selected("controls.hardware.weld_app",
                             ["--gun", "apg35f_air", *argv]), 0)
            configure.assert_not_called()
            standby.assert_not_called()
        self.assertEqual(calls, [argv])

    def test_successful_restart_occurs_after_completed_main(self):
        events = []
        with patch.object(runtime, "_run_selected", side_effect=lambda *a: events.append("closed") or 0), \
             patch("controls.tools.selection.consume_pending_tool", return_value="apg35f_air"), \
             patch.object(runtime.os, "execv", side_effect=lambda *a: events.append("restart")) as execute, \
             patch.object(sys, "argv", ["scripts/control_weld.py"]):
            self.assertEqual(runtime.main(["--gun", "apw503_water", "--simulate"]), 0)
        self.assertEqual(events, ["closed", "restart"])
        self.assertEqual(execute.call_args.args[1][-3:], ["--gun", "apg35f_air", "--simulate"])


if __name__ == "__main__":
    unittest.main()
