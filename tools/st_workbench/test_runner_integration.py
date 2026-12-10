"""Explicit native-runner integration tests; set PLCOPEN_ST_WORKBENCH_RUNNER to its path."""

import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


RUNNER = os.environ.get("PLCOPEN_ST_WORKBENCH_RUNNER")
COUNTER = """PROGRAM Main
VAR Count : DINT; Twice : DINT; END_VAR
Count := Count + 1;
Twice := Count * 2;
END_PROGRAM
"""
MOVE = """PROGRAM Main
VAR
  G : GROUP_REF;
  Move : MC_MoveLinearAbsolute;
  Target : MC_GROUP_POSITION;
  Done : BOOL;
  Failed : BOOL;
END_VAR
Target.size := ULINT#3;
Target.value[0] := 3.0;
Target.value[1] := 2.0;
Target.value[2] := {target_z};
Move(AxesGroup := G, Execute := TRUE, Position := Target,
     Velocity := 0.25, Acceleration := 0.2, Deceleration := 0.2, Jerk := 0.2,
     CoordSystem := MC_COORD_SYSTEM#acs, BufferMode := MC_BUFFER_MODE#aborting);
Done := Move.Done;
Failed := Move.Error;
END_PROGRAM
"""


@unittest.skipUnless(RUNNER, "explicit integration test: set PLCOPEN_ST_WORKBENCH_RUNNER")
class RunnerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runner = Path(RUNNER).resolve(strict=True)

    def session(self, source, *commands):
        with tempfile.TemporaryDirectory(prefix="plcopen-st-test-") as tmp:
            program = Path(tmp, "program.st")
            program.write_text(source, encoding="utf-8")
            result = subprocess.run(
                [str(self.runner), str(program)], cwd=tmp, text=True,
                input="\n".join([*commands, "quit", ""]), capture_output=True,
                encoding="utf-8", timeout=15, check=False,
            )
        reports = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertGreaterEqual(len(reports), 1 + len(commands),
                                f"runner exit={result.returncode}, last reply={reports[-1:]}, stderr={result.stderr}")
        return reports[:1 + len(commands)]

    @staticmethod
    def watches(report):
        return {name.lower(): value for name, value in report["watch"].items()}

    def test_editing_program_changes_coordinates_and_cycle_steps_reproduce_run(self):
        for z in (0.0, 4.0):
            with self.subTest(z=z):
                source = MOVE.format(target_z=z)
                initial, run = self.session(source, "scan 64")
                self.assertTrue(initial["ok"], initial)
                self.assertEqual(initial["xyz"], [0, 0, 0])
                self.assertTrue(run["ok"], run)
                self.assertEqual(run["tick"], 64)
                watch = self.watches(run)
                self.assertTrue(watch["done"])
                self.assertFalse(watch["failed"])
                for actual, target in zip(run["xyz"], [3, 2, z], strict=True):
                    self.assertAlmostEqual(actual, target, places=8)
                rows = run["samples"]
                self.assertEqual([r[0] for r in rows], list(range(1, 65)))
                self.assertTrue(any(0.0 < row[1] < 3.0 for row in rows))
                self.assertEqual(rows[-1][1:], run["xyz"])
                single = self.session(source, *(["scan 1"] * 64))[1:]
                self.assertEqual([r for s in single for r in s["samples"]], rows)

    def test_breakpoint_step_and_resume_do_not_publish_a_partial_motion_cycle(self):
        _, armed, stopped, stepped, again, cleared, resumed = self.session(
            COUNTER, "break 3", "scan 4", "step", "scan 4", "break 0", "scan 1",
        )
        self.assertTrue(armed["ok"], armed)
        self.assertEqual((stopped["state"], stopped["line"], stopped["tick"]), ("paused", 3, 0))
        self.assertEqual(stopped["samples"], [])
        self.assertEqual((stepped["state"], stepped["line"], stepped["tick"]), ("paused", 4, 0))
        self.assertEqual(stepped["samples"], [])
        self.assertEqual(self.watches(stepped), {"count": 1, "twice": 0})
        self.assertEqual((again["state"], again["line"], again["tick"]), ("paused", 3, 1))
        self.assertEqual(self.watches(again)["twice"], 2)
        self.assertTrue(cleared["ok"], cleared)
        self.assertEqual(resumed["tick"], 2)
        self.assertEqual(self.watches(resumed)["count"], 2)

    def test_compile_error_refers_to_the_edited_source(self):
        report, = self.session(COUNTER.replace("Count := Count + 1;", "Missing := 1;"))
        self.assertFalse(report["ok"])
        self.assertTrue(any(d["line"] == 3 and d["column"] >= 1 and d["message"]
                            for d in report["diagnostics"]), report)

    def test_watch_only_shows_source_program_scalar_declarations(self):
        source = """FUNCTION Twice : DINT
VAR_INPUT X : DINT; END_VAR
Twice := X * 2;
END_FUNCTION
PROGRAM Main
VAR
  l2bResult : DINT; Positive : BOOL; Fraction : LREAL;
  Label : STRING[8]; Point : MC_GROUP_POSITION;
END_VAR
l2bResult := Twice(6);
Positive := l2bResult > 0;
Fraction := 1.25;
END_PROGRAM"""
        initial, run = self.session(source, "scan 1")
        self.assertTrue(initial["ok"], initial)
        watch = self.watches(run)
        self.assertEqual(watch, {"l2bresult": 12, "positive": True, "fraction": 1.25})
        self.assertIs(watch["positive"], True)

    def test_invalid_batch_and_breakpoint_leave_the_program_usable(self):
        _, empty, too_many, bad_line, good = self.session(
            COUNTER, "scan 0", "scan 65", "break 999", "scan 1",
        )
        for report in (empty, too_many, bad_line):
            self.assertFalse(report["ok"], report)
        self.assertTrue(good["ok"], good)
        self.assertEqual(good["tick"], 1)

    def test_runtime_fault_and_watchdog_stop_before_committing_the_scan(self):
        for statement, error in (("Count := 1 / Twice;", "division_by_zero"),
                                 ("WHILE TRUE DO Count := Count + 1; END_WHILE;", "budget_exceeded")):
            with self.subTest(statement=statement):
                source = COUNTER.replace("Count := Count + 1;", statement)
                initial, failed = self.session(source, "scan 64")
                self.assertTrue(initial["ok"], initial)
                self.assertEqual(failed["state"], "fault", failed)
                self.assertEqual(failed["tick"], 0)
                self.assertTrue(any(d["line"] == 3 and error in d["message"]
                                    for d in failed["diagnostics"]), failed)


if __name__ == "__main__":
    if not RUNNER:
        raise SystemExit("Set PLCOPEN_ST_WORKBENCH_RUNNER to the native runner executable.")
    unittest.main()
