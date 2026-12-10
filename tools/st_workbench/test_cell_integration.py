"""Explicit native integration test for the virtual gantry and ST process image."""

import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import unittest


RUNNER = os.environ.get("PLCOPEN_ST_WORKBENCH_RUNNER")
SOURCE = Path(__file__).with_name("demo_sample.st")
START, STOP, PART, CLOSED, OPENED, RESET = (1 << bit for bit in range(6))
CLAMP, CONTOUR, DONE, HELD, CLAMP_TIMEOUT, CLAMP_FEEDBACK = (1 << bit for bit in range(6))
MACHINE_DEFAULT = "setup 114 78 32 82 54 9 105 37"
OUT_OF_RANGE = 2  # plcopen::core::rt::ErrorCode::out_of_range


@unittest.skipUnless(RUNNER, "set PLCOPEN_ST_WORKBENCH_RUNNER to the native runner")
class RunnerTestCase(unittest.TestCase):
    def program_path(self):
        return SOURCE

    def setUp(self):
        self.runner = subprocess.Popen(
            [str(Path(RUNNER).resolve()), str(self.program_path())], stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, encoding="utf-8")
        self.addCleanup(self.close_runner)
        self.ready = self.read()

    def close_runner(self):
        if self.runner.poll() is None:
            self.runner.kill()
        self.runner.communicate(timeout=5)

    def read(self):
        line = self.runner.stdout.readline()
        self.assertTrue(line, "native runner closed its output")
        return json.loads(line)

    def send(self, command, ok=True):
        self.runner.stdin.write(command + "\n")
        self.runner.stdin.flush()
        result = self.read()
        self.assertEqual(result["ok"], ok, result.get("diagnostics"))
        return result

    def until(self, predicate, history=None):
        for _ in range(128):
            result = self.send("scan 12")
            if history is not None:
                history.extend(result["ioSamples"])
            if predicate(result):
                return result
        self.fail("virtual cell did not reach the expected condition")


class CellIntegrationTest(RunnerTestCase):
    def test_clamp_output_is_published_only_after_the_scan_finishes(self):
        self.assertTrue(self.ready["ok"], self.ready)
        line = next(number for number, text in enumerate(SOURCE.read_text(encoding="utf-8").splitlines(), 1)
                    if text.lstrip().startswith("ClampCmd :="))
        self.send("io load")
        self.send("io start")
        self.send(f"break {line}")
        paused = self.send("scan 1")
        self.assertEqual((paused["state"], paused["line"], paused["tick"]), ("paused", line, 0))
        stepped = self.send("step")
        self.assertTrue(stepped["watch"]["ClampCmd"])
        self.assertFalse(stepped["io"]["outputs"] & CLAMP)
        self.assertEqual(stepped["io"]["clamp"], 0)
        self.assertEqual(stepped["ioSamples"], [])
        self.send("break 0")
        committed = self.send("scan 1")
        self.assertEqual(committed["tick"], 1)
        self.assertTrue(committed["io"]["outputs"] & CLAMP)
        self.assertGreater(committed["io"]["clamp"], 0)

    def test_invalid_and_late_setup_leave_the_applied_machine_intact(self):
        self.send(MACHINE_DEFAULT)
        for invalid in (
            "setup 60 78 32 82 54 9 105",
            "setup 60 78 32 82 54 9 105 37 5",
            "setup 60 78 32 82 54 9 105 37.5",
            "setup 60 78 0 82 54 9 105 37",
            "setup 60 78 32 82 54 57 105 37",
        ):
            with self.subTest(invalid=invalid):
                response = self.send(invalid, ok=False)
                self.assertTrue(response["diagnostics"])
        self.send("io load")
        self.send("setup 60 78 32 82 54 9 105 37", ok=False)
        self.send("io start")
        first_scan = self.send("scan 1")
        self.assertTrue(first_scan["io"]["outputs"] & CLAMP)
        self.send("setup 60 78 32 82 54 9 105 37", ok=False)
        trace = first_scan["ioSamples"][:]
        done = self.until(lambda result: result["io"]["outputs"] & DONE, trace)
        self.assertEqual(done["xyz"], [22, 16, 18])
        self.assertFalse(done["watch"]["MotionError"])
        command_tick = next(tick for tick, _, output, _ in trace if output & CLAMP)
        closed_tick = next(tick for tick, input_, _, _ in trace if input_ & CLOSED)
        self.assertEqual(closed_tick - command_tick, 60)

    def test_a_wider_workpiece_changes_clamp_timing(self):
        self.send("setup 114 78 32 88 54 9 105 37")
        self.send("io load")
        self.send("io start")
        trace = []
        done = self.until(lambda result: result["io"]["outputs"] & DONE, trace)
        command_tick = next(tick for tick, _, output, _ in trace if output & CLAMP)
        closed_tick = next(tick for tick, input_, _, _ in trace if input_ & CLOSED)
        contour_tick = next(tick for tick, _, output, _ in trace if output & CONTOUR)
        self.assertEqual(closed_tick - command_tick, 35)
        self.assertLessEqual(closed_tick, contour_tick)
        self.assertFalse(any(row[2] & CLAMP_TIMEOUT for row in trace))
        self.assertEqual(done["xyz"], [22, 16, 18])

    def test_misaligned_fixture_times_out_before_any_motion(self):
        self.send("setup 114 78 32 82 54 9 105 100")
        self.send("io load")
        self.send("io start")
        trace = []
        fault = self.until(lambda result: result["io"]["outputs"] & CLAMP_TIMEOUT, trace)
        self.assertEqual(fault["xyz"], [0, 0, 0])
        self.assertEqual(fault["watch"]["AlarmCode"], 101)
        self.assertTrue(fault["io"]["outputs"] & CLAMP)
        self.assertTrue(fault["io"]["outputs"] & HELD)
        self.assertFalse(any(row[1] & CLOSED or row[2] & CONTOUR for row in trace))

    def test_short_x_travel_rejects_the_out_of_range_contour_target(self):
        self.check_limited_axis((60, 78, 32), rejected_segment=2, axis=0)

    def test_short_y_travel_rejects_the_out_of_range_contour_target(self):
        self.check_limited_axis((114, 40, 32), rejected_segment=3, axis=1)

    def test_short_z_travel_rejects_the_out_of_range_retract_target(self):
        self.check_limited_axis((114, 78, 12), rejected_segment=6, axis=2)

    def check_limited_axis(self, limits, *, rejected_segment, axis):
        travel = " ".join(map(str, limits))
        self.send(f"setup {travel} 82 54 9 105 37")
        self.send("io load")
        self.send("io start")
        trace = []
        for _ in range(128):
            response = self.send("scan 12")
            trace.extend(response["samples"])
            if response["watch"]["MotionError"]:
                break
        else:
            self.fail(f"segment {rejected_segment} exceeded machine travel {limits}")
        self.assertEqual(response["watch"]["ErrorID"], OUT_OF_RANGE)
        self.assertEqual(response["watch"]["Segment"], rejected_segment)
        self.assertFalse(response["io"]["outputs"] & DONE)
        self.assertTrue(any(row[axis + 1] > 0 for row in trace))
        for position in trace:
            self.assertTrue(all(-1e-10 <= value <= limit + 1e-10
                                for value, limit in zip(position[1:], limits, strict=True)))

    def test_clamp_timeout_latches_before_motion_and_needs_reset(self):
        self.send("io jam")
        self.send("io load")
        self.send("io start")
        trace = []
        fault = self.until(lambda r: r["io"]["outputs"] & CLAMP_TIMEOUT, trace)
        self.assertEqual(fault["xyz"], [0, 0, 0])
        self.assertFalse(any(row[1] & CLOSED or row[2] & CONTOUR for row in trace))
        self.assertTrue(fault["io"]["outputs"] & CLAMP)
        self.assertEqual(fault["watch"]["AlarmCode"], 101)
        self.send("io reset")
        denied = self.send("scan 12")
        self.assertTrue(denied["ioSamples"][0][1] & RESET)
        self.assertEqual(denied["watch"]["AlarmCode"], 101)
        self.send("io start")
        self.assertEqual(self.send("scan 64")["xyz"], [0, 0, 0])
        self.send("io clear")
        restored = self.until(lambda r: r["io"]["inputs"] & CLOSED)
        self.assertEqual(restored["watch"]["AlarmCode"], 101)
        self.send("io reset")
        reset = self.send("scan 12")
        self.assertEqual(reset["watch"]["AlarmCode"], 0)
        self.assertEqual(reset["xyz"], [0, 0, 0])
        self.send("io start")
        done = self.until(lambda r: r["io"]["outputs"] & DONE)
        self.assertEqual(done["xyz"], [22, 16, 18])

    def test_feedback_loss_stops_path_and_preserves_workpiece_until_reset(self):
        self.send("io load")
        self.send("io start")
        self.until(lambda r: r["io"]["outputs"] & CONTOUR and r["xyz"][0] > 35)
        self.send("io drop")
        trace = []
        stopped = self.until(lambda r: r["io"]["outputs"] & HELD, trace)
        self.assertEqual(stopped["watch"]["AlarmCode"], 102)
        self.assertTrue(stopped["io"]["outputs"] & CLAMP)
        self.assertEqual(stopped["io"]["clamp"], 1)
        detected = next(row for row in trace if not row[1] & CLOSED)
        self.assertTrue(detected[2] & CLAMP_FEEDBACK)
        self.assertFalse(detected[2] & CONTOUR)
        self.send("io unload", ok=False)
        self.send("io clear")
        self.send("io start")
        still = self.send("scan 64")
        self.assertEqual(still["xyz"], stopped["xyz"])
        self.assertEqual(still["watch"]["AlarmCode"], 102)
        self.send("io reset")
        cleared = self.send("scan 12")
        self.assertEqual(cleared["watch"]["AlarmCode"], 0)
        self.assertEqual(cleared["xyz"], stopped["xyz"])
        self.send("io start")
        done = self.until(lambda r: r["io"]["outputs"] & DONE)
        self.assertEqual(done["xyz"], [22, 16, 18])

    def test_full_cycle_and_stop_resume(self):
        self.assertTrue(self.ready["ok"], self.ready)
        self.assertIn("io", self.ready)
        self.send("io start")
        waiting = self.send("scan 64")
        self.assertEqual(waiting["xyz"], [0, 0, 0])
        self.assertTrue(waiting["ioSamples"][0][1] & START)
        self.assertFalse(any(row[1] & START for row in waiting["ioSamples"][1:]))
        self.assertFalse(any(row[2] & (CLAMP | CONTOUR) for row in waiting["ioSamples"]))
        self.send("io load")
        history = []

        def scan(until, batches=48):
            for _ in range(batches):
                result = self.send("scan 12")
                self.assertEqual(len(result["samples"]), len(result["ioSamples"]))
                for coord, io in zip(result["samples"], result["ioSamples"], strict=True):
                    self.assertEqual(coord[0], io[0])
                    history.append((coord, io))
                if until(result):
                    return result
            self.fail("cycle did not reach the requested position or signal")

        scan(lambda result: result["io"]["outputs"] & CONTOUR and result["xyz"][0] > 30)
        self.send("io unload", ok=False)
        self.send("io stop")
        stopped = scan(lambda result: result["io"]["outputs"] & HELD)
        self.assertTrue(stopped["io"]["outputs"] & CLAMP)
        settled = scan(lambda result: result["xyz"] == stopped["xyz"])
        still = self.send("scan 32")
        self.assertEqual(still["xyz"], settled["xyz"])
        self.assertTrue(still["io"]["outputs"] & HELD)
        self.send("io start")
        result = scan(lambda reply: reply["io"]["outputs"] & DONE, batches=120)
        self.assertEqual(result["xyz"], [22, 16, 18])
        self.assertFalse(result["io"]["outputs"] & (CLAMP | CONTOUR | HELD))
        self.assertTrue(result["io"]["inputs"] & OPENED)
        self.assertTrue(any(io[1] & STOP for _, io in history))

        def first_tick(test):
            return next(coord[0] for coord, io in history if test(coord, io))

        clamping = first_tick(lambda _, io: io[2] & CLAMP)
        closed = first_tick(lambda _, io: io[1] & CLOSED)
        motion = first_tick(lambda coord, _: any(coord[1:]))
        release = next(coord[0] for coord, io in history if coord[0] > motion and not io[2] & CLAMP)
        done = first_tick(lambda _, io: io[2] & DONE)
        self.assertLess(clamping, closed)
        self.assertLessEqual(closed, motion)
        self.assertLess(motion, release)
        self.assertLess(release, done)
        self.assertFalse(self.send("io unload")["io"]["partPresent"])
        self.assertTrue(self.send("io load")["io"]["partPresent"])
        self.send("io start")
        restarted = scan(lambda reply: reply["io"]["outputs"] & CLAMP)
        self.assertFalse(restarted["io"]["outputs"] & DONE)


class ModeledCellIntegrationTest(RunnerTestCase):
    PART_SENSOR = 1 << 6
    CLOSED_SENSOR = 1 << 7
    CLAMP_ACTUATOR = 1 << 6

    def program_path(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        program = Path(temporary.name, SOURCE.name)
        source = SOURCE.read_text(encoding="utf-8")
        for old, new in (
            ("%IX0.2", "%IX0.6"),
            ("%IX0.3", "%IX0.7"),
            ("%QX0.0", "%QX0.6"),
        ):
            source = source.replace(old, new)
        program.write_text(source, encoding="utf-8")
        return program

    @staticmethod
    def layout(**overrides):
        fields = dict(
            x_travel=114, y_travel=78, z_travel=32,
            width=88, depth=54, left=9, right=105, fixture_y=42,
            part_x=60, part_y=37, present_x=60, present_y=37,
            closed_x=6, closed_y=42, opened_x=108, opened_y=42,
            present_bit=6, closed_bit=7, opened_bit=4, clamp_bit=6,
        )
        fields.update(overrides)
        return "layout " + " ".join(map(str, fields.values()))

    def test_layout_routes_st_io_and_completes_cycle(self):
        configured = self.send(self.layout())
        self.assertTrue(configured["io"]["inputs"] & OPENED)
        self.assertFalse(configured["io"]["inputs"] & (self.PART_SENSOR | self.CLOSED_SENSOR))
        self.send("io load")
        self.send("io start")
        first = self.send("scan 1")
        self.assertTrue(first["watch"]["PartPresent"])
        self.assertTrue(first["io"]["inputs"] & self.PART_SENSOR)
        self.assertTrue(first["io"]["outputs"] & self.CLAMP_ACTUATOR)
        self.assertGreater(first["io"]["clamp"], 0)
        trace = first["ioSamples"][:]
        done = self.until(lambda result: result["io"]["outputs"] & DONE, trace)
        command_tick = next(row[0] for row in trace if row[2] & self.CLAMP_ACTUATOR)
        closed_tick = next(row[0] for row in trace if row[1] & self.CLOSED_SENSOR)
        # The shifted workpiece is seven units from the left jaw's open face.
        self.assertEqual(closed_tick - command_tick, 60)
        self.assertTrue(all(not (row[1] & (PART | CLOSED) or row[2] & CLAMP) for row in trace))
        self.assertTrue(all(row[4] for row in trace))
        self.assertEqual(done["xyz"], [22, 16, 18])
        self.assertFalse(done["io"]["outputs"] & (self.CLAMP_ACTUATOR | CLAMP_TIMEOUT))
        self.assertTrue(done["io"]["inputs"] & OPENED)

    def test_workpiece_out_of_sensor_range_keeps_stage_waiting(self):
        self.send(self.layout(part_y=90))
        self.send("io load")
        self.send("io start")
        waiting = self.send("scan 64")
        self.assertTrue(waiting["io"]["partPresent"])
        self.assertTrue(all(row[4] for row in waiting["ioSamples"]))
        self.assertFalse(waiting["watch"]["PartPresent"])
        self.assertFalse(waiting["io"]["inputs"] & self.PART_SENSOR)
        self.assertFalse(waiting["io"]["outputs"] & (self.CLAMP_ACTUATOR | CONTOUR))
        self.assertEqual(waiting["watch"]["Stage"], 10)
        self.assertEqual(waiting["xyz"], [0, 0, 0])

    def test_misplaced_closed_sensor_causes_timeout_even_after_physical_contact(self):
        self.send(self.layout(closed_y=25))
        self.send("io load")
        self.send("io start")
        trace = []
        fault = self.until(lambda result: result["io"]["outputs"] & CLAMP_TIMEOUT, trace)
        self.assertEqual(fault["watch"]["AlarmCode"], 101)
        self.assertTrue(fault["watch"]["PartPresent"])
        self.assertTrue(fault["io"]["outputs"] & self.CLAMP_ACTUATOR)
        self.assertTrue(fault["io"]["outputs"] & HELD)
        self.assertEqual(fault["io"]["clamp"], 1)
        self.assertEqual(fault["xyz"], [0, 0, 0])
        self.assertFalse(any(row[1] & self.CLOSED_SENSOR or row[2] & CONTOUR for row in trace))

    def test_misplaced_open_sensor_keeps_cycle_waiting_for_release_feedback(self):
        configured = self.send(self.layout(opened_y=25))
        self.assertFalse(configured["io"]["inputs"] & OPENED)
        self.send("io load")
        self.send("io start")
        release = self.until(lambda result: result["watch"]["Stage"] == 40 and result["io"]["clamp"] == 0)
        self.assertEqual(release["xyz"], [22, 16, 18])
        self.assertFalse(release["watch"]["ClampOpened"])
        self.assertFalse(release["io"]["inputs"] & OPENED)
        self.assertFalse(release["io"]["outputs"] & (self.CLAMP_ACTUATOR | CONTOUR | DONE))

    def test_invalid_and_late_layout_commands_leave_configured_wiring_intact(self):
        self.send(self.layout())
        for invalid in (
            self.layout(closed_bit=6),
            self.layout(present_bit=0),
            self.layout(clamp_bit=1),
            self.layout(part_x=301),
            self.layout(left=105),
        ):
            with self.subTest(invalid=invalid):
                self.assertTrue(self.send(invalid, ok=False)["diagnostics"])
        self.send("io load")
        self.send(self.layout(present_y=95), ok=False)
        self.send("io start")
        first = self.send("scan 1")
        self.assertTrue(first["io"]["inputs"] & self.PART_SENSOR)
        self.assertTrue(first["io"]["outputs"] & self.CLAMP_ACTUATOR)
        self.send(self.layout(present_y=95), ok=False)
        done = self.until(lambda result: result["io"]["outputs"] & DONE)
        self.assertEqual(done["xyz"], [22, 16, 18])


if __name__ == "__main__":
    unittest.main()
