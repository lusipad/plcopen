"""Desktop integration check. Opt in with PLCOPEN_ST_WORKBENCH_GUI_TEST=1 and a built runner."""

import csv
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch


@unittest.skipUnless(os.environ.get("PLCOPEN_ST_WORKBENCH_GUI_TEST") == "1",
                     "explicit desktop integration test")
class EditorIntegrationTest(unittest.TestCase):
    def test_edit_debug_render_and_export(self):
        import tkinter as tk
        if __package__:
            from .workbench import Workbench, find_runner
        else:
            from workbench import Workbench, find_runner

        executable = os.environ.get("PLCOPEN_ST_WORKBENCH_RUNNER") or find_runner()
        self.assertTrue(executable, "Build plcopen_st_workbench_runner or set PLCOPEN_ST_WORKBENCH_RUNNER")
        root = tk.Tk()
        root.withdraw()
        errors = []
        root.report_callback_exception = lambda kind, value, _tb: errors.append((kind.__name__, str(value)))
        app = Workbench(root, executable)
        self.addCleanup(root.destroy)
        self.addCleanup(app.detach)

        def wait_until(condition):
            deadline = time.monotonic() + 12
            while time.monotonic() < deadline:
                root.update()
                self.assertFalse(errors, errors)
                if condition():
                    return
                time.sleep(0.005)
            self.fail((app.status.get(), app.message.get(), app.diagnostics))

        def finish_motion():
            app.act("run")
            wait_until(lambda: app.watch.exists("Finished") and app.watch.set("Finished", "value") == "TRUE")
            app.pause()
            wait_until(lambda: not app.pending)

        root.update()
        breakpoint = next(i for i, s in enumerate(app.source().splitlines(), 1) if "Segment := Segment + 1" in s)
        app.toggle_break(breakpoint)
        app.act("run")
        wait_until(lambda: app.status.get() == "源码暂停")
        app.act("step")
        wait_until(lambda: not app.pending)
        self.assertEqual(int(app.watch.set("Segment", "value")), 1)
        app.toggle_break(breakpoint)
        wait_until(lambda: not app.pending)
        finish_motion()
        self.assertEqual(app.samples[-1][1:], [4, 8, 6])

        old = app.client
        target = app.text.search(":= 6.0;", "1.0")
        self.assertTrue(target)
        app.text.replace(target, f"{target}+7c", ":= 9.0;")
        wait_until(lambda: app.client is None and old.process.poll() is not None)
        self.assertFalse(app.samples)
        finish_motion()
        self.assertEqual(app.samples[-1][1:], [4, 8, 9])
        app.plot.mode.set("XYZ")
        app.plot.set_samples(app.samples)
        root.update()
        self.assertEqual(list(app.plot.rows[-1][1:]), [4, 8, 9])
        self.assertIn("9", app.plot.readout.cget("text"))

        with tempfile.TemporaryDirectory(prefix="plcopen-editor-test-") as tmp:
            dest = Path(tmp) / "trace.csv"
            with patch("tkinter.filedialog.asksaveasfilename", return_value=str(dest)):
                app.export()
            with dest.open(encoding="utf-8", newline="") as stream:
                rows = list(csv.reader(stream))
            self.assertEqual(rows[0], ["tick", "x", "y", "z"])
            self.assertEqual([float(x) for x in rows[-1]], app.samples[-1])
            self.assertEqual(len(rows), app.tick + 2)

        app.replace_source("PROGRAM Main\nVAR A : INT; END_VAR\n(* 中文 *) Missing := 1;\nEND_PROGRAM", None)
        app.compile()
        wait_until(lambda: app.status.get() == "编译失败")
        self.assertEqual((app.diagnostics[0]["line"], app.diagnostics[0]["column"]), (3, 10))
        self.assertTrue(app.diagnostic_list.get(0).startswith("3:10 "))
        app.diagnostic_list.selection_set(0)
        app.select_diagnostic(None)
        self.assertEqual(app.text.get("insert", "insert+7c"), "Missing")
        self.assertFalse(errors, errors)


if __name__ == "__main__":
    unittest.main()
