#!/usr/bin/env python3
"""In-process drift and mutation-rejection tests for the #3a self-declaration package."""

from __future__ import annotations

import contextlib
import io
import json
import pathlib
import unittest

from tools import generate_plcopen_self_declaration as gen


ROOT = pathlib.Path(__file__).resolve().parents[1]


class PlcopenSelfDeclarationTests(unittest.TestCase):
    def test_checked_in_self_declaration_is_synchronized_and_complete(self) -> None:
        out = io.StringIO()
        err = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            rc = gen.main(["--check"])
        self.assertEqual(rc, 0, msg=err.getvalue())

        manifest = gen.verify_repository(ROOT)
        self.assertEqual(manifest["schema"], "plcopen-self-declaration-v1")
        self.assertFalse(manifest["official_plcopen_certified"])
        self.assertFalse(manifest["logo_authorized"])
        self.assertIn("#3a", str(manifest["disclaimer"]))
        self.assertIn("#3b", str(manifest["disclaimer"]))

        totals = manifest["totals"]
        self.assertEqual(totals["st_bound_fbs"], 134)
        self.assertEqual(totals["st_bound_pins"], 1476)
        self.assertEqual(totals["st_unresolved_pins"], 0)
        self.assertEqual(totals["st_missing_adapters"], 0)

        suites = manifest["suites"]
        p1 = suites["part1_v2"]
        self.assertEqual(p1["clause_entries"], 43)
        self.assertEqual(p1["fb_variants"], 45)
        self.assertEqual(p1["basic_pins_total"], 235)
        self.assertEqual(p1["basic_pins_supported"], 235)
        self.assertEqual(p1["extended_pins_total"], 297)
        self.assertEqual(p1["extended_pins_supported"], 295)
        self.assertEqual(p1["extended_pins_unsupported"], 2)

        # Generated Part 1 I/O table must have zero blank Supported/Comments cells.
        p1_md = (ROOT / "doc/compliance/generated/plcopen-motion-part1-io.md").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("|  |  |", p1_md)

        p4 = suites["part4_v2"]
        self.assertEqual(p4["fb_count"], 68)
        self.assertEqual(p4["basic_pins_total"], 386)
        self.assertEqual(p4["extended_pins_total"], 371)
        self.assertEqual(p4["st_constant_default_extended_pins"], 9)
        self.assertGreater(p4["partial_clause_fbs"], 0)

        p5 = suites["part5_v2"]
        self.assertEqual(p5["fb_count"], 11)
        self.assertEqual(p5["basic_pins_total"], 45)
        self.assertEqual(p5["basic_pins_supported"], 45)
        self.assertEqual(p5["extended_pins_total"], 102)
        self.assertEqual(p5["extended_pins_supported"], 102)

        basic = suites["iec_61131_3_basic"]
        self.assertEqual(basic["fb_count"], 10)
        self.assertEqual(basic["pins_total"], 40)

        ext_names = [row["name"] for row in manifest["vendor_extensions"]]
        self.assertEqual(
            ext_names,
            ["MC_ReadCommandPosition", "MC_ReadCommandVelocity", "MC_EmergencyStop"],
        )
        excluded_ids = {row["suite"] for row in manifest["excluded_specifications"]}
        self.assertTrue(
            {"PLCopen Motion Part 6 (Fluid Power)", "PLCopen OOP Motion", "PLCopen Safety"}.issubset(
                excluded_ids
            )
        )

    def test_rejects_unsupported_basic_pin(self) -> None:
        rel = "doc/compliance/plcopen-motion-part1-io.yml"
        original = (ROOT / rel).read_text(encoding="utf-8")
        mutated = original.replace(
            "name: Enable, st_type: BOOL, support: Yes,",
            "name: Enable, st_type: BOOL, support: No,",
            1,
        )
        self.assertNotEqual(original, mutated)
        with self.assertRaisesRegex(gen.SelfDeclarationError, "Basic pin .*Enable"):
            gen.verify_repository(ROOT, text_overrides={rel: mutated})

    def test_rejects_unresolved_st_adapter_gap(self) -> None:
        rel = "doc/compliance/generated/st-binding-native-gaps.yml"
        mutated = (
            "schema: plcopen-st-binding-adapter-gaps-v2\n"
            "source: doc/compliance/generated/st-binding-fb-pins.yml\n"
            "summary: {fbs: 1, pins: 1}\n"
            "missing_adapters:\n"
            "  - {fb: MC_Power, pin: Enable}\n"
        )
        with self.assertRaisesRegex(gen.SelfDeclarationError, "missing_adapters"):
            gen.verify_repository(ROOT, text_overrides={rel: mutated})

    def test_rejects_part4_partial_clause_missing_or_unaccounted(self) -> None:
        rel = "doc/compliance/plcopen-part4-clause-audit.md"
        original = (ROOT / rel).read_text(encoding="utf-8")
        mutated = original.replace("`MC_AddAxisToGroup` | ⚠️", "`MC_AddAxisToGroup` | ❓", 1)
        self.assertNotEqual(original, mutated)
        with self.assertRaisesRegex(gen.SelfDeclarationError, "Part 4 clause audit"):
            gen.verify_repository(ROOT, text_overrides={rel: mutated})

    def test_rejects_missing_native_evidence_carrier(self) -> None:
        with self.assertRaisesRegex(gen.SelfDeclarationError, "missing evidence file"):
            gen.verify_repository(
                ROOT,
                missing_paths=frozenset({"core/test/part1_c4_tests.cpp"}),
            )

    def test_rejects_stale_generated_outputs(self) -> None:
        manifest_rel = "doc/compliance/generated/plcopen-self-declaration-manifest.json"
        original = (ROOT / manifest_rel).read_text(encoding="utf-8")
        data = json.loads(original)
        data["disclaimer"] = "tampered"
        with self.assertRaisesRegex(gen.SelfDeclarationError, "stale"):
            gen.verify_repository(
                ROOT,
                text_overrides={manifest_rel: json.dumps(data, indent=2) + "\n"},
            )

    def test_rejects_invalid_cli_flags(self) -> None:
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            rc = gen.main(["--check", "--write"])
        self.assertEqual(rc, 2)

    def test_render_markdown_uses_manifest_counts_not_hardcoded_literals(self) -> None:
        manifest, _, _ = gen.build_declaration_bundle(ROOT)
        mutated = json.loads(json.dumps(manifest))
        mutated["suites"]["part1_v2"]["extended_pins_unsupported"] = 0
        mutated["suites"]["part1_v2"]["extended_pins_supported"] = 297
        mutated["suites"]["part1_v2"]["fb_variants"] = 46
        mutated["suites"]["part4_v2"]["fb_count"] = 69
        mutated["suites"]["part5_v2"]["fb_count"] = 12
        mutated["suites"]["iec_61131_3_basic"]["fb_count"] = 11
        md = gen._render_markdown(mutated)
        self.assertIn("(`11` IEC Basic + `46` Part 1/2 + `69` Part 4 + `12` Part 5)", md)
        self.assertIn("`297/297` (`0` `No`)", md)
        self.assertIn("`0` unconsumed E pins declared `No`", md)
        self.assertIn("Facade & ST surface `69/69`", md)
        self.assertNotIn("(`2` `No`)", md)


if __name__ == "__main__":
    unittest.main()
