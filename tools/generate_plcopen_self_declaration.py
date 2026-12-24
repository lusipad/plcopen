#!/usr/bin/env python3
"""Generate and verify the #3a unsigned PLCopen self-declaration compliance package.

This tool cross-checks seven checked-in normative authorities in-process using
only the Python standard library, ensuring that FB counts, B/E pin declarations,
data-type substitutions, ST native adapters, Part 4 clause-audit boundaries, and
test-evidence carriers never drift apart.

It produces unsigned #3a engineering self-declaration artifacts and explicitly
does NOT claim #3b official PLCopen review/approval, voting membership, or
Motion Control Logo usage rights.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pathlib
import re
import sys
from typing import Mapping, Sequence


ROOT = pathlib.Path(__file__).resolve().parents[1]
MANIFEST_REL = "doc/compliance/generated/plcopen-self-declaration-manifest.json"
PACKAGE_MD_REL = "doc/compliance/generated/plcopen-self-declaration-package.md"

DISCLAIMER = (
    "UNSIGNED #3a ENGINEERING SELF-DECLARATION PACKAGE: Generated from checked-in "
    "machine-readable authorities and automated test evidence in this repository. "
    "This package is NOT #3b official PLCopen certification or approval, does NOT "
    "assert PLCopen membership, and does NOT authorize use of the PLCopen Motion "
    "Control Logo."
)

REQUIRED_EVIDENCE_FILES: tuple[str, ...] = (
    "core/fb/base.h",
    "core/fb/basic.h",
    "core/fb/motion.h",
    "core/fb/parameter.h",
    "core/fb/io.h",
    "core/fb/probe.h",
    "core/fb/profile.h",
    "core/fb/sync.h",
    "core/fb/group.h",
    "core/fb/management.h",
    "core/fb/path_table.h",
    "core/fb/homing.h",
    "core/fb/tracking.h",
    "core/test/part1_c4_tests.cpp",
    "core/test/r3_motion_family_tests.cpp",
    "core/test/r3_probe_tests.cpp",
    "core/test/r3_semantics_tests.cpp",
    "core/test/r3_profile_tests.cpp",
    "core/test/r3_sync_tests.cpp",
    "core/test/r3_io_tests.cpp",
    "core/test/r3_parameter_tests.cpp",
    "core/test/r3_group_fb_tests.cpp",
    "core/test/part4_management_tests.cpp",
    "core/test/part4_pathtable_tests.cpp",
    "core/test/part4_p4b1_tests.cpp",
    "core/test/part4_p4b2_tests.cpp",
    "core/test/part4_p4b3_tests.cpp",
    "core/test/part4_c3_tests.cpp",
    "core/test/part5_homing_tests.cpp",
    "core/test/part5_c5_tests.cpp",
    "core/test/st_l2c_tests.cpp",
    "core/test/commercial_precision_tests.cpp",
)


class SelfDeclarationError(RuntimeError):
    """Raised when compliance authorities are inconsistent or out of sync."""


def _read_text(
    root: pathlib.Path,
    rel: str,
    overrides: Mapping[str, str] | None,
    missing_paths: frozenset[str],
) -> str:
    if rel in missing_paths:
        raise SelfDeclarationError(f"missing authority or generated file: {rel}")
    if overrides is not None and rel in overrides:
        return overrides[rel].replace("\r\n", "\n")
    path = root / rel
    if not path.is_file():
        raise SelfDeclarationError(f"missing authority or generated file: {rel}")
    return path.read_text(encoding="utf-8").replace("\r\n", "\n")


def _check_evidence_files(root: pathlib.Path, missing_paths: frozenset[str]) -> list[str]:
    verified: list[str] = []
    for rel in REQUIRED_EVIDENCE_FILES:
        if rel in missing_paths or not (root / rel).is_file():
            raise SelfDeclarationError(f"missing evidence file: {rel}")
        verified.append(rel)
    return verified


def _sha256_short(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:16]


def _parse_st_catalog(text: str) -> tuple[list[tuple[str, str, str]], list[tuple[str, str]]]:
    if "schema: plcopen-st-binding-fb-catalog-v1" not in text.splitlines():
        raise SelfDeclarationError("unexpected st-binding-fb-catalog.yml schema")
    fb_re = re.compile(
        r"^  - \{set: ([a-z0-9_]+), name: ([A-Za-z0-9_]+), native: fb::([A-Za-z0-9_]+)\}$"
    )
    ext_re = re.compile(r"^  - \{name: ([A-Za-z0-9_]+), native: fb::([A-Za-z0-9_]+)\}$")
    fbs: list[tuple[str, str, str]] = []
    exts: list[tuple[str, str]] = []
    in_ext = False
    for line in text.splitlines():
        if line.strip() == "extensions_outside_l2c:":
            in_ext = True
            continue
        if not in_ext:
            m = fb_re.match(line)
            if m:
                fbs.append((m.group(1), m.group(2), m.group(3)))
        else:
            em = ext_re.match(line)
            if em:
                exts.append((em.group(1), em.group(2)))
    if len(fbs) != 134:
        raise SelfDeclarationError(f"expected 134 ST catalog FBs, got {len(fbs)}")
    if len(exts) != 3:
        raise SelfDeclarationError(f"expected 3 C++ vendor extension FBs, got {len(exts)}")
    return fbs, exts


def _parse_st_gaps(text: str) -> None:
    lines = text.splitlines()
    if "schema: plcopen-st-binding-adapter-gaps-v2" not in lines:
        raise SelfDeclarationError("unexpected st-binding-native-gaps.yml schema")
    m = re.search(r"^summary: \{fbs: ([0-9]+), pins: ([0-9]+)\}$", text, re.M)
    if not m or int(m.group(1)) != 0 or int(m.group(2)) != 0:
        raise SelfDeclarationError("ST binding native gaps has non-zero missing_adapters summary")
    in_gaps = False
    for line in lines:
        if line.strip() == "missing_adapters:":
            in_gaps = True
            continue
        if in_gaps and line.strip():
            raise SelfDeclarationError(f"unresolved entry under missing_adapters: {line.strip()}")


def _parse_st_pins(text: str) -> dict[str, dict[str, dict[str, str]]]:
    lines = text.splitlines()
    if "schema: plcopen-st-binding-pin-catalog-v2" not in lines:
        raise SelfDeclarationError("unexpected st-binding-fb-pins.yml schema")
    m = re.search(
        r"^summary: \{fbs: ([0-9]+), pins: ([0-9]+), resolved_fbs: ([0-9]+), "
        r"unresolved_fbs: ([0-9]+), resolved_pins: ([0-9]+), unresolved_pins: ([0-9]+)\}$",
        text,
        re.M,
    )
    if not m:
        raise SelfDeclarationError("missing summary in st-binding-fb-pins.yml")
    vals = [int(m.group(i)) for i in range(1, 7)]
    if vals != [134, 1476, 134, 0, 1476, 0]:
        raise SelfDeclarationError(f"unexpected ST pin catalog summary: {vals}")

    fbs: dict[str, dict[str, dict[str, str]]] = {}
    curr_fb = ""
    curr_pin: dict[str, str] | None = None
    for line in lines:
        fm = re.match(r"^    name: '([^']+)'$", line)
        if fm:
            curr_fb = fm.group(1)
            fbs[curr_fb] = {}
            curr_pin = None
            continue
        pm = re.match(r"^      - name: '([^']+)'$", line)
        if pm and curr_fb:
            pin_name = pm.group(1)
            curr_pin = {"name": pin_name}
            fbs[curr_fb][pin_name] = curr_pin
            continue
        km = re.match(r"^        ([a-z_]+): '?([^']+)'?$", line)
        if km and curr_pin is not None:
            curr_pin[km.group(1)] = km.group(2)
    for fb_name, pins in fbs.items():
        for pin_name, meta in pins.items():
            if meta.get("resolution") != "mapped" or meta.get("adapter") == "unresolved":
                raise SelfDeclarationError(f"unresolved ST pin {fb_name}.{pin_name}")
    parsed_pin_count = sum(len(pins) for pins in fbs.values())
    if len(fbs) != vals[0] or parsed_pin_count != vals[1]:
        raise SelfDeclarationError(
            f"ST pin catalog parsed count mismatch: FBs={len(fbs)}/{vals[0]}, "
            f"pins={parsed_pin_count}/{vals[1]}"
        )
    return fbs


def _parse_st_types(text: str) -> list[dict[str, object]]:
    lines = text.splitlines()
    if "schema: plcopen-st-binding-types-v1" not in lines:
        raise SelfDeclarationError("unexpected st-binding-types.yml schema")
    types: list[dict[str, object]] = []
    for line in lines:
        s = line.strip()
        if s.startswith("- {"):
            types.append(json.loads(s[2:]))
    if len(types) != 49:
        raise SelfDeclarationError(f"expected 49 ST binding types, got {len(types)}")
    return types


def _parse_part1(
    yml_text: str, md_text: str, v2_yml_text: str, native_lookup: Mapping[str, str]
) -> dict[str, object]:
    if "schema: plcopen-motion-part1-io-v1" not in yml_text.splitlines():
        raise SelfDeclarationError("unexpected plcopen-motion-part1-io.yml schema")
    if "|  |  |" in md_text:
        raise SelfDeclarationError("generated/plcopen-motion-part1-io.md contains blank cells")

    # Parse KB references from plcopen-motion-v2-function-blocks.yml
    kb_by_fb: dict[str, str] = {}
    std_fbs: set[str] = set()
    curr_v2 = ""
    curr_std = ""
    curr_status = ""
    for line in v2_yml_text.splitlines():
        fm = re.match(r"^  - fb:\s*(.+)$", line)
        if fm:
            curr_v2 = fm.group(1).strip()
            curr_std = ""
            curr_status = ""
            continue
        km = re.match(r"^    (status|standard|kb):\s*(.+)$", line)
        if km and curr_v2:
            key, val = km.group(1), km.group(2).strip()
            if key == "status":
                curr_status = val
            elif key == "standard":
                curr_std = val
                if val == "true":
                    if curr_status != "implemented":
                        raise SelfDeclarationError(
                            f"Part 1/2 standard FB {curr_v2} is not implemented"
                        )
                    std_fbs.add(curr_v2)
            elif key == "kb":
                kb_by_fb[curr_v2] = val

    pin_re = re.compile(
        r"^      - \{direction: (in_out|input|output), class: ([BE]), "
        r"name: ([A-Za-z][A-Za-z0-9_]*)"
        r"(?:, st_type: [A-Z0-9_]+)?"
        r"(?:, binding: metadata_only)?"
        r", support: (Yes|No), evidence: '([^'|;]+)'\}$"
    )

    clause_count = 0
    fb_entries: list[dict[str, object]] = []
    curr_clause = ""
    curr_cat = ""
    variants: list[str] = []
    v_idx = 0
    seen: set[str] = set()
    pins_by_variant: dict[str, list[dict[str, str]]] = {}

    def flush_clause() -> None:
        nonlocal clause_count
        if not variants:
            return
        clause_count += 1
        for vname in variants:
            vpins = pins_by_variant.get(vname, [])
            if not vpins:
                raise SelfDeclarationError(f"Part 1 FB {vname} has zero pins")
            b_tot = sum(1 for p in vpins if p["class"] == "B")
            b_yes = sum(1 for p in vpins if p["class"] == "B" and p["support"] == "Yes")
            e_tot = sum(1 for p in vpins if p["class"] == "E")
            e_yes = sum(1 for p in vpins if p["class"] == "E" and p["support"] == "Yes")
            unsupported_e = [
                p["name"] for p in vpins if p["class"] == "E" and p["support"] == "No"
            ]
            fb_entries.append(
                {
                    "clause": curr_clause,
                    "name": vname,
                    "category": curr_cat,
                    "native_class": f"fb::{native_lookup[vname]}",
                    "supported": True,
                    "basic_pins_total": b_tot,
                    "basic_pins_supported": b_yes,
                    "extended_pins_total": e_tot,
                    "extended_pins_supported": e_yes,
                    "unsupported_extended_pins": unsupported_e,
                    "kb": kb_by_fb.get(vname, "-"),
                }
            )

    for line in yml_text.splitlines():
        cm = re.match(r"^  - number: '(3\.[0-9]+)'$", line)
        if cm:
            flush_clause()
            curr_clause = cm.group(1)
            curr_cat = ""
            variants = []
            v_idx = 0
            seen.clear()
            pins_by_variant = {}
            continue
        nm = re.match(r"^    name: '([^']+)'$", line)
        if nm:
            variants = [nm.group(1)]
            pins_by_variant = {variants[0]: []}
            continue
        vm = re.match(r"^    variants:\s*(.+)$", line)
        if vm:
            variants = [x.strip() for x in vm.group(1).split(",")]
            pins_by_variant = {v: [] for v in variants}
            v_idx = 0
            seen.clear()
            continue
        catm = re.match(r"^    category: (single_axis|multi_axis)$", line)
        if catm:
            curr_cat = catm.group(1)
            continue
        if line.startswith("      - {"):
            pm = pin_re.match(line)
            if not pm:
                raise SelfDeclarationError(f"malformed Part 1 pin declaration: {line}")
            direction, level, pin, support, evidence = pm.groups()
            key = pin.lower()
            if key in seen and key == "axis" and v_idx + 1 < len(variants):
                v_idx += 1
                seen.clear()
            seen.add(key)
            fb_name = variants[v_idx]
            if level == "B" and support != "Yes":
                raise SelfDeclarationError(
                    f"Basic pin '{fb_name}.{pin}' must have support: Yes"
                )
            pins_by_variant[fb_name].append(
                {
                    "name": pin,
                    "direction": direction,
                    "class": level,
                    "support": support,
                    "evidence": evidence,
                }
            )
    flush_clause()

    if clause_count != 43 or len(fb_entries) != 45:
        raise SelfDeclarationError(
            f"Part 1 totals mismatch: clauses={clause_count}/43, FBs={len(fb_entries)}/45"
        )
    if {str(e["name"]) for e in fb_entries} != std_fbs:
        raise SelfDeclarationError("Part 1 I/O FB set does not match v2 FB matrix standard rows")

    b_total = sum(int(e["basic_pins_total"]) for e in fb_entries)
    b_supp = sum(int(e["basic_pins_supported"]) for e in fb_entries)
    e_total = sum(int(e["extended_pins_total"]) for e in fb_entries)
    e_supp = sum(int(e["extended_pins_supported"]) for e in fb_entries)
    if b_total != 235 or b_supp != 235 or e_total != 297:
        raise SelfDeclarationError(
            f"Part 1 pin counts mismatch: B={b_supp}/{b_total}, E={e_supp}/{e_total}"
        )

    return {
        "specification": "PLCopen Motion Control Part 1 v2.0 (2011) Appendix B3",
        "authority_file": "doc/compliance/plcopen-motion-part1-io.yml",
        "generated_matrix": "doc/compliance/generated/plcopen-motion-part1-io.md",
        "clause_entries": clause_count,
        "fb_variants": len(fb_entries),
        "basic_pins_total": b_total,
        "basic_pins_supported": b_supp,
        "extended_pins_total": e_total,
        "extended_pins_supported": e_supp,
        "extended_pins_unsupported": e_total - e_supp,
        "function_blocks": fb_entries,
    }


def _parse_part4(
    yml_text: str,
    audit_md: str,
    st_pins: Mapping[str, Mapping[str, Mapping[str, str]]],
    native_lookup: Mapping[str, str],
) -> dict[str, object]:
    if "schema: plcopen-motion-part4-io-v1" not in yml_text.splitlines():
        raise SelfDeclarationError("unexpected plcopen-motion-part4-io.yml schema")

    # Parse clause audit statuses from doc/compliance/plcopen-part4-clause-audit.md
    audit_re = re.compile(
        r"^\|\s*[0-9]+\s*\|\s*§([0-9.]+)\s+`(MC_[A-Za-z0-9_]+)`\s*\|\s*(✅|⚠️)\s*\|\s*(.+?)\s*\|$"
    )
    audit_map: dict[str, tuple[str, str, str]] = {}
    for line in audit_md.splitlines():
        if "`MC_" in line and line.lstrip().startswith("|") and ("§9." in line or "§10." in line):
            am = audit_re.match(line.strip())
            if not am:
                if re.match(r"^\|\s*[0-9]+\s*\|\s*§", line.strip()):
                    raise SelfDeclarationError(
                        f"Part 4 clause audit row has invalid or unaccounted status: {line.strip()}"
                    )
                continue
            clause_no, fb_name, symbol, note = am.groups()
            status = "implemented_subset" if symbol == "✅" else "partial_with_boundary"
            audit_map[fb_name] = (clause_no, status, note)

    if len(audit_map) != 68:
        raise SelfDeclarationError(
            f"Part 4 clause audit expected 68 FB rows, got {len(audit_map)}"
        )

    pin_re = re.compile(
        r"^      - \{direction: (in_out|input|output), class: ([BE]), "
        r"name: ([A-Za-z][A-Za-z0-9_]*)(?:, st_type: [A-Z0-9_]+)?\}$"
    )
    fb_entries: list[dict[str, object]] = []
    curr_clause = ""
    curr_fb = ""
    curr_pins: list[tuple[str, str, str]] = []

    def flush_fb() -> None:
        if not curr_fb:
            return
        if curr_fb not in audit_map:
            raise SelfDeclarationError(f"Part 4 FB {curr_fb} missing from Part 4 clause audit")
        _, audit_status, audit_note = audit_map[curr_fb]
        fb_st = st_pins.get(curr_fb, {})
        b_tot = 0
        e_tot = 0
        const_e: list[str] = []
        for _, level, pname in curr_pins:
            st_meta = fb_st.get(pname)
            if st_meta is None:
                raise SelfDeclarationError(f"Part 4 pin {curr_fb}.{pname} missing in ST pin catalog")
            is_const = st_meta.get("adapter") == "constant"
            if level == "B":
                b_tot += 1
                if is_const:
                    raise SelfDeclarationError(
                        f"Part 4 Basic pin {curr_fb}.{pname} must not use constant adapter"
                    )
            else:
                e_tot += 1
                if is_const:
                    const_e.append(pname)
        fb_entries.append(
            {
                "clause": curr_clause,
                "name": curr_fb,
                "native_class": f"fb::{native_lookup[curr_fb]}",
                "clause_audit_status": audit_status,
                "basic_pins_total": b_tot,
                "basic_pins_bound": b_tot,
                "extended_pins_total": e_tot,
                "extended_pins_dynamic_bound": e_tot - len(const_e),
                "extended_pins_constant_default": const_e,
                "boundary_note": audit_note,
            }
        )

    for line in yml_text.splitlines():
        cm = re.match(r"^  - number: '([0-9.]+)'$", line)
        if cm:
            flush_fb()
            curr_clause = cm.group(1)
            curr_fb = ""
            curr_pins = []
            continue
        nm = re.match(r"^    name: '([^']+)'$", line)
        if nm:
            curr_fb = nm.group(1)
            continue
        if line.startswith("      - {"):
            pm = pin_re.match(line)
            if not pm:
                raise SelfDeclarationError(f"malformed Part 4 pin line: {line}")
            curr_pins.append((pm.group(1), pm.group(2), pm.group(3)))
    flush_fb()

    b_total = sum(int(e["basic_pins_total"]) for e in fb_entries)
    e_total = sum(int(e["extended_pins_total"]) for e in fb_entries)
    const_total = sum(len(e["extended_pins_constant_default"]) for e in fb_entries)
    impl_count = sum(1 for e in fb_entries if e["clause_audit_status"] == "implemented_subset")
    part_count = sum(1 for e in fb_entries if e["clause_audit_status"] == "partial_with_boundary")
    if len(fb_entries) != 68 or b_total != 386 or e_total != 371:
        raise SelfDeclarationError(
            f"Part 4 totals mismatch: FB={len(fb_entries)}/68, B={b_total}/386, E={e_total}/371"
        )

    return {
        "specification": "PLCopen Motion Control Part 4 v2.0 (2026-05) Coordinated Motion",
        "authority_file": "doc/compliance/plcopen-motion-part4-io.yml",
        "clause_audit_file": "doc/compliance/plcopen-part4-clause-audit.md",
        "declaration_scope": (
            "68/68 public C++ and ST function-block facades bound with 386/386 Basic pins "
            "mapped to live native members; full Part 4 clause compliance is NOT claimed "
            "where standard vendor data-reference types or optional dynamic combinations "
            "remain bounded subsets."
        ),
        "fb_count": len(fb_entries),
        "implemented_subset_fbs": impl_count,
        "partial_clause_fbs": part_count,
        "basic_pins_total": b_total,
        "basic_pins_bound": b_total,
        "extended_pins_total": e_total,
        "st_dynamic_bound_extended_pins": e_total - const_total,
        "st_constant_default_extended_pins": const_total,
        "function_blocks": fb_entries,
    }


def _parse_part5(yml_text: str, native_lookup: Mapping[str, str]) -> dict[str, object]:
    if "schema: plcopen-motion-part5-io-v1" not in yml_text.splitlines():
        raise SelfDeclarationError("unexpected plcopen-motion-part5-io.yml schema")

    basic_types: list[dict[str, object]] = []
    derived_types: list[dict[str, object]] = []
    fb_entries: list[dict[str, object]] = []
    curr_clause = ""
    curr_fb = ""
    curr_support = ""
    curr_summary = ""
    curr_pins: list[tuple[str, str, str]] = []

    pin_re = re.compile(
        r"^      - \{direction: (in_out|input|output), class: ([BE]), "
        r"name: ([A-Za-z][A-Za-z0-9_]*), support: (Yes|No), evidence: '([^']+)'\}$"
    )

    def flush_fb() -> None:
        if not curr_fb:
            return
        b_tot = sum(1 for lvl, _ in ((p[0], p[1]) for p in curr_pins) if lvl == "B")
        b_yes = sum(1 for lvl, sup, _ in curr_pins if lvl == "B" and sup == "Yes")
        e_tot = sum(1 for lvl, _, _ in curr_pins if lvl == "E")
        e_yes = sum(1 for lvl, sup, _ in curr_pins if lvl == "E" and sup == "Yes")
        fb_entries.append(
            {
                "clause": curr_clause,
                "name": curr_fb,
                "native_class": f"fb::{native_lookup[curr_fb]}",
                "supported": curr_support == "Yes",
                "basic_pins_total": b_tot,
                "basic_pins_supported": b_yes,
                "extended_pins_total": e_tot,
                "extended_pins_supported": e_yes,
                "boundary_note": curr_summary,
            }
        )

    for line in yml_text.splitlines():
        bm = re.match(
            r"^  - \{name: ([A-Z0-9_]+), support: (Yes|No), mapping: '([^']+)'\}$", line
        )
        if bm:
            basic_types.append(
                {"name": bm.group(1), "direct_iec_type": bm.group(2) == "Yes", "cpp_mapping": bm.group(3)}
            )
            continue
        dm = re.match(
            r"^  - \{name: ([A-Z0-9_]+), support: (Yes|No), mapping: '([^']+)', boundary: '([^']+)'\}$",
            line,
        )
        if dm:
            derived_types.append(
                {
                    "name": dm.group(1),
                    "supported": dm.group(2) == "Yes",
                    "cpp_mapping": dm.group(3),
                    "boundary": dm.group(4),
                }
            )
            continue
        cm = re.match(r"^  - number: '(5\.[0-9]+)'$", line)
        if cm:
            flush_fb()
            curr_clause = cm.group(1)
            curr_fb = ""
            curr_support = ""
            curr_summary = ""
            curr_pins = []
            continue
        nm = re.match(r"^    name: '([^']+)'$", line)
        if nm:
            curr_fb = nm.group(1)
            continue
        sm = re.match(r"^    support: (Yes|No)$", line)
        if sm:
            curr_support = sm.group(1)
            continue
        sum_m = re.match(r"^    summary: '([^']+)'$", line)
        if sum_m:
            curr_summary = sum_m.group(1)
            continue
        if line.startswith("      - {"):
            pm = pin_re.match(line)
            if not pm:
                raise SelfDeclarationError(f"malformed Part 5 pin line: {line}")
            _, level, pin, sup, _ = pm.groups()
            if level == "B" and sup != "Yes":
                raise SelfDeclarationError(f"Basic pin '{curr_fb}.{pin}' must have support: Yes")
            curr_pins.append((level, sup, pin))
    flush_fb()

    b_total = sum(int(e["basic_pins_total"]) for e in fb_entries)
    b_supp = sum(int(e["basic_pins_supported"]) for e in fb_entries)
    e_total = sum(int(e["extended_pins_total"]) for e in fb_entries)
    e_supp = sum(int(e["extended_pins_supported"]) for e in fb_entries)
    if len(fb_entries) != 11 or b_total != 45 or e_total != 102:
        raise SelfDeclarationError(
            f"Part 5 totals mismatch: FB={len(fb_entries)}/11, B={b_total}/45, E={e_total}/102"
        )

    return {
        "specification": "PLCopen Motion Control Part 5 v2.0 (2011) Homing Procedures",
        "authority_file": "doc/compliance/plcopen-motion-part5-io.yml",
        "generated_matrix": "doc/compliance/generated/plcopen-motion-part5-io.md",
        "fb_count": len(fb_entries),
        "basic_pins_total": b_total,
        "basic_pins_supported": b_supp,
        "extended_pins_total": e_total,
        "extended_pins_supported": e_supp,
        "basic_types": basic_types,
        "derived_types": derived_types,
        "function_blocks": fb_entries,
    }


def _parse_iec_basic(yml_text: str, native_lookup: Mapping[str, str]) -> dict[str, object]:
    if "schema: plcopen-iec-basic-fb-io-v1" not in yml_text.splitlines():
        raise SelfDeclarationError("unexpected iec-basic-fb-io.yml schema")
    fbs: list[dict[str, object]] = []
    curr = ""
    pin_count = 0
    total_pins = 0
    for line in yml_text.splitlines():
        nm = re.match(r"^  - name: ([A-Z0-9_]+)$", line)
        if nm:
            if curr:
                fbs.append(
                    {"name": curr, "native_class": f"fb::{native_lookup[curr]}", "pins": pin_count}
                )
            curr = nm.group(1)
            pin_count = 0
            continue
        if line.startswith("      - {direction:"):
            pin_count += 1
            total_pins += 1
    if curr:
        fbs.append({"name": curr, "native_class": f"fb::{native_lookup[curr]}", "pins": pin_count})
    if len(fbs) != 10 or total_pins != 40:
        raise SelfDeclarationError(f"IEC basic totals mismatch: FB={len(fbs)}/10, pins={total_pins}/40")
    return {
        "specification": "IEC 61131-3 Basic Standard Function Blocks (Deterministic Subset)",
        "authority_file": "doc/compliance/iec-basic-fb-io.yml",
        "fb_count": len(fbs),
        "pins_total": total_pins,
        "excluded_note": "RTC wall-clock FB intentionally excluded from deterministic cycle core",
        "function_blocks": fbs,
    }


def _render_markdown(manifest: Mapping[str, object]) -> str:
    totals = manifest["totals"]
    suites = manifest["suites"]
    p1 = suites["part1_v2"]
    p4 = suites["part4_v2"]
    p5 = suites["part5_v2"]
    basic = suites["iec_61131_3_basic"]

    lines: list[str] = [
        "# PLCopen Motion Control `#3a` Unsigned Supplier Self-Declaration Package",
        "",
        "> Generated by `tools/generate_plcopen_self_declaration.py`; do not edit by hand.",
        f"> **IMPORTANT DISCLAIMER**: {manifest['disclaimer']}",
        "",
        "## 1. Package Identity and Scope (`#3a` vs `#3b`)",
        "",
        "| Field | Value |",
        "|---|---|",
        f"| Schema | `{manifest['schema']}` |",
        "| Package tier | `#3a` Zero-cost machine-readable supplier self-declaration & test evidence |",
        "| Official PLCopen certification (`#3b`) | **No** (pending membership confirmation, legal signature, and PLCopen submission) |",
        "| Motion Control Logo authorization | **No** |",
        f"| Total ST & C++ bound standard FBs | `{totals['st_bound_fbs']}` (`{basic['fb_count']}` IEC Basic + `{p1['fb_variants']}` Part 1/2 + `{p4['fb_count']}` Part 4 + `{p5['fb_count']}` Part 5) |",
        f"| Total bound standard pins | `{totals['st_bound_pins']}` (`unresolved = {totals['st_unresolved_pins']}`, `missing_adapters = {totals['st_missing_adapters']}`) |",
        f"| Canonical ST non-builtin binding types | `{totals['st_binding_types']}` (`ABI: enum_base=DINT, handle_type=ULINT`) |",
        "",
        "## 2. Data Type Substitution Declaration (Part 1 Appendix B1/B2)",
        "",
        "| Standard IEC / PLCopen Type | C++ Core Representation (`core/fb/`) | IEC 61131-3 ST Binding Representation (`core/st/`) | Consistency & Boundary |",
        "|---|---|---|---|",
        "| `BOOL` | `bool` | `BOOL` | Direct 1-to-1 boolean semantics |",
        "| `REAL` / `LREAL` | `double` (IEEE-754 binary64) | `LREAL` | Uniform 64-bit floating-point substitution across all motion FBs |",
        "| `INT` / `DINT` / `UDINT` / `ULINT` | `std::int64_t` / `std::uint32_t` / `std::size_t` | `INT` / `DINT` / `UDINT` / `ULINT` | Explicit checked integer conversions (ST-L1a) |",
        "| `WORD` (`ErrorID`) | `rt::ErrorCode` strong scoped enum | `DINT` error code carrier | Uniform typed error domain across C++ and ST |",
        "| `TIME` | `std::int64_t` integer scan cycles / `ns` | `TIME` (`int64_t` ns, ceil-quantized to scan cycles) | Zero floating-point time accumulation |",
        "| `AXIS_REF` / `AXES_GROUP_REF` | `axis::AxisModel *` / `axis::AxisGroup *` | `AXIS_REF` / `GROUP_REF` (1-based `ULINT` handle) | Caller-owned non-owning lifetime in C++; bounds-checked registry in ST |",
        "",
        "## 3. Suite-Level Compliance Summary",
        "",
        "| Specification Suite | Clauses / FBs | Basic (`B`) Pins | Extended (`E`) Pins | Declaration Verdict | Primary Normative Matrix |",
        "|---|---:|---:|---:|---|---|",
        f"| Part 1 v2.0 Appendix B3 | `{p1['clause_entries']}` clauses / `{p1['fb_variants']}` FBs | `{p1['basic_pins_supported']}/{p1['basic_pins_total']}` (`100%`) | `{p1['extended_pins_supported']}/{p1['extended_pins_total']}` (`{p1['extended_pins_unsupported']}` `No`) | Software B-level complete (`KB-079`); `{p1['extended_pins_unsupported']}` unconsumed E pins declared `No` | `generated/plcopen-motion-part1-io.md` |",
        f"| Part 4 v2.0 Coordinated Motion | `{p4['fb_count']}` FBs | `{p4['basic_pins_bound']}/{p4['basic_pins_total']}` bound | `{p4['st_dynamic_bound_extended_pins']}/{p4['extended_pins_total']}` dynamic + `{p4['st_constant_default_extended_pins']}` const | Facade & ST surface `{p4['fb_count']}/{p4['fb_count']}`; `{p4['implemented_subset_fbs']}` subset-complete + `{p4['partial_clause_fbs']}` partial boundaries | `plcopen-part4-clause-audit.md` |",
        f"| Part 5 v2.0 Homing Procedures | `{p5['fb_count']}` FBs | `{p5['basic_pins_supported']}/{p5['basic_pins_total']}` (`100%`) | `{p5['extended_pins_supported']}/{p5['extended_pins_total']}` (`100%`) | Software contract complete (`KB-080`); physical latch/stall external | `generated/plcopen-motion-part5-io.md` |",
        f"| IEC 61131-3 Basic FBs | `{basic['fb_count']}` FBs | `{basic['pins_total']}` total pins | n/a | Deterministic edge/latch/timer/counter subset complete (`RTC` excluded) | `iec-basic-fb-io.yml` |",
        "",
        f"## 4. Part 1 v2.0 Function-Block Compliance List (`{p1['clause_entries']}` Clauses / `{p1['fb_variants']}` FBs)",
        "",
        "| Clause | Function Block | Native C++ Facade | `B` Pins (`Yes/Total`) | `E` Pins (`Yes/Total`) | Unsupported `E` Pins | KB / Notes |",
        "|---|---|---|---:|---:|---|---|",
    ]
    for row in p1["function_blocks"]:
        unsup = ", ".join(f"`{x}`" for x in row["unsupported_extended_pins"]) or "-"
        lines.append(
            f"| {row['clause']} | `{row['name']}` | `{row['native_class']}` | "
            f"{row['basic_pins_supported']}/{row['basic_pins_total']} | "
            f"{row['extended_pins_supported']}/{row['extended_pins_total']} | "
            f"{unsup} | {row['kb']} |"
        )

    lines.extend(
        [
            "",
            f"## 5. Part 5 v2.0 Homing Function-Block Compliance List (`{p5['fb_count']}` FBs)",
            "",
            "| Clause | Function Block | Native C++ Facade | `B` Pins (`Yes/Total`) | `E` Pins (`Yes/Total`) | Software & Hardware Boundary |",
            "|---|---|---|---:|---:|---|",
        ]
    )
    for row in p5["function_blocks"]:
        lines.append(
            f"| {row['clause']} | `{row['name']}` | `{row['native_class']}` | "
            f"{row['basic_pins_supported']}/{row['basic_pins_total']} | "
            f"{row['extended_pins_supported']}/{row['extended_pins_total']} | "
            f"{row['boundary_note']} |"
        )

    lines.extend(
        [
            "",
            f"## 6. Part 4 v2.0 Coordinated Motion Facade & Boundary Ledger (`{p4['fb_count']}` FBs)",
            "",
            "| Clause | Function Block | Native C++ Facade | Clause Audit Status | `B` Pins | `E` Pins (Dynamic / Const) | Audited Boundary |",
            "|---|---|---|---|---:|---:|---|",
        ]
    )
    for row in p4["function_blocks"]:
        const_count = len(row["extended_pins_constant_default"])
        lines.append(
            f"| {row['clause']} | `{row['name']}` | `{row['native_class']}` | "
            f"`{row['clause_audit_status']}` | {row['basic_pins_bound']}/{row['basic_pins_total']} | "
            f"{row['extended_pins_dynamic_bound']}/{row['extended_pins_total']} ({const_count} const) | "
            f"{row['boundary_note']} |"
        )

    lines.extend(
        [
            "",
            "## 7. Vendor Extensions (`V`) and Explicitly Excluded Specifications",
            "",
            "### 7.1 Project C++ Extensions Outside Standard ST L2c Denominator (`V`)",
            "",
            "| Function Block | Native C++ Facade | Surface Scope |",
            "|---|---|---|",
        ]
    )
    for ext in manifest["vendor_extensions"]:
        lines.append(f"| `{ext['name']}` | `{ext['native_class']}` | {ext['scope']} |")

    lines.extend(
        [
            "",
            "### 7.2 Explicitly Excluded Specifications (Zero Placeholder Facades)",
            "",
            "| Specification Suite | Declared Coverage | Reason |",
            "|---|---|---|",
        ]
    )
    for exc in manifest["excluded_specifications"]:
        lines.append(f"| {exc['suite']} | `{exc['coverage']}` | {exc['reason']} |")

    lines.extend(
        [
            "",
            "## 8. Reproducible Verification Gates",
            "",
            "```bash",
            "cmake -P cmake/generate_part1_part2_matrix.cmake",
            "cmake -P cmake/generate_part1_io_matrix.cmake",
            "cmake -P cmake/generate_part5_io_matrix.cmake",
            "cmake -P cmake/verify_st_binding_fb_catalog.cmake",
            "python tools/generate_plcopen_self_declaration.py --check",
            "ctest --test-dir build-sync -C Debug -R plcopen_self_declaration_tests --output-on-failure",
            "```",
            "",
        ]
    )
    return "\n".join(lines)


def build_declaration_bundle(
    root: pathlib.Path = ROOT,
    text_overrides: Mapping[str, str] | None = None,
    missing_paths: frozenset[str] = frozenset(),
) -> tuple[dict[str, object], str, str]:
    evidence_files = _check_evidence_files(root, missing_paths)

    st_cat_text = _read_text(root, "doc/compliance/st-binding-fb-catalog.yml", text_overrides, missing_paths)
    st_gaps_text = _read_text(
        root, "doc/compliance/generated/st-binding-native-gaps.yml", text_overrides, missing_paths
    )
    st_pins_text = _read_text(
        root, "doc/compliance/generated/st-binding-fb-pins.yml", text_overrides, missing_paths
    )
    st_types_text = _read_text(root, "doc/compliance/st-binding-types.yml", text_overrides, missing_paths)
    p1_yml = _read_text(root, "doc/compliance/plcopen-motion-part1-io.yml", text_overrides, missing_paths)
    p1_md = _read_text(
        root, "doc/compliance/generated/plcopen-motion-part1-io.md", text_overrides, missing_paths
    )
    v2_yml = _read_text(
        root, "doc/compliance/plcopen-motion-v2-function-blocks.yml", text_overrides, missing_paths
    )
    p4_yml = _read_text(root, "doc/compliance/plcopen-motion-part4-io.yml", text_overrides, missing_paths)
    p4_audit = _read_text(
        root, "doc/compliance/plcopen-part4-clause-audit.md", text_overrides, missing_paths
    )
    p5_yml = _read_text(root, "doc/compliance/plcopen-motion-part5-io.yml", text_overrides, missing_paths)
    basic_yml = _read_text(root, "doc/compliance/iec-basic-fb-io.yml", text_overrides, missing_paths)

    st_fbs, st_exts = _parse_st_catalog(st_cat_text)
    _parse_st_gaps(st_gaps_text)
    st_pins = _parse_st_pins(st_pins_text)
    st_types = _parse_st_types(st_types_text)

    # Verify every native C++ class exists across core/fb/*.h
    fb_headers_text = "\n".join(
        _read_text(root, rel, text_overrides, missing_paths)
        for rel in REQUIRED_EVIDENCE_FILES
        if rel.startswith("core/fb/")
    )
    native_lookup: dict[str, str] = {}
    for _, fb_name, native_cls in st_fbs:
        if not re.search(r"\b" + re.escape(native_cls) + r"\b", fb_headers_text):
            raise SelfDeclarationError(
                f"native C++ facade fb::{native_cls} for {fb_name} not found in core/fb/*.h"
            )
        native_lookup[fb_name] = native_cls
    for ext_name, ext_cls in st_exts:
        if not re.search(r"\b" + re.escape(ext_cls) + r"\b", fb_headers_text):
            raise SelfDeclarationError(
                f"native C++ extension facade fb::{ext_cls} for {ext_name} not found in core/fb/*.h"
            )

    part1 = _parse_part1(p1_yml, p1_md, v2_yml, native_lookup)
    part4 = _parse_part4(p4_yml, p4_audit, st_pins, native_lookup)
    part5 = _parse_part5(p5_yml, native_lookup)
    iec_basic = _parse_iec_basic(basic_yml, native_lookup)

    authority_digests = {
        "doc/compliance/plcopen-motion-part1-io.yml": _sha256_short(p1_yml),
        "doc/compliance/plcopen-motion-v2-function-blocks.yml": _sha256_short(v2_yml),
        "doc/compliance/plcopen-motion-part4-io.yml": _sha256_short(p4_yml),
        "doc/compliance/plcopen-part4-clause-audit.md": _sha256_short(p4_audit),
        "doc/compliance/plcopen-motion-part5-io.yml": _sha256_short(p5_yml),
        "doc/compliance/iec-basic-fb-io.yml": _sha256_short(basic_yml),
        "doc/compliance/st-binding-fb-catalog.yml": _sha256_short(st_cat_text),
        "doc/compliance/st-binding-types.yml": _sha256_short(st_types_text),
        "doc/compliance/generated/st-binding-fb-pins.yml": _sha256_short(st_pins_text),
        "doc/compliance/generated/st-binding-native-gaps.yml": _sha256_short(st_gaps_text),
    }

    manifest: dict[str, object] = {
        "schema": "plcopen-self-declaration-v1",
        "package_tier": "#3a",
        "official_plcopen_certified": False,
        "logo_authorized": False,
        "disclaimer": DISCLAIMER,
        "totals": {
            "st_bound_fbs": len(st_fbs),
            "st_bound_pins": sum(len(pins) for pins in st_pins.values()),
            "st_unresolved_pins": 0,
            "st_missing_adapters": 0,
            "st_binding_types": len(st_types),
            "motion_basic_pins_total": (
                int(part1["basic_pins_total"])
                + int(part4["basic_pins_total"])
                + int(part5["basic_pins_total"])
            ),
            "motion_extended_pins_total": (
                int(part1["extended_pins_total"])
                + int(part4["extended_pins_total"])
                + int(part5["extended_pins_total"])
            ),
        },
        "authority_sha256_16": authority_digests,
        "suites": {
            "part1_v2": part1,
            "part4_v2": part4,
            "part5_v2": part5,
            "iec_61131_3_basic": iec_basic,
        },
        "vendor_extensions": [
            {
                "name": ext_name,
                "native_class": f"fb::{ext_cls}",
                "scope": "Native C++ project extension outside ST L2c standard denominator",
            }
            for ext_name, ext_cls in st_exts
        ],
        "excluded_specifications": [
            {
                "suite": "PLCopen Motion Part 6 (Fluid Power)",
                "coverage": "0/5 FBs",
                "reason": "Out of electromechanical motion-core scope; gated with zero placeholder facades",
            },
            {
                "suite": "PLCopen OOP Motion",
                "coverage": "0/6 interfaces, 0/34 methods",
                "reason": "IEC 61131-3 3rd-edition OOP layer is outside the L0-L7 ST subset",
            },
            {
                "suite": "PLCopen Safety",
                "coverage": "0 FBs",
                "reason": "Hard-gated per VISION and STO/SS1 integration boundary (no SIL/PL claims)",
            },
        ],
        "verified_evidence_files": evidence_files,
    }

    manifest_json = json.dumps(manifest, indent=2, ensure_ascii=False) + "\n"
    package_md = _render_markdown(manifest)
    return manifest, manifest_json, package_md


def verify_repository(
    root: pathlib.Path = ROOT,
    text_overrides: Mapping[str, str] | None = None,
    missing_paths: frozenset[str] = frozenset(),
) -> dict[str, object]:
    manifest, expected_json, expected_md = build_declaration_bundle(
        root=root, text_overrides=text_overrides, missing_paths=missing_paths
    )
    actual_json = _read_text(root, MANIFEST_REL, text_overrides, missing_paths)
    if actual_json != expected_json:
        raise SelfDeclarationError(
            f"Generated self-declaration artifact is stale: {MANIFEST_REL} "
            "(run: python tools/generate_plcopen_self_declaration.py --write)"
        )
    actual_md = _read_text(root, PACKAGE_MD_REL, text_overrides, missing_paths)
    if actual_md != expected_md:
        raise SelfDeclarationError(
            f"Generated self-declaration artifact is stale: {PACKAGE_MD_REL} "
            "(run: python tools/generate_plcopen_self_declaration.py --write)"
        )
    return manifest


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate or verify the #3a unsigned PLCopen self-declaration package."
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--check",
        action="store_true",
        help="Verify checked-in generated files match normative authorities (default).",
    )
    mode.add_argument(
        "--write",
        action="store_true",
        help="Write generated manifest JSON and supplier declaration Markdown.",
    )
    try:
        args = parser.parse_args(list(argv) if argv is not None else None)
    except SystemExit as exc:
        return int(exc.code) if isinstance(exc.code, int) else 2

    try:
        if args.write:
            manifest, manifest_json, package_md = build_declaration_bundle(ROOT)
            out_json = ROOT / MANIFEST_REL
            out_md = ROOT / PACKAGE_MD_REL
            out_json.parent.mkdir(parents=True, exist_ok=True)
            out_json.write_text(manifest_json, encoding="utf-8", newline="\n")
            out_md.write_text(package_md, encoding="utf-8", newline="\n")
            totals = manifest["totals"]
            print(
                f"Wrote #3a self-declaration package: fbs={totals['st_bound_fbs']} "
                f"pins={totals['st_bound_pins']}"
            )
            return 0

        manifest = verify_repository(ROOT)
        totals = manifest["totals"]
        print(
            f"#3a self-declaration package verified: fbs={totals['st_bound_fbs']} "
            f"pins={totals['st_bound_pins']} missing_adapters=0"
        )
        return 0
    except SelfDeclarationError as err:
        print(f"ERROR: {err}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
