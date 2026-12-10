"""Opt-in Playwright checks of the standalone PLCopen WebAssembly demo."""

import argparse
import csv
import json
import os
from pathlib import Path
import re
from shutil import copyfile
from tempfile import TemporaryDirectory

from playwright.sync_api import expect, sync_playwright


def io_value(page, address):
    return page.locator(f'[data-address="{address}"] output')


def readout(page, axis):
    return page.locator("#coord-" + axis)


def screenshot(page, folder, name):
    if folder is not None:
        page.screenshot(path=folder / f"{name}.png")


def check_default_trial(page, images):
    status = page.locator("#status")
    trial = page.get_by_role("button", name="一键试跑")
    expect(trial).to_be_enabled()
    expect(page.locator("#tick")).to_have_text("0")
    expect(io_value(page, "%IX0.2")).to_have_text("0")
    page.locator("#rate").select_option("32")
    trial.click()
    expect(status).to_have_text("工件循环完成")
    expect(io_value(page, "%IX0.2")).to_have_text("1")
    expect(io_value(page, "%QX0.2")).to_have_text("1")
    assert tuple(float(readout(page, axis).inner_text()) for axis in "xyz") == (22, 16, 18)
    screenshot(page, images, "offline-default-trial")
    page.reload()
    expect(status).to_have_text("就绪")


def check_editor_and_cycle(page, images):
    status = page.locator("#status")
    source = page.get_by_role("textbox", name="ST 源码")
    start = page.locator("#cell-start")
    part = page.locator("#cell-part")
    sample = source.input_value()

    invalid = "PROGRAM Main\nVAR A : INT; END_VAR\n(* 中文 *) Missing := 1;\nEND_PROGRAM"
    page.locator("#file").set_input_files({
        "name": "诊断.st", "mimeType": "text/plain", "buffer": invalid.encode(),
    })
    expect(source).to_have_value(invalid)
    page.locator("#compile").click()
    expect(status).to_have_text("编译失败")
    diagnostic = page.locator("#issues").get_by_role("button").first
    expect(diagnostic).to_contain_text("3:10")
    diagnostic.click()
    assert source.evaluate("el => el.value.slice(el.selectionStart, el.selectionStart + 7)") == "Missing"

    line = next(i for i, text in enumerate(sample.splitlines(), 1) if text.lstrip().startswith("ClampCmd :="))
    edited = sample.replace("18.0;", "27.0;")
    assert edited != sample
    source.fill(edited)
    expect(status).to_have_text("源码已修改")
    page.locator("#compile").click()
    expect(status).to_have_text("就绪")
    source.evaluate("(el, line) => { el.scrollTop = (line - 5) * parseFloat(getComputedStyle(el).lineHeight); }", line)
    breakpoint = page.locator(f'.gutter [data-line="{line}"]')
    breakpoint.click()
    expect(breakpoint).to_have_class(re.compile(r"\barmed\b"))
    page.get_by_role("tab", name="变量监视").click()
    part.click()
    expect(part).to_have_text("取出工件")
    start.click()
    expect(status).to_have_text("源码暂停")
    expect(page.locator(".gutter .statement-active")).to_have_text(str(line))
    expect(page.locator("#tick")).to_have_text("0")
    expect(page.get_by_role("row", name="ClampCmd FALSE", exact=True)).to_be_visible()
    page.locator("#step").click()
    expect(page.get_by_role("row", name="ClampCmd TRUE", exact=True)).to_be_visible()
    page.get_by_role("tab", name="I/O 监视").click()
    expect(io_value(page, "%QX0.0")).to_have_text("0")
    expect(page.locator("#tick")).to_have_text("0")
    breakpoint.click()
    expect(breakpoint).not_to_have_class(re.compile(r"\barmed\b"))
    page.locator("#cycle").click()
    expect(page.locator("#tick")).to_have_text("1")
    expect(io_value(page, "%QX0.0")).to_have_text("1")

    page.locator("#rate").select_option("4")
    page.locator("#run").click()
    page.wait_for_function("Number(document.querySelector('#coord-x').innerText) > 35")
    page.locator("#cell-stop").click()
    expect(status).to_have_text("循环已保持")
    expect(io_value(page, "%QX0.0")).to_have_text("1")
    expect(io_value(page, "%QX0.3")).to_have_text("1")
    page.locator("#rate").select_option("32")
    start.click()
    expect(status).to_have_text("工件循环完成")
    expect(io_value(page, "%QX0.0")).to_have_text("0")
    expect(io_value(page, "%IX0.4")).to_have_text("1")
    expect(io_value(page, "%QX0.2")).to_have_text("1")
    for axis, pos in (("x", "22.000"), ("y", "16.000"), ("z", "27.000")):
        expect(readout(page, axis)).to_have_text(pos)

    page.get_by_role("tab", name="信号时序").click()
    expect(page.locator("#signals")).to_be_visible()
    screenshot(page, images, "offline-cycle")
    page.get_by_role("button", name="俯视 XY").click()
    page.locator("#seek").press("Home")
    expect(readout(page, "x")).to_have_text("0.000")
    page.get_by_role("tab", name="I/O 监视").click()
    expect(io_value(page, "%QX0.2")).to_have_text("0")
    page.locator("#latest").click()
    expect(io_value(page, "%QX0.2")).to_have_text("1")
    with page.expect_download() as csv_download:
        page.get_by_role("button", name="导出 CSV").click()
    with csv_download.value.path().open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [int(row["tick"]) for row in rows] == list(range(len(rows)))
    assert [float(rows[-1][axis]) for axis in "xyz"] == [22, 16, 27]
    with page.expect_download() as st_download:
        page.get_by_role("button", name="保存 ST").click()
    assert st_download.value.path().read_text(encoding="utf-8") == edited

    page.once("dialog", lambda dialog: dialog.accept())
    page.locator("#restore").click()
    expect(status).to_have_text("就绪")
    assert source.input_value() == sample


def check_faults(page, images):
    status = page.locator("#status")
    start = page.locator("#cell-start")
    part = page.locator("#cell-part")
    reset_alarm = page.locator("#alarm-reset")
    clear = page.locator("#fault-clear")
    locate = page.locator("#alarm-locate")
    latest = page.locator("#latest")
    z = readout(page, "z")
    page.get_by_role("tab", name="I/O 监视").click()
    page.locator("#fault-jam").click()
    expect(page.locator("#fault-state")).to_contain_text("夹紧受阻")
    expect(page.locator("#compile")).to_be_enabled()
    expect(page.locator("#cell-trial")).to_be_disabled()
    part.click()
    start.click()
    expect(status).to_contain_text("101")
    expect(page.locator("#compile")).to_be_enabled()
    expect(page.locator("#cell-trial")).to_be_disabled()
    expect(io_value(page, "%QX0.4")).to_have_text("1")
    expect(io_value(page, "%IX0.3")).to_have_text("0")
    expect(io_value(page, "%QX0.1")).to_have_text("0")
    for axis in "xyz":
        expect(readout(page, axis)).to_have_text("0.000")
    before_reset = int(page.locator("#tick").inner_text())
    reset_alarm.click()
    page.wait_for_function("tick => Number(document.querySelector('#tick').textContent) > tick", arg=before_reset)
    expect(start).to_be_disabled()
    expect(status).to_contain_text("101")
    locate.click()
    expect(page.get_by_role("tab", name="信号时序")).to_have_attribute("aria-selected", "true")
    alarm_tick = re.search(r"第 (\d+) 拍", page.locator("#alarm-caption").inner_text())[1]
    expect(page.locator("#cursor")).to_contain_text(alarm_tick + " /")
    screenshot(page, images, "offline-fault-101")
    clear.click()
    expect(page.locator("#detail")).to_have_text("反馈已恢复，按报警复位")
    reset_alarm.click()
    expect(status).to_have_text("循环已保持")
    expect(z).to_have_text("0.000")
    latest.click()
    start.click()
    expect(status).to_have_text("工件循环完成")
    expect(z).to_have_text("18.000")

    page.locator("#reset").click()
    expect(status).to_have_text("就绪")
    page.get_by_role("tab", name="I/O 监视").click()
    page.locator("#rate").select_option("4")
    page.get_by_role("button", name="三维 XYZ").click()
    part.click()
    start.click()
    page.wait_for_function("Number(document.querySelector('#coord-x').innerText) > 35")
    page.locator("#fault-drop").click()
    expect(status).to_contain_text("102")
    expect(io_value(page, "%QX0.3")).to_have_text("1")
    expect(io_value(page, "%QX0.0")).to_have_text("1")
    expect(io_value(page, "%QX0.5")).to_have_text("1")
    expect(io_value(page, "%IX0.3")).to_have_text("0")
    expect(part).to_be_disabled()
    held_x = readout(page, "x").inner_text()
    locate.click()
    expect(page.locator("#alarm-caption")).to_contain_text("102")
    screenshot(page, images, "offline-fault-102")
    clear.click()
    expect(page.locator("#detail")).to_have_text("反馈已恢复，按报警复位")
    reset_alarm.click()
    expect(status).to_have_text("循环已保持")
    latest.click()
    expect(readout(page, "x")).to_have_text(held_x)
    page.get_by_role("tab", name="事件日志").click()
    events = page.locator("#events")
    expect(events).to_contain_text("%IX0.3 ClampClosed → 0")
    expect(events).to_contain_text("%IX0.5 ResetPulse → 1")
    expect(events).to_contain_text("%QX0.5 AlarmClampFeedback → 0")
    feedback_tick = events.locator("li").filter(has_text="%IX0.3 ClampClosed → 0").first.locator("time")
    alarm_tick = events.locator("li").filter(has_text="%QX0.5 AlarmClampFeedback → 1").first.locator("time")
    assert feedback_tick.inner_text() == alarm_tick.inner_text()
    page.locator("#rate").select_option("32")
    start.click()
    expect(status).to_have_text("工件循环完成")
    expect(z).to_have_text("18.000")


def check_machine_configuration(page, images):
    page.reload()
    state = page.locator("#status")
    expect(state).to_have_text("就绪")
    page.locator("#rate").select_option("32")
    config = page.get_by_role("button", name="机床配置")
    dialog = page.get_by_role("dialog", name="机床配置")
    apply_run = dialog.get_by_role("button", name="应用并运行")
    config.click()
    apply_run.click()
    expect(state).to_have_text("工件循环完成")
    expect(page.locator("#inspect-info")).to_contain_text("夹紧 60 拍到位")
    gantry = page.locator("#gantry")
    desktop = gantry.evaluate("canvas => canvas.toDataURL()")

    config.click()
    expect(dialog.get_by_label("X 行程")).to_have_value("114")
    dialog.get_by_label("X 行程").fill("0")
    apply_run.click()
    expect(dialog).to_be_visible()
    assert dialog.get_by_label("X 行程").evaluate("field => !field.validity.valid")
    dialog.get_by_label("X 行程").fill("130")
    dialog.get_by_label("Y 行程").fill("84")
    dialog.get_by_label("Z 行程").fill("36")
    dialog.get_by_label("工件宽度 X").fill("88")
    dialog.get_by_label("工件深度 Y").fill("60")
    dialog.get_by_label("夹具中心 Y").fill("42")
    screenshot(page, images, "offline-machine-settings")
    apply_run.click()
    expect(state).to_have_text("工件循环完成")
    expect(page.locator("#machine-travel")).to_have_text("行程 X130 · Y84 · Z36")
    page.get_by_role("tab", name="信号时序").click()
    expect(page.locator("#inspect-info")).to_contain_text("夹紧 35 拍到位 · 改前 60 拍到位")
    assert gantry.evaluate("canvas => canvas.toDataURL()") != desktop
    screenshot(page, images, "offline-machine-comparison")

    config.click()
    expect(dialog.get_by_label("工件宽度 X")).to_have_value("88")
    dialog.get_by_label("夹具中心 Y").fill("100")
    apply_run.click()
    expect(state).to_contain_text("101")
    expect(page.locator("#detail")).to_contain_text("夹爪够不到工件")
    expect(readout(page, "x")).to_have_text("0.000")
    page.get_by_role("tab", name="I/O 监视").click()
    expect(io_value(page, "%IX0.3")).to_have_text("0")
    expect(io_value(page, "%QX0.4")).to_have_text("1")

    config.click()
    dialog.get_by_role("button", name="恢复默认值").click()
    dialog.get_by_label("X 行程").fill("60")
    apply_run.click()
    expect(state).to_have_text("运行故障")
    expect(page.locator("#issues")).to_contain_text("ErrorID 2")
    page.get_by_role("tab", name="I/O 监视").click()
    expect(io_value(page, "%QX0.1")).to_have_text("0")
    assert 0 <= float(readout(page, "x").inner_text()) <= 60


def check_projects(page, images):
    page.reload()
    status = page.locator("#status")
    expect(status).to_have_text("就绪")
    source = page.get_by_role("textbox", name="ST 源码")
    save = page.get_by_role("button", name="保存工程")
    expect(save).to_be_enabled()
    expect(page.get_by_role("button", name="打开工程")).to_be_enabled()
    travel = page.locator("#machine-travel")
    tick = page.locator("#tick")
    machine = {"x": 130, "y": 84, "z": 36, "width": 88, "depth": 60,
               "left": 9, "right": 105, "fixtureY": 42}
    labels = ("X 行程", "Y 行程", "Z 行程", "工件宽度 X", "工件深度 Y",
              "左爪开位 X", "右爪开位 X", "夹具中心 Y")
    dialog = page.get_by_role("dialog", name="机床配置")
    page.get_by_role("button", name="机床配置").click()
    for label, value in zip(labels, machine.values(), strict=True):
        dialog.get_by_label(label, exact=True).fill(str(value))
    dialog.get_by_role("button", name="应用", exact=True).click()
    expect(travel).to_have_text("行程 X130 · Y84 · Z36")
    expect(status).to_have_text("就绪")

    edited = source.input_value().replace("18.0;", "27.0;")
    assert source.input_value() != edited
    source.fill(edited)
    expect(status).to_have_text("源码已修改")
    with page.expect_download() as saved:
        save.click()
    project_name = saved.value.suggested_filename
    assert project_name.endswith(".plcopen.json"), project_name
    data = saved.value.path().read_bytes()
    project = json.loads(data)
    assert project == {
        "format": "plcopen-gantry-project", "version": 1,
        "fileName": "龙门轮廓.st", "source": edited, "machine": machine,
    }

    page.reload()
    expect(status).to_have_text("就绪")
    expect(travel).to_have_text("行程 X114 · Y78 · Z32")
    expect(source).not_to_have_value(edited)

    def upload(content):
        page.locator("#project-file").set_input_files({
            "name": project_name, "mimeType": "application/json", "buffer": content,
        })

    with page.expect_file_chooser() as chosen:
        page.get_by_role("button", name="打开工程").click()
    chosen.value.set_files({"name": project_name, "mimeType": "application/json", "buffer": data})
    expect(source).to_have_value(edited)
    expect(status).to_have_text("就绪")
    expect(travel).to_have_text("行程 X130 · Y84 · Z36")
    expect(tick).to_have_text("0")
    page.get_by_role("button", name="机床配置").click()
    for label, value in zip(labels, machine.values(), strict=True):
        expect(dialog.get_by_label(label, exact=True)).to_have_value(str(value))
    dialog.get_by_role("button", name="关闭").click()
    page.locator("#rate").select_option("32")
    expect(page.locator("#cell-trial")).to_be_enabled()
    page.locator("#cell-trial").click()
    expect(status).to_have_text("工件循环完成")
    for axis, position in (("x", "22.000"), ("y", "16.000"), ("z", "27.000")):
        expect(readout(page, axis)).to_have_text(position)
    expect(page.locator("#inspect-info")).to_contain_text("夹紧 35 拍到位")
    screenshot(page, images, "offline-project-restored")

    completed_tick = tick.inner_text()
    invalid_projects = (b"{ invalid JSON", json.dumps({**project, "version": 2}).encode(),
                        json.dumps({**project, "machine": {**machine, "x": 0}}).encode())
    for invalid in invalid_projects:
        previous_detail = page.locator("#detail").inner_text()
        upload(invalid)
        expect(status).to_have_text("工程打开失败")
        expect(page.locator("#detail")).not_to_have_text(previous_detail)
        expect(source).to_have_value(edited)
        expect(travel).to_have_text("行程 X130 · Y84 · Z36")
        expect(tick).to_have_text(completed_tick)

    draft = "(* 未保存的修改 *)\n" + edited
    source.fill(draft)
    expect(status).to_have_text("源码已修改")
    alternate = {**project, "machine": {**machine, "x": 150}}
    page.once("dialog", lambda confirmation: confirmation.dismiss())
    with page.expect_event("dialog") as cancelled:
        upload(json.dumps(alternate).encode())
    assert cancelled.value.type == "confirm"
    expect(page.get_by_role("button", name="打开工程")).to_be_enabled()
    expect(source).to_have_value(draft)
    expect(travel).to_have_text("行程 X130 · Y84 · Z36")
    expect(status).to_have_text("源码已修改")

    invalid_st = "PROGRAM Main\nVAR A : INT; END_VAR\nMissing := 1;\nEND_PROGRAM"
    page.once("dialog", lambda confirmation: confirmation.accept())
    upload(json.dumps({**project, "source": invalid_st}).encode())
    expect(source).to_have_value(invalid_st)
    expect(status).to_have_text("编译失败")
    expect(travel).to_have_text("行程 X130 · Y84 · Z36")
    expect(page.locator("#issues")).to_contain_text("Missing")
    assert not source.evaluate("editor => editor.readOnly")


def check_example_projects(page, images):
    projects = Path(__file__).with_name("projects")
    baseline = {"x": 114, "y": 78, "z": 32, "width": 88, "depth": 54,
                "left": 9, "right": 105, "fixtureY": 37}
    examples = (
        ("normal-machining", baseline, "工件循环完成"),
        ("clamp-timeout", {**baseline, "fixtureY": 74}, re.compile("报警 101")),
        ("travel-limit", {**baseline, "x": 60}, "运行故障"),
    )
    labels = ("X 行程", "Y 行程", "Z 行程", "工件宽度 X", "工件深度 Y",
              "左爪开位 X", "右爪开位 X", "夹具中心 Y")

    def signal_tick(edge):
        entry = page.locator("#events li").filter(has_text=edge)
        expect(entry).to_have_count(1)
        return int(entry.locator("time").text_content().split()[-1])

    for name, machine, terminal_status in examples:
        path = projects / f"{name}.plcopen.json"
        project = json.loads(path.read_text(encoding="utf-8"))
        assert project["machine"] == machine
        page.reload()
        status = page.locator("#status")
        expect(status).to_have_text("就绪")
        page.locator("#open-examples").click()
        example_dialog = page.locator("#example-dialog")
        expect(example_dialog).to_be_visible()
        example_dialog.locator(f'button[data-example="{name}"]').click()
        expect(example_dialog).to_be_hidden()
        expect(page.get_by_role("textbox", name="ST 源码")).to_have_value(project["source"])
        expect(status).to_have_text("就绪")
        expect(page.locator("#tick")).to_have_text("0")
        expect(io_value(page, "%IX0.2")).to_have_text("0")
        expect(page.locator("#cell-trial")).to_be_enabled()

        page.get_by_role("button", name="机床配置").click()
        dialog = page.get_by_role("dialog", name="机床配置")
        for label, value in zip(labels, machine.values(), strict=True):
            expect(dialog.get_by_label(label, exact=True)).to_have_value(str(value))
        dialog.get_by_role("button", name="关闭").click()
        page.locator("#rate").select_option("32")
        page.locator("#cell-trial").click()
        expect(status).to_have_text(terminal_status)
        if name == "travel-limit":
            expect(page.locator("#issues")).to_contain_text("ErrorID 2")
            screenshot(page, images, "offline-example-travel-limit-diagnostic")

        page.get_by_role("tab", name="I/O 监视").click()
        xyz = tuple(float(readout(page, axis).inner_text()) for axis in "xyz")
        expect(io_value(page, "%IX0.2")).to_have_text("1")
        expect(io_value(page, "%QX0.1")).to_have_text("0")
        expect(io_value(page, "%QX0.2")).to_have_text("1" if name == "normal-machining" else "0")
        expect(io_value(page, "%QX0.4")).to_have_text("1" if name == "clamp-timeout" else "0")
        if name == "normal-machining":
            assert xyz == (22, 16, 18)
            expect(io_value(page, "%IX0.4")).to_have_text("1")
            expect(page.locator("#inspect-info")).to_contain_text("夹紧 35 拍到位")
        elif name == "clamp-timeout":
            assert xyz == (0, 0, 0)
            expect(page.locator("#compile")).to_be_enabled()
            expect(page.locator("#cell-trial")).to_be_disabled()
            expect(io_value(page, "%QX0.0")).to_have_text("1")
            expect(io_value(page, "%IX0.3")).to_have_text("0")
        else:
            assert 0 <= xyz[0] <= 60
            expect(page.locator("#compile")).to_be_enabled()
            expect(page.locator("#cell-trial")).to_be_disabled()

        page.get_by_role("tab", name="事件日志").click()
        clamp_tick = signal_tick("%QX0.0 ClampCmd → 1")
        if name == "clamp-timeout":
            alarm_tick = signal_tick("%QX0.4 AlarmClampTimeout → 1")
            assert alarm_tick - clamp_tick == 250
            page.get_by_role("button", name="定位时序").click()
            expect(page.locator("#cursor")).to_contain_text(f"{alarm_tick} /")
            print(f"{name}: ClampCmd={clamp_tick}, AlarmClampTimeout={alarm_tick}, XYZ={xyz}")
        else:
            closed_tick = signal_tick("%IX0.3 ClampClosed → 1")
            contour_on = signal_tick("%QX0.1 ContourActive → 1")
            contour_off = signal_tick("%QX0.1 ContourActive → 0")
            assert closed_tick - clamp_tick == 35
            assert closed_tick <= contour_on < contour_off
            page.get_by_role("tab", name="信号时序").click()
            print(f"{name}: ClampClosed={closed_tick}, ContourActive={contour_on}..{contour_off}, XYZ={xyz}")
        expect(page.locator("#signals")).to_be_visible()
        screenshot(page, images, f"offline-example-{name}")


def check_equipment_model(page, images):
    page.reload()
    status = page.locator("#status")
    expect(status).to_have_text("就绪")
    source = page.get_by_role("textbox", name="ST 源码")
    project = Path(__file__).with_name("projects") / "normal-machining.plcopen.json"
    page.locator("#project-file").set_input_files(project)
    expect(source).to_have_value(json.loads(project.read_text(encoding="utf-8"))["source"])
    expect(page.locator("#open-model")).to_be_enabled()
    page.locator("#rate").select_option("32")

    dialog = page.locator("#model-dialog")
    page.locator("#open-model").click()
    expect(dialog).to_be_visible()

    def model_field(name):
        return dialog.locator(f'#model-form [name="{name}"]')

    expect(model_field("partX")).to_have_value("57")
    expect(model_field("partBit")).to_have_value("2")
    page.locator("#model-placement").select_option("part")
    canvas = page.locator("#model-canvas")
    expect(canvas).to_be_visible()
    bounds = canvas.bounding_box()
    canvas.click(position={"x": bounds["width"] * 0.28, "y": bounds["height"] * 0.30})
    expect(model_field("partX")).not_to_have_value("57")

    placement = {
        "partX": 60, "partY": 37,
        "partSensorX": 59, "partSensorY": 37,
        "closedSensorX": 6, "closedSensorY": 42,
        "openSensorX": 108, "openSensorY": 42,
    }
    fixture = {"left": 9, "right": 105, "fixtureY": 42}
    bindings = {"partBit": 6, "closedBit": 7, "openBit": 4, "clampBit": 6}
    for name, value in {**placement, **fixture}.items():
        model_field(name).fill(str(value))
    for name, value in bindings.items():
        model_field(name).select_option(str(value))
    screenshot(page, images, "offline-equipment-placement")
    page.locator("#model-run").click()
    expect(dialog).to_be_hidden()
    expect(status).to_have_text("工件循环完成")
    for axis, position in (("x", "22.000"), ("y", "16.000"), ("z", "18.000")):
        expect(readout(page, axis)).to_have_text(position)
    for symbol, address in (("PartPresent", "%IX0.6"), ("ClampClosed", "%IX0.7"),
                            ("ClampOpened", "%IX0.4"), ("ClampCmd", "%QX0.6")):
        assert re.search(rf"\b{symbol}\s+AT\s+{re.escape(address)}\s*:", source.input_value())
    page.get_by_role("tab", name="I/O 监视").click()
    expect(io_value(page, "%IX0.6")).to_have_text("1")
    expect(io_value(page, "%IX0.4")).to_have_text("1")
    page.get_by_role("tab", name="事件日志").click()
    for edge in ("%IX0.6 PartPresent → 1", "%IX0.7 ClampClosed → 1", "%QX0.6 ClampCmd → 1"):
        expect(page.locator("#events")).to_contain_text(edge)
    page.get_by_role("tab", name="信号时序").click()
    screenshot(page, images, "offline-equipment-mapped-cycle")

    with page.expect_download() as saved:
        page.locator("#save-project").click()
    payload = saved.value.path().read_bytes()
    saved_project = json.loads(payload)
    assert saved_project["model"] == {**placement, **bindings}
    assert {field: saved_project["machine"][field] for field in fixture} == fixture

    page.reload()
    expect(status).to_have_text("就绪")
    page.locator("#project-file").set_input_files({
        "name": saved.value.suggested_filename, "mimeType": "application/json", "buffer": payload,
    })
    expect(source).to_have_value(saved_project["source"])
    expect(page.locator("#open-model")).to_be_enabled()
    page.locator("#open-model").click()
    for name, value in {**placement, **fixture, **bindings}.items():
        expect(model_field(name)).to_have_value(str(value))

    model_field("partSensorX").fill("200")
    model_field("partSensorY").fill("200")
    page.locator("#model-run").click()
    expect(status).to_have_text("等待工件到位")
    expect(page.locator("#cell-part")).to_have_text("取出工件")
    page.get_by_role("tab", name="I/O 监视").click()
    expect(io_value(page, "%IX0.6")).to_have_text("0")
    expect(io_value(page, "%QX0.6")).to_have_text("0")
    for axis in "xyz":
        expect(readout(page, axis)).to_have_text("0.000")
    screenshot(page, images, "offline-equipment-sensor-miss")


def installed_chrome():
    for variable in ("ProgramFiles", "LOCALAPPDATA", "ProgramFiles(x86)"):
        if directory := os.getenv(variable):
            browser = Path(directory) / "Google/Chrome/Application/chrome.exe"
            if browser.is_file():
                return browser
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--html", required=True, type=Path)
    parser.add_argument("--chrome", type=Path, help="Optional Chromium executable")
    parser.add_argument("--screenshots", type=Path, help="Optional directory for screenshots")
    args = parser.parse_args()
    if not args.html.is_file():
        parser.error(f"HTML does not exist: {args.html}")
    if args.screenshots is not None:
        args.screenshots.mkdir(parents=True, exist_ok=True)

    with TemporaryDirectory(prefix="plcopen-offline-") as directory, sync_playwright() as playwright:
        isolated = Path(directory) / "三轴龙门.html"
        copyfile(args.html, isolated)
        endpoint = isolated.as_uri()
        chromium = args.chrome or installed_chrome()
        browser = playwright.chromium.launch(
            executable_path=chromium,
            headless=True,
            args=["--disable-background-networking"],
        )
        page = browser.new_page(
            offline=True, service_workers="block",
            viewport={"width": 1440, "height": 900}, accept_downloads=True,
        )
        page.set_default_timeout(10_000)
        expect.set_options(timeout=10_000)
        requests, errors = [], []
        page.context.on("request", lambda request: requests.append(request.url))
        page.context.route(re.compile(r"^https?://"), lambda route: route.abort())
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.goto(endpoint)
        try:
            expect(page.locator("#status")).to_have_text("就绪", timeout=20_000)
        except AssertionError as exc:
            raise AssertionError(
                f"{exc}\nStartup detail: {page.locator('#detail').inner_text()}\n"
                f"Page errors: {errors}\nRequests: {requests}"
            ) from exc
        check_default_trial(page, args.screenshots)
        check_editor_and_cycle(page, args.screenshots)
        check_faults(page, args.screenshots)
        check_machine_configuration(page, args.screenshots)
        check_projects(page, args.screenshots)
        check_example_projects(page, args.screenshots)
        check_equipment_model(page, args.screenshots)
        page.set_viewport_size({"width": 390, "height": 840})
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth")
        unexpected = [url for url in requests if url != endpoint and not url.startswith(("blob:", "data:"))]
        assert not unexpected, unexpected
        assert not errors, errors
        browser.close()
    print("PASS: offline file://, ST debugging, cycle/CSV, faults 101 and 102, "
          "machine configuration, project round-trip, one-click trials and equipment modelling.")


if __name__ == "__main__":
    main()
