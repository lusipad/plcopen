"""Local PLCopen ST editor, debugger and software motion workbench."""

import argparse
import csv
import os
from pathlib import Path
import queue
import re
import tkinter as tk
from tkinter import filedialog, font, messagebox, ttk

if __package__:
    from .client import Runner
    from .trajectory import TrajectoryView
else:
    from client import Runner
    from trajectory import TrajectoryView


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
MAX_CYCLES = 10_000
KEYWORDS = re.compile(
    r"\(\*.*?(?:\*\)|\Z)|//[^\n]*|'(?:\$[\s\S]|[^'])*'|"
    r"\b(?:PROGRAM|END_PROGRAM|VAR(?:_INPUT|_OUTPUT|_IN_OUT|_TEMP|_CONSTANT)?|END_VAR|"
    r"IF|THEN|ELSIF|ELSE|END_IF|CASE|OF|END_CASE|FOR|TO|DO|BY|END_FOR|WHILE|END_WHILE|"
    r"REPEAT|UNTIL|END_REPEAT|RETURN|TRUE|FALSE|AND|OR|NOT|BOOL|INT|DINT|LREAL|REAL|"
    r"GROUP_REF|AXIS_REF|MC_\w+)\b", re.IGNORECASE | re.DOTALL,
)


def find_runner():
    for build in ("build", "build-sync"):
        for config in ("Release", "Debug", "RelWithDebInfo", ""):
            for name in ("plcopen_st_workbench_runner.exe", "plcopen_st_workbench_runner"):
                path = ROOT / build / "core" / config / name
                if path.is_file():
                    return path
    return None


class Workbench:
    def __init__(self, root, executable, initial_path=None):
        self.root = root
        self.executable = executable
        self.path = None
        self.saved = ""
        self.client = None
        self.pending = ""
        self.next_action = None
        self.running = False
        self.breakpoint = 0
        self.tick = 0
        self.samples = []
        self.highlight_job = None
        self.status = tk.StringVar(value="待编译")
        self.filename = tk.StringVar()
        self.position = tk.StringVar()
        self.cycle = tk.StringVar(value="周期 0")
        self.message = tk.StringVar(value="就绪")
        self._layout()
        self._bindings()
        source_path = initial_path or HERE / "example.st"
        self.replace_source(source_path.read_text(encoding="utf-8-sig"), initial_path)
        self.root.after(25, self.poll)

    def _layout(self):
        root = self.root
        root.title("PLCopen · ST 仿真工作台")
        scale = root.winfo_fpixels("1i") / 96
        width = min(round(1220 * scale), int(root.winfo_screenwidth() * 0.9))
        height = min(round(800 * scale), int(root.winfo_screenheight() * 0.9))
        root.geometry(f"{width}x{height}")
        root.minsize(min(860, width), min(590, height))
        style = ttk.Style(root)
        style.theme_use("clam")
        family = "Microsoft YaHei UI" if os.name == "nt" else "sans-serif"
        ui_font = (family, 10)
        style.configure(".", font=ui_font, background="#edf1f2", foreground="#243643")
        style.configure("TButton", width=0, padding=(8, 4))
        style.configure("Treeview", font=ui_font, rowheight=font.Font(root, font=ui_font).metrics("linespace") + 6)
        style.configure("Run.TButton", background="#126755", foreground="white")
        style.map("Run.TButton", background=[("active", "#0c5647"), ("disabled", "#adc2bb")],
                  foreground=[("disabled", "#414f4b")])
        style.configure("Title.TLabel", font=(family, 16, "bold"), foreground="#162e39")
        style.configure("Section.TLabel", font=(family, 11, "bold"), foreground="#183541")
        style.configure("State.TLabel", foreground="#116855", font=(family, 10, "bold"))
        root.columnconfigure(0, weight=1)
        root.rowconfigure(2, weight=1)

        header = ttk.Frame(root, padding=(16, 10, 16, 4))
        header.grid(row=0, column=0, sticky="ew")
        header.columnconfigure(0, weight=1)
        ttk.Label(header, text="PLCopen ST 工作台", style="Title.TLabel").grid(row=0, column=0, sticky="ew")
        files = ttk.Frame(header)
        files.grid(row=0, column=1, sticky="e")

        bar = ttk.Frame(root, padding=(16, 6, 16, 8))
        bar.grid(row=1, column=0, sticky="ew")
        self.buttons = {}
        for label, command in [
            ("编译", lambda: self.compile()), ("运行", lambda: self.act("run")),
            ("暂停", self.pause), ("语句单步", lambda: self.act("step")),
            ("周期单步", lambda: self.act("cycle")), ("重置", lambda: self.compile()),
        ]:
            button = ttk.Button(bar, text=label, command=command,
                                style="Run.TButton" if label == "运行" else "TButton")
            button.pack(side="left", padx=(0, 4))
            self.buttons[label] = button
        for label, command in [("导出 CSV", self.export), ("保存 ST", self.save), ("打开 ST", self.open_file)]:
            button = ttk.Button(files, text=label, command=command)
            button.pack(side="right", padx=(4, 0))
            self.buttons[label] = button
        ttk.Label(bar, textvariable=self.cycle).pack(side="right")
        ttk.Label(bar, textvariable=self.status, style="State.TLabel").pack(side="right", padx=10)

        split = ttk.Panedwindow(root, orient="horizontal")
        split.grid(row=2, column=0, sticky="nsew", padx=14)
        left = ttk.Frame(split, padding=(0, 0, 8, 0))
        right = ttk.Frame(split, padding=(8, 0, 0, 0))
        split.add(left, weight=5)
        split.add(right, weight=6)
        left.columnconfigure(0, weight=1)
        left.rowconfigure(1, weight=1)
        top = ttk.Frame(left)
        top.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        top.columnconfigure(0, weight=1)
        ttk.Label(top, textvariable=self.filename, style="Section.TLabel").grid(row=0, column=0, sticky="ew")
        self.break_button = ttk.Button(top, text="当前行断点  F9", command=self.toggle_break)
        self.break_button.grid(row=0, column=1, sticky="e")

        editor = tk.Frame(left, bg="#192a37")
        editor.grid(row=1, column=0, sticky="nsew")
        editor.grid_columnconfigure(1, weight=1)
        editor.grid_rowconfigure(0, weight=1)
        self.gutter = tk.Canvas(editor, width=49, bg="#203442", highlightthickness=0)
        self.gutter.grid(row=0, column=0, sticky="ns")
        self.text = tk.Text(editor, wrap="none", undo=True, maxundo=150, width=35, height=16,
                            padx=8, pady=8, font=("Consolas", 11), bg="#162733", fg="#e5eff4",
                            insertbackground="white", selectbackground="#335d73", relief="flat",
                            highlightthickness=0)
        self.text.grid(row=0, column=1, sticky="nsew")
        scroll = ttk.Scrollbar(editor, command=self.text.yview)
        scroll.grid(row=0, column=2, sticky="ns")
        def scroll_editor(first, last):
            scroll.set(first, last)
            self.redraw_gutter()
        self.text.configure(yscrollcommand=scroll_editor)
        horizontal = ttk.Scrollbar(editor, orient="horizontal", command=self.text.xview)
        horizontal.grid(row=1, column=1, sticky="ew")
        self.text.configure(xscrollcommand=horizontal.set)
        self.text.tag_configure("keyword", foreground="#8cd7fd")
        self.text.tag_configure("comment", foreground="#9bb8a9")
        self.text.tag_configure("string", foreground="#e7c291")
        self.text.tag_configure("paused", background="#345043")
        self.text.tag_configure("diagnostic", background="#693d42")
        self.text.tag_raise("sel")
        diagnostic_header = ttk.Frame(left)
        diagnostic_header.grid(row=2, column=0, sticky="ew", pady=(6, 3))
        ttk.Label(diagnostic_header, text="诊断", style="Section.TLabel").pack(side="left")
        ttk.Label(diagnostic_header, textvariable=self.position).pack(side="right")
        self.diagnostic_list = tk.Listbox(left, height=3, relief="flat", bg="#fafbfc",
                                          fg="#88403d", font=("Segoe UI", 9), selectmode="browse",
                                          exportselection=False, highlightthickness=0)
        self.diagnostic_list.grid(row=3, column=0, sticky="ew")
        self.diagnostics = []

        right.columnconfigure(0, weight=1)
        right.rowconfigure(0, weight=1)
        self.plot = TrajectoryView(right)
        self.plot.grid(row=0, column=0, sticky="nsew")
        ttk.Label(right, text="变量观察", style="Section.TLabel").grid(row=1, column=0, sticky="w", pady=(9, 4))
        monitor = ttk.Frame(right)
        monitor.grid(row=2, column=0, sticky="ew")
        self.watch = ttk.Treeview(monitor, columns=("name", "value"), show="headings", height=4)
        for col, label in (("name", "变量"), ("value", "当前值")):
            self.watch.heading(col, text=label, anchor="w")
            self.watch.column(col, width=120, minwidth=55, anchor="w")
        ys = ttk.Scrollbar(monitor, command=self.watch.yview)
        self.watch.configure(yscrollcommand=ys.set)
        self.watch.pack(side="left", fill="x", expand=True)
        ys.pack(side="left", fill="y")
        ttk.Label(root, textvariable=self.message, padding=(15, 6), anchor="w").grid(row=3, column=0, sticky="ew")

    def _bindings(self):
        self.text.bind("<<Modified>>", self.modified)
        self.text.bind("<Configure>", lambda _e: self.redraw_gutter())
        self.text.bind("<KeyRelease>", lambda _e: self.update_pos())
        self.text.bind("<ButtonRelease-1>", lambda _e: self.update_pos())
        self.gutter.bind("<Button-1>", lambda e: self.toggle_break(int(self.text.index(f"@0,{e.y}").split(".")[0])))
        self.diagnostic_list.bind("<<ListboxSelect>>", self.select_diagnostic)
        for key, callback in [("<F5>", lambda: self.act("run")), ("<F9>", self.toggle_break),
                              ("<F10>", lambda: self.act("step")), ("<Control-o>", self.open_file),
                              ("<Control-s>", self.save), ("<Control-Shift-S>", lambda: self.save(True))]:
            self.root.bind(key, lambda _e, fn=callback: (fn(), "break")[1])
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def source(self):
        return self.text.get("1.0", "end-1c")

    def replace_source(self, source, path):
        self.detach()
        self.path, self.saved = path, source
        self.text.delete("1.0", "end")
        self.text.insert("1.0", source)
        self.text.mark_set("insert", "1.0")
        self.text.edit_reset()
        self.text.edit_modified(False)
        self.breakpoint = 0
        self.clear_results()
        self.status.set("待编译")
        self.message.set("在行号栏设置断点，按 F5 编译并运行。")
        self.update_name()
        self.colorize()
        self.update_pos()
        self.refresh_buttons()

    def update_name(self):
        name = self.path.name if self.path else "示例.st"
        self.filename.set(name + ("  •" if self.source() != self.saved else ""))

    def update_pos(self):
        line, col = self.text.index("insert").split(".")
        self.position.set(f"第 {line} 行 · 第 {int(col)+1} 列")

    def modified(self, _event):
        if not self.text.edit_modified():
            return
        self.text.edit_modified(False)
        self.detach()
        self.status.set("待编译")
        self.message.set("源码已修改；重新编译后运行。")
        self.breakpoint = 0
        self.clear_results()
        self.update_name()
        self.redraw_gutter()
        if self.highlight_job:
            self.root.after_cancel(self.highlight_job)
        self.highlight_job = self.root.after(120, self.colorize)
        self.refresh_buttons()

    def colorize(self):
        self.highlight_job = None
        for tag in ("keyword", "comment", "string"):
            self.text.tag_remove(tag, "1.0", "end")
        for token in KEYWORDS.finditer(self.source()):
            word = token.group()
            tag = "comment" if word.startswith(("(*", "//")) else "string" if word.startswith("'") else "keyword"
            self.text.tag_add(tag, f"1.0+{token.start()}c", f"1.0+{token.end()}c")

    def redraw_gutter(self):
        self.gutter.delete("all")
        idx = self.text.index("@0,0")
        while info := self.text.dlineinfo(idx):
            number = int(idx.split(".")[0])
            y = info[1] + info[3] / 2
            self.gutter.create_text(43, y, text=str(number), anchor="e", fill="#aac0cb", font=("Consolas", 9))
            if number == self.breakpoint:
                self.gutter.create_oval(5, y-4, 13, y+4, fill="#fa8c82", outline="")
            idx = self.text.index(f"{number+1}.0")
            if int(idx.split(".")[0]) <= number:
                break

    def show_line(self, line, tag):
        self.text.tag_remove(tag, "1.0", "end")
        if line:
            self.text.tag_add(tag, f"{line}.0", f"{line}.end+1c")
            self.text.see(f"{line}.0")

    def errors(self, items):
        self.diagnostics = []
        self.diagnostic_list.delete(0, "end")
        lines = self.source().split("\n") if items else []
        for d in items:
            line, col = d.get("line", 0), d.get("column", 0)
            # The ST compiler reports one-based UTF-8 byte columns. Tk displays characters.
            if 0 < line <= len(lines) and col > 0:
                prefix = lines[line - 1].encode("utf-8")[:col - 1]
                col = len(prefix.decode("utf-8", errors="ignore")) + 1
            self.diagnostics.append({**d, "column": col})
            self.diagnostic_list.insert("end", (f"{line}:{col}  " if line else "") + str(d["message"]))
        self.show_line(items[0].get("line", 0) if items else 0, "diagnostic")

    def select_diagnostic(self, _event):
        selection = self.diagnostic_list.curselection()
        if selection:
            d = self.diagnostics[selection[0]]
            if line := d.get("line"):
                self.show_line(line, "diagnostic")
                self.text.mark_set("insert", f"{line}.0+{max(0, d.get('column', 1)-1)}c")
                self.update_pos()

    def clear_results(self):
        self.tick = 0
        self.cycle.set("周期 0")
        self.samples = []
        self.plot.set_samples([])
        self.watch.delete(*self.watch.get_children())
        self.errors([])
        self.show_line(0, "paused")

    def detach(self):
        if self.client:
            self.client.close()
        self.client = None
        self.pending = ""
        self.next_action = None
        self.running = False

    def compile(self, action=None):
        self.detach()
        self.clear_results()
        if not self.executable:
            self.executable = find_runner()
        try:
            if not self.executable:
                raise FileNotFoundError("请构建 plcopen_st_workbench_runner，或使用 --runner 指定路径。")
            self.client = Runner(self.executable, self.source())
        except OSError as exc:
            self.errors([{"message": str(exc)}])
            self.status.set("启动失败")
            self.refresh_buttons()
            return
        self.pending, self.next_action = "compile", action
        self.status.set("编译中")
        self.message.set("正在编译当前编辑器里的 ST 程序。")
        self.refresh_buttons()

    def command(self, command):
        try:
            self.client.send(command)
            self.pending = command
        except (OSError, ValueError) as exc:
            self.detach()
            self.errors([{"message": str(exc)}])
            self.status.set("运行器已退出")
        self.refresh_buttons()

    def act(self, action):
        if not self.client:
            self.compile(action)
        elif not self.pending and self.tick < MAX_CYCLES:
            self.show_line(0, "paused")
            self.running = action == "run"
            self.status.set("运行中" if self.running else "单步")
            self.command("step" if action == "step" else f"scan {min(16 if self.running else 1, MAX_CYCLES-self.tick)}")

    def pause(self):
        self.running = False
        self.status.set("已暂停")
        self.refresh_buttons()

    def toggle_break(self, line=None):
        if self.pending or self.running:
            return
        if line is None:
            line = int(self.text.index("insert").split(".")[0])
        self.breakpoint = 0 if self.breakpoint == line else line
        self.redraw_gutter()
        if self.client:
            self.command(f"break {self.breakpoint}")
        self.message.set(f"断点设在第 {self.breakpoint} 行。" if self.breakpoint else "已清除断点。")

    def poll(self):
        if self.client:
            try:
                response = self.client.replies.get_nowait()
            except queue.Empty:
                pass
            else:
                if response is None:
                    code = self.client.process.returncode
                    self.detach()
                    self.status.set("运行器已退出")
                    self.errors([{"message": f"运行器意外退出（退出码 {code}）。重新编译可启动新会话。"}])
                    self.message.set("详见编辑器下方的诊断。")
                else:
                    self.on_reply(response)
                self.refresh_buttons()
        self.root.after(16, self.poll)

    def update_results(self, response, initial):
        self.tick = response["tick"]
        self.cycle.set(f"周期 {self.tick}")
        if response.get("samples"):
            self.samples.extend(response["samples"])
            self.plot.set_samples(self.samples)
        elif initial and "xyz" in response:
            self.samples = [[self.tick, *response["xyz"]]]
            self.plot.set_samples(self.samples)
        for name, value in response.get("watch", {}).items():
            if isinstance(value, bool):
                value = "TRUE" if value else "FALSE"
            elif isinstance(value, float):
                value = f"{value:.8g}"
            if self.watch.exists(name):
                self.watch.set(name, "value", value)
            else:
                self.watch.insert("", "end", iid=name, values=(name, value))

    def on_reply(self, response):
        cmd, self.pending = self.pending, ""
        if "tick" in response:
            self.update_results(response, cmd == "compile" and response["ok"])
        if not response["ok"] or response.get("state") == "fault":
            self.running, self.next_action = False, None
            self.errors(response.get("diagnostics") or [{"message": "运行器未返回诊断内容"}])
            if cmd.startswith("break ") and cmd != "break 0" and response.get("state") != "fault":
                self.breakpoint = 0
                self.redraw_gutter()
                self.command("break 0")
                self.status.set("断点无效")
            else:
                self.detach()
                self.status.set("编译失败" if cmd == "compile" else "运行故障")
            self.message.set("详见编辑器下方的诊断。")
            return
        if cmd == "compile" and self.breakpoint:
            self.command(f"break {self.breakpoint}")
            return
        if self.next_action:
            action, self.next_action = self.next_action, None
            self.act(action)
        elif cmd.startswith("break "):
            if self.status.get() != "断点无效":
                self.status.set("就绪" if not self.tick else "已暂停")
        elif self.tick >= MAX_CYCLES:
            self.running = False
            self.status.set("达到周期上限")
            self.message.set(f"本次已运行 {MAX_CYCLES} 周期。点击重置可从第 0 拍重新开始。")
        elif response.get("state") == "paused" and (line := response.get("line")):
            self.running = False
            self.show_line(line, "paused")
            self.status.set("源码暂停")
            self.message.set(f"暂停在第 {line} 行；可单步或按 F5 继续。")
        elif self.running:
            self.act("run")
        else:
            self.status.set("已编译" if cmd == "compile" else "已暂停")
            self.message.set("可开始运行，或逐语句、逐周期检查。" if cmd == "compile" else "可继续调试或导出当前坐标。")

    def refresh_buttons(self):
        for key in ("运行", "周期单步", "语句单步"):
            self.buttons[key].state(["disabled" if self.pending or self.running or self.tick >= MAX_CYCLES else "!disabled"])
        self.buttons["暂停"].state(["!disabled" if self.running else "disabled"])
        self.break_button.state(["disabled" if self.pending or self.running else "!disabled"])
        self.buttons["导出 CSV"].state(["!disabled" if self.samples else "disabled"])

    def save(self, save_as=False):
        dest = None if save_as else self.path
        if not dest:
            selected = filedialog.asksaveasfilename(parent=self.root, defaultextension=".st",
                initialfile=self.path.name if self.path else "simulation.st", filetypes=[("ST 程序", "*.st")])
            if not selected:
                return False
            dest = Path(selected)
        source = self.source()
        try:
            dest.write_text(source, encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("保存失败", str(exc), parent=self.root)
            return False
        self.path, self.saved = dest, source
        self.update_name()
        return True

    def confirm_discard(self):
        if self.source() == self.saved:
            return True
        answer = messagebox.askyesnocancel("保存 ST", "是否先保存对当前程序的修改？", parent=self.root)
        return answer is not None and (not answer or self.save())

    def open_file(self):
        selected = filedialog.askopenfilename(parent=self.root, filetypes=[("ST 程序", "*.st"), ("所有文件", "*")])
        if not selected or not self.confirm_discard():
            return
        try:
            path = Path(selected)
            self.replace_source(path.read_text(encoding="utf-8-sig"), path)
        except (OSError, UnicodeError) as exc:
            messagebox.showerror("打开失败", str(exc), parent=self.root)

    def export(self):
        selected = filedialog.asksaveasfilename(parent=self.root, defaultextension=".csv",
            initialfile="trace.csv", filetypes=[("坐标 CSV", "*.csv")])
        if selected:
            try:
                with open(selected, "w", newline="", encoding="utf-8") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(("tick", "x", "y", "z"))
                    writer.writerows(self.samples)
                self.message.set(f"已导出 {len(self.samples)} 拍坐标。")
            except OSError as exc:
                messagebox.showerror("导出失败", str(exc), parent=self.root)

    def close(self):
        if self.confirm_discard():
            self.detach()
            self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", nargs="?", type=Path, help="要打开的 UTF-8 ST 程序")
    parser.add_argument("--runner", type=Path, help="plcopen_st_workbench_runner 可执行文件")
    args = parser.parse_args()
    if os.name == "nt":
        import ctypes
        ctypes.windll.user32.SetProcessDPIAware()
    try:
        root = tk.Tk()
    except tk.TclError as exc:
        parser.exit(1, f"无法打开桌面窗口，请检查 Tk 和图形桌面：{exc}\n")
    try:
        app = Workbench(root, args.runner.resolve() if args.runner else find_runner(), args.source)
    except (OSError, UnicodeError) as exc:
        root.destroy()
        parser.exit(1, f"无法启动 ST 工作台：{exc}\n")
    try:
        root.mainloop()
    finally:
        app.detach()


if __name__ == "__main__":
    main()
