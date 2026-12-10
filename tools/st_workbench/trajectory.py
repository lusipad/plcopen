"""Coordinate views for the workbench's [scan, X, Y, Z] commanded samples."""

import bisect
import itertools
import math
import tkinter as tk
from tkinter import ttk


def plot_indices(rows):
    """Keep sample order and narrow excursions while bounding Tk drawing work."""
    if len(rows) <= 1200:
        return list(range(len(rows)))
    stride = math.ceil(len(rows) / 150)
    indices = []
    for first in range(0, len(rows), stride):
        last = min(first + stride, len(rows)) - 1
        interval = range(first, last + 1)
        keep = {first, last}
        for axis in (1, 2, 3):
            keep.add(min(interval, key=lambda i: rows[i][axis]))
            keep.add(max(interval, key=lambda i: rows[i][axis]))
        indices.extend(sorted(keep))
    return indices


def display_bounds(bounds, spatial):
    active = bounds if spatial else bounds[:2]
    span = max(high - low for low, high in active)
    if not span:
        return [(-1, 1)] * 3
    # Leave space for both ground axes even with a purely vertical trajectory.
    return [(min(low, -span * .06), max(high, span * .14)) for low, high in bounds]


def projector(bounds, width, height, angles):
    """Fit a single orthographic transform to all eight corners of the data box."""
    if angles is None:
        def uv(x, y, z):
            return x, y
    else:
        yaw, pitch = angles
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)

        def uv(x, y, z):
            return cy * x - sy * y, cp * z - sp * (sy * x + cy * y)

    corners = [uv(*p) for p in itertools.product(*display_bounds(bounds, angles is not None))]
    us, vs = zip(*corners)
    u_min, u_max, v_min, v_max = min(us), max(us), min(vs), max(vs)
    scale = min(max(1, width - 92) / (u_max - u_min),
                max(1, height - 74) / (v_max - v_min))
    mid_u, mid_v = (u_min + u_max) / 2, (v_min + v_max) / 2

    def project(x, y, z):
        u, v = uv(x, y, z)
        return (width / 2 + (u - mid_u) * scale,
                height / 2 - (v - mid_v) * scale)

    return project


def grid_ticks(low, high, target):
    power = 10 ** math.floor(math.log10(target))
    step = next(n for n in (1, 2, 5, 10) if n * power >= target) * power
    return [i * step for i in range(math.ceil(low / step), math.floor(high / step) + 1)]


class TrajectoryView(ttk.Frame):
    def __init__(self, parent):
        super().__init__(parent)
        self.columnconfigure(0, weight=1)
        self.rowconfigure(1, weight=1)
        bar = ttk.Frame(self)
        bar.grid(row=0, column=0, sticky="ew", pady=(0, 5))
        ttk.Label(bar, text="指令轨迹").pack(side="left")
        self.mode = tk.StringVar(master=self, value="XY")
        for name, value in (("三维 XYZ", "XYZ"), ("平面 XY", "XY")):
            ttk.Radiobutton(bar, text=name, variable=self.mode, value=value,
                            command=self._schedule).pack(side="right", padx=(4, 0))

        self.canvas = tk.Canvas(self, width=350, height=230, background="#142431",
                                highlightthickness=0)
        self.canvas.grid(row=1, column=0, sticky="nsew")
        self.canvas.bind("<Configure>", self._schedule)
        self.canvas.bind("<ButtonPress-1>", self._start_drag)
        self.canvas.bind("<B1-Motion>", self._rotate)
        self.canvas.bind("<ButtonRelease-1>", lambda _: setattr(self, "drag", None))

        footer = ttk.Frame(self)
        footer.grid(row=2, column=0, sticky="ew", pady=(5, 0))
        footer.columnconfigure(1, weight=1)
        ttk.Label(footer, text="周期").grid(row=0, column=0, padx=(0, 5))
        self.position = tk.DoubleVar(master=self, value=0)
        self.scrubber = ttk.Scale(footer, from_=0, to=1, variable=self.position,
                                  command=self._seek)
        self.scrubber.grid(row=0, column=1, sticky="ew")
        self.tick = ttk.Label(footer, text="—", width=8, anchor="e")
        self.tick.grid(row=0, column=2)
        self.readout = ttk.Label(footer, text="X  —     Y  —     Z  —", font="TkFixedFont")
        self.readout.grid(row=1, column=0, columnspan=3, sticky="w", pady=(3, 0))
        self.rows = []
        self.count = 0
        self.index = 0
        self.indices = []
        self.bounds = [(0, 0)] * 3
        self.angles = (math.radians(35), math.radians(26))
        self.drag = None
        self.pending = None
        self.scrubber.state(["disabled"])
        self.bind("<Destroy>", self._destroy)

    def _destroy(self, event):
        if event.widget is self and self.pending is not None:
            self.after_cancel(self.pending)
            self.pending = None

    def set_samples(self, rows):
        follow = self.index >= self.count - 1
        self.rows = tuple(rows)
        self.count = len(rows)
        self.indices = plot_indices(rows)
        self.bounds = [(min(0, min((r[a] for r in rows), default=0)),
                        max(0, max((r[a] for r in rows), default=0))) for a in (1, 2, 3)]
        last = max(0, self.count - 1)
        self.index = last if follow else min(self.index, last)
        self.scrubber.configure(to=max(1, last))
        self.scrubber.state(["!disabled" if last else "disabled"])
        self.position.set(self.index)
        self._schedule()

    def _seek(self, value):
        self.index = min(max(0, self.count - 1), max(0, round(float(value))))
        self._schedule()

    def _schedule(self, _event=None):
        if self.pending is None:
            self.pending = self.after_idle(self._draw)

    def _start_drag(self, event):
        if self.mode.get() == "XYZ":
            self.drag = (event.x, event.y, *self.angles)

    def _rotate(self, event):
        if self.drag and self.mode.get() == "XYZ":
            x, y, yaw, pitch = self.drag
            self.angles = (yaw + (event.x - x) * .012,
                           max(-1.35, min(1.35, pitch + (event.y - y) * .009)))
            self._schedule()

    def _draw(self):
        self.pending = None
        c = self.canvas
        c.delete("all")
        width, height = c.winfo_width(), c.winfo_height()
        if width < 90 or height < 75:
            return
        spatial = self.mode.get() == "XYZ"
        c.configure(cursor="fleur" if spatial else "")
        p = projector(self.bounds, width, height, self.angles if spatial else None)
        xb, yb, zb = display_bounds(self.bounds, spatial)
        span = max(b - a for a, b in ((xb, yb, zb) if spatial else (xb, yb)))
        target = span / max(2, min(8, width // 72))
        grid, ink = "#324654", "#c2d2db"

        def segment(a, b, **style):
            c.create_line(*p(*a), *p(*b), **style)

        for x in grid_ticks(*xb, target):
            segment((x, yb[0], 0), (x, yb[1], 0), fill=grid)
            if not spatial:
                u, v = p(x, yb[0], 0)
                c.create_text(u, v + 5, text=f"{x:.3g}", fill=ink, anchor="n")
        for y in grid_ticks(*yb, target):
            segment((xb[0], y, 0), (xb[1], y, 0), fill=grid)
            if not spatial:
                u, v = p(xb[0], y, 0)
                c.create_text(u - 5, v, text=f"{y:.3g}", fill=ink, anchor="e")
        axes = [("X", (xb[1], 0, 0), "#fa9d8a"), ("Y", (0, yb[1], 0), "#a2d89c")]
        if spatial:
            axes.append(("Z", (0, 0, zb[1]), "#9bbdff"))
        for name, end, color in axes:
            segment((0, 0, 0), end, fill=color, arrow=tk.LAST)
            u, v = p(*end)
            c.create_text(u + 5, v - 5, text=name, anchor="sw", fill=color)
        c.create_text(9, 8, anchor="nw", fill=ink,
                      text="长度单位  ·  拖动旋转" if spatial else "长度单位")

        if not self.count:
            self.tick.configure(text="—")
            self.readout.configure(text="X  —     Y  —     Z  —")
            c.create_text(width / 2, height - 12, text="运行或单步后显示轨迹", fill=ink)
            return
        tick, x, y, z = self.rows[self.index]
        self.tick.configure(text=str(tick))
        self.readout.configure(text=f"X  {x:.6g}     Y  {y:.6g}     Z  {z:.6g}")
        points = [p(*self.rows[i][1:]) for i in self.indices]
        cursor = p(x, y, z)
        if len(points) > 1:
            if self.index < self.count - 1:
                c.create_line(points, fill="#60798b", width=2)
            stop = bisect.bisect_left(self.indices, self.index)
            if stop:
                c.create_line(points[:stop] + [cursor], fill="#6ee7b7", width=2)
        u, v = cursor
        c.create_oval(u - 4, v - 4, u + 4, v + 4, fill="#ffce82", outline="#142431", width=1)
