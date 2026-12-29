"""Retained Tk instruments. Sizes in physical canvas pixels, angles in degrees."""

import math
import tkinter as tk
from typing import ClassVar

BG, PANEL, TINT = "#0a101b", "#121d2d", "#1d3045"
INK, MUTED, GRID = "#edf5fd", "#92a9be", "#283c53"
CYAN, BLUE, AMBER, PINK, GREEN = "#48e1cf", "#6caaff", "#ffbf69", "#ff778c", "#63db9d"
TRACES = CYAN, BLUE, AMBER
UI, NUM = "Microsoft YaHei UI", "Consolas"


def clamp(x, low, high):
    return min(high, max(low, x))


class Attitude(tk.Canvas):
    """Orthographic view of an X frame, transformed about all three body axes."""

    def __init__(self, parent):
        super().__init__(parent, bg="#102339", width=1, height=1, highlightthickness=0)
        self.parts = []
        self.size = None
        self.last = None
        self._build()

    def _build(self):
        def polygon(points, color, edge=""):
            item = self.create_polygon(0, 0, 0, 0, 0, 0, fill=color, outline=edge)
            self.parts.append((item, points))

        def box(x, y, z, a, b, h, top, side):
            base = [(x + u * a, y + v * b, z) for u, v in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
            lid = [(u, v, z + h) for u, v, _ in base]
            polygon(base, "#142535")
            for i in range(4):
                polygon([base[i - 1], base[i], lid[i], lid[i - 1]], side if i % 2 else "#38536b")
            polygon(lid, top, "#789ab3")

        def disk(x, y, z, radius, color, edge=""):
            polygon(
                [
                    (x + radius * math.cos(i * math.pi / 16), y + radius * math.sin(i * math.pi / 16), z)
                    for i in range(32)
                ],
                color,
                edge,
            )

        for sx in (-1, 1):
            for sy in (-1, 1):
                x, y = sx * 1.28, sy * 1.04
                shade = CYAN if sy > 0 else BLUE
                polygon(
                    [
                        (x * t + sx * d, y * t - sy * d, -0.08)
                        for t, d in [(0, 0.11), (1, 0.11), (1, -0.11), (0, -0.11)]
                    ],
                    "#466984",
                    "#a0bdd2",
                )
                disk(x, y, 0.03, 0.24, "#091323", "#7aadc7")
                disk(x, y, 0.13, 0.22, shade)
                disk(x, y, 0.22, 0.21, "#284459")
                disk(x, y, 0.26, 0.67, "", "#547495")
                for n in range(3):
                    a = 2 * math.pi * n / 3 + sx * sy * 0.45
                    polygon(
                        [
                            (
                                x + r * math.cos(a) - d * math.sin(a),
                                y + r * math.sin(a) + d * math.cos(a),
                                0.27,
                            )
                            for r, d in [(0, 0), (0.4, -0.09), (0.65, -0.02), (0.58, 0.1), (0.3, 0.10)]
                        ],
                        "#83abca" if sy < 0 else "#7fe2dc",
                        "#c6e7ef",
                    )
                disk(x, y, 0.29, 0.105, "#cce3ee", "#1e4458")
        box(0, 0, -0.17, 0.43, 0.87, 0.32, "#7390ab", "#233c55")
        box(0, -0.03, 0.14, 0.35, 0.63, 0.25, "#d1e1ec", "#7390ab")
        for y in (-0.32, 0.23):
            box(0, y, 0.38, 0.36, 0.08, 0.035, "#29495c", "#172d42")
        polygon(
            [(-0.22, 0.58, 0.43), (0, 0.96, 0.43), (0.22, 0.58, 0.43), (0, 0.7, 0.43)], CYAN, "#156777"
        )
        box(0, -0.88, -0.04, 0.23, 0.03, 0.10, AMBER, AMBER)

    def _background(self, w, h):
        self.delete("grid")
        for i in range(16):
            color = f"#{14 + i // 3:02x}{30 + i:02x}{52 + i:02x}"
            self.create_rectangle(0, i * h / 16, w, (i + 1) * h / 16, fill=color, width=0, tags="grid")
        for r in (0.22, 0.4):
            a = r * h * 1.65
            self.create_oval(
                w / 2 - a,
                h * 0.57 - a * 0.55,
                w / 2 + a,
                h * 0.57 + a * 0.55,
                outline="#2b475f",
                dash=(3, 5),
                tags="grid",
            )
        for i in range(-4, 5):
            y = h * 0.56 + i * h * 0.09
            for x, sign in ((24, 1), (w - 24, -1)):
                self.create_line(
                    x,
                    y,
                    x + sign * (28 if not i else 14 if i % 2 == 0 else 7),
                    y,
                    fill="#597591",
                    tags="grid",
                )
        self.create_line(w * 0.22, 40, w * 0.78, 40, fill="#35516a", tags="grid")
        self.create_polygon(w / 2 - 5, 42, w / 2 + 5, 42, w / 2, 49, fill=CYAN, tags="grid")
        self.ticks = [
            (
                self.create_line(0, 0, 0, 0, fill="#82a5c0", tags="grid"),
                self.create_text(0, 0, font=(NUM, 10), fill=MUTED, tags="grid"),
            )
            for _ in range(11)
        ]
        self.tag_lower("grid")
        self.off = self.create_text(w / 2, h - 17, font=(UI, 10), fill=MUTED, tags="grid")

    def render(self, angles, fresh):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 80 or h < 70:
            return
        state = (w, h, fresh, *angles)
        if self.last == state:
            return
        if self.size != (w, h):
            self._background(w, h)
            self.size = w, h
        self.last = state
        roll, pitch, yaw = angles if fresh else (0, 0, 0)
        self.itemconfigure(self.off, text="" if fresh else "等待姿态数据")
        for i, (tick, label) in enumerate(self.ticks):
            heading = 10 * (math.floor(yaw / 10) - 5 + i)
            x = w * 0.5 + (heading - yaw) * w * 0.005
            self.coords(tick, x, 31, x, 39)
            self.coords(label, x, 18)
            self.itemconfigure(
                label, text=f"{(heading + 180) % 360 - 180}°" if heading % 20 == 0 else ""
            )
        cr, cp, cy = (math.cos(math.radians(a)) for a in (roll, pitch, yaw))
        sr, sp, sy = (math.sin(math.radians(a)) for a in (roll, pitch, yaw))
        scale = min(w * 0.165, (h - 42) * 0.232)
        depths = []
        for item, points in self.parts:
            coords = []
            depth = 0
            for x, y, z in points:
                x, z = cr * x + sr * z, cr * z - sr * x
                y, z = cp * y - sp * z, sp * y + cp * z
                x, y = cy * x + sy * y, cy * y - sy * x
                coords.extend((w * 0.5 + scale * x, h * 0.57 - scale * (0.62 * y + 0.785 * z)))
                depth += 0.62 * z - 0.785 * y
            self.coords(item, *coords)
            depths.append((depth / len(points), item))
        for _, item in sorted(depths):
            self.tag_raise(item)


class Trace(tk.Canvas):
    SERIES: ClassVar = {
        "姿态": (1, ("横滚", "俯仰", "偏航"), "°", 5),
        "角速度": (4, ("X", "Y", "Z"), "°/s", 5),
        "加速度": (7, ("X", "Y", "Z"), "g", 0.1),
        "气压高度": (10, ("高度",), "m", 0.1),
    }

    def __init__(self, parent):
        super().__init__(parent, width=1, height=1, bg=PANEL, highlightthickness=0)
        self.lines = []
        self.last_grid = None

    def render(self, history, mode, span, until, limits=None):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 120 or h < 80:
            return
        index, names, unit, minimum = self.SERIES[mode]
        rows = [p for p in history if until - span <= p[0] <= until]
        data = [v for p in rows for v in p[index : index + len(names)] if v is not None]
        if limits:
            lo, hi = limits
        elif data:
            low, high = min(data), max(data)
            step = 10 ** math.floor(math.log10(max(high - low, minimum) / 3))
            pad = max(minimum, (high - low) * 0.14)
            lo, hi = math.floor((low - pad) / step) * step, math.ceil((high + pad) / step) * step
        else:
            lo, hi = -10, 10
        left, right, top, bottom = 64, w - 22, 38, h - 28
        grid = (w, h, mode, lo, hi, span)
        if self.last_grid != grid:
            self.delete("grid")
            for i, name in enumerate(names):
                x = left + 84 * i
                self.create_line(x, 14, x + 15, 14, width=3, fill=TRACES[i], tags="grid")
                self.create_text(x + 21, 14, anchor="w", text=name, font=(UI, 9), fill=INK, tags="grid")
            self.create_text(18, 14, text=unit, anchor="w", font=(NUM, 10), fill=MUTED, tags="grid")
            for i in range(5):
                y = top + (bottom - top) * i / 4
                self.create_text(
                    left - 9,
                    y,
                    anchor="e",
                    text=f"{hi - (hi - lo) * i / 4:.4g}",
                    font=(NUM, 10),
                    fill=MUTED,
                    tags="grid",
                )
                self.create_line(left, y, right, y, fill=GRID, tags="grid")
            for i in range(6):
                x = left + (right - left) * i / 5
                self.create_line(x, top, x, bottom, fill=GRID, dash=(2, 4), tags="grid")
                self.create_text(
                    x,
                    bottom + 15,
                    text=f"{span * (i / 5 - 1):g}s",
                    font=(NUM, 10),
                    fill=MUTED,
                    tags="grid",
                )
            self.tag_lower("grid")
            self.last_grid = grid
        self.delete("empty")
        if not data:
            self.create_text(
                (left + right) / 2,
                (top + bottom) / 2,
                text="等待有效数据",
                fill=MUTED,
                font=(UI, 11),
                tags="empty",
            )
        used = 0
        for axis in range(len(names)):
            points = []

            def flush(points=points, axis=axis):
                nonlocal used
                if len(points) >= 4:
                    if len(self.lines) == used:
                        self.lines.append(self.create_line(0, 0, 0, 0, width=2))
                    self.coords(self.lines[used], *points)
                    self.itemconfigure(self.lines[used], fill=TRACES[axis], state="normal")
                    used += 1
                points.clear()

            previous = None
            for row in rows:
                value = row[index + axis]
                if value is None or (previous is not None and row[0] - previous > 0.25):
                    flush()
                previous = row[0]
                if value is not None:
                    points.extend(
                        (
                            right + (row[0] - until) / span * (right - left),
                            top + clamp((hi - value) / (hi - lo), 0, 1) * (bottom - top),
                        )
                    )
            flush()
        for item in self.lines[used:]:
            self.itemconfigure(item, state="hidden")


class Channels(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, width=1, height=1, bg=PANEL, highlightthickness=0)
        self.size = None

    def render(self, values, valid, extra):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 100 or h < 70:
            return
        if (w, h) != self.size:
            self.delete("all")
            self.size = w, h
            self.sticks = []
            self.bars = []
            r = min((w * 0.4 - 44) / 4, (h - 54) / 2)
            for i, text in enumerate(("偏航 / 油门", "横滚 / 俯仰")):
                x, y = w * (0.114 + i * 0.19), h * 0.47
                self.create_rectangle(x - r, y - r, x + r, y + r, fill="#0e1928", outline="#365371")
                self.create_line(x - r, y, x + r, y, fill=GRID)
                self.create_line(x, y - r, x, y + r, fill=GRID)
                self.create_oval(x - r * 0.68, y - r * 0.68, x + r * 0.68, y + r * 0.68, outline=GRID)
                self.create_text(x, y + r + 20, text=text, font=(UI, 9), fill=MUTED)
                self.sticks.append((self.create_oval(0, 0, 1, 1, fill=CYAN, outline=INK), x, y, r))
            for i in range(14):
                x = w * (0.425 + 0.285 * (i // 7))
                y = (i % 7 + 0.56) * h / 7.2
                self.create_text(x, y, anchor="w", text=f"{i + 1:02d}", font=(NUM, 10), fill=MUTED)
                l, b = x + 24, x + w * 0.25 - 45
                self.create_line(l, y, b, y, width=5, fill=GRID)
                self.create_line((l + b) / 2, y - 5, (l + b) / 2, y + 5, fill="#4e687e")
                bar = self.create_line(0, 0, 0, 0, width=5, fill=CYAN if i < 4 else BLUE)
                num = self.create_text(x + w * 0.25, y, anchor="e", font=(NUM, 10), fill=INK)
                self.bars.append((bar, num, l, b, y))
        for (item, x, y, r), (a, b) in zip(self.sticks, ((3, 2), (0, 1))):
            x += clamp(values[a] / 1000, -1, 1) * (r - 6)
            y -= clamp(values[b] / 1000, -1, 1) * (r - 6)
            self.coords(item, x - 5, y - 5, x + 5, y + 5)
            self.itemconfigure(item, state="normal" if valid else "hidden")
        for i, (bar, num, l, b, y) in enumerate(self.bars):
            ok = valid if i < 10 else extra
            self.coords(bar, l, y, l + clamp((values[i] + 1000) / 2000, 0, 1) * (b - l), y)
            self.itemconfigure(bar, state="normal" if ok else "hidden")
            self.itemconfigure(num, text=values[i] if ok else "—")
