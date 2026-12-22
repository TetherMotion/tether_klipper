#!/usr/bin/env python3
"""Realistic print-pattern corpus generator for certified-export validation.

Emits simple slicer-style G-code (absolute XYZE, G1 moves, G92 E0 resets)
for representative print patterns. Units mm / mm-per-min feeds.
"""
import math
import os

FILAMENT_AREA = math.pi * (1.75 / 2) ** 2  # mm²

def extrusion_per_mm(line_width, layer_height):
    return line_width * layer_height / FILAMENT_AREA

class Writer:
    def __init__(self):
        self.lines = ["G90", "M83"]  # relative E — slicer typical
        self.pos = [0.0, 0.0, 0.0]
        self.feed = 3000.0
    def set_feed(self, f):
        self.feed = f
    def travel(self, x, y, z=None):
        z = self.pos[2] if z is None else z
        self.lines.append(f"G1 X{x:.3f} Y{y:.3f} Z{z:.3f} F12000")
        self.pos = [x, y, z]
    def extrude_to(self, x, y, e_delta, feed=None):
        f = feed or self.feed
        self.lines.append(f"G1 X{x:.3f} Y{y:.3f} E{e_delta:.5f} F{f:.0f}")
        self.pos[0] = x
        self.pos[1] = y
    def zmove(self, z):
        self.lines.append(f"G1 Z{z:.3f} F1200")
        self.pos[2] = z
    def retract(self, amount=1.5, feed=2400):
        self.lines.append(f"G1 E{-amount:.5f} F{feed}")
    def deretract(self, amount=1.5, feed=2400):
        self.lines.append(f"G1 E{amount:.5f} F{feed}")
    def text(self):
        return "\n".join(self.lines) + "\n"

def perimeter_heavy(path):
    """Concentric rounded rectangles — perimeter-dominated shell print."""
    w = Writer()
    lw, lh = 0.45, 0.2
    r = extrusion_per_mm(lw, lh)
    z = 0.2
    w.travel(20, 20, z)
    for layer in range(6):
        for ring in range(3):
            size = 60.0 - ring * (lw * 2.2)
            x0, y0 = 20 + ring * lw * 1.1, 20 + ring * lw * 1.1
            x1, y1 = x0 + size, y0 + size
            # start at corner, continuous extrusion around
            w.travel(x0, y0)
            perimeter = 2 * (size + size)
            steps = [(x1, y0), (x1, y1), (x0, y1), (x0, y0)]
            for (tx, ty) in steps:
                seg = math.hypot(tx - w.pos[0], ty - w.pos[1])
                w.extrude_to(tx, ty, seg * r, feed=3600)
        z += lh
        w.zmove(z)
    with open(path, "w") as f:
        f.write(w.text())

def infill_heavy(path):
    """Zigzag hatch infill — dense direction changes."""
    w = Writer()
    lw, lh = 0.45, 0.2
    r = extrusion_per_mm(lw, lh)
    z = 0.2
    spacing = 2.0
    for layer in range(6):
        horizontal = (layer % 2 == 0)
        for i in range(30):
            a = 20 + i * spacing
            if horizontal:
                x0, y0, x1, y1 = 20, a, 80, a
            else:
                x0, y0, x1, y1 = a, 20, a, 80
            if i % 2 == 1:
                x0, x1 = x1, x0
                y0, y1 = y1, y0
            w.travel(x0, y0)
            seg = math.hypot(x1 - x0, y1 - y0)
            w.extrude_to(x1, y1, seg * r, feed=6000)
        z += lh
        w.zmove(z)
    with open(path, "w") as f:
        f.write(w.text())

def wipe_retraction_dense(path):
    """Many short extrusions with retract/wipe cycles — the silent binding case."""
    w = Writer()
    lw, lh = 0.45, 0.2
    r = extrusion_per_mm(lw, lh)
    z = 0.2
    for layer in range(4):
        for i in range(12):
            x0 = 20 + (i % 4) * 18
            y0 = 20 + (i // 4) * 18
            w.travel(x0, y0)
            w.deretract()
            # short extrusion path (small square)
            for dx, dy in [(8, 0), (8, 8), (0, 8), (0, 0)]:
                tx, ty = x0 + dx, y0 + dy
                seg = math.hypot(tx - w.pos[0], ty - w.pos[1])
                if seg > 0.01:
                    w.extrude_to(tx, ty, seg * r, feed=4200)
            # wipe move with retraction: XY move with negative E
            w.lines.append(f"G1 X{w.pos[0]+3:.3f} Y{w.pos[1]:.3f} E-1.20000 F3600")
            w.pos[0] += 3
            w.retract(0.3)
        z += lh
        w.zmove(z)
    with open(path, "w") as f:
        f.write(w.text())

def high_ratio_wide(path):
    """Wide thick lines — high extrusion ratio, the genuine binding case."""
    w = Writer()
    lw, lh = 1.2, 0.5   # wide/high — r ≈ 0.25
    r = extrusion_per_mm(lw, lh)
    z = 0.5
    w.travel(30, 30, z)
    for layer in range(4):
        for row in range(8):
            y = 30 + row * 2.0
            x0, x1 = (30, 90) if row % 2 == 0 else (90, 30)
            w.travel(x0, y)
            seg = abs(x1 - x0)
            w.extrude_to(x1, y, seg * r, feed=2400)
        z += lh
        w.zmove(z)
    with open(path, "w") as f:
        f.write(w.text())

def arc_rich(path):
    """Circle/arc dominated print (segmented arcs — slicer typical)."""
    w = Writer()
    lw, lh = 0.45, 0.2
    r = extrusion_per_mm(lw, lh)
    z = 0.2
    cx, cy = 50, 50
    for layer in range(4):
        for ring in range(4):
            radius = 25.0 - ring * 2.5
            n = 48
            w.travel(cx + radius, cy)
            for k in range(1, n + 1):
                ang = 2 * math.pi * k / n
                tx, ty = cx + radius * math.cos(ang), cy + radius * math.sin(ang)
                seg = math.hypot(tx - w.pos[0], ty - w.pos[1])
                w.extrude_to(tx, ty, seg * r, feed=4500)
        z += lh
        w.zmove(z)
    with open(path, "w") as f:
        f.write(w.text())

here = os.path.dirname(os.path.abspath(__file__))
perimeter_heavy(os.path.join(here, "perimeter_heavy.gcode"))
infill_heavy(os.path.join(here, "infill_heavy.gcode"))
wipe_retraction_dense(os.path.join(here, "wipe_retraction_dense.gcode"))
high_ratio_wide(os.path.join(here, "high_ratio_wide.gcode"))
arc_rich(os.path.join(here, "arc_rich.gcode"))
print("corpus generated")
