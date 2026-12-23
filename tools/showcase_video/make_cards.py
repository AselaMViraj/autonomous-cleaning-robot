"""Title card, end card and caption overlays (1920x1080 PNG) for the cleaning-robot showcase."""
import math
import sys

import cairocffi as cairo

W, H = 1920, 1080
OUT = sys.argv[1] if len(sys.argv) > 1 else "cards"
BG = (0.043, 0.071, 0.110)        # deep navy
TEAL = (0.29, 0.93, 0.93)         # matches the RViz cleaned-floor colour
GREEN = (0.22, 0.80, 0.42)        # wiped table tops
WHITE = (0.96, 0.97, 0.98)
MUTED = (0.62, 0.69, 0.76)
FONT = "Inter"


def surface():
    s = cairo.ImageSurface(cairo.FORMAT_ARGB32, W, H)
    return s, cairo.Context(s)


def text(cr, s, x, y, size, rgb, weight=cairo.FONT_WEIGHT_NORMAL, alpha=1.0, anchor="l", spacing=0.0):
    cr.select_font_face(FONT, cairo.FONT_SLANT_NORMAL, weight)
    cr.set_font_size(size)
    if spacing:
        widths = [cr.text_extents(ch)[4] + spacing for ch in s]
        tw = sum(widths) - spacing
    else:
        tw = cr.text_extents(s)[4]
    if anchor == "c":
        x -= tw / 2
    elif anchor == "r":
        x -= tw
    cr.set_source_rgba(*rgb, alpha)
    if spacing:
        for ch, w in zip(s, widths):
            cr.move_to(x, y)
            cr.show_text(ch)
            x += w
    else:
        cr.move_to(x, y)
        cr.show_text(s)
    return tw


def rrect(cr, x, y, w, h, r):
    cr.new_sub_path()
    cr.arc(x + w - r, y + r, r, -math.pi / 2, 0)
    cr.arc(x + w - r, y + h - r, r, 0, math.pi / 2)
    cr.arc(x + r, y + h - r, r, math.pi / 2, math.pi)
    cr.arc(x + r, y + r, r, math.pi, 3 * math.pi / 2)
    cr.close_path()


def background(cr):
    cr.set_source_rgb(*BG)
    cr.paint()
    # faint grid, like a map
    cr.set_line_width(1)
    cr.set_source_rgba(1, 1, 1, 0.035)
    for x in range(0, W, 60):
        cr.move_to(x + 0.5, 0)
        cr.line_to(x + 0.5, H)
    for y in range(0, H, 60):
        cr.move_to(0, y + 0.5)
        cr.line_to(W, y + 0.5)
    cr.stroke()
    # boustrophedon motif in the corner (coverage lanes)
    cr.set_source_rgba(*TEAL, 0.10)
    cr.set_line_width(14)
    cr.set_line_cap(cairo.LINE_CAP_ROUND)
    x0, y0, lw, step = 1240, 150, 520, 46
    cr.move_to(x0, y0)
    for i in range(16):
        y = y0 + i * step
        a, b = (x0, x0 + lw) if i % 2 == 0 else (x0 + lw, x0)
        cr.line_to(b, y)
        if i < 15:
            cr.arc(b, y + step / 2, step / 2, -math.pi / 2, math.pi / 2) if i % 2 == 0 else \
                cr.arc_negative(b, y + step / 2, step / 2, -math.pi / 2, math.pi / 2)
    cr.stroke()


def title_card(path):
    s, cr = surface()
    background(cr)
    x = 150
    cr.set_source_rgb(*TEAL)
    cr.rectangle(x, 360, 84, 6)
    cr.fill()
    text(cr, "SIMULATION SHOWCASE", x, 335, 26, TEAL, cairo.FONT_WEIGHT_BOLD, spacing=4)
    text(cr, "Autonomous Cleaning Robot", x, 470, 92, WHITE, cairo.FONT_WEIGHT_BOLD)
    text(cr, "Maps the home, finds every table, wipes it, then cleans the whole floor", x, 545, 36, MUTED)
    text(cr, "on its own, with no pre-programmed paths.", x, 593, 36, MUTED)
    chips = ["ROS 2 Humble", "Gazebo", "Nav2", "SLAM Toolbox", "PiPER arm", "ZED depth camera", "3D lidar"]
    cx, cy = x, 680
    for c in chips:
        cr.select_font_face(FONT, cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_NORMAL)
        cr.set_font_size(24)
        w = cr.text_extents(c)[4] + 40
        rrect(cr, cx, cy, w, 48, 24)
        cr.set_source_rgba(1, 1, 1, 0.06)
        cr.fill_preserve()
        cr.set_source_rgba(*TEAL, 0.45)
        cr.set_line_width(1.5)
        cr.stroke()
        text(cr, c, cx + 20, cy + 32, 24, WHITE)
        cx += w + 14
    text(cr, "Recorded on a Jetson AGX Orin  ·  sped up, timings shown on screen", x, 960, 22, MUTED, alpha=0.8)
    s.write_to_png(path)


def end_card(path, name, lines):
    s, cr = surface()
    background(cr)
    x = 150
    text(cr, "WHAT YOU SAW", x, 250, 26, TEAL, cairo.FONT_WEIGHT_BOLD, spacing=4)
    items = [("Autonomous mapping", "frontier exploration + SLAM, no prior map"),
             ("Table discovery", "depth camera visits every piece of furniture"),
             ("Whole-table wiping", "lift + 6-DoF arm, collision-checked strokes"),
             ("Full floor coverage", "back-and-forth lanes + wall-following passes")]
    y = 330
    for i, (a, b) in enumerate(items):
        cr.set_source_rgb(*(GREEN if i == 2 else TEAL))
        cr.arc(x + 10, y - 11, 8, 0, 2 * math.pi)
        cr.fill()
        text(cr, a, x + 40, y, 38, WHITE, cairo.FONT_WEIGHT_BOLD)
        text(cr, b, x + 40, y + 42, 26, MUTED)
        y += 112
    cr.set_source_rgba(1, 1, 1, 0.12)
    cr.rectangle(x, 800, 1000, 1.5)
    cr.fill()
    text(cr, name, x, 870, 44, WHITE, cairo.FONT_WEIGHT_BOLD)
    yy = 920
    for ln in lines:
        text(cr, ln, x, yy, 28, TEAL)
        yy += 42
    s.write_to_png(path)


def caption(path, step, title, sub, speed):
    s, cr = surface()
    # lower-left panel over the Gazebo half
    x, y, w, h = 36, 902, 900, 140
    rrect(cr, x, y, w, h, 18)
    cr.set_source_rgba(*BG, 0.86)
    cr.fill()
    cr.set_source_rgb(*(GREEN if step == "3" else TEAL))
    rrect(cr, x, y, 10, h, 5)
    cr.fill()
    if step:
        text(cr, f"STEP {step}", x + 40, y + 42, 20, TEAL if step != "3" else GREEN, cairo.FONT_WEIGHT_BOLD, spacing=3)
    text(cr, title, x + 40, y + 86, 38, WHITE, cairo.FONT_WEIGHT_BOLD)
    text(cr, sub, x + 40, y + 122, 23, MUTED)
    # speed badge, top right
    if speed:
        label = speed
        cr.select_font_face(FONT, cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD)
        cr.set_font_size(30)
        tw = cr.text_extents(label)[4]
        bw = tw + 48
        rrect(cr, W - 36 - bw, 30, bw, 56, 28)
        cr.set_source_rgba(*BG, 0.86)
        cr.fill()
        text(cr, label, W - 36 - bw / 2, 69, 30, WHITE, cairo.FONT_WEIGHT_BOLD, anchor="c")
    s.write_to_png(path)


if __name__ == "__main__":
    import os
    os.makedirs(OUT, exist_ok=True)
    title_card(f"{OUT}/title.png")
    end_card(f"{OUT}/end.png", "Asela Madhushanka",
             ["github.com/AselaMViraj/autonomous-cleaning-robot"])
    C = [
        ("c_hello", "", "Ready to start", "Arm says hello, lidar and depth camera come online", "6x"),
        ("c_map", "1", "Autonomous mapping", "Frontier exploration + SLAM Toolbox build the map from scratch", "25x"),
        ("c_look", "2", "Finding the tables", "Depth camera visits every piece of furniture, seats are skipped", "186x"),
        ("c_wipe", "3", "Wiping every table top", "Parks around each table, lifts the arm, wipes all it can reach", "400x"),
        ("c_wipe4", "3", "Wiping every table top", "Collision-checked strokes across the whole reachable top", "4x"),
        ("c_floor", "4", "Full floor coverage", "Back-and-forth lanes in every room + wall-following passes", "200x"),
        ("c_done", "", "Cleaning run complete", "Mapped, 5 tables wiped, whole floor covered, back home", "10x"),
        ("c_hold", "", "Cleaning run complete", "Mapped, 5 tables wiped, whole floor covered, back home", ""),
    ]
    for name, step, t, sub, sp in C:
        caption(f"{OUT}/{name}.png", step, t, sub, sp)
    print("ok")
