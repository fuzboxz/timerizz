#!/usr/bin/env python3
"""art.py - draws Timerizz's 'hardware faceplate' artwork into assets/ (touch page backgrounds and film strips).

    python3 plugins/timerizz/art.py          (needs Pillow; the PNGs are committed, so building does not)

Look: dark red industrial faceplate, from the approved mockup. A brushed base with printed
grooves, a 44 px header strip with column titles and red rules, a bare 24 px footer, a panel
behind every control slot, +/- centre-zero marks at the bipolar knobs, printed scale labels
at the faders, and one parameter-following strip: the FILTER page's LFO shape indicator (the
six waveform icons in a row beside the knob, the current one lit; 0.7 MB decoded).
The Tweaks page uses a second look from the owner's mockup (timerizz_tweaks_mockup.svg): a
green circuit board on the same dark-red substrate - gold traces and vias, silkscreen module
boxes and component designators, a hatched ground pour, mounting holes. The board replaces the
faceplate header strip on that page only.
The knob strips (knob_uni / knob_bi, 127 frames of 90 x 90) replace the UI kit's knobs via
the kit cache; see README.md 'Artwork' for the override procedure.

Design source: /Users/fuzboxz/Downloads/Timerizz_mockup_page_FILTER.svg (the DELAY mockup;
both copies in Downloads are identical). The FILTER page is the same design language.
"""

import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "tools"))
import skin_art as A                      # noqa: E402
from PIL import Image, ImageDraw          # noqa: E402

OUT = os.path.join(HERE, "assets")

# ---- palette (from the mockup) -------------------------------------------------------------------------------
BG = "ff3a0a0a"           # page background
HEADER = "ff38090a"       # 44 px header strip
FOOTER = "ff2e0707"       # 24 px footer strip
PANEL = "ff2a0707"        # control slot panel
EDGE = "ff150404"         # panel stroke, groove shadow
BEVEL = "8c150404"        # panel top bevel (55 % alpha)
BOTTOM_RULE = "cc5a1616"  # slot bottom rule (80 % alpha)
RED = "ffff4a3c"          # accent red (rules, arcs, LED, bars)
CREAM = "fff2e6d8"        # knob pointer
TEXT = "ffe8d9cc"         # primary printed text
BRIGHT = "fffff4ec"       # lit text
MUTED = "ffc9a08a"        # muted printed text
RUST = "ff8f5b4a"         # knob ticks, rivet rims
RUST_DK = "ff7a2a22"      # inner frames, brackets, fader scale ticks
LED_HOT = "ffffd9cf"
CAP_HI, CAP_MID, CAP_LO = "ff333333", "ff181818", "ff0a0a0a"    # knob cap radial gradient
CAP_RING = "ff1d1d1d"     # knob inner ring
GROOVE = "ff140404"       # faceplate groove shadow line
GROOVE_HI = "bf5a1616"    # groove highlight (75 % alpha)
ROW_HI = "8c5a1616"       # row groove highlight (55 % alpha)

SX, SY = A.SLOT_X, A.SLOT_Y          # [23, 343, 663, 983] / [45, 196, 346, 497]
SW, SH = A.SLOT_W, A.SLOT_H          # 278 x 107

# knob film-strip geometry (90 x 90 frames; the generator places them at slot-local (8, 8), so the
# cluster centre below lands at slot-local (58, 50) - where the mockup puts its knobs)
KCX, KCY = 50.0, 42.0
# Angles follow the mockup's convention: 0 deg = 12 o'clock, clockwise positive. The sweep runs
# 210 deg (7 o'clock) -> 510 deg (5 o'clock), i.e. 300 deg with a 60 deg gap centred on 6 o'clock.
MSTART, MSWEEP = 210.0, 300.0
RING_R, RING_LEN = 32.0, 4.0          # tick ring: radial dashes r 32..36
ARC_R = 34.0                          # red value arc
CAP_R = 26.0
CAP_IN = 17.0


def knob_pt(m, r):
    """A point at mockup angle m (0 = 12 o'clock, clockwise) and radius r."""
    a = math.radians(m - 90.0)        # cos/sin convention: 0 = right, 90 = down
    return (KCX + r * math.cos(a), KCY + r * math.sin(a))

DELAY_HEADERS = ["PROGRAM", "DELAY LOOPS", "OUTPUT"]
FILTER_HEADERS = ["FILTER VOICE", "CROSS-COUPLING", "MODULATORS", "ENVELOPES"]

SHAPES = [("SINE", "sine"), ("TRI", "tri"), ("SAW", "saw"), ("SQR", "sqr"), ("S+H", "sh"), ("RND", "rnd")]


# ---- shared faceplate pieces ----------------------------------------------------------------------------------
def sheen(c, x0, x1):
    """A soft vertical sheen band (white, ~3 % peak), as in the mockup."""
    mid = (x0 + x1) / 2.0
    c.gradient("00ffffff", "07ffffff", rect=(x0, 0, mid - x0, A.PAGE_H), horizontal=True)
    c.gradient("07ffffff", "00ffffff", rect=(mid, 0, x1 - mid, A.PAGE_H), horizontal=True)


def brushed(c, seed):
    """Fine horizontal brushed-metal lines (1 px, 2-5 % white or black, seeded)."""
    rnd = random.Random(seed)
    lay = c.layer()
    d = ImageDraw.Draw(lay)
    s = A.SS
    for _ in range(210):
        y = rnd.uniform(0, A.PAGE_H)
        x1 = rnd.uniform(-20, 60)
        x2 = rnd.uniform(A.PAGE_W - 60, A.PAGE_W + 20)
        col = (255, 255, 255) if rnd.random() < 0.5 else (0, 0, 0)
        lay_col = col + (int(255 * rnd.uniform(0.02, 0.05)),)
        d.line([(x1 * s, y * s), (x2 * s, y * s)], fill=lay_col, width=s)
    c.composite(lay)


def grooves(c):
    """Printed faceplate grooves between the slot columns and rows (dark + highlight pairs)."""
    for x in (322, 642, 962):                                   # in the 42 px gaps between columns
        c.line([(x, 40), (x, 600)], GROOVE, 2.0)
        c.line([(x + 2.2, 40), (x + 2.2, 600)], GROOVE_HI, 1.0)
    for y in (174, 324.5, 475):                                 # in the 44 px gaps between rows
        c.line([(14, y), (1266, y)], GROOVE, 2.0)
        c.line([(14, y + 2.2), (1266, y + 2.2)], ROW_HI, 1.0)


def strips(c):
    c.rect((0, 0, A.PAGE_W, 44), HEADER)
    c.rect((0, 604, A.PAGE_W, 24), FOOTER)
    c.line([(0, 43.2), (A.PAGE_W, 43.2)], EDGE, 1.6)
    c.line([(0, 604), (A.PAGE_W, 604)], EDGE, 1.4)
    c.line([(0, 605.4), (A.PAGE_W, 605.4)], GROOVE_HI, 1.0)


def column_headers(c, titles):
    for i, t in enumerate(titles):
        cx = SX[i] + SW / 2
        c.text(t, cx, 28, 26, TEXT, "Bold", "ms", spacing=3)
        c.rect((SX[i] + 8, 33, 262, 2.5), A.with_alpha(RED, 235))


def footer(c):
    """The bottom band only: no wordmarks, no printed specs (owner's request)."""
    return


def page_base(seed):
    c = A.Canvas(A.PAGE_W, A.PAGE_H, background=A.rgba(BG))
    sheen(c, 150, 350)
    sheen(c, 730, 950)
    brushed(c, seed)
    strips(c)
    grooves(c)
    c.vignette(0.10)
    footer(c)
    return c


def slot_panel(c, col, row):
    """The rounded panel behind one control slot (mockup: #2A0707, top bevel, bottom rule)."""
    x, y = SX[col], SY[row]
    c.panel((x, y, SW, SH), radius=10, fill=PANEL, outline=EDGE, width=1.0)
    c.rect((x + 2, y + 2, SW - 4, 4), BEVEL)
    c.line([(x + 6, y + 104.5), (x + SW - 6, y + 104.5)], BOTTOM_RULE, 1.0)


def pm_marks(c, col, row):
    """+/- centre-zero marks at the bottom of a bipolar knob's slot (mockup x 32 / 84, y 101)."""
    x, y = SX[col], SY[row]
    c.text("\u2212", x + 32, y + 101, 22, MUTED, "SemiBold", "ms")
    c.text("+", x + 84, y + 101, 22, MUTED, "SemiBold", "ms")


# ---- the two page backgrounds ----------------------------------------------------------------------------------
def page_delay():
    c = page_base(1701)
    column_headers(c, DELAY_HEADERS)
    # panels for the 10 control slots (columns 4 is left bare)
    for col, row in [(0, 0), (1, 0), (2, 0), (0, 1), (1, 1), (2, 1), (0, 2), (1, 2), (2, 2), (1, 3)]:
        slot_panel(c, col, row)
    # +/- marks: the four bipolar delay-loop knobs (column 2, all rows)
    for row in range(4):
        pm_marks(c, 1, row)
    # no printed fader scales: the kit's fader strip fills slot-local y 50..98, so any 22 px
    # label would sit in the cap's travel band and be covered by it (the fader's own value
    # text carries the reading)
    # Safety: printed ON / OFF captions under the kit's pill toggle (slot-local (186, 20, 84, 68))
    x, y = SX[2], SY[2]
    c.text("ON", x + 186, y + 91, 22, MUTED, "SemiBold", "ls")
    c.text("OFF", x + 230, y + 91, 22, MUTED, "SemiBold", "ls")
    c.save(os.path.join(OUT, "page_delay.png"))


def page_filter():
    c = page_base(1702)
    column_headers(c, FILTER_HEADERS)
    # panels for the 14 control slots (r4c4 is the LFO shape indicator strip)
    for row in range(4):
        for col in range(4):
            if (col, row) != (3, 3):
                slot_panel(c, col, row)
    # +/- marks for the seven bipolar knobs
    for col, row in [(1, 0), (3, 0), (1, 1), (3, 1), (0, 2), (2, 2), (0, 3)]:
        pm_marks(c, col, row)
    c.save(os.path.join(OUT, "page_filter.png"))


# ---- the Tweaks page: circuit-board theme (timerizz_tweaks_mockup.svg) -----------------------------------------
BOARD = "ff06170e"            # board substrate (near-black green)
PCB_EDGE = "ff030d07"         # board outline
PCB_BORDER = "b31e5b36"       # inner silkscreen border
MOD_FILL = "e6083a1e"         # module box (green, 90 % over the board)
MOD_EDGE = "f2eae6da"         # module box outline (silkscreen cream)
GOLD = "ffc9a961"             # traces, pads, plated holes
SILK = "ffeae6da"             # silkscreen white
DESIG = "ffb8c4b6"            # component designators
LED_RED = "ffff4a2a"          # LED lenses / red silkscreen accents
POUR = "d907361a"             # ground pour
TRACE = "a8c9a961"            # copper trace (66 % alpha)
PAD_GREY = "ffa8a8a8"         # switch actuators
CHIP_BODY, CHIP_DK, CHIP_EDGE = "ff262626", "ff161616", "ff6e6e6e"

TWEAK_HEADERS = ["FILTER", "DRIVE / DELAY", "OUTPUT", "GROUND"]
# slots that carry a control (col, row): Filter/Slope/Type/FB Tap, Drive + Delay Char +
# Program Morph, Level Trim + Oversampling
TWEAK_SLOTS = [(0, 0), (0, 1), (0, 2), (0, 3), (1, 0), (1, 1), (1, 2), (2, 0), (2, 1)]


def via(c, x, y, r=3.6):
    c.dot(x, y, r, GOLD)
    c.dot(x, y, r * 0.42, "ff04100a")


def hatch(c, x, y, w, h, step=11):
    """Diagonal silkscreen hatch for a pour rect, as short dashes (no clipping needed)."""
    row, yy = 0, y
    while yy < y + h - 3:
        xx = x + (6 if row % 2 else 0)
        while xx < x + w - 6:
            c.line([(xx, yy), (xx + 5, yy + 5)], "30c9a961", 1.0)
            xx += step
        yy += 7
        row += 1


def ic_footprint(c, x, y, w=30, h=28):
    c.panel((x, y, w, h), radius=2, fill=CHIP_DK, outline=CHIP_EDGE, width=1)
    for i in range(3):
        c.rect((x + 4 + i * 10, y + h - 5, 6, 5), GOLD)


def jumper(c, x, y, w=52, h=12, pins=4):
    c.panel((x, y, w, h), radius=2, fill="ff2a2a2a", outline="ff555555", width=1)
    for i in range(pins):
        c.rect((x + 8 + i * 12, y + 3, 6, 6), GOLD)


def led(c, x, y, w=18, h=20):
    c.rect((x, y, w, h), LED_RED)
    c.rect((x + 5, y + 7, 8, 7), "ff05130b")


def trimmer(c, cx, cy, r=24):
    c.ellipse((cx - r, cy - r, 2 * r, 2 * r), fill=CHIP_BODY, outline=CHIP_EDGE, width=2)
    c.dot(cx, cy, r * 0.55, "ff141414")
    c.line([(cx, cy), (cx + r * 0.62, cy - r * 0.55)], SILK, 3)


def dip(c, x, y, w=84, h=32, pos=0.28):
    c.panel((x, y, w, h), radius=4, fill=CHIP_BODY, outline=CHIP_EDGE, width=2)
    c.rect((x + 6, y + 6, w - 12, h - 12), "ff141414")
    c.rect((x + 6 + pos * (w - 38), y + 6, 26, h - 12), PAD_GREY)


def resistor(c, x, y, w=38, h=16):
    c.panel((x, y, w, h), radius=7, fill="ff2e2e24", outline="ff555555", width=1)
    for i, col in enumerate(("ffe8dcc8", "ff6b4a2e", "ffb58a3c")):
        c.rect((x + 8 + i * 6, y, 3.5, h), col)


def capacitor(c, x, y, w=9, h=42):
    c.rect((x, y, w, h), "e6e8dcc8")
    c.rect((x + 1, y + int(h * 0.45), max(2, w - 2), 2.5), "ff1b1b1b")


def diode(c, x, y, w=32, h=14):
    c.panel((x, y, w, h), radius=4, fill="ff2a2a2a", outline="ff555555", width=1)
    c.rect((x + w - 6, y, 4, h), SILK)


def page_tweaks():
    c = A.Canvas(A.PAGE_W, A.PAGE_H, background=A.rgba(BG))
    # the board: same dark-red substrate as the faceplate pages, but the panel is a PCB
    c.panel((10, 6, 1264, 598), radius=16, fill=BOARD, outline=PCB_EDGE, width=2)
    c.panel((12, 8, 1260, 594), radius=14, fill="00000000", outline=PCB_BORDER, width=1)
    c.grain(4, 11)
    c.vignette(0.22)

    # copper routing: rails down the column gaps, buses across the row gaps
    for gx in (322, 642):
        c.line([(gx, 60), (gx, 590)], TRACE, 2.2)
    for gy in (174, 324, 474):
        for x0 in (33, 353, 673):
            c.line([(x0, gy), (x0 + 268, gy)], TRACE, 1.8)
        c.line([(301, gy), (322, gy + 21)], TRACE, 1.8)
        c.line([(621, gy), (642, gy + 21)], TRACE, 1.8)
        c.line([(941, gy), (966, gy + 21)], TRACE, 1.8)
        via(c, 322, gy)
        via(c, 642, gy)
        via(c, 966, gy + 21)
    for gx in (322, 642):
        for gy in (120, 420, 560):
            via(c, gx, gy)

    # ground pour, column 4
    for py in (55, 348):
        c.panel((991, py, 262, 240), radius=8, fill=POUR, outline="80c9a961", width=1)
        hatch(c, 997, py + 6, 250, 228)
    c.text("GND POUR", 1122, 324, 20, DESIG, "SemiBold", "mm", spacing=3)

    # header: silkscreen section titles on the board (no faceplate strip on this page)
    column_headers(c, TWEAK_HEADERS)

    # one silkscreen module box per control slot
    for col, row in TWEAK_SLOTS:
        c.panel((SX[col] + 10, SY[row] + 8, 268, 91), radius=10, fill=MOD_FILL, outline=MOD_EDGE, width=2)

    # ---- populated board area: the mockup's component cluster lives in the slots our
    # layout leaves empty (col 2 rows 3-4, col 3 rows 3-4) - coordinates taken from the mockup.
    # v1.8: column 2 rows 2-3 now carry the Delay Char / Program Morph boxes, so the pad
    # block, its frame and R1 moved right into the free part of column 3 row 3 (x 668-758,
    # clear of R2/C7 at x 782+).
    for i in range(4):
        c.rect((676 + i * 22, 384, 10, 6), GOLD)
        c.rect((676 + i * 22, 438, 10, 6), GOLD)
    c.panel((668, 392, 90, 44), radius=3, fill="00000000", outline="b3eae6da", width=1.5)
    resistor(c, 680, 356)
    c.text("R1", 704, 347, 18, DESIG, "SemiBold", "ls", spacing=1)
    capacitor(c, 404, 534)
    capacitor(c, 486, 568, w=6, h=24)
    diode(c, 540, 515)
    diode(c, 540, 548)
    c.text("C5", 450, 528, 18, DESIG, "SemiBold", "ls", spacing=1)
    c.text("D1", 482, 528, 18, DESIG, "SemiBold", "ls", spacing=1)
    c.text("D2", 482, 561, 18, DESIG, "SemiBold", "ls", spacing=1)
    c.text("CLIP", 540, 586, 18, SILK, "SemiBold", "ls", spacing=2)
    resistor(c, 818, 378)
    resistor(c, 782, 420, w=28, h=16)
    c.text("R2", 842, 369, 18, DESIG, "SemiBold", "ls", spacing=1)
    c.text("C7", 786, 411, 18, DESIG, "SemiBold", "ls", spacing=1)
    ic_footprint(c, 690, 520)
    capacitor(c, 750, 520)
    resistor(c, 800, 540)
    diode(c, 862, 540)
    c.text("IC3", 690, 592, 18, DESIG, "SemiBold", "ls", spacing=1)
    c.text("C8", 726, 516, 18, DESIG, "SemiBold", "ls", spacing=1)
    c.text("C9", 848, 516, 18, DESIG, "SemiBold", "ls", spacing=1)

    # +/- centre-zero marks under the one bipolar knob on this page (Level Trim)
    pm_marks(c, 2, 0)

    # plated mounting holes at the board corners
    for hx, hy in ((34, 32), (1246, 32), (34, 574), (1246, 574)):
        c.ellipse((hx - 9, hy - 9, 18, 18), outline=GOLD, width=3)
        c.dot(hx, hy, 4.5, "ff04100a")

    # footer band, as on the other pages
    c.rect((0, 604, A.PAGE_W, 24), FOOTER)
    c.line([(0, 604), (A.PAGE_W, 604)], "ff4a2320", 1.4)
    c.save(os.path.join(OUT, "page_tweaks.png"))


# ---- the program map strip (DELAY column 4) ------------------------------------------------------------------
# ---- the LFO shape strip (FILTER r3c4 + r4c4) ------------------------------------------------------------------
def wave_points(kind, x0, y0, w=30, amp=7):
    """A small waveform glyph as a polyline centred vertically on y0."""
    if kind == "sine":
        return [(x0 + w * i / 28.0, y0 - amp * math.sin(2 * math.pi * i / 28.0)) for i in range(29)]
    if kind == "tri":
        return [(x0, y0), (x0 + w / 3, y0 - amp), (x0 + 2 * w / 3, y0 + amp), (x0 + w, y0)]
    if kind == "saw":
        return [(x0, y0 + amp), (x0 + w / 2, y0 - amp), (x0 + w / 2, y0 + amp), (x0 + w, y0 - amp)]
    if kind == "sqr":
        return [(x0, y0 - amp), (x0 + w / 4, y0 - amp), (x0 + w / 4, y0 + amp),
                (x0 + 3 * w / 4, y0 + amp), (x0 + 3 * w / 4, y0 - amp), (x0 + w, y0 - amp)]
    if kind == "sh":
        return [(x0, y0 - 2.5), (x0 + w / 4, y0 - 2.5), (x0 + w / 4, y0 + 4),
                (x0 + w / 2, y0 + 4), (x0 + w / 2, y0 - 1.5), (x0 + 3 * w / 4, y0 - 1.5),
                (x0 + 3 * w / 4, y0 + 7), (x0 + w, y0 + 7)]
    if kind == "rnd":                                           # a fixed seeded glide
        rnd = random.Random(7)
        vals = [rnd.uniform(-0.9, 0.9) for _ in range(6)]
        pts = []
        for i in range(29):
            t = i / 28.0 * (len(vals) - 1)
            j = min(int(t), len(vals) - 2)
            f = (1 - math.cos(math.pi * (t - j))) / 2.0
            v = vals[j] + (vals[j + 1] - vals[j]) * f
            pts.append((x0 + w * i / 28.0, y0 - amp * v))
        return pts
    return [(x0, y0), (x0 + w, y0)]


# ---- the knob film strips (kit-cache override) ------------------------------------------------------------------
def cap_gradient(n):
    """The dark metal cap as an RGBA image (n x n, supersampled): radial gradient, top-left highlight."""
    im = Image.new("RGBA", (n, n), (0, 0, 0, 0))
    px = im.load()
    hi, md, lo = A.rgba(CAP_HI), A.rgba(CAP_MID), A.rgba(CAP_LO)
    cx, cy = 0.42 * n, 0.34 * n
    for yy in range(n):
        for xx in range(n):
            d = math.hypot(xx - cx, yy - cy) / (n / 2.0)
            col = A.mix(hi, md, d / 0.55) if d < 0.55 else A.mix(md, lo, min(1.0, (d - 0.55) / 0.45))
            px[xx, yy] = col
    mask = Image.new("L", (n, n), 0)
    ImageDraw.Draw(mask).ellipse((0, 0, n - 1, n - 1), fill=255)
    im.putalpha(mask)
    return im


def knob_static():
    """Everything that does not move: 40 tick dashes, the metal cap, the inner ring."""
    c = A.Canvas(90, 90)
    for k in range(40):
        m = MSTART + MSWEEP * k / 39.0
        c.line([knob_pt(m, RING_R), knob_pt(m, RING_R + RING_LEN)], RUST, 2.6)
    lay = c.layer()
    cap = cap_gradient(int(2 * CAP_R * A.SS))
    lay.alpha_composite(cap, dest=(c._s(KCX - CAP_R), c._s(KCY - CAP_R)))
    c.composite(lay)
    c.ellipse((KCX - CAP_IN, KCY - CAP_IN, 2 * CAP_IN, 2 * CAP_IN), outline=CAP_RING, width=1.0)
    return c


def knob_frames(bipolar, path):
    """127 frames. Draw order matters: the red glow goes UNDER the rust ticks, then the value arc,
    the cream pointer and (bipolar only) the centre mark all sit on the mockup's 12 o'clock axis."""
    base = knob_static()
    frames = []
    for i in range(127):
        m = MSTART + MSWEEP * i / 126.0                         # value angle (0 = 12 o'clock)
        if bipolar:
            m0, m1 = (360.0, m) if m >= 360.0 else (m, 360.0)   # fills outward from 12 o'clock
        else:
            m0, m1 = MSTART, m                                  # fills up from the minimum
        pts = None
        c = A.Canvas(90, 90)
        if m1 - m0 > 0.75:
            pts = A.arc_points(KCX, KCY, ARC_R, ARC_R, m0 - 90.0, m1 - 90.0, 48)
            c.line(pts, A.with_alpha(RED, 71), 12.0)            # glow, beneath the ticks
        c.composite(base.img)                                   # ticks + cap over the glow
        if pts:
            c.line(pts, RED, 6.5)
            for p in (pts[0], pts[-1]):                         # round caps
                c.dot(p[0], p[1], 3.25, RED)
        if bipolar:                                             # centre mark on the 12 o'clock axis
            c.line([knob_pt(0.0, 30), knob_pt(0.0, 38)], CREAM, 4.0)
        p0, p1 = knob_pt(m, 10), knob_pt(m, 23)                 # pointer
        c.line([p0, p1], CREAM, 4.0)
        c.dot(p0[0], p0[1], 2.0, CREAM)
        c.dot(p1[0], p1[1], 2.0, CREAM)
        frames.append(c)
    A.film_strip(frames, os.path.join(OUT, path))


def lfo_frames():
    """FILTER r4c4: the six waveform icons printed in a row, the current one lit. No text."""
    frames = []
    W, H = 278, 107
    pitch, yb = 41.0, 60.0
    x0 = 16.0
    for lit in range(6):
        c = A.Canvas(W, H)
        c.panel((0, 0, W, H), radius=10, fill=PANEL, outline=EDGE, width=1.0)
        c.rect((2, 2, W - 4, 4), BEVEL)
        for i, (_name, kind) in enumerate(SHAPES):
            x = x0 + pitch * i
            on = i == lit
            pts = wave_points(kind, x, yb, w=30, amp=9)
            c.line(pts, BRIGHT if on else A.with_alpha(MUTED, 110), 2.6, glow=3 if on else 0)
            if on:
                c.dot(x + 15, yb + 26, 3.2, RED, glow=3)
        frames.append(c)
    A.film_strip(frames, os.path.join(OUT, "lfo_shape_strip.png"))


# ---- Tweaks page segment buttons: green as the board, copper when selected -------------------
def _seg_button(w, h, top, bottom, outline, outline_w=1):
    """One segment button: rounded rect (r 8), vertical gradient, 1 px outline - the kit's shape,
    drawn here so the Tweaks page's switches sit in the circuit board."""
    ss = 4
    im = Image.new("RGBA", (w * ss, h * ss), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    for y in range(h * ss):
        t = y / max(1, h * ss - 1)
        col = tuple(round(top[i] + (bottom[i] - top[i]) * t) for i in range(3))
        d.line([(0, y), (w * ss, y)], fill=col + (255,))
    mask = Image.new("L", (w * ss, h * ss), 0)
    ImageDraw.Draw(mask).rounded_rectangle((0, 0, w * ss - 1, h * ss - 1), 8 * ss, fill=255)
    im.putalpha(mask)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle((ss // 2, ss // 2, w * ss - 1 - ss // 2, h * ss - 1 - ss // 2), 8 * ss,
                        outline=outline + (255,), width=max(1, int(outline_w * ss)))
    d.line([(10 * ss, 2 * ss), ((w - 10) * ss, 2 * ss)], fill=tuple(min(255, c + 22) for c in top) + (120,),
           width=max(1, ss // 2))
    return im.resize((w, h), Image.LANCZOS)


def seg_buttons():
    """The segment buttons for the Tweaks page: unselected is the board's own green (#083a1e, so a
    switch reads as part of the PCB), the selected segment is copper with a bright rim. The body is
    kept deep enough that the kit's cream caption stays legible on it (3.7:1)."""
    green_top, green_bot, green_edge = (10, 65, 34), (6, 47, 25), (30, 91, 54)
    copper_top, copper_bot, copper_edge = (170, 138, 80), (96, 72, 32), (232, 207, 148)
    for w, n in ((77, 3), (56, 4)):
        _seg_button(w, 56, green_top, green_bot, green_edge).save(os.path.join(OUT, "seg%d_off.png" % n))
        _seg_button(w, 56, copper_top, copper_bot, copper_edge).save(os.path.join(OUT, "seg%d_on.png" % n))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    page_delay()
    page_filter()
    page_tweaks()
    seg_buttons()
    lfo_frames()
    knob_frames(False, "knob_uni.png")
    knob_frames(True, "knob_bi.png")
