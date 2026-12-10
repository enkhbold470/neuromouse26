"""Build the 3D models of the NeuroMouse26 V1 board's parts with CadQuery.

    python make_models.py OUT_DIR [MODELS_JSON [PARTS_STEP]]

Every model is drawn in its own KiCad footprint's coordinates (X right,
Y = -footprint Y, Z up from the board's top face, mm), so KiCad attaches it
with no offset or rotation.  Pad positions come from the converted footprints
in ../kicad/neuromouse26.pretty; body sizes from the part datasheets and from
the modules on the real robot (blue GY-6500, black-PCB ESP32-S3 module, ...).

The parts of the robot that are not on the KiCad board are written too, for
the assembly and the renders: N20 motors in their green 3D-printed mount on
top of the stem, encoder boards and wires, 33.4 mm wheels, the 2S LiPo and its
leads, the black sleeves and paint around the IR sensors, a front skid.  The
EasyEDA project does not hold them; they are measured from a photo of the
robot as built (see hardware/README.md) and good to a millimetre or two.
"""

import math
import os
import sys

import cadquery as cq

# ---------------------------------------------------------------- materials
# The render script picks shaders by these exact colours, keep them unique.
COL = {
    "black":      (0.06, 0.06, 0.07, 1.0),   # epoxy packages
    "body_dark":  (0.12, 0.12, 0.13, 1.0),   # connector plastic
    "tin":        (0.80, 0.80, 0.82, 1.0),   # leads, terminations
    "gold":       (0.86, 0.68, 0.30, 1.0),   # header pins, castellations
    "steel":      (0.72, 0.73, 0.75, 1.0),   # shields, shells, cans
    "alu":        (0.84, 0.85, 0.87, 1.0),   # brackets, capacitor cans
    "ceramic":    (0.62, 0.48, 0.30, 1.0),   # MLCC body
    "white":      (0.93, 0.93, 0.91, 1.0),   # WS2812 body
    "nylon":      (0.92, 0.89, 0.80, 1.0),   # JST PH housing
    "pcb_blue":   (0.05, 0.22, 0.62, 1.0),   # GY-6500 module
    "pcb_dark":   (0.07, 0.08, 0.08, 1.0),   # ESP32-S3-WROOM-1 board
    "pcb_green":  (0.05, 0.36, 0.17, 1.0),   # DRV8833 and buck modules
    "copper":     (0.80, 0.50, 0.25, 1.0),   # antenna trace, gears
    "clear":      (0.86, 0.92, 0.96, 0.35),  # water-clear SFH 4545 epoxy
    "ir_filter":  (0.10, 0.06, 0.14, 1.0),   # TEFT4300 daylight filter
    "led_window": (0.98, 0.95, 0.80, 1.0),   # WS2812 diffuser
    "led_red":    (0.90, 0.06, 0.04, 1.0),   # power LED, lit
    "rubber":     (0.05, 0.05, 0.05, 1.0),   # wheel tyre (black rubber, as on the robot)
    "motor_can":  (0.75, 0.76, 0.78, 1.0),
    "brass":      (0.78, 0.62, 0.32, 1.0),
    # on the robot as built (hardware/v1-aamc-2026/renders, the user's photo)
    "heatshrink": (0.03, 0.03, 0.03, 1.0),   # black sleeve over every IR emitter and detector
    "paint_black": (0.02, 0.02, 0.02, 1.0),  # glossy black over the front arcs, under the sensors
    "pla_green":  (0.15, 0.70, 0.25, 1.0),   # 3D-printed motor mount
    "lipo":       (0.78, 0.79, 0.80, 1.0),   # foil pouch cells under clear tape
    "wire_red":   (0.80, 0.08, 0.06, 1.0),
    "wire_black": (0.04, 0.04, 0.04, 1.0),
    "wire_white": (0.90, 0.90, 0.90, 1.0),
    "wire_blue":  (0.06, 0.20, 0.75, 1.0),
    "wire_green": (0.05, 0.50, 0.30, 1.0),
    "wire_yellow": (0.90, 0.70, 0.10, 1.0),
}


def color(name):
    return cq.Color(*COL[name])


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl_z(cx, cy, r, z0, z1):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((cx, cy, z0))


class Model(object):
    def __init__(self, name):
        self.name = name
        self.parts = {}  # colour -> Workplane (unioned lazily)

    def add(self, colname, shape):
        self.parts.setdefault(colname, []).append(shape)
        return self

    def assembly(self):
        a = cq.Assembly(name=self.name)
        for i, (colname, shapes) in enumerate(self.parts.items()):
            comp = cq.Compound.makeCompound([s.val() if isinstance(s, cq.Workplane) else s for s in shapes])
            a.add(comp, name="%s_%s" % (self.name, colname), color=color(colname))
        return a


# ------------------------------------------------------------ helpers (SMD)
def smd_two_terminal(m, length, width, height, term, body_col, term_col="tin"):
    m.add(body_col, box(-length / 2 + term, length / 2 - term, -width / 2, width / 2, 0, height))
    for s in (-1, 1):
        x0 = s * (length / 2 - term)
        m.add(term_col, box(min(x0, s * length / 2), max(x0, s * length / 2), -width / 2, width / 2, 0, height))
    return m


def gull_lead(m, x_body, x_pad, y, w, z_top, t=0.13):
    """A gull-wing lead from the body edge (x_body) out to the pad (x_pad)."""
    s = 1 if x_pad > x_body else -1
    xm = x_body + s * 0.25
    m.add("tin", box(min(x_body, xm), max(x_body, xm), y - w / 2, y + w / 2, z_top - t, z_top))
    m.add("tin", box(min(xm, xm + s * t), max(xm, xm + s * t), y - w / 2, y + w / 2, 0, z_top))
    m.add("tin", box(min(xm, x_pad + s * 0.2), max(xm, x_pad + s * 0.2), y - w / 2, y + w / 2, 0, t))


def gull_lead_y(m, y_body, y_pad, x, w, z_top, t=0.13):
    s = 1 if y_pad > y_body else -1
    ym = y_body + s * 0.25
    m.add("tin", box(x - w / 2, x + w / 2, min(y_body, ym), max(y_body, ym), z_top - t, z_top))
    m.add("tin", box(x - w / 2, x + w / 2, min(ym, ym + s * t), max(ym, ym + s * t), 0, z_top))
    m.add("tin", box(x - w / 2, x + w / 2, min(ym, y_pad + s * 0.2), max(ym, y_pad + s * 0.2), 0, t))


# ------------------------------------------------------------------- parts
def r0603():
    m = Model("R0603")
    smd_two_terminal(m, 1.6, 0.8, 0.45, 0.3, "black")
    return m


def c0603():
    m = Model("C0603")
    smd_two_terminal(m, 1.6, 0.8, 0.8, 0.3, "ceramic")
    return m


def sod323():
    m = Model("SOD-323")
    m.add("black", box(-0.85, 0.85, -0.65, 0.65, 0.05, 0.9))
    m.add("alu", box(-0.75, -0.45, -0.66, 0.66, 0.89, 0.91))       # cathode band (pad 1)
    for s in (-1, 1):
        m.add("tin", box(min(s * 0.85, s * 1.3), max(s * 0.85, s * 1.3), -0.17, 0.17, 0, 0.12))
    return m


def sot23():
    # pads: 1 (1.15, 0.95), 2 (1.15, -0.95), 3 (-1.15, 0) in footprint coords
    m = Model("SOT-23")
    m.add("black", box(-0.65, 0.65, -1.45, 1.45, 0.1, 1.0))
    for fy in (0.95, -0.95):
        gull_lead(m, 0.65, 1.2, -fy, 0.4, 0.55)
    gull_lead(m, -0.65, -1.2, 0.0, 0.4, 0.55)
    return m


def sot89():
    # pins 1-3 at footprint y=+1.78, tab (pin 4) at y=-1.78
    m = Model("SOT-89")
    m.add("black", box(-2.25, 2.25, -1.25, 1.25, 0.0, 1.5))
    for fx in (-1.5, 0.0, 1.5):
        m.add("tin", box(fx - 0.22, fx + 0.22, -2.1, -1.25, 0, 0.4))
    m.add("tin", box(-0.9, 0.9, 1.25, 2.3, 0, 0.4))
    m.add("tin", box(-0.9, 0.9, -1.25, 1.25, 1.5, 1.52))
    return m


def ws2812():
    m = Model("WS2812B")
    m.add("white", box(-1.6, 1.6, -1.35, 1.35, 0, 1.0).faces(">Z").workplane()
          .circle(1.05).cutBlind(-0.3))
    m.add("led_window", cyl_z(0, 0, 1.05, 0.7, 0.92))
    for fx in (-1.3, 1.3):
        for fy in (-0.88, 0.88):
            m.add("tin", box(fx - 0.45, fx + 0.45, -fy - 0.35, -fy + 0.35, 0, 0.06))
    return m


def elcap4():
    m = Model("CAP-SMD-4x5.4")
    base = (cq.Workplane("XY").rect(4.3, 4.3).extrude(0.6)
            .edges("|Z and <X").chamfer(0.7))   # chamfer on the + side (pad 1, -x)
    m.add("black", base)
    can = cyl_z(0, 0, 2.0, 0.6, 5.4)
    m.add("alu", can)
    m.add("black", cq.Workplane("XY").circle(2.01).extrude(0.02).translate((0, 0, 5.39))
          .intersect(box(0.9, 2.1, -2.1, 2.1, 5.3, 5.5)))         # - marking on top
    for s in (-1, 1):
        m.add("tin", box(min(s * 1.2, s * 2.5), max(s * 1.2, s * 2.5), -0.3, 0.3, 0, 0.1))
    return m


def buzzer5020():
    m = Model("BUZ-5020")
    body = box(-2.5, 2.5, -2.5, 2.5, 0, 2.0).faces(">Z").workplane().center(1.2, 1.2).hole(1.2, 1.0)
    m.add("black", body)
    for fx, fy in ((-1.95, 1.75), (1.95, 1.75), (-1.95, -1.75)):
        m.add("tin", box(fx - 0.6, fx + 0.6, -fy - 0.4, -fy + 0.4, 0, 0.08))
    return m


def tact_5x5():
    m = Model("SW-5.2x5.2")
    m.add("black", box(-2.6, 2.6, -2.6, 2.6, 0, 0.9))
    m.add("steel", box(-2.6, 2.6, -2.6, 2.6, 0.9, 1.05))
    m.add("body_dark", cyl_z(0, 0, 1.25, 1.05, 1.55))
    for fx, fy in ((-3.1, -1.85), (3.1, -1.85), (-3.1, 1.85), (3.1, 1.85)):
        s = 1 if fx > 0 else -1
        m.add("tin", box(min(s * 2.6, fx + s * 0.6), max(s * 2.6, fx + s * 0.6), -fy - 0.35, -fy + 0.35, 0, 0.12))
    return m


def slide_js202011():
    m = Model("SW-JS202011SCQN")
    m.add("steel", box(-4.5, 4.5, -1.8, 1.8, 0, 3.5))
    m.add("black", box(-1.75, -0.25, -0.75, 0.75, 3.5, 5.0))   # actuator, "ON" side
    for fx in (-2.5, 0.0, 2.5):
        for fy in (2.75, -2.75):
            s = 1 if -fy > 0 else -1
            m.add("tin", box(fx - 0.3, fx + 0.3, min(s * 1.8, -fy + s * 0.8), max(s * 1.8, -fy + s * 0.8), 0, 0.15))
    return m


def usb_c():
    # mouth faces footprint +y (model -y); shell from fy=-2.2 to fy=5.2
    m = Model("USB-C-16P")
    y0, y1 = -5.2, 2.2
    w, h, r = 8.94, 3.2, 1.55

    def stadium(width, height, rad):
        return cq.Workplane("XZ").rect(width, height).extrude(-(y1 - y0)).edges("|Y").fillet(rad)
    shell = stadium(w, h, r).translate((0, y0, h / 2))
    cavity = stadium(w - 0.6, h - 0.6, r - 0.3).translate((0, y0 - 0.01, h / 2)).intersect(
        box(-5, 5, y0 - 0.1, y1 - 0.6, -1, 5))
    m.add("steel", shell.cut(cavity))
    m.add("black", box(-3.3, 3.3, y0 + 0.4, y1 - 0.6, h / 2 - 0.35, h / 2 + 0.35))
    for fx, fy in ((-5.07, -1.63), (5.07, -1.63), (-5.07, 2.55), (5.07, 2.55)):
        s = 1 if fx > 0 else -1
        m.add("steel", box(min(s * 4.47, fx + s * 0.5), max(s * 4.47, fx + s * 0.5), -fy - 0.4, -fy + 0.4, 0, 1.2))
    for fx in (-3.23, -2.46, -1.75, -1.25, -0.75, -0.25, 0.25, 0.75, 1.25, 1.75, 2.46, 3.23):
        m.add("gold", box(fx - 0.12, fx + 0.12, 2.2, 3.0, 0, 0.1))
    return m


def jst_ph2_vertical():
    m = Model("JST-PH-2P-V")
    outer = box(-3.0, 3.0, -2.05, 3.05, 0, 6.0)
    inner = box(-2.45, 2.45, -1.5, 2.5, 1.0, 6.1)
    slot = box(-1.6, 1.6, 2.4, 3.2, 3.0, 6.1)          # latch window
    m.add("nylon", outer.cut(inner).cut(slot))
    for fx in (-1.0, 1.0):
        m.add("gold", box(fx - 0.32, fx + 0.32, -0.32, 0.32, -3.0, 5.4))
    return m


def socket_2mm(n=6):
    m = Model("PinSocket_1x%02d_P2.00" % n)
    L = 2.0 * n
    body = box(-L / 2, L / 2, -1.25, 1.25, 0, 4.6)
    for i in range(n):
        x = -L / 2 + 1.0 + 2.0 * i
        body = body.cut(box(x - 0.45, x + 0.45, -0.45, 0.45, 1.6, 4.7))
    m.add("body_dark", body)
    for i in range(n):
        x = -L / 2 + 1.0 + 2.0 * i
        m.add("gold", box(x - 0.25, x + 0.25, -0.25, 0.25, -3.0, 1.6))
    return m


def male_header_254(n):
    m = Model("PinHeader_1x%02d_P2.54" % n)
    L = 2.54 * n
    m.add("black", box(-L / 2, L / 2, -1.27, 1.27, 0, 2.5))
    for i in range(n):
        x = -L / 2 + 1.27 + 2.54 * i
        m.add("gold", box(x - 0.32, x + 0.32, -0.32, 0.32, -3.0, 8.5))
    return m


def led_horizontal(name, d, length, flange_d, flange_t, axis_z, along, pins, body_col, frame=True, sleeve=True):
    """A T-1 / T-1 3/4 LED lying on the board.

    along: unit vector (model XY) from the leads towards the dome.
    pins:  model-XY positions of the two pads.
    The flange's back face sits `start` mm from the pads, along `along`.
    sleeve: the black heat-shrink every sensor LED wears on the robot, shrunk
    over the body and leaving the tip of the dome bare."""
    m = Model(name)
    ax, ay = along
    start = 0.6
    r = d / 2.0
    cyl_len = length - r - flange_t

    def seg(t0, t1, rad):
        # a cylinder from t0 to t1 along the axis
        c = cq.Workplane("YZ").circle(rad).extrude(t1 - t0).translate((t0, 0, 0))
        ang = math.degrees(math.atan2(ay, ax))
        return c.rotate((0, 0, 0), (0, 0, 1), ang)

    cx = sum(p[0] for p in pins) / 2.0
    cy = sum(p[1] for p in pins) / 2.0

    def place(w):
        return w.translate((cx, cy, axis_z))
    flange = seg(start, start + flange_t, flange_d / 2.0)
    # flat on the cathode side of the flange (pad 2 side)
    body = seg(start + flange_t, start + flange_t + cyl_len, r)
    dome = cq.Workplane("XY").sphere(r).translate((start + flange_t + cyl_len, 0, 0)).rotate(
        (0, 0, 0), (0, 0, 1), math.degrees(math.atan2(ay, ax)))
    shell = flange.union(body).union(dome)
    m.add(body_col, place(shell))
    if sleeve:
        sr = flange_d / 2.0 + 0.35
        t1 = start + flange_t + cyl_len + 0.3
        tube = seg(start - 0.4, t1, sr)
        neck = cq.Workplane("YZ").circle(sr).workplane(offset=1.0).circle(r * 0.82).loft().translate((t1, 0, 0))
        neck = neck.rotate((0, 0, 0), (0, 0, 1), math.degrees(math.atan2(ay, ax)))
        m.add("heatshrink", place(tube.union(neck)))
    # leads: up from each pad, then along the axis into the flange
    for (px, py) in pins:
        m.add("tin", box(px - 0.25, px + 0.25, py - 0.25, py + 0.25, -1.8, axis_z + 0.25))
        x0, y0 = px, py
        x1, y1 = px + ax * (start + 0.8), py + ay * (start + 0.8)
        m.add("tin", box(min(x0, x1) - 0.25, max(x0, x1) + 0.25, min(y0, y1) - 0.25, max(y0, y1) + 0.25,
                         axis_z - 0.25, axis_z + 0.25))
    if frame:
        # lead frame seen through clear epoxy: post + reflector cup
        for i, (px, py) in enumerate(pins):
            t0, t1 = start + flange_t, start + flange_t + cyl_len * (0.55 if i == 0 else 0.4)
            ox, oy = px - cx, py - cy
            x0, y0 = cx + ox * 0.7 + ax * t0, cy + oy * 0.7 + ay * t0
            x1, y1 = cx + ox * 0.7 + ax * t1, cy + oy * 0.7 + ay * t1
            w = 0.35 if i else 0.6
            m.add("steel", box(min(x0, x1) - w / 2 * abs(ay) - 0.05, max(x0, x1) + w / 2 * abs(ay) + 0.05,
                               min(y0, y1) - w / 2 * abs(ax) - 0.05, max(y0, y1) + w / 2 * abs(ax) + 0.05,
                               axis_z - 0.25, axis_z + 0.25))
    return m


def sfh4545():
    # pads at footprint (+-1.27, 0); body towards footprint -y = model +y
    return led_horizontal("SFH4545", 5.0, 8.6, 5.8, 1.0, 3.0, (0, 1), [(-1.27, 0), (1.27, 0)], "clear")


def teft4300():
    # pads at footprint (0, +-1.27); body towards footprint -x = model -x
    return led_horizontal("TEFT4300", 3.0, 4.5, 3.4, 0.8, 1.9, (-1, 0), [(0, 1.27), (0, -1.27)],
                          "ir_filter", frame=False)


def pin_spacers(m, pins, h=2.5, w=2.54):
    for (x, y) in pins:
        m.add("black", box(x - w / 2, x + w / 2, y - w / 2, y + w / 2, 0, h))
        m.add("gold", box(x - 0.32, x + 0.32, y - 0.32, y + 0.32, -3.0, h + 1.6 + 1.2))
        m.add("tin", cq.Workplane("XY").circle(0.75).workplane(offset=0.7).circle(0.35).loft()
              .translate((x, y, h + 1.6)))


def esp32_s3_wroom_1():
    # footprint: module x +-9.0, y from -16.45 (antenna) to 9.05; pads around the shield
    m = Model("ESP32-S3-WROOM-1")
    ytop, ybot = 16.45, -9.05          # model y (footprint y negated)
    m.add("pcb_dark", box(-9.0, 9.0, ybot, ytop, 0, 0.8))
    m.add("steel", box(-8.1, 8.1, -8.45, 9.3, 0.8, 3.1)
          .edges("|Z").fillet(0.4).faces(">Z").edges().chamfer(0.15))
    # antenna meander on the free end of the board
    y0 = 10.4
    pts = []
    for i in range(7):
        x = -7.2 + i * 2.1
        pts.append((x, y0))
        pts.append((x, y0 + 4.6))
    for i in range(len(pts) - 1):
        (xa, ya), (xb, yb) = pts[i], pts[i + 1]
        if i % 2 == 0:
            m.add("copper", box(xa - 0.25, xa + 0.25, min(ya, yb), max(ya, yb), 0.8, 0.83))
        else:
            m.add("copper", box(min(xa, xb), max(xa, xb), ya - 0.25, ya + 0.25, 0.8, 0.83))
    # castellations along the three soldered edges
    for i in range(14):
        y = 8.25 - 1.27 * i - 0.0
        if y > -8.6:
            m.add("gold", box(-9.0, -8.6, y - 0.45, y + 0.45, 0, 0.82))
            m.add("gold", box(8.6, 9.0, y - 0.45, y + 0.45, 0, 0.82))
    for i in range(12):
        x = -6.985 + 1.27 * i
        m.add("gold", box(x - 0.45, x + 0.45, ybot, ybot + 0.4, 0, 0.82))
    return m


def drv8833_module():
    # 12 pins in two columns at footprint x=1.52 / 16.52, y=1.52..14.22
    m = Model("DRV8833-module")
    pins = [(1.52, -(1.52 + 2.54 * i)) for i in range(6)] + [(16.52, -(1.52 + 2.54 * i)) for i in range(6)]
    pin_spacers(m, pins)
    z0, z1 = 2.5, 4.1
    cx, cy = 9.02, -8.0
    pcb = box(cx - 9.1, cx + 9.1, cy - 8.0, cy + 8.0, z0, z1)
    for (x, y) in pins:
        pcb = pcb.cut(cyl_z(x, y, 0.5, z0 - 0.1, z1 + 0.1))
    m.add("pcb_green", pcb)            # green, with a red power LED, on the robot
    for (x, y) in pins:
        m.add("gold", cyl_z(x, y, 0.85, z1, z1 + 0.03).cut(cyl_z(x, y, 0.5, z1 - 0.1, z1 + 0.1)))
    # DRV8833PWP (HTSSOP-16) and its passives
    m.add("black", box(cx - 2.5, cx + 2.5, cy - 2.2, cy + 2.2, z1, z1 + 1.1))
    for i in range(8):
        x = cx - 2.275 + 0.65 * i
        for s in (-1, 1):
            m.add("tin", box(x - 0.12, x + 0.12, cy + s * 2.2 - (0.6 if s < 0 else 0), cy + s * 2.2 + (0.6 if s > 0 else 0),
                             z1, z1 + 0.15))
    for (x, y, rot, col) in ((cx - 5.2, cy + 4.5, 0, "ceramic"), (cx + 5.2, cy + 4.5, 0, "ceramic"),
                             (cx - 5.2, cy - 4.5, 0, "black"), (cx + 5.2, cy - 4.5, 0, "ceramic"),
                             (cx, cy + 5.6, 1, "led_red"), (cx, cy - 5.6, 1, "black")):
        L, W = (2.0, 1.25) if not rot else (1.25, 2.0)
        m.add(col, box(x - L / 2, x + L / 2, y - W / 2, y + W / 2, z1, z1 + 0.6))
    return m


def gy6500_module():
    # 10 pins at footprint x=0, y=-11.43..11.43; board extends to +x
    m = Model("GY-6500")
    pins = [(0.0, -(-11.43 + 2.54 * i)) for i in range(10)]
    pin_spacers(m, pins)
    z0, z1 = 2.5, 4.1
    x0, x1, y0, y1 = -1.3, 14.2, -12.75, 12.75
    pcb = box(x0, x1, y0, y1, z0, z1)
    for (x, y) in pins:
        pcb = pcb.cut(cyl_z(x, y, 0.5, z0 - 0.1, z1 + 0.1))
    for y in (-10.2, 10.2):
        pcb = pcb.cut(cyl_z(11.6, y, 1.5, z0 - 0.1, z1 + 0.1))
    m.add("pcb_blue", pcb)
    for (x, y) in pins:
        m.add("gold", cyl_z(x, y, 0.85, z1, z1 + 0.03).cut(cyl_z(x, y, 0.5, z1 - 0.1, z1 + 0.1)))
    for y in (-10.2, 10.2):
        m.add("gold", cyl_z(11.6, y, 2.3, z1, z1 + 0.03).cut(cyl_z(11.6, y, 1.5, z1 - 0.1, z1 + 0.1)))
    cx, cy = 7.0, 0.0
    m.add("black", box(cx - 1.5, cx + 1.5, cy - 1.5, cy + 1.5, z1, z1 + 0.9))        # MPU-6500 QFN-24
    m.add("alu", cyl_z(cx - 0.9, cy + 0.9, 0.18, z1 + 0.9, z1 + 0.91))                 # pin-1 dot
    m.add("black", box(cx - 0.8, cx + 0.8, 5.5, 8.4, z1, z1 + 1.0))                    # LDO SOT-23-5
    for (x, y, col) in ((3.4, 3.2, "ceramic"), (3.4, -3.2, "ceramic"), (10.4, 3.4, "black"),
                        (10.4, -3.4, "black"), (4.0, -7.0, "black"), (6.0, -7.0, "black"),
                        (8.0, -7.0, "ceramic"), (10.0, 6.6, "ceramic")):
        m.add(col, box(x - 0.8, x + 0.8, y - 0.4, y + 0.4, z1, z1 + 0.5))
        m.add("tin", box(x - 0.8, x - 0.55, y - 0.4, y + 0.4, z1, z1 + 0.5))
        m.add("tin", box(x + 0.55, x + 0.8, y - 0.4, y + 0.4, z1, z1 + 0.5))
    return m


def qs1205_module():
    # 4 pins at footprint x=8.89, y=-3.81..3.81; board x -10.1..10.1
    m = Model("QS-1205CME-3A")
    pins = [(8.89, -(-3.81 + 2.54 * i)) for i in range(4)]
    pin_spacers(m, pins)
    z0, z1 = 2.5, 3.7
    pcb = box(-10.1, 10.1, -5.0, 5.0, z0, z1)
    for (x, y) in pins:
        pcb = pcb.cut(cyl_z(x, y, 0.5, z0 - 0.1, z1 + 0.1))
    m.add("pcb_green", pcb)
    for (x, y) in pins:
        m.add("gold", cyl_z(x, y, 0.85, z1, z1 + 0.03).cut(cyl_z(x, y, 0.5, z1 - 0.1, z1 + 0.1)))
    # shielded inductor with its round top, buck IC, caps, set resistor
    m.add("black", box(-6.2, 0.2, -3.2, 3.2, z1, z1 + 3.0).edges("|Z").chamfer(0.6))
    m.add("body_dark", cyl_z(-3.0, 0.0, 2.6, z1 + 3.0, z1 + 3.05))
    m.add("black", box(1.6, 4.6, -1.5, 1.5, z1, z1 + 1.4))
    for (x, y) in ((-8.3, 2.6), (-8.3, -2.6), (2.6, 3.6), (2.6, -3.6)):
        m.add("ceramic", box(x - 1.0, x + 1.0, y - 0.62, y + 0.62, z1, z1 + 1.0))
        m.add("tin", box(x - 1.0, x - 0.7, y - 0.62, y + 0.62, z1, z1 + 1.0))
        m.add("tin", box(x + 0.7, x + 1.0, y - 0.62, y + 0.62, z1, z1 + 1.0))
    m.add("black", box(5.2, 6.2, -0.5, 0.5, z1, z1 + 0.45))
    return m


# -------------------------------------------------------------- drive train
def n20_motor(face_x, axis_y, axis_z, outward):
    """N20 gearmotor (12 x 10 mm, 9 mm gearbox + 15 mm motor) whose gearbox
    face is at x=face_x, shaft pointing to `outward` (-1 = towards -x)."""
    m = Model("N20")

    def prof(x0, x1, w=12.0, h=10.0):
        a, b = min(x0, x1), max(x0, x1)
        c = cq.Workplane("YZ").circle(w / 2).extrude(b - a).translate((a, axis_y, axis_z))
        return c.intersect(box(a - 1, b + 1, axis_y - w / 2, axis_y + w / 2, axis_z - h / 2, axis_z + h / 2))
    s = -outward                      # direction from the face into the motor
    gb0, gb1 = face_x, face_x + s * 9.0
    mo1 = gb1 + s * 15.0
    # gearbox: brass plates with the open gear train and its pins between them
    for xp in (gb0, gb0 + s * 4.1, gb1 - s * 0.8):
        m.add("brass", box(min(xp, xp + s * 0.8), max(xp, xp + s * 0.8), axis_y - 6, axis_y + 6, axis_z - 5, axis_z + 5))
    for (t0, t1, rad, dy, dz) in ((0.8, 2.0, 4.6, 0.0, 0.0), (2.0, 3.0, 3.2, 1.8, 1.2), (2.0, 3.0, 2.0, -2.6, -1.0),
                                  (4.9, 6.2, 4.4, -0.6, 0.4), (6.2, 7.6, 2.8, 2.0, -1.3), (6.2, 8.2, 1.4, -2.4, 1.6)):
        a0, a1 = gb0 + s * t0, gb0 + s * t1
        m.add("brass", cq.Workplane("YZ").circle(rad).extrude(abs(a1 - a0)).translate(
            (min(a0, a1), axis_y + dy, axis_z + dz)))
    for dy in (-4.3, 4.3):
        m.add("steel", cq.Workplane("YZ").circle(0.5).extrude(9.0).translate(
            (min(gb0, gb1), axis_y + dy, axis_z)))
    m.add("motor_can", prof(gb1, mo1))
    m.add("black", prof(mo1, mo1 + s * 1.6, 11.0, 9.0))                       # brush end cap
    for dy in (-3.0, 3.0):
        m.add("tin", box(min(mo1, mo1 + s * 3.0), max(mo1, mo1 + s * 3.0), axis_y + dy - 0.5, axis_y + dy + 0.5,
                         axis_z - 0.1, axis_z + 0.1))
    shaft = cq.Workplane("YZ").circle(1.5).extrude(10.0).translate((min(face_x, face_x - s * 10.0), axis_y, axis_z))
    shaft = shaft.cut(box(min(face_x, face_x - s * 10.0) - 1, max(face_x, face_x - s * 10.0) + 1,
                          axis_y - 2, axis_y + 2, axis_z + 1.0, axis_z + 2))
    m.add("steel", shaft)
    return m


WHEEL_D = 38.0   # both tyres measure 38-40 mm in the photo (include/PinConfig.h's 33.4 mm is V2's)


def wheel(cx, cy, cz, d=WHEEL_D, width=8.0, hub_side=1):
    """N20 wheel on the X axis: black treaded rubber tyre on a white hub."""
    m = Model("wheel")
    r = d / 2.0
    rim_r = r - 3.6
    x0 = cx - width / 2
    tyre = cq.Workplane("YZ").circle(r).circle(rim_r).extrude(width).translate((x0, cy, cz))
    for i in range(72):
        a = 360.0 / 72 * i
        g = box(x0 - 0.1, x0 + width + 0.1, cy - 0.3, cy + 0.3, cz + r - 0.5, cz + r + 0.2).rotate(
            (cx, cy, cz), (cx + 1, cy, cz), a)
        tyre = tyre.cut(g)
    m.add("rubber", tyre)
    # the hub: a white disc recessed on the outer face, boss on the motor side
    rim = cq.Workplane("YZ").circle(rim_r + 0.2).extrude(width - 1.0).translate((x0 + 0.5, cy, cz))
    face = x0 + 0.5 if hub_side > 0 else x0 + width - 0.5
    rim = rim.cut(cq.Workplane("YZ").circle(rim_r - 1.2).extrude(1.2).translate(
        (face - (0 if hub_side > 0 else 1.2), cy, cz)))
    boss_x = x0 + width - 0.6 if hub_side > 0 else x0 - 1.4
    rim = rim.union(cq.Workplane("YZ").circle(3.6).extrude(2.0).translate((boss_x, cy, cz)))
    rim = rim.cut(cq.Workplane("YZ").circle(1.5).extrude(width + 4).translate((x0 - 2, cy, cz)))
    m.add("white", rim)
    return m


# ------------------------------------------------------------------- output
FOOTPRINT_MODELS = {
    # footprint name in neuromouse26.pretty -> builder
    "R0603_NEW": r0603,
    "C0603": c0603,
    "SOD-323_L1.7-W1.3-LS2.6-RD-1": sod323,
    "SOT-23_L2.9-W1.3-P1.90-LS2.4-BR": sot23,
    "SOT-89B_L4.5-W2.5-P1.50-LS4.0-BL": sot89,
    "LED-SMD_4P-L3.2-W2.7-TL-WS2812B-1209": ws2812,
    "CAP-SMD_BD4.0-L4.3-W4.3-FD_865060240001": elcap4,
    "BUZ-SMD_3P-SMD5020-ZK": buzzer5020,
    "SW-SMD_4P-L5.2-W5.2-P3.70-LS6.4-TS-076S-015180-P": tact_5x5,
    "SW-SMD_JS202011SCQN": slide_js202011,
    "USB-C-SMD_TYPE-C-16PIN": usb_c,
    "CONN-TH_2P-P2.00_L5.1-W6.0": jst_ph2_vertical,
    "HDR-TH_6P-P2.00-V-F_C9900209940": lambda: socket_2mm(6),
    "HDR-TH_2P-P2.54-V-M_PZ254V-21-02-A31-1120": lambda: male_header_254(2),
    "HDR-TH_4P-P2.54-V-M": lambda: male_header_254(4),
    "LED-TH_BD5.6-P2.54-FD": sfh4545,
    "SENSOR-TH_TEFT4300": teft4300,
    "WIFIM-SMD_ESP32-S3-WROOM-1-N8": esp32_s3_wroom_1,
    "DRV8833": drv8833_module,
    "MPU6500-breakout-board": gy6500_module,
    "library_QS-1205CME-3A_MINIDC-DC_12-24Vto5V3A_1.8V_2.5V_3.3V_5V_9V_12V": qs1205_module,
}

# Board geometry (mm, board frame: X right, Y towards the front, origin at the
# EasyEDA origin, Z=0 on the board's bottom face), from the KiCad board.
BOARD_T = 1.6
CX = 40.26                       # centre line of the board
HEAD_ARCS = ((33.26, 67.26), (47.26, 67.26))   # the two R33 arcs of the head
HEAD_R = 33.0

# The robot as built (photo in hardware/README.md): N20 motors lie on top of
# the stem in a green 3D-printed mount, gearboxes out through its sides, with
# magnetic encoder boards on their back ends meeting in the middle.  These
# numbers are measured from that photo (about 10 px/mm), not from a drawing.
AXLE_Y = 30.0                    # wheel axle, mm from the stem's back edge
AXLE_Z = 12.8                    # motor axis above the board's bottom face
GEARBOX_FACE = 6.1               # left gearbox output face (right: mirrored)
MOUNT_X = (14.6, 29.0)           # left motor housing of the mount (right: mirrored)
MOUNT_Y = (17.0, 44.0)
GROUND = AXLE_Z - WHEEL_D / 2.0


def mirror_x(x):
    return 2 * CX - x


WIRE_R = 0.85                    # 24 AWG hook-up wire, 1.7 mm over the insulation


def wire(points, r=WIRE_R):
    """A round wire through `points`: a cylinder for each straight run and a
    ball at each corner, so pass enough points to follow a bend (see arc()).
    Plain cylinders and spheres keep the STEP small; a swept wire costs
    ten times as much."""
    pts = [cq.Vector(*p) for p in points]
    pts = [p for i, p in enumerate(pts) if i == 0 or (p - pts[i - 1]).Length > 1e-6]
    solids = []
    for a, b in zip(pts, pts[1:]):
        d = b - a
        solids.append(cq.Solid.makeCylinder(r, d.Length, a, d.normalized()))
    for p in pts[1:-1]:
        solids.append(cq.Solid.makeSphere(r, p, angleDegrees1=-90, angleDegrees2=90))
    return cq.Compound.makeCompound(solids)


def smooth(points, n):
    """`n` straight runs along a spline through `points`, for wire()."""
    spline = cq.Edge.makeSpline([cq.Vector(*p) for p in points])
    return [spline.positionAt(i / float(n)).toTuple() for i in range(n + 1)]


def arc(c, r, a0, a1, step=15.0, plane="xy", at=0.0):
    """Points on a circle of radius `r` about `c` from a0 to a1 degrees, in
    the xy plane (at z=`at`) or the yz / xz plane (at x / y = `at`)."""
    n = max(1, int(round(abs(a1 - a0) / step)))
    out = []
    for i in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * i / n)
        u, v = c[0] + r * math.cos(a), c[1] + r * math.sin(a)
        out.append({"xy": (u, v, at), "yz": (at, u, v), "xz": (u, at, v)}[plane])
    return out


MOUNT_TOP = AXLE_Z + 6.2
MOUNT_EDGE_R = 3.0               # rounding along the top edges of the mount


def motor_mount():
    """The green 3D-printed mount: a housing over each motor, hollow
    underneath for the parts on the board (C10, C11, C16, U20), joined by
    a strap at the back and the battery deck at the front."""
    m = Model("motor_mount")
    top = MOUNT_TOP
    for side in (0, 1):
        x0, x1 = MOUNT_X if side == 0 else sorted(mirror_x(x) for x in MOUNT_X)
        blk = box(x0, x1, MOUNT_Y[0], MOUNT_Y[1], BOARD_T, top).edges("|X and >Z").fillet(MOUNT_EDGE_R)
        tunnel = cq.Workplane("YZ").rect(12.2, 10.2).extrude(x1 - x0 + 2).translate((x0 - 1, AXLE_Y, AXLE_Z))
        # open at the back and towards the middle, walls on the outside and the front
        px0, px1 = (x0 + 1.6, x1 + 1.0) if side == 0 else (x0 - 1.0, x1 - 1.6)
        pocket = box(px0, px1, MOUNT_Y[0] - 1.0, MOUNT_Y[1] - 1.6, BOARD_T - 0.1, AXLE_Z - 5.0)
        m.add("pla_green", blk.cut(tunnel).cut(pocket))
    # the strap over the motors' back ends (clear of U3 below it), and the deck
    # (its back edge is rounded on the same circle as the housings', so the
    # encoder leads lie over both alike)
    sx0, sx1 = MOUNT_X[1], mirror_x(MOUNT_X[1])
    yc, zc = MOUNT_Y[0] + MOUNT_EDGE_R, top - MOUNT_EDGE_R
    corner = box(sx0 - 1, sx1 + 1, MOUNT_Y[0] - 1, yc, zc, top + 1).cut(
        cq.Workplane("YZ").circle(MOUNT_EDGE_R).extrude(sx1 - sx0 + 4).translate((sx0 - 2, yc, zc)))
    m.add("pla_green", box(sx0, sx1, MOUNT_Y[0], MOUNT_Y[0] + 2.9, top - 3.1, top).cut(corner))
    m.add("pla_green", box(MOUNT_X[1], mirror_x(MOUNT_X[1]), AXLE_Y + 8.0, MOUNT_Y[1], top - 2.0, top))
    return m


# Encoder leads, as in the photo: each bundle leaves its socket outwards,
# folds back under itself on top of the housing, runs to the back edge and
# drops behind the mount; the two bundles cross there, each as three
# stacked pairs, the right one above, and end in the far header from above.
ENC_PITCH = 2.0
ENC_Y = AXLE_Y - 2.5             # centre of the encoder socket
LEFT_WIRES = ("blue", "green", "yellow", "black", "red", "white")     # front to back
RIGHT_WIRES = ("red", "black", "yellow", "green", "blue", "white")
SOCKET_X = 33.1                  # outer face of the left encoder socket


def encoder(side):
    """Magnetic encoder board on the motor's back end, with its JST PH socket."""
    m = Model("encoder_%d" % side)
    xb = 31.9 if side == 0 else mirror_x(32.9)
    m.add("pcb_green", box(xb, xb + 1.0, AXLE_Y - 6.0, AXLE_Y + 6.0, AXLE_Z - 4.8, AXLE_Z + 4.8))
    cx0 = SOCKET_X if side == 0 else mirror_x(SOCKET_X + 4.2)
    m.add("white", box(cx0, cx0 + 4.2, ENC_Y - 7.5, ENC_Y + 7.5, AXLE_Z - 3.0, MOUNT_TOP + 4.0))
    return m


def encoder_wire_paths():
    """{(side, j): [points]} for the twelve encoder wires (left encoder to
    H12, right encoder to H8); j counts from the front of the socket."""
    top = MOUNT_TOP
    gap = 2 * WIRE_R + 0.15                         # wire to wire, centre to centre
    z_lo = top + WIRE_R + 0.1                       # resting on the housing
    z_hi = z_lo + gap                               # the run on top of it
    yc, zc = MOUNT_Y[0] + MOUNT_EDGE_R, top - MOUNT_EDGE_R   # the mount's rounded back edge
    r_edge = z_lo - zc                              # the leads' bend over it
    y_back = yc - r_edge - 0.8                      # where they turn back under the mount
    paths = {}
    for side in (0, 1):
        f = (lambda p: p) if side == 0 else (lambda p: (mirror_x(p[0]), p[1], p[2]))
        layers = (9.7, 9.7 + gap) if side == 0 else (9.7 + 2 * gap, 9.7 + 3 * gap)   # right bundle on top
        for j in range(6):
            pair, upper = divmod(j, 2)
            z = layers[upper]
            y = ENC_Y + (2.5 - j) * ENC_PITCH             # socket contact
            yh = 6.86 + (2.5 - j) * 2.0                   # header socket contact
            x_leg = SOCKET_X - WIRE_R - 0.1 - gap * j     # where it runs back
            x_fold = SOCKET_X - WIRE_R - 0.1 - gap * 5 - 1.2
            pts = [(SOCKET_X, y, z_hi), (x_fold, y, z_hi)]
            pts += arc((x_fold, (z_hi + z_lo) / 2), gap / 2, 90, 270, 30, "xz", y)
            pts += arc((x_leg - 1.0, y - 1.0), 1.0, 90, 0, 30, "xy", z_lo)
            pts.append((x_leg, yc, z_lo))
            pts += arc((yc, zc), r_edge, 90, 180, 15, "yz", x_leg)
            pts += arc((y_back, z + 0.8), 0.8, 0, -90, 30, "yz", x_leg)     # down, then back
            rad = 1.2 + gap * pair                        # the pair turns towards the far side
            pts += arc((x_leg + rad, y_back), rad, 180, 270, 15, "xy", z)
            lane = y_back - rad
            peel = (55.5, 54.0, 52.5)[pair]               # where it turns down to its pin
            pts += [(peel, lane - 1.0, z), (57.6, yh, z)]
            pts += arc((57.6, z - 1.2), 1.2, 90, 0, 30, "xz", yh)       # and straight down into it
            pts.append((58.8, yh, 6.3))
            paths[(side, j)] = [f(p) for p in pts]
    return paths


def encoder_wires():
    m = Model("encoder_wires")
    for (side, j), pts in sorted(encoder_wire_paths().items()):
        m.add("wire_" + (LEFT_WIRES, RIGHT_WIRES)[side][j], wire(pts))
    return m


BATTERY_Z = AXLE_Z + 6.4          # underside of the cells, on the mount


def battery_lead_paths():
    """{(side, colour): [points]}: the battery leads, from the plugs in
    H6 (left) and H7 (right) round the mount to the battery's ends."""
    z0 = BATTERY_Z
    paths = {}
    for side, hx, sign in ((0, 14.22, 1), (1, 66.29, -1)):
        f = (lambda x: x) if side == 0 else mirror_x
        ex = 20.4 if side == 0 else 61.0
        for col, dy in (("red", 1.0), ("black", -1.0)):
            o = 1.1 * dy                # side by side, red on the outside of the bend
            back = dy * sign > 0        # the lead in the plug's back pin passes over the other
            pts = [(hx, 56.26 + dy * sign, 8.2), (hx, 56.26 + dy * sign, 13.0 if back else 10.4),
                   (f(12.4 - o), 51.0 - (0.0 if back else 1.5), 13.0 if back else 11.2),
                   (f(10.4 - o), 45.0, 14.2),
                   (f(14.0 - 0.7 * o), 40.4 - 0.7 * o, z0 + 1.0), (f(18.5), 39.6 - o, z0 + 2.6),
                   (ex + (0.6 if side else -0.6), 39.6 - o, z0 + 3.0)]
            paths[(side, col)] = smooth(pts, 16)
    return paths


def battery():
    """300 mAh 2S LiPo: two pouch cells taped together, resting on the mount,
    leads to the JST PH sockets H6 (left) and H7 (right)."""
    m = Model("battery")
    z0 = BATTERY_Z
    for (y0, y1, h) in ((35.7, 44.6, 6.6), (44.4, 59.0, 6.0)):
        cell = box(20.4, 61.0, y0, y1, z0, z0 + h).edges("|X").fillet(2.0).edges("|Y").fillet(1.2)
        m.add("lipo", cell)
    for (side, col), pts in battery_lead_paths().items():
        m.add("wire_" + col, wire(pts))
    for hx, sign in ((14.22, 1), (66.29, -1)):
        # the plug in the socket (jst_ph2_vertical, turned with the footprint)
        px = hx + 0.5 * sign
        m.add("white", box(px - 1.95, px + 1.95, 56.26 - 2.4, 56.26 + 2.4, BOARD_T + 1.0, BOARD_T + 7.4))
    return m


def front_arcs():
    """The glossy black coat over the outer band of both front arcs, where the
    sensors lie in it (it keeps their light out of the board); measured from
    the photo."""
    m = Model("front_arcs")
    z0 = BOARD_T + 0.06

    def width(t):          # band width (mm) at t degrees from the top of the arc
        return 9.0 * min(1.0, max(0.0, (t - 12.0) / 20.0)) ** 0.5

    for side in (0, 1):
        (cx, cy) = HEAD_ARCS[side]
        sgn = -1 if side == 0 else 1
        def at(t, rad):
            a = math.radians(90.0 - sgn * t)           # left arc sweeps 100..180 deg
            return (cx + rad * math.cos(a), cy + rad * math.sin(a))
        top, mid, end = at(12.0, HEAD_R), at(50.0, HEAD_R), at(90.0, HEAD_R)
        inner = [at(t, HEAD_R - width(t)) for t in (90, 78, 66, 54, 42, 34, 28, 23, 19, 16, 14)] + [top]
        shape = (cq.Workplane("XY").moveTo(*top).threePointArc(mid, end)
                 .lineTo(end[0], 64.0).lineTo(end[0] - sgn * width(90.0), 64.0)
                 .lineTo(*inner[0]).spline(inner[1:], includeCurrent=True).close()
                 .extrude(0.04).translate((0, 0, z0)))
        m.add("paint_black", shape)
    return m


def robot_parts():
    """Everything on the robot that is not on the KiCad board: drive train,
    motor mount, encoders and their wiring, battery, the black front arcs, skid."""
    a = cq.Assembly(name="robot")
    for side in (0, 1):
        outward = -1 if side == 0 else 1
        face_x = GEARBOX_FACE if side == 0 else mirror_x(GEARBOX_FACE)
        for nm, mdl in (("motor", n20_motor(face_x, AXLE_Y, AXLE_Z, outward)),
                        ("wheel", wheel(face_x + outward * 5.6, AXLE_Y, AXLE_Z, hub_side=-outward)),
                        ("encoder", encoder(side))):
            a.add(mdl.assembly(), name="%s_%d" % (nm, side))
    for mdl in (motor_mount(), encoder_wires(), battery(), front_arcs()):
        a.add(mdl.assembly(), name=mdl.name)
    # Front skid: the board's nose rests on a small nylon foot.
    r = -GROUND / 2.0
    sx, sy = CX, 86.0
    a.add(cyl_z(sx, sy, r, GROUND + r, 0.0).val(), name="skid_body_dark", color=color("body_dark"))
    a.add(cq.Workplane("XY").sphere(r).translate((sx, sy, GROUND + r)).val(), name="skid_white",
          color=color("white"))
    return a


def main(out_dir, models_json=None, parts_step=None):
    """Write every model to OUT_DIR, and MODELS_JSON (footprint -> model) for
    tools/easyeda2kicad/epro2_pcb.py --models."""
    import json
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    mapping = {}
    for fp, build in sorted(FOOTPRINT_MODELS.items()):
        m = build()
        path = os.path.join(out_dir, m.name + ".step")
        m.assembly().export(path)
        mapping[fp] = {"file": "${KIPRJMOD}/3dmodels/%s.step" % m.name}
        print("wrote", path)
    if models_json:
        with open(models_json, "w") as f:
            json.dump(mapping, f, indent=2, sort_keys=True)
            f.write("\n")
    parts_step = parts_step or os.path.join(out_dir, "robot-parts.step")
    robot_parts().export(parts_step)
    print("wrote", parts_step)


if __name__ == "__main__":
    main(*(sys.argv[1:4] or ["models"]))
