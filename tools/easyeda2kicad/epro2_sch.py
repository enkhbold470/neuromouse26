"""Convert an EasyEDA Pro schematic (from an .epro2 project) to KiCad.

    python3 epro2_sch.py PROJECT.epro2 "BOARD TITLE" OUT.kicad_sch \
        --lib neuromouse26 --sym-lib neuromouse26.kicad_sym --project NAME \
        [--root-uuid UUID]

Writes the schematic and a symbol library holding every symbol it uses.
Plain Python 3 (no KiCad needed); run `kicad-cli sch upgrade` afterwards if
you want the file saved in the newest format.

Conventions, checked against the PCB netlist of the same project:
  * EasyEDA schematic units are 10 mil (0.254 mm); pages and symbols are
    Y-down, like a KiCad schematic, but KiCad symbol libraries are Y-up.
  * A PIN record's (x, y) is the connection point and its rotation points
    from there into the symbol body, which is exactly KiCad's pin angle.
  * Part rotation is counter-clockwise on screen, as in KiCad.
  * Wires carry their net name in a NET attribute; EasyEDA joins wires by
    that name, so every named wire gets a KiCad label (power-flag nets are
    left to the power symbols).
Reference pictures (OBJ records) and the drawing frame are not copied.
"""

import argparse
import math
import os
import re
import sys
import uuid as uuidlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import epro2  # noqa: E402

U = 0.254          # mm per schematic unit
FONT = 1.27        # mm, KiCad default text size
GRID = 5           # EasyEDA units per 50 mil grid step
FRAME_TITLES = ("Drawing-Symbol",)
PAPERS = [("A4", 297, 210), ("A3", 420, 297), ("A2", 594, 420),
          ("A1", 841, 594), ("A0", 1189, 841)]

PIN_TYPES = {
    # EasyEDA marks nearly every library pin "IN" by default, so IN stays
    # passive; otherwise KiCad's ERC would flag every resistor and capacitor.
    "IN": "passive", "": "passive", "UNDEFINED": "passive", "PASSIVE": "passive",
    "OUT": "output", "BI": "bidirectional", "POWER": "power_in",
    "OPEN_COLLECTOR": "open_collector", "OPEN_EMITTER": "open_emitter",
    "TRI_STATE": "tri_state", "HIZ": "tri_state",
}
PIN_SHAPES = {"NONE": "line", "CLOCK": "clock", "INVERTED": "inverted",
              "INVERTED_CLOCK": "inverted_clock", "": "line", None: "line"}


def q(v):
    return "%g" % round(v, 4)


def s(text):
    text = "" if text is None else str(text)
    return '"%s"' % text.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")


def font(size=FONT, hide=False, justify=None):
    out = "(effects (font (size %s %s))" % (q(size), q(size))
    if justify:
        out += " (justify %s)" % justify
    if hide:
        out += " hide"
    return out + ")"


class Uuids(object):
    """Stable UUIDs, so re-running the converter gives a clean git diff."""

    def __init__(self, seed):
        self.seed = seed
        self.n = 0

    def __call__(self, key=None):
        if key is None:
            self.n += 1
            key = "auto-%d" % self.n
        return str(uuidlib.uuid5(uuidlib.NAMESPACE_URL, "easyeda2kicad/%s/%s" % (self.seed, key)))


# --------------------------------------------------------------------------
# Symbols
# --------------------------------------------------------------------------

def rot_y_down(x, y, deg):
    """Rotate (x, y) counter-clockwise on screen, in Y-down coordinates."""
    a = math.radians(deg)
    c, sn = round(math.cos(a), 9), round(math.sin(a), 9)
    return x * c + y * sn, -x * sn + y * c


class Symbol(object):
    def __init__(self, doc, name):
        self.doc = doc
        self.name = name
        self.pins = []        # dicts: x, y, rot, length, number, name, type, shape, show
        self.graphics = []    # s-expression strings (Y-up mm)
        self.power = False
        self.ref_prefix = "U"
        self.global_net = None
        self._read()

    def _read(self):
        recs = self.doc.records
        attrs = epro2.attr_map(recs)
        # docType 18 marks net flags (power, ground, net ports): the placed
        # flag's "Global Net Name" / "Name" is the net, like a KiCad power symbol
        if self.doc.meta().get("docType") == 18:
            self.power = True
            self.global_net = self.doc.title
        for h, b in recs:
            t = h["type"]
            if not isinstance(b, dict):
                continue
            if t == "ATTR" and not b.get("parentId"):
                if b.get("key") == "Global Net Name" and b.get("value"):
                    self.global_net = b["value"]
                elif b.get("key") == "Designator" and b.get("value"):
                    self.ref_prefix = re.sub(r"[?\d]+$", "", b["value"]) or "U"
            elif t == "PIN":
                pa = attrs.get(h["id"], {})
                num = (pa.get("Pin Number") or {}).get("value") or str(len(self.pins) + 1)
                nm = (pa.get("Pin Name") or {}).get("value") or ""
                ptype = ((pa.get("Pin Type") or {}).get("value") or "").upper()
                self.pins.append({
                    "x": b["x"], "y": b["y"], "rot": (b.get("rotation") or 0) % 360,
                    "length": b.get("length") or 0, "number": str(num), "name": nm,
                    "type": PIN_TYPES.get(ptype, "passive"),
                    "shape": PIN_SHAPES.get(b.get("pinShape"), "line"),
                    "show": b.get("display", True) is not False,
                    "show_name": bool((pa.get("Pin Name") or {}).get("valueVisible")),
                    "show_num": bool((pa.get("Pin Number") or {}).get("valueVisible")),
                })
            elif t in ("POLY", "RECT", "CIRCLE", "ELLIPSE", "ARC", "TEXT"):
                g = self._graphic(t, b)
                if g:
                    self.graphics.append(g)
        if self.power:
            self.ref_prefix = "#PWR"

    @staticmethod
    def _fill(b):
        fc = b.get("fillColor")
        if fc and str(fc).lower() not in ("none", "transparent"):
            return "(fill (type outline))" if str(fc).lower() in ("#000000", "#000080") else "(fill (type background))"
        return "(fill (type none))"

    @staticmethod
    def _stroke(b):
        w = b.get("strokeWidth")
        style = {"DASH": "dash", "SHORT_DASH": "dash", "DOT": "dot"}.get(b.get("strokeStyle") or "", "default")
        return "(stroke (width %s) (type %s))" % (q((w or 0) * U if w and w > 1 else 0), style)

    def _graphic(self, t, b):
        def p(x, y):
            return "(xy %s %s)" % (q(x * U), q(-y * U))
        if t == "POLY":
            pts = b.get("points") or []
            if len(pts) < 2:
                return None
            xs = [p(pt["x"], pt["y"]) for pt in pts]
            if b.get("closed") and (pts[0]["x"], pts[0]["y"]) != (pts[-1]["x"], pts[-1]["y"]):
                xs.append(xs[0])
            return "(polyline (pts %s) %s %s)" % (" ".join(xs), self._stroke(b), self._fill(b))
        if t == "RECT":
            x1, y1, x2, y2 = b["dotX1"], b["dotY1"], b["dotX2"], b["dotY2"]
            return "(rectangle (start %s %s) (end %s %s) %s %s)" % (
                q(x1 * U), q(-y1 * U), q(x2 * U), q(-y2 * U), self._stroke(b), self._fill(b))
        if t == "CIRCLE":
            return "(circle (center %s %s) (radius %s) %s %s)" % (
                q(b["centerX"] * U), q(-b["centerY"] * U), q(abs(b["radius"]) * U), self._stroke(b), self._fill(b))
        if t == "ELLIPSE":
            rx, ry = abs(b.get("radiusX") or 0), abs(b.get("radiusY") or 0)
            cx, cy = b["centerX"], b["centerY"]
            if abs(rx - ry) < 1e-6:
                return "(circle (center %s %s) (radius %s) %s %s)" % (
                    q(cx * U), q(-cy * U), q(rx * U), self._stroke(b), self._fill(b))
            pts = [p(cx + rx * math.cos(math.radians(a)), cy + ry * math.sin(math.radians(a)))
                   for a in range(0, 361, 15)]
            return "(polyline (pts %s) %s %s)" % (" ".join(pts), self._stroke(b), self._fill(b))
        if t == "ARC":
            if all(k in b for k in ("startX", "startY", "referenceX", "referenceY", "endX", "endY")):
                return "(arc (start %s %s) (mid %s %s) (end %s %s) %s (fill (type none)))" % (
                    q(b["startX"] * U), q(-b["startY"] * U), q(b["referenceX"] * U), q(-b["referenceY"] * U),
                    q(b["endX"] * U), q(-b["endY"] * U), self._stroke(b))
            return None
        if t == "TEXT":
            if not b.get("value"):
                return None
            return "(text %s (at %s %s %d) %s)" % (
                s(b["value"]), q(b["x"] * U), q(-b["y"] * U), int((b.get("rotation") or 0) % 360 * 10),
                font(justify="left bottom"))
        return None

    def sexpr(self, lib_prefix=""):
        name = lib_prefix + self.name
        hide_num = not any(p["show_num"] for p in self.pins) or self.power
        hide_name = not any(p["show_name"] for p in self.pins) or self.power
        out = ["(symbol %s" % s(name)]
        if self.power:
            out.append("  (power)")
        if hide_num:
            out.append("  (pin_numbers hide)")
        out.append("  (pin_names (offset 0.254)%s)" % (" hide" if hide_name else ""))
        out.append("  (exclude_from_sim no) (in_bom %s) (on_board yes)" % ("no" if self.power else "yes"))
        value = self.global_net if self.power else self.name
        out.append("  (property \"Reference\" %s (at 0 0 0) %s)" % (s(self.ref_prefix), font(hide=self.power)))
        out.append("  (property \"Value\" %s (at 0 0 0) %s)" % (s(value), font()))
        for key in ("Footprint", "Datasheet", "Description"):
            out.append("  (property %s \"\" (at 0 0 0) %s)" % (s(key), font(hide=True)))
        if self.power:
            out.append("  (property \"ki_keywords\" \"power-flag\" (at 0 0 0) %s)" % font(hide=True))
        out.append("  (symbol %s" % s(self.name + "_0_1"))
        out.extend("    " + g for g in self.graphics)
        out.append("  )")
        out.append("  (symbol %s" % s(self.name + "_1_1"))
        for p in self.pins:
            etype = "power_in" if self.power else p["type"]
            out.append("    (pin %s %s (at %s %s %d) (length %s)%s (name %s %s) (number %s %s))" % (
                etype, p["shape"], q(p["x"] * U), q(-p["y"] * U), p["rot"], q(p["length"] * U),
                "" if p["show"] else " hide", s(p["name"] or "~"), font(), s(p["number"]), font()))
        out.append("  )")
        out.append(")")
        return "\n".join(out)


class SymbolLib(object):
    def __init__(self, prj):
        self.prj = prj
        self.by_uuid = {}
        self.names = set()

    def get(self, sym_uuid):
        if sym_uuid in self.by_uuid:
            return self.by_uuid[sym_uuid]
        doc = self.prj.by_uuid.get(sym_uuid)
        if doc is None:
            return None
        title = epro2.TITLE_EN.get(doc.title, doc.title) or sym_uuid
        name = epro2.safe_name(title).replace(" ", "_")
        base, n = name, 2
        while name in self.names:
            name = "%s_%d" % (base, n)
            n += 1
        self.names.add(name)
        sym = Symbol(doc, name)
        self.by_uuid[sym_uuid] = sym
        return sym

    def write(self, path):
        with open(path, "w") as f:
            f.write("(kicad_symbol_lib (version 20231120) (generator \"easyeda2kicad\") (generator_version \"1.0\")\n")
            for sym in sorted(self.by_uuid.values(), key=lambda x: x.name):
                f.write(sym.sexpr() + "\n")
            f.write(")\n")


# --------------------------------------------------------------------------
# Schematic page
# --------------------------------------------------------------------------

ALIGN = {
    "LEFT_BOTTOM": (0, -1), "LEFT_MIDDLE": (0, -0.5), "LEFT_TOP": (0, 0),
    "CENTER_BOTTOM": (-0.5, -1), "CENTER_MIDDLE": (-0.5, -0.5), "CENTER_TOP": (-0.5, 0),
    "RIGHT_BOTTOM": (-1, -1), "RIGHT_MIDDLE": (-1, -0.5), "RIGHT_TOP": (-1, 0),
}


def text_box_center(x, y, text, align, rot):
    """Centre (EasyEDA units) of a text drawn from anchor (x, y)."""
    w = len(text) * 4.2   # ~1.07 mm per char at KiCad's 1.27 mm font
    h = 5.0
    fx, fy = ALIGN.get(align or "LEFT_BOTTOM", (0, -1))
    cx, cy = (fx + 0.5) * w, (fy + 0.5) * h      # offset of centre from anchor, unrotated
    if rot in (90, 270):
        cx, cy = rot_y_down(cx, cy, rot)
    return x + cx, y + cy


class Page(object):
    def __init__(self, prj, page_doc, lib, symlib, project, root_uuid):
        self.prj = prj
        self.doc = page_doc
        self.lib = lib
        self.symlib = symlib
        self.project = project
        self.root_uuid = root_uuid
        self.uid = Uuids(page_doc.uuid)
        self.attrs = epro2.attr_map(page_doc.records)
        self.parts = []     # (id, comp payload, Symbol, Part)
        self.ports = []     # net ports: written as KiCad global labels
        self.wires = {}     # wire id -> list of segments ((x1,y1),(x2,y2))
        self.texts = []
        self.rects = []
        self.skipped_images = 0
        self.warnings = []
        self._read()

    def _read(self):
        for h, b in self.doc.records:
            t = h["type"]
            if not isinstance(b, dict):
                continue
            if t == "COMPONENT":
                a = self.attrs.get(h["id"], {})
                part = epro2.Part(self.prj, a)
                sym_uuid = (a.get("Symbol") or {}).get("value") or part.dev_attrs.get("Symbol")
                sym = self.symlib.get(sym_uuid) if sym_uuid else None
                if sym is None:
                    self.warnings.append("component %s has no symbol" % h["id"])
                    continue
                if any(sym.doc.title and sym.doc.title.startswith(ft) for ft in FRAME_TITLES):
                    self.symlib.by_uuid.pop(sym_uuid, None)
                    continue
                if sym.power and "port" in (sym.doc.title or "").lower():
                    self.ports.append((h["id"], b, sym, part))
                    continue
                self.parts.append((h["id"], b, sym, part))
            elif t == "LINE" and b.get("lineGroup"):
                seg = ((b["startX"], b["startY"]), (b["endX"], b["endY"]))
                if seg[0] != seg[1]:
                    self.wires.setdefault(b["lineGroup"], []).append(seg)
            elif t == "TEXT" and b.get("value"):
                self.texts.append(b)
            elif t == "RECT":
                self.rects.append(b)
            elif t == "OBJ":
                self.skipped_images += 1

    # -- geometry ----------------------------------------------------------
    def pin_points(self, comp, sym):
        out = []
        for p in sym.pins:
            dx, dy = rot_y_down(p["x"], p["y"], comp.get("rotation") or 0)
            if comp.get("isMirror"):
                dx = -dx
            out.append((round(comp["x"] + dx, 3), round(comp["y"] + dy, 3), p))
        return out

    def extent(self):
        xs, ys = [], []
        for _, c, sym, _ in self.parts:
            for x, y, _ in self.pin_points(c, sym):
                xs.append(x)
                ys.append(y)
            xs.append(c["x"])
            ys.append(c["y"])
        for segs in self.wires.values():
            for a, b in segs:
                xs += [a[0], b[0]]
                ys += [a[1], b[1]]
        for t in self.texts:
            xs.append(t["x"])
            ys.append(t["y"])
        return min(xs), min(ys), max(xs), max(ys)

    # -- output --------------------------------------------------------------
    def convert(self, title_block):
        x0, y0, x1, y1 = self.extent()
        margin = 120  # units (~30 mm) for the frame and title block
        w_mm = (x1 - x0 + 2 * margin) * U
        h_mm = (y1 - y0 + 2 * margin) * U
        paper = None
        for name, pw, ph in PAPERS:
            if w_mm <= pw and h_mm <= ph:
                paper = (name, pw, ph)
                break
        if paper is None:
            paper = ("User", math.ceil(w_mm), math.ceil(h_mm))
        # keep EasyEDA's 50 mil grid: the offset is a whole number of grid steps
        cx = (x0 + x1) / 2.0
        cy = (y0 + y1) / 2.0
        ox = round((paper[1] / 2.0 / U - cx) / GRID) * GRID
        oy = round((paper[2] / 2.0 / U - cy) / GRID) * GRID - 10

        def P(x, y):
            return q((x + ox) * U), q((y + oy) * U)
        self.P = P

        out = ["(kicad_sch", "  (version 20231120)", "  (generator \"easyeda2kicad\")",
               "  (generator_version \"1.0\")", "  (uuid %s)" % s(self.root_uuid)]
        if paper[0] == "User":
            out.append("  (paper \"User\" %s %s)" % (q(paper[1]), q(paper[2])))
        else:
            out.append("  (paper %s)" % s(paper[0]))
        out.append("  (title_block")
        for k, v in title_block:
            if v:
                out.append("    (%s %s)" % (k, s(v)))
        out.append("  )")
        out.append("  (lib_symbols")
        used = sorted({id(sym): sym for _, _, sym, _ in self.parts}.values(), key=lambda x: x.name)
        for sym in used:
            out.append("\n".join("    " + line for line in sym.sexpr(self.lib + ":").split("\n")))
        out.append("  )")

        # wires and junctions
        segs = [seg for wid in sorted(self.wires) for seg in self.wires[wid]]
        pins_at = {}
        power_at = {}
        for _, c, sym, part in self.parts + self.ports:
            for x, y, p in self.pin_points(c, sym):
                pins_at.setdefault((x, y), 0)
                pins_at[(x, y)] += 1
                if sym.power:
                    power_at[(x, y)] = flag_net(part, sym)
        for a, b in segs:
            out.append("  (wire (pts (xy %s %s) (xy %s %s)) (stroke (width 0) (type default)) (uuid %s))" % (
                P(*a) + P(*b) + (s(self.uid()),)))
        for pt in sorted(self.junctions(segs, pins_at)):
            out.append("  (junction (at %s %s) (diameter 0) (color 0 0 0 0) (uuid %s))" % (P(*pt) + (s(self.uid()),)))

        # net names
        free_ends = set(pt for a, b in segs for pt in (a, b) if self.is_free_end(pt, segs, pins_at))
        power_nets = set(power_at.values())
        groups = self.wire_groups(segs, pins_at)
        named = {}
        for wid, wsegs in sorted(self.wires.items()):
            na = self.attrs.get(wid, {}).get("NET")
            name = (na or {}).get("value")
            if not name:
                continue
            g = groups[wsegs[0][0]]
            if any(power_at.get(pt) == name for pt in g):
                continue  # the power flag on this wire already names it
            if (g_key(g), name) in named:
                continue
            named[(g_key(g), name)] = True
            ax, ay = (na.get("x"), na.get("y")) if na.get("x") is not None else wsegs[0][0]
            free = [pt for a, b in wsegs for pt in (a, b) if self.is_free_end(pt, segs, pins_at)]
            if free:
                lx, ly = min(free, key=lambda pt: (pt[0] - ax) ** 2 + (pt[1] - ay) ** 2)
                free_ends.discard((lx, ly))
            else:
                lx, ly = nearest_on(wsegs, (ax, ay))
            rot = int(na.get("rotation") or 0) % 360
            just = "left bottom" if rot in (0, 90) else "right bottom"
            kind = "global_label" if name in power_nets else "label"
            extra = " (shape passive)" if kind == "global_label" else ""
            out.append("  (%s %s%s (at %s %s %d) (fields_autoplaced yes) %s (uuid %s))" % (
                kind, s(name), extra, P(lx, ly)[0], P(lx, ly)[1], rot, font(justify=just), s(self.uid())))

        for cid, c, sym, part in self.ports:
            for x, y, p in self.pin_points(c, sym):
                body = (p["rot"] + int(c.get("rotation") or 0)) % 360
                just = "left" if body in (0, 90) else "right"
                out.append("  (global_label %s (shape bidirectional) (at %s %s %d) (fields_autoplaced yes) %s (uuid %s))" % (
                    s(flag_net(part, sym)), P(x, y)[0], P(x, y)[1], body, font(justify=just),
                    s(self.uid("port/" + cid))))

        wire_pts = set(pt for a, b in segs for pt in (a, b))
        nc = 0
        for _, c, sym, _ in self.parts:
            if sym.power:
                continue
            for x, y, p in self.pin_points(c, sym):
                on_wire = (x, y) in wire_pts or any(on_segment((x, y), a, b) for a, b in segs)
                if not on_wire and pins_at.get((x, y), 0) < 2:
                    nc += 1
                    out.append("  (no_connect (at %s %s) (uuid %s))" % (P(x, y) + (s(self.uid()),)))
        self.no_connects = nc
        self.dangling = len(free_ends)

        for t in self.texts:
            rot = int(t.get("rotation") or 0) % 360
            out.append("  (text %s (exclude_from_sim no) (at %s %s %d) %s (uuid %s))" % (
                s(t["value"]), P(t["x"], t["y"])[0], P(t["x"], t["y"])[1], rot,
                font(justify="left bottom"), s(self.uid())))
        for r in self.rects:
            style = "dash" if (r.get("strokeStyle") or "").endswith("DASH") else "default"
            out.append("  (rectangle (start %s %s) (end %s %s) (stroke (width 0) (type %s)) (fill (type none)) (uuid %s))" % (
                P(r["dotX1"], r["dotY1"]) + P(r["dotX2"], r["dotY2"]) + (style, s(self.uid()))))

        # parts
        pwr = 0
        for cid, c, sym, part in sorted(self.parts, key=lambda t: (t[2].power, t[3].reference or "", t[0])):
            rot = int(c.get("rotation") or 0) % 360
            if sym.power:
                pwr += 1
                ref = "#PWR%03d" % pwr
                value = flag_net(part, sym)
                in_bom, on_board = False, True
            else:
                ref = part.reference or "U?"
                value = part.value
                in_bom, on_board = part.in_bom, part.on_board
            fp_uuid = part.get("Footprint")
            fp_doc = self.prj.by_uuid.get(fp_uuid) if fp_uuid else None
            fp = "%s:%s" % (self.lib, epro2.safe_name(fp_doc.title)) if fp_doc else ""
            a = self.attrs.get(cid, {})
            out.append("  (symbol (lib_id %s) (at %s %s %d)%s (unit 1)" % (
                s(self.lib + ":" + sym.name), P(c["x"], c["y"])[0], P(c["x"], c["y"])[1], rot,
                " (mirror y)" if c.get("isMirror") else ""))
            out.append("    (exclude_from_sim no) (in_bom %s) (on_board %s) (dnp no)" % (
                "yes" if in_bom else "no", "yes" if on_board else "no"))
            out.append("    (uuid %s)" % s(self.uid("part/" + cid)))
            out.append(self.field("Reference", ref, a.get("Designator"), c, rot, hide=sym.power))
            name_attr = a.get("Global Net Name") if sym.power else a.get("Name")
            out.append(self.field("Value", value, name_attr, c, rot, offset=6))
            out.append(self.field("Footprint", fp, None, c, rot, hide=True))
            out.append(self.field("Datasheet", "" if sym.power else part.datasheet, None, c, rot, hide=True))
            if not sym.power:
                for k, v in part.fields():
                    out.append(self.field(k, v, None, c, rot, hide=True))
            for p in sym.pins:
                out.append("    (pin %s (uuid %s))" % (s(p["number"]), s(self.uid("pin/%s/%s" % (cid, p["number"])))))
            out.append("    (instances (project %s (path %s (reference %s) (unit 1))))" % (
                s(self.project), s("/" + self.root_uuid), s(ref)))
            out.append("  )")

        out.append("  (sheet_instances (path \"/\" (page \"1\")))")
        out.append(")")
        return "\n".join(out) + "\n"

    def field(self, key, value, attr, comp, rot, hide=False, offset=0):
        ox, oy = comp["x"], comp["y"] + offset
        vertical = False
        visible = not hide
        if attr is not None and attr.get("x") is not None:
            arot = int(attr.get("rotation") or 0) % 360
            vertical = arot in (90, 270)
            ox, oy = text_box_center(attr["x"], attr["y"], str(value), attr.get("align"), arot)
            if attr.get("valueVisible") is False:
                visible = False
        elif key in ("Reference", "Value"):
            visible = visible and attr is not None
        else:
            visible = False
        # KiCad stores a field's angle relative to its part's rotation
        angle = 90 if vertical != (rot in (90, 270)) else 0
        x, y = self.P(ox, oy)
        return "    (property %s %s (at %s %s %d) %s)" % (s(key), s(value), x, y, angle, font(hide=not visible))

    @staticmethod
    def is_free_end(pt, segs, pins_at):
        if pins_at.get(pt):
            return False
        n = 0
        for a, b in segs:
            if pt in (a, b):
                n += 1
            elif on_segment(pt, a, b):
                return False
        return n == 1

    @staticmethod
    def junctions(segs, pins_at):
        ends = {}
        for a, b in segs:
            for pt in (a, b):
                ends[pt] = ends.get(pt, 0) + 1
        out = set()
        for pt, n in ends.items():
            mid = sum(1 for a, b in segs if on_segment(pt, a, b) and pt not in (a, b))
            deg = n + 2 * mid + pins_at.get(pt, 0)
            if deg >= 3:
                out.add(pt)
        return out

    @staticmethod
    def wire_groups(segs, pins_at):
        """Union-find over wire points; a point maps to its group's point set."""
        parent = {}

        def find(x):
            parent.setdefault(x, x)
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def union(a, b):
            parent[find(a)] = find(b)
        pts = set()
        for a, b in segs:
            union(a, b)
            pts.update((a, b))
        for pt in list(pts):
            for a, b in segs:
                if pt not in (a, b) and on_segment(pt, a, b):
                    union(pt, a)
        groups = {}
        for pt in pts:
            groups.setdefault(find(pt), set()).add(pt)
        return dict((pt, groups[find(pt)]) for pt in pts)


def flag_net(part, sym):
    return part.get("Global Net Name") or part.get("Name") or sym.global_net


def g_key(group):
    return min(group)


def on_segment(p, a, b, tol=1e-6):
    (px, py), (ax, ay), (bx, by) = p, a, b
    cross = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
    if abs(cross) > tol * max(1.0, abs(bx - ax) + abs(by - ay)):
        return False
    return min(ax, bx) - tol <= px <= max(ax, bx) + tol and min(ay, by) - tol <= py <= max(ay, by) + tol


def nearest_on(segs, pt):
    best, bd = None, None
    for a, b in segs:
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        L = dx * dx + dy * dy
        t = 0.0 if L == 0 else max(0.0, min(1.0, ((pt[0] - ax) * dx + (pt[1] - ay) * dy) / L))
        c = (ax + t * dx, ay + t * dy)
        if dx == 0 or dy == 0:  # keep labels on the 50 mil grid along straight wires
            c = (round(c[0] / GRID) * GRID if dy == 0 else c[0], round(c[1] / GRID) * GRID if dx == 0 else c[1])
            if not on_segment(c, a, b):
                c = (ax + t * dx, ay + t * dy)
        d = (c[0] - pt[0]) ** 2 + (c[1] - pt[1]) ** 2
        if bd is None or d < bd:
            best, bd = c, d
    return best


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("project")
    ap.add_argument("board", help="EasyEDA board title (or schematic title)")
    ap.add_argument("out")
    ap.add_argument("--lib", default="easyeda")
    ap.add_argument("--sym-lib", required=True, help="path of the .kicad_sym to write")
    ap.add_argument("--project-name", default=None)
    ap.add_argument("--root-uuid", default=None)
    ap.add_argument("--title", default=None)
    ap.add_argument("--rev", default=None)
    ap.add_argument("--date", default=None)
    ap.add_argument("--company", default=None)
    args = ap.parse_args(argv)

    prj = epro2.Project(args.project)
    sch = None
    for title, sch_doc, _pcb in prj.boards():
        if args.board in (title, sch_doc.title if sch_doc else None):
            sch = sch_doc
    if sch is None:
        sys.exit("no schematic for board %r; boards: %s" % (args.board, [b[0] for b in prj.boards()]))
    pages = prj.sch_pages(sch)
    if len(pages) != 1:
        sys.exit("only single-page schematics are supported (found %d pages)" % len(pages))
    name = args.project_name or os.path.splitext(os.path.basename(args.out))[0]
    root = args.root_uuid or str(uuidlib.uuid5(uuidlib.NAMESPACE_URL, "easyeda2kicad/root/" + pages[0].uuid))
    symlib = SymbolLib(prj)
    page = Page(prj, pages[0], args.lib, symlib, name, root)
    text = page.convert([("title", args.title or args.board), ("date", args.date),
                         ("rev", args.rev), ("company", args.company)])
    with open(args.out, "w") as f:
        f.write(text)
    symlib.write(args.sym_lib)
    print("schematic: %d parts, %d wires, %d symbols, %d no-connect flags added, %d wire ends left open; "
          "skipped %d reference images" % (
              len(page.parts), sum(len(v) for v in page.wires.values()), len(symlib.by_uuid),
              page.no_connects, page.dangling, page.skipped_images))
    for w in page.warnings:
        print("warning:", w)
    print("root sheet uuid:", root)


if __name__ == "__main__":
    main()
