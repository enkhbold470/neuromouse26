"""Reader for EasyEDA Pro v3 project archives (.epro2 / .epru).

An .epro2 file is a zip holding one .epru file.  Every line of the .epru is

    {"type": "...", "ticket": N, "id": "..."}||{payload json}|

and a line of type DOCHEAD starts a new document (a schematic page, a PCB, a
footprint, a symbol, ...).  This module splits the file into documents and
gives the geometry helpers the converters share.

EasyEDA Pro stores lengths in mil, with Y pointing up.  KiCad uses mm with Y
pointing down, so every converter goes through `mil()` and flips Y.

Kept compatible with Python 3.9 because KiCad 10 still bundles it on macOS.
"""

import io
import json
import math
import zipfile

MIL = 0.0254  # mm per mil


def mil(v):
    return v * MIL


class Doc(object):
    """One EasyEDA document: its DOCHEAD payload plus its records."""

    def __init__(self, head):
        self.head = head
        self.records = []  # list of (header dict, payload)

    @property
    def uuid(self):
        return self.head.get("uuid")

    @property
    def doc_type(self):
        return self.head.get("docType")

    def of(self, *types):
        for h, b in self.records:
            if h["type"] in types:
                yield h, b

    def meta(self):
        for _, b in self.of("META"):
            if isinstance(b, dict):
                return b
        return {}

    @property
    def title(self):
        return self.meta().get("title")


def _parse_lines(lines):
    docs = []
    cur = None
    for line in lines:
        line = line.rstrip("\n")
        if not line:
            continue
        head, _, rest = line.partition("||")
        h = json.loads(head)
        if rest.endswith("|"):
            rest = rest[:-1]
        try:
            body = json.loads(rest) if rest else None
        except ValueError:
            body = rest
        if h["type"] == "DOCHEAD":
            cur = Doc(body or {})
            docs.append(cur)
            continue
        if cur is not None:
            cur.records.append((h, body))
    return docs


class Project(object):
    """All documents of an .epro2 archive, indexed by uuid."""

    def __init__(self, path):
        if path.endswith(".epru"):
            with io.open(path, encoding="utf-8") as f:
                self.docs = _parse_lines(f)
        else:
            with zipfile.ZipFile(path) as z:
                name = [n for n in z.namelist() if n.endswith(".epru")][0]
                text = z.read(name).decode("utf-8")
                self.docs = _parse_lines(text.split("\n"))
        self.by_uuid = {}
        for d in self.docs:
            self.by_uuid.setdefault(d.uuid, d)

    def of_type(self, doc_type):
        return [d for d in self.docs if d.doc_type == doc_type]

    def boards(self):
        """[(board title, schematic doc or None, pcb doc or None)]"""
        out = []
        for b in self.of_type("BOARD"):
            title = b.title
            sch = [d for d in self.of_type("SCH") if d.meta().get("board") == b.uuid]
            pcb = [d for d in self.of_type("PCB") if d.meta().get("board") == b.uuid]
            out.append((title, sch[0] if sch else None, pcb[0] if pcb else None))
        return out

    def sch_pages(self, sch_doc):
        return [d for d in self.of_type("SCH_PAGE")
                if d.meta().get("schematic") == sch_doc.uuid]


# --------------------------------------------------------------------------
# Path geometry.  EasyEDA Pro paths are flat lists:
#   [x0, y0, "L", x1, y1, x2, y2, "ARC", sweepDeg, x3, y3, ...]
#   ["CIRCLE", cx, cy, r]
#   ["R", x_left, y_top, width, height, rotDeg, cornerRadius]
# and filled regions hold a list of such paths.
# --------------------------------------------------------------------------

def arc_center(p0, p1, sweep_deg):
    """Centre of the arc from p0 to p1 sweeping sweep_deg (CCW > 0, Y up)."""
    a = math.radians(sweep_deg)
    mx, my = (p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    chord = math.hypot(dx, dy)
    if chord == 0 or abs(math.sin(a / 2)) < 1e-12:
        return None
    # distance from chord midpoint to centre
    h = (chord / 2.0) / math.tan(a / 2.0)
    # left normal of the chord (CCW rotation of direction)
    nx, ny = -dy / chord, dx / chord
    return (mx + nx * h, my + ny * h)


def arc_mid(p0, p1, sweep_deg):
    c = arc_center(p0, p1, sweep_deg)
    if c is None:
        return ((p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0)
    r = math.hypot(p0[0] - c[0], p0[1] - c[1])
    a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
    am = a0 + math.radians(sweep_deg) / 2.0
    return (c[0] + r * math.cos(am), c[1] + r * math.sin(am))


def arc_points(p0, p1, sweep_deg, seg_deg=10.0):
    """Points along the arc, excluding p0, including p1."""
    c = arc_center(p0, p1, sweep_deg)
    if c is None:
        return [p1]
    r = math.hypot(p0[0] - c[0], p0[1] - c[1])
    a0 = math.atan2(p0[1] - c[1], p0[0] - c[0])
    n = max(2, int(abs(sweep_deg) / seg_deg))
    pts = []
    for i in range(1, n):
        a = a0 + math.radians(sweep_deg) * i / n
        pts.append((c[0] + r * math.cos(a), c[1] + r * math.sin(a)))
    pts.append(p1)
    return pts


def rect_points(x, y, w, h, rot=0.0):
    """Corners of an EasyEDA "R" rect: (x, y) is the top-left corner, Y up."""
    pts = [(x, y), (x + w, y), (x + w, y - h), (x, y - h)]
    if rot:
        a = math.radians(rot)
        ca, sa = math.cos(a), math.sin(a)
        pts = [(x + (px - x) * ca - (py - y) * sa, y + (px - x) * sa + (py - y) * ca)
               for px, py in pts]
    return pts


def parse_path(path):
    """Split one path into primitives.

    Returns a list of
      ("seg", p0, p1)            straight segment
      ("arc", p0, p1, sweepDeg)  arc
      ("circle", c, r)
      ("rect", [4 corners])
    """
    if not path:
        return []
    if path[0] == "CIRCLE":
        return [("circle", (path[1], path[2]), path[3])]
    if path[0] == "R":
        x, y, w, h = path[1:5]
        rot = path[5] if len(path) > 5 else 0
        return [("rect", rect_points(x, y, w, h, rot or 0))]
    out = []
    i = 0
    cur = None
    mode = "L"
    while i < len(path):
        t = path[i]
        if isinstance(t, str):
            mode = t
            i += 1
            continue
        if cur is None:
            cur = (path[i], path[i + 1])
            i += 2
            continue
        if mode == "L":
            p = (path[i], path[i + 1])
            out.append(("seg", cur, p))
            cur = p
            i += 2
        elif mode == "ARC":
            sweep, p = path[i], (path[i + 1], path[i + 2])
            out.append(("arc", cur, p, sweep))
            cur = p
            i += 3
        else:
            raise ValueError("unsupported path token %r" % mode)
    return out


def subpaths(path):
    """A filled region's path is a list of paths; a plain one is a single path."""
    if path and isinstance(path[0], list):
        return path
    return [path]


def polygon(prims, seg_deg=10.0):
    """Flatten primitives of one closed path into a vertex list (mil, Y up)."""
    if len(prims) == 1 and prims[0][0] == "circle":
        (cx, cy), r = prims[0][1], prims[0][2]
        n = 36
        return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n))
                for k in range(n)]
    if len(prims) == 1 and prims[0][0] == "rect":
        return list(prims[0][1])
    pts = []
    for p in prims:
        if p[0] == "seg":
            if not pts:
                pts.append(p[1])
            pts.append(p[2])
        elif p[0] == "arc":
            if not pts:
                pts.append(p[1])
            pts.extend(arc_points(p[1], p[2], p[3], seg_deg))
    if len(pts) > 2 and abs(pts[0][0] - pts[-1][0]) < 1e-6 and abs(pts[0][1] - pts[-1][1]) < 1e-6:
        pts.pop()
    return pts


def point_in_poly(pt, poly):
    x, y = pt
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi:
            inside = not inside
        j = i
    return inside


def safe_name(name):
    """KiCad library item names cannot hold ':' or '/'."""
    for ch in ':/\\':
        name = name.replace(ch, "_")
    return name.strip()


# --------------------------------------------------------------------------
# Part data.  A placed part keeps only overrides in its own ATTR records; the
# rest (value, manufacturer part, LCSC number, footprint, symbol) lives in
# the DEVICE document its "Device" attribute points at.
# --------------------------------------------------------------------------

PASSIVE_PREFIXES = ("R", "C", "L", "FB")
# Library titles EasyEDA ships in Chinese, given English names in KiCad.
TITLE_EN = {u"轻触按键": "TactileSwitch", u"电阻": "Res", u"电容": "Cap"}


def attr_map(records):
    """{parentId: {key: attr payload}} for the ATTR records of a document."""
    out = {}
    for h, b in records:
        if h["type"] == "ATTR" and isinstance(b, dict) and b.get("parentId"):
            out.setdefault(b["parentId"], {})[b["key"]] = b
    return out


def _blank(v):
    return v is None or str(v).strip() in ("", "None", "null")


class Part(object):
    """Resolved fields of one placed part (schematic or PCB instance)."""

    def __init__(self, prj, attrs):
        self.inst = dict((k, a.get("value")) for k, a in attrs.items())
        self.device = prj.by_uuid.get(self.inst.get("Device"))
        self.dev_attrs = (self.device.meta().get("attributes") or {}) if self.device else {}

    def get(self, key):
        v = self.inst.get(key)
        if _blank(v):
            v = self.dev_attrs.get(key)
        if _blank(v):
            return None
        v = str(v)
        if v.startswith("={") and v.endswith("}"):
            return self.get(v[2:-1])
        if v.startswith("="):
            return None
        return v

    @property
    def device_title(self):
        t = self.device.title if self.device else None
        return TITLE_EN.get(t, t)

    @property
    def reference(self):
        return self.get("Designator")

    @property
    def value(self):
        """What a KiCad user expects in Value: the rating for passives, the
        part number for everything else."""
        ref = self.reference or ""
        prefix = "".join(ch for ch in ref if ch.isalpha()).upper()
        name, val, mpn = self.get("Name"), self.get("Value"), self.get("Manufacturer Part")
        if prefix in PASSIVE_PREFIXES:
            order = (val, name, mpn, self.device_title)
        else:
            order = (mpn, val, name, self.device_title)
        for v in order:
            if v:
                return v
        return "~"

    def uuid_of(self, key):
        return self.get(key)

    def fields(self):
        """Ordered extra fields for BOM tools (JLCPCB plugins read "LCSC")."""
        out = []
        for label, key in (("Manufacturer", "Manufacturer"),
                           ("MPN", "Manufacturer Part"),
                           ("LCSC", "Supplier Part")):
            v = self.get(key)
            if v and (label != "LCSC" or (self.get("Supplier") or "LCSC") == "LCSC"):
                out.append((label, v))
        return out

    @property
    def datasheet(self):
        return self.get("Datasheet") or "~"

    @property
    def in_bom(self):
        return (self.get("Add into BOM") or "yes").lower() != "no"

    @property
    def on_board(self):
        return (self.get("Convert to PCB") or "yes").lower() != "no"
