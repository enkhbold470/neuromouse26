"""Convert one PCB of an EasyEDA Pro v3 project (.epro2) into a KiCad board.

Run it with the Python that ships with KiCad (it imports pcbnew):

  macOS:  /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 \
              tools/easyeda2kicad/epro2_pcb.py project.epro2 "PCB1" out.kicad_pcb \
              --lib neuromouse26 --pretty out/neuromouse26.pretty --models models.json

KiCad 10 imports the older .epro layout itself; this covers the .epro2/.epru
layout that EasyEDA Pro 3.x writes and KiCad cannot read yet.

What is converted: board outline, tracks, vias, copper pours (refilled by
KiCad), NPTH holes, silkscreen/document text and graphics, and every
footprint with its pads, nets, silkscreen, fab and courtyard graphics.
What is left out: dimensions, embedded images and EasyEDA's own 3D models
(pass --models to attach STEP files per footprint instead).
"""

import argparse
import json
import math
import os
import sys

import pcbnew

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import epro2  # noqa: E402
from epro2 import mil  # noqa: E402

# Where the board's (0, 0) lands on the KiCad sheet (mm).  The board outline
# starts near EasyEDA's origin, so this centres an 80 x 100 mm board on A4.
ORIGIN_X = 108.0
ORIGIN_Y = 155.0

TOP_LAYERS = {
    1: pcbnew.F_Cu, 2: pcbnew.B_Cu, 3: pcbnew.F_SilkS, 4: pcbnew.B_SilkS,
    5: pcbnew.F_Mask, 6: pcbnew.B_Mask, 7: pcbnew.F_Paste, 8: pcbnew.B_Paste,
    9: pcbnew.F_Fab, 10: pcbnew.B_Fab, 11: pcbnew.Edge_Cuts, 13: pcbnew.Dwgs_User,
    14: pcbnew.Cmts_User, 48: pcbnew.F_CrtYd, 49: pcbnew.F_Fab,
}
SKIP_LAYERS = {50, 51, 53, 54, 55, 56, 57}  # pin soldering/floating marks, 3D shell, drill drawing

H_ALIGN = {"LEFT": pcbnew.GR_TEXT_H_ALIGN_LEFT, "CENTER": pcbnew.GR_TEXT_H_ALIGN_CENTER,
           "RIGHT": pcbnew.GR_TEXT_H_ALIGN_RIGHT}
V_ALIGN = {"TOP": pcbnew.GR_TEXT_V_ALIGN_TOP, "MIDDLE": pcbnew.GR_TEXT_V_ALIGN_CENTER,
           "BOTTOM": pcbnew.GR_TEXT_V_ALIGN_BOTTOM}
# EasyEDA's numeric text origins (used by dimensions) follow a 3x3 grid.
NUM_ORIGIN = {1: "LEFT_TOP", 2: "CENTER_TOP", 3: "RIGHT_TOP", 4: "LEFT_MIDDLE", 5: "CENTER_MIDDLE",
              6: "RIGHT_MIDDLE", 7: "LEFT_BOTTOM", 8: "CENTER_BOTTOM", 9: "RIGHT_BOTTOM"}

# EasyEDA's font size is the full em box and its glyphs are narrower than
# KiCad's stroke font; these factors were fitted against EasyEDA's Gerbers.
TEXT_SCALE_H = 0.72
TEXT_SCALE_W = 0.66


def nm(v_mm):
    return pcbnew.FromMM(v_mm)


def deg(a):
    return pcbnew.EDA_ANGLE(float(a), pcbnew.DEGREES_T)


class Converter(object):
    def __init__(self, project, pcb_doc, lib_name, models):
        self.prj = project
        self.doc = pcb_doc
        self.lib = lib_name
        self.models = models or {}
        self.board = pcbnew.CreateEmptyBoard()
        self.nets = {}
        self.warnings = []
        self.fp_cache = {}  # footprint uuid -> library name

    # ---- coordinates -------------------------------------------------------
    def bpt(self, p):
        """Board-level EasyEDA point (mil, Y up) -> KiCad VECTOR2I."""
        return pcbnew.VECTOR2I(nm(ORIGIN_X + mil(p[0])), nm(ORIGIN_Y - mil(p[1])))

    @staticmethod
    def lpt(p):
        """Footprint-local point -> KiCad VECTOR2I relative to footprint origin."""
        return pcbnew.VECTOR2I(nm(mil(p[0])), nm(-mil(p[1])))

    # ---- nets --------------------------------------------------------------
    def net(self, name):
        if not name:
            return None
        if name not in self.nets:
            ni = pcbnew.NETINFO_ITEM(self.board, name)
            self.board.Add(ni)
            self.nets[name] = ni
        return self.nets[name]

    # ---- generic graphics --------------------------------------------------
    def add_graphics(self, parent, b, layer, pt, width_mil, filled):
        """Add one POLY/FILL record's geometry to `parent` (board or footprint)."""
        width = nm(mil(width_mil or 0))
        if layer in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
            width = nm(0.05)
        items = []
        if filled:
            polys = []
            for sp in epro2.subpaths(b["path"]):
                prims = epro2.parse_path(sp)
                if len(prims) == 1 and prims[0][0] == "circle":
                    s = pcbnew.PCB_SHAPE(parent)
                    s.SetShape(pcbnew.SHAPE_T_CIRCLE)
                    s.SetCenter(pt(prims[0][1]))
                    s.SetRadius(nm(mil(prims[0][2])))
                    s.SetFilled(True)
                    s.SetWidth(0)
                    items.append(s)
                else:
                    polys.append(epro2.polygon(prims))
            # paths fully inside an earlier path are holes in it
            outers = []
            for poly in polys:
                if len(poly) < 3:
                    continue
                host = None
                for o in outers:
                    if all(epro2.point_in_poly(v, o[0]) for v in poly[:3]):
                        host = o
                        break
                if host is not None:
                    host[1].append(poly)
                else:
                    outers.append((poly, []))
            for outer, holes in outers:
                ps = pcbnew.SHAPE_POLY_SET()
                ps.NewOutline()
                for v in outer:
                    ps.Append(pt(v))
                for hole in holes:
                    ps.NewHole()
                    for v in hole:
                        ps.Append(pt(v), 0, ps.HoleCount(0) - 1)
                s = pcbnew.PCB_SHAPE(parent)
                s.SetShape(pcbnew.SHAPE_T_POLY)
                s.SetPolyShape(ps)
                s.SetFilled(True)
                s.SetWidth(0)
                items.append(s)
        else:
            for sp in epro2.subpaths(b["path"]):
                for prim in epro2.parse_path(sp):
                    s = pcbnew.PCB_SHAPE(parent)
                    if prim[0] == "seg":
                        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
                        s.SetStart(pt(prim[1]))
                        s.SetEnd(pt(prim[2]))
                    elif prim[0] == "arc":
                        s.SetShape(pcbnew.SHAPE_T_ARC)
                        s.SetArcGeometry(pt(prim[1]), pt(epro2.arc_mid(prim[1], prim[2], prim[3])), pt(prim[2]))
                    elif prim[0] == "circle":
                        s.SetShape(pcbnew.SHAPE_T_CIRCLE)
                        s.SetCenter(pt(prim[1]))
                        s.SetRadius(nm(mil(prim[2])))
                    elif prim[0] == "rect":
                        s.SetShape(pcbnew.SHAPE_T_POLY)
                        s.SetPolyPoints([pt(v) for v in prim[1]])
                    s.SetWidth(width)
                    items.append(s)
        for s in items:
            s.SetLayer(layer)
            parent.Add(s)
        return items

    def make_text(self, parent, b, layer, pt, text=None, as_field=None):
        t = as_field if as_field is not None else pcbnew.PCB_TEXT(parent)
        if as_field is None:
            t.SetText(str(text if text is not None else b.get("text", "")))
        fs = mil(b.get("fontSize") or 45)
        t.SetTextSize(pcbnew.VECTOR2I(nm(fs * TEXT_SCALE_W), nm(fs * TEXT_SCALE_H)))
        t.SetTextThickness(nm(mil(b.get("strokeWidth") or 6)))
        origin = b.get("origin") or "LEFT_BOTTOM"
        if isinstance(origin, int):
            origin = NUM_ORIGIN.get(origin, "LEFT_BOTTOM")
        h, _, v = origin.partition("_")
        t.SetHorizJustify(H_ALIGN.get(h, pcbnew.GR_TEXT_H_ALIGN_LEFT))
        t.SetVertJustify(V_ALIGN.get(v, pcbnew.GR_TEXT_V_ALIGN_BOTTOM))
        t.SetKeepUpright(False)
        t.SetLayer(layer)
        t.SetMirrored(layer in (pcbnew.B_SilkS, pcbnew.B_Cu, pcbnew.B_Fab, pcbnew.B_Mask))
        t.SetPosition(pt((b["x"], b["y"])))
        t.SetTextAngle(deg(b.get("angle") or 0))
        if as_field is None:
            parent.Add(t)
        return t

    # ---- footprints --------------------------------------------------------
    def build_footprint(self, fp_doc, pad_nets, comp_layer):
        """Build a FOOTPRINT at the origin, unrotated, from a footprint doc."""
        fp = pcbnew.FOOTPRINT(self.board)
        name = epro2.safe_name(fp_doc.title or fp_doc.uuid)
        fp.SetFPID(pcbnew.LIB_ID(self.lib, name))
        lpt = self.lpt
        smd_pads = []  # (poly in mil, number, net) for thermal-via numbering
        n_th = n_smd = 0
        # pads first: footprint vias take their number from the nearest pad
        records = sorted(fp_doc.records, key=lambda r: r[0]["type"] != "PAD")
        for h, b in records:
            t = h["type"]
            if not isinstance(b, dict):
                continue
            if t == "PAD":
                p = self.make_pad(fp, b, pad_nets.get(h["id"]))
                if p is not None:
                    if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
                        n_smd += 1
                        dp = b["defaultPad"]
                        if dp.get("padType") == "POLYGON":
                            poly = epro2.polygon(epro2.parse_path(dp["path"]))
                        else:
                            poly = epro2.rect_points(b["centerX"] - dp["width"] / 2.0,
                                                     b["centerY"] + dp["height"] / 2.0, dp["width"], dp["height"])
                        smd_pads.append((poly, (b["centerX"], b["centerY"]), b["num"], pad_nets.get(h["id"])))
                    else:
                        n_th += 1
            elif t == "VIA":
                self.make_footprint_via(fp, b, smd_pads)
            elif t in ("POLY", "FILL"):
                lid = b.get("layerId")
                if lid == 12 and t == "FILL":
                    self.make_npth_from_fill(fp, b, lpt)
                    continue
                if lid in SKIP_LAYERS or lid not in TOP_LAYERS:
                    continue
                self.add_graphics(fp, b, TOP_LAYERS[lid], lpt, b.get("width"), t == "FILL")
            elif t == "STRING":
                lid = b.get("layerId")
                if lid in TOP_LAYERS and b.get("x") is not None:
                    self.make_text(fp, b, TOP_LAYERS[lid], lpt)
        attrs = 0
        if n_th and not n_smd:
            attrs = pcbnew.FP_THROUGH_HOLE
        elif n_smd:
            attrs = pcbnew.FP_SMD
        fp.SetAttributes(attrs)
        self.attach_model(fp, name)
        return fp, name

    def make_pad(self, fp, b, net_name):
        dp = b["defaultPad"]
        lid = b["layerId"]
        hole = b.get("hole")
        p = pcbnew.PAD(fp)
        p.SetNumber(str(b.get("num") or ""))
        typ = dp["padType"]
        poly = None
        if typ == "POLYGON":
            # path is in footprint coordinates; KiCad wants it pad-relative
            cx, cy = b["centerX"], b["centerY"]
            pts = epro2.polygon(epro2.parse_path(dp["path"]))
            poly = [(mil(x - cx), -mil(y - cy)) for x, y in pts]
            a = math.radians(b.get("padAngle") or 0)
            if a:  # the path is already rotated; KiCad rotates primitives again
                ca, sa = math.cos(a), math.sin(a)
                poly = [(x * ca - y * sa, x * sa + y * ca) for x, y in poly]
            xs = [x for x, _ in poly]
            ys = [y for _, y in poly]
            dp = dict(dp, width=(max(xs) - min(xs)) / epro2.MIL, height=(max(ys) - min(ys)) / epro2.MIL)
        w, h = nm(mil(dp["width"])), nm(mil(dp["height"]))
        if poly is not None:
            p.SetShape(pcbnew.F_Cu, pcbnew.PAD_SHAPE_CUSTOM)
            p.SetAnchorPadShape(pcbnew.F_Cu, pcbnew.PAD_SHAPE_CIRCLE)
            anchor = int(min(w, h) * 0.5)
            w = h = anchor
            vec = pcbnew.VECTOR_VECTOR2I()
            for x, y in poly:
                vec.append(pcbnew.VECTOR2I(nm(x), nm(y)))
            p.AddPrimitivePoly(pcbnew.F_Cu, vec, 0, True)
        elif typ == "RECT":
            r = dp.get("radius") or 0
            if r > 0:
                p.SetShape(pcbnew.PAD_SHAPE_ROUNDRECT)
                p.SetRoundRectRadiusRatio(min(0.5, r / max(1e-9, min(dp["width"], dp["height"]))))
            else:
                p.SetShape(pcbnew.PAD_SHAPE_RECTANGLE)
        elif typ == "OVAL":
            p.SetShape(pcbnew.PAD_SHAPE_OVAL)
        elif typ == "ELLIPSE":
            p.SetShape(pcbnew.PAD_SHAPE_CIRCLE if dp["width"] == dp["height"] else pcbnew.PAD_SHAPE_OVAL)
        else:
            self.warnings.append("pad shape %s drawn as a rectangle" % typ)
            p.SetShape(pcbnew.PAD_SHAPE_RECTANGLE)
        p.SetSize(pcbnew.VECTOR2I(w, h))
        if lid == 12 and hole:
            dw, dh = nm(mil(hole["width"])), nm(mil(hole["height"]))
            p.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_CIRCLE if hole.get("holeType") == "ROUND"
                            else pcbnew.PAD_DRILL_SHAPE_OBLONG)
            p.SetDrillSize(pcbnew.VECTOR2I(dw, dh if hole.get("holeType") != "ROUND" else dw))
            if b.get("plated", True):
                p.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
                p.SetLayerSet(pcbnew.PAD.PTHMask())
            else:
                p.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
                p.SetLayerSet(pcbnew.PAD.UnplatedHoleMask())
        else:
            p.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
            mask = pcbnew.PAD.SMDMask()
            if lid == 2:
                mask = pcbnew.LSET()
                for ly in (pcbnew.B_Cu, pcbnew.B_Paste, pcbnew.B_Mask):
                    mask.AddLayer(ly)
            p.SetLayerSet(mask)
        p.SetFPRelativePosition(self.lpt((b["centerX"], b["centerY"])))
        p.SetOrientation(deg(b.get("padAngle") or 0))
        tse = b.get("topSolderExpansion")
        if tse is not None:
            p.SetLocalSolderMaskMargin(nm(mil(tse)))
        if p.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
            # EasyEDA turns a pad's own paste off with a huge negative
            # expansion and draws the stencil opening as a separate fill
            # (kept on F.Paste by build_footprint).
            pe = b.get("bottomPasteExpansion" if lid == 2 else "topPasteExpansion")
            if pe is not None and pe <= -min(dp["width"], dp["height"]) / 2.0:
                layers = p.GetLayerSet()
                layers.RemoveLayer(pcbnew.B_Paste if lid == 2 else pcbnew.F_Paste)
                p.SetLayerSet(layers)
            elif pe:
                p.SetLocalSolderPasteMargin(nm(mil(pe)))
        n = self.net(net_name)
        if n is not None:
            p.SetNet(n)
        fp.Add(p)
        return p

    def make_footprint_via(self, fp, b, smd_pads):
        """KiCad footprints cannot own vias: turn them into PTH pads that share
        the number (and net) of the nearest SMD pad, as KiCad's own
        exposed-pad footprints do with their thermal vias."""
        pos = (b["centerX"], b["centerY"])
        num, net_name = "", b.get("netName") or None
        best = None
        for poly, (cx, cy), pnum, pnet in smd_pads:
            xs = [v[0] for v in poly]
            ys = [v[1] for v in poly]
            size = max(max(xs) - min(xs), max(ys) - min(ys))
            dist = math.hypot(pos[0] - cx, pos[1] - cy)
            if dist <= 1.5 * size and (best is None or dist < best[0]):
                best = (dist, pnum, pnet)
        if best is not None:
            num, net_name = best[1], best[2] or net_name
        p = pcbnew.PAD(fp)
        p.SetNumber(num)
        p.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        d = nm(mil(b["viaDiameter"]))
        p.SetSize(pcbnew.VECTOR2I(d, d))
        dr = nm(mil(b["holeDiameter"]))
        p.SetDrillSize(pcbnew.VECTOR2I(dr, dr))
        p.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
        ls = pcbnew.LSET()  # tented like a via: copper only, no mask opening
        ls.AddLayer(pcbnew.F_Cu)
        ls.AddLayer(pcbnew.B_Cu)
        p.SetLayerSet(ls)
        p.SetFPRelativePosition(self.lpt(pos))
        p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)  # solid, like a via
        n = self.net(net_name)
        if n is not None:
            p.SetNet(n)
        fp.Add(p)

    def make_npth_from_fill(self, parent, b, pt):
        """A filled circle on EasyEDA's multi-layer is a non-plated hole."""
        for sp in epro2.subpaths(b["path"]):
            prims = epro2.parse_path(sp)
            if len(prims) == 1 and prims[0][0] == "circle":
                d = nm(2 * mil(prims[0][2]))
                p = pcbnew.PAD(parent)
                p.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
                p.SetSize(pcbnew.VECTOR2I(d, d))
                p.SetDrillSize(pcbnew.VECTOR2I(d, d))
                p.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
                p.SetLayerSet(pcbnew.PAD.UnplatedHoleMask())
                p.SetFPRelativePosition(pt(prims[0][1]))
                parent.Add(p)
            else:
                self.warnings.append("non-circular multi-layer fill skipped")

    def attach_model(self, fp, name):
        spec = self.models.get(name)
        if not spec:
            return
        m = pcbnew.FP_3DMODEL()
        m.m_Filename = spec["file"]
        off = spec.get("offset", [0, 0, 0])
        rot = spec.get("rotate", [0, 0, 0])
        sc = spec.get("scale", [1, 1, 1])
        m.m_Offset = pcbnew.VECTOR3D(*off)
        m.m_Rotation = pcbnew.VECTOR3D(*rot)
        m.m_Scale = pcbnew.VECTOR3D(*sc)
        fp.Add3DModel(m)

    # ---- board -------------------------------------------------------------
    def convert(self):
        doc = self.doc
        comps = {}
        attrs = {}
        pad_nets = {}
        for h, b in doc.records:
            t = h["type"]
            if t == "COMPONENT":
                comps[h["id"]] = b
            elif t == "ATTR" and isinstance(b, dict) and b.get("parentId"):
                attrs.setdefault(b["parentId"], {})[b["key"]] = b
            elif t == "PAD_NET":
                _, cid, _num, pid = json.loads(h["id"])
                pad_nets.setdefault(cid, {})[pid] = b.get("padNet") or None

        self.setup_design_rules()

        for h, b in doc.records:
            t = h["type"]
            if not isinstance(b, dict):
                continue
            lid = b.get("layerId")
            if t == "LINE" and lid in (1, 2):
                tr = pcbnew.PCB_TRACK(self.board)
                tr.SetStart(self.bpt((b["startX"], b["startY"])))
                tr.SetEnd(self.bpt((b["endX"], b["endY"])))
                tr.SetWidth(nm(mil(b["width"])))
                tr.SetLayer(TOP_LAYERS[lid])
                n = self.net(b.get("netName"))
                if n is not None:
                    tr.SetNet(n)
                self.board.Add(tr)
            elif t == "LINE" and lid in TOP_LAYERS:
                s = pcbnew.PCB_SHAPE(self.board)
                s.SetShape(pcbnew.SHAPE_T_SEGMENT)
                s.SetStart(self.bpt((b["startX"], b["startY"])))
                s.SetEnd(self.bpt((b["endX"], b["endY"])))
                s.SetWidth(nm(mil(b["width"])))
                s.SetLayer(TOP_LAYERS[lid])
                self.board.Add(s)
            elif t == "VIA":
                v = pcbnew.PCB_VIA(self.board)
                v.SetViaType(pcbnew.VIATYPE_THROUGH)
                v.SetPosition(self.bpt((b["centerX"], b["centerY"])))
                v.SetWidth(nm(mil(b["viaDiameter"])))
                v.SetDrill(nm(mil(b["holeDiameter"])))
                v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
                n = self.net(b.get("netName"))
                if n is not None:
                    v.SetNet(n)
                self.board.Add(v)
            elif t == "POUR":
                self.make_zone(b)
            elif t in ("POLY", "FILL"):
                if lid == 12 and t == "FILL":
                    # multi-layer fill: a circle is a drilled hole, anything
                    # else is a routed cutout (EasyEDA exports it on the outline)
                    prims = epro2.parse_path(epro2.subpaths(b["path"])[0])
                    if len(prims) == 1 and prims[0][0] == "circle":
                        self.make_mounting_hole(b)
                    else:
                        self.add_graphics(self.board, b, pcbnew.Edge_Cuts, self.bpt, 0, False)
                elif lid in TOP_LAYERS and lid not in SKIP_LAYERS:
                    layer = pcbnew.Edge_Cuts if b.get("polyType") in ("BOARD_OUTLINE", "BOARD_CUTOUT") else TOP_LAYERS[lid]
                    self.add_graphics(self.board, b, layer, self.bpt, b.get("width"),
                                      t == "FILL" and layer != pcbnew.Edge_Cuts)
            elif t == "STRING" and lid in TOP_LAYERS:
                self.make_text(self.board, b, TOP_LAYERS[lid], self.bpt)

        for cid, c in comps.items():
            self.place_component(cid, c, attrs.get(cid, {}), pad_nets.get(cid, {}))

        self.board.BuildConnectivity()
        filler = pcbnew.ZONE_FILLER(self.board)
        filler.Fill(self.board.Zones())
        return self.board

    def setup_design_rules(self):
        ds = self.board.GetDesignSettings()
        self.thickness_mm = 1.6   # EasyEDA's default; the export does not record the ordered one
        ds.SetBoardThickness(nm(self.thickness_mm))
        ds.m_TrackMinWidth = nm(mil(5))
        ds.m_ViasMinSize = nm(mil(19.685))
        ds.m_MinThroughDrill = nm(mil(11.811))
        ds.m_SolderMaskExpansion = nm(mil(2.0079))
        nc = ds.m_NetSettings.GetDefaultNetclass()
        nc.SetClearance(nm(mil(5.9843)))
        nc.SetTrackWidth(nm(mil(10)))
        nc.SetViaDiameter(nm(mil(24.0158)))
        nc.SetViaDrill(nm(mil(12.0078)))
        ds.SetAuxOrigin(self.bpt((0, 0)))
        ds.SetGridOrigin(self.bpt((0, 0)))

    def make_zone(self, b):
        layer = TOP_LAYERS.get(b["layerId"])
        if layer not in (pcbnew.F_Cu, pcbnew.B_Cu):
            return
        z = pcbnew.ZONE(self.board)
        z.SetLayer(layer)
        n = self.net(b.get("netName"))
        if n is not None:
            z.SetNet(n)
        z.SetZoneName(b.get("name") or "")
        z.SetAssignedPriority(int(b.get("order") or 0))
        outline = z.Outline()
        outline.NewOutline()
        poly = epro2.polygon(epro2.parse_path(epro2.subpaths(b["path"])[0]))
        for v in poly:
            outline.Append(self.bpt(v))
        z.SetLocalClearance(nm(mil(10)))
        z.SetMinThickness(nm(mil(10)))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        z.SetThermalReliefGap(nm(mil(10)))
        z.SetThermalReliefSpokeWidth(nm(mil(10)))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER if b.get("keepIsland")
                               else pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        z.SetFillMode(pcbnew.ZONE_FILL_MODE_POLYGONS)
        self.board.Add(z)

    def make_mounting_hole(self, b):
        idx = len([f for f in self.board.GetFootprints() if f.GetReference().startswith("MH")]) + 1
        prims = epro2.parse_path(epro2.subpaths(b["path"])[0])
        drill = 2 * mil(prims[0][2])
        fp = pcbnew.FOOTPRINT(self.board)
        fp.SetFPID(pcbnew.LIB_ID(self.lib, "MountingHole_NPTH_%.2fmm" % drill))
        fp.SetReference("MH%d" % idx)
        fp.SetValue("MountingHole")
        fp.Reference().SetVisible(False)
        fp.Value().SetVisible(False)
        fp.SetAttributes(pcbnew.FP_EXCLUDE_FROM_BOM | pcbnew.FP_EXCLUDE_FROM_POS_FILES | pcbnew.FP_BOARD_ONLY)
        c = prims[0][1]
        self.make_npth_from_fill(fp, {"path": [["CIRCLE", 0, 0, prims[0][2]]]}, self.lpt)
        self.board.Add(fp)
        fp.SetPosition(self.bpt(c))

    def place_component(self, cid, c, attrs, pad_nets):
        fp_attr = attrs.get("Footprint")
        fp_uuid = fp_attr["value"] if fp_attr else None
        fp_doc = self.prj.by_uuid.get(fp_uuid)
        if fp_doc is None:
            self.warnings.append("component %s has no footprint" % cid)
            return
        fp, name = self.build_footprint(fp_doc, pad_nets, c.get("layerId", 1))
        self.fp_cache.setdefault(fp_doc.uuid, name)
        des = attrs.get("Designator")
        ref = des["value"] if des else cid
        fp.SetReference(ref)
        part = epro2.Part(self.prj, attrs)
        val = part.value
        fp.SetValue(str(val))
        fp.Value().SetLayer(pcbnew.F_Fab)
        fp.Value().SetVisible(False)
        self.board.Add(fp)
        fp.SetOrientation(deg(c.get("angle") or 0))
        fp.SetPosition(self.bpt((c["x"], c["y"])))
        if c.get("layerId") == 2:
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        # designator placement comes from the board-level ATTR
        ref_field = fp.Reference()
        if des and des.get("x") is not None and des.get("valueVisible", True):
            lid = des.get("layerId") or 3
            self.make_text(fp, des, TOP_LAYERS.get(lid, pcbnew.F_SilkS), self.bpt, as_field=ref_field)
            ref_field.SetVisible(True)
        else:
            ref_field.SetVisible(False)
        fp.SetField("Datasheet", part.datasheet)
        fp.GetField("Datasheet").SetVisible(False)
        for key, v in part.fields():
            fp.SetField(key, v)
            f = fp.GetField(key)
            f.SetVisible(False)
            f.SetLayer(pcbnew.F_Fab)
        attr = fp.GetAttributes()
        if not part.in_bom:
            attr |= pcbnew.FP_EXCLUDE_FROM_BOM
        fp.SetAttributes(attr)

    def save_library(self, pretty_dir):
        """Write every distinct footprint to a .pretty library (unplaced, unnetted)."""
        if not os.path.isdir(pretty_dir):
            os.makedirs(pretty_dir)
        io = pcbnew.PCB_IO_KICAD_SEXPR()
        done = set()
        for uuid, name in sorted(self.fp_cache.items(), key=lambda kv: kv[1]):
            if name in done:
                continue
            fp, _ = self.build_footprint(self.prj.by_uuid[uuid], {}, 1)
            fp.SetReference("REF**")
            fp.SetValue(name)
            for p in fp.Pads():
                p.SetNetCode(0)
            io.FootprintSave(pretty_dir, fp)
            done.add(name)
        # the NPTHs used for board mounting holes, one per drill size
        for f in self.board.GetFootprints():
            name = str(f.GetFPID().GetLibItemName())
            if name.startswith("MountingHole_NPTH") and name not in done:
                fp = pcbnew.FOOTPRINT(f)
                fp.SetOrientation(deg(0))
                fp.SetPosition(pcbnew.VECTOR2I(0, 0))
                fp.SetReference("REF**")
                io.FootprintSave(pretty_dir, fp)
                done.add(name)
        return sorted(done)


def add_stackup(path, mask, silk, finish, thickness):
    """KiCad's Python API does not reach the board stackup, so write it into
    the saved file; the 3D viewer, renderer and STEP export take their colours
    from it."""
    core = round(thickness - 2 * 0.035 - 2 * 0.01, 4)
    block = (
        '\t\t(stackup\n'
        '\t\t\t(layer "F.SilkS" (type "Top Silk Screen") (color "{silk}"))\n'
        '\t\t\t(layer "F.Paste" (type "Top Solder Paste"))\n'
        '\t\t\t(layer "F.Mask" (type "Top Solder Mask") (color "{mask}") (thickness 0.01))\n'
        '\t\t\t(layer "F.Cu" (type "copper") (thickness 0.035))\n'
        '\t\t\t(layer "dielectric 1" (type "core") (thickness {core}) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))\n'
        '\t\t\t(layer "B.Cu" (type "copper") (thickness 0.035))\n'
        '\t\t\t(layer "B.Mask" (type "Bottom Solder Mask") (color "{mask}") (thickness 0.01))\n'
        '\t\t\t(layer "B.Paste" (type "Bottom Solder Paste"))\n'
        '\t\t\t(layer "B.SilkS" (type "Bottom Silk Screen") (color "{silk}"))\n'
        '\t\t\t(copper_finish "{finish}")\n'
        '\t\t\t(dielectric_constraints no)\n'
        '\t\t)\n').format(mask=mask, silk=silk, finish=finish, core=core)
    with open(path) as f:
        text = f.read()
    if "(stackup" not in text:
        text = text.replace("\t(setup\n", "\t(setup\n" + block, 1)
    with open(path, "w") as f:
        f.write(text)


def main():
    # Same input, same UUIDs: KiCad orders items by UUID when it saves, so
    # random ones would reshuffle the whole file on every run.
    pcbnew.KIID.SeedGenerator(26)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("project", help=".epro2 or .epru file")
    ap.add_argument("pcb", help="PCB title (e.g. PCB1) or board title (e.g. v1-aamc-3rd-place-ucla)")
    ap.add_argument("out", help="output .kicad_pcb")
    ap.add_argument("--lib", default="easyeda", help="footprint library nickname")
    ap.add_argument("--pretty", help="also write the footprints to this .pretty folder")
    ap.add_argument("--models", help="JSON: footprint name -> {file, offset, rotate, scale}")
    ap.add_argument("--mask-color", default=None,
                    help="soldermask colour for the stackup (Green, Blue, Black, Red, ...); "
                         "EasyEDA does not store the ordered colour")
    ap.add_argument("--silk-color", default="White")
    ap.add_argument("--finish", default="HAL lead-free", help="copper finish for the stackup")
    args = ap.parse_args()

    prj = epro2.Project(args.project)
    pcb_doc = None
    for title, _sch, pcb in prj.boards():
        if pcb is not None and args.pcb in (title, pcb.title, pcb.uuid):
            pcb_doc = pcb
    if pcb_doc is None:
        for d in prj.of_type("PCB"):
            if args.pcb in (d.title, d.uuid):
                pcb_doc = d
    if pcb_doc is None:
        sys.exit("no PCB named %r; boards: %r" % (args.pcb, [(t, p.title if p else None) for t, _, p in prj.boards()]))
    models = None
    if args.models:
        with open(args.models) as f:
            models = json.load(f)
    conv = Converter(prj, pcb_doc, args.lib, models)
    board = conv.convert()
    pcbnew.SaveBoard(args.out, board)
    if args.mask_color:
        add_stackup(args.out, args.mask_color, args.silk_color, args.finish, conv.thickness_mm)
    print("wrote %s: %d footprints, %d tracks, %d zones, %d nets"
          % (args.out, len(board.GetFootprints()), len(board.GetTracks()),
             len(list(board.Zones())), board.GetNetCount()))
    if args.pretty:
        names = conv.save_library(args.pretty)
        print("wrote %d footprints to %s" % (len(names), args.pretty))
    for w in sorted(set(conv.warnings)):
        print("warning:", w)


if __name__ == "__main__":
    main()
