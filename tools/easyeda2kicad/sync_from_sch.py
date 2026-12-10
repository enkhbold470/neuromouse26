"""Give a converted board the net names, values and symbol links its
schematic produces.

    <kicad python> sync_from_sch.py BOARD.kicad_pcb NETLIST.net

NETLIST.net is `kicad-cli sch export netlist --format kicadsexpr` of the
schematic.  epro2_pcb.py keeps EasyEDA's own net names ("EN_ESP32",
"$1N5583"); KiCad names the same nets "/EN_ESP32" and "Net-(D1-A)".  The two
netlists have the same connectivity (checked by pad), so each board net is
renamed to the schematic net of its pads.  Each footprint also takes the Value
of its symbol and the symbol's path, which is how KiCad pairs a footprint with
its symbol.  After this, DRC's schematic parity check is clean and Update PCB
from Schematic finds nothing to change.

Stops without saving if a pad's net disagrees with the schematic.
"""

import re
import sys

import pcbnew

STR = r'"((?:[^"\\]|\\.)*)"'


def unquote(s):
    return s.replace('\\"', '"').replace("\\\\", "\\")


def blocks(text, head):
    """Yield the text of every `(head ...)` block, balanced on parentheses
    (quoted strings may hold parentheses)."""
    for m in re.finditer(r"\(" + head + r"\s", text):
        depth, i, quoted = 0, m.start(), False
        while i < len(text):
            ch = text[i]
            if quoted:
                if ch == "\\":
                    i += 1
                elif ch == '"':
                    quoted = False
            elif ch == '"':
                quoted = True
            elif ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    yield text[m.start():i + 1]
                    break
            i += 1


def first(pattern, text):
    m = re.search(pattern, text)
    return unquote(m.group(1)) if m else None


def parse_netlist(path):
    text = open(path, encoding="utf-8").read()
    comps = {}
    for c in blocks(text, "comp"):
        ref = first(r"\(ref\s+" + STR, c)
        sheet = first(r"\(sheetpath\s+\(names\s+" + STR + r"\)\s*\(tstamps\s+" + STR, c)
        tstamps = re.search(r"\(sheetpath\s+\(names\s+" + STR + r"\)\s*\(tstamps\s+" + STR, c)
        sym = re.findall(r"^\s*\(tstamps\s+" + STR + r"\)", c, re.M)
        comps[ref] = {
            "value": first(r"\(value\s+" + STR, c),
            "path": (unquote(tstamps.group(2)) if tstamps else "/") + (unquote(sym[-1]) if sym else ""),
            "sheetname": first(r'\(name\s+"Sheetname"\)\s*\(value\s+' + STR, c) or sheet or "/",
            "sheetfile": first(r'\(name\s+"Sheetfile"\)\s*\(value\s+' + STR, c) or "",
        }
    pad_net = {}
    for n in blocks(text, "net"):
        name = first(r"\(name\s+" + STR, n)
        for node in re.finditer(r"\(node\s+\(ref\s+" + STR + r"\)\s*\(pin\s+" + STR + r"\)", n):
            pad_net[(unquote(node.group(1)), unquote(node.group(2)))] = name
    return comps, pad_net


def main(board_path, netlist_path):
    comps, pad_net = parse_netlist(netlist_path)
    board = pcbnew.LoadBoard(board_path)
    rename, problems = {}, []
    nvalues = nc = nlinked = 0
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        comp = comps.get(ref)
        if comp:
            if comp["value"] is not None and fp.GetValue() != comp["value"]:
                fp.SetValue(comp["value"])
                nvalues += 1
            fp.SetPath(pcbnew.KIID_PATH(comp["path"]))
            fp.SetSheetname(comp["sheetname"])
            fp.SetSheetfile(comp["sheetfile"])
            nlinked += 1
        for pad in fp.Pads():
            net = pad.GetNet()
            want = pad_net.get((ref, pad.GetNumber()))
            if not want:
                continue
            if net is None or net.GetNetCode() == 0:
                if want.startswith("unconnected-"):   # KiCad's net for a no-connect pin
                    ni = pcbnew.NETINFO_ITEM(board, want)
                    board.Add(ni)
                    pad.SetNet(ni)
                    nc += 1
                else:
                    problems.append("%s pad %s has no net on the board; the schematic puts it on %s"
                                    % (ref, pad.GetNumber(), want))
                continue
            old = rename.setdefault(net.GetNetCode(), want)
            if old != want:
                problems.append("%s pad %s: board net %s is both %s and %s in the schematic"
                                % (ref, pad.GetNumber(), net.GetNetname(), old, want))
    if problems:
        sys.exit("the schematic and the board differ, nothing saved:\n  " + "\n  ".join(problems[:20]))
    nets = {n.GetNetCode(): n for n in board.GetNetInfo().NetsByNetcode().values()}
    for code, new in rename.items():
        if nets[code].GetNetname() != new:
            nets[code].SetNetname(new)
    board.BuildConnectivity()
    if not board.Save(board_path):
        sys.exit("could not save " + board_path)
    print("%s: %d nets named from the schematic, %d no-connect pads, %d values set, %d footprints linked"
          % (board_path, len(rename), nc, nvalues, nlinked))


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
