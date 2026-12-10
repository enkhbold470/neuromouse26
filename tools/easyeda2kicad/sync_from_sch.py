"""Give a converted board the net names and values its schematic produces.

    <kicad python> sync_from_sch.py BOARD.kicad_pcb NETLIST.net

NETLIST.net is `kicad-cli sch export netlist --format kicadsexpr` of the
schematic.  epro2_pcb.py keeps EasyEDA's own net names ("EN_ESP32",
"$1N5583"); KiCad names the same nets "/EN_ESP32" and "Net-(D1-A)".  The two
netlists have the same connectivity (checked by pad), so each board net is
renamed to the schematic net of its pads, and each footprint takes the Value
of its symbol.  After this, DRC's schematic parity check is clean.
"""

import re
import sys

import pcbnew


def parse_netlist(path):
    text = open(path, encoding="utf-8").read()
    values = {}
    for m in re.finditer(r'\(comp\s+\(ref\s+"((?:[^"\\]|\\.)*)"\)\s*\(value\s+"((?:[^"\\]|\\.)*)"\)', text):
        values[m.group(1)] = m.group(2).replace('\\"', '"')
    pad_net = {}
    for m in re.finditer(r'\(net\s+\(code\s+"?\d+"?\)\s*\(name\s+"((?:[^"\\]|\\.)*)"\)(.*?)(?=\(net\s+\(code|\Z)', text, re.S):
        name = m.group(1).replace('\\"', '"')
        for n in re.finditer(r'\(node\s+\(ref\s+"((?:[^"\\]|\\.)*)"\)\s*\(pin\s+"((?:[^"\\]|\\.)*)"\)', m.group(2)):
            pad_net[(n.group(1), n.group(2))] = name
    return values, pad_net


def main(board_path, netlist_path):
    values, pad_net = parse_netlist(netlist_path)
    board = pcbnew.LoadBoard(board_path)
    rename, clash = {}, 0
    nvalues = nc = 0
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if ref in values and fp.GetValue() != values[ref]:
            fp.SetValue(values[ref])
            nvalues += 1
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
                continue
            old = rename.setdefault(net.GetNetCode(), want)
            if old != want:
                clash += 1
    if clash:
        sys.exit("%d pads disagree on a net: the schematic and board differ, not renaming" % clash)
    names = board.GetNetInfo()
    nets = {n.GetNetCode(): n for n in names.NetsByNetcode().values()}
    for code, new in rename.items():
        if nets[code].GetNetname() != new:
            nets[code].SetNetname(new)
    board.BuildConnectivity()
    board.Save(board_path)
    print("%s: %d nets named from the schematic, %d no-connect pads, %d values set"
          % (board_path, len(rename), nc, nvalues))


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    main(*sys.argv[1:])
