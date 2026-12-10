"""Turn EasyEDA's BOM and pick-and-place exports (.xlsx) into plain CSV.

    python3 easyeda_fab.py PROJECT.epro2 PCB_TITLE BOM.xlsx PNP.xlsx OUT_DIR

Writes OUT_DIR/bom.csv and OUT_DIR/cpl.csv.  EasyEDA's BOM carries ~30
columns, most of them empty; the CSV keeps the useful ones and adds the
manufacturer and the LCSC part number of each line from the project file, so
it uploads to JLCPCB's assembly service as is.  The pick-and-place file keeps
JLCPCB's column names (Designator, Mid X, Mid Y, Layer, Rotation).

Standard library only.
"""

import csv
import os
import re
import sys
import xml.etree.ElementTree as ET
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import epro2  # noqa: E402

NS = "{http://schemas.openxmlformats.org/spreadsheetml/2006/main}"


def read_xlsx(path):
    """Rows of the first worksheet, as lists of strings."""
    with zipfile.ZipFile(path) as z:
        shared = []
        if "xl/sharedStrings.xml" in z.namelist():
            for si in ET.fromstring(z.read("xl/sharedStrings.xml")).iter(NS + "si"):
                shared.append("".join(t.text or "" for t in si.iter(NS + "t")))
        sheet = sorted(n for n in z.namelist() if n.startswith("xl/worksheets/sheet"))[0]
        rows = []
        for r in ET.fromstring(z.read(sheet)).iter(NS + "row"):
            row = {}
            for c in r.findall(NS + "c"):
                col = re.match(r"[A-Z]+", c.get("r")).group()
                idx = 0
                for ch in col:
                    idx = idx * 26 + ord(ch) - 64
                v = c.find(NS + "v")
                t = c.get("t")
                if t == "s" and v is not None:
                    val = shared[int(v.text)]
                elif t == "inlineStr":
                    val = "".join(x.text or "" for x in c.iter(NS + "t"))
                else:
                    val = v.text if v is not None else ""
                row[idx - 1] = val
            if row:
                rows.append([row.get(i, "") for i in range(max(row) + 1)])
    return rows


def as_dicts(rows):
    head = rows[0]
    out = []
    for r in rows[1:]:
        if not any(x.strip() for x in r):
            continue
        out.append(dict((h, (r[i] if i < len(r) else "").strip()) for i, h in enumerate(head)))
    return out


def part_index(prj, pcb_title):
    """Designator -> epro2.Part, from the PCB's placed components."""
    pcb = None
    for title, _sch, p in prj.boards():
        if p is not None and pcb_title in (p.title, title):
            pcb = p
    if pcb is None:
        sys.exit("no PCB %r in the project" % pcb_title)
    attrs = epro2.attr_map(pcb.records)
    out = {}
    for h, b in pcb.records:
        if h["type"] == "COMPONENT":
            part = epro2.Part(prj, attrs.get(h["id"], {}))
            if part.reference:
                out[part.reference] = part
    return out


def main(argv):
    if len(argv) != 6:
        sys.exit(__doc__)
    project, pcb_title, bom_xlsx, pnp_xlsx, out_dir = argv[1:]
    prj = epro2.Project(project)
    parts = part_index(prj, pcb_title)
    if not os.path.isdir(out_dir):
        os.makedirs(out_dir)

    bom = as_dicts(read_xlsx(bom_xlsx))
    with open(os.path.join(out_dir, "bom.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Comment", "Designator", "Footprint", "Quantity", "Value",
                    "Manufacturer", "Manufacturer Part", "LCSC Part #"])
        for row in bom:
            refs = [r.strip() for r in row.get("Designator", "").split(",") if r.strip()]
            p = parts.get(refs[0]) if refs else None
            manuf = (p.get("Manufacturer") if p else None) or ""
            mpn = row.get("Manufacturer Part") or ((p.get("Manufacturer Part") if p else None) or "")
            lcsc = ""
            if p is not None and (p.get("Supplier") or "LCSC") == "LCSC":
                lcsc = p.get("Supplier Part") or ""
            w.writerow([row.get("Comment", ""), ",".join(refs), row.get("Footprint", ""),
                        row.get("Quantity", str(len(refs))), row.get("Value", ""),
                        manuf, mpn, lcsc])

    pnp = as_dicts(read_xlsx(pnp_xlsx))
    with open(os.path.join(out_dir, "cpl.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Comment", "Footprint", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in pnp:
            layer = {"T": "Top", "B": "Bottom"}.get(row.get("Layer"), row.get("Layer", ""))
            w.writerow([row["Designator"], row.get("Comment", ""), row.get("Footprint", ""),
                        row.get("Mid X", ""), row.get("Mid Y", ""), layer, row.get("Rotation", "")])
    print("wrote %d BOM lines and %d placements to %s" % (len(bom), len(pnp), out_dir))


if __name__ == "__main__":
    main(sys.argv)
