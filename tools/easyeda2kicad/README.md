# easyeda2kicad

Converts an EasyEDA Pro project file (`.epro2`, EasyEDA Pro 3.x) into KiCad 10
projects. KiCad imports the older EasyEDA Pro layout itself but not this one.
`hardware/regenerate.sh` runs these scripts in order. Use them on their own
for another project.

| Script | Runs with | Does |
|---|---|---|
| `epro2.py` | (library) | Reads the `.epro2`: documents, attributes, part fields, geometry helpers |
| `epro2_pcb.py` | KiCad's Python (`import pcbnew`) | One PCB → `.kicad_pcb` plus a `.pretty` footprint library: outline, tracks, vias, pours, holes, text, footprints with pads and nets, design rules, stackup, optional 3D models |
| `epro2_sch.py` | Python 3 | One single-page schematic → `.kicad_sch` plus a `.kicad_sym` symbol library: symbols, wires, junctions, net labels, power flags, global labels, no-connect flags, part fields (MPN, LCSC, manufacturer) |
| `kicad_project.py` | Python 3 | `.kicad_pro` (netclass from the EasyEDA rules), `.kicad_dru`, `fp-lib-table`, `sym-lib-table` |
| `sync_from_sch.py` | KiCad's Python | Renames the board's nets and values to what the schematic produces, so *Update PCB from Schematic* changes nothing |
| `easyeda_fab.py` | Python 3 | EasyEDA's BOM and pick-and-place `.xlsx` → JLCPCB-ready `bom.csv` / `cpl.csv` |

## Example

```bash
KP=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3
"$KP" epro2_pcb.py project.epro2 PCB1 out/board.kicad_pcb --lib mylib --pretty out/mylib.pretty
python3 epro2_sch.py project.epro2 my-board out/board.kicad_sch --lib mylib \
    --sym-lib out/mylib.kicad_sym --project-name board        # prints the root sheet UUID
python3 kicad_project.py out board mylib <root sheet UUID>
kicad-cli sch export netlist --format kicadsexpr -o out/board.net out/board.kicad_sch
"$KP" sync_from_sch.py out/board.kicad_pcb out/board.net
```

`PCB1` is the PCB's title in the EasyEDA project and `my-board` the title of
the board that pairs it with its schematic (`epro2_pcb.py` takes either).
Run any script with `-h`, or read its docstring, for the options.

## Limits

- Schematics with one page and single-unit symbols: that is all this project
  has. Multi-page sheets, multi-unit and mirrored symbols are not handled.
- EasyEDA's own 3D models are not carried over. Pass `--models` a JSON map
  from footprint name to STEP file instead (`make_models.py` writes one).
- Dimensions and embedded pictures are left out.
- Copper pours are refilled by KiCad, so thermal spokes can differ slightly
  from EasyEDA's.
