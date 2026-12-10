# NeuroMouse26 hardware

The boards were drawn in EasyEDA Pro. This folder holds that project as
exported, KiCad 10 projects converted from it, fabrication files, a 3D model
of the V1 robot as it was built, and renders.

![V1 robot, rendered](v1-aamc-2026/renders/neuromouse26-v1_hero.jpg)

| Board | What it is |
|---|---|
| **V1 PCB**, [`v1-aamc-2026/`](v1-aamc-2026/) | The custom ESP32-S3 board from the AAMC 2026 season (`v1-aamc-3rd-place-ucla` in the EasyEDA project). ESP32-S3-WROOM-1, DRV8833 and MPU-6500 breakout boards, 6 × SFH4545 emitters, 6 × TEFT4300 phototransistors, 8 × WS2812B, buzzer, QS-1205 buck module, and a USB-C footprint left unfitted on the robot. Green soldermask. It has no OLED: the OLED, and the run that placed 3rd, were on the V2.0 protoboard robot in the [main README](../README.md#the-mouse). |
| **v2-apec**, [`v2-apec-wip/`](v2-apec-wip/) | The next board, STM32F405. Work in progress: KiCad files only, DRC findings still open (below). Not the V2.0 protoboard. |

## Files

```
hardware/
├── easyeda/micromouse26.epro2        EasyEDA Pro project: the source of truth for both boards
├── regenerate.sh                     rebuilds the KiCad projects, 3D models and renders from the .epro2
├── v1-aamc-2026/
│   ├── fabrication/
│   │   ├── gerber-easyeda.zip        Gerbers + drill files as EasyEDA exported them (not regenerated)
│   │   ├── bom.csv                   BOM, JLCPCB columns, with LCSC part numbers
│   │   └── cpl.csv                   pick-and-place (JLCPCB CPL format)
│   ├── kicad/                        KiCad 10 project: schematic, PCB, symbol + footprint libs, 3D models
│   ├── 3d/
│   │   ├── neuromouse26-v1.step      the robot: board, parts, motors, mount, battery, wiring (12 MB)
│   │   ├── make_models.py            CadQuery: every part model, and the robot parts off the board
│   │   └── assemble.py               joins the KiCad board STEP and those parts
│   └── renders/                      Blender renders, KiCad render, before/after
└── v2-apec-wip/kicad/                KiCad 10 project (schematic, PCB, libs)
```

| Render | |
|---|---|
| ![top](v1-aamc-2026/renders/neuromouse26-v1_top.jpg) | ![side](v1-aamc-2026/renders/neuromouse26-v1_side.jpg) |
| ![low](v1-aamc-2026/renders/neuromouse26-v1_low.jpg) | ![KiCad 3D viewer](v1-aamc-2026/renders/kicad-top.png) |

## Ordering the V1 board

Use the EasyEDA outputs: `gerber-easyeda.zip` for the PCB, `bom.csv` and
`cpl.csv` for assembly (JLCPCB accepts all three as they are). The KiCad
project is converted from the same source and matches it closely, but the
EasyEDA Gerbers are the original fabrication output.

Check these before ordering assembly. They are in the EasyEDA project as it
was exported:

- **C2–C9, C12–C14** are `C1206N104J101T` (LCSC C2940749), which reads as a
  1206 part, on 0603 footprints.
- **R34, R35** are `0402WGF5101TCE` (C25905), a 0402 part, on 0603 footprints.
- **U11**: the BOM names ESP32-S3-WROOM-1-**N4**; the footprint is named N8.
  The two share a footprint, so only the flash size differs.
- **H10** (2.54 mm 2-pin header) carries the part number of the 2.00 mm JST
  connectors H6/H7.
- Many parts have no LCSC number (S8050s, resistors, the modules); JLCPCB will
  ask you to match them.
- **USB1**, the USB-C socket, is in `bom.csv` and `cpl.csv` because it is in
  the design, but the robot was built without it. To order the board as
  built, delete the USB1 line from both files; keep it for the full design.

## KiCad projects

Open `v1-aamc-2026/kicad/neuromouse26-v1.kicad_pro` in **KiCad 10** (the files
use the KiCad 10 format). Symbols, footprints and 3D models live in the
project folder and are found through `${KIPRJMOD}`, so nothing needs
installing.

How close the conversion is, checked with `kicad-cli`:

| | V1 | v2-apec |
|---|---|---|
| Footprints / tracks | 92 / 1396 | 146 / 2062 |
| Unrouted connections | 0 | 0 |
| Schematic ↔ PCB parity (DRC) | clean | clean |
| Same pads on the same nets as the EasyEDA board | 294 / 294 pins | 403 / 403 pins |
| DRC | RF_EMIT and IMU-SCL tracks 0.1012 mm apart in 2 places (rule 0.102 mm), 3 starved thermals, 1 courtyard overlap (U11/U4) | 19 copper-to-edge, 6 hole clearance, 2 clearance, 1 starved thermal, 1 dangling via |
| ERC | 3 power pins not driven (no PWR_FLAG), 10 off-grid wire ends, 1 open wire stub | 5 power pins not driven |

The DRC and ERC findings are in the design itself, not added by the
conversion; the v2-apec ones are what is left to fix on that board. The
design rules are EasyEDA's JLCPCB two-layer rules (6 mil clearance, 4 mil
track to track in `*.kicad_dru`).

Against EasyEDA's own Gerbers, at 20 pixels per mm, the V1 copper, mask and
paste layers differ in 6–14 % of their pixels, mostly along the edges of
features and in how the pours connect to pads. The silkscreen has the same
amount of ink (within about 1 %) in the same places; the stroke font differs.

## 3D model and renders

The model is the V1 robot as it was built, matched to a photo of it: green
board, every IR emitter and detector in black heat-shrink, set in a glossy
black coat over the two front arcs, the N20 motors on top of the stem in a
green 3D-printed mount, black tyres on white hubs, and the taped 2S LiPo on
its leads to H6/H7. The encoder leads come out of their sockets sideways,
fold back under themselves on top of the mount, drop off its back edge and
cross over to the far header (left encoder to H12, right to H8). USB1 is
left out because it was never fitted.

The EasyEDA STEP export showed the parts as rough placeholders: the DRV8833
breakout as a white block, the emitters as black bullets, and no motors or
wheels.

![Before and after](v1-aamc-2026/renders/before-after.jpg)

`make_models.py` builds every part from its datasheet dimensions with
CadQuery (SFH4545 and TEFT4300 in their sleeves, the DRV8833, MPU-6500 and
QS-1205 breakout boards on their pin headers, the ESP32-S3 module with its
shield and antenna) and the KiCad footprints point at those models. It also
draws what is on the robot but not on the board: motors, mount, encoder
boards, wheels, battery, wiring, and the front skid. The models are written
for this repository and are MIT licensed like the rest of it.

The parts off the board come from the photo, not from a drawing: the
EasyEDA project does not hold them. Positions are measured at about 10 px per
mm and are good to a millimetre or two. Both tyres measure 38–40 mm across
in the photo, so the wheels are drawn at 38 mm; `WHEEL_DIAMETER` (33.4 mm)
in `include/PinConfig.h` is the V2 robot's. Inferred, because the photo
does not show them: the mount's underside (hollow over C10, C11, C16 and
U20, and clear of the DRV8833 board), its shape under the battery, the skid
under the nose, and where the wires run out of sight. No two wires and no
wire and part overlap in the model.

The top render is taken as the photo was, straight down from a phone about
28 cm above the robot, so the tall parts look as large as they do in it.

## Regenerating

```bash
hardware/regenerate.sh             # KiCad projects, 3D models, STEP
hardware/regenerate.sh --renders   # and the KiCad and Blender renders (a few minutes)
```

It needs KiCad 10 (`kicad-cli` and the Python that ships with it), Python 3,
a Python with CadQuery (`CQ_PYTHON=...`, e.g. `uv venv && uv pip install
cadquery`), and Blender 4 or later for `--renders` (`BLENDER=...`). The
converters are in [`tools/easyeda2kicad/`](../tools/easyeda2kicad/) and the
render scripts in [`tools/render/`](../tools/render/). Each output is built in
a temporary folder and replaces the old one only when its build succeeded; a
STEP file that describes the same model as the committed one is left alone.

To change the boards, edit them in EasyEDA Pro, export the whole project as
an `.epro2` file over `easyeda/micromouse26.epro2`, and run the script. If you
would rather work in KiCad from now on, edit the KiCad projects directly and
stop regenerating them.

The script does not touch `fabrication/`: those are EasyEDA's own outputs.
After changing the V1 board, export them again from EasyEDA Pro (Gerber, BOM
and pick-and-place, all for `PCB1`), put the Gerber zip in place of
`gerber-easyeda.zip`, and turn the two spreadsheets into the CSVs:

```bash
python3 tools/easyeda2kicad/easyeda_fab.py hardware/easyeda/micromouse26.epro2 PCB1 \
  BOM.xlsx PickAndPlace.xlsx hardware/v1-aamc-2026/fabrication
```

## What is not kept, and why

Of the EasyEDA exports, the single-board `ProDoc` file is a subset of the
project file and was dropped. The BOM and pick-and-place `.xlsx` files became
the CSVs above. The 24 MB STEP export is replaced by the generated
`neuromouse26-v1.step`, which has real part models and the parts off the
board, at under a third of the size.
