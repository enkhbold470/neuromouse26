"""Write the KiCad project files that sit next to a converted board/schematic:
<name>.kicad_pro (netclass and DRC limits taken from the EasyEDA rules),
<name>.kicad_dru (the one EasyEDA rule a KiCad netclass cannot hold),
fp-lib-table and sym-lib-table pointing at the project-local libraries.

  python3 tools/easyeda2kicad/kicad_project.py OUT_DIR NAME LIB_NICKNAME [ROOT_SHEET_UUID]

ROOT_SHEET_UUID is the one epro2_sch.py prints, so the project's sheet list
names the schematic's root sheet.
"""

import json
import os
import sys
import uuid

MIL = 0.0254


def project_json(name, root_sheet_uuid):
    return {
        "board": {
            "design_settings": {
                "defaults": {
                    "board_outline_line_width": 0.1,
                    "copper_line_width": 0.2,
                    "silk_line_width": 0.15,
                    "silk_text_size_h": 1.0,
                    "silk_text_size_v": 1.0,
                    "silk_text_thickness": 0.15,
                },
                # EasyEDA "JLCPCB Capability (Two Layers Board)" template
                "rules": {
                    "min_clearance": round(4 * MIL, 4),
                    "min_track_width": round(5 * MIL, 4),
                    "min_via_diameter": round(19.685 * MIL, 4),
                    "min_via_annular_width": 0.1,
                    "min_through_hole_diameter": 0.3,
                    "min_hole_to_hole": 0.25,
                    "min_hole_clearance": 0.25,
                    "min_copper_edge_clearance": 0.3,
                    "min_silk_clearance": 0.0,
                    "min_text_height": 0.6,
                    "min_text_thickness": 0.08,
                    "solder_mask_to_copper_clearance": 0.0,
                },
                "rule_severities": {
                    "silk_over_copper": "ignore",
                    "silk_overlap": "ignore",
                    "silk_edge_clearance": "ignore",
                    "text_height": "ignore",
                    "lib_footprint_mismatch": "ignore",
                },
            },
        },
        "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []},
        "meta": {"filename": name + ".kicad_pro", "version": 3},
        "net_settings": {
            "classes": [{
                "name": "Default",
                "clearance": round(5.9843 * MIL, 4),
                "track_width": round(10 * MIL, 4),
                "via_diameter": round(24.0158 * MIL, 4),
                "via_drill": round(12.0078 * MIL, 4),
                "microvia_diameter": 0.3,
                "microvia_drill": 0.1,
                "diff_pair_width": round(10 * MIL, 4),
                "diff_pair_gap": round(5.9843 * MIL, 4),
                "diff_pair_via_gap": 0.25,
                "wire_width": 6,
                "bus_width": 12,
                "line_style": 0,
                "pcb_color": "rgba(0, 0, 0, 0.000)",
                "schematic_color": "rgba(0, 0, 0, 0.000)",
                "priority": 2147483647,
            }],
            "meta": {"version": 4},
        },
        "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
        "sheets": [[root_sheet_uuid, "Root"]],
        "text_variables": {},
    }


def write(out_dir, name, lib, root_sheet_uuid=None):
    root_sheet_uuid = root_sheet_uuid or str(uuid.uuid4())
    with open(os.path.join(out_dir, name + ".kicad_pro"), "w") as f:
        json.dump(project_json(name, root_sheet_uuid), f, indent=2)
        f.write("\n")
    # EasyEDA's "JLCPCB Capability (Two Layers Board)" spacing matrix allows
    # 4 mil between two tracks and 6 mil for every other pair; the netclass
    # above holds the 6 mil, this rule the track-to-track exception.
    with open(os.path.join(out_dir, name + ".kicad_dru"), "w") as f:
        f.write('(version 1)\n'
                '(rule "EasyEDA track to track"\n'
                '  (condition "A.Type == \'Track\' && B.Type == \'Track\'")\n'
                '  (constraint clearance (min %smm)))\n' % round(4.0157 * MIL, 4))
    with open(os.path.join(out_dir, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table\n  (version 7)\n  (lib (name "%s")(type "KiCad")(uri "${KIPRJMOD}/%s.pretty")'
                '(options "")(descr "Footprints converted from the EasyEDA Pro project"))\n)\n' % (lib, lib))
    with open(os.path.join(out_dir, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table\n  (version 7)\n  (lib (name "%s")(type "KiCad")(uri "${KIPRJMOD}/%s.kicad_sym")'
                '(options "")(descr "Symbols converted from the EasyEDA Pro project"))\n)\n' % (lib, lib))


if __name__ == "__main__":
    if len(sys.argv) not in (4, 5):
        sys.exit(__doc__)
    write(*sys.argv[1:5])
