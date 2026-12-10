#!/usr/bin/env bash
# Rebuild the KiCad projects, 3D models, STEP and renders under hardware/
# from the EasyEDA Pro project.  The fabrication files (Gerbers, BOM, CPL) are
# EasyEDA's own exports: see hardware/README.md for refreshing them.
#
# Every output is built in a temporary folder first and replaces the old one
# only when its build succeeded, so a failed run leaves the tree as it was.
#
#   hardware/regenerate.sh            # KiCad projects + 3D models + STEP
#   hardware/regenerate.sh --renders  # ... and the KiCad and Blender renders (slow)
#
# Needs KiCad 10 (kicad-cli and its bundled Python), python3, and a Python
# with CadQuery for the 3D models (set CQ_PYTHON, default: python3).
# Blender 4+ for --renders (set BLENDER, default: blender).
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$HERE")"
TOOLS="$ROOT/tools/easyeda2kicad"
PRJ="$HERE/easyeda/micromouse26.epro2"
KICAD_CLI="${KICAD_CLI:-kicad-cli}"
CQ_PYTHON="${CQ_PYTHON:-python3}"
BLENDER="${BLENDER:-blender}"
if [ -z "${KICAD_PYTHON:-}" ]; then
  if [ -x /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 ]; then
    KICAD_PYTHON=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3
  else
    KICAD_PYTHON=python3   # Linux/Windows: the Python that can `import pcbnew`
  fi
fi

# Move a new STEP into place unless it is the same model as the old one
# (OpenCascade reorders records on every run; see tools/render/same_step.py).
install_step() {   # new.step dest.step
  if python3 -I "$ROOT/tools/render/same_step.py" "$2" "$1"; then rm -f "$1"; else mv -f "$1" "$2"; fi
}

convert_board() {   # dir name board-title pcb-title mask-colour title rev [models.json]
  local dest="$1" name="$2" board="$3" pcb="$4" mask="$5" title="$6" rev="$7" models="${8:-}"
  local dir="$TMP/$name"
  mkdir -p "$dir"
  local extra=()
  [ -n "$models" ] && extra=(--models "$models")
  "$KICAD_PYTHON" -I "$TOOLS/epro2_pcb.py" "$PRJ" "$pcb" "$dir/$name.kicad_pcb" \
      --lib neuromouse26 --pretty "$dir/neuromouse26.pretty" --mask-color "$mask" ${extra[@]+"${extra[@]}"}
  local root
  root=$(python3 -I "$TOOLS/epro2_sch.py" "$PRJ" "$board" "$dir/$name.kicad_sch" \
      --lib neuromouse26 --sym-lib "$dir/neuromouse26.kicad_sym" --project-name "$name" \
      --title "$title" --rev "$rev" --company "NeuroMouse26" | tee /dev/stderr | sed -n 's/^root sheet uuid: //p')
  python3 -I "$TOOLS/kicad_project.py" "$dir" "$name" neuromouse26 "$root"
  "$KICAD_CLI" sch upgrade "$dir/$name.kicad_sch" >/dev/null
  "$KICAD_CLI" sym upgrade "$dir/neuromouse26.kicad_sym" >/dev/null
  # name the board's nets and values the way the schematic does
  "$KICAD_CLI" sch export netlist --format kicadsexpr -o "$TMP/$name.net" "$dir/$name.kicad_sch" >/dev/null
  "$KICAD_PYTHON" -I "$TOOLS/sync_from_sch.py" "$dir/$name.kicad_pcb" "$TMP/$name.net"
  # all steps passed: replace the project
  mkdir -p "$dest"
  rm -rf "$dest/neuromouse26.pretty"
  mv "$dir/neuromouse26.pretty" "$dest/"
  for f in "$name.kicad_pcb" "$name.kicad_sch" "$name.kicad_pro" "$name.kicad_dru" \
           neuromouse26.kicad_sym fp-lib-table sym-lib-table; do
    mv -f "$dir/$f" "$dest/$f"
  done
}

V1="$HERE/v1-aamc-2026"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

echo "== 3D models (CadQuery)"
"$CQ_PYTHON" "$V1/3d/make_models.py" "$TMP/3dmodels" "$TMP/models.json" "$TMP/robot-parts.step"
mkdir -p "$V1/kicad/3dmodels"
for f in "$V1/kicad/3dmodels"/*.step; do   # drop models no footprint uses any more
  [ -e "$f" ] && [ ! -e "$TMP/3dmodels/$(basename "$f")" ] && rm -f "$f"
done
for f in "$TMP/3dmodels"/*.step; do
  install_step "$f" "$V1/kicad/3dmodels/$(basename "$f")"
done

echo "== V1 (ESP32-S3, AAMC 2026)"
convert_board "$V1/kicad" neuromouse26-v1 v1-aamc-3rd-place-ucla PCB1 Green \
  "NeuroMouse26 V1 PCB (AAMC 2026 season)" 1 "$TMP/models.json"

echo "== v2-apec (STM32F405, work in progress)"
convert_board "$HERE/v2-apec-wip/kicad" neuromouse26-v2 v2-apec PCB2 Blue \
  "NeuroMouse26 v2-apec, STM32F405 (work in progress)" 2

# The robot as built: the board STEP in the EasyEDA frame (drill origin), joined
# with the parts make_models.py draws (motors, mount, battery, wiring, ...).
# Parts the design has but the robot never had fitted are left out.
# The committed STEP carries the board and parts; pads, tracks, pours, mask
# and silkscreen make it 75 MB, so that version is only built for renders.
NOT_FITTED="USB1"   # the USB-C footprint is bare on the robot
fitted_refs() {
  sed -n 's/.*(property "Reference" "\([^"]*\)".*/\1/p' "$V1/kicad/neuromouse26-v1.kicad_pcb" |
    grep -vxF -e "$NOT_FITTED" | sort -u | paste -sd, -
}
FITTED_REFS="$(fitted_refs)"
case ",$FITTED_REFS," in
  ,,|*",$NOT_FITTED,"*) echo "cannot list the fitted parts of the V1 board" >&2; exit 1 ;;
esac
step_board() {   # out.step [extra kicad-cli options]
  local out="$1"; shift
  "$KICAD_CLI" pcb export step --force --subst-models --no-unspecified --drill-origin \
    --component-filter "$FITTED_REFS" "$@" -o "$out" "$V1/kicad/neuromouse26-v1.kicad_pcb" >/dev/null
}
echo "== V1 STEP assembly"
step_board "$TMP/board.step"
"$CQ_PYTHON" "$V1/3d/assemble.py" "$TMP/board.step" "$TMP/robot-parts.step" "$TMP/neuromouse26-v1.step" >/dev/null
install_step "$TMP/neuromouse26-v1.step" "$V1/3d/neuromouse26-v1.step"
ls -l "$V1/3d/neuromouse26-v1.step"


if [ "${1:-}" = "--renders" ]; then
  echo "== Renders"
  "$KICAD_CLI" pcb render --side top --quality high --use-board-stackup-colors --width 1600 --height 1200 \
    --background opaque -o "$TMP/kicad-top.png" "$V1/kicad/neuromouse26-v1.kicad_pcb" >/dev/null
  mv -f "$TMP/kicad-top.png" "$V1/renders/kicad-top.png"
  step_board "$TMP/board-full.step" --include-pads --include-tracks --include-zones --include-silkscreen --include-soldermask
  "$CQ_PYTHON" "$V1/3d/assemble.py" "$TMP/board-full.step" "$TMP/robot-parts.step" "$TMP/full.step" >/dev/null
  "$CQ_PYTHON" "$ROOT/tools/render/step2glb.py" "$TMP/full.step" "$TMP/full.glb"
  # render into $TMP and replace the set only when every view came out
  mkdir -p "$TMP/renders"
  "$BLENDER" -b -P "$ROOT/tools/render/render_glb.py" -- "$TMP/full.glb" "$TMP/renders/neuromouse26-v1" \
    hero,top,side,low "${SAMPLES:-256}" 1600x1200 maze
  for v in hero top side low; do
    [ -s "$TMP/renders/neuromouse26-v1_$v.jpg" ] || { echo "Blender did not write the $v view" >&2; exit 1; }
  done
  mv -f "$TMP"/renders/neuromouse26-v1_*.jpg "$V1/renders/"
fi
echo "done"
