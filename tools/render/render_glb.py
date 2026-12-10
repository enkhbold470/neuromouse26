"""Render a board GLB in Blender (Cycles) with real-material shaders.

    blender -b -P render_glb.py -- IN.glb OUT_PREFIX [VIEWS] [SAMPLES] [WxH] [SCENE] [LIGHT]

VIEWS   comma list of: hero, top, side, low, rear (default hero,top);
        "rear" suits the studio scene, the maze walls stand behind the robot
SCENE   maze (black floor, white walls with red tops, as at AAMC) or studio
LIGHT   optional 7th argument scaling every light (default 1.0)

The GLB comes from tools/render/step2glb.py.  Part models made by
hardware/*/3d/make_models.py carry their material in the object name
("R0603_tin", "SFH4545_clear", ...); the KiCad board layers (copper, pads,
silkscreen, soldermask, FR4) are recognised by the colours kicad-cli writes.
"""

import math
import re
import sys

import bpy
import mathutils

argv = sys.argv[sys.argv.index("--") + 1:]
SRC, OUT = argv[0], argv[1]
VIEWS = (argv[2] if len(argv) > 2 else "hero,top").split(",")
SAMPLES = int(argv[3]) if len(argv) > 3 else 128
RX, RY = map(int, (argv[4] if len(argv) > 4 else "1600x1200").split("x"))
SCENE = argv[5] if len(argv) > 5 else "maze"
# linear RGB for the soldermask, picked by the colour kicad-cli wrote
MASK_RGB = {"green": (0.0035, 0.120, 0.045), "blue": (0.010, 0.060, 0.330),
            "black": (0.008, 0.008, 0.009), "red": (0.30, 0.012, 0.010)}

bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
bpy.ops.import_scene.gltf(filepath=SRC)
meshes = [o for o in sc.objects if o.type == "MESH"]


# ------------------------------------------------------------------ shaders
def principled(name, color, rough=0.5, metal=0.0, **kw):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = tuple(color) + (1.0,)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    for k, v in kw.items():
        b.inputs[k].default_value = v
    return m


MATS = {
    "black":      principled("epoxy", (0.012, 0.012, 0.014), 0.42),
    "body_dark":  principled("plastic_dark", (0.018, 0.018, 0.02), 0.55),
    "tin":        principled("tin", (0.80, 0.80, 0.82), 0.28, 1.0),
    "gold":       principled("gold", (1.0, 0.72, 0.30), 0.22, 1.0),
    "steel":      principled("steel", (0.78, 0.78, 0.80), 0.20, 1.0),
    "alu":        principled("aluminium", (0.86, 0.87, 0.89), 0.32, 1.0),
    "motor_can":  principled("motor_can", (0.75, 0.76, 0.78), 0.30, 1.0),
    "brass":      principled("brass", (0.90, 0.68, 0.36), 0.30, 1.0),
    "copper":     principled("copper", (0.96, 0.60, 0.42), 0.30, 1.0),
    "ceramic":    principled("mlcc", (0.30, 0.20, 0.10), 0.55),
    "white":      principled("white_plastic", (0.80, 0.80, 0.78), 0.45),
    "nylon":      principled("nylon", (0.78, 0.74, 0.60), 0.6),
    "pcb_blue":   principled("pcb_blue", (0.004, 0.030, 0.26), 0.38, 0.0, **{"Coat Weight": 0.15}),
    "pcb_dark":   principled("pcb_dark", (0.012, 0.013, 0.013), 0.30, 0.0, **{"Coat Weight": 0.4}),
    "pcb_green":  principled("pcb_green", (0.004, 0.11, 0.03), 0.28, 0.0, **{"Coat Weight": 0.4}),
    "clear":      principled("clear_epoxy", (0.95, 0.97, 1.0), 0.03, 0.0,
                             **{"Transmission Weight": 1.0, "IOR": 1.52}),
    "ir_filter":  principled("ir_filter_epoxy", (0.02, 0.008, 0.03), 0.12, 0.0, **{"Coat Weight": 1.0}),
    "led_window": principled("led_diffuser", (0.95, 0.88, 0.55), 0.35, 0.0,
                             **{"Transmission Weight": 0.4}),
    "rubber":     principled("rubber", (0.022, 0.022, 0.022), 0.85),
    # the robot as built: sleeves, printed mount, battery, wiring
    "heatshrink": principled("heatshrink", (0.014, 0.014, 0.014), 0.5),
    "paint_black": principled("black_coat", (0.010, 0.009, 0.008), 0.3, **{"Coat Weight": 0.6}),
    "pla_green":  principled("pla_green", (0.012, 0.165, 0.027), 0.45),
    "lipo":       principled("lipo_foil", (0.78, 0.79, 0.81), 0.32, 1.0, **{"Coat Weight": 0.8}),
    "wire_red":   principled("wire_red", (0.55, 0.015, 0.010), 0.35),
    "wire_black": principled("wire_black", (0.010, 0.010, 0.010), 0.35),
    "wire_white": principled("wire_white", (0.75, 0.75, 0.74), 0.35),
    "wire_blue":  principled("wire_blue", (0.010, 0.040, 0.50), 0.35),
    "wire_green": principled("wire_green", (0.008, 0.22, 0.07), 0.35),
    "wire_yellow": principled("wire_yellow", (0.75, 0.42, 0.015), 0.35),
    "led_red":    principled("led_red", (0.80, 0.02, 0.02), 0.3,
                             **{"Emission Color": (1.0, 0.05, 0.02, 1.0), "Emission Strength": 4.0}),
    # KiCad board layers
    "k_copper":   principled("copper_under_mask", (0.95, 0.62, 0.40), 0.35, 1.0),
    "k_pads":     principled("hasl", (0.82, 0.82, 0.84), 0.22, 1.0),
    "k_silk":     principled("silkscreen", (0.85, 0.85, 0.83), 0.6),
    "k_board":    principled("fr4", (0.40, 0.36, 0.20), 0.6),
}

def crinkle(mat, scale, strength):
    """Bump the surface with noise: the foil of the battery, the floor."""
    nt = mat.node_tree
    noise = nt.nodes.new("ShaderNodeTexNoise")
    noise.inputs["Scale"].default_value = scale
    noise.inputs["Detail"].default_value = 8.0
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Strength"].default_value = strength
    nt.links.new(noise.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], nt.nodes["Principled BSDF"].inputs["Normal"])


crinkle(MATS["lipo"], 18.0, 0.15)

KEYS = sorted([k for k in MATS if not k.startswith("k_")], key=len, reverse=True)


def mask_family(r, g, b):
    if max(r, g, b) < 0.12:
        return "black"
    if r > g and r > b:
        return "red"
    return "green" if g >= b else "blue"


def kicad_key(color, alpha):
    r, g, b = color[:3]
    if alpha < 0.95:
        fam = mask_family(r, g, b)
        if fam not in MASK_MATS:
            MASK_MATS[fam] = principled("soldermask_" + fam, MASK_RGB[fam], 0.38, 0.0,
                                        **{"Coat Weight": 0.15, "Alpha": 0.93})
        MATS["k_mask_" + fam] = MASK_MATS[fam]
        return "k_mask_" + fam
    if abs(r - 0.70) < 0.03 and abs(g - 0.61) < 0.03 and b < 0.05:
        return "k_copper"
    if abs(r - 0.5) < 0.02 and abs(g - 0.5) < 0.02 and abs(b - 0.5) < 0.02:
        return "k_pads"
    if r > 0.9 and g > 0.9 and b > 0.9:
        return "k_silk"
    if abs(r - 0.42) < 0.04 and abs(g - 0.45) < 0.04 and abs(b - 0.29) < 0.04:
        return "k_board"
    return None


MASK_MATS = {}
unmatched = set()
for o in meshes:
    base = re.sub(r"\.\d{3}$", "", o.name)
    key = next((k for k in KEYS if base.endswith("_" + k)), None)
    if key is None and base.startswith("screw"):
        key = "steel"
    for slot in o.material_slots:
        m = slot.material
        k = key
        if k is None and m is not None and m.use_nodes:
            b = m.node_tree.nodes.get("Principled BSDF")
            if b:
                k = kicad_key(b.inputs["Base Color"].default_value, b.inputs["Alpha"].default_value)
        if k:
            slot.material = MATS[k]
        elif m is not None:
            unmatched.add(m.name)
print("materials left as imported:", sorted(unmatched))

# ------------------------------------------------------------------ framing
mn = mathutils.Vector((1e9,) * 3)
mx = mathutils.Vector((-1e9,) * 3)
for o in meshes:
    for c in o.bound_box:
        v = o.matrix_world @ mathutils.Vector(c)
        mn = mathutils.Vector(map(min, mn, v))
        mx = mathutils.Vector(map(max, mx, v))
ctr = (mn + mx) / 2
size = (mx - mn).length
floor_z = mn.z
print("bounds", tuple(mn), tuple(mx))


def add_box(name, x0, x1, y0, y1, z0, z1, mat):
    bpy.ops.mesh.primitive_cube_add(location=((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    o = bpy.context.object
    o.name = name
    o.scale = ((x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2)
    o.data.materials.append(mat)
    return o


# ------------------------------------------------------------------ scene
if SCENE == "maze":
    # AAMC maze: 180 mm cells, 12 mm walls 50 mm high, white with red tops,
    # on a black textured floor.  Units are metres (glTF).
    floor = principled("maze_floor", (0.012, 0.012, 0.013), 0.92)
    crinkle(floor, 900.0, 0.35)
    wall = principled("maze_wall", (0.80, 0.80, 0.78), 0.55)
    cap = principled("maze_wall_top", (0.55, 0.02, 0.02), 0.5)
    add_box("floor", ctr.x - 0.6, ctr.x + 0.6, ctr.y - 0.6, ctr.y + 0.6, floor_z - 0.002, floor_z, floor)
    cell, wt, wh = 0.180, 0.012, 0.050
    cx0, cy0 = ctr.x - cell / 2, ctr.y - cell / 2       # the robot's cell
    # walls behind and to the right of the robot, so the cameras (which look
    # from the front-left) see past them
    for (x0, x1, y0, y1) in (
            (cx0 - wt / 2, cx0 + cell + wt / 2, cy0 - wt / 2, cy0 + wt / 2),          # rear
            (cx0 + cell - wt / 2, cx0 + cell + wt / 2, cy0 - wt / 2, cy0 + 2 * cell),  # right
            (cx0 + cell - wt / 2, cx0 + 2 * cell, cy0 + cell - wt / 2, cy0 + cell + wt / 2),
    ):
        add_box("wall", x0, x1, y0, y1, floor_z, floor_z + wh - 0.002, wall)
        add_box("wall_top", x0, x1, y0, y1, floor_z + wh - 0.002, floor_z + wh, cap)
else:
    g = principled("studio_floor", (0.02, 0.02, 0.022), 0.8)
    add_box("floor", ctr.x - 1, ctr.x + 1, ctr.y - 1, ctr.y + 1, floor_z - 0.002, floor_z, g)

world = bpy.data.worlds.new("world")
sc.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (0.60, 0.62, 0.66, 1)
world.node_tree.nodes["Background"].inputs[1].default_value = 0.05


def area(name, loc, energy, sz):
    light = bpy.data.lights.new(name, "AREA")
    light.energy = energy
    light.size = sz
    o = bpy.data.objects.new(name, light)
    sc.collection.objects.link(o)
    o.location = loc
    o.rotation_euler = (ctr - mathutils.Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    return o


s = size
LIGHT = float(argv[6]) if len(argv) > 6 else 1.0   # overall light scale
area("key", (ctr.x - s * 0.8, ctr.y + s * 1.0, ctr.z + s * 1.7), 1.6 * LIGHT, s * 1.4)
area("fill", (ctr.x + s * 1.4, ctr.y - s * 0.3, ctr.z + s * 1.0), 0.45 * LIGHT, s * 1.8)
area("rim", (ctr.x + s * 0.3, ctr.y - s * 1.6, ctr.z + s * 1.1), 0.9 * LIGHT, s * 1.0)
top_light = area("top", (ctr.x, ctr.y, ctr.z + s * 2.5), 0.6 * LIGHT, s * 2.0)

sc.render.engine = "CYCLES"
try:
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "METAL"
    prefs.get_devices()
    for d in prefs.devices:
        d.use = True
    sc.cycles.device = "GPU"
except Exception as e:  # CPU fallback
    print("GPU not used:", e)
sc.cycles.samples = SAMPLES
sc.cycles.use_denoising = True
sc.cycles.max_bounces = 12
sc.cycles.transmission_bounces = 12
sc.render.resolution_x, sc.render.resolution_y = RX, RY
sc.render.image_settings.file_format = "JPEG"
sc.render.image_settings.quality = 92
sc.view_settings.view_transform = "AgX"
sc.view_settings.look = "AgX - Medium High Contrast"

cam_data = bpy.data.cameras.new("cam")
cam = bpy.data.objects.new("cam", cam_data)
sc.collection.objects.link(cam)
sc.camera = cam
cam_data.lens = 85
cam_data.clip_start = s * 0.01
cam_data.clip_end = s * 100
cam_data.dof.use_dof = True
cam_data.dof.aperture_fstop = 11.0

# direction from the robot to the camera; +Y is the robot's front
VIEW_DIRS = {
    "hero": (-0.75, 1.15, 0.85),
    "rear": (0.85, -1.15, 0.85),
    "low":  (-1.15, 0.85, 0.30),
    "side": (-1.0, 0.05, 0.25),
    "top":  (0.0, 0.0, 1.0),
}
board_h = mx.y - mn.y
for v in VIEWS:
    d = mathutils.Vector(VIEW_DIRS[v]).normalized()
    cam_data.lens, cam_data.shift_y = 85, 0.0
    vfov = 2 * math.atan(18.0 * RY / RX / cam_data.lens)   # 36 mm sensor, width-fitted
    target = ctr.copy()
    if v == "top":
        # as a phone held over the robot: straight down from about 28 cm,
        # a little ahead of the middle, so the tall parts look as big as in
        # a photo and the wheels show their inner faces; the lens frames it
        ahead = 0.2 * board_h
        height = mx.z - ctr.z + 2.6 * board_h
        cam_data.lens = 18.0 * RY / RX * height / (board_h * 0.62)
        cam_data.shift_y = -cam_data.lens * ahead / height / 36.0
        cam.location = target + mathutils.Vector((0.0, ahead, height))
    else:
        dist = (s * 0.5) / math.tan(vfov / 2) * 0.95
        cam.location = target + d * dist
    # a camera straight above would see the top light mirrored in every
    # glossy face (soldermask, foil): leave it out of that view
    top_light.hide_render = (v == "top")
    if v == "top":
        cam.rotation_euler = (0, 0, 0)
    else:
        cam.rotation_euler = (target - cam.location).to_track_quat("-Z", "Y").to_euler()
    cam_data.dof.use_dof = v != "top"          # a phone's small sensor keeps it all sharp
    cam_data.dof.focus_distance = (target - cam.location).length
    sc.render.filepath = "%s_%s.jpg" % (OUT, v)
    bpy.ops.render.render(write_still=True)
    print("rendered", sc.render.filepath)
