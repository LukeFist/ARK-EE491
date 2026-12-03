"""Render synthetic rover camera frames of the capsule, with Blender Cycles.

This semester's tests are on the ground: the capsule sits on a floor, lawn or
pavement and the camera rides low on the Waveshare RaspRover. Every frame
draws a fresh ground surface, background and light, lens, camera pose,
capsule pose and clutter, so the detector learns the capsule rather than the
scene.

Output per frame, in --out:
    NNNNNN.exr   multilayer EXR: linear colour, depth, object index
    NNNNNN.json  every parameter that made the frame, so ground truth and
                 labels can be recomputed later without re-rendering

sim/finish.py turns these into camera-like JPEGs and YOLO labels.

    blender -b --factory-startup -P sim/render.py -- --out data/raw/b000 \\
        --start 0 --count 200 --seed 1
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from capsule_range import capsule as C  # noqa: E402
from capsule_range import lens as L     # noqa: E402

ASSETS = REPO / "assets"
IDX_CAPSULE, IDX_CLUTTER, IDX_ROVER = 1, 2, 3


# ----------------------------------------------------------------- helpers

def srgb_to_lin(c):
    c = np.asarray(c, dtype=np.float64)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def loguniform(rng, lo, hi):
    return float(math.exp(rng.uniform(math.log(lo), math.log(hi))))


def new_principled(name, color, rough, **extra):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    p = m.node_tree.nodes["Principled BSDF"]
    p.inputs["Base Color"].default_value = (*color, 1.0)
    p.inputs["Roughness"].default_value = rough
    for k, v in extra.items():
        p.inputs[k].default_value = v
    return m


def set_principled(m, color=None, rough=None):
    p = m.node_tree.nodes["Principled BSDF"]
    if color is not None:
        p.inputs["Base Color"].default_value = (*color, 1.0)
    if rough is not None:
        p.inputs["Roughness"].default_value = rough


def mesh_object(name, bm, material=None, pass_index=0):
    me = bpy.data.meshes.new(name)
    bm.to_mesh(me)
    bm.free()
    ob = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(ob)
    if material is not None:
        me.materials.append(material)
    ob.pass_index = pass_index
    return ob


# ----------------------------------------------------------------- render setup

def setup_render(scene, samples):
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "METAL"
    prefs.refresh_devices()
    for d in prefs.devices:
        d.use = d.type == "METAL"
    cy = scene.cycles
    cy.device = "GPU"
    cy.samples = samples
    cy.use_adaptive_sampling = True
    cy.adaptive_threshold = 0.03
    cy.use_denoising = True
    try:
        cy.denoiser = "OPENIMAGEDENOISE"
    except TypeError:
        pass
    cy.max_bounces = 4
    cy.diffuse_bounces = 2
    cy.glossy_bounces = 2
    cy.transmission_bounces = 2
    cy.volume_bounces = 0
    cy.transparent_max_bounces = 2
    cy.caustics_reflective = False
    cy.caustics_refractive = False
    cy.blur_glossy = 1.0
    cy.sample_clamp_indirect = 10.0
    scene.render.film_transparent = False
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = "Standard"

    im = scene.render.image_settings
    if hasattr(im, "media_type"):          # Blender 5 split format by media type
        im.media_type = "MULTI_LAYER_IMAGE"
    im.file_format = "OPEN_EXR_MULTILAYER"
    im.color_depth = "16"
    im.exr_codec = "PIZ"          # lossless: the index pass must survive

    vl = scene.view_layers[0]
    vl.use_pass_z = True
    vl.use_pass_object_index = True


# ----------------------------------------------------------------- capsule

def speckled(name, color, rough):
    """Principled material whose base colour can be speckled: 0 for smooth
    PLA, higher for the cork heat shield and foam back shell of the real one."""
    m = new_principled(name, color, rough)
    nt = m.node_tree
    p = nt.nodes["Principled BSDF"]
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nz = nt.nodes.new("ShaderNodeTexNoise")
    nz.inputs["Scale"].default_value = 600.0
    nz.inputs["Detail"].default_value = 4.0
    nt.links.new(tc.outputs["Object"], nz.inputs["Vector"])
    mix = nt.nodes.new("ShaderNodeMix")
    mix.data_type = "RGBA"
    mix.blend_type = "MULTIPLY"
    mix.inputs[6].default_value = (*color, 1)
    nt.links.new(nz.outputs["Color"], mix.inputs[7])
    nt.links.new(mix.outputs[2], p.inputs["Base Color"])
    bump = nt.nodes.new("ShaderNodeBump")
    bump.inputs["Distance"].default_value = 0.0005
    nt.links.new(nz.outputs["Fac"], bump.inputs["Height"])
    nt.links.new(bump.outputs["Normal"], p.inputs["Normal"])
    m["mix"], m["bump"] = mix.name, bump.name
    return m


def set_speckled(m, color, rough, speckle):
    nt = m.node_tree
    nt.nodes[m["mix"]].inputs[6].default_value = (*color, 1)
    nt.nodes[m["mix"]].inputs["Factor"].default_value = speckle
    nt.nodes[m["bump"]].inputs["Strength"].default_value = speckle * 0.6
    nt.nodes["Principled BSDF"].inputs["Roughness"].default_value = rough


def build_capsule():
    shield = speckled("shield", (0.80, 0.79, 0.75), 0.45)
    shell = speckled("shell", (0.012, 0.075, 0.55), 0.40)
    hole = new_principled("hole", (0.005, 0.005, 0.006), 0.9)

    bm = bmesh.new()
    prof = C.profile()
    verts = [bm.verts.new((r, 0.0, z)) for r, z, _ in prof]
    edges = [bm.edges.new((verts[i], verts[i + 1]))
             for i in range(len(verts) - 1)
             if (verts[i].co - verts[i + 1].co).length > 1e-9]
    bmesh.ops.spin(bm, geom=verts + edges, cent=(0, 0, 0), axis=(0, 0, 1),
                   angle=2 * math.pi, steps=128, use_merge=True)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-6)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    for f in bm.faces:
        f.smooth = True
        f.material_index = 0 if f.calc_center_median().z < -1e-5 else 1
    for e in bm.edges:
        if len(e.link_faces) == 2:
            a = e.link_faces[0].normal.angle(e.link_faces[1].normal, 0.0)
            if a > math.radians(25):
                e.smooth = False

    me = bpy.data.meshes.new("capsule")
    bm.to_mesh(me)
    bm.free()
    me.materials.append(shield)
    me.materials.append(shell)
    ob = bpy.data.objects.new("capsule", me)
    bpy.context.scene.collection.objects.link(ob)
    ob.pass_index = IDX_CAPSULE

    # dark openings on the blue shell, as thin discs sitting on the surface
    for kind, az, z, w, h in C.dome_features():
        r = C.dome_r_at(z) + 0.0006
        a = math.radians(az)
        bm = bmesh.new()
        if kind == "round":
            bmesh.ops.create_cone(bm, cap_ends=True, segments=20, radius1=w / 2,
                                  radius2=w / 2, depth=0.0012)
            bmesh.ops.rotate(bm, verts=bm.verts, cent=(0, 0, 0),
                             matrix=Matrix.Rotation(math.pi / 2, 3, "X"))
        else:
            bmesh.ops.create_cube(bm, size=1.0)
            bmesh.ops.scale(bm, vec=(w, 0.0012, h), verts=bm.verts)
        d = mesh_object("feature", bm, hole, IDX_CAPSULE)
        # normal of the sphere the dome is cut from, at this point
        n = Vector((r * math.cos(a), r * math.sin(a), z - C._CAP_SPHERE_Z)).normalized()
        d.location = Vector((r * math.cos(a), r * math.sin(a), z))
        d.rotation_mode = "QUATERNION"
        d.rotation_quaternion = Vector((0, 1, 0)).rotation_difference(n)
        d.parent = ob
    return ob, {"shield": shield, "shell": shell}


def capsule_look(rng):
    """Which capsule this frame shows.

    blue:   the 3D printed mock-up in the photos, blue PLA over white PLA.
            Demo day uses this one, so it gets most frames.
    orange: the real KRUPS capsule, orange foam back shell over a cork heat
            shield (stratocat.com.ar photo of the 2021 balloon unit).
    random: any two colours, so the detector also leans on shape.
    Returns (shield rgb, rough, speckle), (shell rgb, rough, speckle), name.
    """
    u = rng.random()
    if u < 0.60:
        shell = np.array([0.12, 0.30, 0.78]) + rng.normal(0, [0.03, 0.05, 0.06])
        shield = 0.91 + rng.normal(0, 0.03) + rng.normal(0, 0.01, 3)
        return ((srgb_to_lin(np.clip(shield, 0, 1)), rng.uniform(0.25, 0.6), 0.0),
                (srgb_to_lin(np.clip(shell, 0, 1)), rng.uniform(0.25, 0.6), 0.0), "blue")
    if u < 0.85:
        shell = np.array([0.95, 0.45, 0.12]) + rng.normal(0, [0.03, 0.06, 0.04])
        shield = np.array([0.78, 0.64, 0.45]) + rng.normal(0, [0.05, 0.05, 0.05])
        return ((srgb_to_lin(np.clip(shield, 0, 1)), rng.uniform(0.75, 0.95), rng.uniform(0.3, 0.7)),
                (srgb_to_lin(np.clip(shell, 0, 1)), rng.uniform(0.7, 0.95), rng.uniform(0.2, 0.5)), "orange")
    return ((srgb_to_lin(rng.uniform(0.05, 0.95, 3)), rng.uniform(0.2, 0.9), rng.uniform(0, 0.5)),
            (srgb_to_lin(rng.uniform(0.05, 0.95, 3)), rng.uniform(0.2, 0.9), rng.uniform(0, 0.5)), "random")


# ----------------------------------------------------------------- ground

# Procedural surfaces, in sRGB: (name, indoor?, colour A, colour B, pattern)
# pattern None is a plain surface; otherwise (tile width m, row height m,
# mortar m, row offset). Colours get jittered per frame.
PROC_SURFACES = [
    ("asphalt", False, (0.22, 0.22, 0.23), (0.30, 0.30, 0.31), None),
    ("concrete", False, (0.62, 0.60, 0.57), (0.50, 0.49, 0.47), (2.0, 2.0, 0.008, 0.0)),
    ("grass", False, (0.28, 0.42, 0.13), (0.45, 0.47, 0.20), None),
    ("dirt", False, (0.42, 0.32, 0.22), (0.30, 0.23, 0.16), None),
    ("gravel", False, (0.55, 0.53, 0.50), (0.35, 0.34, 0.33), None),
    ("pavers", False, (0.55, 0.45, 0.38), (0.45, 0.40, 0.36), (0.2, 0.1, 0.006, 0.5)),
    ("tile", True, (0.80, 0.79, 0.76), (0.70, 0.70, 0.68), (0.3, 0.3, 0.004, 0.0)),
    ("vinyl_tile", True, (0.75, 0.74, 0.70), (0.62, 0.62, 0.60), (0.6, 0.6, 0.002, 0.0)),
    ("planks", True, (0.55, 0.38, 0.22), (0.45, 0.30, 0.18), (1.2, 0.15, 0.002, 0.5)),
    ("epoxy", True, (0.45, 0.48, 0.46), (0.40, 0.42, 0.41), None),
    ("carpet", True, (0.35, 0.36, 0.40), (0.28, 0.29, 0.33), (0.5, 0.5, 0.001, 0.0)),
    ("sealed_concrete", True, (0.60, 0.60, 0.58), (0.52, 0.52, 0.50), None),
]
# roughness range and bump strength range per surface
PROC_FINISH = {
    "asphalt": ((0.6, 0.9), (0.3, 0.8), 900.0), "concrete": ((0.5, 0.85), (0.1, 0.4), 400.0),
    "grass": ((0.8, 0.95), (0.5, 1.0), 150.0), "dirt": ((0.8, 1.0), (0.3, 0.8), 120.0),
    "gravel": ((0.7, 0.9), (0.6, 1.0), 60.0), "pavers": ((0.6, 0.85), (0.2, 0.5), 300.0),
    "tile": ((0.05, 0.35), (0.02, 0.1), 500.0), "vinyl_tile": ((0.1, 0.4), (0.02, 0.1), 500.0),
    "planks": ((0.2, 0.5), (0.05, 0.2), 300.0), "epoxy": ((0.03, 0.25), (0.0, 0.05), 500.0),
    "carpet": ((0.9, 1.0), (0.2, 0.5), 1500.0), "sealed_concrete": ((0.1, 0.4), (0.02, 0.1), 400.0),
}


def load_manifest():
    """assets/manifest.json when the download finished; otherwise whatever
    made it to disk, so a partial download still gets used."""
    mf = ASSETS / "manifest.json"
    if mf.exists():
        return json.loads(mf.read_text())
    sys.path.insert(0, str(REPO / "sim"))
    import fetch_assets as FA
    indoor = {i for _, i in FA.HDRI_IDS}
    hdris = []
    for p in sorted((ASSETS / "hdris").glob("*.hdr")):
        hid = p.stem.rsplit("_", 1)[0]
        hdris.append({"id": hid, "file": "hdris/" + p.name,
                      "group": "indoor" if hid in indoor else "outdoor"})
    textures = []
    for d in sorted((ASSETS / "textures").glob("*")):
        maps = {}
        for key in ("diff", "nor_gl", "rough"):
            f = next(iter(d.glob(key + "_*.jpg")), None)
            if f:
                maps[key] = "textures/{}/{}".format(d.name, f.name)
        if "diff" in maps:
            textures.append({"id": d.name, "group": "unknown", "maps": maps,
                             "dimensions_mm": [2000, 2000]})
    return {"hdris": hdris, "textures": textures}


class Ground:
    """One big plane. Its material is either a downloaded photo texture or a
    procedural surface, picked per frame."""

    def __init__(self, manifest):
        self.textures = manifest["textures"]
        self.cache = {}
        me = bpy.data.meshes.new("ground")
        bm = bmesh.new()
        bmesh.ops.create_grid(bm, x_segments=1, y_segments=1, size=0.5,
                              calc_uvs=True)
        bm.to_mesh(me)
        bm.free()
        self.ob = bpy.data.objects.new("ground", me)
        bpy.context.scene.collection.objects.link(self.ob)
        self._build_image_material()
        self._build_procedural_material()
        self.ob.data.materials.append(self.proc)

    # photo textures ------------------------------------------------------
    def _build_image_material(self):
        m = bpy.data.materials.new("ground_image")
        m.use_nodes = True
        nt = m.node_tree
        N = nt.nodes
        p = N["Principled BSDF"]
        tc = N.new("ShaderNodeTexCoord")
        mp = N.new("ShaderNodeMapping")
        nt.links.new(tc.outputs["UV"], mp.inputs["Vector"])
        self.diff = N.new("ShaderNodeTexImage")
        self.rough = N.new("ShaderNodeTexImage")
        self.nor = N.new("ShaderNodeTexImage")
        for t in (self.diff, self.rough, self.nor):
            nt.links.new(mp.outputs["Vector"], t.inputs["Vector"])
        hsv = N.new("ShaderNodeHueSaturation")
        nt.links.new(self.diff.outputs["Color"], hsv.inputs["Color"])
        geo = N.new("ShaderNodeNewGeometry")
        macro = N.new("ShaderNodeTexNoise")
        nt.links.new(geo.outputs["Position"], macro.inputs["Vector"])
        mramp = N.new("ShaderNodeMapRange")
        nt.links.new(macro.outputs["Fac"], mramp.inputs["Value"])
        mul = N.new("ShaderNodeMix")
        mul.data_type = "RGBA"
        mul.blend_type = "MULTIPLY"
        mul.inputs["Factor"].default_value = 1.0
        nt.links.new(hsv.outputs["Color"], mul.inputs[6])
        nt.links.new(mramp.outputs["Result"], mul.inputs[7])
        nt.links.new(mul.outputs[2], p.inputs["Base Color"])
        rmul = N.new("ShaderNodeMath")
        rmul.operation = "MULTIPLY_ADD"       # map * gain + floor; gain 0 when no map
        nt.links.new(self.rough.outputs["Color"], rmul.inputs[0])
        nt.links.new(rmul.outputs["Value"], p.inputs["Roughness"])
        nmap = N.new("ShaderNodeNormalMap")
        nt.links.new(self.nor.outputs["Color"], nmap.inputs["Color"])
        nt.links.new(nmap.outputs["Normal"], p.inputs["Normal"])
        self.img, self.mp, self.hsv, self.macro = m, mp, hsv, macro
        self.mramp, self.rmul, self.nmap, self.p = mramp, rmul, nmap, p

    def _image(self, rel, colour):
        if rel not in self.cache:
            if len(self.cache) > 36:
                bpy.data.images.remove(self.cache.pop(next(iter(self.cache))))
            img = bpy.data.images.load(str(ASSETS / rel))
            img.colorspace_settings.name = "sRGB" if colour else "Non-Color"
            self.cache[rel] = img
        return self.cache[rel]

    # procedural surfaces -------------------------------------------------
    def _build_procedural_material(self):
        m = bpy.data.materials.new("ground_proc")
        m.use_nodes = True
        nt = m.node_tree
        N = nt.nodes
        p = N["Principled BSDF"]
        link = nt.links.new
        geo = N.new("ShaderNodeNewGeometry")
        mp = N.new("ShaderNodeMapping")
        link(geo.outputs["Position"], mp.inputs["Vector"])
        big = N.new("ShaderNodeTexNoise")
        fine = N.new("ShaderNodeTexNoise")
        vor = N.new("ShaderNodeTexVoronoi")
        brick = N.new("ShaderNodeTexBrick")
        for t in (big, fine, vor, brick):
            link(mp.outputs["Vector"], t.inputs["Vector"])
        brick.inputs["Scale"].default_value = 1.0
        big_c = N.new("ShaderNodeMapRange")
        link(big.outputs["Fac"], big_c.inputs["Value"])
        plain = N.new("ShaderNodeMix")
        plain.data_type = "RGBA"
        link(big_c.outputs["Result"], plain.inputs["Factor"])
        link(plain.outputs[2], brick.inputs["Color1"])
        dim = N.new("ShaderNodeMix")          # second tile colour: a shade of the first
        dim.data_type = "RGBA"
        dim.blend_type = "MULTIPLY"
        dim.inputs["Factor"].default_value = 1.0
        link(plain.outputs[2], dim.inputs[6])
        link(dim.outputs[2], brick.inputs["Color2"])
        pat = N.new("ShaderNodeMix")
        pat.data_type = "RGBA"
        link(plain.outputs[2], pat.inputs[6])
        link(brick.outputs["Color"], pat.inputs[7])
        speck = N.new("ShaderNodeMix")        # grit, stones, grass blades at a distance
        speck.data_type = "RGBA"
        speck.blend_type = "MULTIPLY"
        link(pat.outputs[2], speck.inputs[6])
        vgrey = N.new("ShaderNodeMapRange")    # voronoi distance as grey grit
        link(vor.outputs["Distance"], vgrey.inputs["Value"])
        vgrey.inputs["To Min"].default_value = 0.55
        vgrey.inputs["To Max"].default_value = 1.1
        vrgb = N.new("ShaderNodeCombineColor")
        for k in ("Red", "Green", "Blue"):
            link(vgrey.outputs["Result"], vrgb.inputs[k])
        link(vrgb.outputs["Color"], speck.inputs[7])
        link(speck.outputs[2], p.inputs["Base Color"])
        rough = N.new("ShaderNodeMapRange")
        link(big.outputs["Fac"], rough.inputs["Value"])
        link(rough.outputs["Result"], p.inputs["Roughness"])
        hsum = N.new("ShaderNodeMath")
        hsum.operation = "ADD"
        link(fine.outputs["Fac"], hsum.inputs[0])
        mort = N.new("ShaderNodeMath")
        mort.operation = "MULTIPLY"
        link(brick.outputs["Fac"], mort.inputs[0])
        link(mort.outputs["Value"], hsum.inputs[1])
        bump = N.new("ShaderNodeBump")
        link(hsum.outputs["Value"], bump.inputs["Height"])
        link(bump.outputs["Normal"], p.inputs["Normal"])
        self.proc = m
        self.pn = dict(mp=mp, big=big, fine=fine, vor=vor, brick=brick, big_c=big_c,
                       plain=plain, dim=dim, pat=pat, speck=speck, rough=rough,
                       mort=mort, bump=bump)

    def _randomise_proc(self, rng, indoor):
        pool = [s for s in PROC_SURFACES if s[1] == indoor] if rng.random() < 0.85 else PROC_SURFACES
        name, _, ca, cb, pattern = pool[int(rng.integers(len(pool)))]
        (r0, r1), (b0, b1), fine_scale = PROC_FINISH[name]
        n = self.pn
        jit = lambda c: tuple(srgb_to_lin(np.clip(np.array(c) * rng.uniform(0.8, 1.2)
                                                   + rng.normal(0, 0.03, 3), 0.01, 1)))
        n["plain"].inputs[6].default_value = (*jit(ca), 1)
        n["plain"].inputs[7].default_value = (*jit(cb), 1)
        n["big"].inputs["Scale"].default_value = rng.uniform(0.05, 0.6)
        n["big"].inputs["Detail"].default_value = rng.uniform(2, 8)
        n["big_c"].inputs["From Min"].default_value = rng.uniform(0.3, 0.45)
        n["big_c"].inputs["From Max"].default_value = rng.uniform(0.55, 0.7)
        n["fine"].inputs["Scale"].default_value = fine_scale * rng.uniform(0.5, 2.0)
        n["fine"].inputs["Detail"].default_value = rng.uniform(1, 6)
        n["vor"].inputs["Scale"].default_value = fine_scale * rng.uniform(0.1, 0.6)
        n["speck"].inputs["Factor"].default_value = rng.uniform(0.0, 0.6)
        n["dim"].inputs[7].default_value = (*([rng.uniform(0.75, 1.1)] * 3), 1)
        if pattern:
            bw, rh, mortar, offset = pattern
            s = rng.uniform(0.7, 1.4)
            n["brick"].inputs["Brick Width"].default_value = bw * s
            n["brick"].inputs["Row Height"].default_value = rh * s
            n["brick"].inputs["Mortar Size"].default_value = mortar
            n["brick"].offset = offset
            mc = srgb_to_lin(np.clip(np.array(ca) * rng.uniform(0.4, 0.9), 0, 1))
            n["brick"].inputs["Mortar"].default_value = (*mc, 1)
            n["pat"].inputs["Factor"].default_value = rng.uniform(0.6, 1.0)
            n["mort"].inputs[1].default_value = -rng.uniform(0.2, 1.0)
        else:
            n["pat"].inputs["Factor"].default_value = 0.0
            n["mort"].inputs[1].default_value = 0.0
        n["rough"].inputs["To Min"].default_value = r0
        n["rough"].inputs["To Max"].default_value = r1
        n["bump"].inputs["Strength"].default_value = rng.uniform(b0, b1)
        n["bump"].inputs["Distance"].default_value = 0.002
        n["mp"].inputs["Rotation"].default_value = (0, 0, rng.uniform(0, 2 * math.pi))
        n["mp"].inputs["Location"].default_value = (rng.uniform(-50, 50), rng.uniform(-50, 50), 0)
        return {"texture": "proc:" + name, "group": "indoor" if indoor else "outdoor"}

    def _randomise_image(self, rng, indoor):
        pool = self.textures
        groups_in = {"floor_indoor", "tiles", "wood_floor", "concrete"}
        if indoor and rng.random() < 0.85:
            pool = [t for t in pool if t["group"] in groups_in] or pool
        t = pool[int(rng.integers(len(pool)))]
        size = self.ob.scale[0]
        dims = t.get("dimensions_mm") or [2000, 2000]
        tile_m = (dims[0] / 1000.0) * rng.uniform(0.8, 1.25)
        rep = size / tile_m
        self.mp.inputs["Scale"].default_value = (rep, rep, 1.0)
        self.mp.inputs["Rotation"].default_value = (0, 0, rng.uniform(0, 2 * math.pi))
        self.mp.inputs["Location"].default_value = (rng.uniform(0, 1), rng.uniform(0, 1), 0)
        self.diff.image = self._image(t["maps"]["diff"], True)
        has_r = "rough" in t["maps"]
        has_n = "nor_gl" in t["maps"]
        if has_r:
            self.rough.image = self._image(t["maps"]["rough"], False)
        self.rmul.inputs[1].default_value = rng.uniform(0.6, 1.1) if has_r else 0.0
        self.rmul.inputs[2].default_value = 0.0 if has_r else rng.uniform(0.45, 0.9)
        if has_n:
            self.nor.image = self._image(t["maps"]["nor_gl"], False)
        self.nmap.inputs["Strength"].default_value = rng.uniform(0.4, 1.5) if has_n else 0.0
        self.hsv.inputs["Hue"].default_value = 0.5 + rng.normal(0, 0.02)
        self.hsv.inputs["Saturation"].default_value = rng.uniform(0.7, 1.25)
        self.hsv.inputs["Value"].default_value = rng.uniform(0.7, 1.3)
        self.macro.inputs["Scale"].default_value = rng.uniform(0.02, 0.2)
        self.mramp.inputs["To Min"].default_value = rng.uniform(0.6, 0.95)
        self.mramp.inputs["To Max"].default_value = 1.0
        return {"texture": t["id"], "group": t["group"], "tile_m": tile_m}

    def randomise(self, rng, indoor, min_size=0.0):
        size = rng.uniform(8, 30) if indoor else rng.uniform(60, 400)
        size = max(size, min_size)
        self.ob.scale = (size, size, 1.0)
        self.ob.location = (0.0, size * 0.35, 0.0)
        if self.textures and rng.random() < 0.6:
            self.ob.data.materials[0] = self.img
            info = self._randomise_image(rng, indoor)
        else:
            self.ob.data.materials[0] = self.proc
            info = self._randomise_proc(rng, indoor)
        info["size_m"] = size
        return info


# ----------------------------------------------------------------- world

class World:
    def __init__(self, manifest):
        self.hdris = manifest["hdris"]
        self.cache = {}
        w = bpy.data.worlds.new("world")
        bpy.context.scene.world = w
        w.use_nodes = True
        nt = w.node_tree
        N = nt.nodes
        for n in list(N):
            if n.type != "OUTPUT_WORLD":
                N.remove(n)
        out = [n for n in N if n.type == "OUTPUT_WORLD"][0]
        tc = N.new("ShaderNodeTexCoord")
        mp = N.new("ShaderNodeMapping")
        env = N.new("ShaderNodeTexEnvironment")
        nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"])
        nt.links.new(mp.outputs["Vector"], env.inputs["Vector"])
        bg1 = N.new("ShaderNodeBackground")
        nt.links.new(env.outputs["Color"], bg1.inputs["Color"])
        sky = N.new("ShaderNodeTexSky")
        sky.sky_type = "MULTIPLE_SCATTERING"
        bg2 = N.new("ShaderNodeBackground")
        nt.links.new(sky.outputs["Color"], bg2.inputs["Color"])
        mix = N.new("ShaderNodeMixShader")
        nt.links.new(bg1.outputs["Background"], mix.inputs[1])
        nt.links.new(bg2.outputs["Background"], mix.inputs[2])
        nt.links.new(mix.outputs["Shader"], out.inputs["Surface"])
        self.mp, self.env, self.bg1, self.sky, self.bg2, self.mix = mp, env, bg1, sky, bg2, mix

    def randomise(self, rng):
        if self.hdris and rng.random() < 0.7:
            h = self.hdris[int(rng.integers(len(self.hdris)))]
            if h["file"] not in self.cache:
                if len(self.cache) > 12:
                    old = next(iter(self.cache))
                    bpy.data.images.remove(self.cache.pop(old))
                self.cache[h["file"]] = bpy.data.images.load(str(ASSETS / h["file"]))
            self.env.image = self.cache[h["file"]]
            rot = rng.uniform(0, 2 * math.pi)
            self.mp.inputs["Rotation"].default_value = (0, 0, rot)
            self.bg1.inputs["Strength"].default_value = 1.0
            self.mix.inputs["Fac"].default_value = 0.0
            indoor = h["group"] == "indoor"
            return {"kind": "hdri", "hdri": h["id"], "group": h["group"],
                    "rotation": rot}, indoor
        elev = loguniform(rng, 1.5, 75.0)
        rot = rng.uniform(0, 2 * math.pi)
        s = self.sky
        s.sun_elevation = math.radians(elev)
        s.sun_rotation = rot
        s.sun_disc = True
        s.sun_size = math.radians(0.545)
        s.air_density = rng.uniform(0.5, 2.0)
        s.aerosol_density = rng.uniform(0.2, 4.0)
        s.ozone_density = rng.uniform(0.5, 2.0)
        s.altitude = rng.uniform(0, 1500)
        self.bg2.inputs["Strength"].default_value = 1.0
        self.mix.inputs["Fac"].default_value = 1.0
        return {"kind": "sky", "sun_elevation_deg": elev, "sun_rotation": rot,
                "aerosol": s.aerosol_density}, False


# ----------------------------------------------------------------- room

class Room:
    """A plain box room with ceiling panel lights, for lab and hallway frames
    without needing an indoor environment map."""

    def __init__(self):
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=1.0)
        floor = [f for f in bm.faces if f.normal.z < -0.5]
        bmesh.ops.delete(bm, geom=floor, context="FACES")
        bmesh.ops.reverse_faces(bm, faces=bm.faces)       # normals face inward
        bmesh.ops.translate(bm, vec=(0, 0, 0.5), verts=bm.verts)
        self.wall_mat = new_principled("wall", (0.7, 0.7, 0.68), 0.7)
        nt = self.wall_mat.node_tree
        geo = nt.nodes.new("ShaderNodeNewGeometry")
        self.brick = nt.nodes.new("ShaderNodeTexBrick")
        nt.links.new(geo.outputs["Position"], self.brick.inputs["Vector"])
        self.mix = nt.nodes.new("ShaderNodeMix")
        self.mix.data_type = "RGBA"
        nt.links.new(self.brick.outputs["Color"], self.mix.inputs[7])
        nt.links.new(self.mix.outputs[2], nt.nodes["Principled BSDF"].inputs["Base Color"])
        self.ob = mesh_object("room", bm, self.wall_mat, 0)
        self.lights = []
        for k in range(8):
            ld = bpy.data.lights.new("panel%d" % k, "AREA")
            ld.shape = "RECTANGLE"
            lo = bpy.data.objects.new("panel%d" % k, ld)
            bpy.context.scene.collection.objects.link(lo)
            self.lights.append(lo)
        self.hide(True)

    def hide(self, flag):
        self.ob.hide_render = flag
        for lo in self.lights:
            lo.hide_render = flag

    def randomise(self, rng):
        W, Lg, H = rng.uniform(3, 20), rng.uniform(6, 40), rng.uniform(2.5, 4.5)
        x0 = rng.uniform(-0.4, 0.4) * W
        y0 = rng.uniform(1.0, 3.0)
        self.ob.scale = (W, Lg, H)
        self.ob.location = (x0, Lg / 2 - y0, 0.0)
        c = srgb_to_lin(np.clip(rng.choice([[0.85, 0.85, 0.82], [0.75, 0.73, 0.68],
                                            [0.6, 0.62, 0.65], [0.7, 0.78, 0.85],
                                            [0.9, 0.88, 0.8]]) + rng.normal(0, 0.04, 3), 0, 1))
        self.mix.inputs[6].default_value = (*c, 1)
        self.mix.inputs["Factor"].default_value = rng.uniform(0.0, 1.0) if rng.random() < 0.4 else 0.0
        self.brick.inputs["Color1"].default_value = (*c, 1)
        self.brick.inputs["Color2"].default_value = (*(c * 0.9), 1)
        self.brick.inputs["Mortar"].default_value = (*(c * 0.7), 1)
        self.brick.inputs["Brick Width"].default_value = 0.4
        self.brick.inputs["Row Height"].default_value = 0.2
        self.brick.inputs["Mortar Size"].default_value = 0.01
        set_principled(self.wall_mat, rough=rng.uniform(0.4, 0.9))
        n = int(rng.integers(2, 9))
        kelvin = rng.uniform(3000, 6500)
        tint = (1.0, min(1.0, 0.55 + kelvin / 13000), min(1.0, 0.2 + kelvin / 7000))
        for k, lo in enumerate(self.lights):
            lo.hide_render = k >= n
            lo.data.size = rng.uniform(0.6, 1.2)
            lo.data.size_y = rng.uniform(0.3, 1.2)
            lo.data.energy = rng.uniform(150, 900)
            lo.data.color = tint
            lo.location = (x0 + rng.uniform(-0.45, 0.45) * W,
                           Lg / 2 - y0 + rng.uniform(-0.45, 0.45) * Lg, H - 0.02)
        self.bounds = (x0 - W / 2, x0 + W / 2, -y0, Lg - y0)
        return {"size_m": [W, Lg, H], "lights": n, "kelvin": kelvin,
                "bounds": list(self.bounds)}


# ----------------------------------------------------------------- clutter

CLUTTER_KINDS = ["traffic_cone", "ball", "bucket", "box", "bottle", "bin",
                 "tyre", "blue_dome", "white_bowl", "post"]
CLUTTER_P = np.array([14, 14, 12, 16, 10, 8, 8, 8, 4, 6], dtype=float)
CLUTTER_P /= CLUTTER_P.sum()
BIG_CLUTTER = {"bin", "post", "box", "traffic_cone", "tyre"}


def clutter_object(rng, kind, mats):
    bm = bmesh.new()
    colour = srgb_to_lin(rng.uniform(0.05, 0.95, 3))
    rough = rng.uniform(0.2, 0.9)
    if kind == "traffic_cone":
        h = rng.uniform(0.3, 0.75)
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=h * 0.2,
                              radius2=h * 0.03, depth=h)
        bmesh.ops.translate(bm, vec=(0, 0, h / 2), verts=bm.verts)
        colour = srgb_to_lin([0.95, rng.uniform(0.25, 0.45), 0.05])
    elif kind == "ball":
        r = rng.uniform(0.04, 0.16)
        bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=r)
        bmesh.ops.translate(bm, vec=(0, 0, r), verts=bm.verts)
    elif kind in ("bucket", "bin", "bottle", "post"):
        r, h = {"bucket": (0.15, 0.36), "bin": (0.28, 0.9),
                "bottle": (0.04, 0.25), "post": (0.05, 1.2)}[kind]
        r *= rng.uniform(0.8, 1.2)
        h *= rng.uniform(0.8, 1.2)
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=r * 0.9,
                              radius2=r, depth=h)
        bmesh.ops.translate(bm, vec=(0, 0, h / 2), verts=bm.verts)
        if kind == "bucket" and rng.random() < 0.5:
            colour = srgb_to_lin([0.95, 0.42, 0.05])     # the lab's orange bucket
    elif kind == "box":
        s = rng.uniform(0.1, 0.8, 3)
        bmesh.ops.create_cube(bm, size=1.0)
        bmesh.ops.scale(bm, vec=tuple(s), verts=bm.verts)
        bmesh.ops.translate(bm, vec=(0, 0, s[2] / 2), verts=bm.verts)
        if rng.random() < 0.5:
            colour = srgb_to_lin([0.6, 0.45, 0.28]) * rng.uniform(0.7, 1.2)
    elif kind == "tyre":
        r = rng.uniform(0.2, 0.35)
        bmesh.ops.create_circle(bm, segments=8, radius=0.001)
        bm.free()
        bm = bmesh.new()
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=r,
                              radius2=r, depth=r * 0.6)
        bmesh.ops.translate(bm, vec=(0, 0, r * 0.3), verts=bm.verts)
        colour = srgb_to_lin([0.04, 0.04, 0.045])
    elif kind == "blue_dome":
        # a hard negative: blue and round, but not the capsule
        r = rng.uniform(0.08, 0.3)
        bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=r)
        flat = rng.uniform(0.5, 1.0)
        for v in bm.verts:
            v.co.z = max(v.co.z, 0.0) * flat
        colour = srgb_to_lin([0.1, 0.3, 0.8] + rng.normal(0, 0.05, 3))
    elif kind == "white_bowl":
        r = rng.uniform(0.08, 0.25)
        bmesh.ops.create_cone(bm, cap_ends=True, segments=32, radius1=r * 0.45,
                              radius2=r, depth=r * 0.6)
        bmesh.ops.translate(bm, vec=(0, 0, r * 0.3), verts=bm.verts)
        colour = srgb_to_lin([0.9, 0.9, 0.88])
    m = mats.pop() if mats else bpy.data.materials.new("clutter")
    if not m.use_nodes:
        m.use_nodes = True
    set_principled(m, tuple(np.clip(colour, 0, 1)), rough)
    ob = mesh_object("clutter", bm, m, IDX_CLUTTER)
    return ob


# ----------------------------------------------------------------- lenses

def sample_lens(rng):
    u = rng.random()
    if u < 0.55:
        # the OV5647 M12 90 deg on the rover today: barrel distorted
        W, H = 1296, 972
        hfov = rng.uniform(70, 102)
        a = rng.uniform(0.1, 0.65)
        f = L.focal_for_hfov("mix", W, hfov, a)
        coeffs, err = L.fit_poly(f, a, W, H)
        return {"kind": "poly", "width": W, "height": H, "f": f, "a": a,
                "coeffs": coeffs, "nominal": "mix", "hfov_deg": hfov,
                "fit_err_px": err}
    if u < 0.75:
        W, H = [(1296, 972), (1280, 720), (1920, 1080)][int(rng.integers(3))]
        hfov = rng.uniform(55, 95)
        f = L.focal_for_hfov("pinhole", W, hfov)
        return {"kind": "pinhole", "width": W, "height": H, "f": f,
                "hfov_deg": hfov}
    # a 160 deg class USB fisheye, in case the camera changes
    W, H = [(1296, 972), (1280, 720), (1920, 1080)][int(rng.integers(3))]
    dfov = rng.uniform(130, 175)
    f = math.hypot(W, H) / math.radians(dfov)
    return {"kind": "equidist", "width": W, "height": H, "f": f,
            "dfov_deg": dfov, "hfov_deg": math.degrees(W / f)}


def apply_lens(cam, scene, lm):
    scene.render.resolution_x = lm["width"]
    scene.render.resolution_y = lm["height"]
    cd = cam.data
    cd.sensor_fit = "HORIZONTAL"
    cd.sensor_width = L.SENSOR_WIDTH_MM
    cd.shift_x = cd.shift_y = 0.0
    cd.clip_start = 0.01
    cd.clip_end = 3000.0
    if lm["kind"] == "pinhole":
        cd.type = "PERSP"
        cd.lens_unit = "FOV"
        cd.angle = math.radians(lm["hfov_deg"])
    else:
        # Both fisheye kinds go through Blender's polynomial lens. Its own
        # equidistant mode stretches non-square frames vertically (caught by
        # sim/check_projection.py), and the polynomial wants theta negated.
        if lm["kind"] == "equidist":
            k = [0.0, (lm["width"] / L.SENSOR_WIDTH_MM) / lm["f"], 0.0, 0.0, 0.0]
        else:
            k = lm["coeffs"]
        cd.type = "PANO"
        cd.panorama_type = "FISHEYE_LENS_POLYNOMIAL"
        cd.fisheye_polynomial_k0 = -k[0]
        cd.fisheye_polynomial_k1 = -k[1]
        cd.fisheye_polynomial_k2 = -k[2]
        cd.fisheye_polynomial_k3 = -k[3]
        cd.fisheye_polynomial_k4 = -k[4]
        cd.fisheye_fov = math.pi   # the polynomial alone decides; keep the
                                   # circular cut-off out of the frame


def camera_matrix(h, pitch_deg, roll_deg):
    """World from camera. Blender camera looks down its -Z with +Y up; here it
    starts looking along world +Y, then pitches (+ up) and rolls (+ clockwise
    as seen by the camera)."""
    base = Matrix.Rotation(math.radians(90.0), 4, "X")
    pitch = Matrix.Rotation(math.radians(pitch_deg), 4, "X")
    roll = Matrix.Rotation(math.radians(roll_deg), 4, "Y")
    rot = roll @ pitch @ base
    return Matrix.Translation((0.0, 0.0, h)) @ rot


# ----------------------------------------------------------------- capsule pose

def sample_pose(rng):
    u = rng.random()
    if u < 0.65:
        kind, tilt = "upright", abs(rng.normal(0, 3.0))
    elif u < 0.80:
        kind, tilt = "on_cone_side", rng.uniform(35, 55)
    elif u < 0.90:
        kind, tilt = "inverted", 180.0 - abs(rng.normal(0, 12.0))
    else:
        kind, tilt = "on_rim", rng.uniform(60, 120)
    return kind, tilt


def place_capsule(ob, x, y, tilt_deg, tilt_dir, yaw):
    rot = (Matrix.Rotation(tilt_dir, 4, "Z")
           @ Matrix.Rotation(math.radians(tilt_deg), 4, "Y")
           @ Matrix.Rotation(yaw, 4, "Z"))
    ob.matrix_world = rot
    bpy.context.view_layer.update()
    zmin = min((ob.matrix_world @ v.co).z for v in ob.data.vertices)
    ob.matrix_world = Matrix.Translation((x, y, -zmin)) @ rot
    bpy.context.view_layer.update()
    return [list(r) for r in ob.matrix_world]


# ----------------------------------------------------------------- main

def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--count", type=int, default=10)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--samples", type=int, default=24)
    ap.add_argument("--debug", action="store_true",
                    help="capsule upright dead ahead at 0.6 to 2.1 m, no clutter")
    args = ap.parse_args(argv)

    out = Path(args.out)
    if not out.is_absolute():
        out = REPO / out
    out.mkdir(parents=True, exist_ok=True)
    manifest = load_manifest()

    scene = bpy.context.scene
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    setup_render(scene, args.samples)

    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    scene.collection.objects.link(cam)
    scene.camera = cam
    capsule, cmats = build_capsule()
    ground = Ground(manifest)
    world = World(manifest)
    room = Room()

    rover_bm = bmesh.new()
    bmesh.ops.create_cube(rover_bm, size=1.0)
    rover = mesh_object("rover_nose", rover_bm,
                        new_principled("rover", (0.03, 0.03, 0.035), 0.5),
                        IDX_ROVER)

    clutter, spare_mats = [], []
    done_dir = REPO / "data" / "frames" / "meta"
    for i in range(args.start, args.start + args.count):
        name = "{:06d}".format(i)
        if (done_dir / (name + ".json")).exists() or (
                (out / (name + ".json")).exists() and (out / (name + ".exr")).exists()):
            continue          # finished earlier, or rendered before a stop
        t0 = time.time()
        rng = np.random.default_rng([args.seed, i])
        meta = {"index": i, "seed": args.seed, "version": 1}

        for ob in clutter:
            spare_mats.extend(ob.data.materials)
            me = ob.data
            bpy.data.objects.remove(ob)
            bpy.data.meshes.remove(me)
        clutter = []

        meta["world"], indoor = world.randomise(rng)
        use_room = (not indoor) and rng.random() < 0.3
        room.hide(not use_room)
        meta["room"] = room.randomise(rng) if use_room else None
        indoor = indoor or use_room
        min_size = 2.2 * max(meta["room"]["size_m"][:2]) if use_room else 0.0
        meta["ground"] = ground.randomise(rng, indoor, min_size)

        lm = sample_lens(rng)
        apply_lens(cam, scene, lm)
        h = rng.uniform(0.08, 0.22) if rng.random() < 0.8 else rng.uniform(0.22, 0.6)
        pitch = rng.uniform(-15.0, 5.0)
        roll = float(np.clip(rng.normal(0, 1.5), -5, 5))
        cam.matrix_world = camera_matrix(h, pitch, roll)
        meta["lens"] = lm
        meta["camera"] = {"height_m": h, "pitch_deg": pitch, "roll_deg": roll,
                          "matrix_world": [list(r) for r in cam.matrix_world]}
        half = math.radians(min(lm["hfov_deg"], 170.0)) / 2.0

        # the rover's own front edge, sometimes in the bottom of the frame
        if rng.random() < 0.3:
            rover.hide_render = False
            rover.scale = (rng.uniform(0.15, 0.25), rng.uniform(0.03, 0.12), max(h - 0.03, 0.03))
            rover.location = (0.0, rover.scale[1] / 2 - 0.02, rover.scale[2] / 2)
        else:
            rover.hide_render = True
        meta["rover_nose_visible"] = not rover.hide_render

        bounds = room.bounds if use_room else None

        def inside(x, y, margin):
            if bounds is None:
                return True
            x0, x1, y0, y1 = bounds
            return x0 + margin < x < x1 - margin and y0 + margin < y < y1 - margin

        present = rng.random() < 0.88
        cap = {"present": present}
        if present:
            for _try in range(40):
                u = rng.random()
                if args.debug:
                    rho = 0.6 + 0.5 * (i % 4)
                elif u < 0.25:
                    rho = rng.uniform(0.25, 1.5)
                elif u < 0.70:
                    rho = loguniform(rng, 1.2, 8.0)
                else:
                    rho = loguniform(rng, 6.0, 25.0)
                b = 0.0 if args.debug else rng.uniform(-1, 1) * min(half + math.radians(4), math.radians(85))
                x, y = rho * math.sin(b), rho * math.cos(b)
                if inside(x, y, 0.3):
                    break
            kind, tilt = ("upright", 0.0) if args.debug else sample_pose(rng)
            tdir = rng.uniform(0, 2 * math.pi)
            yaw = rng.uniform(0, 2 * math.pi)
            mw = place_capsule(capsule, x, y, tilt, tdir, yaw)
            (sc, sr, ss), (bc, br, bs), scheme = capsule_look(rng)
            set_speckled(cmats["shield"], tuple(sc), sr, ss)
            set_speckled(cmats["shell"], tuple(bc), br, bs)
            capsule.hide_render = False
            for c in capsule.children:
                c.hide_render = False
            cap.update({"range_m": rho, "bearing_deg": math.degrees(b),
                        "pose": kind, "tilt_deg": tilt, "tilt_dir": tdir,
                        "yaw": yaw, "matrix_world": mw, "colours": scheme,
                        "x": x, "y": y})
        else:
            capsule.hide_render = True
            for c in capsule.children:
                c.hide_render = True
        meta["capsule"] = cap

        n_clutter = 0 if args.debug else int(rng.choice([0, 1, 2, 3, 4, 6, 8], p=[.2, .15, .15, .15, .15, .1, .1]))
        placed = []
        for _ in range(n_clutter):
            kind = str(rng.choice(CLUTTER_KINDS, p=CLUTTER_P))
            ok = False
            for _try in range(20):
                near = 1.0 if kind in BIG_CLUTTER else 0.4
                rho = loguniform(rng, near, 30.0)
                b = rng.uniform(-1, 1) * min(half + math.radians(10), math.radians(88))
                x, y = rho * math.sin(b), rho * math.cos(b)
                if not inside(x, y, 0.4):
                    continue
                if present:
                    if math.hypot(x - cap["x"], y - cap["y"]) < 0.5:
                        continue
                    # in front of the capsule and on its line of sight: this
                    # hides it, which should happen now and then, not often
                    if rho < cap["range_m"] and abs(b - math.radians(cap["bearing_deg"])) < 0.6 / max(rho, 0.5):
                        if rng.random() < 0.85:
                            continue
                ok = True
                break
            if not ok:
                continue
            ob = clutter_object(rng, kind, spare_mats)
            ob.location = (x, y, 0.0)
            ob.rotation_euler = (0, 0, rng.uniform(0, 2 * math.pi))
            clutter.append(ob)
            placed.append({"kind": kind, "x": x, "y": y})
        meta["clutter"] = placed

        scene.render.filepath = str(out / "{:06d}.exr".format(i))
        bpy.ops.render.render(write_still=True)
        meta["render_s"] = round(time.time() - t0, 2)
        (out / "{:06d}.json".format(i)).write_text(json.dumps(meta))
        print("RENDERED {} {:.1f}s lens={} world={} ground={} capsule={}".format(
            i, meta["render_s"], lm["kind"], meta["world"].get("hdri", "sky"),
            meta["ground"]["texture"],
            "{:.1f}m {}".format(cap["range_m"], cap["pose"]) if present else "none"),
            flush=True)


if __name__ == "__main__":
    main()
