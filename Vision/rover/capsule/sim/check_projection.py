"""Prove the ground truth projection matches what Blender renders.

Places small glowing markers at known directions, renders them through each
lens kind the generator uses, finds each marker's centroid in the image, and
compares it with capsule_range.lens. If these disagree, every label and every
range error in the evaluation would be wrong, so this runs before anything else.

    blender -b --factory-startup -P sim/check_projection.py
"""

import math
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Vector

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "sim"))

from capsule_range import lens as L  # noqa: E402
import render as R                    # noqa: E402

COLOURS = [(1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (0, 1, 1), (1, 0, 1)]


def main():
    scene = bpy.context.scene
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    R.setup_render(scene, 16)
    scene.cycles.use_denoising = False
    scene.cycles.use_adaptive_sampling = False
    if hasattr(scene.render.image_settings, "media_type"):
        scene.render.image_settings.media_type = "IMAGE"
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_depth = "8"
    scene.render.filter_size = 0.01
    w = bpy.data.worlds.new("black")
    w.use_nodes = True
    w.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.0
    scene.world = w

    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
    scene.collection.objects.link(cam)
    scene.camera = cam

    markers = []
    for k, col in enumerate(COLOURS):
        m = bpy.data.materials.new("m%d" % k)
        m.use_nodes = True
        nt = m.node_tree
        for n in list(nt.nodes):
            if n.type != "OUTPUT_MATERIAL":
                nt.nodes.remove(n)
        em = nt.nodes.new("ShaderNodeEmission")
        em.inputs["Color"].default_value = (*col, 1)
        em.inputs["Strength"].default_value = 20.0
        nt.links.new(em.outputs[0], nt.nodes["Material Output"].inputs["Surface"])
        me = bpy.data.meshes.new("s")
        import bmesh
        bm = bmesh.new()
        bmesh.ops.create_uvsphere(bm, u_segments=16, v_segments=8, radius=0.012)
        bm.to_mesh(me)
        bm.free()
        ob = bpy.data.objects.new("mk%d" % k, me)
        me.materials.append(m)
        scene.collection.objects.link(ob)
        markers.append(ob)

    cases = [
        {"kind": "pinhole", "width": 1296, "height": 972,
         "f": L.focal_for_hfov("pinhole", 1296, 80), "hfov_deg": 80},
        {"kind": "equidist", "width": 1280, "height": 720,
         "f": math.hypot(1280, 720) / math.radians(160), "hfov_deg": 0},
    ]
    f = L.focal_for_hfov("mix", 1296, 95, 0.5)
    coeffs, err = L.fit_poly(f, 0.5, 1296, 972)
    print("CHECK poly fit error vs nominal curve: {:.3f} px".format(err))
    cases.append({"kind": "poly", "width": 1296, "height": 972, "f": f, "a": 0.5,
                  "coeffs": coeffs, "hfov_deg": 95})

    worst_all = 0.0
    for case in cases:
        R.apply_lens(cam, scene, case)
        M = R.camera_matrix(0.15, -8.0, 3.0)
        cam.matrix_world = M
        lens = L.Lens.from_meta(case)
        # directions in the OpenCV camera frame, spread over the frame
        W, H = case["width"], case["height"]
        targets = [(W * 0.5, H * 0.5), (W * 0.9, H * 0.5), (W * 0.15, H * 0.3),
                   (W * 0.7, H * 0.85), (W * 0.3, H * 0.75), (W * 0.93, H * 0.1)]
        rays = lens.pixel_to_ray(np.array(targets) + 0.0)
        for ob, ray in zip(markers, rays):
            d_bl = Vector((ray[0], -ray[1], -ray[2])) * 2.5
            ob.location = M @ d_bl
        bpy.context.view_layer.update()
        path = "/tmp/claude_check_{}.png".format(case["kind"])
        scene.render.filepath = path
        bpy.ops.render.render(write_still=True)
        img = bpy.data.images.load(path)
        px = np.array(img.pixels[:]).reshape(H, W, 4)[::-1]    # top row first
        bpy.data.images.remove(img)

        # re-project the markers' actual centres through the lens model
        expect = []
        Minv = M.inverted()
        for ob in markers:
            p = Minv @ ob.location
            expect.append((p.x, -p.y, -p.z))
        expect = lens.ray_to_pixel(np.array(expect))

        worst = 0.0
        for k, col in enumerate(COLOURS):
            c = np.array(col, dtype=float)
            on = np.all((px[..., :3] > 0.5) == (c > 0.5), axis=-1) & (px[..., :3].max(-1) > 0.5)
            ys, xs = np.nonzero(on)
            if len(xs) == 0:
                print("CHECK {} marker {} NOT FOUND (expected {})".format(case["kind"], k, expect[k]))
                worst = 1e9
                continue
            got = np.array([xs.mean() + 0.5, ys.mean() + 0.5])
            e = float(np.hypot(*(got - expect[k])))
            worst = max(worst, e)
            print("CHECK {:<8} marker {} expected ({:7.1f},{:7.1f}) got ({:7.1f},{:7.1f}) err {:.2f}px".format(
                case["kind"], k, expect[k][0], expect[k][1], got[0], got[1], e))
        print("CHECK {} worst {:.2f}px".format(case["kind"], worst))
        worst_all = max(worst_all, worst)
    print("CHECK RESULT", "PASS" if worst_all < 1.0 else "FAIL", round(worst_all, 3))


if __name__ == "__main__":
    main()
