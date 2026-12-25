"""Step 2 of the skin (runs inside Blender 5.2): one smooth closed surface around the volumes of skin_prims.json.
The volumes are meshed, fused by a voxel remesh (a union of volumes), smoothed (Laplacian, volume preserving) so the
joins become soft creases, cut at the forearm, decimated and triangulated. Writes the mesh (world coordinates of the
rest pose, metres) to build/skin_mesh.json and an optional preview image.

Usage:
  "C:/Program Files/Blender Foundation/Blender 5.2/blender.exe" -b --factory-startup --python-exit-code 1 \
     -P tools/skin_blender.py -- --prims <abs>/build/skin_prims.json --out <abs>/build/skin_mesh.json \
     [--voxel 0.0007] [--faces 30000] [--preview <abs>/build/skin_preview.png]
"""
import argparse, json, math, sys

import bmesh
import bpy
from mathutils import Matrix, Vector

ap = argparse.ArgumentParser()
ap.add_argument("--prims", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--voxel", type=float, default=0.0007); ap.add_argument("--faces", type=int, default=30000)
ap.add_argument("--smooth", type=int, default=12); ap.add_argument("--preview", default="")
ap.add_argument("--mesh", default="", help="surface from tools/skin_surface.py: only decimate it and render previews")
args = ap.parse_args(sys.argv[sys.argv.index("--") + 1:])
P = json.load(open(args.prims))

bpy.ops.wm.read_factory_settings(use_empty=True)
bm = bmesh.new()
if args.mesh:
    M = json.load(open(args.mesh)); vv = M["verts"]; ff = M["faces"]
    me = bpy.data.meshes.new("skin")
    me.from_pydata([vv[i:i + 3] for i in range(0, len(vv), 3)], [], [ff[i:i + 3] for i in range(0, len(ff), 3)])
    P["prims"] = []
    bm.from_mesh(me)                                  # merge coincident vertices, consistent outward normals
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
    bmesh.ops.dissolve_degenerate(bm, edges=bm.edges[:], dist=1e-7)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces[:])
    bm.to_mesh(me); bm.clear()


def add_sphere(M):
    r = bmesh.ops.create_uvsphere(bm, u_segments=28, v_segments=18, radius=1.0)
    bmesh.ops.transform(bm, matrix=M, verts=r["verts"])


for pr in P["prims"]:
    if pr["type"] == "ellipsoid":
        R = Matrix([pr["R"][0:3], pr["R"][3:6], pr["R"][6:9]]); c = Vector(pr["c"]); s = pr["radii"]
        M = Matrix.Translation(c) @ R.to_4x4() @ Matrix.Diagonal((s[0], s[1], s[2], 1.0))
        add_sphere(M)
    else:
        p0, p1, r = Vector(pr["p0"]), Vector(pr["p1"]), pr["r"]
        axis = p1 - p0; L = axis.length
        q = Vector((0, 0, 1)).rotation_difference(axis.normalized())
        cyl = bmesh.ops.create_cone(bm, cap_ends=True, segments=28, radius1=r, radius2=r, depth=L)
        bmesh.ops.transform(bm, matrix=Matrix.Translation((p0 + p1) / 2) @ q.to_matrix().to_4x4(), verts=cyl["verts"])
        for p in (p0, p1):
            add_sphere(Matrix.Translation(p) @ Matrix.Diagonal((r, r, r, 1.0)))
if not args.mesh:
    me = bpy.data.meshes.new("skin"); bm.to_mesh(me)
bm.free()
ob = bpy.data.objects.new("skin", me); bpy.context.scene.collection.objects.link(ob)
bpy.context.view_layer.objects.active = ob; ob.select_set(True)


def apply(mod):
    with bpy.context.temp_override(object=ob, active_object=ob, selected_objects=[ob], selected_editable_objects=[ob]):
        bpy.ops.object.modifier_apply(modifier=mod.name)


if not args.mesh:                                 # first attempt: voxel union of the volumes (creases at the joins)
    rm = ob.modifiers.new("remesh", "REMESH"); rm.mode = "VOXEL"; rm.voxel_size = args.voxel; rm.adaptivity = 0.0
    apply(rm)
    ls = ob.modifiers.new("smooth", "LAPLACIANSMOOTH"); ls.iterations = args.smooth; ls.lambda_factor = 0.6
    ls.use_volume_preserve = True; ls.use_normalized = True
    apply(ls)
    bm = bmesh.new(); bm.from_mesh(me)                 # open the forearm at the cut plane
    bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(P["cut_x"], 0, 0), plane_no=(1, 0, 0), clear_inner=True)
    bm.to_mesh(me); bm.free()
n0 = len(me.polygons)
dc = ob.modifiers.new("decimate", "DECIMATE"); dc.decimate_type = "COLLAPSE"; dc.ratio = min(1.0, args.faces / max(1, n0)); dc.use_collapse_triangulate = True
apply(dc)
tri = ob.modifiers.new("tri", "TRIANGULATE"); apply(tri)
if not args.mesh:
    ls2 = ob.modifiers.new("smooth2", "LAPLACIANSMOOTH"); ls2.iterations = 3; ls2.lambda_factor = 0.4; ls2.use_volume_preserve = True; apply(ls2)
me.shade_smooth()
me = ob.data
verts = [round(c, 6) for v in me.vertices for c in v.co]
faces = [i for p in me.polygons for i in p.vertices]
json.dump(dict(verts=verts, faces=faces), open(args.out, "w"))
bb = [min(v.co[k] for v in me.vertices) for k in range(3)] + [max(v.co[k] for v in me.vertices) for k in range(3)]

if args.preview:
    sc = bpy.context.scene
    mat = bpy.data.materials.new("skin"); mat.diffuse_color = (0.85, 0.62, 0.52, 1); me.materials.append(mat)
    cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); sc.collection.objects.link(cam); sc.camera = cam
    target = Vector(((bb[0] + bb[3]) / 2 + 0.06, (bb[1] + bb[4]) / 2, (bb[2] + bb[5]) / 2))
    shots = []
    for k, loc in enumerate([(0.25, -0.30, 0.20), (0.15, 0.05, -0.30), (0.05, 0.30, 0.15)]):
        cam.location = target + Vector(loc); cam.rotation_euler = (target - cam.location).to_track_quat("-Z", "Y").to_euler()
        cam.data.lens = 40
        sc.render.engine = "BLENDER_WORKBENCH"; sc.display.shading.light = "STUDIO"; sc.display.shading.color_type = "MATERIAL"
        sc.render.resolution_x, sc.render.resolution_y = 900, 600
        sc.render.image_settings.media_type = "IMAGE"; sc.render.image_settings.file_format = "PNG"
        path = args.preview.replace(".png", f"_{k}.png"); sc.render.filepath = path
        bpy.ops.render.render(write_still=True); shots.append(path)
print("RESULT_JSON " + json.dumps(dict(verts=len(me.vertices), faces=len(me.polygons), before_decimate=n0, bbox_mm=[round(v * 1000) for v in bb])), flush=True)
