#!/usr/bin/env python3
"""One-piece AD5X camera housing for the stock camera position (front-right post).

Writes stl/08_corner_housing.stl and stl/09_corner_cover.stl, both in print position.
Needs numpy and manifold3d (`pip install numpy manifold3d`); generate_mount.py does not.

It is the camera shell from generate_mount.py with a bracket fused to one side wall. The bracket
screws to the inside of the post's front face through the stock camera's plain hole.

World frame, in mm: X right, Y back into the printer, Z up. The origin is the centre of that
hole on the inner surface of the front face. The post is a channel that opens towards the bed.
"""
import math
import struct
from pathlib import Path

import manifold3d as mf
import numpy as np

import generate_mount as gm

# Aim and position
YAW = 48.0                    # degrees round from straight back towards the bed
PITCH = 15.0                  # degrees down
LENS = (-4.0, 20.0, 13.0)     # front of the lens

# Fixing, corrected after a test fit on the printer
PILOT = 3.1                   # hole for a 3.5 mm thread that cuts its own way in
SCREW_DEPTH = 5.25            # blind: stops 1.2 mm short of the camera cavity
PEG = (4.0, 20.0)             # X, Z of the peg that sits in the post's angled slot

M = mf.Manifold


def box(x0, x1, y0, y1, z0, z1):
    return M.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def norm(v):
    return v / np.linalg.norm(v)


def to_manifold(tris):
    ids, verts, faces = {}, [], []
    for tri in tris:
        face = []
        for p in tri:
            k = tuple(round(c, 6) for c in p)
            if k not in ids:
                ids[k] = len(verts)
                verts.append(k)
            face.append(ids[k])
        faces.append(face)
    m = M(mf.Mesh(vert_properties=np.array(verts, np.float32), tri_verts=np.array(faces, np.uint32)))
    assert m.status() == mf.Error.NoError, m.status()
    return m


def union_shells(mesh):
    """Split a gm.Mesh into its connected closed shells and union them."""
    parent = {}

    def find(a):
        while parent.setdefault(a, a) != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def key(p):
        return tuple(round(c, 5) for c in p)

    for tri in mesh.tris:
        a, b, c = map(key, tri)
        parent[find(a)] = find(b)
        parent[find(b)] = find(c)
    groups = {}
    for tri in mesh.tris:
        groups.setdefault(find(key(tri[0])), []).append(tri)
    out = M()
    for tris in groups.values():
        out += to_manifold(tris)
    return out


def shell_axes():
    """Shell axes in the world: X across, Y towards the USB end (down), Z towards the cover."""
    a, b = math.radians(YAW), math.radians(PITCH)
    view = np.array([-math.sin(a) * math.cos(b), math.cos(a) * math.cos(b), -math.sin(b)])
    down = np.array([0, 0, -1.0])
    y = norm(down - down.dot(view) * view)
    return np.stack([np.cross(y, -view), y, -view], axis=1)


R = shell_axes()
O = np.array(LENS) - R @ np.array([0, 6.2, 0])      # the lens is at (0, 6.2, 0) in the shell


def place(m):
    return m.transform(np.column_stack([R, O]).tolist())


def to_print(m):
    return m.transform(np.column_stack([R.T, -R.T @ O]).tolist())


def build_housing():
    """The housing in the world frame."""
    shell = union_shells(gm.build_camera_shell())
    for x0, x1, y0, y1 in ((-7.6, -5.3, 0, 30), (5.3, 7.6, 0, 30), (-7.6, 7.6, 0, 1.8)):
        shell += box(x0, x1, y0, y1, 1.2, 2.0)      # fuse the front plate to the walls
    shell = place(shell)

    # bracket: hull from the side wall nearest the post face to a flat patch on that face
    side = -1 if R[1, 0] > 0 else 1
    inner, outer = side * 6.4, side * 7.6
    wall = [O + R @ np.array([x, y, z]) for x in (inner, outer) for y in (0.0, 30.0) for z in (0.0, 10.4)]
    patch = [(x, 0.0, z) for x in (-5.2, 8.0) for z in (-6.0, 23.6)]
    arm = M.hull_points([[float(c) for c in p] for p in wall + patch])
    arm ^= box(-5.2, 60, 0, 60, -60, 60)                                          # clear of the front lip
    arm ^= place(box(min(inner, side * 80), max(inner, side * 80), 0, 30, 0, 60))  # out of the cavity

    screw = M.cylinder(SCREW_DEPTH + 1, PILOT / 2, PILOT / 2, 40).rotate([-90, 0, 0]).translate([0, -1, 0])
    peg = M.cylinder(1.7, 1.3, 1.1, 24).rotate([90, 0, 0]).translate([PEG[0], 0.5, PEG[1]])
    return shell + (arm - screw) + peg


def build_cover():
    """The sliding lid and cable tail of 02_lid_ball without the ball, with end detents."""
    t, length, d = 1.95, 28.0, gm.LID_FIT

    def profile(bump=0.0):
        half = [(5.3 - d, 0.0), (6.1 - d + bump, 0.8), (6.1 - d + bump, 1.2), (5.3 - d + (2.0 - t), t)]
        return [(-half[0][0], 0.0)] + half + [(-x, z) for x, z in reversed(half[1:])]

    stations = [(0.0, 0.0), (length - 1.5, 0.0), (length - 1.2, 0.22),
                (length - 0.5, 0.22), (length - 0.2, 0.0), (length, 0.0)]
    plate = M()
    for (y0, b0), (y1, b1) in zip(stations, stations[1:]):      # the profile is convex, so hulls are exact
        plate += M.hull_points([[x, y, z] for y, b in ((y0, b0), (y1, b1)) for x, z in profile(b)])
    right = [(4.0, 0), (4.0, 3.5), (2.7, 4.5), (2.7, 8.5), (4.0, 9.5), (4.0, 12.0)]
    outline = [(x, length + y) for x, y in right] + [(-x, length + y) for x, y in reversed(right)]
    tail = gm.Mesh()
    gm.extrude_polygon_z(tail, outline, 0.0, t)
    return plate + to_manifold(tail.tris)


def post():
    """The post around the camera, partly estimated from photos. Used only for the clash check."""
    p = box(-6, 28.2, -1.2, 0, -60, 60) + box(27, 28.2, -1.2, 36.2, -60, 60) + box(-6, 28.2, 35, 36.2, -60, 60)
    p += box(-7.2, -6, -1.2, 4, -6, 60) + box(-7.2, -6, -1.2, 4, -60, -32) + box(-7.2, -6, 31, 36.2, -14, 60)
    return p - box(-2.6, 2.6, -3, 1, -1.6, 1.6).rotate([0, -13, 0]).translate([PEG[0], 0, PEG[1]])


def write_stl(path, m):
    mesh = m.to_mesh()
    verts, tris = np.asarray(mesh.vert_properties)[:, :3].astype(float), np.asarray(mesh.tri_verts)
    with open(path, "wb") as f:
        f.write(path.stem.encode().ljust(80))
        f.write(struct.pack("<I", len(tris)))
        for q in verts[tris]:
            n = np.cross(q[1] - q[0], q[2] - q[0])
            f.write(struct.pack("<12fH", *(n / (np.linalg.norm(n) + 1e-12)), *q.ravel(), 0))
    size = verts.max(0) - verts.min(0)
    print(f"{path.name}: {size[0]:.1f} x {size[1]:.1f} x {size[2]:.1f} mm, {m.volume():.0f} mm3")


def main():
    housing, cover = build_housing(), build_cover()
    fitted = place(cover.translate([0, 1.9, 8.42]))
    for name, m in (("housing", housing), ("cover", cover)):
        assert m.status() == mf.Error.NoError and len(m.decompose()) == 1, f"{name} is not one solid"
    assert (housing ^ post()).volume() < 0.01 and (fitted ^ post()).volume() < 0.01, "clashes with the post"
    assert (housing ^ fitted).volume() < 0.5, "the cover does not fit the housing"
    cavity = place(box(-5.3, 5.3, 1.8, 30, 1.6, 8.4) + box(-6.1, 6.1, 1.8, 30, 8.4, 10.4))
    guard = M.cylinder(SCREW_DEPTH + 1.2, PILOT / 2 + .2, PILOT / 2 + .2, 32).rotate([-90, 0, 0])
    assert (guard ^ cavity).volume() < 1e-6, "the screw hole is too close to the camera"
    out = Path(__file__).resolve().parent / "stl"
    write_stl(out / "08_corner_housing.stl", to_print(housing))
    write_stl(out / "09_corner_cover.stl", cover)


if __name__ == "__main__":
    main()
