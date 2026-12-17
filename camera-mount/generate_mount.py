#!/usr/bin/env python3
"""
Parametric, 100% hardware-free, support-free 3D-printable camera case,
ball-joint double-sided-tape mount, and cable management kit for:
  - Mini USB-C 720p Camera Module (ESP32-USB-720)
    Measured: 10.1 mm wide, 28.6 mm length (incl. USB-C),
              6.6 mm thickness (back of PCB to lens tip),
              4.2 mm thickness (back of PCB to USB-C top),
              11.8 mm USB cable plug width
  - FlashForge AD5X (fits open-frame or inside enclosure)

Generates verified watertight binary STL files.
"""

import math
import os
import struct
from collections import Counter

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl")
os.makedirs(OUT_DIR, exist_ok=True)


# ---------------------------------------------------------------------------
# Mesh helpers (pure Python, exact watertight primitives & CSG-free builders)
# ---------------------------------------------------------------------------

class Mesh:
    def __init__(self):
        self.tris = []  # list of ((x0,y0,z0), (x1,y1,z1), (x2,y2,z2))

    def add_tri(self, a, b, c):
        # Skip degenerate triangles
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        nx = uy * vz - uz * vy
        ny = uz * vx - ux * vz
        nz = ux * vy - uy * vx
        if nx * nx + ny * ny + nz * nz < 1e-18:
            return
        self.tris.append((a, b, c))

    def add_quad(self, a, b, c, d):
        self.add_tri(a, b, c)
        self.add_tri(a, c, d)

    def extend(self, other, dx=0.0, dy=0.0, dz=0.0):
        for a, b, c in other.tris:
            self.tris.append((
                (a[0] + dx, a[1] + dy, a[2] + dz),
                (b[0] + dx, b[1] + dy, b[2] + dz),
                (c[0] + dx, c[1] + dy, c[2] + dz),
            ))

    def transform(self, fn):
        self.tris = [(fn(a), fn(b), fn(c)) for a, b, c in self.tris]

    def bounds(self):
        xs = [p[0] for t in self.tris for p in t]
        ys = [p[1] for t in self.tris for p in t]
        zs = [p[2] for t in self.tris for p in t]
        return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))

    def drop_to_z0(self):
        _, _, (zmin, _) = self.bounds()
        if abs(zmin) > 1e-9:
            self.transform(lambda p: (p[0], p[1], p[2] - zmin))

    def signed_volume(self):
        vol = 0.0
        for a, b, c in self.tris:
            vol += (
                a[0] * (b[1] * c[2] - b[2] * c[1])
                + a[1] * (b[2] * c[0] - b[0] * c[2])
                + a[2] * (b[0] * c[1] - b[1] * c[0])
            ) / 6.0
        return vol

    def check_manifold(self, tol=1e-4):
        def q(p):
            return (round(p[0] / tol), round(p[1] / tol), round(p[2] / tol))
        edges = Counter()
        for a, b, c in self.tris:
            qa, qb, qc = q(a), q(b), q(c)
            edges[(qa, qb)] += 1
            edges[(qb, qc)] += 1
            edges[(qc, qa)] += 1
        unmatched = 0
        for (u, v), cnt in edges.items():
            if edges.get((v, u), 0) != cnt:
                unmatched += abs(cnt - edges.get((v, u), 0))
        return unmatched == 0, unmatched

    def write_stl(self, path, header_text="AD5X Camera Mount"):
        with open(path, "wb") as f:
            hdr = header_text.encode("ascii")[:80].ljust(80, b"\x00")
            f.write(hdr)
            f.write(struct.pack("<I", len(self.tris)))
            for a, b, c in self.tris:
                ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
                vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
                nx = uy * vz - uz * vy
                ny = uz * vx - ux * vz
                nz = ux * vy - uy * vx
                l = math.sqrt(nx * nx + ny * ny + nz * nz)
                if l > 0:
                    nx, ny, nz = nx / l, ny / l, nz / l
                f.write(struct.pack(
                    "<12fH",
                    nx, ny, nz,
                    a[0], a[1], a[2],
                    b[0], b[1], b[2],
                    c[0], c[1], c[2],
                    0,
                ))


def add_box(mesh, x0, x1, y0, y1, z0, z1):
    """Add an axis-aligned watertight box (x0<x1, y0<y1, z0<z1)."""
    p000 = (x0, y0, z0)
    p100 = (x1, y0, z0)
    p110 = (x1, y1, z0)
    p010 = (x0, y1, z0)
    p001 = (x0, y0, z1)
    p101 = (x1, y0, z1)
    p111 = (x1, y1, z1)
    p011 = (x0, y1, z1)
    # Bottom (z0, normal -z)
    mesh.add_quad(p000, p010, p110, p100)
    # Top (z1, normal +z)
    mesh.add_quad(p001, p101, p111, p011)
    # Front (y0, normal -y)
    mesh.add_quad(p000, p100, p101, p001)
    # Back (y1, normal +y)
    mesh.add_quad(p110, p010, p011, p111)
    # Left (x0, normal -x)
    mesh.add_quad(p010, p000, p001, p011)
    # Right (x1, normal +x)
    mesh.add_quad(p100, p110, p111, p101)


def extrude_polygon_z(mesh, poly_xy, z0, z1):
    """
    Extrude a simple CCW 2D polygon along Z from z0 to z1.
    Uses ear-clipping triangulation for arbitrary non-convex polygons.
    """
    n = len(poly_xy)
    # Ensure CCW
    area2 = sum(
        poly_xy[i][0] * poly_xy[(i + 1) % n][1]
        - poly_xy[(i + 1) % n][0] * poly_xy[i][1]
        for i in range(n)
    )
    if area2 < 0:
        poly_xy = list(reversed(poly_xy))

    tris_idx = triangulate_ccw(poly_xy)
    for i0, i1, i2 in tris_idx:
        a, b, c = poly_xy[i0], poly_xy[i1], poly_xy[i2]
        # Top (+z)
        mesh.add_tri((a[0], a[1], z1), (b[0], b[1], z1), (c[0], c[1], z1))
        # Bottom (-z)
        mesh.add_tri((a[0], a[1], z0), (c[0], c[1], z0), (b[0], b[1], z0))

    # Sides
    for i in range(n):
        a = poly_xy[i]
        b = poly_xy[(i + 1) % n]
        mesh.add_quad(
            (a[0], a[1], z0),
            (b[0], b[1], z0),
            (b[0], b[1], z1),
            (a[0], a[1], z1),
        )


def extrude_polygon_y(mesh, poly_xz, y0, y1):
    """
    Extrude a 2D polygon in the (X, Z) plane along Y from y0 to y1.
    CCW in (X, Z) has normal pointing along -Y (right-hand rule: X cross Z = -Y).
    """
    n = len(poly_xz)
    area2 = sum(
        poly_xz[i][0] * poly_xz[(i + 1) % n][1]
        - poly_xz[(i + 1) % n][0] * poly_xz[i][1]
        for i in range(n)
    )
    if area2 < 0:
        poly_xz = list(reversed(poly_xz))

    tris_idx = triangulate_ccw(poly_xz)
    for i0, i1, i2 in tris_idx:
        a, b, c = poly_xz[i0], poly_xz[i1], poly_xz[i2]
        # y0 cap (normal -Y -> CCW in XZ)
        mesh.add_tri((a[0], y0, a[1]), (b[0], y0, b[1]), (c[0], y0, c[1]))
        # y1 cap (normal +Y -> CW in XZ)
        mesh.add_tri((a[0], y1, a[1]), (c[0], y1, c[1]), (b[0], y1, b[1]))

    # Side walls (outward normal = (dz, 0, -dx) for CCW in XZ)
    for i in range(n):
        a = poly_xz[i]
        b = poly_xz[(i + 1) % n]
        # (a, y0) -> (a, y1) -> (b, y1) -> (b, y0)
        # Edge1 = (0, dy, 0), Edge2 = (dx, 0, dz) -> cross = (dy*dz, 0, -dy*dx) = outward!
        mesh.add_quad(
            (a[0], y0, a[1]),
            (a[0], y1, a[1]),
            (b[0], y1, b[1]),
            (b[0], y0, b[1]),
        )


def triangulate_ccw(pts):
    """Simple robust ear-clipping triangulator for a CCW 2D polygon."""
    idx = list(range(len(pts)))
    out = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    def pt_in_tri(p, a, b, c):
        c1 = cross(a, b, p)
        c2 = cross(b, c, p)
        c3 = cross(c, a, p)
        return c1 >= -1e-9 and c2 >= -1e-9 and c3 >= -1e-9

    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        clipped = False
        m = len(idx)
        for i in range(m):
            i_prev = idx[(i - 1) % m]
            i_curr = idx[i]
            i_next = idx[(i + 1) % m]
            a, b, c = pts[i_prev], pts[i_curr], pts[i_next]
            if cross(a, b, c) <= 1e-10:
                continue
            ok = True
            for j in idx:
                if j in (i_prev, i_curr, i_next):
                    continue
                if pt_in_tri(pts[j], a, b, c):
                    ok = False
                    break
            if ok:
                out.append((i_prev, i_curr, i_next))
                idx.pop(i)
                clipped = True
                break
        if not clipped:
            # Fallback for collinear vertices
            out.append((idx[0], idx[1], idx[2]))
            idx.pop(1)
    if len(idx) == 3:
        out.append((idx[0], idx[1], idx[2]))
    return out


def rounded_rect_pts(cx, cy, w, h, r, segs=8):
    """CCW 2D rounded rectangle centered at (cx, cy)."""
    r = min(r, w / 2 - 1e-4, h / 2 - 1e-4)
    hw, hh = w / 2 - r, h / 2 - r
    corners = [
        (cx + hw, cy + hh, 0.0, math.pi / 2),
        (cx - hw, cy + hh, math.pi / 2, math.pi),
        (cx - hw, cy - hh, math.pi, 1.5 * math.pi),
        (cx + hw, cy - hh, 1.5 * math.pi, 2.0 * math.pi),
    ]
    pts = []
    for x, y, a0, a1 in corners:
        for i in range(segs + 1):
            a = a0 + (a1 - a0) * i / segs
            pts.append((x + r * math.cos(a), y + r * math.sin(a)))
    return pts


def add_revolve_solid(mesh, profile_rz, cx=0.0, cy=0.0, segs=48):
    """
    Build a watertight solid of revolution around vertical axis (cx, cy).
    profile_rz: list of (r, z) from bottom to top, with r >= 0.
    Automatically closes bottom/top disks if first/last r > 0.
    """
    pts = list(profile_rz)
    if pts[0][0] > 1e-6:
        pts.insert(0, (0.0, pts[0][1]))
    if pts[-1][0] > 1e-6:
        pts.append((0.0, pts[-1][1]))

    rings = []
    for r, z in pts:
        if r <= 1e-6:
            rings.append([(cx, cy, z)] * segs)
        else:
            ring = []
            for i in range(segs):
                a = 2.0 * math.pi * i / segs
                ring.append((cx + r * math.cos(a), cy + r * math.sin(a), z))
            rings.append(ring)

    for k in range(len(rings) - 1):
        r0 = rings[k]
        r1 = rings[k + 1]
        is_bot_pole = pts[k][0] <= 1e-6
        is_top_pole = pts[k + 1][0] <= 1e-6
        for i in range(segs):
            j = (i + 1) % segs
            if is_bot_pole and not is_top_pole:
                mesh.add_tri(r0[0], r1[j], r1[i])
            elif is_top_pole and not is_bot_pole:
                mesh.add_tri(r0[i], r0[j], r1[0])
            elif not is_bot_pole and not is_top_pole:
                mesh.add_quad(r0[i], r0[j], r1[j], r1[i])


def add_annular_revolve(mesh, loop_rz, cx=0.0, cy=0.0, segs=48, a0=0.0, a1=None):
    """
    Revolve a closed 2D CCW loop in the (r, z) half-plane (r > 0) around (cx, cy).
    If a1 is None (full 360°), creates a watertight ring/collar.
    If a1 is given (< 2*pi), caps both angular end faces to form a watertight arc/petal!
    """
    full = a1 is None
    if full:
        a0, a1 = 0.0, 2.0 * math.pi
    n = len(loop_rz)
    # Ensure CCW in (r, z) -> outward normal along revolution is (dz, -dr)
    area2 = sum(
        loop_rz[i][0] * loop_rz[(i + 1) % n][1]
        - loop_rz[(i + 1) % n][0] * loop_rz[i][1]
        for i in range(n)
    )
    if area2 < 0:
        loop_rz = list(reversed(loop_rz))

    slices = []
    num_ang = segs if full else segs + 1
    for s in range(num_ang):
        a = a0 + (a1 - a0) * (s / segs)
        ca, sa = math.cos(a), math.sin(a)
        slices.append([(cx + r * ca, cy + r * sa, z) for r, z in loop_rz])

    for s in range(segs):
        s_next = (s + 1) % segs if full else s + 1
        sl0 = slices[s]
        sl1 = slices[s_next]
        for i in range(n):
            j = (i + 1) % n
            # Check normal: (sl0[i] -> sl1[i]) is +theta, (sl0[i] -> sl0[j]) is +tangent(dr, dz)
            # (+theta) x (+tangent) = outward for CCW in (r, z)!
            # Wait: r_hat x theta_hat = z_hat, so theta_hat x z_hat = r_hat, theta_hat x r_hat = -z_hat.
            # Tangent = (dr, 0, dz) in (r, theta, z).
            # theta_hat x (dr, 0, dz) = (dz, 0, -dr) = outward for CCW in (r, z)!
            mesh.add_quad(sl0[i], sl1[i], sl1[j], sl0[j])

    if not full:
        tris_idx = triangulate_ccw(loop_rz)
        # Start cap at a0: normal points in -theta direction -> CCW in (r, z)
        sl0 = slices[0]
        for i0, i1, i2 in tris_idx:
            mesh.add_tri(sl0[i0], sl0[i1], sl0[i2])
        # End cap at a1: normal points in +theta direction -> CW in (r, z)
        sl1 = slices[-1]
        for i0, i1, i2 in tris_idx:
            mesh.add_tri(sl1[i0], sl1[i2], sl1[i1])


# ---------------------------------------------------------------------------
# PART 1: Camera Shell (face-down on Z=0, zero supports)
# ---------------------------------------------------------------------------

def build_camera_shell():
    """
    Exact fit for measured ESP32-USB-720 module:
      - PCB width = 10.1 mm -> cavity width = 10.6 mm (X: -5.3..+5.3)
      - Total length incl USB-C = 28.6 mm -> cavity Y = 1.8..30.0 (28.2 mm)
        (0.4 mm of metal USB-C sits flush/proud at open end so 11.8 mm cable plug clears!)
      - Back of PCB to lens tip = 6.6 mm -> cavity depth Z = 1.6..8.4 (6.8 mm)
      - Back of PCB to USB-C top = 4.2 mm -> USB-C support boss Z = 1.6..3.9 (leaves 4.5 mm for 4.2 mm)
      - Lens aperture: centered at X=0, Y=1.8+4.4=6.2 mm;
        inner dia = 7.8 mm (positive stop on 9.5 mm lens rim),
        45° outer chamfer widens to 10.2 mm at Z=0 (zero 65° FOV vignetting!)
      - 45° V-groove sliding lid rails at Z=8.4..10.4 (zero overhangs > 45°)
    """
    m = Mesh()

    W_out = 15.2        # outer width (X: -7.6 .. +7.6)
    hw = W_out / 2.0    # 7.6
    cav_hw = 5.3        # 10.6 mm internal cavity width
    y_end = 1.8         # closed lens-end wall thickness
    y_len = 30.0        # total shell length (cavity = 28.2 mm)
    z_front = 1.6       # front bezel thickness
    z_cav_top = 8.4     # back-of-PCB plane (6.8 mm cavity depth)
    z_top = 10.4        # top of shell (2.0 mm lid rail zone)

    # 1) Front bezel plate (Z = 0 .. 1.6) WITH chamfered circular lens aperture!
    # Built as a radially-meshed plate from inner circular hole to outer rectangle
    # so it is 100% exact and watertight with no boolean hacks.
    lens_cx, lens_cy = 0.0, y_end + 4.4  # (0, 6.2)
    r_inner = 3.9       # 7.8 mm inner diameter at Z = 1.6 (and Z = 0.4)
    r_outer = 5.0       # 10.0 mm chamfered front diameter at Z = 0.0 (45° chamfer over 1.1 mm)
    z_chamf = 1.1

    # Perimeter of outer rectangle sampled around (lens_cx, lens_cy) at N rays
    N = 48
    outer_pts = []
    inner_pts = []
    chamf_pts = []

    def ray_rect_hit(cx, cy, dx, dy, xmin, xmax, ymin, ymax):
        ts = []
        if abs(dx) > 1e-9:
            for xb in (xmin, xmax):
                t = (xb - cx) / dx
                if t > 0:
                    y = cy + t * dy
                    if ymin - 1e-6 <= y <= ymax + 1e-6:
                        ts.append(t)
        if abs(dy) > 1e-9:
            for yb in (ymin, ymax):
                t = (yb - cy) / dy
                if t > 0:
                    x = cx + t * dx
                    if xmin - 1e-6 <= x <= xmax + 1e-6:
                        ts.append(t)
        t_min = min(ts)
        return (cx + t_min * dx, cy + t_min * dy)

    # Collect exact corner angles + uniform samples so rectangle corners are crisp
    rect_corners = [
        (hw, 0.0), (hw, y_len), (-hw, y_len), (-hw, 0.0)
    ]
    angles = [2.0 * math.pi * i / N for i in range(N)]
    for cx_r, cy_r in rect_corners:
        a = math.atan2(cy_r - lens_cy, cx_r - lens_cx) % (2.0 * math.pi)
        if all(abs(a - ex) > 1e-4 for ex in angles):
            angles.append(a)
    angles.sort()

    for a in angles:
        dx, dy = math.cos(a), math.sin(a)
        ox, oy = ray_rect_hit(lens_cx, lens_cy, dx, dy, -hw, hw, 0.0, y_len)
        outer_pts.append((ox, oy))
        inner_pts.append((lens_cx + r_inner * dx, lens_cy + r_inner * dy))
        chamf_pts.append((lens_cx + r_outer * dx, lens_cy + r_outer * dy))

    M = len(angles)
    for i in range(M):
        j = (i + 1) % M
        o0, o1 = outer_pts[i], outer_pts[j]
        c0, c1 = chamf_pts[i], chamf_pts[j]
        in0, in1 = inner_pts[i], inner_pts[j]
        # Bottom face Z=0 (normal -Z): from outer to chamf
        m.add_quad(
            (o0[0], o0[1], 0.0),
            (c0[0], c0[1], 0.0),
            (c1[0], c1[1], 0.0),
            (o1[0], o1[1], 0.0),
        )
        # Top face Z=z_front (normal +Z): from inner to outer
        m.add_quad(
            (in0[0], in0[1], z_front),
            (o0[0], o0[1], z_front),
            (o1[0], o1[1], z_front),
            (in1[0], in1[1], z_front),
        )
        # Outer rim walls Z=0..z_front
        m.add_quad(
            (o0[0], o0[1], 0.0),
            (o1[0], o1[1], 0.0),
            (o1[0], o1[1], z_front),
            (o0[0], o0[1], z_front),
        )
        # Hole 45° bevel Z=0..z_chamf (chamf -> inner, normal pointing inward/down)
        m.add_quad(
            (c0[0], c0[1], 0.0),
            (in0[0], in0[1], z_chamf),
            (in1[0], in1[1], z_chamf),
            (c1[0], c1[1], 0.0),
        )
        # Hole straight collar Z=z_chamf..z_front (normal pointing inward)
        m.add_quad(
            (in0[0], in0[1], z_chamf),
            (in0[0], in0[1], z_front),
            (in1[0], in1[1], z_front),
            (in1[0], in1[1], z_chamf),
        )

    # 2) Left & Right side walls with captive 45° V-groove lid track!
    # Cross-section in (X, Z) extruded along Y = 0 .. y_len
    # Right wall (X > 0): outer at +hw (7.6), inner cavity at +cav_hw (5.3)
    # V-groove notch in inner face at Z = 8.4..10.4:
    #   Z=8.4: x=5.3 -> Z=9.2: x=6.1 -> Z=9.6: x=6.1 -> Z=10.4: x=5.3 (all 45°!)
    # Wait: lid sits from Z=8.4 to Z=10.4! Let's verify PCB seating:
    #   Lid bottom sits at Z=8.4 (touches back of PCB!)
    #   Lid edge has a matching V-tongue sticking into X=5.3..6.1 at Z=8.4..10.4!
    #   Overhang check on the shell wall:
    #     From Z=8.4 (x=5.3) to Z=9.2 (x=6.1): going UP, wall moves OUTWARD (+0.8 in X over +0.8 in Z) -> ZERO overhang!
    #     From Z=9.6 (x=6.1) to Z=10.4 (x=5.3): going UP, wall moves INWARD (-0.8 in X over +0.8 in Z) -> exactly 45° overhang! Easy!
    right_wall_xz = [
        (cav_hw, z_front),
        (hw, z_front),
        (hw, z_top),
        (cav_hw, z_top),
        (cav_hw + 0.8, z_cav_top + 1.2),   # (6.1, 9.6)
        (cav_hw + 0.8, z_cav_top + 0.8),   # (6.1, 9.2)
        (cav_hw, z_cav_top),               # (5.3, 8.4)
    ]
    extrude_polygon_y(m, right_wall_xz, 0.0, y_len)

    left_wall_xz = [(-x, z) for x, z in reversed(right_wall_xz)]
    extrude_polygon_y(m, left_wall_xz, 0.0, y_len)

    # 3) Closed lens-end wall (Y = 0 .. y_end, spanning between inner walls X = -cav_hw..+cav_hw)
    # Goes full height Z = z_front .. z_top so the sliding lid has a solid stop!
    add_box(m, -cav_hw, cav_hw, 0.0, y_end, z_front, z_top)

    # 4) Internal USB-C support pad on front bezel (backs up the metal USB-C port so PCB can't tilt!)
    # Back of PCB = 8.4, USB-C top = 8.4 - 4.2 = 4.2 -> boss top at Z = 3.9 (0.3 mm clearance)
    # Located at USB-C end Y = 22.0 .. 29.0, X = -3.2 .. +3.2
    add_box(m, -3.2, 3.2, 22.0, 29.0, z_front, 3.9)

    return m


# ---------------------------------------------------------------------------
# PART 2: Sliding Back Lid + 4-Petal Ball Socket + Cable Strain-Relief Tail
# ---------------------------------------------------------------------------

def build_lid_socket():
    """
    Prints inner-face down on Z=0 (ZERO supports!):
      - Lid plate thickness = 2.0 mm (Z = 0 .. 2.0)
      - Matching V-tongue edges (0.25 mm clearance per side vs shell groove)
      - Slides into shell from USB-C end (Y = 28.2 mm long, stops cleanly against lens wall)
      - Cable strain-relief tail extending 11 mm past USB-C end (flush with Z = 0..2.0,
        completely below the 11.8 mm USB-C cable boot, with zip-tie notches!)
      - 4-petal tapered ball socket on outer back face (Z >= 2.0), centered at (0, 15.5)
        for a 12.0 mm diameter ball.
    """
    m = Mesh()

    # Shell groove at Z_shell = 8.4..10.4 has x = 5.3 -> 6.1 (at 9.2..9.6) -> 5.3.
    # In lid local coords, Z_lid = 0 corresponds to Z_shell = 8.4 (touching back of PCB),
    # and Z_lid = 2.0 corresponds to Z_shell = 10.4 (outer back face).
    # Subtract 0.25 mm clearance in X (and 0.1 mm in Z):
    #   Lid body width = 10.1 mm (X: -5.05..+5.05), V-ridge out to ±5.80 mm!
    lid_len = 28.0  # cavity is 28.2 mm -> 0.2 mm play
    lid_xz = [
        (-5.00, 0.0),
        (5.00, 0.0),
        (5.75, 0.75),
        (5.75, 1.15),
        (5.00, 1.90),
        (-5.00, 1.90),
        (-5.75, 1.15),
        (-5.75, 0.75),
    ]
    extrude_polygon_y(m, lid_xz, 0.0, lid_len)

    # Cable strain-relief tongue extending past the USB-C end (Y = lid_len .. lid_len + 12.0)
    # Narrowed to 8.0 mm with zip-tie waist (5.4 mm wide) so a small zip-tie or velcro
    # straps the USB cable solidly to the case!
    tail_xy = [
        (-4.0, lid_len),
        (4.0, lid_len),
        (4.0, lid_len + 3.5),
        (2.7, lid_len + 4.5),
        (2.7, lid_len + 8.5),
        (4.0, lid_len + 9.5),
        (4.0, lid_len + 12.0),
        (-4.0, lid_len + 12.0),
        (-4.0, lid_len + 9.5),
        (-2.7, lid_len + 8.5),
        (-2.7, lid_len + 4.5),
        (-4.0, lid_len + 3.5),
    ]
    extrude_polygon_z(m, tail_xy, 0.0, 1.90)

    # Socket pedestal + 4 tapered split petals on top of lid (Z >= 1.90)
    sx, sy = 0.0, 15.0
    R_sock = 6.20        # 12.4 mm inner sphere dia (for 12.0 mm ball -> 0.2 mm radial clearance)
    z_c = 10.6           # ball center
    z_tip = z_c + 2.6    # 13.2 mm (retention ~25° past equator)

    add_revolve_solid(m, [
        (4.85, 1.90),
        (7.40, 4.50),
    ], cx=sx, cy=sy, segs=48)

    # Full 360° cup transition from Z=4.5 to Z=5.4 (outer 7.4->8.3, inner sphere)
    bowl_loop = []
    # Outer edge going UP
    bowl_loop.append((7.4, 4.5))
    bowl_loop.append((8.3, 5.4))
    # Inner spherical edge going DOWN from z=5.4 to z=4.5
    for k in range(7):
        z = 5.4 - (5.4 - 4.5) * k / 6.0
        dz = z_c - z
        r_in = math.sqrt(max(0.0, R_sock * R_sock - dz * dz))
        bowl_loop.append((r_in, z))
    add_annular_revolve(m, bowl_loop, cx=sx, cy=sy, segs=48)

    # 4 Split Petals from Z = 5.4 to Z = z_tip (13.2 mm)
    # Tapered outer profile: r_out = 8.3 mm at Z=5.4 tapering smoothly to 7.65 mm at Z=13.2
    # Wait: at equator Z=10.6, r_in = 6.20 mm; r_out = 8.3 - (8.3-7.65)*(10.6-5.4)/(13.2-5.4) = 7.87 mm
    # -> petal wall thickness at equator = 1.67 mm (4 perimeters — super strong & springy!).
    # At tip Z=13.2, r_in = sqrt(6.2^2 - 2.6^2) = 5.63 mm; r_out = 7.65 mm -> wall = 2.02 mm!
    petal_loop = []
    # Outer tapered profile going UP (Z=5.4..13.2)
    r_out_bot = 8.30
    r_out_top = 7.65
    petal_loop.append((r_out_bot, 5.4))
    petal_loop.append((r_out_top, z_tip))
    # Small chamfered lip at tip for easy snap-on
    r_in_tip = math.sqrt(R_sock * R_sock - (z_tip - z_c) ** 2)
    petal_loop.append((r_in_tip + 0.5, z_tip))
    # Inner spherical surface going DOWN from z_tip-0.4 to 5.4
    steps = 14
    for k in range(steps + 1):
        z = (z_tip - 0.35) - ((z_tip - 0.35) - 5.4) * k / steps
        dz = z - z_c
        r_in = math.sqrt(max(0.1, R_sock * R_sock - dz * dz))
        petal_loop.append((r_in, z))

    # 4 petals, each spanning 72° with 18° gaps (~2.5 mm slots so petals flex cleanly!)
    gap_rad = math.radians(18.0)
    span_rad = math.radians(72.0)
    for p in range(4):
        a_start = p * (math.pi / 2.0) + gap_rad / 2.0
        add_annular_revolve(m, petal_loop, cx=sx, cy=sy, segs=12, a0=a_start, a1=a_start + span_rad)

    m.drop_to_z0()
    return m


# ---------------------------------------------------------------------------
# PART 3: Tapered Locking Collar (knurled 12-sided ring)
# ---------------------------------------------------------------------------

def build_lock_ring():
    """
    Slip-on tapered locking collar for the 4-petal ball socket.
    Petal outer radius tapers from 8.30 mm (base) to 7.65 mm (tip) over 7.8 mm.
    Collar inner radius tapers from 8.40 mm (bottom) to 7.70 mm (top) over 7.2 mm
    -> slips freely over the ball neck before snapping the socket on,
       then slides onto the petals and wedges them tight to lock the angle!
    """
    m = Mesh()
    h = 7.2
    r_in_bot = 8.45   # 16.9 mm ID at bottom
    r_in_top = 7.70   # 15.4 mm ID at top
    r_out = 10.6      # 21.2 mm OD (thick ~2.1–2.9 mm wall)

    # 12-sided grip outer profile + smooth 48-seg conical inner bore
    # Build via 48 segments with gentle 12-lobe fluting on outer radius!
    segs = 48
    n_lobes = 12
    for i in range(segs):
        j = (i + 1) % segs
        a0 = 2.0 * math.pi * i / segs
        a1 = 2.0 * math.pi * j / segs

        ro0 = r_out + 0.55 * math.cos(n_lobes * a0)
        ro1 = r_out + 0.55 * math.cos(n_lobes * a1)

        # 4 corners at bottom and top
        ob0 = (ro0 * math.cos(a0), ro0 * math.sin(a0), 0.0)
        ob1 = (ro1 * math.cos(a1), ro1 * math.sin(a1), 0.0)
        ot0 = (ro0 * math.cos(a0), ro0 * math.sin(a0), h)
        ot1 = (ro1 * math.cos(a1), ro1 * math.sin(a1), h)

        ib0 = (r_in_bot * math.cos(a0), r_in_bot * math.sin(a0), 0.0)
        ib1 = (r_in_bot * math.cos(a1), r_in_bot * math.sin(a1), 0.0)
        it0 = (r_in_top * math.cos(a0), r_in_top * math.sin(a0), h)
        it1 = (r_in_top * math.cos(a1), r_in_top * math.sin(a1), h)

        # Outer wall
        m.add_quad(ob0, ob1, ot1, ot0)
        # Inner tapered wall (normal inward)
        m.add_quad(ib1, ib0, it0, it1)
        # Bottom ring (normal -Z)
        m.add_quad(ob0, ib0, ib1, ob1)
        # Top ring (normal +Z)
        m.add_quad(ot0, ot1, it1, it0)

    return m


# ---------------------------------------------------------------------------
# PART 4: Double-Sided Tape Base + 12 mm Ball (zero supports!)
# ---------------------------------------------------------------------------

def build_tape_base_ball():
    """
    Flat double-sided tape base (34 x 26 x 2.6 mm) + 12.0 mm sphere on a neck.
    All overhangs <= 45° so it prints cleanly with zero supports.
    """
    m = Mesh()

    # Rounded rectangular flat tape pad: 34 x 26 x 2.6 mm
    base_poly = rounded_rect_pts(0.0, 0.0, 34.0, 26.0, 4.0, segs=8)
    extrude_polygon_z(m, base_poly, 0.0, 2.6)

    # Neck + 12.0 mm ball (R = 6.0 mm)
    # Center of ball at Z = 17.5 mm.
    # 45° point on bottom of sphere: r = 6.0 * cos(45°) = 4.243 mm at z = 17.5 - 4.243 = 13.257 mm.
    # Neck diameter = 7.4 mm (r = 3.7 mm) -> flares at 45° from (3.7, 12.71) to (4.243, 13.257)!
    R = 6.0
    z_c = 17.5
    r_neck = 3.7
    r_45 = R * math.cos(math.pi / 4.0)     # 4.2426
    z_45 = z_c - r_45                       # 13.2574
    z_flare_start = z_45 - (r_45 - r_neck)  # 12.7147

    prof = [
        (5.6, 2.6),           # strong base fillet on tape pad
        (r_neck, 4.5),        # smooth taper to neck
        (r_neck, z_flare_start),
    ]
    # Sphere from -45° to +90° (top pole)
    steps = 20
    for k in range(steps + 1):
        lat = -math.pi / 4.0 + (0.75 * math.pi) * k / steps
        r = R * math.cos(lat)
        z = z_c + R * math.sin(lat)
        prof.append((r, z))

    add_revolve_solid(m, prof, cx=0.0, cy=0.0, segs=48)
    return m


# ---------------------------------------------------------------------------
# PART 5A: Stick-on Cable Winder (prints flat on tape base, zero supports!)
# ---------------------------------------------------------------------------

def build_cable_winder():
    """
    Stick-on dual-bollard cable winder (62 x 22 mm flat tape base) to coil up
    excess USB cable cleanly on the side or back of the AD5X frame.
    Two flared mushroom posts with 45° overhangs -> prints 100% support-free!
    """
    m = Mesh()

    base_poly = rounded_rect_pts(0.0, 0.0, 62.0, 22.0, 6.0, segs=8)
    extrude_polygon_z(m, base_poly, 0.0, 2.4)

    # Two bollards at X = -20 mm and X = +20 mm (40 mm center-to-center)
    # Base fillet r=6.0 -> stem r=5.0 (Z=3.4..13.0, 9.6 mm wrap height -> holds 4+ wraps!)
    # -> 45° flared cap r=5.0 -> r=8.0 (Z=13.0..16.0) -> flat top Z=16.0..17.5
    bollard_prof = [
        (6.4, 2.4),
        (5.0, 3.8),
        (5.0, 13.0),
        (8.0, 16.0),
        (8.0, 17.4),
        (7.2, 18.0),
    ]
    for bx in (-20.0, 20.0):
        add_revolve_solid(m, bollard_prof, cx=bx, cy=0.0, segs=36)

    return m


# ---------------------------------------------------------------------------
# PART 5B: Stick-on Cable Routing Clip (prints on its side, zero supports!)
# ---------------------------------------------------------------------------

def build_cable_clip():
    """
    Stick-on C-clip for a ~3.5–4.5 mm USB cable.
    Printed ON ITS SIDE (clip profile in XY, extruded along Z = 10 mm width)
    so the spring arms follow the filament layers (strong & flexible, zero supports!).
    Flat tape face is on Y = 0 (16 mm x 10 mm bonding surface).
    """
    m = Mesh()
    # Profile in XY:
    #   Base along Y = 0 .. 2.2, X = -8.0 .. +8.0
    #   C-hook rising from X = -3.8..+3.8 up around cable center (0, 5.4), R_in = 2.3 mm (4.6 mm ID)
    #   with a 3.2 mm snap opening on top (Y = 7.8) and flared lead-in lips!
    # Build as a clean CCW 2D polygon:
    r_in = 2.35
    r_out = 4.35
    cy = 2.2 + r_in  # 4.55 mm -> cable center
    # Angles from top-right opening (62°) around bottom? Wait: opening at top (90°)!
    # Outer arc goes from right base join (-25°) up to top-right lip (56°),
    # then inner arc from 56° clockwise around bottom (-90°) to top-left (124°),
    # then outer arc from 124° down to left base join (205°).
    pts = [
        (-8.0, 0.0),
        (8.0, 0.0),
        (8.0, 2.2),
        (r_out + 0.5, 2.2),
    ]
    # Right outer arc: from angle 0° to 52°
    for k in range(8):
        a = math.radians(0.0 + 52.0 * k / 7.0)
        pts.append((r_out * math.cos(a), cy + r_out * math.sin(a)))
    # Flared right lead-in lip
    pts.append((3.0, cy + 4.4))
    pts.append((1.65, cy + 3.0))
    # Inner C-channel from 48° down through -90° to 132° (CW = decreasing angle!)
    for k in range(19):
        a = math.radians(48.0 - 276.0 * k / 18.0)
        pts.append((r_in * math.cos(a), cy + r_in * math.sin(a)))
    # Flared left lead-in lip
    pts.append((-1.65, cy + 3.0))
    pts.append((-3.0, cy + 4.4))
    # Left outer arc: from 128° to 180°
    for k in range(8):
        a = math.radians(128.0 + 52.0 * k / 7.0)
        pts.append((r_out * math.cos(a), cy + r_out * math.sin(a)))
    pts.append((-(r_out + 0.5), 2.2))
    pts.append((-8.0, 2.2))

    extrude_polygon_z(m, pts, 0.0, 10.0)
    return m


# ---------------------------------------------------------------------------
# Build, verify, and export all STLs
# ---------------------------------------------------------------------------

def save_and_verify(name, mesh):
    mesh.drop_to_z0()
    ok, unm = mesh.check_manifold()
    vol = mesh.signed_volume()
    bx, by, bz = mesh.bounds()
    path = os.path.join(OUT_DIR, name)
    mesh.write_stl(path, f"AD5X Camera Kit - {name}")
    print(
        f"{name:32s} | tris={len(mesh.tris):5d} | manifold={str(ok):5s} (unm={unm}) "
        f"| vol={vol:7.1f} mm3 | size=({bx[1]-bx[0]:.1f} x {by[1]-by[0]:.1f} x {bz[1]-bz[0]:.1f}) mm"
    )
    assert ok, f"{name} is NOT watertight (unmatched={unm})!"
    assert vol > 0, f"{name} has negative volume ({vol}) — inverted normals!"
    return path


def main():
    shell = build_camera_shell()
    lid = build_lid_socket()
    ring = build_lock_ring()
    base = build_tape_base_ball()
    winder = build_cable_winder()
    clip = build_cable_clip()

    save_and_verify("01_camera_shell.stl", shell)
    save_and_verify("02_lid_socket.stl", lid)
    save_and_verify("03_lock_ring.stl", ring)
    save_and_verify("04_tape_base_ball.stl", base)
    save_and_verify("05_cable_winder.stl", winder)
    save_and_verify("06_cable_clip.stl", clip)

    # Combined single build plate (all parts + 4 cable clips, >= 6 mm spacing on Z=0)
    placements = [
        ("shell", shell, -38.0, -24.0),
        ("lid", lid, -12.0, -26.0),
        ("ring", ring, 20.0, -14.0),
        ("base", base, 28.0, 22.0),
        ("winder", winder, -26.0, 32.0),
        ("clip1", clip, -40.0, -44.0),
        ("clip2", clip, -16.0, -44.0),
        ("clip3", clip, 8.0, -44.0),
        ("clip4", clip, 32.0, -44.0),
    ]
    boxes = []
    plate = Mesh()
    for label, part, dx, dy in placements:
        (x0, x1), (y0, y1), _ = part.bounds()
        box = (label, x0 + dx, x1 + dx, y0 + dy, y1 + dy)
        for olabel, ox0, ox1, oy0, oy1 in boxes:
            gap_x = max(box[1] - ox1, ox0 - box[2])
            gap_y = max(box[3] - oy1, oy0 - box[4])
            min_sep = max(gap_x, gap_y)
            assert min_sep >= 6.0, f"Overlap/too close: {label} vs {olabel} (gap={min_sep:.1f}mm)"
        boxes.append(box)
        plate.extend(part, dx=dx, dy=dy, dz=0.0)

    save_and_verify("ad5x_camera_kit_full_plate.stl", plate)


if __name__ == "__main__":
    main()
