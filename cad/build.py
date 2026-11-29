"""Parametric 3-D models of a 2-axis thrust-vector-control (TVC) mount for an AeroTech G8ST-P (29 mm single-use DMS)
motor, and of the small rocket built around it.

Writes (all in cad/):
  stl/<part>.stl                         one watertight STL per unique part, at its own origin (mm)
  tvc_assembled.stl / tvc_exploded.stl   the TVC mount: motor, gimbal, servos, linkage, servo bay
  rocket_assembled.stl / rocket_exploded.stl   the whole rocket
  viewer_rocket.html, viewer_tvc_exploded.html interactive Plotly viewers (decimated)
  bom.csv, interference.txt
  PNG renders (via cad/drawings.py)
Coordinates: rocket axis = +z (nose up), z = 0 at the gimbal pivot (the point both gimbal axes pass through).
The outer gimbal ring tilts about x, the inner ring (motor mount) tilts about y.
A design, not built. Run: python cad/build.py
"""
import csv
import sys
import time
from itertools import product
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "cad"
SEG = 96


# --------------------------------------------------------------------------- design parameters (mm)
class Cfg:
    # motor: AeroTech G8ST-P, ThrustCurve.org certified data
    mot_d, mot_L, mot_mass = 29.0, 156.0, 157.0
    mot_top = 30.0                    # motor forward end sits 30 mm above the pivot
    # airframe: Estes BT-80 kraft tube
    tube_ri, tube_ro = 32.5, 33.0
    fit_r = 32.35                     # OD of parts bonded inside the tube (0.15 mm glue gap)
    tube_z0, tube_z1 = -90.0, 330.0
    # gimbal
    gimbal_max = 7.0                  # mechanical deflection limit, deg (firmware limits to 5)
    mm_ri, mm_ro, mm_z0 = 14.75, 16.5, -50.0      # motor-mount tube: Ø29.5 bore, 1.75 wall
    ring_ri, ring_ro, ring_h = 19.5, 25.0, 9.0    # outer gimbal ring
    frame_ri, frame_z0, frame_z1 = 29.5, -7.0, 4.0
    pin_in = (16.0, 24.0)             # inner pins (±y): radial span
    pin_out = (24.3, 32.3)            # outer pins (±x): radial span
    # linkage: ball centres
    ear_z = 12.0                      # bottom ball links
    horn_z = 50.0                     # servo horn plane height (horn holes)
    ball_off = 3.5                    # ball centre to the face the stud is screwed into
    hornA_y, hornB_x = 22.5, 22.5     # horn mid-planes
    A_shaft = (-15.0, 22.5)           # servo A shaft (x, y); horn hole 15 mm out along +x
    B_shaft = (22.5, 11.0)            # servo B shaft; horn hole 11 mm out along -y
    # bays
    smount_z0, smount_z1 = 37.0, 76.0
    sled_z0, sled_z1 = 76.0, 184.0
    bulk_z0, bulk_z1 = 184.0, 187.0
    pusher_z = 223.0
    nose_z0, nose_L, shoulder_L = 330.0, 130.0, 25.0


C = Cfg()
C.ballA = np.array([0.0, C.hornA_y + 0.9 + C.ball_off])      # rod A (x, y)
C.ballB = np.array([C.hornB_x + 0.9 + C.ball_off, 0.0])      # rod B (x, y)
C.armA = C.ballA[1]          # lever arm of the outer ring (about x)
C.armB = C.ballB[0]          # lever arm of the inner ring (about y)
C.hornA_r = abs(C.A_shaft[0])
C.hornB_r = abs(C.B_shaft[1])


# --------------------------------------------------------------------------- helpers
def to_tm(m):
    mesh = m.to_mesh()
    return trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts), process=False)


def cyl(r, z0, z1, seg=48):
    return Manifold.cylinder(z1 - z0, r, r, seg).translate([0, 0, z0])


def tube(ri, ro, z0, z1, seg=SEG):
    m = cyl(ro, z0, z1, seg)
    return m - cyl(ri, z0 - 0.01, z1 + 0.01, seg) if ri > 0 else m


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def ccw(pts):
    p = np.asarray(pts, float)
    x, y = p[:, 0], p[:, 1]
    return p if np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y) > 0 else p[::-1]


def revolve(rz, seg=SEG):
    return CrossSection([ccw(rz)]).revolve(seg)


def along(m, d):
    """Re-point a part built along +z so that +z lies along unit vector d."""
    d = np.asarray(d, float) / np.linalg.norm(d)
    z = np.array([0, 0, 1.0])
    v = np.cross(z, d)
    s, c = np.linalg.norm(v), z @ d
    if s < 1e-9:
        return m if c > 0 else m.rotate([180, 0, 0])
    k = v / s
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R = np.eye(3) + s * K + (1 - c) * K @ K
    return m.transform(np.c_[R, np.zeros(3)])


def rod(p0, p1, r):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    return along(cyl(r, 0, np.linalg.norm(p1 - p0), 24), p1 - p0).translate(list(p0))


def xform(m, R, t):
    return m.transform(np.c_[np.asarray(R, float), np.asarray(t, float)])


def Rx(a):
    a = np.radians(a); c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def Ry(a):
    a = np.radians(a); c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Raxis(k, a):
    k = np.asarray(k, float) / np.linalg.norm(k)
    a = np.radians(a)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def hex_nut(d, af, h):
    R = af / np.sqrt(3)
    return Manifold.cylinder(h, R, R, 6) - cyl(d / 2 + 0.01, -0.1, h + 0.1, 24)


def screw(d, L, head_d, head_h):
    """Socket-head screw: shank along -z from z = 0, head on +z."""
    return cyl(d / 2, -L, 0, 24) + cyl(head_d / 2, 0, head_h, 32)


def radial_cyl(r, r0, r1, ang, z, seg=48):
    """Cylinder of radius r along the radial direction at angle ang (deg), from radius r0 to r1, at height z."""
    return cyl(r, r0, r1, seg).rotate([0, 90, 0]).translate([0, 0, z]).rotate([0, 0, ang])


# --------------------------------------------------------------------------- MG90S micro servo (local frame)
# body 22.5 x 12 x 22.7, mounting tabs 32.3 long at 15.9-18.4, output shaft 5.5 mm off centre (local +x)
SV = dict(L=22.5, W=12.0, H=22.7, tab_L=32.3, tab_z=(15.9, 18.4), shaft_x=5.5, tower=(6.0, 26.5), spline=(2.4, 30.0),
          horn=(30.0, 31.8))


def servo_body():
    b = box(-SV["L"] / 2, SV["L"] / 2, -SV["W"] / 2, SV["W"] / 2, 0, SV["H"])
    t = box(-SV["tab_L"] / 2, SV["tab_L"] / 2, -SV["W"] / 2, SV["W"] / 2, *SV["tab_z"])
    for x in (-14.0, 14.0):
        t -= cyl(1.0, 15, 19, 20).translate([x, 0, 0])
    tw = cyl(SV["tower"][0], SV["H"], SV["tower"][1], 48).translate([SV["shaft_x"], 0, 0])
    tw += cyl(3.0, SV["H"], SV["H"] + 2.0, 32).translate([SV["shaft_x"] - 8.0, 0, 0])
    sp = cyl(SV["spline"][0], SV["tower"][1], SV["spline"][1], 24).translate([SV["shaft_x"], 0, 0])
    cable = box(-SV["L"] / 2 - 2.5, -SV["L"] / 2, -1.5, 1.5, 3.0, 5.5)
    return b + t + tw + sp + cable


def servo_horn():
    """Single-arm horn, arm along local -y, holes at 11-15 mm. Hub hole fits the Ø4.8 spline."""
    z0, z1 = SV["horn"]
    hub = CrossSection.circle(3.5, 48)
    tip = CrossSection.circle(2.0, 32).translate([0, -16.0])
    arm = CrossSection.batch_hull([hub, tip])
    m = arm.extrude(z1 - z0).translate([0, 0, z0])
    m -= cyl(SV["spline"][0], z0 - 1, z1 + 1, 24)
    for d in (11, 12, 13, 14, 15):
        m -= cyl(1.0, z0 - 1, z1 + 1, 20).translate([0, -d, 0])
    return m.translate([SV["shaft_x"], 0, 0])


def servo_frame(name):
    """Rotation and translation that put a servo (local frame) into the rocket."""
    if name == "A":          # shaft along +y, horn points +x, body above the horn
        R = np.c_[[0, 0, -1], [-1, 0, 0], [0, 1, 0]]
        shaft = np.array([C.A_shaft[0], C.A_shaft[1], C.horn_z])
    elif name == "B":        # shaft along +x, horn points -y
        R = np.c_[[0, 0, -1], [0, 1, 0], [1, 0, 0]]
        shaft = np.array([C.B_shaft[0], C.B_shaft[1], C.horn_z])
    else:                    # deploy servo: shaft along +z, horn horizontal under the bulkhead
        R = np.eye(3)
        shaft = np.array([5.5, 8.5, C.bulk_z0 - 1.0 - (SV["horn"][1] - SV["horn"][0]) / 2])
    hc = (SV["horn"][0] + SV["horn"][1]) / 2
    t = shaft - R @ np.array([SV["shaft_x"], 0, hc])
    return R, t, shaft


def servo_axis(name):
    R, _, shaft = servo_frame(name)
    return R[:, 2], shaft


# --------------------------------------------------------------------------- parts
def motor():
    z0, z1 = C.mot_top - C.mot_L, C.mot_top
    m = cyl(C.mot_d / 2, z0, z1, SEG)
    m -= Manifold.cylinder(10.0, 5.5, 2.5, 48).translate([0, 0, z0 - 0.01])     # nozzle exit cone
    m -= tube(13.0, 13.6, z1 - 0.6, z1 + 0.1, 64)                                # forward closure groove
    return m


def motor_mount():
    """Inner gimbal: motor tube with thrust lip, ±y pin bosses, split clamping skirt, +x linkage ear."""
    z0, z1 = C.mm_z0, C.mot_top + 3.0
    m = tube(C.mm_ri, C.mm_ro, z0, z1) + tube(11.0, C.mm_ro, C.mot_top, z1)
    for ang in (90, 270):
        m += radial_cyl(4.0, C.mm_ri + 0.6, C.ring_ri - 1.0, ang, 0.0)
        m -= radial_cyl(1.5, C.pin_in[0], C.ring_ri, ang, 0.0, 24)
    for k in range(4):                                       # flexure slits for the clamp collar
        m -= box(-0.75, 0.75, 0, 20, z0 - 1, z0 + 16).rotate([0, 0, 45 + 90 * k])
    ear = box(C.mm_ri + 0.5, C.hornB_x + 0.9, -3.0, 3.0, C.ear_z - 2.5, C.ear_z + 2.5)
    ear -= radial_cyl(1.0, C.hornB_x + 0.9 - 5.0, C.hornB_x + 1.0, 0, C.ear_z, 20)
    m += ear
    return m - cyl(C.mm_ri, z0 - 1, C.mot_top, SEG)


def clamp_collar():
    z0, z1 = C.mm_z0 + 2.0, C.mm_z0 + 10.0
    m = tube(C.mm_ro, C.mm_ro + 2.0, z0, z1) + box(C.mm_ro + 1.0, C.mm_ro + 6.0, -4.0, 4.0, z0, z1)
    m -= box(C.mm_ro - 1, C.mm_ro + 7, -0.75, 0.75, z0 - 1, z1 + 1)
    m -= Manifold.cylinder(12, 1.0, 1.0, 24).rotate([90, 0, 0]).translate([C.mm_ro + 3.8, 6, (z0 + z1) / 2])
    return m.rotate([0, 0, 135])


def clamp_screw():
    z = C.mm_z0 + 6.0
    s = screw(2.0, 10.0, 3.8, 2.0).rotate([90, 0, 0]).translate([C.mm_ro + 3.8, -4.0, z])
    return s.rotate([0, 0, 135])


def clamp_nut():
    z = C.mm_z0 + 6.0
    return hex_nut(2.0, 4.0, 1.6).rotate([90, 0, 0]).translate([C.mm_ro + 3.8, 5.6, z]).rotate([0, 0, 135])


def outer_ring():
    h = C.ring_h / 2
    m = tube(C.ring_ri, C.ring_ro, -h, h)
    for ang in (0, 180):                                     # outer pin bosses (±x)
        m += radial_cyl(4.0, C.ring_ro - 1.0, C.frame_ri - 1.5, ang, 0.0)
        m -= radial_cyl(1.5, C.pin_out[0], C.frame_ri, ang, 0.0, 24)
    ear = box(-3.0, 3.0, C.ring_ri + 0.5, C.hornA_y + 0.9, h - 0.5, C.ear_z + 2.5)
    ear -= Manifold.cylinder(5.0, 1.0, 1.0, 20).rotate([-90, 0, 0]).translate([0, C.hornA_y + 0.9 - 5.0, C.ear_z])
    m += ear
    for ang in (90, 270):                                    # inner-pin bearing seats (±y)
        m -= radial_cyl(1.7, C.ring_ri - 1, C.ring_ro, ang, 0.0, 24)
        m -= radial_cyl(3.0, C.pin_in[1] - 2.5, C.ring_ro + 1, ang, 0.0, 48)
    return m


def gimbal_frame():
    m = tube(C.frame_ri, C.fit_r, C.frame_z0, C.frame_z1)
    for ang in (0, 180):
        m += radial_cyl(5.0, C.frame_ri - 1.0, C.fit_r - 0.5, ang, 0.0) ^ cyl(C.fit_r, C.frame_z0, C.frame_z1, SEG)
        m -= radial_cyl(1.7, C.frame_ri - 1.5, C.fit_r + 1, ang, 0.0, 24)
        m -= radial_cyl(3.0, C.pin_out[1] - 3.3, C.fit_r + 1, ang, 0.0, 48)
    m -= cyl(C.frame_ri - 1.0, C.frame_z0 - 1, C.frame_z1 + 1, SEG)
    return m


def bearing_mr63():
    """MR63ZZ, 3 x 6 x 2.5, along +z from z = 0."""
    return tube(1.5, 3.0, 0, 2.5, 48)


def pin_3x8():
    return cyl(1.5, 0, 8.0, 48)


def ball_link(stud_dir, stud_len, rod_dir):
    """M2 ball link (bought with its ball stud): socket body around the ball, a short threaded barrel toward the rod,
    and the stud running from the ball centre along stud_dir. Ball centre at the origin."""
    m = Manifold.sphere(3.0, 32) + along(cyl(2.0, 0, 6.0, 24), rod_dir)
    return m + along(cyl(1.0, 0, stud_len, 20), stud_dir)


def servo_mount():
    """Servo bay: thin shell + top disc + two tab plates, minus the servo envelopes and the linkage sweep."""
    z0, z1 = C.smount_z0, C.smount_z1
    bound = cyl(C.fit_r, z0, z1, SEG)
    m = tube(C.fit_r - 1.5, C.fit_r, z0, z1) + cyl(C.fit_r, z1 - 2.0, z1, SEG)
    for nm in ("A", "B"):
        R, t, _ = servo_frame(nm)
        slab = xform(box(-60, 60, -60, 60, SV["tab_z"][0] - 2.0, SV["tab_z"][0]), R, t) ^ bound
        for x in (-14.0, 14.0):
            slab -= xform(cyl(0.8, SV["tab_z"][0] - 3, SV["tab_z"][0] + 1, 20).translate([x, 0, 0]), R, t)
        m += slab
    for nm in ("A", "B"):
        m -= servo_envelope(nm)
    m -= linkage_envelope()
    for a in (200, 250, 300, 340):                                          # lightening windows in the shell
        m -= radial_cyl(7.0, C.fit_r - 3, C.fit_r + 1, a, (z0 + z1) / 2 - 3)
    m -= cyl(6.0, z1 - 3, z1 + 1, 48).translate([-14, -14, 0])             # servo leads up to the avionics
    m -= cyl(6.0, z1 - 3, z1 + 1, 48).translate([14, -18, 0])
    return m


def servo_envelope(nm, c=0.25):
    R, t, _ = servo_frame(nm)
    e = box(-SV["L"] / 2 - c, SV["L"] / 2 + c, -SV["W"] / 2 - c, SV["W"] / 2 + c, -30, SV["H"] + c)
    e += box(-SV["tab_L"] / 2 - c, SV["tab_L"] / 2 + c, -SV["W"] / 2 - c, SV["W"] / 2 + c, SV["tab_z"][0], SV["tab_z"][1] + c)
    e += cyl(SV["tower"][0] + c, SV["H"], SV["tower"][1] + c, 48).translate([SV["shaft_x"], 0, 0])
    e += cyl(3.0 + c, SV["H"], SV["H"] + 2.0 + c, 32).translate([SV["shaft_x"] - 8.0, 0, 0])
    e += box(-SV["L"] / 2 - 6, -SV["L"] / 2, -2.5, 2.5, 2.0, 6.5)
    return xform(e, R, t)


def horn_and_link(nm, phi):
    """Horn + top ball link of servo nm turned by phi (deg) about its shaft."""
    R, t, shaft = servo_frame(nm)
    ax = R[:, 2]
    Rp = Raxis(ax, phi)
    horn = xform(xform(servo_horn(), R, t).translate(list(-shaft)), Rp, shaft)
    return horn, Rp


def linkage_envelope():
    out = Manifold()
    for nm in ("A", "B"):
        parts = []
        for phi in range(-30, 31, 6):
            horn, Rp = horn_and_link(nm, phi)
            ball = top_ball(nm, Rp)
            parts += [horn, Manifold.sphere(3.8, 24).translate(list(ball)),
                      Manifold.sphere(3.0, 24).translate(list(ball - np.array([0, 0, 8.0])))]
        out += Manifold.batch_hull(parts)
        p = C.ballA if nm == "A" else C.ballB
        out += cyl(3.4, C.smount_z0 - 1, C.horn_z, 32).translate([p[0], p[1], 0])
    return out


def top_ball(nm, Rp=np.eye(3)):
    _, _, shaft = servo_frame(nm)
    b0 = np.array([C.ballA[0], C.ballA[1], C.horn_z]) if nm == "A" else np.array([C.ballB[0], C.ballB[1], C.horn_z])
    return shaft + Rp @ (b0 - shaft)


def bottom_ball(nm):
    return np.array([C.ballA[0], C.ballA[1], C.ear_z]) if nm == "A" else np.array([C.ballB[0], C.ballB[1], C.ear_z])


def body_tube():
    return tube(C.tube_ri, C.tube_ro, C.tube_z0, C.tube_z1, 128)


def launch_lug():
    r = C.tube_ro + 3.65
    return tube(3.3, 3.65, 0, 50.0, 32).translate([r * np.cos(np.radians(225)), r * np.sin(np.radians(225)), 0])


def avionics_sled():
    z0, z1 = C.sled_z0, C.sled_z1
    m = tube(C.fit_r - 1.5, C.fit_r, z0, z0 + 4) + tube(C.fit_r - 1.5, C.fit_r, z1 - 4, z1)
    m += box(-31.0, 31.0, -0.8, 0.8, z0, z1) ^ cyl(C.fit_r - 0.2, z0, z1, SEG)
    m -= box(-24, 24, -2, 2, z0 + 8, z0 + 16)                               # wire pass-through
    m -= box(-8, 20, -2, 2, z1 - 6, z1 + 1)                                 # deploy horn swings through here
    # deploy-servo shelf under its tabs
    R, t, _ = servo_frame("D")
    zt = t[2] + SV["tab_z"][0]
    shelf = box(-18.5 + t[0], 18.5 + t[0], 0.8, t[1] + 7.0, zt - 2.0, zt)
    shelf -= box(t[0] - SV["L"] / 2 - 0.25, t[0] + SV["L"] / 2 + 0.25, t[1] - 6.25, t[1] + 6.25, zt - 3, zt + 1)
    for x in (-14, 14):
        shelf -= cyl(0.8, zt - 3, zt + 1, 20).translate([t[0] + x, t[1], 0])
    m += shelf
    for x, z in ((-22, 83), (22, 83), (-22, 147), (22, 147)):                 # perfboard screw holes
        m -= Manifold.cylinder(4, 1.0, 1.0, 20).rotate([-90, 0, 0]).translate([x, -2, z])
    return m


PERF = dict(x=(-25.0, 25.0), z=(80.0, 150.0), y=(4.0, 5.6))


def perfboard():
    m = box(PERF["x"][0], PERF["x"][1], *PERF["y"], *PERF["z"])
    for x, z in ((-22, 83), (22, 83), (-22, 147), (22, 147)):
        m -= Manifold.cylinder(4, 1.0, 1.0, 20).rotate([-90, 0, 0]).translate([x, 3, z])
    return m


def standoff():
    return Manifold.cylinder(3.2, 1.75, 1.75, 6).rotate([-90, 0, 0]).translate([0, 0.8, 0]) - \
        Manifold.cylinder(4, 1.0, 1.0, 20).rotate([-90, 0, 0]).translate([0, 0.5, 0])


def teensy41():
    y0 = PERF["y"][1] + 2.0
    m = box(-22.0, -4.0, y0, y0 + 1.6, 84.0, 145.0)
    m += box(-17.5, -8.5, y0 + 1.6, y0 + 2.8, 112.0, 122.0)                 # i.MX RT1062
    m += box(-17.0, -9.0, y0 + 1.6, y0 + 4.6, 139.5, 145.5)                 # micro-USB
    m += box(-19.0, -7.0, y0 - 1.6, y0, 84.0, 96.0)                         # micro-SD socket (underside)
    m += box(-22.0, -19.5, PERF["y"][1], y0, 84.0, 145.0) + box(-6.5, -4.0, PERF["y"][1], y0, 84.0, 145.0)   # header rows
    return m


def imu_bmi088():
    y0 = PERF["y"][1] + 2.0
    return box(1.0, 21.0, y0, y0 + 1.6, 105.0, 145.0) + box(8.0, 14.0, y0 + 1.6, y0 + 2.6, 122.0, 128.0) + \
        box(3.0, 19.0, PERF["y"][1], y0, 107.0, 109.5)


def baro_bmp390():
    y0 = PERF["y"][1] + 2.0
    return box(2.0, 19.8, y0, y0 + 1.6, 82.0, 99.8) + box(9.0, 12.0, y0 + 1.6, y0 + 2.4, 92.0, 95.0) + \
        box(3.0, 18.8, PERF["y"][1], y0, 82.5, 85.0)


def battery_2s():
    return box(-15.0, 15.0, -13.8, -0.8, 95.0, 147.0)


def regulator():
    return box(-9.0, 8.8, -3.0, -0.8, 151.0, 168.8) + box(-4, 4, -5.5, -3.0, 156, 162)


def bulkhead():
    m = cyl(C.fit_r, C.bulk_z0, C.bulk_z1, SEG)
    hx, hy = string_hole()
    m -= cyl(1.5, C.bulk_z0 - 1, C.bulk_z1 + 1, 24).translate([hx, hy, 0])
    m -= cyl(2.1, C.bulk_z0 - 1, C.bulk_z1 + 1, 24).translate([-14, -14, 0])
    for a in (60, 150, 240):
        m -= cyl(5.0, C.bulk_z0 - 1, C.bulk_z1 + 1, 32).translate([20 * np.cos(np.radians(a)), 20 * np.sin(np.radians(a)) + 4, 0])
    return m


def string_hole():
    _, _, shaft = servo_frame("D")
    return shaft[0], shaft[1] - 12.0


def screw_eye(z_base, x=0.0, y=0.0, up=True, plate=3.0):
    """M4 screw eye: Ø4 shank through a bulkhead, Ø12 eye. z_base = face the eye stands on."""
    s = 1 if up else -1
    eye = CrossSection.circle(1.6, 24).translate([5.5, 0]).revolve(48).rotate([90, 0, 0]).translate([0, 0, s * 7.5])
    shank = cyl(2.0, -6.0, 2.0, 24) if up else cyl(2.0, -2.0, 6.0, 24)
    nut = hex_nut(4, 7, 3.2).translate([0, 0, -plate - 3.2]) if up else hex_nut(4, 7, 3.2).translate([0, 0, plate])
    return (eye + shank).translate([x, y, z_base]), nut.translate([x, y, z_base])


def spring():
    return tube(9.0, 10.0, C.bulk_z1, C.pusher_z, 48)


def pusher():
    m = cyl(31.8, C.pusher_z, C.pusher_z + 1.6, SEG) - cyl(2.5, C.pusher_z - 1, C.pusher_z + 4, 24)
    for k in range(6):
        m -= cyl(7.0, C.pusher_z - 1, C.pusher_z + 3, 32).translate([21 * np.cos(np.radians(60 * k)), 21 * np.sin(np.radians(60 * k)), 0])
    return m


def parachute_pack():
    return cyl(27.0, C.pusher_z + 1.6, C.nose_z0 - C.shoulder_L - 16.0, 64)


def nose_cone():
    R, L, w = C.tube_ro, C.nose_L, 0.9
    rho = (R ** 2 + L ** 2) / (2 * R)
    xs = np.linspace(0, L, 60)                                               # distance from the tip
    y = np.sqrt(np.maximum(rho ** 2 - (L - xs) ** 2, 0)) + R - rho          # tangent-ogive radius
    zt = C.nose_z0 + L
    outer = [(max(r, 0.0), zt - x) for x, r in zip(xs, y)]                  # tip -> base
    inner = [(r - w, zt - x) for x, r in zip(xs, y) if r - w > 1.5]
    m = revolve([(0.0, zt)] + outer[1:] + [(0.0, C.nose_z0)], 96)
    m -= revolve([(0.0, inner[0][1])] + inner + [(inner[-1][0], C.nose_z0 - 0.01), (0.0, C.nose_z0 - 0.01)], 96)
    zs = C.nose_z0 - C.shoulder_L
    m += tube(C.fit_r - 1.0, C.tube_ri - 0.05, zs, C.nose_z0 + 0.5) ^ cyl(C.tube_ri - 0.05, zs, C.nose_z0 + 0.5, 128)
    m += tube(R - w - 0.3, R, C.nose_z0, C.nose_z0 + 0.5, 128) ^ cyl(R, C.nose_z0, C.nose_z0 + 0.5, 128)
    m += cyl(C.fit_r - 0.8, zs, zs + 1.6, 96) - cyl(2.1, zs - 1, zs + 3, 24)
    return m


# --------------------------------------------------------------------------- materials, part data
MATS = {  # key: (label, density g/mm3, colour)
    "PETG": ("PETG, printed", 1.27e-3, "#4e79a7"),
    "ASA": ("ASA (or PETG-CF), printed: heat side", 1.07e-3, "#f28e2b"),
    "MOTOR": ("AeroTech G8ST-P motor (reference)", None, "#7f3b08"),
    "SERVO": ("MG90S servo (bought)", None, "#2b2b2b"),
    "HORN": ("Servo horn (nylon)", 1.15e-3, "#f0f0f0"),
    "STEEL": ("Steel (pins, rod, screws)", 7.85e-3, "#8a939c"),
    "BRG": ("MR63ZZ bearing", None, "#3a3a3a"),
    "LINK": ("M2 ball link + stud", None, "#b07aa1"),
    "PCB": ("Electronics (bought boards)", None, "#2e7d32"),
    "LIPO": ("2S LiPo 300 mAh", None, "#d4a017"),
    "KRAFT": ("Kraft-paper tube BT-80", 0.72e-3, "#c9b28a"),
    "NYLON": ("Parachute, nylon (packed)", None, "#e15759"),
    "SPRING": ("Compression spring", None, "#9e9e9e"),
}
FIXED_MASS = {  # bought parts with a known mass (g); the mesh is only geometry
    "motor_G8ST-P": C.mot_mass, "servo_MG90S": 13.4, "bearing_MR63ZZ": 0.30, "ball_link_M2": 0.6,
    "servo_SG90": 9.0, "teensy_4.1": 6.0, "imu_BMI088": 3.0, "baro_BMP390": 1.2, "regulator_5V": 1.8, "battery_2S_300mAh": 19.0,
    "parachute_pack": 28.0, "spring": 3.0, "perfboard": 7.0,
}
PART_INFO = {  # name: (material, how to make, key dimensions, notes)
    "motor_G8ST-P": ("MOTOR", "buy: AeroTech G8ST-P 29 mm single-use (DMS)", "Ø29 × 156, 157 g", "Plugged: no ejection charge"),
    "motor_mount": ("ASA", "print, thrust lip on the bed", "Ø29.5 bore × 90, wall 1.75, lip Ø22, 2 pin bosses, ear",
                    "Inner gimbal; tilts about y"),
    "clamp_collar": ("ASA", "print", "Ø33 / Ø37 × 8, split, M2 lug", "Squeezes the slit skirt on the motor"),
    "outer_ring": ("PETG", "print, flat", "Ø39 / Ø50 × 9, 2 bearing seats, 2 pin bosses, ear", "Outer gimbal; tilts about x"),
    "gimbal_frame": ("PETG", "print, flat", "Ø57 / Ø64.7 × 11, 2 bearing bosses", "Bonded in the tube; carries the gimbal"),
    "bearing_MR63ZZ": ("BRG", "buy: MR63ZZ 3 × 6 × 2.5", "3 × 6 × 2.5", "4 off: gimbal pivots"),
    "pin_3x8": ("STEEL", "buy: Ø3 × 8 steel dowel pin", "Ø3 × 8", "4 off: pressed in the gimbal bosses"),
    "servo_MG90S": ("SERVO", "buy: MG90S metal-gear micro servo", "22.5 × 12 × 22.7 (32.3 over tabs)", "2 off: TVC pitch and yaw"),
    "servo_SG90": ("SERVO", "buy: SG90 micro servo (plastic gears are fine: it moves once)", "22.2 × 11.8 × 22.7",
                   "Releases the nose-cone string at apogee"),
    "servo_horn": ("HORN", "comes with the servo (single arm)", "arm 16, holes 11-15", "A uses the 15 mm hole, B the 11 mm hole"),
    "ball_link_M2": ("LINK", "buy: M2 ball link with ball stud", "4.8 ball, M2 thread", "4 off: both ends of both pushrods"),
    "pushrod_A": ("STEEL", "cut from M2 threaded rod", "M2 × 31", "Servo A to outer ring"),
    "pushrod_B": ("STEEL", "cut from M2 threaded rod", "M2 × 31", "Servo B to motor mount"),
    "servo_mount": ("PETG", "print, top disc on the bed", "Ø64.7 × 39, 2 servo pockets", "Bonded in the tube above the gimbal"),
    "screw_M2x8": ("STEEL", "buy: M2 × 8 self-tapping (servo pack)", "M2 × 8", "Servo tabs"),
    "screw_M2x10": ("STEEL", "buy: ISO 4762 M2 × 10", "M2 × 10", "Clamp collar"),
    "nut_M2": ("STEEL", "buy: M2 nut", "M2, AF 4", "Clamp collar, horn studs"),
    "body_tube": ("KRAFT", "buy: Estes BT-80, cut to 420", "Ø65.0 / Ø66.0 × 420", "Airframe"),
    "launch_lug": ("KRAFT", "buy: 6.4 mm launch lug (sold as 1/4 in), cut to 50", "Ø6.6 / Ø7.3 × 50", "2 off"),
    "avionics_sled": ("PETG", "print, on its edge", "62 × 108, 1.6 plate, 2 end rings, servo shelf", "Electronics + deploy servo"),
    "perfboard": ("PCB", "buy: 50 × 70 perfboard, 1.6", "50 × 70", "Carries Teensy, IMU, baro"),
    "standoff_M2": ("STEEL", "buy: M2 × 3 brass standoff", "M2 × 3", "4 off"),
    "teensy_4.1": ("PCB", "buy: PJRC Teensy 4.1", "61 × 18", "Flight computer, logs to micro-SD"),
    "imu_BMI088": ("PCB", "buy: BMI088 6-axis IMU breakout (Grove)", "40 × 20", "Gyro + accelerometer"),
    "baro_BMP390": ("PCB", "buy: Adafruit BMP390", "17.8 × 17.8", "Barometer: apogee"),
    "regulator_5V": ("PCB", "buy: Pololu D24V22F5 (5 V, 2.5 A)", "17.8 × 17.8", "Powers servos + Teensy"),
    "battery_2S_300mAh": ("LIPO", "buy: 2S 7.4 V 300 mAh LiPo", "52 × 30 × 13", "Velcro strap to the sled"),
    "bulkhead": ("PETG", "print", "Ø64.7 × 4, string hole, eye hole", "Top of the avionics bay"),
    "screw_eye_M4": ("STEEL", "buy: M4 screw eye + nut", "M4, Ø12 eye", "Shock cord anchors (bulkhead, nose)"),
    "nut_M4": ("STEEL", "buy: M4 nut", "M4", ""),
    "spring": ("SPRING", "buy: compression spring Ø20 × 60 free, ~0.6 N/mm", "Ø20 × 60 → 35", "Pushes the chute out"),
    "pusher": ("PETG", "print", "Ø63.6 × 3", "Piston between spring and chute"),
    "parachute_pack": ("NYLON", "buy: 60 cm ripstop-nylon parachute (sold as 24 in)", "packed Ø54 × 66", "With 1.5 m Kevlar shock cord"),
    "nose_cone": ("PETG", "print, base down, vase-like 1.3 wall", "tangent ogive Ø66 × 130 + 35 shoulder", "Held on by the deploy string"),
}
LABEL = {"motor_G8ST-P": "Motor G8ST-P", "motor_mount": "Motor mount (inner gimbal)", "clamp_collar": "Clamp collar",
         "outer_ring": "Outer gimbal ring", "gimbal_frame": "Gimbal frame", "bearing_MR63ZZ": "Bearing MR63ZZ", "pin_3x8": "Pin Ø3 × 8",
         "servo_MG90S": "Servo MG90S", "servo_SG90": "Servo SG90 (deploy)", "servo_horn": "Servo horn", "ball_link_M2": "Ball link M2", "pushrod_A": "Pushrod A",
         "pushrod_B": "Pushrod B", "servo_mount": "Servo mount", "screw_M2x8": "Screw M2 × 8", "screw_M2x10": "Screw M2 × 10",
         "nut_M2": "Nut M2", "body_tube": "Body tube BT-80", "launch_lug": "Launch lug", "avionics_sled": "Avionics sled",
         "perfboard": "Perfboard", "standoff_M2": "Standoff M2", "teensy_4.1": "Teensy 4.1", "imu_BMI088": "IMU BMI088",
         "baro_BMP390": "Baro BMP390", "regulator_5V": "5 V regulator", "battery_2S_300mAh": "LiPo 2S 300 mAh",
         "bulkhead": "Bulkhead", "screw_eye_M4": "Screw eye M4", "nut_M4": "Nut M4", "spring": "Spring", "pusher": "Pusher plate",
         "parachute_pack": "Parachute (packed)", "nose_cone": "Nose cone"}
GIMBAL_MOVING = {"motor_G8ST-P", "motor_mount", "clamp_collar", "clamp_screw", "outer_ring"}
TVC = {"motor_G8ST-P", "motor_mount", "clamp_collar", "outer_ring", "gimbal_frame", "bearing_MR63ZZ", "pin_3x8", "servo_MG90S",
       "servo_horn", "ball_link_M2", "pushrod_A", "pushrod_B", "servo_mount", "screw_M2x8", "screw_M2x10", "nut_M2"}


def is_tvc(it):
    """Part of the TVC mount (the deploy servo's horn and screws share part names but belong to the avionics)."""
    return it["name"] in TVC and not it["tag"].endswith(("@D", "@D-14", "@D+14"))


def mat(name):
    return MATS[PART_INFO[name][0]]


def density(name, m):
    if name in FIXED_MASS:
        return FIXED_MASS[name] / m.volume()
    return mat(name)[1]


# --------------------------------------------------------------------------- assembly
def gimbal_pose(ax=0.0, ay=0.0):
    """Rotations of (outer ring, inner ring) for outer deflection ax (about x) and inner deflection ay (about y)."""
    Ro = Rx(ax)
    return Ro, Ro @ Ry(ay)


def linkage(ax=0.0, ay=0.0):
    """Ball links, pushrods and horns for a gimbal pose. Each servo turns until its horn ball sits at the same height
    change as the ear ball it drives (rod length is held to within a few tenths of a mm, which the ball links absorb)."""
    Ro, Ri = gimbal_pose(ax, ay)
    out = []
    for nm in ("A", "B"):
        b0 = bottom_ball(nm)
        b = (Ro if nm == "A" else Ri) @ b0
        dz = b[2] - b0[2]
        r = C.hornA_r if nm == "A" else C.hornB_r
        phi = np.degrees(np.arcsin(np.clip(dz / r, -1, 1)))
        axv, _ = servo_axis(nm)
        # sign: turning by +phi about the shaft must raise the ball
        horn, Rp = horn_and_link(nm, phi)
        t = top_ball(nm, Rp)
        if t[2] - C.horn_z < 0 < dz or t[2] - C.horn_z > 0 > dz:
            horn, Rp = horn_and_link(nm, -phi)
            t = top_ball(nm, Rp)
        d = t - b
        sd_bot = np.array([0, -1.0, 0]) if nm == "A" else np.array([-1.0, 0, 0])
        sd_top = Rp @ sd_bot
        sd_bot = (Ro if nm == "A" else Ri) @ sd_bot
        bot = ball_link(sd_bot, C.ball_off + 5.0, d).translate(list(b))
        top = ball_link(sd_top, C.ball_off + 1.8 + 1.6, -d).translate(list(t))
        nut = along(hex_nut(2.0, 4.0, 1.6), sd_top).translate(list(t + sd_top * (C.ball_off + 1.8)))
        rd = rod(b + d / np.linalg.norm(d) * 2.5, t - d / np.linalg.norm(d) * 2.5, 1.0)
        out.append(dict(nm=nm, horn=horn, bot=bot, top=top, nut=nut, rod=rd, phi=phi, rodlen=np.linalg.norm(d)))
    return out


def build(ax=0.0, ay=0.0):
    parts, placed = {}, []
    Ro, Ri = gimbal_pose(ax, ay)

    def put(name, m, tag=None, explode=(0, 0, 0)):
        parts.setdefault(name, m)
        placed.append(dict(name=name, m=m, tag=tag or name, ex=np.asarray(explode, float)))

    def rot(m, R):
        return xform(m, R, [0, 0, 0])

    # gimbal (moves)
    put("motor_G8ST-P", rot(motor(), Ri), explode=(0, 0, -150))
    put("motor_mount", rot(motor_mount(), Ri), explode=(0, 0, -55))
    put("clamp_collar", rot(clamp_collar(), Ri), explode=(0, 0, -95))
    put("screw_M2x10", rot(clamp_screw(), Ri), "screw_M2x10@clamp", explode=(-10, 10, -95))
    put("nut_M2", rot(clamp_nut(), Ri), "nut_M2@clamp", explode=(10, -10, -95))
    put("outer_ring", rot(outer_ring(), Ro), explode=(0, 0, -20))
    brg, pin = bearing_mr63(), pin_3x8()
    for ang in (90, 270):     # inner pins + bearings in the outer ring (rotate with the inner ring about their own axis)
        b = brg.rotate([0, 90, 0]).translate([C.pin_in[1] - 2.5, 0, 0]).rotate([0, 0, ang])
        p = pin.rotate([0, 90, 0]).translate([C.pin_in[0], 0, 0]).rotate([0, 0, ang])
        u = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang)), 0])
        put("bearing_MR63ZZ", rot(b, Ro), f"bearing@inner{ang}", explode=u * 22 + [0, 0, -20])
        put("pin_3x8", rot(p, Ri), f"pin@inner{ang}", explode=u * 40 + [0, 0, -20])
    for ang in (0, 180):      # outer pins + bearings in the frame
        b = brg.rotate([0, 90, 0]).translate([C.pin_out[1] - 3.3, 0, 0]).rotate([0, 0, ang])
        p = pin.rotate([0, 90, 0]).translate([C.pin_out[0], 0, 0]).rotate([0, 0, ang])
        u = np.array([np.cos(np.radians(ang)), np.sin(np.radians(ang)), 0])
        put("bearing_MR63ZZ", b, f"bearing@outer{ang}", explode=u * 30)
        put("pin_3x8", rot(p, Ro), f"pin@outer{ang}", explode=u * 50 + [0, 0, -20])
    put("gimbal_frame", gimbal_frame())
    # servos and linkage
    for nm in ("A", "B"):
        R, t, _ = servo_frame(nm)
        u = np.array([-1.0, 0, 0]) if nm == "A" else np.array([0, 1.0, 0])
        put("servo_MG90S", xform(servo_body(), R, t), f"servo@{nm}", explode=u * 0 + [0, 0, 60])
        for x in (-14.0, 14.0):
            s = screw(2.0, 8.0, 3.8, 1.6).translate([x, 0, SV["tab_z"][1]])
            put("screw_M2x8", xform(s, R, t), f"screw_M2x8@{nm}{x:+.0f}", explode=(0, 0, 60) + R[:, 2] * 12)
    for L in linkage(ax, ay):
        e = np.array([0, 0, 60.0])
        put("servo_horn", L["horn"], f"horn@{L['nm']}", explode=e + servo_axis(L["nm"])[0] * 14)
        put("ball_link_M2", L["bot"], f"link@bot{L['nm']}", explode=(0, 0, 15))
        put("ball_link_M2", L["top"], f"link@top{L['nm']}", explode=e + servo_axis(L["nm"])[0] * 24)
        put("nut_M2", L["nut"], f"nut_M2@horn{L['nm']}", explode=e + servo_axis(L["nm"])[0] * 4)
        put(f"pushrod_{L['nm']}", L["rod"], explode=(0, 0, 30))
    put("servo_mount", servo_mount(), explode=(0, 0, 95))
    # airframe
    put("body_tube", body_tube(), explode=(95, 95, 0))
    lug = launch_lug()
    put("launch_lug", lug.translate([0, 0, 10]), "launch_lug@1", explode=(120, 120, 0))
    put("launch_lug", lug.translate([0, 0, 220]), "launch_lug@2", explode=(120, 120, 0))
    # avionics
    ea = np.array([0, 0, 150.0])
    put("avionics_sled", avionics_sled(), explode=ea)
    so = standoff()
    for k, (x, z) in enumerate(((-22, 83), (22, 83), (-22, 147), (22, 147))):
        put("standoff_M2", so.translate([x, 0, z]), f"standoff@{k}", explode=ea + [0, 15, 0])
    put("perfboard", perfboard(), explode=ea + [0, 30, 0])
    put("teensy_4.1", teensy41(), explode=ea + [0, 50, 0])
    put("imu_BMI088", imu_bmi088(), explode=ea + [0, 50, 0])
    put("baro_BMP390", baro_bmp390(), explode=ea + [0, 50, 0])
    put("battery_2S_300mAh", battery_2s(), explode=ea + [0, -40, 0])
    put("regulator_5V", regulator(), explode=ea + [0, -25, 0])
    R, t, _ = servo_frame("D")
    put("servo_SG90", xform(servo_body(), R, t), "servo@D", explode=ea + [0, 0, 25])
    put("servo_horn", xform(servo_horn(), R, t), "horn@D", explode=ea + [0, 0, 45])
    for x in (-14.0, 14.0):
        s = screw(2.0, 8.0, 3.8, 1.6).translate([x, 0, SV["tab_z"][1]])
        put("screw_M2x8", xform(s, R, t), f"screw_M2x8@D{x:+.0f}", explode=ea + [0, 0, 35])
    # recovery
    er = np.array([0, 0, 240.0])
    put("bulkhead", bulkhead(), explode=er)
    eye, nut = screw_eye(C.bulk_z1, -14.0, -14.0, up=True, plate=C.bulk_z1 - C.bulk_z0)
    put("screw_eye_M4", eye, "eye@bulkhead", explode=er + [0, 0, 20])
    put("nut_M4", nut, "nut_M4@bulkhead", explode=er + [0, 0, -15])
    put("spring", spring(), explode=er + [0, 0, 40])
    put("pusher", pusher(), explode=er + [0, 0, 70])
    put("parachute_pack", parachute_pack(), explode=er + [0, 0, 100])
    put("nose_cone", nose_cone(), explode=er + [0, 0, 150])
    zs = C.nose_z0 - C.shoulder_L
    eye2, nut2 = screw_eye(zs, 0.0, 0.0, up=False, plate=1.6)
    put("screw_eye_M4", eye2, "eye@nose", explode=er + [0, 0, 130])
    put("nut_M4", nut2, "nut_M4@nose", explode=er + [0, 0, 165])
    return parts, placed


def explode(items):
    return [dict(it, m=it["m"].translate(list(it["ex"]))) for it in items]


# --------------------------------------------------------------------------- checks
ALLOWED = [  # pairs that touch by design (fits, studs in holes, rods in link barrels)
    ("pin_3x8", "bearing_MR63ZZ"), ("pin_3x8", "outer_ring"), ("pin_3x8", "motor_mount"), ("pin_3x8", "gimbal_frame"),
    ("ball_link_M2", "pushrod_A"), ("ball_link_M2", "pushrod_B"), ("ball_link_M2", "outer_ring"), ("ball_link_M2", "motor_mount"),
    ("ball_link_M2", "servo_horn"), ("ball_link_M2", "nut_M2"), ("servo_horn", "servo_MG90S"), ("screw_M2x8", "servo_MG90S"), ("screw_M2x8", "servo_SG90"), ("servo_horn", "servo_SG90"),
    ("screw_M2x8", "servo_mount"), ("screw_M2x8", "avionics_sled"), ("screw_M2x10", "clamp_collar"), ("nut_M2", "screw_M2x10"),
    ("screw_eye_M4", "bulkhead"), ("screw_eye_M4", "nut_M4"), ("screw_eye_M4", "nose_cone"), ("standoff_M2", "perfboard"),
    ("standoff_M2", "avionics_sled"),
]


def allowed(a, b):
    return (a, b) in ALLOWED or (b, a) in ALLOWED


def overlaps(items, tol=0.05, only=None):
    bx = [it["m"].bounding_box() for it in items]
    res = []
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            if only is not None and not (only(items[i]) or only(items[j])):
                continue
            if allowed(items[i]["name"], items[j]["name"]):
                continue
            a, b = bx[i], bx[j]
            if any(a[k] > b[k + 3] or b[k] > a[k + 3] for k in range(3)):
                continue
            v = (items[i]["m"] ^ items[j]["m"]).volume()
            if v > tol:
                res.append((items[i]["tag"], items[j]["tag"], v))
    return res


def min_gap(ma, mb):
    """Smallest distance between two meshes (manifold3d exact triangle-triangle search, up to 20 mm)."""
    return float(ma.min_gap(mb, 20.0))


def sweep_check():
    """Rebuild the moving parts at every corner of the ±gimbal_max square and check them against everything."""
    g = C.gimbal_max
    moving = GIMBAL_MOVING | {"pin_3x8", "bearing_MR63ZZ", "servo_horn", "ball_link_M2", "pushrod_A", "pushrod_B", "nut_M2"}
    rows = []
    for ax, ay in product((-g, 0, g), (-g, 0, g)):
        if ax == 0 and ay == 0:
            continue
        _, placed = build(ax, ay)
        tvc = [it for it in placed if is_tvc(it) or it["name"] in ("body_tube",)]
        ov = overlaps(tvc, only=lambda it: it["name"] in moving)
        L = linkage(ax, ay)
        rows.append((ax, ay, ov, L[0]["phi"], L[1]["phi"], L[0]["rodlen"], L[1]["rodlen"]))
    return rows


def write_checks(placed, ov, sweep, gaps):
    L0 = linkage()
    lines = ["TVC mount + rocket: CAD geometry checks (design model, not measured)", "",
             f"1. Overlap check, assembled at zero deflection: {len(placed)} placed parts, boolean intersection of every pair,",
             "   tolerance 0.05 mm3. Fits are modelled line-to-line; pins in bearings, studs in holes and rods in ball-link",
             "   barrels touch by design and are skipped.",
             "   -> " + ("no interferences" if not ov else f"{len(ov)} overlaps")]
    lines += [f"     {a} x {b}: {v:.2f} mm3" for a, b, v in ov]
    lines += ["", f"2. Deflection sweep: the gimbal rebuilt at every corner and edge of the ±{C.gimbal_max:.0f}° square (outer ring",
              "   about x, inner ring about y), the servos turned to follow, the pushrods re-drawn; every moving part checked",
              "   against every TVC part and the body tube.", "",
              "   outer°  inner°   servo A°  servo B°   rod A   rod B (mm, ball to ball)   result"]
    for ax, ay, ov2, pa, pb, la, lb in sweep:
        lines.append(f"   {ax:+5.0f}  {ay:+6.0f}   {pa:+7.1f}  {pb:+7.1f}   {la:6.2f}  {lb:6.2f}"
                     f"                      {'clear' if not ov2 else 'CLASH: ' + '; '.join(f'{a} x {b} {v:.2f}' for a, b, v in ov2)}")
    lines += [f"   zero deflection: rod A {L0[0]['rodlen']:.2f} mm, rod B {L0[1]['rodlen']:.2f} mm. The rod length changes by the",
              "   amounts above because the CAD turns each servo to match the ear height only; the real servo finds its own",
              "   angle and the ball links take up the rest.", "",
              f"3. Smallest clearances over the four ±{C.gimbal_max:.0f}° corners (exact mesh distance; more at the firmware's 5° limit)"]
    lines += [f"   {a:<34}{g:6.2f} mm" for a, g in gaps]
    lines += ["", "4. Linkage ratios (small-angle)",
              f"   servo A: lever on the outer ring {C.armA:.1f} mm / horn hole {C.hornA_r:.0f} mm -> servo turns {C.armA / C.hornA_r:.2f}° "
              "per gimbal degree",
              f"   servo B: lever on the motor mount {C.armB:.1f} mm / horn hole {C.hornB_r:.0f} mm -> servo turns {C.armB / C.hornB_r:.2f}° "
              "per gimbal degree"]
    (OUT / "interference.txt").write_text("\n".join(lines) + "\n")


# --------------------------------------------------------------------------- outputs
def decimate(tms, budget):
    import fast_simplification
    n = np.array([len(t.faces) for t in tms], float)
    if n.sum() <= budget:
        return tms
    s = budget / n.sum()
    out = []
    for t, k in zip(tms, n):
        tgt = max(300, int(k * s))
        if tgt >= k:
            out.append(t)
            continue
        v, f = fast_simplification.simplify(t.vertices.astype(np.float32), t.faces.astype(np.int64), target_reduction=1 - tgt / k)
        out.append(trimesh.Trimesh(v, f, process=False))
    return out


def export_stl(items, path, budget=250000):
    trimesh.util.concatenate(decimate([to_tm(it["m"]) for it in items], budget)).export(path)


def viewer(items, path, title, budget=90000, ghost=("body_tube", "nose_cone")):
    import plotly.graph_objects as go
    by = {}
    for it, tm in zip(items, decimate([to_tm(it["m"]) for it in items], budget)):
        by.setdefault(it["name"], []).append(tm)
    fig = go.Figure()
    for n, ms in by.items():
        tm = trimesh.util.concatenate(ms)
        v, f = np.round(tm.vertices, 2), tm.faces
        fig.add_trace(go.Mesh3d(x=v[:, 0], y=v[:, 1], z=v[:, 2], i=f[:, 0], j=f[:, 1], k=f[:, 2], name=f"{LABEL[n]} ({mat(n)[0]})",
                                color=mat(n)[2], showlegend=True, flatshading=False, opacity=0.25 if n in ghost else 1.0))
    fig.update_layout(title=title, scene=dict(aspectmode="data", xaxis_title="x (mm)", yaxis_title="y (mm)",
                                              zaxis_title="z (mm), rocket axis"), margin=dict(l=0, r=0, t=40, b=0))
    fig.write_html(path, include_plotlyjs="cdn")


def write_bom(parts, placed):
    counts = {}
    for it in placed:
        counts[it["name"]] = counts.get(it["name"], 0) + 1
    stl = OUT / "stl"
    stl.mkdir(parents=True, exist_ok=True)
    rows = []
    for n, m in parts.items():
        lo = np.array(m.bounding_box()[:3]); hi = np.array(m.bounding_box()[3:])
        tm = to_tm(m.translate([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]]))
        assert tm.is_watertight, n
        tm.export(stl / f"{n}.stl")
        g = m.volume() * density(n, m)
        mi = PART_INFO[n]
        rows.append({"part": n, "group": "tvc" if n in TVC else "rocket", "qty": counts[n], "material": mat(n)[0],
                     "mass_each_g": round(g, 2), "mass_total_g": round(g * counts[n], 2), "key_dims_mm": mi[2],
                     "envelope_mm": " x ".join(f"{e:.1f}" for e in hi - lo), "make": mi[1].split(":")[0].split(",")[0],
                     "how_to_make": mi[1], "notes": mi[3]})
    with open(OUT / "bom.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    return rows, counts


def mass_props(placed):
    m_tot, mz = 0.0, 0.0
    for it in placed:
        g = it["m"].volume() * density(it["name"], it["m"])
        z = to_tm(it["m"]).center_mass[2] if it["m"].volume() > 0 else 0
        m_tot += g; mz += g * z
    return m_tot, mz / m_tot


def write_mass_props(placed):
    """Mass, CG and pitch/yaw inertia about the CG at liftoff and at burnout (propellant 83 g gone), from the meshes."""
    out = {}
    for case, mot in (("liftoff", C.mot_mass), ("burnout", C.mot_mass - 83.0)):
        M, S1, J = 0.0, np.zeros(3), np.zeros((3, 3))
        for it in placed:
            tm = to_tm(it["m"])
            g = (mot if it["name"] == "motor_G8ST-P" else it["m"].volume() * density(it["name"], it["m"])) * 1e-3   # kg
            if g <= 0:
                continue
            tm.density = g / (tm.volume * 1e-9)          # kg/m3 with the mesh in mm
            c = tm.center_mass * 1e-3
            I = tm.moment_inertia * 1e-15                # kg m2 about its own CG (mm^5 * kg/m3 -> kg m2)
            M += g; S1 += g * c
            J += I + g * (np.dot(c, c) * np.eye(3) - np.outer(c, c))
        cg = S1 / M
        Jc = J - M * (np.dot(cg, cg) * np.eye(3) - np.outer(cg, cg))
        out[case] = (M, cg, Jc)
    lines = ["Mass properties from the CAD (printed parts counted as solid plastic; bought parts at their listed mass)", ""]
    for case, (M, cg, Jc) in out.items():
        lines += [f"{case}:", f"  mass {M * 1e3:.1f} g", f"  CG z = {cg[2] * 1e3:.1f} mm above the gimbal pivot (x {cg[0] * 1e3:+.1f}, y {cg[1] * 1e3:+.1f})",
                  f"  inertia about the CG: Ixx {Jc[0, 0]:.5f}, Iyy {Jc[1, 1]:.5f}, Izz {Jc[2, 2]:.6f} kg m2", ""]
    (OUT / "mass_properties.txt").write_text("\n".join(lines))
    return out


def main(fast=False):
    t0 = time.time()
    parts, placed = build()
    rows, counts = write_bom(parts, placed)
    print(f"parts built {time.time() - t0:.1f} s")
    ov = overlaps(placed)
    print("overlaps:", ov)
    sweep = [] if fast else sweep_check()
    for s in sweep:
        print("sweep", s[0], s[1], "clash" if s[2] else "clear", s[2][:3])
    # smallest clearances over the four full-deflection corners
    g = C.gimbal_max
    pairs = (("motor_mount", "pushrod_B", "motor-mount tube to pushrod B"), ("motor_mount", "pushrod_A", "motor-mount tube to pushrod A"),
             ("link@botB", "body_tube", "ball link B to body tube"), ("link@botA", "body_tube", "ball link A to body tube"),
             ("motor_G8ST-P", "body_tube", "motor to the tube's aft edge"), ("clamp_collar", "body_tube", "clamp collar to body tube"),
             ("outer_ring", "gimbal_frame", "outer ring to frame"), ("link@botB", "gimbal_frame", "ball link B to frame"),
             ("link@botA", "gimbal_frame", "ball link A to frame"), ("motor_mount", "outer_ring", "motor mount to outer ring"),
             ("motor_mount", "servo@A", "motor mount to servo A"), ("motor_mount", "servo@B", "motor mount to servo B"))
    gaps = {lab: 99.0 for *_, lab in pairs}
    if not fast:
        for ax_, ay_ in product((-g, g), (-g, g)):
            _, pd = build(ax_, ay_)
            byt = {it["tag"]: it["m"] for it in pd}
            for a, b, lab in pairs:
                gaps[lab] = min(gaps[lab], min_gap(byt[a], byt[b]))
    gaps = list(gaps.items())
    print(gaps)
    write_checks(placed, ov, sweep, gaps)
    tvc = [it for it in placed if is_tvc(it)]
    x = explode(placed)
    xt = [it for it in x if is_tvc(it)]
    export_stl(tvc, OUT / "tvc_assembled.stl")
    export_stl(xt, OUT / "tvc_exploded.stl")
    export_stl(placed, OUT / "rocket_assembled.stl")
    export_stl(x, OUT / "rocket_exploded.stl")
    viewer(placed, OUT / "viewer_rocket.html", "TVC rocket for the AeroTech G8ST-P (design, not built): click legend entries to hide parts")
    viewer(xt, OUT / "viewer_tvc_exploded.html", "TVC mount, exploded (design, not built)", ghost=())
    write_mass_props(placed)
    m, zcg = mass_props(placed)
    mb = m - FIXED_MASS["motor_G8ST-P"] + 74.0      # burnout: 83 g propellant gone
    print(f"{len(parts)} unique parts, {len(placed)} placed; liftoff mass {m:.1f} g, CG z = {zcg:.1f} mm "
          f"({zcg:.1f} mm above the pivot); burnout {mb:.1f} g; {time.time() - t0:.1f} s")
    if not fast:
        sys.path.insert(0, str(OUT))
        import drawings
        drawings.make_all(parts, placed, x, rows, counts, (m, zcg, mb))
    return parts, placed


if __name__ == "__main__":
    main(fast="--fast" in sys.argv)
