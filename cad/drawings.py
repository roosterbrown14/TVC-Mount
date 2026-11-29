"""Drawing package for cad/build.py: shaded renders (z-buffer, colour = material), labelled cutaway, exploded views,
deflection views, parts sheet and the wiring diagram. Called from build.py (not run on its own)."""
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Patch, Circle, Rectangle, FancyArrowPatch, Wedge  # noqa: E402
import trimesh  # noqa: E402

import build as B  # noqa: E402

OUT = B.OUT
plt.rcParams.update({"font.size": 9, "font.family": "DejaVu Sans"})


def rgb(h):
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255 for i in (0, 2, 4))


# --------------------------------------------------------------------------- z-buffer renderer
def render(items, view=(0.9, 0.6, 1.0), up=(0, 1, 0), width=1600, height=None, ss=2, margin=0.03, max_edge=3.0, bounds=None):
    """Orthographic shaded render of [(trimesh, rgb)] with a depth buffer and silhouette/crease outlines.
    Returns (image, project) where project(P) -> (pixel xy, visible flag)."""
    c = np.asarray(view, float); c /= np.linalg.norm(c)
    u = np.asarray(up, float); u = u - (u @ c) * c; u /= np.linalg.norm(u)
    Rm = np.stack([np.cross(u, c), u, c])
    if max_edge:
        items = [(trimesh.Trimesh(*trimesh.remesh.subdivide_to_size(t.vertices, t.faces, max_edge, max_iter=10), process=False), col)
                 for t, col in items]
    V = [t.vertices @ Rm.T for t, _ in items]
    allv = np.concatenate(V) if bounds is None else np.asarray(bounds, float) @ Rm.T
    lo, hi = allv.min(0), allv.max(0)
    if height is None:
        height = int(width * (hi[1] - lo[1]) / (hi[0] - lo[0])) + 2 * int(margin * width)
    W, H = width * ss, height * ss
    s = min(W * (1 - 2 * margin) / (hi[0] - lo[0]), H * (1 - 2 * margin) / (hi[1] - lo[1]))
    ox = (W - s * (hi[0] - lo[0])) / 2 - s * lo[0]
    oy = (H - s * (hi[1] - lo[1])) / 2 + s * hi[1]
    L = np.array([-0.35, 0.55, 0.75]); L /= np.linalg.norm(L)
    zbuf = np.full(W * H, -np.inf); fbuf = np.full(W * H, -1, np.int64)
    cols, nrm, pid, off = [], [], [], 0
    for ii, ((tm, col), v) in enumerate(zip(items, V)):
        F = tm.faces; T = v[F]
        X = T[:, :, 0] * s + ox; Y = oy - T[:, :, 1] * s; D = T[:, :, 2]
        n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
        hv = L + np.array([0, 0, 1.0]); hv /= np.linalg.norm(hv)
        shade = 0.40 + 0.60 * np.abs(n @ L)
        cols.append(np.clip(np.asarray(col)[None] * shade[:, None] + 0.16 * (np.abs(n @ hv) ** 30)[:, None], 0, 1))
        nrm.append(n); pid.append(np.full(len(F), ii))
        x0 = np.floor(X.min(1)).astype(int); x1 = np.ceil(X.max(1)).astype(int)
        y0 = np.floor(Y.min(1)).astype(int); y1 = np.ceil(Y.max(1)).astype(int)
        kw = (2 ** np.ceil(np.log2(np.maximum(x1 - x0, 1)))).astype(int); kh = (2 ** np.ceil(np.log2(np.maximum(y1 - y0, 1)))).astype(int)
        area = (X[:, 1] - X[:, 0]) * (Y[:, 2] - Y[:, 0]) - (X[:, 2] - X[:, 0]) * (Y[:, 1] - Y[:, 0])
        ok = (np.abs(area) > 1e-9) & (x1 >= 0) & (y1 >= 0) & (x0 < W) & (y0 < H)
        keys = kw.astype(np.int64) * 100000 + kh
        for key in np.unique(keys[ok]):
            sel = np.where(ok & (keys == key))[0]
            kx, ky = int(key // 100000), int(key % 100000)
            chunk = max(1, int(1e6 // (kx * ky)))
            for a0 in range(0, len(sel), chunk):
                f = sel[a0:a0 + chunk]
                gx = x0[f][:, None, None] + np.arange(kx)[None, None, :]
                gy = y0[f][:, None, None] + np.arange(ky)[None, :, None]
                px, py = gx + 0.5, gy + 0.5
                Xf, Yf, ar = X[f][:, :, None, None], Y[f][:, :, None, None], area[f][:, None, None]
                w0 = ((Xf[:, 1] - px) * (Yf[:, 2] - py) - (Xf[:, 2] - px) * (Yf[:, 1] - py)) / ar
                w1 = ((Xf[:, 2] - px) * (Yf[:, 0] - py) - (Xf[:, 0] - px) * (Yf[:, 2] - py)) / ar
                w2 = 1 - w0 - w1
                inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6) & (gx >= 0) & (gx < W) & (gy >= 0) & (gy < H)
                fi, yi, xi = np.nonzero(inside)
                if not len(fi):
                    continue
                Df = D[f]
                dd = w0[fi, yi, xi] * Df[fi, 0] + w1[fi, yi, xi] * Df[fi, 1] + w2[fi, yi, xi] * Df[fi, 2]
                pix = gy[fi, yi, 0] * W + gx[fi, 0, xi]
                order = np.lexsort((-dd, pix))
                pix, dd, fsel = pix[order], dd[order], f[fi[order]]
                first = np.r_[True, pix[1:] != pix[:-1]]
                pix, dd, fsel = pix[first], dd[first], fsel[first]
                better = dd > zbuf[pix]
                zbuf[pix[better]] = dd[better]; fbuf[pix[better]] = fsel[better] + off
        off += len(F)
    cols = np.concatenate(cols); nrm = np.concatenate(nrm); pid = np.concatenate(pid)
    img = np.ones((W * H, 3)); hit = fbuf >= 0
    img[hit] = cols[fbuf[hit]]
    img = img.reshape(H, W, 3)
    fb = fbuf.reshape(H, W); zb = zbuf.reshape(H, W)
    P = np.where(fb >= 0, pid[np.maximum(fb, 0)], -1)
    N = np.where((fb >= 0)[..., None], nrm[np.maximum(fb, 0)], 0)
    edge = np.zeros((H, W), bool)
    for dy, dx in ((0, 1), (1, 0)):
        a = (slice(0, H - dy), slice(0, W - dx)); b = (slice(dy, H), slice(dx, W))
        e = (P[a] != P[b]) | (np.abs(np.nan_to_num(zb[a], neginf=-1e6) - np.nan_to_num(zb[b], neginf=-1e6)) > 1.0)
        e |= (np.sum(N[a] * N[b], -1) < 0.6) & (P[a] >= 0)
        edge[a] |= e
    img[edge] *= 0.25
    img = img.reshape(height, ss, width, ss, 3).mean((1, 3))

    def project(Pts, tol=0.6):
        q = np.atleast_2d(np.asarray(Pts, float)) @ Rm.T
        x, y = q[:, 0] * s + ox, oy - q[:, 1] * s
        xi, yi = np.clip(x.astype(int), 0, W - 1), np.clip(y.astype(int), 0, H - 1)
        vis = q[:, 2] >= zb[yi, xi] - tol
        return np.c_[x, y] / ss, vis
    return img, project


def crop(img, pad=12):
    ink = np.where(img.min(2) < 0.985)
    y0, y1 = max(ink[0].min() - pad, 0), min(ink[0].max() + pad, img.shape[0])
    x0, x1 = max(ink[1].min() - pad, 0), min(ink[1].max() + pad, img.shape[1])
    return img[y0:y1, x0:x1], np.array([x0, y0])


def spread(v, lo, hi, gap):
    o = np.argsort(v); x = np.asarray(v, float)[o].copy()
    for i in range(1, len(x)):
        x[i] = max(x[i], x[i - 1] + gap)
    if len(x) and x[-1] > hi:
        x[-1] = hi
        for i in range(len(x) - 2, -1, -1):
            x[i] = min(x[i], x[i + 1] - gap)
    x += np.clip(np.mean(v) - np.mean(x), lo - x[0], hi - x[-1]) if len(x) else 0
    out = np.empty_like(x); out[o] = x
    return out


def side_labels(ax, pts, texts, W, H, margin=330, fs=9, xsplit=None, gap=None):
    """Labels in columns left and right of an image, leader lines to the points (pixel coords)."""
    pts = np.asarray(pts, float)
    left = pts[:, 0] < (W / 2 if xsplit is None else xsplit)
    for side, sel in ((-1, left), (1, ~left)):
        idx = np.where(sel)[0]
        if not len(idx):
            continue
        ys = spread(pts[idx, 1], 0.06 * H, H - 20, gap or 0.05 * H)
        for k, y in zip(idx, ys):
            x = -25 if side < 0 else W + 25
            ax.annotate(texts[k], xy=pts[k], xytext=(x, y), ha="right" if side < 0 else "left", va="center", fontsize=fs,
                        arrowprops=dict(arrowstyle="-", lw=0.6, color="#222", shrinkA=2, shrinkB=0),
                        bbox=dict(fc="white", ec="#999", lw=0.5, pad=1.6))
            ax.plot(*pts[k], "o", ms=3, color="#111")
    ax.set_xlim(-margin, W + margin); ax.set_ylim(H, 0)


def mat_legend(ax_or_fig, names, **kw):
    keys = list(dict.fromkeys(B.PART_INFO[n][0] for n in names))
    hs = [Patch(fc=B.MATS[k][2], ec="#333", lw=0.5, label=B.MATS[k][0]) for k in keys]
    return ax_or_fig.legend(handles=hs, title="Colour = material", frameon=False, **kw)


def items_of(lst):
    return [(B.to_tm(it["m"]), rgb(B.mat(it["name"])[2])) for it in lst]


def save(fig, name, dpi=130):
    fig.savefig(OUT / name, dpi=dpi, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def shells_cut(lst, names, keep_side=1):
    """Remove the half (y < 0 if keep_side = 1) of the listed shell parts so the inside shows."""
    cut = B.box(-200, 200, -200, 0, -400, 900) if keep_side > 0 else B.box(-200, 200, 0, 200, -400, 900)
    out = []
    for it in lst:
        m = it["m"] - cut if it["name"] in names else it["m"]
        if not m.is_empty():
            out.append(dict(it, m=m))
    return out


SHELLS = {"body_tube", "nose_cone", "launch_lug", "gimbal_frame", "servo_mount", "bulkhead", "pusher", "parachute_pack", "spring"}


# --------------------------------------------------------------------------- rocket cutaway
def rocket_cutaway(placed, mass):
    lst = shells_cut(placed, SHELLS, keep_side=-1)
    img, proj = render(items_of(lst), view=(0.45, 1.0, 0.18), up=(0, 0, 1), width=1100, max_edge=4.0)
    img, o = crop(img)
    H, W = img.shape[:2]
    calls = [("Nose cone, PETG, tangent ogive (0.9 mm wall)", (0, -15, 400)),
             ("M4 screw eye: nose end of the shock cord + release string", (0, 0, 298)),
             ("Parachute 24 in + Kevlar shock cord", (0, 27, 250)),
             ("Pusher plate", (31, 0, 224.6)), ("Spring pushes chute + nose off", (6, 9, 205)),
             ("Bulkhead + M4 screw eye (shock cord)", (10, 20, 187)),
             ("SG90 deploy servo: holds the nose string", (5, 14.5, 160)),
             ("Teensy 4.1 flight computer (logs to micro-SD)", (-13, 9.2, 125)),
             ("BMI088 gyro + accelerometer", (11, 9.2, 135)), ("BMP390 barometer", (11, 9.2, 90)),
             ("Perfboard on 4 M2 standoffs", (-24, 5.6, 100)),
             ("Avionics sled (2S LiPo + 5 V regulator on the back)", (-30, 0.8, 140)),
             ("Servo mount, PETG", (-25, -20, 50)),
             ("MG90S servo A (outer ring, about x)", (-9, 22.5, 50)),
             ("MG90S servo B (motor mount, about y)", (3, 17.2, 60)),
             ("M2 ball-link pushrods", (26.9, 0, 30)),
             ("Outer gimbal ring", (0, 25, 2)), ("Gimbal frame, bonded in the tube", (-20.9, -20.9, 0)),
             ("Motor mount (inner gimbal), ASA", (0, 16.5, -20)),
             ("AeroTech G8ST-P, 29 × 156 mm", (0, 14.5, -110)),
             ("Body tube Estes BT-80, Ø66 × 420", (-30, -12.5, -80))]
    p, vis = proj([c[1] for c in calls])
    p = p - o
    print("cutaway: hidden callouts:", [calls[i][0] for i in range(len(calls)) if not vis[i]])
    fig, ax = plt.subplots(figsize=(13, 17))
    ax.imshow(img)
    side_labels(ax, p, [c[0] for c in calls], W, H, margin=560, fs=10, gap=0.036 * H)
    ax.set_axis_off()
    keys = list(dict.fromkeys(B.PART_INFO[it["name"]][0] for it in lst))
    hs = [Patch(fc=B.MATS[k][2], ec="#333", lw=0.5, label=B.MATS[k][0]) for k in keys]
    fig.legend(handles=hs, loc="lower center", ncol=3, frameon=False, fontsize=9, title="Colour = material")
    m, zcg, mb = mass
    L = B.C.nose_z0 + B.C.nose_L - (B.C.mot_top - B.C.mot_L)
    ax.text(0.0, 0.03, f"Length {L:.0f} mm (nose tip to nozzle), Ø66 mm\nLiftoff ≈ {m:.0f} g (printed parts counted solid)\n"
            f"CG {zcg:.0f} mm above the gimbal pivot", transform=ax.transAxes, fontsize=10, va="bottom",
            bbox=dict(fc="#f7f7f7", ec="#999", lw=0.5, pad=5))
    ax.set_title("TVC rocket for the AeroTech G8ST-P: front half of the airframe removed (design, not built)", fontsize=13)
    fig.subplots_adjust(bottom=0.08)
    save(fig, "rocket_cutaway.png", 110)


# --------------------------------------------------------------------------- TVC close-up
def tvc_view(placed):
    lst = [it for it in placed if B.is_tvc(it)]
    lst = shells_cut(lst, {"servo_mount", "gimbal_frame"})
    img, proj = render(items_of(lst), view=(0.9, -1.0, 0.55), up=(0, 0, 1), width=1500)
    img, o = crop(img)
    H, W = img.shape[:2]
    calls = [("Servo mount (half shown)", (-31, 2, 66)), ("MG90S servo A", (-15, -2, 64)), ("MG90S servo B", (8, 11, 66)),
             ("Horn A, 15 mm hole", (-6, 23, 50)), ("Horn B, 11 mm hole", (22.5, 6, 50)),
             ("M2 ball link (4 off)", (26.9, 0, 50)), ("Pushrod A: M2 rod", (0, 26.9, 30)), ("Pushrod B: M2 rod", (26.9, 0, 30)),
             ("Ear on the outer ring", (0, 22, 12)), ("Ear on the motor mount", (20, 0, 14.5)),
             ("Outer ring: tilts about x", (-20, -12, 4.5)), ("Inner pins Ø3 in MR63ZZ bearings", (0, -24, 0)),
             ("Outer pins Ø3 in MR63ZZ bearings", (29, 0, 0)),
             ("Gimbal frame (half shown)", (-31, 0, 4)), ("Motor mount: tilts about y", (16.5, -2, -25)),
             ("Split clamp collar + M2 screw", (-12, -12, -44)), ("G8ST-P motor", (14.5, 0, -100))]
    p, vis = proj([c[1] for c in calls])
    p = p - o
    fig, ax = plt.subplots(figsize=(15, 14))
    ax.imshow(img)
    side_labels(ax, p, [c[0] for c in calls], W, H, margin=430, fs=10, gap=0.045 * H)
    ax.set_axis_off()
    mat_legend(ax, sorted({it["name"] for it in lst}), loc="lower left", fontsize=8.5, title_fontsize=9)
    ax.set_title("2-axis TVC mount: gimbal, servos and linkage (design, not built)", fontsize=13)
    save(fig, "tvc_mount.png", 110)


# --------------------------------------------------------------------------- exploded views
TVC_ORDER = ["gimbal_frame", "bearing_MR63ZZ", "outer_ring", "pin_3x8", "motor_mount", "clamp_collar", "screw_M2x10", "nut_M2",
             "motor_G8ST-P", "servo_mount", "servo_MG90S", "screw_M2x8", "servo_horn", "ball_link_M2", "pushrod_A", "pushrod_B"]
ROCKET_ORDER = TVC_ORDER + ["body_tube", "launch_lug", "avionics_sled", "standoff_M2", "perfboard", "teensy_4.1", "imu_BMI088",
                            "baro_BMP390", "regulator_5V", "battery_2S_300mAh", "servo_SG90", "bulkhead", "screw_eye_M4", "nut_M4",
                            "spring", "pusher", "parachute_pack", "nose_cone"]


def balloons(ax, img, proj, o, items, order, counts, H, W, side_space=None):
    pts = []
    for n in order:
        best = None
        for it in (i for i in items if i["name"] == n):
            v = B.to_tm(it["m"]).vertices
            pp, vis = proj(v)
            pp = pp[vis] if vis.any() else pp
            c = pp.mean(0)
            k = np.argmin(np.linalg.norm(pp - c, axis=1))
            cand = pp[k]
            if best is None or cand[0] > best[0]:
                best = cand
        pts.append(best - o)
    pts = np.array(pts)
    left = pts[:, 0] < W * 0.5
    for sel, xl in ((left, -60), (~left, W + 60)):
        idx = np.where(sel)[0]
        ys = spread(pts[idx, 1], 30, H - 30, 0.032 * H)
        for k, y in zip(idx, ys):
            ax.annotate(str(k + 1), xy=pts[k], xytext=(xl, y), ha="center", va="center", fontsize=10, fontweight="bold",
                        arrowprops=dict(arrowstyle="-", lw=0.6, color="#333", shrinkA=9, shrinkB=0),
                        bbox=dict(boxstyle="circle,pad=0.3", fc="white", ec="#222", lw=0.8))
            ax.plot(*pts[k], "o", ms=2.5, color="#111")
    ax.set_xlim(-120, W + 120); ax.set_ylim(H + 20, -20); ax.set_axis_off()
    table = "\n".join(f"{i:>2}  {B.LABEL[n]} ×{counts[n]}" for i, n in enumerate(order, 1))
    ax.text(1.02, 0.99, "Item  part × qty\n" + table, transform=ax.transAxes, va="top", ha="left", fontsize=9.5,
            family="DejaVu Sans Mono")


def tvc_exploded(x, counts):
    lst = [it for it in x if B.is_tvc(it)]
    img, proj = render(items_of(lst), view=(1.0, -0.9, 0.35), up=(0, 0, 1), width=1300)
    img, o = crop(img)
    H, W = img.shape[:2]
    fig, ax = plt.subplots(figsize=(15, 17))
    ax.imshow(img)
    balloons(ax, img, proj, o, lst, TVC_ORDER, counts, H, W)
    mat_legend(ax, TVC_ORDER, loc="lower left", bbox_to_anchor=(1.0, 0.0), fontsize=8.5, title_fontsize=9)
    ax.set_title("TVC mount exploded (numbers = assembly order in docs/build_guide.md). Design, not built.", fontsize=13)
    save(fig, "tvc_exploded_3d.png", 105)


def rocket_exploded(x, counts):
    img, proj = render(items_of(x), view=(1.0, -1.0, 0.25), up=(0, 0, 1), width=1100, max_edge=4.0)
    img, o = crop(img)
    H, W = img.shape[:2]
    fig, ax = plt.subplots(figsize=(14, 22))
    ax.imshow(img)
    balloons(ax, img, proj, o, x, ROCKET_ORDER, counts, H, W)
    mat_legend(ax, ROCKET_ORDER, loc="lower left", bbox_to_anchor=(1.0, 0.0), fontsize=8.5, title_fontsize=9)
    ax.set_title("Whole rocket exploded (design, not built)", fontsize=13)
    save(fig, "rocket_exploded_3d.png", 95)


# --------------------------------------------------------------------------- deflection
def deflection():
    g = B.C.gimbal_max
    cases = [(0, 0, "centred"), (g, 0, f"outer ring +{g:.0f}° (about x)\nservo A turns"),
             (0, g, f"inner ring +{g:.0f}° (about y)\nservo B turns"), (g, -g, f"outer +{g:.0f}°, inner −{g:.0f}°")]
    show = B.TVC - {"servo_mount"}
    fig, axs = plt.subplots(1, 4, figsize=(20, 9))
    for ax, (a, b, t) in zip(axs, cases):
        _, placed = B.build(a, b)
        lst = shells_cut([it for it in placed if it["name"] in show and B.is_tvc(it)], {"gimbal_frame"})
        bounds = [(-35, -35, -130), (35, 35, 75)]
        bb = np.array([[x, y, z] for x in (-35, 35) for y in (-35, 35) for z in (-130, 75)])
        img, _ = render(items_of(lst), view=(1.0, -1.0, 0.3), up=(0, 0, 1), width=700, bounds=bb)
        ax.imshow(img); ax.set_axis_off(); ax.set_title(t, fontsize=12)
    fig.suptitle(f"Gimbal at its ±{g:.0f}° mechanical limits (the firmware limits it to ±5°). Every case is interference-checked "
                 "(cad/interference.txt).", fontsize=13)
    save(fig, "tvc_deflection.png", 100)


# --------------------------------------------------------------------------- parts sheet (printed parts)
PRINTED = [("motor_mount", "ASA / PETG-CF, lip down, 4 walls, 40 %", (1, -1, 0.6)),
           ("clamp_collar", "ASA, flat, 100 %", (1, -1, 1.2)),
           ("outer_ring", "PETG, flat, 4 walls, 50 %", (1, -1, 1.0)),
           ("gimbal_frame", "PETG, flat, 3 walls, 40 %", (1, -1, 1.0)),
           ("servo_mount", "PETG, top disc down, 3 walls, 25 %", (1, -1, 0.8)),
           ("avionics_sled", "PETG, on its end ring, 3 walls, 30 %", (1, -1, 0.5)),
           ("bulkhead", "PETG, flat, 4 walls, 40 %", (1, -1, 1.2)),
           ("pusher", "PETG, flat, 100 %", (1, -1, 1.2)),
           ("nose_cone", "PETG, base down, 2 walls, 0 % (vase-like)", (1, -1, 0.4))]


def parts_sheet(parts, rows):
    mass = {r["part"]: r["mass_each_g"] for r in rows}
    dims = {r["part"]: r["key_dims_mm"] for r in rows}
    fig, axs = plt.subplots(3, 3, figsize=(17, 17))
    for ax, (n, how, view) in zip(axs.flat, PRINTED):
        img, _ = render([(B.to_tm(parts[n]), rgb(B.mat(n)[2]))], view=view, up=(0, 0, 1), width=600)
        img, _ = crop(img)
        ax.imshow(img); ax.set_axis_off()
        ax.set_title(f"{B.LABEL[n]}  ·  stl/{n}.stl\n{dims[n]}\n{how}  ·  {mass[n]:.1f} g solid", fontsize=9.5)
    fig.suptitle("Printed parts (masses are for solid plastic; printed at the infill shown they weigh about 60-80 % of that)",
                 fontsize=13)
    save(fig, "parts_sheet.png", 100)


# --------------------------------------------------------------------------- wiring
def wiring():
    fig, ax = plt.subplots(figsize=(16, 10))
    ax.set_xlim(0, 160); ax.set_ylim(0, 100); ax.set_axis_off()

    def blk(x, y, w, h, title, lines=(), fc="#eef3f8"):
        ax.add_patch(Rectangle((x, y), w, h, fc=fc, ec="#223", lw=1.2))
        ax.text(x + w / 2, y + h - 2.6, title, ha="center", va="top", fontsize=11, fontweight="bold")
        for i, l in enumerate(lines):
            ax.text(x + 1.5, y + h - 7.5 - 3.3 * i, l, ha="left", va="top", fontsize=8.8, family="DejaVu Sans Mono")

    def wire(pts, c, lw=2.0, label=None, lp=None):
        p = np.array(pts, float)
        ax.plot(p[:, 0], p[:, 1], color=c, lw=lw, solid_capstyle="round", zorder=0.5)
        if label:
            q = lp if lp is not None else p[len(p) // 2]
            ax.text(*q, label, fontsize=8.5, color=c, ha="center", va="center", bbox=dict(fc="white", ec="none", pad=0.6))

    blk(3, 62, 26, 22, "2S LiPo", ["7.4 V nom, 8.4 V full", "300 mAh, ≥ 25C", "XT30 / JST-PH lead"], fc="#fff5d6")
    blk(36, 70, 18, 12, "Power switch", ["slide / screw", "through tube wall"])
    blk(62, 62, 28, 22, "Pololu D24V22F5", ["5 V, 2.5 A step-down", "VIN  GND  VOUT", "470 µF on VOUT"], fc="#e8f5e9")
    blk(100, 34, 34, 54, "Teensy 4.1", ["VIN ← 5 V", "GND", "3.3V → sensors", "pin 18 SDA, 19 SCL", "pin 2 → servo A (outer)",
                                           "pin 3 → servo B (inner)", "pin 4 → deploy servo", "pin 5 → buzzer", "pin 13 LED",
                                           "A0 (14) ← battery ÷ 3", "micro-SD: flight log"], fc="#e3f2fd")
    blk(140, 66, 18, 18, "BMI088", ["I2C", "acc 0x18/19", "gyro 0x68/69"], fc="#f3e5f5")
    blk(140, 42, 18, 18, "BMP390", ["I2C", "addr 0x77"], fc="#f3e5f5")
    for i, (t, sub) in enumerate((("Servo A", "MG90S, outer ring"), ("Servo B", "MG90S, motor mount"), ("Deploy", "SG90, nose release"))):
        blk(56 + 24 * i - 24 * (i == 2) * 0, 4, 20, 16, t, [sub], fc="#fbe9e7")
    blk(5, 30, 26, 18, "Battery monitor", ["10 kΩ / 4.7 kΩ divider", "8.4 V → 2.7 V at A0"])
    blk(5, 6, 26, 16, "Buzzer", ["5 V active buzzer", "via 2N7000 on pin 5"])
    red, blk_, sig, i2c = "#d62728", "#222222", "#1f77b4", "#9467bd"
    wire([(29, 78), (36, 78)], red, label="+7.4 V", lp=(32.5, 80))
    wire([(54, 78), (62, 78)], red)
    wire([(29, 66), (62, 66)], blk_, label="GND", lp=(45, 64))
    wire([(90, 78), (96, 78), (96, 82), (100, 82)], red, label="+5 V", lp=(95, 80))
    wire([(90, 70), (94, 70), (94, 26), (66, 26), (66, 20)], red)
    wire([(94, 26), (90, 26), (90, 20)], red)
    wire([(66, 26), (42, 26), (42, 20)], red, label="+5 V servo rail", lp=(55, 28))
    wire([(90, 66), (92, 66), (92, 23), (44, 23), (44, 20)], blk_)
    wire([(92, 23), (68, 23), (68, 20)], blk_); wire([(92, 23), (92, 20)], blk_)
    wire([(100, 60.7), (78, 60.7), (78, 32), (62, 32), (62, 20)], sig, 1.4, "pin 2", (82, 58.8))
    wire([(100, 57.4), (80, 57.4), (80, 34), (86, 34), (86, 20)], sig, 1.4, "pin 3", (84, 55.5))
    wire([(100, 54.1), (98, 54.1), (98, 30), (40, 30), (40, 20)], sig, 1.4, "pin 4", (60, 31.8))
    wire([(134, 74), (140, 74)], i2c, 1.6, "SDA/SCL", (137, 76.5)); wire([(137, 74), (137, 51), (140, 51)], i2c, 1.6)
    wire([(134, 70), (138.5, 70), (138.5, 47), (140, 47)], red, 1.2)
    ax.text(137, 86, "3.3 V from the Teensy", fontsize=8, ha="center", color=red)
    wire([(18, 62), (18, 48)], red, 1.2, "batt +", (21.5, 55))
    wire([(31, 39), (100, 39)], sig, 1.2, "to A0", (60, 41))
    wire([(31, 14), (48, 14), (48, 2), (110, 2), (110, 34)], sig, 1.2, "pin 5", (75, 3.8))
    ax.text(80, 97, "TVC rocket wiring (servos are powered from the 5 V regulator, never from the Teensy's 3.3 V)",
            ha="center", fontsize=13, fontweight="bold")
    ax.text(80, 93, "Twist each servo's 3 wires; mount the 470 µF capacitor right at the servo rail; keep I2C leads under 10 cm.",
            ha="center", fontsize=10)
    save(fig, "wiring_diagram.png", 110)


def make_all(parts, placed, x, rows, counts, mass):
    rocket_cutaway(placed, mass)
    tvc_view(placed)
    tvc_exploded([it for it in x], counts)
    rocket_exploded(x, counts)
    deflection()
    parts_sheet(parts, rows)
    wiring()
