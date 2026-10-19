# Generates doc/robogami_dimensions.png
#
# Usage (ROS sourced, URDF already generated):
#   python3 plot_robogami_dimensions.py [path/to/config.yaml]  (defaults to ../etc/robogami_config.yaml)

import sys
import yaml
import numpy as np
import matplotlib.pyplot as plt
import xml.etree.ElementTree as ET
from math import sqrt, tan, atan2, radians, degrees, cos, sin
from pathlib import Path
from stl import mesh as stl_mesh
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.patches import Arc
from show_urdf import compute_stance

config_file = Path(sys.argv[1] if len(sys.argv) > 1 else "../etc/robogami_config_small.yaml")
with open(config_file, "r") as f:
    c = yaml.safe_load(f)
robot = "robogami_" + config_file.stem.replace("robogami_config_", "")
pkg = config_file.resolve().parent.parent
urdf_text = (pkg / "urdf" / f"{robot}.urdf").read_text()

MM = 1000.0
DIM = "tab:blue"   # dimension lines/labels
GRAY = "0.55"

# ---------------------------------------------------------------------------------------------
# URDF forward kinematics in stance: world transform of every link + its visual mesh triangles
# ---------------------------------------------------------------------------------------------
def rpy2R(r, p, y):
    cr, sr, cp, sp, cy, sy = cos(r), sin(r), cos(p), sin(p), cos(y), sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])

def axis_R(a, t):
    a = a / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + sin(t)*K + (1 - cos(t))*K@K

def origin_T(el):
    T = np.eye(4)
    if el is not None:
        T[:3, :3] = rpy2R(*[float(v) for v in el.get("rpy", "0 0 0").split()])
        T[:3, 3] = [float(v) for v in el.get("xyz", "0 0 0").split()]
    return T

root = ET.fromstring(urdf_text)
q = compute_stance(urdf_text)
children = {}
for j in root.findall("joint"):
    children.setdefault(j.find("parent").get("link"), []).append(j)
X = {"base": np.eye(4)}
stack = ["base"]
while stack:
    p = stack.pop()
    for j in children.get(p, []):
        T = X[p] @ origin_T(j.find("origin"))
        if j.get("type") == "revolute":
            R = np.eye(4)
            R[:3, :3] = axis_R(np.array([float(v) for v in j.find("axis").get("xyz").split()]), q.get(j.get("name"), 0.0))
            T = T @ R
        X[j.find("child").get("link")] = T
        stack.append(j.find("child").get("link"))

materials = {m.get("name"): [float(v) for v in m.find("color").get("rgba").split()]
             for m in root.findall("material") if m.find("color") is not None}
tris = {}    # link -> (triangles in world frame [n,3,3], rgba)
for link in root.findall("link"):
    v = link.find("visual")
    if v is None or link.get("name") not in X:
        continue
    fname = v.find("geometry/mesh").get("filename").split("meshes/")[-1]
    m = stl_mesh.Mesh.from_file(str(pkg / "meshes" / fname))
    T = X[link.get("name")] @ origin_T(v.find("origin"))
    pts = m.vectors.reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
    tris[link.get("name")] = (pts.reshape(-1, 3, 3), materials.get(v.find("material").get("name"), [0.5]*4))

def world(link, p):
    return (X[link] @ np.append(p, 1.0))[:3]

# ---------------------------------------------------------------------------------------------
# Same derived quantities as generate_robot_description_detailed.py
# ---------------------------------------------------------------------------------------------
hex_a, base_t, top_t, leg_t = c["hexagon_side"], c["base_hexagon_thickness"], c["top_hexagon_thickness"], c["leg_thickness"]
base_r = sqrt(3.0) / 2.0 * hex_a                       # center to edge midpoint
motor_w, motor_h, motor_d = c["motor_width"], c["motor_height"], c["motor_depth"]
motor_outer = base_r - c["motor_shift"]                # motor's outer edge, radially
motor_top = base_t / 2.0 + motor_w
axis_r = motor_outer - c["leg_rotation_axis_inward_shift"]
axis_z = motor_top - c["leg_rotation_axis_downward_shift"]
plate_l, plate_w, plate_t = c["leg_plate_length"], c["leg_plate_width"], c["leg_plate_thickness"]
tp_l, tp_w, tp_at = c["top_leg_plate_length"], c["top_leg_plate_width"], c["top_leg_plate_widest_at"]
tp_ang, tp_R, tp_chord = c["top_leg_plate_side_angle"], c["top_leg_plate_cutout_radius"], c["top_leg_plate_cutout_chord"]
top_shift = c["top_leg_attachment_inward_shift"]

# ---------------------------------------------------------------------------------------------
# Drawing helpers
# ---------------------------------------------------------------------------------------------
def dim2(ax, p, q, label, off=(0, 0), color=DIM, fs=8, ext=None, text_off=None, rot=None, **kw):
    """2D dimension line p-q (mm), shifted by off, with extension lines back to p and q."""
    p, q, off = np.array(p, float), np.array(q, float), np.array(off, float)
    a, b = p + off, q + off
    if np.linalg.norm(off) > 0 and ext is not False:
        for s, e in ((p, a), (q, b)):
            ax.plot([s[0], e[0]], [s[1], e[1]], color=color, lw=0.6, ls=":")
    ax.annotate("", xy=a, xytext=b, arrowprops=dict(arrowstyle="<->", color=color, lw=1, shrinkA=0, shrinkB=0))
    mid = (a + b) / 2.0 + (np.array(text_off, float) if text_off is not None else 0)
    d = b - a
    if rot is None:
        rot = degrees(atan2(d[1], d[0]))
        rot = rot - 180 if rot > 90 else rot + 180 if rot < -90 else rot
    kw = {"ha": "center", "va": "center", **kw}
    ax.text(*mid, label, color=color, fontsize=fs, rotation=rot,
            bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.85), **kw)

def leader(ax, xy, xytext, label, color=DIM, fs=8, **kw):
    ax.annotate(label, xy=xy, xytext=xytext, color=color, fontsize=fs,
                arrowprops=dict(arrowstyle="-|>", color=color, lw=0.8, shrinkA=2, shrinkB=0, mutation_scale=8),
                bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.85), **kw)

def dim3(ax, p, q, label, off, fs=8, text_off=(0, 0, 0)):
    """3D dimension line p-q (m, world) shifted by off, ticks + extension lines, label at middle."""
    p, q, off = [np.array(v, float) * MM for v in (p, q, off)]
    a, b = p + off, q + off
    for s, e in ((p, a), (q, b)):
        ax.plot(*zip(s, e), color=DIM, lw=0.6, ls=":")
    ax.plot(*zip(a, b), color=DIM, lw=1.2)
    for e in (a, b):
        ax.scatter(*e, color=DIM, s=6, depthshade=False)
    m = (a + b) / 2.0 + np.array(text_off, float) * MM
    ax.text(*m, label, color=DIM, fontsize=fs, ha="center", va="center", zorder=10,
            bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.85))

def section(ax, links, color="0.8"):
    """Side view of leg1's plane (looking along world +Y): outward radial distance (-x) vs z, mm."""
    for l in links:
        t, rgba = tris[l]
        for tri in t:
            ax.fill(-tri[:, 0] * MM, tri[:, 2] * MM, color=color, ec=color, lw=0.3, zorder=1)


def lab(key, sep="\n"):
    """Label for a config entry: its name only (values differ per variant, see etc/)."""
    return key

# ---------------------------------------------------------------------------------------------
fig = plt.figure(figsize=(18, 13))
gs = fig.add_gridspec(2, 6, height_ratios=[1.15, 1], hspace=0.12, wspace=0.35)

# --- (a) 3D overview ---
ax = fig.add_subplot(gs[0, 0:3], projection="3d")
for l, (t, rgba) in tris.items():
    col = rgba[:3] + [0.18 if rgba[:3] == [0.1, 0.1, 0.1] else 0.9]
    ax.add_collection3d(Poly3DCollection(t * MM, facecolor=col, edgecolor=(0, 0, 0, 0.06), lw=0.2))
# hexagon_side on the free base edge facing the viewer (corners at 210 and 270 deg)
corner = lambda deg: np.array([hex_a * cos(radians(deg)), hex_a * sin(radians(deg)), -base_t / 2])
out = np.array([cos(radians(240)), sin(radians(240)), 0])
dim3(ax, corner(210), corner(270), lab("hexagon_side", " "), off=0.014 * out, text_off=0.010 * out)
top_c = world("topCenter", [0, 0, 0])
h = c["hexagon_hole_diameter"] / 2
across = np.array([cos(radians(-60)), sin(radians(-60)), 0])  # ~screen horizontal at azim=-150
dim3(ax, top_c - h * across, top_c + h * across, lab("hexagon_hole_diameter", " "), off=[0, 0, 0.016], text_off=[0, 0, 0.008])
# motor_depth on motor1 (leg1's): its top outer edge, along the tangential local Y
mo = lambda p: world("motor1", p)
dim3(ax, mo([-motor_h/2, -motor_d/2, motor_w/2]), mo([-motor_h/2, motor_d/2, motor_w/2]), lab("motor_depth", " "),
     off=[-0.004, 0, 0.034], text_off=[0, 0, 0.007])
# callouts: labels in a column just right of the robot (screen-right is `across` at this view)
for name, link, p, z in (("top leg plate", "leg2TopPlate", [-tp_l / 2, 0, 0], 0.105),
                         ("leg plate", "leg2Plate", [-plate_l / 2, 0, 0], 0.055),
                         ("motor\n(red/green/blue: leg1/2/3)", "motor2", [0, 0, 0], 0.010)):
    a = world(link, p)
    b = a + (0.09 - a @ across) * across
    b[2] = z
    ax.plot(*zip(a * MM, b * MM), color="0.3", lw=0.7)
    ax.text(*(b * MM), " " + name, color="0.2", fontsize=9, ha="left", va="center", bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.85))
ax.view_init(elev=16, azim=-150)
ext = 0.075 * MM
ax.set_xlim(-ext, ext); ax.set_ylim(-ext, ext); ax.set_zlim(-0.02 * MM, 0.13 * MM)
ax.set_box_aspect((1, 1, 0.15 / 0.15), zoom=1.45)
for art in ax.get_children():  # zoomed in past the axes box: don't crop the robot
    art.set_clip_on(False)
ax.set_axis_off()
ax.set_title("(a) overview, in stance -- (b)/(c) are leg1's plane seen from the side", fontsize=11)

# --- (b) motor mount, side section through leg1 ---
ax = fig.add_subplot(gs[0, 3:6])
section(ax, ["base", "motor1"])
section(ax, ["leg1Plate"], color="0.62")
section(ax, ["leg1"], color="0.4")
r0, z0 = axis_r * MM, axis_z * MM
ax.plot(r0, z0, marker="o", ms=6, color="tab:red", zorder=5)
ax.text(r0 - 1.5, z0 + 1.5, "l1 axis", color="tab:red", fontsize=9, zorder=5, ha="right")
bt = base_t / 2 * MM
dim2(ax, (base_r * MM, -bt), (base_r * MM, bt), lab("base_hexagon_thickness"), off=(6, 0), ha="left", rot=0, text_off=(2, -8))
mi = (motor_outer - motor_h) * MM
dim2(ax, (mi, motor_top * MM), (motor_outer * MM, motor_top * MM), lab("motor_height", " "), off=(0, 5))
dim2(ax, (mi, bt), (mi, motor_top * MM), lab("motor_width", " "), off=(-5, 0))
dim2(ax, (motor_outer * MM, -bt), (base_r * MM, -bt), lab("motor_shift") + "\n(+ inward)", off=(0, -6), text_off=(4, -6.5), rot=0)
dim2(ax, (axis_r * MM, -bt), (motor_outer * MM, -bt), lab("leg_rotation_axis_inward_shift"), off=(0, -21), text_off=(-6, -5), rot=0)
dim2(ax, (motor_outer * MM, axis_z * MM), (motor_outer * MM, motor_top * MM), lab("leg_rotation_axis_downward_shift"),
     off=(4, 0), text_off=(22, -6), rot=0)
ax.plot([axis_r * MM, motor_outer * MM + 4], [axis_z * MM] * 2, color=DIM, lw=0.6, ls=":")
pm = world("leg1Plate", [-plate_l * 0.75, 0, 0]); lm = world("leg1", [-0.040, 0, 0])
leader(ax, (-pm[0] * MM, pm[2] * MM), (mi - 2, motor_top * MM + 20), "leg plate: " + lab("leg_plate_thickness", " "))
leader(ax, (-lm[0] * MM, lm[2] * MM), (mi - 2, motor_top * MM + 29), "leg: " + lab("leg_thickness", " "))
ax.set_aspect("equal")
ax.set_xlim(mi - 12, base_r * MM + 40); ax.set_ylim(-36, motor_top * MM + 36)
ax.set_xlabel("outward from hexagon center (mm)", fontsize=8)
ax.tick_params(labelsize=7)
ax.set_title("(b) motor mount", fontsize=11)

# --- (c) top hinge, side section through leg1 ---
ax = fig.add_subplot(gs[1, 0:2])
section(ax, ["top"])
section(ax, ["leg1TopPlate"], color="0.62")
section(ax, ["leg1top"], color="0.4")
hinge = world("leg1TopPlate", [0, 0, 0])
hr, hz = -hinge[0] * MM, hinge[2] * MM
ax.plot(hr, hz, marker="o", ms=6, color="tab:red", zorder=5)
ax.text(hr - 2, hz - 2.5, "l1topBase axis", color="tab:red", fontsize=9, zorder=5, va="top", ha="right")
tz = top_c[2] * MM
edge_r = (-top_c[0] + base_r) * MM
dim2(ax, (edge_r, tz - top_t / 2 * MM), (edge_r, tz + top_t / 2 * MM), lab("top_hexagon_thickness"), off=(6, 0),
     ha="left", rot=0, text_off=(2, -6))
# hinge-to-edge dimension, labeled through a leader since 4 mm is too short to hold the text
ax.annotate("", xy=(hr, tz + 6), xytext=(edge_r, tz + 6), arrowprops=dict(arrowstyle="<->", color=DIM, lw=1, shrinkA=0, shrinkB=0))
ax.plot([edge_r] * 2, [tz, tz + 6], color=DIM, lw=0.6, ls=":")
leader(ax, ((hr + edge_r) / 2, tz + 8), (edge_r - 44, tz + 14), lab("top_leg_attachment_inward_shift", " "))
ax.text(edge_r + 0.5, tz + 7.5, "top hexagon edge", color="0.3", fontsize=7, ha="left", va="bottom")
ax.plot([hr] * 2, [hz, tz], color=DIM, lw=0.6, ls=":")
tm = world("leg1TopPlate", [-tp_l * 0.6, 0, 0])
leader(ax, (-tm[0] * MM, tm[2] * MM), (-tm[0] * MM - 25, tm[2] * MM - 14), "top leg plate (leg_thickness)")
ax.set_aspect("equal")
ax.set_xlim(edge_r - 48, edge_r + 34); ax.set_ylim(tz - 30, tz + 18)
ax.set_xlabel("outward from hexagon center (mm)", fontsize=8)
ax.tick_params(labelsize=7)
ax.set_title("(c) top hinge", fontsize=11)

# --- (d) leg plate + lower leg, seen from above the leg's plane ---
ax = fig.add_subplot(gs[1, 2:4])
side_a, side_H, side_b = c["leg_width"], c["leg_length"], c["leg_side_length"]
leg = np.array([[0, -side_a/2], [0, side_a/2], [side_b, side_a/2], [side_H, 0], [side_b, -side_a/2], [0, -side_a/2]]) * MM
plate = np.array([[0, -plate_w/2], [plate_l, -plate_w/2], [plate_l, plate_w/2], [0, plate_w/2], [0, -plate_w/2]]) * MM
ax.fill(*plate.T, color="0.62", ec="0.3", lw=1)
ax.fill(*leg.T, color="0.4", ec="0.2", lw=1, alpha=0.55)
ax.plot([0, 0], [-plate_w/2 * MM - 5, plate_w/2 * MM + 5], color="tab:red", lw=1.2, ls="-.")
ax.text(-1.5, plate_w/2 * MM + 5, "l1 axis", color="tab:red", fontsize=9, ha="right", va="top")
dim2(ax, (0, -plate_w/2 * MM), (plate_l * MM, -plate_w/2 * MM), lab("leg_plate_length", " "), off=(0, -7))
dim2(ax, (plate_l * MM, -plate_w/2 * MM), (plate_l * MM, plate_w/2 * MM), lab("leg_plate_width", " "),
     off=(side_H * MM - plate_l * MM + 24, 0))
# leg outline: drawn over the plate so its edges show
ax.plot(*leg.T, color="0.1", lw=1.2)
dim2(ax, (side_H * MM, -side_a/2 * MM), (side_H * MM, side_a/2 * MM), lab("leg_width", " "), off=(7, 0))
ax.plot([side_b * MM, side_H * MM], [side_a/2 * MM] * 2, color=DIM, lw=0.6, ls=":")
ax.plot([side_b * MM, side_H * MM], [-side_a/2 * MM] * 2, color=DIM, lw=0.6, ls=":")
dim2(ax, (0, plate_w/2 * MM), (side_H * MM, plate_w/2 * MM), lab("leg_length", " "), off=(0, 6))
ax.plot([side_H * MM] * 2, [0, plate_w/2 * MM], color=DIM, lw=0.6, ls=":")
dim2(ax, (0, -plate_w/2 * MM), (side_b * MM, -plate_w/2 * MM), lab("leg_side_length", " ") + " (to the shoulder)", off=(0, -15), text_off=(10, -4))
ax.plot([side_b * MM] * 2, [-side_a/2 * MM, -plate_w/2 * MM], color=DIM, lw=0.6, ls=":")
ax.plot(side_b * MM, side_a/2 * MM, marker="o", color="0.1", ms=4)
ax.text(side_b * MM + 1, side_a/2 * MM + 1.5, "shoulder", fontsize=8, color="0.1")
ax.set_aspect("equal")
ax.set_xlim(-14, side_H * MM + 32); ax.set_ylim(-plate_w/2 * MM - 26, plate_w/2 * MM + 12)
ax.axis("off")
ax.set_title("(d) leg and leg plate, seen from above", fontsize=11)

# --- (e) top leg plate outline (drawing values), hinge at the bottom ---
ax = fig.add_subplot(gs[1, 4:6])
hw, hhw = tp_w / 2, tp_w / 2 - tp_at * tan(radians(tp_ang))
hc = tp_chord / 2
cy = tp_l + sqrt(tp_R**2 - hc**2)
a0 = atan2(hc, cy - tp_l)
arc = [(tp_R * sin(a), cy - tp_R * cos(a)) for a in np.linspace(a0, -a0, 33)]
outline = np.array([(-hhw, 0), (hhw, 0), (hw, tp_at)] + arc + [(-hw, tp_at), (-hhw, 0)]) * MM
ax.fill(*outline.T, color="0.62", ec="0.3", lw=1)
ax.plot([-hhw * MM - 6, hhw * MM + 6], [0, 0], color="tab:red", lw=1.2, ls="-.")
ax.text(-hhw * MM - 7, 0, "hinge axis", color="tab:red", fontsize=9, ha="right", va="center")
dim2(ax, (-hw * MM, tp_at * MM), (hw * MM, tp_at * MM), lab("top_leg_plate_width", " "), off=(0, -tp_at * MM - 10))
dim2(ax, (-hc * MM, tp_l * MM), (hc * MM, tp_l * MM), lab("top_leg_plate_cutout_chord", " "), off=(0, 6))
dim2(ax, (-hw * MM, 0), (-hw * MM, tp_at * MM), lab("top_leg_plate_widest_at"), off=(-4, 0), ha="right", rot=0, text_off=(-2, 0))
ax.plot([-hw * MM - 4, -hhw * MM], [0, 0], color=DIM, lw=0.6, ls=":")
dim2(ax, (0, 0), (0, tp_l * MM), lab("top_leg_plate_length"), text_off=(0, -tp_l * MM * 0.2), rot=0)
ax.plot(0, cy * MM, marker="+", color=DIM, ms=8)
ang = radians(35)
ax.annotate("", xy=(tp_R * MM * sin(ang), (cy - tp_R * cos(ang)) * MM), xytext=(0, cy * MM),
            arrowprops=dict(arrowstyle="->", color=DIM, lw=1, shrinkA=0, shrinkB=0))
ax.text(4, cy * MM + 1, lab("top_leg_plate_cutout_radius"), color=DIM, fontsize=8,
        ha="left", va="bottom", bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.85))
ax.plot([hhw * MM, hhw * MM], [0, tp_at * MM * 0.75], color=DIM, lw=0.6, ls=":")
ax.add_patch(Arc((hhw * MM, 0), 28, 28, theta1=90 - tp_ang, theta2=90, color=DIM, lw=1))
ax.text(hw * MM + 2, 4, lab("top_leg_plate_side_angle"), color=DIM, fontsize=8, ha="left", va="bottom",
        bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.85))
ax.set_aspect("equal")
ax.set_xlim(-hw * MM - 30, hw * MM + 30); ax.set_ylim(-18, cy * MM + 12)
ax.axis("off")
ax.set_title("(e) top leg plate (from the plate drawing)", fontsize=11)

fig.suptitle("Robogami: where each config dimension is", fontsize=13, y=0.93)
fig.text(0.5, 0.075, f"Same entries for every variant (values in etc/robogami_config_*.yaml); "
         f"drawn to scale from {config_file.name}, sizes in mm.", ha="center", fontsize=9, color="0.35")
out_path = pkg / "doc" / "robogami_dimensions.png"
fig.savefig(out_path, dpi=130, bbox_inches="tight")
print(f"Wrote {out_path}")
