# Generate robogami URDF
#
# Usage: python3 generate_robot_description_detailed.py ../etc/robogami_config.yaml

import sys
import yaml
import shutil
import subprocess
import numpy as np
from pathlib import Path

# Packages for visualization
import matplotlib.pyplot as plt
from math import tan, atan, atan2, cos, sin, degrees, radians, sqrt
from mpl_toolkits.mplot3d import Axes3D

# Packages for generating mesh
import warnings
warnings.filterwarnings("ignore", category=FutureWarning)
from stl import mesh
from robogami_urdf_utils import (plot_vertices_3d, build_mesh, save_stl, compute_mass_properties, generate_urdf_material_color, generate_link_urdf_str,
                                 generate_marker_link_urdf_str, generate_joint_urdf_str, generate_spherical_joint_urdf_str, generate_corner_collision_links, generate_fixed_joint_link, generate_contact_surface)

# Booleans for debugging
show_vertices = False

# Thin box from p to q (XY plane), centered on z=0
def build_line_vertices_faces(p, q, width, height):
    dx, dy = q[0] - p[0], q[1] - p[1]
    vertices, faces = build_box_vertices_faces(sqrt(dx*dx + dy*dy), width, height)
    c, s = dx / sqrt(dx*dx + dy*dy), dy / sqrt(dx*dx + dy*dy)
    vertices = vertices @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + np.array([(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0, 0])
    return vertices, faces

# Hexagonal plate of the given thickness
def build_hexagon_vertices_faces(hex_a, thickness):
    hex_r = sqrt(3.0) / 2.0 * hex_a
    vertices = np.array([\
        [hex_r, -hex_a/2.0, thickness/2.0], # 0
        [hex_r, hex_a/2.0, thickness/2.0], # 1
        [0, hex_a, thickness/2.0], # 2
        [-hex_r, hex_a/2.0, thickness/2.0], # 3
        [-hex_r, -hex_a/2.0, thickness/2.0], # 4
        [0, -hex_a, thickness/2.0], # 5
        [hex_r, -hex_a/2.0, -thickness/2.0], # 6
        [hex_r, hex_a/2.0, -thickness/2.0], # 7
        [0, hex_a, -thickness/2.0], # 8
        [-hex_r, hex_a/2.0, -thickness/2.0], # 9
        [-hex_r, -hex_a/2.0, -thickness/2.0], # 10
        [0, -hex_a, -thickness/2.0], # 11
        ])
    faces = np.array([[0,1,2], [0,2,3], [0,3,4], [0,4,5], [7,6,11], [7,11,10], [7,10,9], [7,9,8], [0,6,7], [0,7,1], [1,7,2], [7,8,2], [2,8,3], [8,9,3], [10,4,3], [10,3,9], [11,6,0], [11,0,5], [10,11,5], [10,5,4]])
    return vertices, faces

# Hexagonal plate with a centered round hole
def build_hexagon_with_hole_vertices_faces(hex_a, thickness, hole_r, hole_segments=48):
    hex_r = sqrt(3.0) / 2.0 * hex_a
    corners = [(hex_r, -hex_a/2.0), (hex_r, hex_a/2.0), (0, hex_a), (-hex_r, hex_a/2.0), (-hex_r, -hex_a/2.0), (0, -hex_a)]
    def on_hexagon(theta):
        d = (np.cos(theta), np.sin(theta))
        for (px, py), (qx, qy) in zip(corners, corners[1:] + corners[:1]):
            ex, ey = qx - px, qy - py
            den = d[0]*ey - d[1]*ex
            if abs(den) < 1e-12:
                continue
            t, s = (px*ey - py*ex) / den, (px*d[1] - py*d[0]) / den
            if t > 0 and -1e-9 <= s <= 1 + 1e-9:
                return (t*d[0], t*d[1])
    angles = sorted(set(np.round(np.linspace(0, 2*np.pi, hole_segments, endpoint=False), 12)) |
                    set(np.round([np.arctan2(y, x) % (2*np.pi) for x, y in corners], 12)))
    n, h = len(angles), thickness / 2.0
    outer = [on_hexagon(a) for a in angles]
    inner = [(hole_r*np.cos(a), hole_r*np.sin(a)) for a in angles]
    # vertex blocks: outer top, inner top, outer bottom, inner bottom
    vertices = np.array([[x, y, h] for x, y in outer] + [[x, y, h] for x, y in inner] +
                        [[x, y, -h] for x, y in outer] + [[x, y, -h] for x, y in inner])
    OT, IT, OB, IB = 0, n, 2*n, 3*n
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [[OT+i, OT+j, IT+j], [OT+i, IT+j, IT+i]] # top (+z)
        faces += [[OB+i, IB+j, OB+j], [OB+i, IB+i, IB+j]] # bottom (-z)
        faces += [[OB+i, OB+j, OT+j], [OB+i, OT+j, OT+i]] # outer wall
        faces += [[IB+j, IB+i, IT+i], [IB+j, IT+i, IT+j]] # hole wall, facing the hole
    return vertices, np.array(faces)

# Box centered on its origin: length along X, width along Y, height along Z
def build_box_vertices_faces(length, width, height):
    hl, hw, hh = length / 2.0, width / 2.0, height / 2.0
    vertices = np.array([\
        [ hl, -hw,  hh], # 0
        [ hl,  hw,  hh], # 1
        [-hl,  hw,  hh], # 2
        [-hl, -hw,  hh], # 3
        [ hl, -hw, -hh], # 4
        [ hl,  hw, -hh], # 5
        [-hl,  hw, -hh], # 6
        [-hl, -hw, -hh], # 7
        ])
    faces = np.array([\
        [0,1,2], [0,2,3], # top (+z)
        [4,6,5], [4,7,6], # bottom (-z)
        [0,4,5], [0,5,1], # +x side
        [3,2,6], [3,6,7], # -x side
        [1,5,6], [1,6,2], # +y side
        [0,3,7], [0,7,4], # -y side
        ])
    return vertices, faces

# Extrude a counter-clockwise 2D outline (may be concave) into a plate centered on z=0
def build_extruded_outline_vertices_faces(outline, thickness):
    pts = [tuple(p) for p in outline]
    n = len(pts)
    cross = lambda o, a, b: (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    def inside(p, a, b, c):
        return cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0
    remaining, caps = list(range(n)), []
    while len(remaining) > 3:
        for k in range(len(remaining)):
            i, j, l = remaining[k-1], remaining[k], remaining[(k+1) % len(remaining)]
            a, b, c = pts[i], pts[j], pts[l]
            if cross(a, b, c) <= 0:
                continue # reflex corner, not an ear
            if any(inside(pts[m], a, b, c) for m in remaining if m not in (i, j, l)):
                continue
            caps.append([i, j, l])
            remaining.pop(k)
            break
        else:
            raise ValueError("outline is not a simple counter-clockwise polygon")
    caps.append(remaining)
    h = thickness / 2.0
    vertices = np.array([[x, y, h] for x, y in pts] + [[x, y, -h] for x, y in pts])
    faces = [list(t) for t in caps] # top (+z)
    faces += [[t[0]+n, t[2]+n, t[1]+n] for t in caps] # bottom (-z)
    for i in range(n):
        j = (i + 1) % n
        faces += [[i+n, j+n, j], [i+n, j, i]] # sides, normals pointing outward
    return vertices, np.array(faces)

# Check if a valid configuration file is passed as an argument
if len(sys.argv) != 2 or not Path(sys.argv[1]).is_file() or not sys.argv[1].endswith((".yaml", ".yml")):
    sys.exit(f"Input config file error! Please specify a valid YAML file as an argument. Usage: {sys.argv[0]} <config.yaml>")

# Open config file
config_file = sys.argv[1]
with open(config_file, "r") as f:
    data = yaml.safe_load(f)

# Robot/mesh name for the given config
suffix = Path(config_file).stem.replace("robogami_config_", "", 1)
robot = "robogami" if suffix == "baseline" else f"robogami_{suffix}"

# Load variables
vars_to_import = ['hexagon_side', 'hexagon_hole_diameter', 'base_hexagon_thickness', 'top_hexagon_thickness', 'leg_width', 'leg_length', 'leg_side_length', 'leg_thickness', 'density', 'density_increase_percent', 'motor_mass', 'motor_weight_extra',
                  'leg_plate_length', 'leg_plate_width', 'leg_plate_thickness',
                  'top_leg_plate_length', 'top_leg_plate_width', 'top_leg_plate_widest_at', 'top_leg_plate_side_angle',
                  'top_leg_plate_cutout_radius', 'top_leg_plate_cutout_chord',
                  'motor_width', 'motor_height', 'motor_depth',
                  'motor_shift', 'top_leg_attachment_inward_shift',
                  'leg_rotation_axis_inward_shift', 'leg_rotation_axis_downward_shift',
                  'motor_torque_limit', 'motor_speed_limit', 'unactuated_joint_torque_limit', 'unactuated_joint_speed_limit']
missing = [v for v in vars_to_import if v not in data]
if missing:
    raise KeyError(f"Missing keys in YAML config file: {missing}")
(base_a, hexagon_hole_d, base_t, top_t, side_a, side_H, side_b, side_c, density_g_cm3, density_increase_percent, motor_mass_g, motor_weight_extra_g,
 leg_plate_l, leg_plate_w, leg_plate_t,
 top_leg_plate_l, top_leg_plate_w, top_leg_plate_widest_at, top_leg_plate_side_angle,
 top_leg_plate_cutout_r, top_leg_plate_cutout_chord,
 motor_w, motor_h, motor_d,
 motor_shift, top_leg_attachment_extra_inward_shift,
 leg_rotation_axis_inward_shift, leg_rotation_axis_downward_shift,
 motor_torque_limit, motor_speed_limit, unactuated_joint_torque_limit, unactuated_joint_speed_limit) = (data[v] for v in vars_to_import)
density = density_g_cm3 * (1.0 + density_increase_percent / 100.0) * 1000.0 # g/cm^3 to kg/m^3
motor_mass = (motor_mass_g + motor_weight_extra_g) / 1000.0 # g to kg, incl. cables/screws per motor

# Auxiliary dimensions (leg_angle is derived from leg_side_length)
side_h = side_H - side_b
side_ang = degrees(atan(2.0 * side_h / side_a))
print(f"Derived leg_angle = {side_ang:.2f} deg (from leg_length={side_H}, leg_side_length={side_b}, leg_width={side_a})")
base_r = sqrt(3.0)/2.0 * base_a
# Radius at which the legs attach to the top hexagon
top_r = base_r - top_leg_attachment_extra_inward_shift
# Top hinge axis (top leg plate mid-plane) below the top hexagon's mid-plane
top_hinge_below_top = (top_t + side_c) / 2.0

# Leg attachment points on the base hexagon edges
leg_attachment_positions = [
    [-base_r, 0, 0],
    [base_a/4.0*sqrt(3), -3.0*base_a/4.0, 0],
    [base_a/4.0*sqrt(3), 3.0*base_a/4.0, 0],
]
# Yaw of each leg/motor (local X pointing outward)
leg_attachment_yaws = [0.0, radians(120.0), radians(-120.0)]

# Leg 2/3 attachment points on the top hexagon, in the "top" link frame (local Z points down)
def top_leg_attachment_position(base_x, base_y):
    # mirror (the top chain is flipped), inset, shift to the "top" frame (center at x=-top_r)
    x, y = -base_x, base_y
    r = sqrt(x*x + y*y)
    inward_scale = max(0.0, (r - top_leg_attachment_extra_inward_shift) / r)
    x, y = x * inward_scale, y * inward_scale
    return [x - top_r, y, top_hinge_below_top]

# Motor boxes sit on the base plate, inset by half their length so they don't overhang
motor_z = base_t / 2.0 + motor_w / 2.0
# plus motor_shift (positive: toward the center)
motor_positions = []
for x, y, _ in leg_attachment_positions:
    r = sqrt(x*x + y*y)
    inward_scale = max(0.0, (r - motor_h / 2.0 - motor_shift) / r)
    motor_positions.append([x * inward_scale, y * inward_scale, motor_z])

# Leg rotation axes (motor shafts), from each motor's outer edge and top face
motor_top_z = motor_z + motor_w / 2.0
leg_attachment_rotation_axis_positions = []
for (mx, my, _), (lx, ly, _) in zip(motor_positions, leg_attachment_positions):
    outward_r = sqrt(lx*lx + ly*ly)
    outward_unit = (lx / outward_r, ly / outward_r)
    motor_outer_edge_r = sqrt(mx*mx + my*my) + motor_h / 2.0
    axis_r = motor_outer_edge_r - leg_rotation_axis_inward_shift
    leg_attachment_rotation_axis_positions.append([
        outward_unit[0] * axis_r,
        outward_unit[1] * axis_r,
        motor_top_z - leg_rotation_axis_downward_shift,
    ])

# Base and top hexagon plates
base_vertices, base_faces = build_hexagon_with_hole_vertices_faces(base_a, base_t, hexagon_hole_d / 2.0)
top_vertices, top_faces = build_hexagon_with_hole_vertices_faces(base_a, top_t, hexagon_hole_d / 2.0)

# Leg vertices
side_vertices = np.array([\
    [0, -side_a/2.0, side_c/2.0], # 0
    [0, side_a/2.0, side_c/2.0], # 1
    [-side_b, side_a/2.0, side_c/2.0], # 2
    [-side_b, -side_a/2.0, side_c/2.0], # 3
    [0, -side_a/2.0, -side_c/2.0], # 4
    [0, side_a/2.0, -side_c/2.0], # 5
    [-side_b, side_a/2.0, -side_c/2.0], # 6
    [-side_b, -side_a/2.0, -side_c/2.0], # 7
    [-side_b-side_h, 0, side_c/2.0], # 8
    [-side_b-side_h, 0, -side_c/2.0]]) # 9

# Visualize the vertices
if show_vertices:
    plot_vertices_3d(base_vertices)
    plot_vertices_3d(top_vertices)
    plot_vertices_3d(side_vertices)

# Leg faces
side_faces = np.array([[0,1,3], [1,2,3], [1,5,2], [5,6,2], [5,4,7], [5,7,6], [4,0,7], [3,7,0], [0,5,1], [0,4,5], [2,6,8], [6,9,8], [7,3,8], [7,8,9], [3,2,8], [6,7,9]])

# Motor box, lying on its side: motor_height radial (X), motor_depth tangential (Y), motor_width vertical (Z)
motor_vertices, motor_faces = build_box_vertices_faces(motor_h, motor_d, motor_w)

# Leg plate, in its own frame (the motor axis): along -X, centered on the axis
leg_plate_vertices, leg_plate_faces = build_box_vertices_faces(leg_plate_l, leg_plate_w, leg_plate_t)
leg_plate_vertices = leg_plate_vertices + np.array([-leg_plate_l / 2.0, 0, 0])
# Leg mid-plane offset from the axis (leg clamped on the plate's +Z face)
leg_on_plate_offset = (side_c + leg_plate_t) / 2.0

# Top leg plate outline, in its hinge frame (X outward, Y along the hinge): along -X from the hinge
top_plate_half_w = top_leg_plate_w / 2.0
top_plate_hinge_half_w = top_plate_half_w - top_leg_plate_widest_at * tan(radians(top_leg_plate_side_angle))
top_plate_half_chord = top_leg_plate_cutout_chord / 2.0
# cutout arc bulging toward the hinge
top_plate_arc_center = top_leg_plate_l + sqrt(top_leg_plate_cutout_r**2 - top_plate_half_chord**2)
top_plate_arc_half_angle = atan2(top_plate_half_chord, top_plate_arc_center - top_leg_plate_l)
top_plate_arc = [(-(top_plate_arc_center - top_leg_plate_cutout_r * cos(a)), top_leg_plate_cutout_r * sin(a))
                 for a in np.linspace(top_plate_arc_half_angle, -top_plate_arc_half_angle, 17)]
top_leg_plate_outline = [(0.0, -top_plate_hinge_half_w), (0.0, top_plate_hinge_half_w),
                         (-top_leg_plate_widest_at, top_plate_half_w)] + top_plate_arc + \
                        [(-top_leg_plate_widest_at, -top_plate_half_w)]
top_leg_plate_vertices, top_leg_plate_faces = build_extruded_outline_vertices_faces(top_leg_plate_outline, side_c)

# Mesh files
base_mesh_name = f"{robot}_base"
top_mesh_name = f"{robot}_top"
leg_mesh_name = f"{robot}_leg"
motor_mesh_name = f"{robot}_motor"
leg_plate_mesh_name = f"{robot}_leg_plate"
top_leg_plate_mesh_name = f"{robot}_top_leg_plate"
save_stl(top_leg_plate_vertices, top_leg_plate_faces, f'../meshes/{top_leg_plate_mesh_name}.stl')
save_stl(leg_plate_vertices, leg_plate_faces, f'../meshes/{leg_plate_mesh_name}.stl')
save_stl(base_vertices, base_faces, f'../meshes/{base_mesh_name}.stl')
save_stl(top_vertices, top_faces, f'../meshes/{top_mesh_name}.stl')
save_stl(side_vertices, side_faces, f'../meshes/{leg_mesh_name}.stl')
save_stl(motor_vertices, motor_faces, f'../meshes/{motor_mesh_name}.stl')

# Visual-only line markers (thin boxes, slightly thicker than the part so both faces show them)
line_width = 0.0006 # m
# Leg tip edges, one mesh for all six leg halves (colored by a URDF material: RViz ignores mesh transparency)
tip_left_v, tip_left_f = build_line_vertices_faces((-side_b, -side_a/2.0), (-side_H, 0.0), line_width, side_c + 0.0004)
tip_right_v, tip_right_f = build_line_vertices_faces((-side_b, side_a/2.0), (-side_H, 0.0), line_width, side_c + 0.0004)
leg_tip_lines_mesh_name = f"{robot}_leg_tip_lines"
save_stl(np.vstack([tip_left_v, tip_right_v]), np.vstack([tip_left_f, tip_right_f + len(tip_left_v)]),
         f'../meshes/{leg_tip_lines_mesh_name}.stl')
# Motor outer top edge, colored per leg
motor_edge_v, motor_edge_f = build_line_vertices_faces((motor_h/2.0, -motor_d/2.0), (motor_h/2.0, motor_d/2.0), line_width, line_width)
motor_edge_line_mesh_name = f"{robot}_motor_edge_line"
save_stl(motor_edge_v + np.array([0, 0, motor_w/2.0]), motor_edge_f, f'../meshes/{motor_edge_line_mesh_name}.stl')

# Mass properties
base_mass, base_cog, base_inertia = compute_mass_properties(base_vertices, base_faces, density)
top_mass, top_cog, top_inertia = compute_mass_properties(top_vertices, top_faces, density)
leg_mass, leg_cog, leg_inertia = compute_mass_properties(side_vertices, side_faces, density)
leg_plate_mass, leg_plate_cog, leg_plate_inertia = compute_mass_properties(leg_plate_vertices, leg_plate_faces, density)
top_leg_plate_mass, top_leg_plate_cog, top_leg_plate_inertia = compute_mass_properties(top_leg_plate_vertices, top_leg_plate_faces, density)

# Motor box: uniform density matching motor_mass
motor_volume = motor_d * motor_w * motor_h
motor_density = motor_mass / motor_volume
motor_box_mass, motor_box_cog, motor_box_inertia = compute_mass_properties(motor_vertices, motor_faces, motor_density)

# Fixed joint between two existing links
def generate_fixed_attachment_joint_urdf_str(joint_name, parent_link, child_link, rpy, xyz):
    return "\n".join([
        '\t<joint name="{}" type="fixed">'.format(joint_name),
        '\t\t<parent link="{}"/>'.format(parent_link),
        '\t\t<child link="{}"/>'.format(child_link),
        '\t\t<origin rpy="{} {} {}" xyz="{} {} {}"/>'.format(*rpy, *xyz),
        '\t</joint>\n\n'
    ])

# Write the URDF file (define links and joints)
urdf = open("../urdf/"+robot+".urdf", "w")

# URDF general info
config_lines = "\n".join("\t{}={}".format(k, v) for k, v in data.items())
urdf.write('<?xml version="1.0" ?>\n')
urdf.write('<!-- Generated from config file: {}\n{}\n-->\n'.format(config_file, config_lines))
urdf.write('<robot name="Robogami" xmlns:xacro="http://www.ros.org/wiki/xacro">\n')

# Materials
urdf.write('\n\t<!-- Materials -->\n')
urdf.write(generate_urdf_material_color("Gray", (0.1, 0.1, 0.1, 0.7)))
urdf.write(generate_urdf_material_color("OrangeTransparent", (1, 0.5, 0, 0.5)))
leg_colors = {"LegRed": (0.7, 0.15, 0.15, 1), "LegGreen": (0.15, 0.55, 0.15, 1), "LegBlue": (0.15, 0.25, 0.7, 1)}
for name, rgba in leg_colors.items():
    urdf.write(generate_urdf_material_color(name, rgba))

# Base hexagon link
urdf.write('\n\t<!-- Base hexagon link (thickness: {} m) -->\n'.format(base_t))
urdf.write(generate_link_urdf_str("base", base_mesh_name, base_mass, base_cog, base_inertia))

# Motor boxes, fixed to the base
urdf.write('\t<!-- Motor boxes (W x H x D = {} x {} x {} m, mass {} kg each, from datasheet) -->\n'.format(motor_w, motor_h, motor_d, motor_mass))
for i, (pos, yaw) in enumerate(zip(motor_positions, leg_attachment_yaws), start=1):
    motor_link_name = f"motor{i}"
    urdf.write(generate_link_urdf_str(motor_link_name, motor_mesh_name, motor_box_mass, motor_box_cog, motor_box_inertia))
    urdf.write(generate_fixed_attachment_joint_urdf_str(f"{motor_link_name}_joint", "base", motor_link_name, [0, 0, yaw], pos))
    urdf.write(generate_marker_link_urdf_str(f"{motor_link_name}EdgeLine", motor_link_name, f"{motor_edge_line_mesh_name}.stl",
                                             list(leg_colors)[i - 1]))

# Legs lower links
urdf.write('\t<!-- Legs lower links -->\n')
urdf.write(generate_link_urdf_str("leg1", leg_mesh_name, leg_mass, leg_cog, leg_inertia))
urdf.write(generate_marker_link_urdf_str("leg1TipLines", "leg1", f"{leg_tip_lines_mesh_name}.stl", "OrangeTransparent"))
urdf.write(generate_link_urdf_str("leg2", leg_mesh_name, leg_mass, leg_cog, leg_inertia))
urdf.write(generate_marker_link_urdf_str("leg2TipLines", "leg2", f"{leg_tip_lines_mesh_name}.stl", "OrangeTransparent"))
urdf.write(generate_link_urdf_str("leg3", leg_mesh_name, leg_mass, leg_cog, leg_inertia))
urdf.write(generate_marker_link_urdf_str("leg3TipLines", "leg3", f"{leg_tip_lines_mesh_name}.stl", "OrangeTransparent"))

# Leg plates: turned by the motors, legs fixed onto them
urdf.write('\t<!-- Leg plates (connecting each leg to its motor horn) -->\n')
for i in (1, 2, 3):
    urdf.write(generate_link_urdf_str(f"leg{i}Plate", leg_plate_mesh_name, leg_plate_mass, leg_plate_cog, leg_plate_inertia))
    urdf.write(generate_fixed_attachment_joint_urdf_str(f"leg{i}_joint", f"leg{i}Plate", f"leg{i}", [0, 0, 0], [0, 0, leg_on_plate_offset]))

# Joints connecting leg plates to the hexagon base link (actuated DoFs)
urdf.write('\t<!-- Joints connecting leg plates to the hexagon base link -->\n')
urdf.write(generate_joint_urdf_str("l1", "base", "leg1Plate", 0, 1.4, "0 1 0", [0, 0, 0], leg_attachment_rotation_axis_positions[0], motor_torque_limit, motor_speed_limit))
urdf.write(generate_joint_urdf_str("l2", "base", "leg2Plate", 0, 1.4, "0 1 0", [0, 0, radians(120.0)], leg_attachment_rotation_axis_positions[1], motor_torque_limit, motor_speed_limit))
urdf.write(generate_joint_urdf_str("l3", "base", "leg3Plate", 0, 1.4, "0 1 0", [0, 0, radians(-120.0)], leg_attachment_rotation_axis_positions[2], motor_torque_limit, motor_speed_limit))

# Legs upper links
urdf.write('\t<!-- Legs upper links -->\n')
urdf.write(generate_link_urdf_str("leg1top", leg_mesh_name, leg_mass, leg_cog, leg_inertia, side_H))
urdf.write(generate_marker_link_urdf_str("leg1topTipLines", "leg1top", f"{leg_tip_lines_mesh_name}.stl", "OrangeTransparent", side_H))
urdf.write(generate_link_urdf_str("leg2top", leg_mesh_name, leg_mass, leg_cog, leg_inertia, side_H))
urdf.write(generate_marker_link_urdf_str("leg2topTipLines", "leg2top", f"{leg_tip_lines_mesh_name}.stl", "OrangeTransparent", side_H))
urdf.write(generate_link_urdf_str("leg3top", leg_mesh_name, leg_mass, leg_cog, leg_inertia, side_H))
urdf.write(generate_marker_link_urdf_str("leg3topTipLines", "leg3top", f"{leg_tip_lines_mesh_name}.stl", "OrangeTransparent", side_H))

# Spherical joints connecting leg lower and upper links (unactuated DoFs)
urdf.write('\t<!-- Spherical joints connecting leg lower and upper links -->\n')
urdf.write(generate_spherical_joint_urdf_str("leg1", "leg1top", "l1RotX", "l1RotY", "x_l1rotx", "x_l1roty", "x_l1top", side_H, unactuated_joint_torque_limit, unactuated_joint_speed_limit))
urdf.write(generate_spherical_joint_urdf_str("leg2", "leg2top", "l2RotX", "l2RotY", "x_l2rotx", "x_l2roty", "x_l2top", side_H, unactuated_joint_torque_limit, unactuated_joint_speed_limit))
urdf.write(generate_spherical_joint_urdf_str("leg3", "leg3top", "l3RotX", "l3RotY", "x_l3rotx", "x_l3roty", "x_l3top", side_H, unactuated_joint_torque_limit, unactuated_joint_speed_limit))

# Top hexagon link, centered top_r from its origin (leg1's attachment point)
urdf.write('\t<!-- Top hexagon link (thickness: {} m) -->\n'.format(top_t))
urdf.write(generate_link_urdf_str("top", top_mesh_name, top_mass, top_cog, top_inertia, -top_r))

# Top leg plates under the top hexagon: leg1 hinges on its plate (l1topBase), which holds the top
# hexagon; legs 2/3 close the chain through contacts, so their plates are fixed to the top
urdf.write('\t<!-- Top leg plates and leg1 joint to the top hexagon -->\n')
urdf.write(generate_link_urdf_str("leg1TopPlate", top_leg_plate_mesh_name, top_leg_plate_mass, top_leg_plate_cog, top_leg_plate_inertia))
urdf.write(generate_joint_urdf_str("l1topBase", "leg1top", "leg1TopPlate", 0, 1.56, "0 1 0", [0, radians(180.0), 0], [side_H, 0, 0], unactuated_joint_torque_limit, unactuated_joint_speed_limit))
urdf.write(generate_fixed_attachment_joint_urdf_str("leg1TopPlate_joint", "leg1TopPlate", "top", [0, 0, 0], [0, 0, -top_hinge_below_top]))
for i in (2, 3):
    hx, hy, hz = top_leg_attachment_position(*leg_attachment_positions[i - 1][:2])
    yaw = atan2(hy, hx + top_r) # radially outward
    urdf.write(generate_link_urdf_str(f"leg{i}TopPlate", top_leg_plate_mesh_name, top_leg_plate_mass, top_leg_plate_cog, top_leg_plate_inertia))
    urdf.write(generate_fixed_attachment_joint_urdf_str(f"leg{i}TopPlate_joint", "top", f"leg{i}TopPlate", [0, 0, yaw], [hx, hy, hz]))

# Auxiliary virtual links and associalted joints for defining contact surfaces and closed chains
urdf.write('\t<!-- Auxiliary virtual links and associalted joints for defining contact surfaces and closed chains -->\n')
urdf.write('\t<link name="leg2TopMove"/>\n\n')
urdf.write('\t<link name="leg3TopMove"/>\n\n')
urdf.write(generate_joint_urdf_str("l2TopMove", "leg2top", "leg2TopMove", -1.56, 1.56, "0 1 0", [0, radians(-90.0), 0], [side_H, 0, 0], unactuated_joint_torque_limit, unactuated_joint_speed_limit))
urdf.write(generate_joint_urdf_str("l3TopMove", "leg3top", "leg3TopMove", -1.56, 1.56, "0 1 0", [0, radians(-90.0), 0], [side_H, 0, 0], unactuated_joint_torque_limit, unactuated_joint_speed_limit))
urdf.write(generate_fixed_joint_link("topCenter", "topCenter", "top", [0, radians(180.0), 0, -top_r, 0, 0]))
urdf.write(generate_fixed_joint_link("endEffector", "ee", "topCenter", [radians(180.0), radians(-90.0), 0, 0, 0, 0]))
urdf.write(generate_fixed_joint_link("topleg2", "topleg2", "top", [0, radians(90.0), radians(-120.0), *top_leg_attachment_position(*leg_attachment_positions[1][:2])]))
urdf.write(generate_fixed_joint_link("topleg3", "topleg3", "top", [0, radians(90.0), radians(120.0), *top_leg_attachment_position(*leg_attachment_positions[2][:2])]))

# Corner collision links
urdf.write('\t<!-- Corner collision shapes -->\n')
urdf.write(generate_corner_collision_links("leg1lowerLeftConner", "leg1", [-side_b, -side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg1lowerRightConner", "leg1", [-side_b, side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg1topLeftConner", "leg1top", [side_h, -side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg1topRightConner", "leg1top", [side_h, side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg2lowerLeftConner", "leg2", [-side_b, -side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg2lowerRightConner", "leg2", [-side_b, side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg2topLeftConner", "leg2top", [side_h, -side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg2topRightConner", "leg2top", [side_h, side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg3lowerLeftConner", "leg3", [-side_b, -side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg3lowerRightConner", "leg3", [-side_b, side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg3topLeftConner", "leg3top", [side_h, -side_a/2.0, 0]))
urdf.write(generate_corner_collision_links("leg3topRightConner", "leg3top", [side_h, side_a/2.0, 0]))

# Done!
urdf.write('\n</robot>')
urdf.close()
print("New Robogami URDF file using dimensions from "+config_file+" successfully generated")

# RSDF file start
Path("../rsdf/{}".format(robot)).mkdir(parents=True, exist_ok=True)
rsdf = open("../rsdf/{}/{}.rsdf".format(robot, "base"), "w")
rsdf.write('<robot name="robogami">\n\n')

# Planar surfaces
rsdf.write(generate_contact_surface("base", "Base"))
rsdf.write(generate_contact_surface("topCenter", "Top"))
rsdf.write(generate_contact_surface("topleg2", "TopLeg2"))
rsdf.write(generate_contact_surface("topleg3", "TopLeg3"))
rsdf.write(generate_contact_surface("leg2TopMove", "Leg2"))
rsdf.write(generate_contact_surface("leg3TopMove", "Leg3"))

# RSDF file end
rsdf.write('</robot>')
rsdf.close()

# Collision shapes generation
## Generate cloud files
convex_folder = f"../convex/{robot}/"
Path(convex_folder).mkdir(parents=True, exist_ok=True)

def write_cloud_file(filename, vertices):
    with open(filename, "w") as f:
        f.write("3\n") # 3D space
        f.write(f"{len(vertices)}\n")
        for p in vertices:
            f.write(f"{p[0]} {p[1]} {p[2]}\n")

# Plate hulls: hexagonal prisms from the six outline corners (the mesh's hole and the extra points on its edges do not
# change the hull), 12 vertices / 20 triangles
def hexagon_prism_vertices(side, thickness):
    angles = np.radians(30.0 + 60.0 * np.arange(6))
    corners = np.stack([side * np.cos(angles), side * np.sin(angles)], 1)
    return np.vstack([np.c_[corners, np.full(6, -thickness / 2.0)], np.c_[corners, np.full(6, thickness / 2.0)]])

base_cloud = "base.qc"
top_cloud = "top.qc"
leg_cloud = "leg.qc"
write_cloud_file(convex_folder+base_cloud, hexagon_prism_vertices(base_a, base_t))
write_cloud_file(convex_folder+top_cloud, hexagon_prism_vertices(base_a, top_t))
write_cloud_file(convex_folder+leg_cloud, side_vertices)

# Generate convex collision hull files from the cloud files
subprocess.run(["qconvex", "TI", convex_folder+base_cloud, "TO", convex_folder+"base-ch.txt", "Qt", "o", "f",], check=True)
subprocess.run(["qconvex", "TI", convex_folder+top_cloud, "TO", convex_folder+"top-ch.txt", "Qt", "o", "f",], check=True)
subprocess.run(["qconvex", "TI", convex_folder+leg_cloud, "TO", convex_folder+"leg1-ch.txt", "Qt", "o", "f",], check=True)

# Hull files for every link (legs share one)
shutil.copy(f"../convex/{convex_folder}/leg1-ch.txt", f"../convex/{convex_folder}/leg2-ch.txt")
shutil.copy(f"../convex/{convex_folder}/leg1-ch.txt", f"../convex/{convex_folder}/leg3-ch.txt")
shutil.copy(f"../convex/{convex_folder}/leg1-ch.txt", f"../convex/{convex_folder}/leg1top-ch.txt")
shutil.copy(f"../convex/{convex_folder}/leg1-ch.txt", f"../convex/{convex_folder}/leg2top-ch.txt")
shutil.copy(f"../convex/{convex_folder}/leg1-ch.txt", f"../convex/{convex_folder}/leg3top-ch.txt")

# Remove the cloud files
for cloud in (base_cloud, top_cloud, leg_cloud):
    file = Path(convex_folder+cloud)
    if file.exists(): file.unlink()
