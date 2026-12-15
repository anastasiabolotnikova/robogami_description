import math
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Shorthand for the three system-identified motor variants (see
# etc/robogami_config_{small,medium,big}.yaml), so `variant:=B/M/S` can be
# used instead of spelling out the full urdf_file path
VARIANT_URDF = {
    "B": "robogami_big.urdf",
    "M": "robogami_medium.urdf",
    "S": "robogami_small.urdf",
}

# Same constants as mc_robogami's RobogamiRobotModule (robogami.h) -- keep in sync
BASELINE_LEG_ANGLE_DEG = 35.0 # defaultLegAngleDeg
STANCE_TOP_HEIGHT = 0.093 # stanceTopHeight, m


# Initial slider positions: the same closed-chain stance mc_robogami computes (_stance in
# robogami.in.cpp), from the loaded URDF itself; other joints 0. leg_angle_deg (optional) sets
# l1/l2/l3 instead of the default, and the rest of the chain is solved to keep it closed, with the
# top hexagon level and centered.
def compute_stance(robot_description, leg_angle_deg=None):
    origins = {j.get("name"): [float(v) for v in j.find("origin").get("xyz").split()]
               for j in ET.fromstring(robot_description).iter("joint") if j.find("origin") is not None}
    if "leg1TopPlate_joint" not in origins:
        # baseline robogami.urdf
        leg = math.radians(BASELINE_LEG_ANGLE_DEG if leg_angle_deg is None else leg_angle_deg)
        stance = {"l1": leg, "x_l1roty": math.pi - 2.0 * leg, "l1topBase": leg, "l2TopMove": leg}
    else:
        # system-identified variants: legs on motor-driven plates (offset o) and hinged on plates
        # under the top hexagon (tp); see robogami.in.cpp for the derivation. In the leg's plane, the
        # first half plus the plate offset is a rigid arm turned by l1, and the second half (length
        # L, at angle b) must reach the top hinge, d further out and H higher than the motor pivot.
        p0, o, tp = origins["l1"], origins["leg1_joint"], origins["leg1TopPlate_joint"]
        L = math.hypot(*origins["l1topBase"])
        top_r = math.hypot(*origins["topCenter"])
        d = top_r - math.hypot(p0[0], p0[1])
        arm = L - o[0]
        if leg_angle_deg is None:
            # default: from the top hexagon's height
            H = STANCE_TOP_HEIGHT + tp[2] - p0[2]
            D = math.hypot(d, H)
            R = math.hypot(arm, o[2])
            leg = math.atan2(H, d) - math.acos((D * D + R * R - L * L) / (2.0 * D * R)) - math.atan2(o[2], arm)
            b = math.atan2(H - arm * math.sin(leg) - o[2] * math.cos(leg), d - arm * math.cos(leg) + o[2] * math.sin(leg))
        else:
            # given l1: centering fixes the second half's angle, and the height follows
            leg = math.radians(leg_angle_deg)
            cos_b = (d - arm * math.cos(leg) + o[2] * math.sin(leg)) / L
            if abs(cos_b) > 1.0:
                raise ValueError(f"leg_angle {leg_angle_deg} deg can't close the chain for this model")
            b = math.acos(cos_b)
        stance = {"l1": leg, "x_l1roty": b - leg, "l1topBase": math.pi - b, "l2TopMove": math.pi - b}  # legs 2/3 hinge as leg 1
    stance.update({"l2": stance["l1"], "l3": stance["l1"], "x_l2roty": stance["x_l1roty"],
                   "x_l3roty": stance["x_l1roty"], "l3TopMove": stance["l2TopMove"]})
    # the GUI sliders would silently clamp out-of-range values and break the closed chain
    limits = {j.get("name"): (float(j.find("limit").get("lower")), float(j.find("limit").get("upper")))
              for j in ET.fromstring(robot_description).iter("joint") if j.find("limit") is not None}
    outside = [f"{k}={math.degrees(v):.1f}deg" for k, v in stance.items()
               if k in limits and not limits[k][0] - 1e-9 <= v <= limits[k][1] + 1e-9]
    if outside:
        raise ValueError(f"stance outside joint limits: {', '.join(outside)}")
    return stance

def launch_setup(context, *args, **kwargs):

    variant = LaunchConfiguration("variant").perform(context).strip().upper()
    if variant:
        if variant not in VARIANT_URDF:
            raise ValueError(
                f"Unknown variant '{variant}', expected one of {sorted(VARIANT_URDF)} (big/medium/small)")
        pkg_share = FindPackageShare("robogami_description").perform(context)
        urdf_path = f"{pkg_share}/urdf/{VARIANT_URDF[variant]}"
    else:
        urdf_path = LaunchConfiguration("urdf_file").perform(context)

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    leg_angle = LaunchConfiguration("leg_angle").perform(context).strip()
    stance = compute_stance(robot_description, float(leg_angle) if leg_angle else None)

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),

        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            # launch_ros doesn't flatten nested dicts, so pass "zeros.<joint>" keys directly
            parameters=[{f"zeros.{k}": v for k, v in stance.items()}],
        ),

        Node(
            package="rviz2",
            executable="rviz2",
        ),
    ]

def generate_launch_description():

    urdf_default = PathJoinSubstitution([
        FindPackageShare("robogami_description"),
        "urdf",
        "robogami.urdf"
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            "urdf_file",
            default_value=urdf_default,
            description="Path to URDF file (ignored if 'variant' is set)"
        ),

        DeclareLaunchArgument(
            "variant",
            default_value="",
            description="Shorthand for a motor variant: B (big), M (medium) or S (small) -- "
                        "overrides urdf_file when set"
        ),

        DeclareLaunchArgument(
            "leg_angle",
            default_value="",
            description="Initial l1/l2/l3 angle in degrees; the rest of the closed chain is solved to "
                        "keep the top hexagon level and centered. Default: the robot module's stance"
        ),

        OpaqueFunction(function=launch_setup)
    ])
