#!/usr/bin/env python3
"""RB5-850E + tool flange + lens bracket + EOS R5/RF24-105 Z/PZ-E2 -> RL URDF + manifest (draft).

Reads vendor/rainbow_rb5_850e/rb5_850e.urdf (rbpodo_ros2 5e8294a9) and
vendor/studiolab_camera_mount/meshes/*.stl, writes generated/rl/rb5-850e_r5cam_rl{.urdf,_manifest.yaml}.
All "임시" values are listed in the manifest `provisional` block and in the READMEs.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
ASSET = "rb5-850e_r5cam_rl"
VENDOR_URDF = ROOT / "vendor/rainbow_rb5_850e/rb5_850e.urdf"
MOUNT_DIR = ROOT / "vendor/studiolab_camera_mount/meshes"
# shortcut: mesh URIs are absolute for the build host, like every generated/rl URDF
# (file:///home/user/r2s/robot_descriptions/...); regenerate if the build host's home differs.
BUILD_ROOT = "/home/user/r2s/robot_descriptions"
TOOL_LINKS = ("tool_flange", "lens_mount", "camera_body", "camera_lens", "camera_pze2")  # everything past tcp with mass

AL6061_DENSITY = 2700.0  # kg/m^3, 재질 가정
DEG = math.pi / 180.0
# Rainbow 공식 페이지 rainbow-robotics.com/en/products/rb5-850 + 매뉴얼 v3.9 p367: ±360°, Elbow(J3) ±165°, 180°/s
JOINT_LIMITS = {  # vendor joint -> (limit rad, official label)
    "base": (360 * DEG, "J1"), "shoulder": (360 * DEG, "J2"), "elbow": (165 * DEG, "J3"),
    "wrist1": (360 * DEG, "J4"), "wrist2": (360 * DEG, "J5"), "wrist3": (360 * DEG, "J6"),
}
JOINT_VELOCITY = 180 * DEG
GRAVITY = 9.81
EFFORT_SAFETY = 2.0   # effort = ceil(EFFORT_SAFETY x worst static gravity torque, EFFORT_STEP)
EFFORT_STEP = 10.0
EFFORT_NOTE = "임시값: 중력 유지 계산 기반, Rainbow 정격 토크 아님(정격 미확인)"

# --- assembly geometry, tool_flange frame: origin = robot flange face centre, +z = outward flange normal ---
STEP_TO_TF_Z = 0.010        # STEP z=-10 mm disc underside sits on the robot flange face (추정)
LENS_AXIS_Z = 0.070         # arm top (tf z=0) + 70 mm bracket ring-centre height (Lens Bracket 도면)
BRACKET_HOLE_Y = -0.1224    # foot hole in the 2nd slot, slot mid-point (임시 맞춤; slot spans -0.1024..-0.1424)
BRACKET_HOLE_IN_STEP = np.array([0.0, -0.070, 0.048])  # rf1535_2 foot hole on the foot underside
BODY_SIZE, BODY_MASS = (0.1385, 0.088, 0.0975), 0.738   # x width, y depth (along view), z height
LENS_RADIUS, LENS_LENGTH, LENS_MASS = 0.0885 / 2, 0.199, 1.330
# 임시: 고정 구간 지름은 브래킷 링 안지름(Ø82, rf1535_2 bore)으로 가정. The bracket clamps a thinner barrel
# section; its real diameter/position are unknown, so the section spans every bracket vertex closer to the lens
# axis than the Ø88.5 barrel (ring z -18..0 mm plus the web under the lens up to z +18.2 mm in the STEP), +2 mm
# each side.
LENS_CLAMP_RADIUS = 0.082 / 2
CLAMP_MARGIN = 0.002
LENS_NOTE = "임시: 고정 구간 지름은 브래킷 링 안지름으로 가정"
# visual only: DyCraft object run studio1211_rf24105_lens (Canon side photo + public dimensions, 구간 지름은 사진 추정)
LENS_VISUAL_OBJ = "rf24105_f28_z.obj"
PZE2_SIZE, PZE2_MASS = (0.060, 0.105, 0.081), 0.155     # x thickness, y along lens, z height
SENSOR_BEHIND_MOUNT = 0.020                             # 임시: 마운트 면 뒤 20 mm

BODY_XYZ = np.array([0.0, 0.0, LENS_AXIS_Z])            # 임시: lens axis through body-box centre, body over disc centre
MOUNT_FACE_Y = float(BODY_XYZ[1]) - BODY_SIZE[1] / 2        # body front face = lens mount face (임시)
LENS_XYZ = np.array([0.0, MOUNT_FACE_Y - LENS_LENGTH / 2, LENS_AXIS_Z])
# PZ-E2 on the photographer's left (+x here, view = -y, up = +z), centred on the lens length (임시)
PZE2_XYZ = np.array([LENS_RADIUS + PZE2_SIZE[0] / 2, float(LENS_XYZ[1]), LENS_AXIS_Z])
OPTICAL_XYZ = np.array([0.0, MOUNT_FACE_Y - LENS_LENGTH, LENS_AXIS_Z])
SENSOR_XYZ = np.array([0.0, MOUNT_FACE_Y + SENSOR_BEHIND_MOUNT, LENS_AXIS_Z])
# REP-103 optical: z = view (-y_tf), x = right (-x_tf), y = down (-z_tf)
R_OPTICAL = np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, -1.0, 0.0]]).T
R_X90 = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])  # rpy (pi/2, 0, 0)
LENS_MOUNT_P = np.array([0, BRACKET_HOLE_Y, 0]) - R_X90 @ BRACKET_HOLE_IN_STEP  # foot hole onto arm top


def tf(R=np.eye(3), p=(0, 0, 0)) -> np.ndarray:
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def rpy_of(R: np.ndarray) -> tuple[float, float, float]:
    """URDF rpy (R = Rz(y) Ry(p) Rx(r))."""
    p = math.asin(-max(-1.0, min(1.0, R[2, 0])))
    if abs(math.cos(p)) < 1e-9:  # gimbal lock: put everything in roll
        return math.atan2(-R[1, 2], R[1, 1]), p, 0.0
    return math.atan2(R[2, 1], R[2, 2]), p, math.atan2(R[1, 0], R[0, 0])


def read_stl(path: Path) -> np.ndarray:
    data = path.read_bytes()
    n = int(np.frombuffer(data[80:84], "<u4")[0])
    rec = np.frombuffer(data[84:84 + 50 * n], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    if len(rec) != n:
        raise ValueError(f"{path}: truncated binary STL ({len(rec)} of {n} triangles)")
    return rec["v"].astype(float)  # (n, 3, 3)


def mesh_mass_props(tri: np.ndarray, density: float) -> tuple[float, float, np.ndarray, np.ndarray]:
    """Volume, mass, centre of mass and inertia about the CoM of a closed triangle mesh (signed tetrahedra)."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    det = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = det.sum() / 6.0
    com = (det[:, None] * (a + b + c)).sum(0) / 24.0 / vol
    s = a + b + c
    cov = sum((det[:, None, None] * np.einsum("ni,nj->nij", v, v)) for v in (a, b, c))
    cov = (cov + (det[:, None, None] * np.einsum("ni,nj->nij", s, s))).sum(0) / 120.0 * density
    mass = density * vol
    cov_c = cov - mass * np.outer(com, com)
    return vol, mass, com, np.trace(cov_c) * np.eye(3) - cov_c


def fmt(v) -> str:
    return " ".join(f"{x:.9g}" if abs(x) > 1e-12 else "0" for x in v)


def sub(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def need(el: ET.Element, path: str, what: str) -> ET.Element:
    """el.find(path), or stop naming what is missing."""
    found = el.find(path)
    if found is None:
        raise ValueError(f"{what}: <{path}> missing")
    return found


def attr(el: ET.Element, key: str, what: str) -> str:
    value = el.get(key)
    if value is None:
        raise ValueError(f"{what}: attribute '{key}' missing")
    return value


def floats(el: ET.Element, key: str, what: str, default: str | None = None) -> np.ndarray:
    value = el.get(key, default)
    if value is None:
        raise ValueError(f"{what}: attribute '{key}' missing")
    return np.array([float(x) for x in value.split()])


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def gravity_torque_bounds(robot: ET.Element, g: float = GRAVITY) -> dict[str, float]:
    """Worst static gravity torque per movable joint: everything beyond it stretched out horizontally.

    For each downstream link i: arm r_i = sum of the rigid segment lengths joint origin -> next movable
    joint origins -> CoM_i (all fixed in their links, so this is the fully stretched distance, an
    upper bound on the lever in any pose); bound = g * sum(m_i * r_i). Ignores the joint axis direction.
    """
    joints = {attr(need(j, "child", f"joint {j.get('name')}"), "link", f"joint {j.get('name')} <child>"): j
              for j in robot.findall("joint")}
    T: dict[str, np.ndarray] = {}

    def pose(link: str) -> np.ndarray:  # zero-pose transform of the link frame in the root frame
        if link not in T:
            j = joints.get(link)
            if j is None:
                T[link] = np.eye(4)
            else:
                what = f"joint {j.get('name')}"
                o = need(j, "origin", what)
                parent = attr(need(j, "parent", what), "link", f"{what} <parent>")
                T[link] = pose(parent) @ tf(rpy_matrix(*floats(o, "rpy", what, "0 0 0")), floats(o, "xyz", what, "0 0 0"))
        return T[link]

    bounds = {}
    for child, j in joints.items():
        if j.get("type") == "fixed":
            continue
        torque = 0.0
        for link in robot.findall("link"):
            name = attr(link, "name", "<link>")
            inertial = link.find("inertial")
            path, cur = [], name
            while cur != child and cur in joints:  # links from `name` up to the joint's child
                path.append(cur)
                cur = attr(need(joints[cur], "parent", f"joint into {cur}"), "link", f"joint into {cur} <parent>")
            if cur != child or inertial is None:
                continue  # not downstream of this joint, or massless frame
            what = f"link {name} <inertial>"
            mass = float(attr(need(inertial, "mass", what), "value", f"{what} <mass>"))
            com = pose(name) @ np.r_[floats(need(inertial, "origin", what), "xyz", what, "0 0 0"), 1.0]
            points = [pose(child)[:3, 3]]
            points += [pose(l)[:3, 3] for l in reversed(path) if joints[l].get("type") != "fixed"]
            points.append(com[:3])
            torque += mass * sum(float(np.linalg.norm(b - a)) for a, b in zip(points, points[1:]))
        bounds[attr(j, "name", "<joint>")] = g * torque
    return bounds


def efforts_from_bounds(bounds: dict[str, float]) -> dict[str, float]:
    effort = {j: math.ceil(EFFORT_SAFETY * t / EFFORT_STEP) * EFFORT_STEP for j, t in bounds.items()}
    if "base" not in effort or "shoulder" not in effort:
        raise ValueError(f"vendor joint names changed, got {sorted(effort)}")
    # J1 axis is vertical on a fixed upright base (no gravity load); never below J2's
    effort["base"] = max(effort["base"], effort["shoulder"])
    return effort


def add_link(robot, name, mass=None, com=(0, 0, 0), inertia=None, visuals=(), collisions=None):
    """collisions default to the visual shapes."""
    link = sub(robot, "link", name=name)
    for kind, shapes in (("visual", visuals), ("collision", visuals if collisions is None else collisions)):
        for origin, geom in shapes:
            el = sub(link, kind)
            sub(el, "origin", xyz=fmt(origin[0]), rpy=fmt(origin[1]))
            g = sub(el, "geometry")
            sub(g, geom[0], **geom[1])
    if mass is not None:
        if inertia is None:
            raise ValueError(f"link {name}: mass given without inertia")
        I = inertia
        inert = sub(link, "inertial")
        sub(inert, "origin", xyz=fmt(com), rpy="0 0 0")
        sub(inert, "mass", value=f"{mass:.6g}")
        sub(inert, "inertia", ixx=f"{I[0,0]:.6g}", ixy=f"{I[0,1]:.6g}", ixz=f"{I[0,2]:.6g}",
            iyy=f"{I[1,1]:.6g}", iyz=f"{I[1,2]:.6g}", izz=f"{I[2,2]:.6g}")
    return link


def add_fixed(robot, name, parent, child, T):
    j = sub(robot, "joint", name=name, type="fixed")
    sub(j, "origin", xyz=fmt(T[:3, 3]), rpy=fmt(rpy_of(T[:3, :3])))
    sub(j, "parent", link=parent)
    sub(j, "child", link=child)


def box_inertia(m, size):
    x, y, z = size
    return np.diag([m / 12 * (y * y + z * z), m / 12 * (x * x + z * z), m / 12 * (x * x + y * y)])


def cyl_inertia(m, r, h):  # axis = local z
    return np.diag([m / 12 * (3 * r * r + h * h)] * 2 + [m * r * r / 2])


def lens_segments(z_lo: float, z_hi: float) -> list[tuple[float, float, float]]:
    """Stepped lens along local z: (radius, z_start, z_end); clamp section [z_lo, z_hi] at the ring bore."""
    half = LENS_LENGTH / 2
    if not -half < z_lo < z_hi < half:
        raise ValueError(f"lens clamp section [{z_lo}, {z_hi}] not inside the lens [-{half}, {half}]")
    return [(LENS_RADIUS, -half, z_lo), (LENS_CLAMP_RADIUS, z_lo, z_hi), (LENS_RADIUS, z_hi, half)]


def stepped_cyl_props(mass: float, segs: list[tuple[float, float, float]]) -> tuple[np.ndarray, np.ndarray]:
    """Uniform-density stack of coaxial cylinders (axis = local z): CoM and inertia about the CoM."""
    vols = np.array([math.pi * r * r * (b - a) for r, a, b in segs])
    ms = mass * vols / vols.sum()
    zs = np.array([(a + b) / 2 for _, a, b in segs])
    zc = float(ms @ zs / mass)
    I = sum((cyl_inertia(m, r, b - a) + m * (z - zc) ** 2 * np.diag([1.0, 1.0, 0.0])
             for m, z, (r, a, b) in zip(ms, zs, segs)), np.zeros((3, 3)))
    return np.array([0.0, 0.0, zc]), I


def build() -> tuple[ET.Element, dict]:
    robot = ET.parse(VENDOR_URDF).getroot()
    robot.set("name", ASSET)
    for el in list(robot):
        if el.tag == "ros2_control":  # rbpodo hardware plugin, not used by the importer
            robot.remove(el)
    for mesh in robot.iter("mesh"):
        mesh.set("filename", attr(mesh, "filename", "vendor <mesh>").replace(
            "package://rbpodo_description/", f"file://{BUILD_ROOT}/vendor/rainbow_rb5_850e/"))
    for joint in robot.findall("joint"):
        name = attr(joint, "name", "vendor <joint>")
        if name in JOINT_LIMITS:
            lim = need(joint, "limit", f"vendor joint {name}")
            rad = JOINT_LIMITS[name][0]
            lim.set("lower", f"{-rad:.6f}"); lim.set("upper", f"{rad:.6f}")
            lim.set("velocity", f"{JOINT_VELOCITY:.6f}")

    props = {}
    for part, step_name, step_volume_mm3 in (("tool_flange", "tool_flange_con", 40578.419566772565),
                                             ("lens_mount", "rf1535_2", 39026.28599712542)):
        vol, mass, com, I = mesh_mass_props(read_stl(MOUNT_DIR / f"{step_name}.stl"), AL6061_DENSITY)
        # STL tessellation must keep the STEP solid volume (build123d) within 0.5 %
        if abs(vol * 1e9 / step_volume_mm3 - 1) >= 0.005:
            raise ValueError(f"{part}: STL volume {vol * 1e9:.1f} mm3 differs from STEP {step_volume_mm3:.1f} mm3 by >= 0.5 %")
        props[part] = dict(stl=step_name, volume_m3=vol, mass=mass, com=com, inertia=I)

    uri = lambda n: f"file://{BUILD_ROOT}/vendor/studiolab_camera_mount/meshes/{n}.stl"
    zero = ((0, 0, 0), (0, 0, 0))
    tf_off = np.array([0, 0, STEP_TO_TF_Z])
    p = props["tool_flange"]
    add_link(robot, "tool_flange", p["mass"], p["com"] + tf_off, p["inertia"],
             [(((0, 0, STEP_TO_TF_Z), (0, 0, 0)), ("mesh", {"filename": uri(p["stl"])}))])
    p = props["lens_mount"]
    add_link(robot, "lens_mount", p["mass"], p["com"], p["inertia"], [(zero, ("mesh", {"filename": uri(p["stl"])}))])
    add_link(robot, "camera_body", BODY_MASS, inertia=box_inertia(BODY_MASS, BODY_SIZE),
             visuals=[(zero, ("box", {"size": fmt(BODY_SIZE)}))])
    # ring axial span in lens local z: bracket z -> tf -y (R_X90), lens local z = -(tf y - LENS_XYZ y)
    bracket = read_stl(MOUNT_DIR / "rf1535_2.stl").reshape(-1, 3)
    near_axis = bracket[np.hypot(bracket[:, 0], bracket[:, 1]) < LENS_RADIUS, 2]  # bracket z = lens axis
    ring_tf_y = [float(LENS_MOUNT_P[1]) - z for z in (float(near_axis.min()), float(near_axis.max()))]
    ring_local = sorted(-(y - float(LENS_XYZ[1])) for y in ring_tf_y)
    segs = lens_segments(ring_local[0] - CLAMP_MARGIN, ring_local[1] + CLAMP_MARGIN)
    lens_com, lens_I = stepped_cyl_props(LENS_MASS, segs)
    robot.append(ET.Comment(f" camera_lens: visual = {LENS_VISUAL_OBJ} (임시 형상), collision/inertia = stepped cylinder, {LENS_NOTE} "))
    # the OBJ origin is the mount-face centre with +z toward the lens front; the link origin is the lens centre
    add_link(robot, "camera_lens", LENS_MASS, lens_com, lens_I,
             visuals=[(((0, 0, -LENS_LENGTH / 2), (0, 0, 0)),
                       ("mesh", {"filename": f"file://{BUILD_ROOT}/vendor/studiolab_camera_mount/meshes/{LENS_VISUAL_OBJ}"}))],
             collisions=[(((0, 0, (a + b) / 2), (0, 0, 0)), ("cylinder", {"radius": f"{r:g}", "length": f"{b - a:.6g}"}))
                         for r, a, b in segs])
    add_link(robot, "camera_pze2", PZE2_MASS, inertia=box_inertia(PZE2_MASS, PZE2_SIZE),
             visuals=[(zero, ("box", {"size": fmt(PZE2_SIZE)}))])
    sub(robot, "link", name="camera_optical")
    sub(robot, "link", name="camera_sensor")

    # tcp frame = link6 frame at the flange face; flange normal is link6 -y -> tool_flange z (Rx(+90°))
    T_tcp_tf = tf(R_X90)
    lens_mount_p = LENS_MOUNT_P
    T_tf = {
        "lens_mount": tf(R_X90, lens_mount_p),   # bracket +y = tf +z (up), bracket +z (foot) = tf -y (forward)
        "camera_body": tf(p=BODY_XYZ),
        "camera_lens": tf(R_X90, LENS_XYZ),      # cylinder axis (local z) along tf -y
        "camera_pze2": tf(p=PZE2_XYZ),
        "camera_optical": tf(R_OPTICAL, OPTICAL_XYZ),
        "camera_sensor": tf(R_OPTICAL, SENSOR_XYZ),
    }
    add_fixed(robot, "tool_flange_joint", "tcp", "tool_flange", T_tcp_tf)
    for child in ("lens_mount", "camera_body", "camera_lens", "camera_pze2"):
        add_fixed(robot, f"{child}_joint", "tool_flange", child, T_tf[child])
    add_fixed(robot, "camera_optical_joint", "camera_lens", "camera_optical",
              np.linalg.inv(T_tf["camera_lens"]) @ T_tf["camera_optical"])
    add_fixed(robot, "camera_sensor_joint", "camera_body", "camera_sensor",
              np.linalg.inv(T_tf["camera_body"]) @ T_tf["camera_sensor"])
    bounds = gravity_torque_bounds(robot)
    efforts = efforts_from_bounds(bounds)
    for joint in robot.findall("joint"):
        name = attr(joint, "name", "<joint>")
        if name in efforts:
            need(joint, "limit", f"joint {name}").set("effort", f"{efforts[name]:g}")
            joint.insert(0, ET.Comment(f" effort {efforts[name]:g} N*m = {EFFORT_NOTE}; "
                                       f"worst static gravity torque {bounds[name]:.1f} N*m "))
    return robot, dict(props=props, T_tf=T_tf, lens_mount_p=lens_mount_p, bounds=bounds, efforts=efforts,
                       lens_segments=segs, lens_com=lens_com)


def manifest(robot: ET.Element, info: dict) -> dict:
    joints = robot.findall("joint")
    movable = [attr(j, "name", "<joint>") for j in joints if j.get("type") != "fixed"]
    optical_joint = next((j for j in joints if j.get("name") == "camera_optical_joint"), None)
    if optical_joint is None:
        raise ValueError("joint camera_optical_joint missing")
    optical = need(optical_joint, "origin", "joint camera_optical_joint")
    tool_mass = sum(float(attr(need(l, "inertial/mass", f"link {l.get('name')}"), "value", f"link {l.get('name')} <mass>"))
                    for l in robot.findall("link")
                    if l.get("name") in TOOL_LINKS)
    return {
        "source_urdf": "vendor/rainbow_rb5_850e/rb5_850e.urdf",
        "generated_urdf": f"generated/rl/{ASSET}.urdf",
        "asset": ASSET,
        "collision_approximation": {"default": "convex_hull"},
        "schema": {
            "link0..link6, tcp": "RB5-850E vendor links (rbpodo_ros2 5e8294a9), tcp = flange face (link6 -y 0.0967)",
            "base, shoulder, elbow, wrist1, wrist2, wrist3": "vendor joint names = official J1..J6 (manual v3.9 p11)",
            "tool_flange": "tool_flange_con.stp, origin = robot flange face centre, +z = outward flange normal",
            "lens_mount": "rf1535_2.stp lens bracket (ring centre origin)",
            "camera_body/camera_lens/camera_pze2": "EOS R5 / RF24-105mm F2.8 L IS USM Z / PZ-E2 (임시 형상): body/PZ-E2 = boxes, camera_lens visual = OBJ mesh, collision/inertia = stepped cylinder",
            "camera_optical": "lens front centre, REP-103 optical (+z view, +x right, +y down)",
            "camera_sensor": "image sensor plane, 20 mm behind the mount face (임시), same axes as camera_optical",
        },
        "camera_view_frame": {
            "link": "camera_optical",
            "parent_link": "camera_lens",
            "rgb_lens_usd_frame": None,  # no head_v1 graft on this asset - see build_usd_patch.md
            "xyz": [float(x) for x in floats(optical, "xyz", "camera_optical_joint <origin>")],
            "rpy": [float(x) for x in floats(optical, "rpy", "camera_optical_joint <origin>")],
            "convention": "REP-103 optical (+Z viewing direction, +X right, +Y down); NOT the openarm head_cam_view convention",
        },
        "control_joint_order": movable,
        "kinematic_joint_order": list(movable),
        "fixed_joint_order": [j.get("name") for j in joints if j.get("type") == "fixed"],
        "link_order": [l.get("name") for l in robot.findall("link")],
        "source_to_canonical_joints": {j: j for j in movable},
        "self_collision_filtered_pairs": [
            ["link6", "tool_flange"], ["link5", "tool_flange"], ["tool_flange", "lens_mount"],
            ["tool_flange", "camera_body"], ["lens_mount", "camera_lens"], ["lens_mount", "camera_body"],
            ["camera_body", "camera_lens"], ["camera_lens", "camera_pze2"], ["camera_body", "camera_pze2"],
        ],
        "joint_effort": {
            "note": EFFORT_NOTE,
            "rule": f"ceil({EFFORT_SAFETY:g} x worst static gravity torque (everything beyond the joint stretched "
                    f"horizontally, tool included), {EFFORT_STEP:g} N*m); base = max(base bound rule, shoulder)",
            "worst_gravity_torque_nm": {j: round(t, 2) for j, t in info["bounds"].items()},
            "effort_nm": dict(info["efforts"]),
        },
        "camera_lens_segments": {
            "note": LENS_NOTE,
            "frame": "camera_lens local z (+z = toward the lens front / camera_optical), origin = lens centre",
            "segments_m": [{"diameter": round(2 * r, 4), "z_start": round(a, 4), "z_end": round(b, 4)}
                           for r, a, b in info["lens_segments"]],
        },
        "payload": {"rated_kg": 5.0, "tool_mass_kg": round(tool_mass, 4),
                    "note": "quick-release plate between disc and camera not modelled"},
        "provisional": [
            f"joint effort: {EFFORT_NOTE}",
            "joint_effort.worst_gravity_torque_nm.base is the axis-blind upper bound; J1 is vertical on the fixed "
            "base so its real gravity load is 0 (effort base = max(base bound, shoulder) only as a placeholder)",
            "tool_flange: disc underside (STEP z=-10 mm) on the flange face, rotation about the tool axis unmeasured (추정)",
            "lens_mount: foot hole at slot-2 mid-point y=-122.4 mm, foot pointing forward (임시 맞춤)",
            "camera body/PZ-E2 are boxes, lens visual is a photo-estimated OBJ, lens collision/inertia a stepped cylinder (임시 형상); lens axis through body-box centre; body centred over the disc",
            "camera_sensor 20 mm behind mount face (임시)",
            f"camera_lens collision/inertia: stepped cylinder Ø88.5 / Ø82 clamp section / Ø88.5, length 199 mm, 1.330 kg uniform density; {LENS_NOTE}",
            f"camera_lens visual: {LENS_VISUAL_OBJ}, shaped from a public side photo and Ø88.5 x 199 mm; section diameters are photo estimates (임시 형상)",
            "lens_mount-camera_lens stays filtered: the ring bore equals the clamp diameter (zero clearance) and "
            "convex_hull fills the ring bore, so the hull would still swallow the lens",
            "STL part masses = volume x Al6061 2700 kg/m^3 (재질 가정)",
        ],
    }


def indent_xml(root: ET.Element) -> str:
    ET.indent(root, space="  ")
    return '<?xml version="1.0"?>\n<!-- Generated by tools/gen_rb5_r5cam_rl.py. Do not edit by hand. -->\n' \
        + ET.tostring(root, encoding="unicode") + "\n"


def main() -> None:
    robot, info = build()
    out = ROOT / "generated/rl"
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{ASSET}.urdf").write_text(indent_xml(robot), encoding="utf-8")
    text = "# Generated by tools/gen_rb5_r5cam_rl.py (draft, 1211_studio_shoot). Do not edit by hand.\n" \
        + yaml.safe_dump(manifest(robot, info), sort_keys=False, allow_unicode=True)
    (out / f"{ASSET}_manifest.yaml").write_text(text, encoding="utf-8")
    for part, p in info["props"].items():
        print(part, f"V={p['volume_m3']*1e9:.1f} mm3 m={p['mass']:.4f} kg com={np.round(p['com'], 5)}")
    print("lens_mount origin in tool_flange:", np.round(info["lens_mount_p"], 5))
    for j, t in info["bounds"].items():
        print(f"{j}: worst gravity torque {t:.2f} N*m -> effort {info['efforts'][j]:g}")


if __name__ == "__main__":
    main()
