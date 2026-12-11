#!/usr/bin/env python3
"""Checks for generated/rl/rb5-850e_r5cam_rl.urdf: tree, joint spec, inertias, meshes, tool mass, zero-pose FK,
effort vs real gravity torque, stepped lens.

The URDF is read directly here (own parser and FK); generator functions are only imported where they are the
unit under test (gravity_torque_bounds, stepped_cyl_props) or for shared constants.

Run: python3 tools/tests/test_gen_rb5_r5cam_rl.py   (or pytest tools/tests/test_gen_rb5_r5cam_rl.py)
"""
from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gen_rb5_r5cam_rl import (BUILD_ROOT, CLAMP_MARGIN, LENS_CLAMP_RADIUS, LENS_LENGTH, LENS_MASS,  # noqa: E402
                              LENS_RADIUS, MOUNT_DIR, TOOL_LINKS,
                              cyl_inertia, efforts_from_bounds, gravity_torque_bounds, read_stl, stepped_cyl_props)

ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "generated/rl/rb5-850e_r5cam_rl.urdf"
MESH_PREFIX = f"file://{BUILD_ROOT}/"
OFFICIAL_REACH = 0.9277  # rainbow-robotics.com RB5-850 spec page
G = 9.81
DEG = math.pi / 180
# official spec (rainbow-robotics.com RB5-850 + manual v3.9 p367): name -> (URDF axis, limit rad, velocity rad/s)
JOINT_SPEC = {
    "base": ((0, 0, 1), 360 * DEG, 180 * DEG),
    "shoulder": ((0, 1, 0), 360 * DEG, 180 * DEG),
    "elbow": ((0, 1, 0), 165 * DEG, 180 * DEG),
    "wrist1": ((0, 1, 0), 360 * DEG, 180 * DEG),
    "wrist2": ((0, 0, 1), 360 * DEG, 180 * DEG),
    "wrist3": ((0, 1, 0), 360 * DEG, 180 * DEG),
}


# ---------- independent URDF reading ----------

def req(el: ET.Element, path: str, what: str) -> ET.Element:
    found = el.find(path)
    if found is None:
        raise AssertionError(f"{what}: <{path}> missing")
    return found


def val(el: ET.Element, key: str, what: str, default: str | None = None) -> str:
    v = el.get(key, default)
    if v is None:
        raise AssertionError(f"{what}: attribute '{key}' missing")
    return v


def vec(el: ET.Element | None, key: str, what: str, default: str = "0 0 0") -> np.ndarray:
    if el is None:
        return np.array([float(x) for x in default.split()])
    return np.array([float(x) for x in val(el, key, what, default).split()])


def rot_rpy(r: float, p: float, y: float) -> np.ndarray:
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def rot_axis(axis: np.ndarray, q: float) -> np.ndarray:
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(q) * K + (1 - math.cos(q)) * K @ K


def parent_of(j: ET.Element) -> str:
    return val(req(j, "parent", f"joint {j.get('name')}"), "link", f"joint {j.get('name')} <parent>")


def load() -> tuple[ET.Element, dict[str, ET.Element], dict[str, ET.Element]]:
    root = ET.parse(URDF).getroot()
    links = {val(l, "name", "<link>"): l for l in root.findall("link")}
    child_links = [val(req(j, "child", f"joint {j.get('name')}"), "link", f"joint {j.get('name')} <child>")
                   for j in root.findall("joint")]
    assert len(child_links) == len(set(child_links)), "a link has two parent joints"
    joints = dict(zip(child_links, root.findall("joint")))
    return root, links, joints


def fk(child: str, q: dict[str, float] | None = None) -> np.ndarray:
    """Base(link0)-frame pose of `child`; movable joints at q (missing = 0)."""
    _, _, joints = load()
    return _fk(joints, child, q or {})


def _fk(joints: dict[str, ET.Element], child: str, q: dict[str, float]) -> np.ndarray:
    T = np.eye(4)
    while child in joints:
        j = joints[child]
        what = f"joint {j.get('name')}"
        o = j.find("origin")
        A = np.eye(4)
        A[:3, :3] = rot_rpy(*vec(o, "rpy", what))
        A[:3, 3] = vec(o, "xyz", what)
        if j.get("type") != "fixed":
            M = np.eye(4)
            M[:3, :3] = rot_axis(vec(j.find("axis"), "xyz", what, "1 0 0"), q.get(val(j, "name", what), 0.0))
            A = A @ M
        T = A @ T
        child = parent_of(j)
    assert child == "link0", f"chain ends at {child}, not link0"
    return T


def fk_zero(child: str) -> np.ndarray:
    return fk(child)


def link_mass(link: ET.Element) -> float:
    return float(val(req(link, "inertial/mass", f"link {link.get('name')}"), "value", f"link {link.get('name')} <mass>"))


def tool_mass() -> float:
    _, links, _ = load()
    return sum(link_mass(links[n]) for n in TOOL_LINKS)


def gravity_torques(q: dict[str, float]) -> dict[str, float]:
    """|joint-axis gravity torque| for every movable joint at pose q (base fixed, g = -z of link0)."""
    _, links, joints = load()
    T = {name: _fk(joints, name, q) for name in links}
    com_w, mass = {}, {}
    for name, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            continue
        mass[name] = link_mass(link)
        com_w[name] = (T[name] @ np.r_[vec(inertial.find("origin"), "xyz", f"link {name}"), 1.0])[:3]
    force = np.array([0.0, 0.0, -G])
    out = {}
    for child, j in joints.items():
        if j.get("type") == "fixed":
            continue
        frame = T[child]  # joint frame = child link frame (joint rotation already applied)
        axis_w = frame[:3, :3] @ vec(j.find("axis"), "xyz", f"joint {j.get('name')}", "1 0 0")
        axis_w = axis_w / np.linalg.norm(axis_w)
        tau = np.zeros(3)
        for name in com_w:
            cur = name
            while cur != child and cur in joints:
                cur = parent_of(joints[cur])
            if cur == child:
                tau += np.cross(com_w[name] - frame[:3, 3], mass[name] * force)
        out[val(j, "name", "<joint>")] = abs(float(axis_w @ tau))
    return out


def urdf_efforts() -> dict[str, float]:
    root, _, _ = load()
    return {val(j, "name", "<joint>"): float(val(req(j, "limit", f"joint {j.get('name')}"), "effort", "<limit>"))
            for j in root.findall("joint") if j.get("type") != "fixed"}


def worst_gravity_torques(n_random: int = 600, seed: int = 0) -> dict[str, float]:
    """Max |gravity torque| per joint over seeded random poses within the URDF limits + stretched poses."""
    root, _, _ = load()
    movable = [j for j in root.findall("joint") if j.get("type") != "fixed"]
    names = [val(j, "name", "<joint>") for j in movable]
    lims = [(float(val(req(j, "limit", "x"), "lower", "x")), float(val(req(j, "limit", "x"), "upper", "x")))
            for j in movable]
    rng = np.random.default_rng(seed)
    poses = [dict(zip(names, [rng.uniform(lo, hi) for lo, hi in lims])) for _ in range(n_random)]
    # stretched: shoulder horizontal (±90°), elbow straight, wrist1 / wrist3 swept so the tool also lies horizontal
    for s in (math.pi / 2, -math.pi / 2):
        for w1 in (0.0, math.pi / 2, -math.pi / 2, math.pi):
            for w2 in (0.0, math.pi / 2, -math.pi / 2, math.pi):
                for w3 in (0.0, math.pi / 2, -math.pi / 2, math.pi):
                    poses.append({"shoulder": s, "elbow": 0.0, "wrist1": w1, "wrist2": w2, "wrist3": w3})
    worst = dict.fromkeys(names, 0.0)
    for q in poses:
        for name, t in gravity_torques(q).items():
            worst[name] = max(worst[name], t)
    return worst


# ---------- tests ----------

def test_tree_and_joints():
    root, links, joints = load()
    names = [val(j, "name", "<joint>") for j in root.findall("joint")]
    assert len(names) == len(set(names))
    roots = set(links) - set(joints)
    assert roots == {"link0"}, roots  # one root, every other link has exactly one parent joint
    assert all(parent_of(j) in links for j in joints.values())
    movable = [j for j in root.findall("joint") if j.get("type") != "fixed"]
    assert [j.get("name") for j in movable] == list(JOINT_SPEC)
    for child in links:
        if child != "link0":
            fk_zero(child)  # every link reaches link0


def test_joint_spec():
    root, _, _ = load()
    for j in root.findall("joint"):
        name = val(j, "name", "<joint>")
        if j.get("type") == "fixed":
            continue
        axis, lim, vel = JOINT_SPEC[name]
        assert j.get("type") == "revolute", name
        assert np.allclose(vec(j.find("axis"), "xyz", name, "1 0 0"), axis), (name, j.find("axis"))
        limit = req(j, "limit", f"joint {name}")
        assert abs(float(val(limit, "lower", name)) + lim) < 1e-5, (name, limit.attrib)
        assert abs(float(val(limit, "upper", name)) - lim) < 1e-5, (name, limit.attrib)
        assert abs(float(val(limit, "velocity", name)) - vel) < 1e-5, (name, limit.attrib)


def test_inertias_physical():
    _, links, _ = load()
    for name, link in links.items():
        inertial = link.find("inertial")
        if inertial is None:
            continue
        assert link_mass(link) > 0, name
        a = req(inertial, "inertia", f"link {name}").attrib
        I = np.array([[float(a["ixx"]), float(a["ixy"]), float(a["ixz"])],
                      [float(a["ixy"]), float(a["iyy"]), float(a["iyz"])],
                      [float(a["ixz"]), float(a["iyz"]), float(a["izz"])]])
        p = np.linalg.eigvalsh(I)
        assert p.min() > 0, (name, p)                                   # positive definite
        tol = 1e-9 * p.sum()
        assert p[0] + p[1] >= p[2] - tol, (name, p)                     # triangle inequality (smallest two vs largest)


def test_meshes_exist():
    root, _, _ = load()
    files = [val(m, "filename", "<mesh>") for m in root.iter("mesh")]
    assert files and all(f.startswith(MESH_PREFIX) for f in files)
    missing = [f for f in files if not (ROOT / f[len(MESH_PREFIX):]).is_file()]
    assert not missing, missing


def test_payload():
    assert 0 < tool_mass() < 5.0


def test_fk_zero_pose():
    # stretched arm: shoulder->elbow 0.425 + elbow->wrist1 0.392 + wrist2 offset 0.1107 = official reach
    _, _, joints = load()
    off = lambda c: vec(req(joints[c], "origin", f"joint into {c}"), "xyz", f"joint into {c}")
    reach = off("link3")[2] + off("link4")[2] + abs(off("link5")[1])
    assert abs(reach - OFFICIAL_REACH) < 1e-4, reach
    tcp = fk_zero("tcp")
    assert np.allclose(tcp[:3, 3], [0, -0.2074, 0.1692 + 0.425 + 0.392 + 0.1107], atol=1e-6)
    flange = fk_zero("tool_flange")[:3, :3]
    cam = fk_zero("camera_optical")
    # REP-103 optical: z = view = tool_flange -y, x = right = tool_flange -x, y = down = tool_flange -z
    assert np.allclose(cam[:3, 2], -flange[:, 1], atol=1e-6), cam[:3, :3]
    assert np.allclose(cam[:3, 0], -flange[:, 0], atol=1e-6), cam[:3, :3]
    assert np.allclose(cam[:3, 1], -flange[:, 2], atol=1e-6), cam[:3, :3]
    d = np.linalg.norm(cam[:3, 3] - tcp[:3, 3])
    assert 0.2 < d < 0.35, d                  # lens front ~0.25 m from the flange centre


TWO_LINK = """<robot name="two_link">
  <link name="l0"/>
  <link name="l1"><inertial><origin xyz="0.5 0 0"/><mass value="2"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="l2"><inertial><origin xyz="0.3 0 0"/><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link>
  <link name="tip"/>
  <joint name="shoulder" type="revolute"><origin xyz="0 0 0.2"/><parent link="l0"/><child link="l1"/><axis xyz="0 1 0"/></joint>
  <joint name="elbow" type="revolute"><origin xyz="0.6 0 0.8"/><parent link="l1"/><child link="l2"/><axis xyz="0 1 0"/></joint>
  <joint name="tip_joint" type="fixed"><origin xyz="1 0 0"/><parent link="l2"/><child link="tip"/></joint>
</robot>"""


def test_gravity_torque_two_link():
    # hand calc: elbow = 1 kg * 0.3 m * g; shoulder = (2 kg * 0.5 m + 1 kg * (|(0.6,0,0.8)| = 1.0 + 0.3) m) * g
    bounds = gravity_torque_bounds(ET.fromstring(TWO_LINK), G)
    assert set(bounds) == {"shoulder", "elbow"}
    assert math.isclose(bounds["elbow"], 0.3 * G)
    assert math.isclose(bounds["shoulder"], (2 * 0.5 + 1 * 1.3) * G)
    # effort = ceil(2 x bound, 10 N*m): shoulder 45.1 -> 50, elbow 5.9 -> 10; base = max(base, shoulder)
    assert efforts_from_bounds({"base": 1.0, **bounds}) == {"base": 50.0, "shoulder": 50.0, "elbow": 10.0}
    assert efforts_from_bounds({"base": 99.0, **bounds})["base"] == 200.0


def test_effort_covers_real_gravity_torque():
    worst = worst_gravity_torques()
    effort = urdf_efforts()
    assert worst["base"] < 1e-9, worst["base"]   # J1 axis vertical: no gravity load in any pose
    for name, t in worst.items():
        assert effort[name] >= t, (name, effort[name], t)


def test_stepped_lens():
    # equal radii collapse to one cylinder
    com, I = stepped_cyl_props(2.0, [(0.05, -0.1, 0.0), (0.05, 0.0, 0.1)])
    assert np.allclose(com, 0) and np.allclose(I, cyl_inertia(2.0, 0.05, 0.2))
    _, links, _ = load()
    lens = links["camera_lens"]
    cyls = [req(v, "geometry/cylinder", "camera_lens collision") for v in lens.findall("collision")]
    assert len(cyls) == 3 and len(lens.findall("visual")) == 1
    assert abs(sum(float(val(c, "length", "cylinder")) for c in cyls) - LENS_LENGTH) < 1e-6
    assert link_mass(lens) == LENS_MASS


def lens_ring_clearance() -> list[tuple[float, float, float, float]]:
    """Per lens segment (radius, z_start, z_end, min ring-vertex radius - lens radius); rf1535_2 STL vertices
    inside the segment's z span, in the camera_lens frame. inf = no bracket vertex in that span."""
    T = np.linalg.inv(fk_zero("camera_lens")) @ fk_zero("lens_mount")
    v = read_stl(MOUNT_DIR / "rf1535_2.stl").reshape(-1, 3)
    v = (T[:3, :3] @ v.T).T + T[:3, 3]
    _, links, _ = load()
    out = []
    for vis in links["camera_lens"].findall("collision"):
        cyl = req(vis, "geometry/cylinder", "camera_lens collision")
        r, h = float(val(cyl, "radius", "cylinder")), float(val(cyl, "length", "cylinder"))
        zc = vec(vis.find("origin"), "xyz", "camera_lens visual")[2]
        a, b = zc - h / 2, zc + h / 2
        inside = (v[:, 2] > a) & (v[:, 2] < b)
        clear = float(np.hypot(v[inside, 0], v[inside, 1]).min() - r) if inside.any() else math.inf
        out.append((r, a, b, clear))
    return out


def test_lens_ring_no_overlap():
    # the Ø82 clamp section must clear the ring bore; 10 um = float32 STL vertices on the bore (40.997..41.000 mm)
    clamp = [c for c in lens_ring_clearance() if c[0] < LENS_RADIUS]
    assert len(clamp) == 1 and clamp[0][3] > -1e-5, clamp


def test_lens_mesh_fits():
    """The lens visual OBJ has the official length and diameter and stays inside the bracket ring bore."""
    _, links, _ = load()
    vis = links["camera_lens"].findall("visual")
    assert len(vis) == 1
    name = val(req(vis[0], "geometry/mesh", "camera_lens visual"), "filename", "<mesh>")
    assert not vec(vis[0].find("origin"), "rpy", "camera_lens visual").any()
    lines = (ROOT / name[len(MESH_PREFIX):]).read_text().splitlines()
    v = np.array([l.split()[1:4] for l in lines if l.startswith("v ")], float)
    v = v + vec(vis[0].find("origin"), "xyz", "camera_lens visual")       # into the camera_lens frame
    faces = [[int(t.split("/")[0]) - 1 for t in l.split()[1:]] for l in lines if l.startswith("f ")]
    half = LENS_LENGTH / 2
    assert abs(v[:, 2].min() + half) < 1e-4 and abs(v[:, 2].max() - half) < 1e-4
    assert np.hypot(v[:, 0], v[:, 1]).max() <= LENS_RADIUS + 1e-4
    # surface points (sampled along every face edge) inside the ring span = clamp collision segment minus its margin
    clamp = [c for c in lens_ring_clearance() if c[0] < LENS_RADIUS][0]
    a, b = clamp[1] + CLAMP_MARGIN, clamp[2] - CLAMP_MARGIN
    edges = np.array([(f[i], f[(i + 1) % len(f)]) for f in faces for i in range(len(f))])
    t = np.linspace(0, 1, 21)[None, :, None]
    p = (v[edges[:, 0]][:, None, :] * (1 - t) + v[edges[:, 1]][:, None, :] * t).reshape(-1, 3)
    p = p[(p[:, 2] > a) & (p[:, 2] < b)]
    assert len(p) and np.hypot(p[:, 0], p[:, 1]).max() <= LENS_CLAMP_RADIUS + 1e-4, np.hypot(p[:, 0], p[:, 1]).max()


TESTS = (test_tree_and_joints, test_joint_spec, test_inertias_physical, test_meshes_exist, test_payload,
         test_fk_zero_pose, test_gravity_torque_two_link, test_effort_covers_real_gravity_torque, test_stepped_lens,
         test_lens_ring_no_overlap, test_lens_mesh_fits)

if __name__ == "__main__":
    failed = 0
    for t in TESTS:
        try:
            t(); print("PASS", t.__name__)
        except AssertionError as e:
            failed += 1; print("FAIL", t.__name__, repr(e)[:300])
    np.set_printoptions(precision=5, suppress=True)
    for name in ("tcp", "camera_sensor", "camera_optical"):
        T = fk_zero(name)
        print(name, "xyz", T[:3, 3], "\n  R(cols x,y,z)=\n", T[:3, :3])
    print(f"tool mass {tool_mass():.4f} kg, payload margin {5.0 - tool_mass():.4f} kg")
    effort, worst = urdf_efforts(), worst_gravity_torques()
    for name, t in worst.items():
        print(f"{name}: real max gravity torque {t:.2f} N*m, effort {effort[name]:g}, ratio {t / effort[name]:.3f}")
    for r, a, b, c in lens_ring_clearance():
        print(f"lens Ø{2e3 * r:.1f} z {a * 1e3:.1f}..{b * 1e3:.1f} mm: min ring clearance {c * 1e3:.4f} mm")
    sys.exit(1 if failed else 0)
