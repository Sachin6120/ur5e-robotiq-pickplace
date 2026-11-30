#!/usr/bin/env python3
"""CS3 — virtual safety-zone enforcement: robot model, FK and zone geometry.

NAMING. This milestone is **CS3** (virtual keep-out zones). It is NOT the
historical **CS0.3** controller-seam qualification whose files are named
`cs03_*`. Every CS3 file is named `cs3_*` and every CS3 symbol/identifier
says CS3. The two are different milestones and must never be conflated.

SCOPE. This module is read-only with respect to the robot: it loads the
project's own `ur5e_robotiq.urdf.xacro`, computes forward kinematics for a
commanded joint vector, and measures distance from conservative geometric
enclosures of the arm and gripper to one axis-aligned keep-out box expressed
in the robot base frame. It publishes nothing, commands nothing, and writes
no production file or validated constant.

WHY NO NEW LIBRARY
    MoveIt's Python bindings (`moveit_py`) are not installed in this
    workspace -- verified by import probe -- so MoveIt's RobotModel/RobotState
    FK is not reachable from Python here. `PyKDL` is installed but
    `kdl_parser_py` is not, so a KDL chain would have to be hand-built from
    the URDF anyway. CS3 therefore parses the project's own URDF with the
    standard library and composes the same fixed/revolute/prismatic joint
    transforms a URDF defines. No library is installed for CS3: the
    dependencies used are `numpy` and the Python standard library, both
    already required by this repository. Pinocchio is NOT used.

CONSERVATIVE GEOMETRIC APPROXIMATION
    The UR5e arm links carry STL *mesh* collision geometry. CS3 does not
    perform mesh-mesh distance queries. Instead each link's geometry is
    enclosed in a single capsule (a line segment plus a radius):

      * the capsule axis is the dominant principal axis (SVD) of the link's
        own geometry vertices, expressed in the link frame after applying
        each `<collision>`/`<visual>` element's origin;
      * the segment endpoints are the extreme projections of those vertices
        onto that axis;
      * the radius is the maximum perpendicular distance of any vertex from
        that axis.

    A capsule is convex, so containing every vertex means containing the
    convex hull of the mesh and therefore the mesh itself. The enclosure is
    checked explicitly in `fit_capsule` and again in the offline tests: the
    capsule is an OVER-approximation of the link, never an under-approximation,
    so a clearance computed against it is a lower bound on the true clearance.

    LIMITATIONS, stated rather than hidden:
      * A single capsule per link is loose where a link is not slender. For
        `shoulder_link` the capsule radius (0.1160 m) exceeds the mesh's own
        bounding-sphere radius minus nothing useful; for `upper_arm_link` and
        `forearm_link`, which are slender, the capsule is tight. Looseness
        costs false rejections, never missed detections.
      * The capsule ignores concavity entirely. A zone that reaches into a
        link's concave pocket is reported as a violation although the real
        geometry would clear it.
      * The parallel-jaw gripper links `gripper_base_link`, `jaw_fixed_link`
        and `jaw_moving_link` carry NO `<collision>` geometry in this model,
        only `<visual>`. CS3 falls back to the visual geometry for those
        links -- see `GEOMETRY_SOURCE_FALLBACK` -- so that the jaws are
        represented instead of invisible. This is a filter-local reading of
        the existing model; it does not add, change or claim collision
        geometry anywhere in production.
      * `gripper_jaw_joint` is prismatic and is not commanded by the arm
        trajectory. Rather than assume an aperture, the moving jaw and its
        pad are enclosed over the joint's FULL declared travel
        (0.0 .. 0.085 m), so the enclosure is valid at any aperture.
      * Self-collision, the table, the object and any other scene body are
        OUT OF SCOPE. CS3 answers one question: does the robot enter the
        declared virtual box.
"""

from __future__ import annotations

import math
import pathlib
import struct
import subprocess
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np

import cs03_common as C

# --------------------------------------------------------------------------
# The robot model CS3 reads, and the exact arguments it is generated with.
# These mirror the CS0.3/CS12R campaign launch
# (ur5e_robotiq_sim_control.launch.py gripper_model:=parallel_jaw
#  enable_camera:=false), so the filter reasons about the same robot the
# simulator spawns.
# --------------------------------------------------------------------------

XACRO_PATH = C.REPO / "ur5e_robotiq_description/urdf/ur5e_robotiq.urdf.xacro"
XACRO_ARGS = ("gripper_model:=parallel_jaw", "enable_camera:=false")

#: The frame the keep-out box is expressed in. Not negotiable at runtime:
#: every published decision states this frame explicitly.
BASE_FRAME = "base_link"

#: Links whose geometry CS3 encloses. Order is the kinematic order.
MODELLED_LINKS = (
    "base_link_inertia",
    "shoulder_link",
    "upper_arm_link",
    "forearm_link",
    "wrist_1_link",
    "wrist_2_link",
    "wrist_3_link",
    "ur_to_robotiq_link",
    "gripper_base_link",
    "jaw_fixed_link",
    "pad_fixed_link",
    "jaw_moving_link",
    "pad_moving_link",
)

#: Links with no <collision> geometry in the parallel-jaw model, for which
#: CS3 reads <visual> geometry instead so the gripper is not invisible.
GEOMETRY_SOURCE_FALLBACK = ("gripper_base_link", "jaw_fixed_link",
                            "jaw_moving_link")

#: Prismatic joint not driven by the arm trajectory. Its child subtree is
#: enclosed over the whole declared travel instead of at an assumed value.
SWEPT_PRISMATIC_JOINT = "gripper_jaw_joint"

#: Package share roots are resolved from AMENT_PREFIX_PATH, never hardcoded.
_PACKAGE_URI = "package://"


# --------------------------------------------------------------------------
# URDF loading
# --------------------------------------------------------------------------

def generate_urdf(env: dict | None = None) -> str:
    """Expand the project's xacro with the campaign's arguments."""
    env = env or C.ros_env()
    out = subprocess.run(["xacro", str(XACRO_PATH), *XACRO_ARGS],
                         env=env, capture_output=True, text=True, timeout=300)
    if out.returncode != 0:
        raise RuntimeError(f"xacro failed: {out.stderr.strip()[:2000]}")
    return out.stdout


def _share_dirs(env: dict) -> list[pathlib.Path]:
    prefixes = env.get("AMENT_PREFIX_PATH", "").split(":")
    return [pathlib.Path(p) / "share" for p in prefixes if p]


def resolve_package_uri(uri: str, env: dict) -> pathlib.Path:
    if not uri.startswith(_PACKAGE_URI):
        raise ValueError(f"not a package:// URI: {uri!r}")
    pkg, _, rest = uri[len(_PACKAGE_URI):].partition("/")
    for share in _share_dirs(env):
        candidate = share / pkg / rest
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f"cannot resolve {uri!r} on AMENT_PREFIX_PATH")


# --------------------------------------------------------------------------
# Rigid transforms
# --------------------------------------------------------------------------

def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw, i.e. Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def homogeneous(rotation: np.ndarray, translation) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rotation
    T[:3, 3] = np.asarray(translation, float)
    return T


def axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation about a unit axis."""
    k = np.asarray(axis, float)
    norm = float(np.linalg.norm(k))
    if not math.isfinite(norm) or norm <= 0.0:
        raise ValueError("joint axis must be finite and non-zero")
    k = k / norm
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + math.sin(angle) * K + (1.0 - math.cos(angle)) * (K @ K)


# --------------------------------------------------------------------------
# Capsules
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class Capsule:
    """A conservative enclosure: every enclosed point is within `radius` of
    the segment `a`--`b`. All coordinates are in the owning link's frame."""

    link: str
    a: tuple[float, float, float]
    b: tuple[float, float, float]
    radius: float
    source: str                 # "collision" or "visual"
    vertex_count: int
    max_enclosure_error_m: float

    def endpoints(self) -> tuple[np.ndarray, np.ndarray]:
        return np.asarray(self.a, float), np.asarray(self.b, float)

    def length_m(self) -> float:
        a, b = self.endpoints()
        return float(np.linalg.norm(b - a))


def fit_capsule(link: str, vertices: np.ndarray, source: str) -> Capsule:
    """Smallest-radius capsule about the vertices' dominant principal axis.

    Deterministic: the axis sign is fixed by making its largest-magnitude
    component positive, so repeated fits on identical input are identical.
    The enclosure is verified before the capsule is returned.
    """
    V = np.asarray(vertices, float)
    if V.ndim != 2 or V.shape[1] != 3 or len(V) == 0:
        raise ValueError(f"{link}: need a non-empty (n,3) vertex array")
    if not np.isfinite(V).all():
        raise ValueError(f"{link}: non-finite vertex in the robot model")
    centre = V.mean(axis=0)
    X = V - centre
    if len(V) == 1 or not np.any(np.abs(X) > 0):
        axis = np.array([0.0, 0.0, 1.0])
    else:
        _, _, vt = np.linalg.svd(X, full_matrices=False)
        axis = vt[0]
        lead = int(np.argmax(np.abs(axis)))
        if axis[lead] < 0.0:
            axis = -axis
    t = X @ axis
    a = centre + axis * float(t.min())
    b = centre + axis * float(t.max())
    radius = float(np.max(np.linalg.norm(X - np.outer(t, axis), axis=1)))
    error = float(np.max(point_segment_distance(V, a, b)) - radius)
    if error > 1e-9:
        raise RuntimeError(f"{link}: capsule fit does not enclose its geometry "
                           f"(worst excess {error:.3e} m)")
    return Capsule(link=link, a=tuple(a), b=tuple(b), radius=radius,
                   source=source, vertex_count=int(len(V)),
                   max_enclosure_error_m=error)


def extend_capsule(capsule: Capsule, offset: np.ndarray) -> Capsule:
    """Sweep a capsule along `offset` and enclose the whole sweep.

    Used for the un-commanded prismatic jaw: the swept volume of a capsule
    translated by `offset` is contained in the capsule whose segment is the
    convex hull of both segments' endpoints extended along the dominant
    direction, so it is refitted from the eight extreme points.
    """
    a, b = capsule.endpoints()
    points = np.vstack([a, b, a + offset, b + offset])
    fitted = fit_capsule(capsule.link, points, capsule.source)
    # The refitted segment's radius accounts only for the endpoint spread;
    # the original radius must be added back to keep the enclosure valid.
    return Capsule(link=capsule.link, a=fitted.a, b=fitted.b,
                   radius=fitted.radius + capsule.radius, source=capsule.source,
                   vertex_count=capsule.vertex_count,
                   max_enclosure_error_m=capsule.max_enclosure_error_m)


# --------------------------------------------------------------------------
# Mesh and primitive vertex extraction
# --------------------------------------------------------------------------

def read_stl_vertices(path: pathlib.Path) -> np.ndarray:
    """Read triangle vertices from a binary or ASCII STL. Pure stdlib."""
    blob = path.read_bytes()
    if blob[:5].lower() == b"solid" and b"facet" in blob[:4096]:
        rows = []
        for line in blob.decode("ascii", "replace").splitlines():
            parts = line.split()
            if parts and parts[0] == "vertex" and len(parts) >= 4:
                rows.append([float(x) for x in parts[1:4]])
        if not rows:
            raise ValueError(f"{path}: ASCII STL contained no vertices")
        return np.asarray(rows, float)
    if len(blob) < 84:
        raise ValueError(f"{path}: truncated STL")
    count = struct.unpack("<I", blob[80:84])[0]
    if len(blob) < 84 + 50 * count:
        raise ValueError(f"{path}: STL declares {count} triangles but is short")
    out = np.empty((count, 3, 3), float)
    for i in range(count):
        base = 84 + 50 * i
        out[i] = np.frombuffer(blob, "<f4", 9, base + 12).reshape(3, 3)
    return out.reshape(-1, 3)


def _primitive_vertices(geometry: ET.Element, env: dict) -> np.ndarray | None:
    """Extreme points of a URDF geometry element, in the element's own frame.

    For a box the eight corners are exact. For a cylinder the rim is sampled
    at CYLINDER_FACETS points and the radius is inflated by the sagitta of
    one facet, so the sampled polygon still ENCLOSES the true circle. For a
    sphere the eight corners of its bounding cube are used, which encloses it.
    """
    child = next(iter(geometry), None)
    if child is None:
        return None
    if child.tag == "box":
        h = np.asarray([float(x) for x in child.get("size").split()], float) / 2.0
        return np.asarray([[sx, sy, sz] for sx in (-h[0], h[0])
                           for sy in (-h[1], h[1]) for sz in (-h[2], h[2])], float)
    if child.tag == "sphere":
        r = float(child.get("radius"))
        return np.asarray([[sx * r, sy * r, sz * r] for sx in (-1, 1)
                           for sy in (-1, 1) for sz in (-1, 1)], float)
    if child.tag == "cylinder":
        r = float(child.get("radius"))
        half = float(child.get("length")) / 2.0
        facets = CYLINDER_FACETS
        inflated = r / math.cos(math.pi / facets)   # circumscribed polygon
        angles = [2.0 * math.pi * i / facets for i in range(facets)]
        return np.asarray([[inflated * math.cos(t), inflated * math.sin(t), z]
                           for t in angles for z in (-half, half)], float)
    if child.tag == "mesh":
        vertices = read_stl_vertices(resolve_package_uri(child.get("filename"), env))
        scale = child.get("scale")
        if scale:
            vertices = vertices * np.asarray([float(x) for x in scale.split()], float)
        return vertices
    return None


CYLINDER_FACETS = 32


def _element_origin(element: ET.Element) -> np.ndarray:
    origin = element.find("origin")
    xyz = (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0")
    rpy = (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0")
    return homogeneous(rpy_matrix(*[float(v) for v in rpy.split()]),
                       [float(v) for v in xyz.split()])


def link_vertices(link: ET.Element, env: dict,
                  allow_visual_fallback: bool) -> tuple[np.ndarray, str]:
    """Vertices of a link's geometry in the LINK frame, with their source."""
    for source in (("collision", "visual") if allow_visual_fallback
                   else ("collision",)):
        collected = []
        for element in link.findall(source):
            geometry = element.find("geometry")
            if geometry is None:
                continue
            vertices = _primitive_vertices(geometry, env)
            if vertices is None:
                continue
            T = _element_origin(element)
            collected.append(vertices @ T[:3, :3].T + T[:3, 3])
        if collected:
            return np.vstack(collected), source
    raise RuntimeError(f"{link.get('name')}: no usable geometry")


# --------------------------------------------------------------------------
# Kinematics
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class Joint:
    name: str
    kind: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray | None
    lower: float | None
    upper: float | None


class RobotModel:
    """URDF forward kinematics for the arm, plus the CS3 capsule enclosures.

    FK is the plain URDF composition: for each joint, parent-to-child is the
    joint `origin` followed by the joint's own motion about its `axis`. No
    DH parameters are assumed and no kinematics file is re-derived.
    """

    def __init__(self, urdf_xml: str, env: dict | None = None):
        self.env = env or C.ros_env()
        self.root = ET.fromstring(urdf_xml)
        self.links = {link.get("name"): link for link in self.root.findall("link")}
        self.joints: dict[str, Joint] = {}
        self.children: dict[str, list[str]] = {}
        for element in self.root.findall("joint"):
            axis_element = element.find("axis")
            limit = element.find("limit")
            joint = Joint(
                name=element.get("name"), kind=element.get("type"),
                parent=element.find("parent").get("link"),
                child=element.find("child").get("link"),
                origin=_element_origin(element),
                axis=(np.asarray([float(v) for v in axis_element.get("xyz").split()],
                                 float) if axis_element is not None else None),
                lower=(float(limit.get("lower")) if limit is not None
                       and limit.get("lower") is not None else None),
                upper=(float(limit.get("upper")) if limit is not None
                       and limit.get("upper") is not None else None))
            self.joints[joint.name] = joint
            self.children.setdefault(joint.parent, []).append(joint.name)
        missing = [j for j in C.ARM_JOINTS if j not in self.joints]
        if missing:
            raise RuntimeError(f"robot model lacks arm joints {missing}")
        if BASE_FRAME not in self.links:
            raise RuntimeError(f"robot model lacks the CS3 base frame {BASE_FRAME}")
        # These terms depend only on the URDF axis, not on a sampled joint
        # configuration. Reuse the exact Rodrigues operands for every FK call.
        self._rotation_terms = {}
        for joint in self.joints.values():
            if joint.kind in ("revolute", "continuous") and joint.axis is not None:
                axis = np.asarray(joint.axis, float)
                norm = float(np.linalg.norm(axis))
                if not math.isfinite(norm) or norm <= 0.0:
                    raise ValueError("joint axis must be finite and non-zero")
                k = axis / norm
                K = np.array([[0.0, -k[2], k[1]],
                              [k[2], 0.0, -k[0]],
                              [-k[1], k[0], 0.0]])
                self._rotation_terms[joint.name] = (K, K @ K)
        self.capsules = self._build_capsules()
        self._capsule_endpoints = {name: capsule.endpoints()
                                   for name, capsule in self.capsules.items()}
        self.joint_reach_bound_m = self._joint_reach_bounds()

    # -- enclosures ------------------------------------------------------

    def _build_capsules(self) -> dict[str, Capsule]:
        out: dict[str, Capsule] = {}
        swept = self.joints[SWEPT_PRISMATIC_JOINT]
        travel = abs((swept.upper or 0.0) - (swept.lower or 0.0))
        swept_subtree = self._subtree_links(swept.child)
        for name in MODELLED_LINKS:
            if name not in self.links:
                raise RuntimeError(f"robot model lacks modelled link {name}")
            vertices, source = link_vertices(
                self.links[name], self.env,
                allow_visual_fallback=name in GEOMETRY_SOURCE_FALLBACK)
            capsule = fit_capsule(name, vertices, source)
            if name in swept_subtree and travel > 0.0:
                axis = swept.axis / float(np.linalg.norm(swept.axis))
                capsule = extend_capsule(capsule, axis * travel)
            out[name] = capsule
        return out

    def _subtree_links(self, root_link: str) -> set[str]:
        found, stack = {root_link}, [root_link]
        while stack:
            for joint_name in self.children.get(stack.pop(), []):
                child = self.joints[joint_name].child
                if child not in found:
                    found.add(child)
                    stack.append(child)
        return found

    # -- forward kinematics ----------------------------------------------

    def _joint_value(self, joint: Joint, q: dict[str, float]) -> float:
        if joint.kind in ("revolute", "continuous", "prismatic"):
            return float(q.get(joint.name, 0.0))
        return 0.0

    def _joint_transform(self, joint: Joint, value: float) -> np.ndarray:
        if joint.kind == "fixed":
            return joint.origin
        if joint.axis is None:
            raise RuntimeError(f"{joint.name}: {joint.kind} joint without an axis")
        if joint.kind in ("revolute", "continuous"):
            K, K2 = self._rotation_terms[joint.name]
            rotation = np.eye(3) + math.sin(value) * K + (1.0 - math.cos(value)) * K2
            motion = homogeneous(rotation, [0.0, 0.0, 0.0])
        elif joint.kind == "prismatic":
            unit = joint.axis / float(np.linalg.norm(joint.axis))
            motion = homogeneous(np.eye(3), unit * value)
        else:
            raise RuntimeError(f"{joint.name}: unsupported joint type {joint.kind}")
        return joint.origin @ motion

    def link_transforms(self, arm_q) -> dict[str, np.ndarray]:
        """Link poses in the CS3 base frame for a six-value arm configuration.

        The swept prismatic jaw is held at zero here because its subtree's
        enclosure already covers the whole travel (see `extend_capsule`).
        """
        values = np.asarray(arm_q, float)
        if values.shape != (len(C.ARM_JOINTS),) or not np.isfinite(values).all():
            raise ValueError("arm configuration must be six finite joint values")
        q = dict(zip(C.ARM_JOINTS, (float(v) for v in values)))
        out = {BASE_FRAME: np.eye(4)}
        stack = [BASE_FRAME]
        while stack:
            parent = stack.pop()
            for joint_name in self.children.get(parent, []):
                joint = self.joints[joint_name]
                T = out[parent] @ self._joint_transform(joint, self._joint_value(joint, q))
                out[joint.child] = T
                stack.append(joint.child)
        return out

    def capsules_in_base(self, arm_q) -> list[tuple[str, np.ndarray, np.ndarray, float]]:
        """(link, segment start, segment end, radius) in the base frame."""
        transforms = self.link_transforms(arm_q)
        placed = []
        for name in MODELLED_LINKS:
            capsule = self.capsules[name]
            T = transforms[name]
            a, b = self._capsule_endpoints[name]
            placed.append((name, T[:3, :3] @ a + T[:3, 3],
                           T[:3, :3] @ b + T[:3, 3], capsule.radius))
        return placed

    # -- inter-sample motion bound ---------------------------------------

    def _path_translation_sum(self, from_link: str, to_link: str) -> float | None:
        """Sum of |joint origin translation| along the unique URDF tree path."""
        total, link = 0.0, to_link
        for _ in range(len(self.joints) + 1):
            if link == from_link:
                return total
            parent_joint = next((j for j in self.joints.values()
                                 if j.child == link), None)
            if parent_joint is None:
                return None
            total += float(np.linalg.norm(parent_joint.origin[:3, 3]))
            link = parent_joint.parent
        return None

    def _joint_reach_bounds(self) -> dict[str, float]:
        """Per-arm-joint radius bound R_j for the Lipschitz motion bound.

        R_j bounds the distance from joint j's axis to ANY point of ANY
        enclosure distal to j, in EVERY configuration. Every transform distal
        to j is a rotation composed with a fixed translation, so by the
        triangle inequality the distance from j's child-frame origin to any
        enclosed point can never exceed the sum of the joint-origin
        translations along the tree path to that link, plus that link's
        largest capsule endpoint offset and its radius. R_j is the maximum of
        that quantity over the modelled distal links. Distance to the joint
        ORIGIN bounds distance to the joint AXIS, so the bound is conservative
        again. It is configuration independent by construction, so it is a
        valid Lipschitz constant and never has to be re-measured per sample;
        the offline tests check it empirically against sampled motion.
        """
        bounds: dict[str, float] = {}
        for joint_name in C.ARM_JOINTS:
            child_link = self.joints[joint_name].child
            distal = self._subtree_links(child_link)
            worst = 0.0
            for link_name in MODELLED_LINKS:
                if link_name not in distal:
                    continue
                path = self._path_translation_sum(child_link, link_name)
                if path is None:
                    raise RuntimeError(f"no tree path {child_link} -> {link_name}")
                capsule = self.capsules[link_name]
                a, b = capsule.endpoints()
                worst = max(worst, path + capsule.radius
                            + max(float(np.linalg.norm(a)), float(np.linalg.norm(b))))
            bounds[joint_name] = worst
        return bounds

    def motion_bound_m(self, q_from, q_to) -> float:
        """Upper bound on how far ANY enclosed point moves BETWEEN two given
        configurations: sum_j R_j * |dq_j|. Rotating about joint j moves a
        point at radius r <= R_j by at most R_j|dq_j|, and the composition of
        the per-joint motions can do no better than their sum.

        SCOPE. This is a bound on the displacement between the two
        configurations handed to it. It is NOT by itself a bound on a
        trajectory's excursion over a sampling interval: a joint whose
        interpolant reverses inside the interval returns to a nearby value, so
        the net displacement under-states how far it actually went. Interval
        bounding therefore goes through `cs3_filter.interval_motion_bound`,
        which adds the cubic Hermite derivative term. Do not substitute this
        function for that one.
        """
        a = np.asarray(q_from, float)
        b = np.asarray(q_to, float)
        if a.shape != b.shape or a.shape != (len(C.ARM_JOINTS),):
            raise ValueError("motion bound needs two six-value configurations")
        if not (np.isfinite(a).all() and np.isfinite(b).all()):
            raise ValueError("motion bound needs finite configurations")
        return float(sum(self.joint_reach_bound_m[j] * abs(b[i] - a[i])
                         for i, j in enumerate(C.ARM_JOINTS)))

    # -- record -----------------------------------------------------------

    def describe(self) -> dict:
        return dict(
            base_frame=BASE_FRAME,
            xacro=str(XACRO_PATH.relative_to(C.REPO)), xacro_args=list(XACRO_ARGS),
            swept_prismatic_joint=SWEPT_PRISMATIC_JOINT,
            swept_travel_m=abs((self.joints[SWEPT_PRISMATIC_JOINT].upper or 0.0)
                               - (self.joints[SWEPT_PRISMATIC_JOINT].lower or 0.0)),
            visual_geometry_fallback_links=list(GEOMETRY_SOURCE_FALLBACK),
            joint_reach_bound_m={k: round(v, 9)
                                 for k, v in self.joint_reach_bound_m.items()},
            capsules=[dict(link=c.link, a=[round(v, 9) for v in c.a],
                           b=[round(v, 9) for v in c.b], radius_m=round(c.radius, 9),
                           length_m=round(c.length_m(), 9), source=c.source,
                           vertex_count=c.vertex_count)
                      for c in (self.capsules[n] for n in MODELLED_LINKS)])


_MODEL_CACHE: RobotModel | None = None


def load_model(env: dict | None = None, *, reuse: bool = True) -> RobotModel:
    global _MODEL_CACHE
    if reuse and _MODEL_CACHE is not None:
        return _MODEL_CACHE
    model = RobotModel(generate_urdf(env), env)
    if reuse:
        _MODEL_CACHE = model
    return model


# --------------------------------------------------------------------------
# Keep-out zone
# --------------------------------------------------------------------------

@dataclass(frozen=True)
class KeepOutZone:
    """One axis-aligned box in the robot base frame."""

    name: str
    lower: tuple[float, float, float]
    upper: tuple[float, float, float]
    frame: str = BASE_FRAME

    def __post_init__(self) -> None:
        lo, hi = np.asarray(self.lower, float), np.asarray(self.upper, float)
        if lo.shape != (3,) or hi.shape != (3,):
            raise ValueError("zone bounds must be three values each")
        if not (np.isfinite(lo).all() and np.isfinite(hi).all()):
            raise ValueError("zone bounds must be finite")
        if not np.all(hi > lo):
            raise ValueError("zone upper bound must exceed its lower bound")
        if self.frame != BASE_FRAME:
            raise ValueError(f"CS3 evaluates zones in {BASE_FRAME} only")

    def bounds(self) -> tuple[np.ndarray, np.ndarray]:
        return np.asarray(self.lower, float), np.asarray(self.upper, float)

    def as_dict(self) -> dict:
        return dict(name=self.name, frame=self.frame,
                    lower=list(self.lower), upper=list(self.upper),
                    size=[u - l for l, u in zip(self.lower, self.upper)],
                    centre=[(u + l) / 2.0 for l, u in zip(self.lower, self.upper)])


def point_segment_distance(points: np.ndarray, a, b) -> np.ndarray:
    """Distance from each point to the segment a--b."""
    P = np.atleast_2d(np.asarray(points, float))
    A, B = np.asarray(a, float), np.asarray(b, float)
    d = B - A
    length2 = float(d @ d)
    if length2 <= 0.0:
        return np.linalg.norm(P - A, axis=1)
    u = np.clip((P - A) @ d / length2, 0.0, 1.0)
    return np.linalg.norm(P - (A + np.outer(u, d)), axis=1)


def point_box_distance(points: np.ndarray, lower, hi) -> np.ndarray:
    """Exact distance from each point to the box (0 inside). Convex in the
    point, which is what makes the segment minimisation below exact."""
    P = np.atleast_2d(np.asarray(points, float))
    lo, up = np.asarray(lower, float), np.asarray(hi, float)
    outside = np.maximum(np.maximum(lo - P, P - up), 0.0)
    return np.linalg.norm(outside, axis=1)


def point_box_depth(points: np.ndarray, lower, hi) -> np.ndarray:
    """Depth strictly inside the box: distance to the nearest face, else 0."""
    P = np.atleast_2d(np.asarray(points, float))
    lo, up = np.asarray(lower, float), np.asarray(hi, float)
    inside = np.minimum(P - lo, up - P)
    depth = np.min(inside, axis=1)
    return np.where(np.all(inside > 0.0, axis=1), depth, 0.0)


def _point_box_distance_scalar(px: float, py: float, pz: float,
                               lo: tuple, up: tuple) -> float:
    ex = lo[0] - px if px < lo[0] else (px - up[0] if px > up[0] else 0.0)
    ey = lo[1] - py if py < lo[1] else (py - up[1] if py > up[1] else 0.0)
    ez = lo[2] - pz if pz < lo[2] else (pz - up[2] if pz > up[2] else 0.0)
    return math.sqrt(ex * ex + ey * ey + ez * ez)


def _segment_box_distance_core(a, b, lower, hi):
    """EXACT minimum distance from the segment a--b to the box, and where.

    Write p(t) = a + t(b-a) for t in [0,1]. The squared distance to the box is
        f(t) = sum_k g_k(t)^2,   g_k(t) = max(lo_k - p_k(t), p_k(t) - hi_k, 0)
    Each g_k is piecewise linear in t with at most two breakpoints (where the
    segment crosses that axis's lower or upper face plane), so f is a convex
    piecewise QUADRATIC with at most six interior breakpoints. On each
    sub-interval between consecutive breakpoints the active face set is fixed,
    so f is a single quadratic whose minimiser follows in closed form. Taking
    the best over the sub-intervals is therefore exact -- no tolerance, no
    iteration count, and bit-reproducible for identical input.
    """
    A, B = np.asarray(a, float), np.asarray(b, float)
    ax, ay, az = float(A[0]), float(A[1]), float(A[2])
    bx, by, bz = float(B[0]), float(B[1]), float(B[2])
    if not (math.isfinite(ax) and math.isfinite(ay) and math.isfinite(az) and
            math.isfinite(bx) and math.isfinite(by) and math.isfinite(bz)):
        raise ValueError("segment endpoints must be finite")
    dx, dy, dz = bx - ax, by - ay, bz - az
    lo = (float(lower[0]), float(lower[1]), float(lower[2]))
    up = (float(hi[0]), float(hi[1]), float(hi[2]))
    axes = ((ax, dx, lo[0], up[0]), (ay, dy, lo[1], up[1]), (az, dz, lo[2], up[2]))
    knots = [0.0, 1.0]
    for origin, delta, low, high in axes:
        if delta != 0.0:
            for plane in (low, high):
                t = (plane - origin) / delta
                if 0.0 < t < 1.0:
                    knots.append(t)
    knots.sort()
    best_value, best_t = math.inf, 0.0
    for index in range(len(knots) - 1):
        left, right = knots[index], knots[index + 1]
        mid = 0.5 * (left + right)
        quad = lin = 0.0
        for origin, delta, low, high in axes:
            value = origin + mid * delta
            if value < low:
                c, s = low - origin, -delta
            elif value > high:
                c, s = origin - high, delta
            else:
                continue
            quad += s * s
            lin += c * s
        stationary = left if quad <= 0.0 else min(max(-lin / quad, left), right)
        for candidate in (left, right, stationary):
            got = _point_box_distance_scalar(ax + candidate * dx,
                                             ay + candidate * dy,
                                             az + candidate * dz, lo, up)
            if got < best_value:
                best_value, best_t = got, candidate
    return best_value, best_t, A, B


def segment_box_distance(a, b, lower, hi) -> tuple[float, np.ndarray]:
    """Exact distance and witness, preserving the public scalar API."""
    distance, t, A, B = _segment_box_distance_core(a, b, lower, hi)
    return distance, A + t * (B - A)


_DEPTH_SAMPLES = 65


def segment_box_depth(a, b, lower, hi) -> float:
    """Sampled maximum depth of the segment inside the box.

    Reporting only, never a safety decision: the depth function is concave
    inside the box, so it is sampled on a fixed grid instead of minimised.
    Declared as a sampled estimate in the contract.
    """
    A, B = np.asarray(a, float), np.asarray(b, float)
    u = np.linspace(0.0, 1.0, _DEPTH_SAMPLES).reshape(-1, 1)
    return float(np.max(point_box_depth(A + u * (B - A), lower, hi)))


@dataclass(frozen=True)
class ConfigurationClearance:
    """Worst-case clearance of one configuration against one zone."""

    clearance_m: float          # min over links of (distance - radius)
    link: str
    witness: tuple[float, float, float]
    penetration_depth_m: float  # sampled, reporting only
    per_link_m: dict

    def as_dict(self) -> dict:
        return dict(clearance_m=self.clearance_m, limiting_link=self.link,
                    witness_base_frame=list(self.witness),
                    sampled_penetration_depth_m=self.penetration_depth_m,
                    per_link_clearance_m=self.per_link_m)


def configuration_clearance(model: RobotModel, arm_q,
                            zone: KeepOutZone) -> ConfigurationClearance:
    """Signed clearance of the whole modelled robot at one configuration.

    Positive means every enclosure is outside the zone by that margin.
    Zero or negative means an enclosure touches or enters the zone.
    """
    lo, hi = zone.lower, zone.upper
    worst = math.inf
    worst_link = ""
    worst_segment = None
    depth = 0.0
    per_link: dict[str, float] = {}
    for link, a, b, radius in model.capsules_in_base(arm_q):
        distance, t, A, B = _segment_box_distance_core(a, b, lo, hi)
        clearance = distance - radius
        per_link[link] = clearance
        if clearance < worst:
            worst, worst_link, worst_segment = clearance, link, (A, B, t)
        if clearance < 0.0:
            depth = max(depth, radius - distance,
                        segment_box_depth(a, b, lo, hi) + radius)
    A, B, t = worst_segment
    worst_point = A + t * (B - A)
    return ConfigurationClearance(clearance_m=float(worst), link=worst_link,
                                  witness=tuple(float(v) for v in worst_point),
                                  penetration_depth_m=float(depth),
                                  per_link_m={k: float(v) for k, v in per_link.items()})
