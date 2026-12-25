"""URDF parsing, slow linear interpolation, PD control, and 3D marker math."""

from __future__ import annotations

from dataclasses import dataclass
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml

HARD_MAX_VEL_RAD_S = 1.0  # Safety ceiling so interpolation can never be too fast.
DEFAULT_MAX_VEL_RAD_S = 0.25


@dataclass(frozen=True)
class JointSpec:
    name: str
    parent: str
    child: str
    origin_xyz: tuple[float, float, float]
    origin_rpy: tuple[float, float, float]
    axis: tuple[float, float, float]
    lower: float
    upper: float
    urdf_effort: float
    yaml_max_effort: float = 0.0
    can_port: int = 0
    motor_id: int = 0
    direction: float = 1.0
    zero_rad: float = 0.0
    ratio: float = 1.0
    group: str = "other"


def classify_group(name: str) -> str:
    if name.startswith("waist"):
        return "waist"
    if name.startswith("r_leg") or name.startswith("r_knee") or name.startswith("r_ankle"):
        return "right_leg"
    if name.startswith("l_leg") or name.startswith("l_knee") or name.startswith("l_ankle"):
        return "left_leg"
    if name.startswith("l_arm") or name.startswith("l_elbow"):
        return "left_arm"
    if name.startswith("r_arm") or name.startswith("r_elbow"):
        return "right_arm"
    return "other"


def _parse_vec3(text: str | None, default: tuple[float, float, float]) -> tuple[float, float, float]:
    if not text:
        return default
    parts = [float(x) for x in text.split()]
    if len(parts) != 3:
        raise ValueError(f"Expected 3 floats, got: {text!r}")
    return (parts[0], parts[1], parts[2])


def load_joint_specs(urdf_path: Path, config_yaml_path: Path | None = None) -> list[JointSpec]:
    """Load 21 revolute joints from URDF, ordered by minione.yaml when provided."""
    root = ET.parse(urdf_path).getroot()
    urdf_joints: dict[str, dict] = {}
    for elem in root.findall("joint"):
        if elem.attrib.get("type") != "revolute":
            continue
        name = elem.attrib["name"]
        parent = elem.find("parent").attrib["link"]
        child = elem.find("child").attrib["link"]
        origin_el = elem.find("origin")
        axis_el = elem.find("axis")
        limit_el = elem.find("limit")
        axis_raw = np.array(_parse_vec3(axis_el.attrib.get("xyz") if axis_el is not None else None, (1.0, 0.0, 0.0)))
        norm = float(np.linalg.norm(axis_raw))
        if norm < 1e-9:
            raise ValueError(f"Joint {name} has zero axis")
        axis = tuple(float(v) for v in (axis_raw / norm))
        lower = float(limit_el.attrib.get("lower", "-3.1416")) if limit_el is not None else -math.pi
        upper = float(limit_el.attrib.get("upper", "3.1416")) if limit_el is not None else math.pi
        effort = float(limit_el.attrib.get("effort", "10.0")) if limit_el is not None else 10.0
        urdf_joints[name] = dict(
            name=name,
            parent=parent,
            child=child,
            origin_xyz=_parse_vec3(origin_el.attrib.get("xyz") if origin_el is not None else None, (0.0, 0.0, 0.0)),
            origin_rpy=_parse_vec3(origin_el.attrib.get("rpy") if origin_el is not None else None, (0.0, 0.0, 0.0)),
            axis=axis,
            lower=lower,
            upper=upper,
            urdf_effort=effort,
            group=classify_group(name),
        )

    ordered_names: list[str]
    yaml_meta: dict[str, dict] = {}
    if config_yaml_path and config_yaml_path.is_file():
        cfg = yaml.safe_load(config_yaml_path.read_text(encoding="utf-8")) or {}
        joints_cfg = cfg.get("joints") or {}
        ordered_names = [n for n in joints_cfg.keys() if n in urdf_joints]
        for n, item in joints_cfg.items():
            if isinstance(item, dict):
                yaml_meta[n] = item
        for n in urdf_joints:
            if n not in ordered_names:
                ordered_names.append(n)
    else:
        ordered_names = list(urdf_joints.keys())

    specs: list[JointSpec] = []
    for name in ordered_names:
        info = urdf_joints[name]
        meta = yaml_meta.get(name, {})
        ratio = float(meta.get("ratio", 1.0))
        if ratio <= 0.0:
            ratio = 1.0
        direction = -1.0 if float(meta.get("direction", 1.0)) < 0 else 1.0
        specs.append(
            JointSpec(
                yaml_max_effort=float(meta.get("max_effort_nm", 0.0)),
                can_port=int(meta.get("can", 0)),
                motor_id=int(meta.get("id", 0)),
                direction=direction,
                zero_rad=float(meta.get("zero_rad", 0.0)),
                ratio=ratio,
                **info,
            )
        )
    return specs


def save_zero_offsets_to_yaml(config_path: Path, zero_offsets: dict[str, float]) -> None:
    """Atomically persist per-joint zero_rad (motor_zero -> robot_joint_zero offset) into YAML."""
    if not config_path.is_file():
        raise FileNotFoundError(f"Config YAML not found: {config_path}")
    cfg = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    joints_cfg = cfg.get("joints")
    if not isinstance(joints_cfg, dict):
        raise ValueError(f"Invalid YAML (missing joints map): {config_path}")
    for name, offset in zero_offsets.items():
        if name in joints_cfg and isinstance(joints_cfg[name], dict):
            joints_cfg[name]["zero_rad"] = round(float(offset), 6)
    tmp_path = config_path.with_suffix(config_path.suffix + ".tmp")
    tmp_path.write_text(yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")
    os.replace(tmp_path, config_path)


def quat_from_axis_angle(axis: tuple[float, float, float], angle: float) -> tuple[float, float, float, float]:
    """Return unit quaternion (x, y, z, w) for rotation around axis by angle (rad)."""
    half = 0.5 * angle
    s = math.sin(half)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(half))


def quat_from_x_to_axis(axis: tuple[float, float, float]) -> tuple[float, float, float, float]:
    """Return unit quaternion (x, y, z, w) rotating local +X (1,0,0) onto unit axis."""
    u = np.array(axis, dtype=float)
    u = u / np.linalg.norm(u)
    x_axis = np.array([1.0, 0.0, 0.0])
    dot = float(np.clip(np.dot(x_axis, u), -1.0, 1.0))
    if dot > 1.0 - 1e-7:
        return (0.0, 0.0, 0.0, 1.0)
    if dot < -1.0 + 1e-7:
        # 180-deg rotation around Z maps +X to -X.
        return (0.0, 0.0, 1.0, 0.0)
    cross = np.cross(x_axis, u)
    w = 1.0 + dot
    q = np.array([cross[0], cross[1], cross[2], w], dtype=float)
    q = q / np.linalg.norm(q)
    return (float(q[0]), float(q[1]), float(q[2]), float(q[3]))


def signed_angle_around_axis(
    q_xyzw: tuple[float, float, float, float],
    axis: tuple[float, float, float],
    reference_angle: float = 0.0,
) -> float:
    """Extract signed rotation angle (rad) around unit axis from quaternion (x,y,z,w), unwrapped near reference_angle."""
    qx, qy, qz, qw = q_xyzw
    ax, ay, az = axis
    proj = qx * ax + qy * ay + qz * az
    # Twist quaternion around axis: (proj*a, qw)
    angle = 2.0 * math.atan2(proj, qw)
    # Unwrap to nearest branch of reference_angle for smooth continuous dragging.
    delta = (angle - reference_angle + math.pi) % (2.0 * math.pi) - math.pi
    return reference_angle + delta


class LinearInterpolatorPD:
    """Rate-limited linear interpolator + PD joint controller."""

    def __init__(
        self,
        specs: list[JointSpec],
        max_vel: float = DEFAULT_MAX_VEL_RAD_S,
        kp: float = 15.0,
        kd: float = 1.0,
        max_effort: float | None = None,
        use_yaml_effort_cap: bool = False,
    ) -> None:
        self.specs = specs
        n = len(specs)
        self.lower = np.array([s.lower for s in specs], dtype=float)
        self.upper = np.array([s.upper for s in specs], dtype=float)
        self.urdf_effort = np.array([s.urdf_effort for s in specs], dtype=float)
        self.yaml_effort = np.array([s.yaml_max_effort for s in specs], dtype=float)
        self.use_yaml_effort_cap = use_yaml_effort_cap

        self.max_vel = float(np.clip(max_vel, 0.01, HARD_MAX_VEL_RAD_S))
        self.kp = np.full(n, max(0.0, float(kp)), dtype=float)
        self.kd = np.full(n, max(0.0, float(kd)), dtype=float)
        default_cap = self.urdf_effort if max_effort is None else np.minimum(self.urdf_effort, max(0.0, float(max_effort)))
        self.ui_max_effort = default_cap.copy()

        # Clamp zero pose to joint limits (some arm roll joints have [0, pi] or [-pi, 0]).
        zero = np.clip(np.zeros(n, dtype=float), self.lower, self.upper)
        self.q_goal = zero.copy()
        self.q_ref = zero.copy()
        self.dq_ref = np.zeros(n, dtype=float)
        self.last_tau = np.zeros(n, dtype=float)

    def effective_effort_limit(self) -> np.ndarray:
        cap = np.minimum(self.ui_max_effort, self.urdf_effort)
        if self.use_yaml_effort_cap:
            cap = np.minimum(cap, self.yaml_effort)
        return np.maximum(0.0, cap)

    def set_params(
        self,
        max_vel: float | None = None,
        kp: float | None = None,
        kd: float | None = None,
        max_effort: float | None = None,
    ) -> None:
        if max_vel is not None:
            v = float(max_vel)
            if math.isfinite(v):
                self.max_vel = float(np.clip(v, 0.01, HARD_MAX_VEL_RAD_S))
        if kp is not None:
            v = float(kp)
            if math.isfinite(v):
                self.kp[:] = max(0.0, v)
        if kd is not None:
            v = float(kd)
            if math.isfinite(v):
                self.kd[:] = max(0.0, v)
        if max_effort is not None:
            v = float(max_effort)
            if math.isfinite(v):
                self.ui_max_effort[:] = np.minimum(self.urdf_effort, max(0.0, v))

    def sync_to_actual(self, q_actual: np.ndarray) -> None:
        clamped = np.clip(np.asarray(q_actual, dtype=float), self.lower, self.upper)
        self.q_goal[:] = clamped
        self.q_ref[:] = clamped
        self.dq_ref[:] = 0.0

    def set_goal(self, index: int, value: float) -> float:
        if not math.isfinite(value):
            return float(self.q_goal[index])
        clamped = float(np.clip(value, self.lower[index], self.upper[index]))
        self.q_goal[index] = clamped
        return clamped

    def set_goals(self, values: dict[str, float]) -> None:
        name_to_idx = {s.name: i for i, s in enumerate(self.specs)}
        for name, val in values.items():
            if name in name_to_idx:
                self.set_goal(name_to_idx[name], float(val))

    def set_zero_goals(self) -> None:
        self.q_goal[:] = np.clip(np.zeros_like(self.q_goal), self.lower, self.upper)

    def step(self, q_actual: np.ndarray, dq_actual: np.ndarray, dt: float) -> np.ndarray:
        """Advance linear interpolation by dt and compute clamped PD joint torques."""
        dt = float(np.clip(dt, 1e-4, 0.1))
        max_step = self.max_vel * dt
        diff = self.q_goal - self.q_ref
        step_vec = np.clip(diff, -max_step, max_step)
        self.q_ref = np.clip(self.q_ref + step_vec, self.lower, self.upper)
        self.dq_ref = step_vec / dt

        tau_raw = self.kp * (self.q_ref - q_actual) + self.kd * (self.dq_ref - dq_actual)
        limits = self.effective_effort_limit()
        tau = np.clip(tau_raw, -limits, limits)
        self.last_tau = tau
        return tau


class SimPlant:
    """Lightweight 21-DOF damped rigid-joint dynamics plant for smooth PD simulation."""

    def __init__(self, specs: list[JointSpec], inertia: float = 0.04, damping: float = 0.18) -> None:
        self.lower = np.array([s.lower for s in specs], dtype=float)
        self.upper = np.array([s.upper for s in specs], dtype=float)
        self.q = np.clip(np.zeros(len(specs), dtype=float), self.lower, self.upper)
        self.dq = np.zeros(len(specs), dtype=float)
        self.effort = np.zeros(len(specs), dtype=float)
        self.inertia = inertia
        self.damping = damping

    def step(self, tau: np.ndarray, dt: float, substeps: int = 4) -> None:
        sub_dt = dt / max(1, substeps)
        self.effort = np.asarray(tau, dtype=float).copy()
        for _ in range(max(1, substeps)):
            ddq = (self.effort - self.damping * self.dq) / self.inertia
            self.dq += ddq * sub_dt
            self.q += self.dq * sub_dt
            below = self.q < self.lower
            above = self.q > self.upper
            if np.any(below):
                self.q[below] = self.lower[below]
                self.dq[below] = np.maximum(0.0, self.dq[below])
            if np.any(above):
                self.q[above] = self.upper[above]
                self.dq[above] = np.minimum(0.0, self.dq[above])
