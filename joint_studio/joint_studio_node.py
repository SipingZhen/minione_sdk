#!/usr/bin/env python3
"""Minione Joint Studio: URDF 3D drag + sliders + numeric input with slow linear-interpolation PD."""

from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time

from interactive_markers.interactive_marker_server import InteractiveMarkerServer
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, InteractiveMarkerFeedback, Marker
import yaml

from controller import (
    DEFAULT_MAX_VEL_RAD_S,
    HARD_MAX_VEL_RAD_S,
    LinearInterpolatorPD,
    SimPlant,
    load_joint_specs,
    quat_from_axis_angle,
    quat_from_x_to_axis,
    save_zero_offsets_to_yaml,
    signed_angle_around_axis,
)

GROUP_COLORS = {
    "waist": (0.95, 0.80, 0.15, 0.85),
    "right_leg": (0.92, 0.30, 0.30, 0.85),
    "left_leg": (0.25, 0.58, 0.96, 0.85),
    "left_arm": (0.22, 0.82, 0.50, 0.85),
    "right_arm": (0.96, 0.55, 0.18, 0.85),
    "other": (0.75, 0.75, 0.75, 0.85),
}


class JointStudioNode(Node):
    def __init__(
        self,
        mode: str,
        urdf_path: Path,
        config_path: Path,
        max_vel: float,
        kp: float,
        kd: float,
        max_effort: float | None,
        control_hz: float,
        http_host: str,
        http_port: int,
    ) -> None:
        super().__init__("minione_joint_studio")
        self.mode = mode
        self.urdf_path = urdf_path.resolve()
        self.config_path = config_path.resolve()
        self.meshes_dir = (self.urdf_path.parent.parent / "meshes").resolve()
        self.lock = threading.RLock()
        self._enable_rpc_lock = threading.Lock()
        self.restart_required_for_ankle_zero = False
        self.specs = load_joint_specs(urdf_path, config_path)
        self.names = [s.name for s in self.specs]
        self.name_to_idx = {n: i for i, n in enumerate(self.names)}
        cfg_raw = yaml.safe_load(self.config_path.read_text(encoding="utf-8")) if self.config_path.is_file() else {}
        self.parallel_ankle_enabled = (isinstance(cfg_raw, dict) and cfg_raw.get("ankle_mode") == "parallel")
        self.ankle_indices = {
            self.name_to_idx[n]
            for n in ("l_ankle_pitch_joint", "l_ankle_roll_joint", "r_ankle_pitch_joint", "r_ankle_roll_joint")
            if n in self.name_to_idx
        }
        self.motor_key_to_idx = {
            f"can_{s.can_port}_id_{s.motor_id}": i
            for i, s in enumerate(self.specs)
            if s.can_port > 0 and s.motor_id > 0
        }
        self.direction = np.array([s.direction for s in self.specs], dtype=float)
        self.ratio = np.array([s.ratio for s in self.specs], dtype=float)
        self.zero_rad = np.array([s.zero_rad for s in self.specs], dtype=float)
        self.controller = LinearInterpolatorPD(
            self.specs,
            max_vel=max_vel,
            kp=kp,
            kd=kd,
            max_effort=max_effort,
            use_yaml_effort_cap=(mode == "real"),
        )
        self.plant = SimPlant(self.specs) if mode == "sim" else None

        n = len(self.specs)
        self.q_actual = self.controller.q_ref.copy()
        self.q_motor_raw = self.zero_rad + self.direction * self.ratio * self.q_actual
        self.dq_motor_raw = np.zeros(n, dtype=float)
        self.motor_feedback_ready = (mode == "sim")
        self.last_motor_feedback_mono = time.monotonic() if mode == "sim" else 0.0
        self.dq_actual = np.zeros(n, dtype=float)
        self.effort_actual = np.zeros(n, dtype=float)
        self.feedback_ready = (mode == "sim")
        self.last_feedback_mono = time.monotonic() if mode == "sim" else 0.0
        self.last_effort_stamp_ns = 0

        # Simulation starts enabled for immediate interactive play; real robot ALWAYS starts disabled.
        self.enabled = (mode == "sim")
        self.status_message = "SIM ready (PD active)" if mode == "sim" else "REAL read-only (click ENABLE to output PD torque)"
        self.last_step_mono = time.monotonic()

        if mode == "sim":
            self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
            self.joint_sub = None
            self.motor_sub = None
            self.effort_pub = None
            self.enable_client = None
        else:
            self.joint_pub = None
            self.joint_sub = self.create_subscription(JointState, "/joint_states", self._on_real_joint_state, 10)
            self.motor_sub = self.create_subscription(JointState, "/minione/motor_states", self._on_real_motor_state, 10)
            self.effort_pub = self.create_publisher(JointState, "/minione/effort_command", 1)
            self.enable_client = self.create_client(SetBool, "/minione/set_effort_enabled")

        # External programmatic target topic
        self.target_sub = self.create_subscription(
            JointState, "/joint_studio/target_joints", self._on_target_topic, 10
        )

        # RViz 2 Interactive Markers for 3D dragging of every revolute joint
        self.marker_server = InteractiveMarkerServer(self, "joint_studio_markers")
        self._build_interactive_markers()

        self.control_timer = self.create_timer(1.0 / max(10.0, control_hz), self._control_tick)
        self.marker_sync_timer = self.create_timer(0.1, self._sync_markers_from_targets)

        self.web_dir = Path(__file__).resolve().parent / "web"
        self.http_server = self._start_http_server(http_host, http_port)
        self.get_logger().info(
            f"Joint Studio started | mode={mode} | joints={len(self.specs)} | "
            f"max_vel={self.controller.max_vel:.2f} rad/s | Web UI: http://127.0.0.1:{http_port}"
        )

    def _build_interactive_markers(self) -> None:
        for idx, spec in enumerate(self.specs):
            im = InteractiveMarker()
            im.header.frame_id = spec.parent
            im.name = spec.name
            im.description = spec.name
            im.scale = 0.14 if spec.group in ("waist", "left_leg", "right_leg") else 0.10
            im.pose.position.x, im.pose.position.y, im.pose.position.z = spec.origin_xyz
            qx, qy, qz, qw = quat_from_axis_angle(spec.axis, float(self.controller.q_goal[idx]))
            im.pose.orientation.x = qx
            im.pose.orientation.y = qy
            im.pose.orientation.z = qz
            im.pose.orientation.w = qw

            # Small sphere visual handle at the joint center
            vis_ctrl = InteractiveMarkerControl()
            vis_ctrl.always_visible = True
            sphere = Marker()
            sphere.type = Marker.SPHERE
            r = 0.018 if spec.group in ("waist", "left_leg", "right_leg") else 0.014
            sphere.scale.x = sphere.scale.y = sphere.scale.z = r
            rgba = GROUP_COLORS.get(spec.group, GROUP_COLORS["other"])
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = rgba
            vis_ctrl.markers.append(sphere)
            im.controls.append(vis_ctrl)

            # 1-DOF rotation ring aligned with the URDF joint axis
            rot_ctrl = InteractiveMarkerControl()
            rot_ctrl.name = f"rotate_{spec.name}"
            rot_ctrl.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
            ox, oy, oz, ow = quat_from_x_to_axis(spec.axis)
            rot_ctrl.orientation.x = ox
            rot_ctrl.orientation.y = oy
            rot_ctrl.orientation.z = oz
            rot_ctrl.orientation.w = ow
            im.controls.append(rot_ctrl)

            self.marker_server.insert(im, feedback_callback=self._on_marker_feedback)
        self.marker_server.applyChanges()

    def _on_marker_feedback(self, feedback: InteractiveMarkerFeedback) -> None:
        if feedback.event_type not in (
            InteractiveMarkerFeedback.POSE_UPDATE,
            InteractiveMarkerFeedback.MOUSE_UP,
        ):
            return
        idx = self.name_to_idx.get(feedback.marker_name)
        if idx is None:
            return
        spec = self.specs[idx]
        q = feedback.pose.orientation
        with self.lock:
            angle = signed_angle_around_axis(
                (q.x, q.y, q.z, q.w),
                spec.axis,
                reference_angle=float(self.controller.q_goal[idx]),
            )
            clamped = self.controller.set_goal(idx, angle)
        if feedback.event_type == InteractiveMarkerFeedback.MOUSE_UP:
            self._update_single_marker_pose(idx, clamped)

    def _update_single_marker_pose(self, idx: int, angle: float) -> None:
        spec = self.specs[idx]
        im = self.marker_server.get(spec.name)
        if im is None:
            return
        qx, qy, qz, qw = quat_from_axis_angle(spec.axis, angle)
        im.pose.orientation.x = qx
        im.pose.orientation.y = qy
        im.pose.orientation.z = qz
        im.pose.orientation.w = qw
        self.marker_server.setPose(spec.name, im.pose)
        self.marker_server.applyChanges()

    def _sync_markers_from_targets(self) -> None:
        with self.lock:
            goals = self.controller.q_goal.copy()
        changed = False
        for idx, spec in enumerate(self.specs):
            im = self.marker_server.get(spec.name)
            if im is None:
                continue
            qx, qy, qz, qw = quat_from_axis_angle(spec.axis, float(goals[idx]))
            cur = im.pose.orientation
            if abs(cur.x - qx) + abs(cur.y - qy) + abs(cur.z - qz) + abs(cur.w - qw) > 1e-3:
                im.pose.orientation.x = qx
                im.pose.orientation.y = qy
                im.pose.orientation.z = qz
                im.pose.orientation.w = qw
                self.marker_server.setPose(spec.name, im.pose)
                changed = True
        if changed:
            self.marker_server.applyChanges()

    def _on_real_motor_state(self, msg: JointState) -> None:
        with self.lock:
            matched = 0
            for i, name in enumerate(msg.name):
                idx = self.motor_key_to_idx.get(name)
                if idx is None:
                    continue
                if i < len(msg.position):
                    self.q_motor_raw[idx] = msg.position[i]
                    # For parallel ankles, q_actual must come from minione_node's C++ ParallelAnkle FK (/joint_states).
                    if not (self.parallel_ankle_enabled and idx in self.ankle_indices):
                        self.q_actual[idx] = (
                            self.direction[idx] * (self.q_motor_raw[idx] - self.zero_rad[idx]) / self.ratio[idx]
                        )
                if i < len(msg.velocity):
                    self.dq_motor_raw[idx] = msg.velocity[i]
                matched += 1
            if matched == len(self.specs):
                self.motor_feedback_ready = True
                self.last_motor_feedback_mono = time.monotonic()

    def _on_real_joint_state(self, msg: JointState) -> None:
        with self.lock:
            matched = 0
            for i, name in enumerate(msg.name):
                idx = self.name_to_idx.get(name)
                if idx is None:
                    continue
                if i < len(msg.position) and (
                    not self.motor_feedback_ready or (self.parallel_ankle_enabled and idx in self.ankle_indices)
                ):
                    self.q_actual[idx] = msg.position[i]
                    if not self.motor_feedback_ready:
                        self.q_motor_raw[idx] = (
                            self.zero_rad[idx] + self.direction[idx] * self.ratio[idx] * self.q_actual[idx]
                        )
                if i < len(msg.velocity):
                    self.dq_actual[idx] = msg.velocity[i]
                if i < len(msg.effort):
                    self.effort_actual[idx] = msg.effort[i]
                matched += 1
            if matched == len(self.specs):
                if not self.feedback_ready:
                    self.controller.sync_to_actual(self.q_actual)
                    self.feedback_ready = True
                    self.status_message = "REAL feedback online (21/21 joints, output disabled)"
                self.last_feedback_mono = time.monotonic()

    def _on_target_topic(self, msg: JointState) -> None:
        updates: dict[str, float] = {}
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                updates[name] = float(msg.position[i])
        with self.lock:
            self.controller.set_goals(updates)

    def _control_tick(self) -> None:
        now_mono = time.monotonic()
        dt = now_mono - self.last_step_mono
        self.last_step_mono = now_mono

        with self.lock:
            if self.mode == "sim":
                assert self.plant is not None
                if self.enabled:
                    tau = self.controller.step(self.plant.q, self.plant.dq, dt)
                else:
                    tau = np.zeros(len(self.specs), dtype=float)
                    self.controller.last_tau = tau
                self.plant.step(tau, dt)
                self.q_actual[:] = self.plant.q
                self.q_motor_raw[:] = self.zero_rad + self.direction * self.ratio * self.q_actual
                self.dq_actual[:] = self.plant.dq
                self.effort_actual[:] = self.plant.effort

                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = self.names
                msg.position = [float(v) for v in self.q_actual]
                msg.velocity = [float(v) for v in self.dq_actual]
                msg.effort = [float(v) for v in self.effort_actual]
                self.joint_pub.publish(msg)
                return

            # Real hardware mode
            if not self.enabled:
                return
            if not self.feedback_ready or (now_mono - self.last_feedback_mono) > 0.15:
                self.enabled = False
                self.controller.sync_to_actual(self.q_actual)
                self.status_message = "REAL auto-stopped: joint feedback stale (>150 ms)"
                need_async_disable = True
            else:
                need_async_disable = False
                tau = self.controller.step(self.q_actual, self.dq_actual, dt)
                now_ns = self.get_clock().now().nanoseconds
                if now_ns <= self.last_effort_stamp_ns:
                    now_ns = self.last_effort_stamp_ns + 1000
                self.last_effort_stamp_ns = now_ns

                cmd = JointState()
                cmd.header.stamp.sec = int(now_ns // 1_000_000_000)
                cmd.header.stamp.nanosec = int(now_ns % 1_000_000_000)
                cmd.name = self.names
                cmd.effort = [float(v) for v in tau]
                self.effort_pub.publish(cmd)

        if need_async_disable:
            # Never block the single-threaded rclpy executor waiting for a service reply.
            self._send_real_effort_disable_async("REAL auto-stopped: joint feedback stale (>150 ms)")

    def _send_real_effort_disable_async(self, prefix: str) -> None:
        if self.enable_client is None:
            return
        if not self.enable_client.service_is_ready():
            with self.lock:
                self.status_message = f"{prefix} (minione_node service unavailable)"
            return
        fut = self.enable_client.call_async(SetBool.Request(data=False))

        def _on_done(done_fut) -> None:
            try:
                res = done_fut.result()
                detail = str(res.message) if res is not None else "no response"
            except Exception as err:
                detail = f"disable call failed: {err}"
            with self.lock:
                if not self.enabled:
                    self.status_message = f"{prefix} ({detail})"

        fut.add_done_callback(_on_done)

    def _request_real_effort_enable(self, enable: bool) -> tuple[bool, str]:
        """Must be called from outside the rclpy executor thread and without holding self.lock."""
        if self.enable_client is None:
            return (True, "sim")
        if not self.enable_client.wait_for_service(timeout_sec=1.0):
            return (False, "/minione/set_effort_enabled service unavailable (is minione_node running with allow_effort:=true?)")
        req = SetBool.Request(data=enable)
        fut = self.enable_client.call_async(req)
        deadline = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not fut.done():
            return (False, "set_effort_enabled service timeout")
        res = fut.result()
        return (bool(res.success), str(res.message))

    # --- Thread-safe API called by the embedded HTTP server ---
    def api_state(self) -> dict:
        with self.lock:
            limits = self.controller.effective_effort_limit()
            return {
                "mode": self.mode,
                "enabled": self.enabled,
                "feedback_ready": self.feedback_ready,
                "requires_restart": self.restart_required_for_ankle_zero,
                "status": self.status_message,
                "params": {
                    "max_vel": round(self.controller.max_vel, 4),
                    "hard_max_vel": HARD_MAX_VEL_RAD_S,
                    "kp": round(float(self.controller.kp[0]), 3),
                    "kd": round(float(self.controller.kd[0]), 3),
                    "max_effort": round(float(np.max(self.controller.ui_max_effort)), 3),
                },
                "joints": [
                    {
                        "name": s.name,
                        "group": s.group,
                        "lower": round(s.lower, 5),
                        "upper": round(s.upper, 5),
                        "q_actual": round(float(self.q_actual[i]), 5),
                        "q_motor": round(float(self.q_motor_raw[i]), 5),
                        "zero_rad": round(float(self.zero_rad[i]), 5),
                        "dq_actual": round(float(self.dq_actual[i]), 5),
                        "q_ref": round(float(self.controller.q_ref[i]), 5),
                        "q_goal": round(float(self.controller.q_goal[i]), 5),
                        "tau": round(float(self.controller.last_tau[i] if self.enabled else self.effort_actual[i]), 4),
                        "effort_limit": round(float(limits[i]), 4),
                        "yaml_max_effort": round(float(s.yaml_max_effort), 4),
                    }
                    for i, s in enumerate(self.specs)
                ],
            }

    def api_set_target(self, payload: dict) -> dict:
        with self.lock:
            if "joints" in payload and isinstance(payload["joints"], dict):
                self.controller.set_goals({k: float(v) for k, v in payload["joints"].items()})
            elif "values" in payload and isinstance(payload["values"], list):
                vals = payload["values"]
                if len(vals) != len(self.specs):
                    return {"ok": False, "error": f"Expected {len(self.specs)} values, got {len(vals)}"}
                for i, v in enumerate(vals):
                    self.controller.set_goal(i, float(v))
            elif "name" in payload and "value" in payload:
                idx = self.name_to_idx.get(str(payload["name"]))
                if idx is None:
                    return {"ok": False, "error": f"Unknown joint: {payload['name']}"}
                self.controller.set_goal(idx, float(payload["value"]))
            else:
                return {"ok": False, "error": "Provide {name, value}, {joints: {...}}, or {values: [...]}"}
        return {"ok": True}

    def api_set_params(self, payload: dict) -> dict:
        with self.lock:
            self.controller.set_params(
                max_vel=payload.get("max_vel"),
                kp=payload.get("kp"),
                kd=payload.get("kd"),
                max_effort=payload.get("max_effort"),
            )
        return {"ok": True}

    def api_enable(self, enable: bool) -> dict:
        if self.mode == "sim":
            with self.lock:
                if enable:
                    self.controller.sync_to_actual(self.q_actual)
                self.enabled = enable
                self.status_message = "SIM PD active" if enable else "SIM paused (zero torque)"
                return {"ok": True, "enabled": self.enabled, "message": self.status_message}

        with self._enable_rpc_lock:
            if not enable:
                with self.lock:
                    self.enabled = False
                    self.controller.sync_to_actual(self.q_actual)
                    self.status_message = "REAL stopping..."
                ok, msg = self._request_real_effort_enable(False)
                with self.lock:
                    self.enabled = False
                    self.status_message = f"REAL stopped: {msg}"
                    return {"ok": ok, "enabled": False, "message": self.status_message}

            with self.lock:
                if self.restart_required_for_ankle_zero:
                    self.status_message = (
                        f"并联脚踝零偏已写入 {self.config_path.name}，请重启 Joint Studio"
                        "（使 minione_node 重新加载 zero_rad）后再使能 PD 输出"
                    )
                    return {"ok": False, "enabled": False, "requires_restart": True, "message": self.status_message}
                if not self.feedback_ready or (time.monotonic() - self.last_feedback_mono) > 0.15:
                    self.status_message = "REAL cannot enable: waiting for fresh 21/21 joint feedback"
                    return {"ok": False, "enabled": False, "message": self.status_message}
                # Sync reference & goal to current real angles before enabling to avoid any torque jump.
                self.controller.sync_to_actual(self.q_actual)

            ok, msg = self._request_real_effort_enable(True)

            abort_disable = False
            with self.lock:
                if ok and (
                    self.restart_required_for_ankle_zero
                    or not self.feedback_ready
                    or (time.monotonic() - self.last_feedback_mono) > 0.15
                ):
                    self.enabled = False
                    self.status_message = "REAL enable aborted: state changed or feedback stale during enable"
                    abort_disable = True
                    result = {"ok": False, "enabled": False, "message": self.status_message}
                elif ok:
                    self.controller.sync_to_actual(self.q_actual)
                    self.enabled = True
                    self.status_message = f"REAL PD active: {msg}"
                    result = {"ok": True, "enabled": True, "message": self.status_message}
                else:
                    self.enabled = False
                    self.status_message = f"REAL enable rejected: {msg}"
                    result = {"ok": False, "enabled": False, "message": self.status_message}
            if abort_disable:
                self._request_real_effort_enable(False)
            return result

    def api_zero(self) -> dict:
        with self.lock:
            self.controller.set_zero_goals()
        return {"ok": True}

    def api_sync(self) -> dict:
        with self.lock:
            self.controller.sync_to_actual(self.q_actual)
        return {"ok": True}

    def api_calibrate_zero(self, payload: dict) -> dict:
        """Record zero_rad = current raw motor angle so current posture becomes robot joint 0, and persist in real mode."""
        with self.lock:
            def _fail(msg: str) -> dict:
                self.status_message = msg
                return {"ok": False, "error": msg}

            if self.enabled and self.mode == "real":
                return _fail("请先禁用 PD 输出后再重新标定机器人 0 位")
            if self.mode == "real":
                if not self.motor_feedback_ready:
                    return _fail("尚未收到 21 轴电机原始反馈 (/minione/motor_states)，无法标定")
                if (time.monotonic() - self.last_motor_feedback_mono) > 0.15:
                    return _fail("电机原始反馈已超时 (>150 ms)，请检查通信后再标定")

            target_name = payload.get("name")
            if target_name:
                idx = self.name_to_idx.get(str(target_name))
                if idx is None:
                    return _fail(f"未知关节: {target_name}")
                indices = [idx]
            else:
                indices = list(range(len(self.specs)))

            if self.mode == "real":
                for idx in indices:
                    if not math.isfinite(float(self.q_motor_raw[idx])):
                        return _fail(f"关节 {self.specs[idx].name} 电机位置无效，无法标定")
                    speed = max(abs(float(self.dq_actual[idx])), abs(float(self.dq_motor_raw[idx])) / self.ratio[idx])
                    if not math.isfinite(speed) or speed > 0.05:
                        return _fail(
                            f"关节 {self.specs[idx].name} 仍在运动 (|dq|={speed:.3f} > 0.05 rad/s)，请静止后再标定"
                        )

            touches_parallel_ankle = (
                self.mode == "real"
                and self.parallel_ankle_enabled
                and any(idx in self.ankle_indices for idx in indices)
            )
            new_zero_rad = self.zero_rad.copy()
            for idx in indices:
                new_zero_rad[idx] = float(self.q_motor_raw[idx])

            scope = str(target_name) if target_name else "全身 21 轴"
            if self.mode != "real":
                for idx in indices:
                    self.zero_rad[idx] = new_zero_rad[idx]
                    self.q_actual[idx] = 0.0
                    if self.plant is not None:
                        self.plant.q[idx] = 0.0
                        self.plant.dq[idx] = 0.0
                    clamped_zero = float(np.clip(0.0, self.controller.lower[idx], self.controller.upper[idx]))
                    self.controller.q_goal[idx] = clamped_zero
                    self.controller.q_ref[idx] = clamped_zero
                    self.controller.dq_ref[idx] = 0.0
                self.status_message = f"SIM 模式：已在内存中将 {scope} 标定为机器人 0 位（不修改磁盘 YAML）"
                return {"ok": True, "message": self.status_message}

            offsets = {s.name: float(new_zero_rad[i]) for i, s in enumerate(self.specs)}
            try:
                save_zero_offsets_to_yaml(self.config_path, offsets)
                # Also write a standalone readable offset record in joint_studio/
                record_path = Path(__file__).resolve().parent / "zero_offsets.yaml"
                record_data = {
                    "note": "电机 0 位到机器人关节 0 位的差值 (q_joint = direction * (q_motor_raw - zero_rad) / ratio)",
                    "config_file": str(self.config_path),
                    "updated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "zero_rad": {k: round(v, 6) for k, v in offsets.items()},
                }
                record_path.write_text(yaml.safe_dump(record_data, sort_keys=False, allow_unicode=True), encoding="utf-8")
            except Exception as err:
                return _fail(f"保存零偏到 YAML 失败: {err}")

            for idx in indices:
                self.zero_rad[idx] = new_zero_rad[idx]
                if not (self.parallel_ankle_enabled and idx in self.ankle_indices):
                    self.q_actual[idx] = 0.0
                    clamped_zero = float(np.clip(0.0, self.controller.lower[idx], self.controller.upper[idx]))
                    self.controller.q_goal[idx] = clamped_zero
                    self.controller.q_ref[idx] = clamped_zero
                    self.controller.dq_ref[idx] = 0.0

            if touches_parallel_ankle:
                self.restart_required_for_ankle_zero = True
                self.status_message = (
                    f"已保存 {scope} 零偏到 {self.config_path.name}；"
                    "因启用了并联脚踝，请重启 Joint Studio 使 minione_node 重新加载 zero_rad 后再使能 PD"
                )
                return {
                    "ok": True,
                    "requires_restart": True,
                    "message": self.status_message,
                    "saved_to": str(self.config_path),
                }

            self.status_message = f"已标定 {scope} 为机器人 0 位并写入 {self.config_path.name}（掉电不丢零）"
            return {"ok": True, "requires_restart": False, "message": self.status_message, "saved_to": str(self.config_path)}

    def _start_http_server(self, host: str, port: int) -> ThreadingHTTPServer:
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                return  # Keep terminal clean

            def _send_json(self, data: dict, status: int = 200) -> None:
                body = json.dumps(data).encode("utf-8")
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def _send_file(self, path: Path, content_type: str, cache_seconds: int = 0) -> None:
                if not path.is_file():
                    self._send_json({"error": "not found"}, 404)
                    return
                data = path.read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(data)))
                if cache_seconds > 0:
                    self.send_header("Cache-Control", f"public, max-age={cache_seconds}")
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                req_path = self.path.split("?", 1)[0]
                if req_path in ("/", "/index.html"):
                    self._send_file(node.web_dir / "index.html", "text/html; charset=utf-8")
                elif req_path == "/api/state":
                    self._send_json(node.api_state())
                elif req_path == "/urdf/Minione_21dof.urdf":
                    self._send_file(node.urdf_path, "application/xml; charset=utf-8", cache_seconds=60)
                elif req_path.startswith("/meshes/"):
                    rel = req_path[len("/meshes/"):]
                    target = (node.meshes_dir / rel).resolve()
                    if target.parent == node.meshes_dir and target.is_file():
                        self._send_file(target, "application/octet-stream", cache_seconds=86400)
                    else:
                        self._send_json({"error": "mesh not found"}, 404)
                elif req_path.startswith("/vendor/"):
                    vendor_root = (node.web_dir / "vendor").resolve()
                    target = (vendor_root / req_path[len("/vendor/"):]).resolve()
                    if str(target).startswith(str(vendor_root) + "/") and target.is_file():
                        ctype = "application/javascript; charset=utf-8" if target.suffix == ".js" else "application/octet-stream"
                        self._send_file(target, ctype, cache_seconds=86400)
                    else:
                        self._send_json({"error": "vendor file not found"}, 404)
                else:
                    self._send_json({"error": "not found"}, 404)

            def do_POST(self):
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if length < 0:
                        raise ValueError("negative Content-Length")
                except ValueError as err:
                    self._send_json({"ok": False, "error": f"invalid Content-Length: {err}"}, 400)
                    return
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    payload = json.loads(raw.decode("utf-8")) if raw.strip() else {}
                except Exception:
                    try:
                        payload = yaml.safe_load(raw.decode("utf-8")) or {}
                    except Exception as err:
                        self._send_json({"ok": False, "error": f"invalid JSON/YAML: {err}"}, 400)
                        return
                if not isinstance(payload, dict):
                    self._send_json({"ok": False, "error": "JSON body must be an object"}, 400)
                    return
                try:
                    if self.path == "/api/target":
                        self._send_json(node.api_set_target(payload))
                    elif self.path == "/api/params":
                        self._send_json(node.api_set_params(payload))
                    elif self.path == "/api/enable":
                        self._send_json(node.api_enable(bool(payload.get("enable", False))))
                    elif self.path == "/api/stop":
                        self._send_json(node.api_enable(False))
                    elif self.path == "/api/zero":
                        self._send_json(node.api_zero())
                    elif self.path == "/api/sync":
                        self._send_json(node.api_sync())
                    elif self.path == "/api/calibrate_zero":
                        self._send_json(node.api_calibrate_zero(payload))
                    else:
                        self._send_json({"ok": False, "error": "not found"}, 404)
                except (TypeError, ValueError) as err:
                    self._send_json({"ok": False, "error": f"invalid parameter: {err}"}, 400)

        server = ThreadingHTTPServer((host, port), Handler)
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        return server

    def shutdown_clean(self) -> None:
        if self.mode == "real":
            with self.lock:
                was_enabled = self.enabled
                self.enabled = False
            if was_enabled and self.enable_client is not None and self.enable_client.service_is_ready():
                try:
                    fut = self.enable_client.call_async(SetBool.Request(data=False))
                    if rclpy.ok():
                        rclpy.spin_until_future_complete(self, fut, timeout_sec=0.5)
                except Exception:
                    pass
        self.http_server.shutdown()
        self.http_server.server_close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Minione Joint Studio ROS 2 node")
    parser.add_argument("--mode", choices=("sim", "real"), default="sim")
    parser.add_argument("--urdf", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--max-vel", type=float, default=DEFAULT_MAX_VEL_RAD_S)
    parser.add_argument("--kp", type=float, default=15.0)
    parser.add_argument("--kd", type=float, default=1.0)
    parser.add_argument("--max-effort", type=float, default=None)
    parser.add_argument("--hz", type=float, default=100.0)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = JointStudioNode(
        mode=args.mode,
        urdf_path=args.urdf,
        config_path=args.config,
        max_vel=args.max_vel,
        kp=args.kp,
        kd=args.kd,
        max_effort=args.max_effort,
        control_hz=args.hz,
        http_host=args.host,
        http_port=args.port,
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_clean()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
