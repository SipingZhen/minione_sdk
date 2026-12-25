#!/usr/bin/env python3
"""Automated unit & live integration tests for Minione Joint Studio."""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request

import numpy as np

STUDIO_DIR = Path(__file__).resolve().parent
REPO_ROOT = STUDIO_DIR.parent
sys.path.insert(0, str(STUDIO_DIR))

from controller import (  # noqa: E402
    HARD_MAX_VEL_RAD_S,
    LinearInterpolatorPD,
    SimPlant,
    load_joint_specs,
    quat_from_axis_angle,
    save_zero_offsets_to_yaml,
    signed_angle_around_axis,
)
import shutil
import tempfile
import threading
import types


def test_real_node_safety_fixes() -> None:
    """Verify parallel-ankle restart guard and non-blocking disable/RPC lock behavior without requiring ROS 2."""
    class _FakeFuture:
        def __init__(self, result=None, done_immediately: bool = False):
            self._result = result
            self._done = done_immediately
            self._callbacks = []

        def done(self) -> bool:
            return self._done

        def result(self):
            return self._result

        def add_done_callback(self, cb):
            self._callbacks.append(cb)
            if self._done:
                cb(self)

        def finish(self, result):
            self._result = result
            self._done = True
            for cb in list(self._callbacks):
                cb(self)

    class _FakeEnableClient:
        def __init__(self):
            self.calls = []
            self.auto_delay_s = None
            self.next_response = types.SimpleNamespace(success=True, message="ok")

        def service_is_ready(self) -> bool:
            return True

        def wait_for_service(self, timeout_sec: float = 1.0) -> bool:
            return True

        def call_async(self, req):
            fut = _FakeFuture()
            self.calls.append((req.data, fut))
            if self.auto_delay_s is not None:
                resp = self.next_response
                threading.Timer(self.auto_delay_s, lambda: fut.finish(resp)).start()
            return fut

    # Inject minimal stubs only if rclpy is unavailable in the test interpreter.
    inserted_stubs = []
    if "rclpy" not in sys.modules:
        try:
            import rclpy  # noqa: F401
        except ImportError:
            def _stub_mod(name: str, **attrs):
                m = types.ModuleType(name)
                for k, v in attrs.items():
                    setattr(m, k, v)
                sys.modules[name] = m
                inserted_stubs.append(name)
                return m

            class _FakeNode:
                def __init__(self, name):
                    self._name = name
                def create_publisher(self, *a, **kw):
                    return types.SimpleNamespace(publish=lambda msg: None)
                def create_subscription(self, *a, **kw):
                    return object()
                def create_client(self, *a, **kw):
                    return _FakeEnableClient()
                def create_timer(self, *a, **kw):
                    return object()
                def get_clock(self):
                    return types.SimpleNamespace(now=lambda: types.SimpleNamespace(
                        nanoseconds=time.monotonic_ns(), to_msg=lambda: None))
                def get_logger(self):
                    return types.SimpleNamespace(info=lambda *a, **k: None)

            class _FakeIMS:
                def __init__(self, *a, **kw):
                    self._m = {}
                def insert(self, im, feedback_callback=None):
                    self._m[im.name] = im
                def get(self, name):
                    return self._m.get(name)
                def setPose(self, name, pose):
                    pass
                def applyChanges(self):
                    pass

            class _DummyMsg:
                def __init__(self, **kw):
                    self.header = types.SimpleNamespace(
                        frame_id="", stamp=types.SimpleNamespace(sec=0, nanosec=0)
                    )
                    self.pose = types.SimpleNamespace(
                        position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                        orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                    )
                    self.orientation = types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
                    self.scale = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
                    self.color = types.SimpleNamespace(r=0.0, g=0.0, b=0.0, a=1.0)
                    self.markers = []
                    self.controls = []
                    for k, v in kw.items():
                        setattr(self, k, v)

            class _FakeSetBool:
                class Request:
                    def __init__(self, data=False):
                        self.data = data

            class _FakeMarker(_DummyMsg):
                SPHERE = 2

            class _FakeIMC(_DummyMsg):
                ROTATE_AXIS = 4

            class _FakeIMF(_DummyMsg):
                POSE_UPDATE = 1
                MOUSE_UP = 5

            _stub_mod("rclpy", ok=lambda: True, init=lambda **k: None, spin=lambda n: None, shutdown=lambda: None)
            _stub_mod("rclpy.node", Node=_FakeNode)
            _stub_mod("sensor_msgs")
            _stub_mod("sensor_msgs.msg", JointState=_DummyMsg)
            _stub_mod("std_srvs")
            _stub_mod("std_srvs.srv", SetBool=_FakeSetBool)
            _stub_mod("visualization_msgs")
            _stub_mod(
                "visualization_msgs.msg",
                InteractiveMarker=_DummyMsg,
                InteractiveMarkerControl=_FakeIMC,
                InteractiveMarkerFeedback=_FakeIMF,
                Marker=_FakeMarker,
            )
            _stub_mod("interactive_markers")
            _stub_mod("interactive_markers.interactive_marker_server", InteractiveMarkerServer=_FakeIMS)

    record_path = STUDIO_DIR / "zero_offsets.yaml"
    had_record = record_path.exists()
    prev_record_bytes = record_path.read_bytes() if had_record else None
    try:
        import joint_studio_node  # noqa: E402

        with tempfile.TemporaryDirectory() as tmp:
            tmp_yaml = Path(tmp) / "parallel_test.yaml"
            shutil.copy2(STUDIO_DIR / "minione_third_effort.yaml", tmp_yaml)
            orig_start_http = joint_studio_node.JointStudioNode._start_http_server
            joint_studio_node.JointStudioNode._start_http_server = lambda self, h, p: types.SimpleNamespace(
                shutdown=lambda: None, server_close=lambda: None
            )
            try:
                node = joint_studio_node.JointStudioNode(
                    mode="real",
                    urdf_path=REPO_ROOT / "assets/robot/Minione/urdf/Minione_21dof.urdf",
                    config_path=tmp_yaml,
                    max_vel=0.25,
                    kp=15.0,
                    kd=1.0,
                    max_effort=6.67,
                    control_hz=100.0,
                    http_host="127.0.0.1",
                    http_port=0,
                )
            finally:
                joint_studio_node.JointStudioNode._start_http_server = orig_start_http

            fake_client = _FakeEnableClient()
            node.enable_client = fake_client
            node.feedback_ready = True
            node.motor_feedback_ready = True
            now = time.monotonic()
            node.last_feedback_mono = now
            node.last_motor_feedback_mono = now
            node.q_motor_raw[:] = 0.25
            node.q_actual[:] = 0.25

            # 1. Stale feedback in _control_tick must NOT block 2s (single-threaded executor deadlock fix)
            node.enabled = True
            node.last_feedback_mono = time.monotonic() - 1.0
            t0 = time.monotonic()
            node._control_tick()
            elapsed = time.monotonic() - t0
            assert elapsed < 0.05, f"_control_tick blocked for {elapsed:.3f}s on stale feedback!"
            assert not node.enabled
            assert len(fake_client.calls) == 1 and fake_client.calls[0][0] is False
            fake_client.calls[0][1].finish(types.SimpleNamespace(success=True, message="effort disabled"))
            assert "effort disabled" in node.status_message

            # 2. api_enable must NOT hold self.lock across the service wait
            node.last_feedback_mono = time.monotonic()
            fake_client.auto_delay_s = 0.12
            res_box = {}
            t = threading.Thread(target=lambda: res_box.update(node.api_enable(True)))
            t.start()
            time.sleep(0.03)
            t_state = time.monotonic()
            st = node.api_state()
            assert (time.monotonic() - t_state) < 0.03, "api_state blocked while api_enable waited on RPC!"
            t.join(timeout=2.0)
            assert res_box.get("ok") is True and node.enabled is True
            assert node.api_enable(False)["enabled"] is False

            # 3. Calibrating non-ankle joint does NOT require restart
            node.last_motor_feedback_mono = time.monotonic()
            node.last_feedback_mono = time.monotonic()
            r_waist = node.api_calibrate_zero({"name": "waist_yaw_joint"})
            assert r_waist["ok"] is True and r_waist.get("requires_restart") is False
            assert node.restart_required_for_ankle_zero is False

            # 4. Uncalibrated parallel ankle moving on /minione/motor_states must be rejected even if dq_actual == 0
            ankle_idx = node.name_to_idx["l_ankle_pitch_joint"]
            node.q_actual[ankle_idx] = 0.18
            node.q_motor_raw[ankle_idx] = 0.33
            node.dq_actual[ankle_idx] = 0.0
            node.dq_motor_raw[ankle_idx] = 0.20
            node.last_motor_feedback_mono = time.monotonic()
            r_moving = node.api_calibrate_zero({"name": "l_ankle_pitch_joint"})
            assert r_moving["ok"] is False and "仍在运动" in r_moving["error"]
            assert "仍在运动" in node.api_state()["status"]

            # 5. Once stationary, calibrating a parallel-ankle joint saves YAML, sets requires_restart, and blocks PD re-enable
            node.dq_motor_raw[ankle_idx] = 0.0
            node.last_motor_feedback_mono = time.monotonic()
            r_ankle = node.api_calibrate_zero({"name": "l_ankle_pitch_joint"})
            assert r_ankle["ok"] is True and r_ankle.get("requires_restart") is True
            assert node.restart_required_for_ankle_zero is True
            assert abs(node.q_actual[ankle_idx] - 0.18) < 1e-9, "Should not spoof ankle q_actual while minione_node has stale zero_rad"
            assert node.api_state()["requires_restart"] is True
            r_en = node.api_enable(True)
            assert r_en["ok"] is False and r_en.get("requires_restart") is True and node.enabled is False
            print("Unit tests passed: real-mode non-blocking timeout stop, lock-free RPC, motor velocity guard & parallel-ankle restart guard")
    finally:
        if had_record and prev_record_bytes is not None:
            record_path.write_bytes(prev_record_bytes)
        elif not had_record and record_path.exists():
            record_path.unlink()
        for name in inserted_stubs:
            sys.modules.pop(name, None)
        sys.modules.pop("joint_studio_node", None)


def test_controller_and_math() -> None:
    urdf = REPO_ROOT / "assets/robot/Minione/urdf/Minione_21dof.urdf"
    cfg = REPO_ROOT / "minione_sdk/config/minione.yaml"
    specs = load_joint_specs(urdf, cfg)
    assert len(specs) == 21, f"Expected 21 joints, got {len(specs)}"

    # Verify quaternion round-trip for every joint axis (including negative axes).
    for s in specs:
        for angle in (-0.7, -0.1, 0.0, 0.35, 1.1):
            q = quat_from_axis_angle(s.axis, angle)
            recovered = signed_angle_around_axis(q, s.axis, reference_angle=angle - 0.1)
            assert abs(recovered - angle) < 1e-6, (s.name, angle, recovered)

    # Verify slow linear interpolation cannot exceed max_vel (and hard cap).
    ctrl = LinearInterpolatorPD(specs, max_vel=5.0, kp=20.0, kd=1.5, max_effort=5.0)
    assert ctrl.max_vel == HARD_MAX_VEL_RAD_S
    ctrl.set_params(max_vel=0.2)
    ctrl.set_goal(0, 1.0)
    plant = SimPlant(specs)
    dt = 0.01
    prev_ref = float(ctrl.q_ref[0])
    for _ in range(100):  # 1.0 s -> should advance ~0.2 rad, never jump to 1.0
        tau = ctrl.step(plant.q, plant.dq, dt)
        assert np.all(np.abs(tau) <= 5.0 + 1e-9)
        assert abs(float(ctrl.q_ref[0]) - prev_ref) <= 0.2 * dt + 1e-9
        prev_ref = float(ctrl.q_ref[0])
        plant.step(tau, dt)
    assert 0.19 <= ctrl.q_ref[0] <= 0.21, f"Unexpected ref after 1s: {ctrl.q_ref[0]}"
    assert 0.15 <= plant.q[0] <= 0.22, f"Sim plant did not track PD ref: {plant.q[0]}"

    # Verify real-mode YAML max_effort_nm cap is strictly respected (default 0 -> 0 torque).
    real_ctrl = LinearInterpolatorPD(specs, max_vel=0.2, kp=20.0, kd=1.0, max_effort=10.0, use_yaml_effort_cap=True)
    real_ctrl.set_goal(0, 0.5)
    tau_real = real_ctrl.step(np.zeros(21), np.zeros(21), 0.01)
    assert np.all(tau_real == 0.0), "Expected zero torque when YAML max_effort_nm == 0"

    # Verify persistent motor-zero vs robot-zero offset save & reload.
    with tempfile.TemporaryDirectory() as tmp:
        tmp_yaml = Path(tmp) / "test_zero.yaml"
        shutil.copy2(STUDIO_DIR / "minione_third_effort.yaml", tmp_yaml)
        save_zero_offsets_to_yaml(tmp_yaml, {"waist_yaw_joint": 0.421234, "l_arm_pitch_joint": -1.03})
        reloaded = {s.name: s.zero_rad for s in load_joint_specs(urdf, tmp_yaml)}
        assert abs(reloaded["waist_yaw_joint"] - 0.421234) < 1e-6
        assert abs(reloaded["l_arm_pitch_joint"] - (-1.03)) < 1e-6
    print("Unit tests passed: URDF (21 joints), marker axis math, rate-limited linear PD, YAML effort & zero_rad persistence")


def _http_json(url: str, body: dict | None = None) -> dict:
    if body is None:
        with urllib.request.urlopen(url, timeout=3) as resp:
            return json.loads(resp.read().decode("utf-8"))
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=3) as resp:
        return json.loads(resp.read().decode("utf-8"))


def test_live_sim_node() -> None:
    port = 18765
    env = dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="113")
    proc = subprocess.Popen(
        [
            str(STUDIO_DIR / "run.sh"),
            "--mode", "sim",
            "--no-rviz",
            "--port", str(port),
            "--max-vel", "0.5",
            "--kp", "25.0",
            "--kd", "1.5",
            "--domain", "113",
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    try:
        base = f"http://127.0.0.1:{port}"
        deadline = time.monotonic() + 12.0
        state = None
        while time.monotonic() < deadline:
            try:
                state = _http_json(base + "/api/state")
                break
            except Exception:
                if proc.poll() is not None:
                    raise RuntimeError(f"run.sh exited early:\n{proc.stdout.read()}")
                time.sleep(0.2)
        assert state is not None and len(state["joints"]) == 21

        # Send a target via HTTP API and confirm slow linear PD motion toward target.
        res = _http_json(base + "/api/target", {"name": "waist_yaw_joint", "value": 0.4})
        assert res["ok"]
        time.sleep(0.35)
        mid = _http_json(base + "/api/state")["joints"][0]
        assert 0.05 < mid["q_ref"] < 0.35, f"Expected gradual interpolation, got {mid}"
        time.sleep(1.0)
        end = _http_json(base + "/api/state")["joints"][0]
        assert abs(end["q_actual"] - 0.4) < 0.03, f"Did not converge to 0.4 rad: {end}"

        # Batch JSON array zeroing
        assert _http_json(base + "/api/zero", {})["ok"]
        time.sleep(1.1)
        zeroed = _http_json(base + "/api/state")["joints"][0]
        assert abs(zeroed["q_actual"]) < 0.03, f"Did not return to zero: {zeroed}"
        print("Live integration test passed: sim launch + HTTP API + slow linear PD convergence")
    finally:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=6)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


if __name__ == "__main__":
    test_controller_and_math()
    test_real_node_safety_fixes()
    if "--unit-only" not in sys.argv:
        test_live_sim_node()
