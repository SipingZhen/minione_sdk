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
import tempfile
import shutil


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
    test_live_sim_node()
