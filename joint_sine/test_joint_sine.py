#!/usr/bin/env python3
"""Automated offline, simulation, hot-reload, and virtual-5-CAN end-to-end tests for joint_sine."""

from __future__ import annotations

import csv
import math
import os
from pathlib import Path
import pty
import selectors
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import tty

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent
SINE_DIR = Path(__file__).resolve().parent
DEFAULT_CONFIG = SINE_DIR / "config" / "sine_config.yaml"
THIRD_EFFORT_CONFIG = REPO_ROOT / "joint_studio" / "minione_third_effort.yaml"
READONLY_CONFIG = REPO_ROOT / "minione_sdk" / "config" / "minione.yaml"
URDF_PATH = REPO_ROOT / "assets" / "robot" / "Minione" / "urdf" / "Minione_21dof.urdf"

BUSES = {1: 1, 2: 6, 7: 6, 4: 4, 5: 4}
ALL_21_JOINTS = [
    "waist_yaw_joint",
    "r_leg_pitch_joint", "r_leg_roll_joint", "r_leg_yaw_joint",
    "r_knee_pitch_joint", "r_ankle_pitch_joint", "r_ankle_roll_joint",
    "l_leg_pitch_joint", "l_leg_roll_joint", "l_leg_yaw_joint",
    "l_knee_pitch_joint", "l_ankle_pitch_joint", "l_ankle_roll_joint",
    "l_arm_pitch_joint", "l_arm_roll_joint", "l_arm_yaw_joint", "l_elbow_pitch_joint",
    "r_arm_pitch_joint", "r_arm_roll_joint", "r_arm_yaw_joint", "r_elbow_pitch_joint",
]


def find_binary() -> Path:
    candidates = [
        REPO_ROOT / "build" / "joint_sine" / "minione_joint_sine",
        SINE_DIR / "build" / "minione_joint_sine",
    ]
    for path in candidates:
        if path.is_file() and os.access(path, os.X_OK):
            return path
    raise FileNotFoundError(
        "minione_joint_sine binary not found. Build it first via ./build.sh core or ./joint_sine/run.sh --check"
    )


def run_bin(binary: Path, args: list[str], timeout: float = 15.0) -> subprocess.CompletedProcess:
    return subprocess.run(
        [str(binary), *args],
        text=True,
        capture_output=True,
        timeout=timeout,
    )


def crc8(data: bytes) -> int:
    value = 255
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8C if value & 1 else 0)
    return value


def build_packet(mode: int, body: bytes) -> bytes:
    body = bytes(3) + body
    header = struct.pack("<BH", mode, len(body))
    return b"\xf7" + header + bytes((crc8(header), crc8(body))) + body


class VirtualCanBoards:
    """Mocks 5 HT_COMM_7CAN USB-serial ports speaking the HighTorque v6 protocol."""

    def __init__(self) -> None:
        self.selector = selectors.DefaultSelector()
        self.devices: dict[int, str] = {}
        self.master_fds: list[int] = []
        self.slave_fds: list[int] = []
        self.buffers: dict[int, bytearray] = {}
        self.positions: dict[tuple[int, int], float] = {}
        self.velocities: dict[tuple[int, int], float] = {}
        self.torque_history: dict[tuple[int, int], list[float]] = {}
        self.stops: set[int] = set()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

        for bus in BUSES:
            master, slave = pty.openpty()
            tty.setraw(slave)
            self.master_fds.append(master)
            self.slave_fds.append(slave)
            self.devices[bus] = os.ttyname(slave)
            self.selector.register(master, selectors.EVENT_READ, bus)
            self.buffers[bus] = bytearray()

    def start(self) -> None:
        self.thread.start()

    def close(self) -> None:
        self.done.set()
        self.thread.join(timeout=2.0)
        self.selector.close()
        for fd in self.master_fds + self.slave_fds:
            try:
                os.close(fd)
            except OSError:
                pass

    def _respond(self, bus: int, mode: int) -> bytes:
        ids = range(1, BUSES[bus] + 1)
        if mode == 1:
            return build_packet(mode, bytes((3, 0, 6, 0)))
        if mode in (2, 4):
            return build_packet(mode, b"\x01")
        if mode == 21:
            return build_packet(mode, b"".join(bytes((m, 8, 6, 0)) for m in ids))
        if mode == 22:
            return build_packet(mode, b"".join(struct.pack("<BB20s", m, 4, b"mock") for m in ids))
        if mode == 0x85:
            self.stops.add(bus)
        samples = []
        for m in ids:
            pos_int = round(self.positions.get((bus, m), 0.0) * 10000.0 / math.tau)
            vel_int = round(self.velocities.get((bus, m), 0.0) * 4000.0 / math.tau)
            samples.append(struct.pack("<BBBhhh", m, 0, 0, pos_int, vel_int, 0))
        return build_packet(20, b"\x0b" + b"".join(samples))

    def _run(self) -> None:
        while not self.done.is_set():
            for key, _ in self.selector.select(0.01):
                bus = key.data
                try:
                    chunk = os.read(key.fd, 8192)
                except OSError:
                    continue
                buf = self.buffers[bus]
                buf.extend(chunk)
                while len(buf) >= 6:
                    lead, mode, size, hcrc, bcrc = struct.unpack_from("<BBHBB", buf)
                    if len(buf) < size + 6:
                        break
                    assert lead == 0xF7 and hcrc == crc8(buf[1:4]) and bcrc == crc8(buf[6:6 + size])
                    if mode == 0x82:
                        raw_tqe = struct.unpack_from(f"<{BUSES[bus]}h", buf, 8)
                        for slot, val in enumerate(raw_tqe, start=1):
                            nm = val / 200.0
                            self.torque_history.setdefault((bus, slot), []).append(nm)
                            # Simple damped integration so position moves in response to torque
                            pos = self.positions.get((bus, slot), 0.0)
                            vel = self.velocities.get((bus, slot), 0.0)
                            dt = 0.002
                            vel += ((nm - 0.15 * vel) / 0.04) * dt
                            pos += vel * dt
                            self.positions[(bus, slot)] = pos
                            self.velocities[(bus, slot)] = vel
                    del buf[:size + 6]
                    os.write(key.fd, self._respond(bus, mode))


def test_dry_run_and_all_21_joints(binary: Path) -> None:
    res = run_bin(binary, ["--config", str(DEFAULT_CONFIG), "--dry-run"])
    assert res.returncode == 0, f"Default dry-run failed:\n{res.stderr}\n{res.stdout}"
    assert "waist_yaw_joint" in res.stdout

    # Verify every single one of the 21 joints can be selected with custom freq & amp
    for idx, joint in enumerate(ALL_21_JOINTS):
        freq = 0.25 + 0.1 * idx
        amp = 0.15
        res = run_bin(binary, [
            "--config", str(DEFAULT_CONFIG),
            "--joint", joint,
            "--freq", f"{freq:.2f}",
            "--amp", f"{amp:.2f}",
            "--center", "auto",
            "--dry-run",
        ])
        assert res.returncode == 0, f"Dry-run failed for joint {joint}:\n{res.stderr}"
        assert joint in res.stdout
    print("[PASS] dry-run default config & all 21 joints")


def test_validation_errors(binary: Path, tmp: Path) -> None:
    # Unknown joint
    res = run_bin(binary, ["--config", str(DEFAULT_CONFIG), "--joint", "nonexistent_joint", "--dry-run"])
    assert res.returncode != 0 and "unknown joint_name" in res.stderr

    # Negative frequency
    res = run_bin(binary, ["--config", str(DEFAULT_CONFIG), "--freq", "-1.0", "--dry-run"])
    assert res.returncode != 0

    # Negative amplitude
    res = run_bin(binary, ["--config", str(DEFAULT_CONFIG), "--amp", "-0.2", "--dry-run"])
    assert res.returncode != 0

    # Exceed URDF limit with enforce_urdf_limits: true (r_ankle_roll_joint is [-0.349, +0.349])
    over_cfg = tmp / "over_limit.yaml"
    over_cfg.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "joint_name": "r_ankle_roll_joint",
        "frequency_hz": 1.0,
        "amplitude_rad": 0.50,
        "center_rad": 0.0,
        "enforce_urdf_limits": True,
    }), encoding="utf-8")
    res = run_bin(binary, ["--config", str(over_cfg), "--dry-run"])
    assert res.returncode != 0 and "exceeds URDF" in res.stderr

    # Same config with enforce_urdf_limits: false should succeed with warning
    over_cfg_off = tmp / "over_limit_off.yaml"
    over_cfg_off.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "joint_name": "r_ankle_roll_joint",
        "frequency_hz": 1.0,
        "amplitude_rad": 0.50,
        "center_rad": 0.0,
        "enforce_urdf_limits": False,
    }), encoding="utf-8")
    res = run_bin(binary, ["--config", str(over_cfg_off), "--dry-run"])
    assert res.returncode == 0 and "[WARNING]" in res.stderr

    # Real mode with readonly minione.yaml (max_effort_nm: 0) must reject before opening CAN
    res = run_bin(binary, ["--config", str(DEFAULT_CONFIG), "--robot-config", str(READONLY_CONFIG)])
    assert res.returncode != 0 and "max_effort_nm=0" in res.stderr

    # Duplicate joint in targets must fail
    dup_cfg = tmp / "dup.yaml"
    dup_cfg.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "targets": [
            {"joint_name": "waist_yaw_joint", "frequency_hz": 0.5, "amplitude_rad": 0.1},
            {"joint_name": "waist_yaw_joint", "frequency_hz": 1.0, "amplitude_rad": 0.2},
        ],
    }), encoding="utf-8")
    res = run_bin(binary, ["--config", str(dup_cfg), "--dry-run"])
    assert res.returncode != 0 and "duplicate" in res.stderr

    # Excessive control_hz (> 10000 Hz) must fail cleanly instead of SIGFPE
    high_hz_cfg = tmp / "high_hz.yaml"
    high_hz_cfg.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "joint_name": "waist_yaw_joint",
        "frequency_hz": 0.5,
        "amplitude_rad": 0.1,
        "control_hz": 2e9,
    }), encoding="utf-8")
    res = run_bin(binary, ["--config", str(high_hz_cfg), "--dry-run"])
    assert res.returncode != 0 and "control_hz" in res.stderr

    # Torque mode exceeding max_effort_nm must be caught in --dry-run
    over_tqe_cfg = tmp / "over_tqe.yaml"
    over_tqe_cfg.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "joint_name": "l_elbow_pitch_joint",
        "control_mode": "torque",
        "frequency_hz": 1.0,
        "amplitude_nm": 9.9,
    }), encoding="utf-8")
    res = run_bin(binary, ["--config", str(over_tqe_cfg), "--dry-run"])
    assert res.returncode != 0 and "exceeds max_effort_nm" in res.stderr

    # --joint against targets-only YAML inherits matching target's parameters
    targets_only_cfg = tmp / "targets_only.yaml"
    targets_only_cfg.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "targets": [
            {"joint_name": "waist_yaw_joint", "frequency_hz": 0.5, "amplitude_rad": 0.1},
            {"joint_name": "l_elbow_pitch_joint", "frequency_hz": 1.5, "amplitude_rad": 0.25},
        ],
    }), encoding="utf-8")
    res = run_bin(binary, ["--config", str(targets_only_cfg), "--joint", "l_elbow_pitch_joint", "--dry-run"])
    assert res.returncode == 0 and "l_elbow_pitch_joint" in res.stdout and "f=1.5000 Hz" in res.stdout

    # Direct binary real-mode must respect hardware.lock
    lock_path = REPO_ROOT / "build" / "deployment" / "hardware.lock"
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    holder = subprocess.Popen(["flock", "-n", "-F", str(lock_path), "sleep", "10"])
    try:
        time.sleep(0.1)
        res = run_bin(binary, ["--config", str(DEFAULT_CONFIG)])
        assert res.returncode != 0 and "hardware lock" in res.stderr, res.stderr
    finally:
        holder.terminate()
        holder.wait(timeout=5)
    print("[PASS] validation & safety limit checks")


def test_sim_position_and_multi_joint(binary: Path, tmp: Path) -> None:
    csv_path = tmp / "sim_single.csv"
    cfg_path = tmp / "sim_single.yaml"
    freq = 1.25
    amp = 0.35
    center = 0.20
    ramp = 1.0
    fade = 0.5
    cfg_path.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "joint_name": "l_elbow_pitch_joint",
        "frequency_hz": freq,
        "amplitude_rad": amp,
        "center_rad": center,
        "phase_rad": 0.0,
        "kp": 35.0,
        "kd": 2.0,
        "control_hz": 500.0,
        "ramp_duration_s": ramp,
        "fade_in_s": fade,
        "duration_s": 3.0,
        "print_hz": 0.0,
        "log_csv": str(csv_path),
    }), encoding="utf-8")

    res = run_bin(binary, ["--config", str(cfg_path), "--sim-fast"])
    assert res.returncode == 0, f"Sim failed:\n{res.stderr}\n{res.stdout}"
    assert csv_path.is_file()

    rows = list(csv.DictReader(csv_path.open(encoding="utf-8")))
    assert len(rows) >= 1900

    # Check smooth start: t=0 has q_ref=0, dq_ref=0
    assert abs(float(rows[0]["q_ref_rad"])) < 1e-6
    assert abs(float(rows[0]["dq_ref_rad_s"])) < 1e-6

    # Check steady-state sine wave after ramp + fade_in
    steady = [r for r in rows if float(r["time_s"]) >= ramp + fade + 0.05]
    q_refs = [float(r["q_ref_rad"]) for r in steady]
    q_acts = [float(r["q_actual_rad"]) for r in steady]
    dq_refs = [float(r["dq_ref_rad_s"]) for r in steady]
    assert abs(max(q_refs) - (center + amp)) < 1e-3, f"max ref {max(q_refs)} != {center + amp}"
    assert abs(min(q_refs) - (center - amp)) < 1e-3, f"min ref {min(q_refs)} != {center - amp}"
    expected_peak_dq = 2.0 * math.pi * freq * amp
    assert abs(max(dq_refs) - expected_peak_dq) < 0.02, f"peak dq {max(dq_refs)} != {expected_peak_dq}"

    # Verify simulated joint actually tracks the sine wave closely
    max_err = max(abs(r - a) for r, a in zip(q_refs, q_acts))
    assert max_err < 0.05, f"Sim tracking error too large: {max_err}"

    # Verify multi-joint + torque mode config
    multi_csv = tmp / "sim_multi.csv"
    multi_cfg = tmp / "sim_multi.yaml"
    multi_cfg.write_text(yaml.safe_dump({
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "targets": [
            {"joint_name": "waist_yaw_joint", "frequency_hz": 0.5, "amplitude_rad": 0.25, "center_rad": "auto"},
            {"joint_name": "r_arm_pitch_joint", "frequency_hz": 2.0, "amplitude_rad": 0.15, "center_rad": "auto"},
            {"joint_name": "l_arm_yaw_joint", "control_mode": "torque", "frequency_hz": 1.5, "amplitude_nm": 0.8},
        ],
        "ramp_duration_s": 0.0,
        "fade_in_s": 0.2,
        "duration_s": 2.5,
        "print_hz": 0.0,
        "log_csv": str(multi_csv),
    }), encoding="utf-8")
    res = run_bin(binary, ["--config", str(multi_cfg), "--sim-fast"])
    assert res.returncode == 0, f"Multi-joint sim failed:\n{res.stderr}"
    mrows = list(csv.DictReader(multi_csv.open(encoding="utf-8")))
    by_joint: dict[str, list[dict]] = {}
    for r in mrows:
        by_joint.setdefault(r["joint_name"], []).append(r)
    assert set(by_joint.keys()) == {"waist_yaw_joint", "r_arm_pitch_joint", "l_arm_yaw_joint"}
    # Check torque mode joint outputs 0.8 N*m peak feedforward torque
    tau_vals = [float(r["tau_ff_nm"]) for r in by_joint["l_arm_yaw_joint"] if float(r["time_s"]) > 0.3]
    assert abs(max(tau_vals) - 0.8) < 1e-2 and abs(min(tau_vals) + 0.8) < 1e-2
    print("[PASS] simulation tracking (single, ramp+sine, multi-joint, torque mode)")


def test_hot_reload_in_sim(binary: Path, tmp: Path) -> None:
    cfg_path = tmp / "hot_reload.yaml"
    csv_path = tmp / "hot_reload.csv"
    cfg_data = {
        "robot_config": str(THIRD_EFFORT_CONFIG),
        "urdf_path": str(URDF_PATH),
        "joint_name": "waist_yaw_joint",
        "frequency_hz": 1.0,
        "amplitude_rad": 0.20,
        "center_rad": "auto",
        "fade_in_s": 0.2,
        "duration_s": 0.0,
        "hot_reload": True,
        "print_hz": 0.0,
        "log_csv": str(csv_path),
    }
    cfg_path.write_text(yaml.safe_dump(cfg_data), encoding="utf-8")

    proc = subprocess.Popen(
        [str(binary), "--config", str(cfg_path), "--sim"],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        time.sleep(0.8)
        # Modify config on disk to a different joint, frequency, and amplitude
        cfg_data["joint_name"] = "l_elbow_pitch_joint"
        cfg_data["frequency_hz"] = 2.0
        cfg_data["amplitude_rad"] = 0.30
        cfg_path.write_text(yaml.safe_dump(cfg_data), encoding="utf-8")
        time.sleep(1.2)
    finally:
        proc.send_signal(signal.SIGINT)
        stdout, stderr = proc.communicate(timeout=5.0)

    assert proc.returncode == 0, f"Hot reload run failed: {stderr}"
    assert "[HOT-RELOAD] Applied updated sine_config smoothly." in stdout, stdout
    rows = list(csv.DictReader(csv_path.open(encoding="utf-8")))
    joints_seen = {r["joint_name"] for r in rows}
    assert joints_seen == {"waist_yaw_joint", "l_elbow_pitch_joint"}, f"Expected both joints, got {joints_seen}"
    print("[PASS] live hot-reload switching joint, frequency, and amplitude")


def test_virtual_5can_real_hardware_path(binary: Path, tmp: Path) -> None:
    boards = VirtualCanBoards()
    boards.start()
    try:
        robot_cfg = yaml.safe_load(THIRD_EFFORT_CONFIG.read_text(encoding="utf-8"))
        robot_cfg["can_ports"] = {bus: boards.devices[bus] for bus in sorted(BUSES)}
        robot_cfg_path = tmp / "virtual_minione.yaml"
        robot_cfg_path.write_text(yaml.safe_dump(robot_cfg, sort_keys=False), encoding="utf-8")

        sine_cfg_path = tmp / "virtual_sine.yaml"
        csv_path = tmp / "virtual_real.csv"
        sine_cfg_path.write_text(yaml.safe_dump({
            "robot_config": str(robot_cfg_path),
            "urdf_path": str(URDF_PATH),
            "joint_name": "l_elbow_pitch_joint",  # CAN 4, ID 4
            "frequency_hz": 2.0,
            "amplitude_rad": 0.25,
            "center_rad": "auto",
            "kp": 20.0,
            "kd": 1.0,
            "other_joints_mode": "zero_torque",
            "control_hz": 250.0,
            "ramp_duration_s": 0.0,
            "fade_in_s": 0.2,
            "duration_s": 1.2,
            "print_hz": 0.0,
            "log_csv": str(csv_path),
        }), encoding="utf-8")

        res = run_bin(binary, ["--config", str(sine_cfg_path)], timeout=15.0)
        assert res.returncode == 0, f"Virtual 5-CAN real run failed:\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}"
        assert "Stopped cleanly" in res.stdout

        # CAN 4, ID 4 is l_elbow_pitch_joint: must have oscillating positive & negative torque commands
        elbow_torques = boards.torque_history.get((4, 4), [])
        assert len(elbow_torques) > 100, f"Too few torque frames received: {len(elbow_torques)}"
        assert max(elbow_torques) > 0.3 and min(elbow_torques) < -0.3, (
            f"Expected sinusoidal torque on l_elbow_pitch_joint, got min={min(elbow_torques)}, max={max(elbow_torques)}"
        )

        # Unexcited joint (waist_yaw_joint on CAN 1 ID 1) with zero_torque mode must receive ~0 torque
        waist_torques = boards.torque_history.get((1, 1), [])
        assert len(waist_torques) > 100
        assert max(abs(t) for t in waist_torques) < 1e-6, f"Expected 0 torque on waist, got {max(abs(t) for t in waist_torques)}"

        # All 5 CAN buses must have received STOP frames (0x85) on clean exit
        assert boards.stops == set(BUSES.keys()), f"Missing STOP frames on buses: {set(BUSES.keys()) - boards.stops}"

        # CSV should record target & actual feedback
        rows = list(csv.DictReader(csv_path.open(encoding="utf-8")))
        assert len(rows) > 150
        print(
            f"[PASS] virtual 5-CAN real path ({len(elbow_torques)} CAN frames, "
            f"tau=[{min(elbow_torques):+.2f}, {max(elbow_torques):+.2f}] N*m, STOP verified on all 5 buses)"
        )
    finally:
        boards.close()


def main() -> int:
    binary = find_binary()
    print(f"Testing binary: {binary}")
    with tempfile.TemporaryDirectory(prefix="minione_joint_sine_test_") as tmp_dir:
        tmp = Path(tmp_dir)
        test_dry_run_and_all_21_joints(binary)
        test_validation_errors(binary, tmp)
        test_sim_position_and_multi_joint(binary, tmp)
        test_hot_reload_in_sim(binary, tmp)
        test_virtual_5can_real_hardware_path(binary, tmp)
    print("ALL joint_sine TESTS PASSED!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
