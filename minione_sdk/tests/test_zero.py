#!/usr/bin/env python3
"""Virtual-5-CAN test for minione_zero verifying software zero_rad calibration without touching motor hardware zero."""

from __future__ import annotations

import math
import os
from pathlib import Path
import pty
import selectors
import struct
import subprocess
import sys
import tempfile
import threading
import tty

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
MINIONE_YAML = REPO_ROOT / "minione_sdk" / "config" / "minione.yaml"
BUSES = {1: 1, 2: 6, 7: 6, 4: 4, 5: 4}
ALLOWED_READONLY_MODES = {1, 2, 4, 20, 21, 22}


def find_binary() -> Path:
    for candidate in (
        REPO_ROOT / "build" / "minione-deploy" / "minione_zero",
        REPO_ROOT / "build" / "deployment" / "install" / "minione_sdk" / "lib" / "minione_sdk" / "minione_zero",
    ):
        if candidate.is_file() and os.access(candidate, os.X_OK):
            return candidate
    raise FileNotFoundError("minione_zero binary not found; run ./build.sh core first")


def crc8(data: bytes) -> int:
    value = 255
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8C if value & 1 else 0)
    return value


def packet(mode: int, body: bytes) -> bytes:
    body = bytes(3) + body
    header = struct.pack("<BH", mode, len(body))
    return b"\xf7" + header + bytes((crc8(header), crc8(body))) + body


class ReadOnlyCheckedBoards:
    """Mock 5 CAN boards that strictly fail if ANY hardware-zero-reset or motion command is ever sent."""

    def __init__(self, positions: dict[tuple[int, int], float], velocities: dict[tuple[int, int], float] | None = None):
        self.selector = selectors.DefaultSelector()
        self.devices: dict[int, str] = {}
        self.fds: list[int] = []
        self.buffers: dict[int, bytearray] = {}
        self.positions = dict(positions)
        self.velocities = dict(velocities or {})
        self.seen_modes: set[int] = set()
        self.forbidden_modes: list[tuple[int, int]] = []
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        for bus in BUSES:
            master, slave = pty.openpty()
            tty.setraw(slave)
            self.fds.extend([master, slave])
            self.devices[bus] = os.ttyname(slave)
            self.selector.register(master, selectors.EVENT_READ, bus)
            self.buffers[bus] = bytearray()

    def start(self) -> None:
        self.thread.start()

    def close(self) -> None:
        self.done.set()
        self.thread.join(timeout=2.0)
        self.selector.close()
        for fd in self.fds:
            try:
                os.close(fd)
            except OSError:
                pass

    def _respond(self, bus: int, mode: int) -> bytes:
        ids = range(1, BUSES[bus] + 1)
        if mode == 1:
            return packet(mode, bytes((3, 0, 6, 0)))
        if mode in (2, 4):
            return packet(mode, b"\x01")
        if mode == 21:
            return packet(mode, b"".join(bytes((m, 8, 6, 0)) for m in ids))
        if mode == 22:
            return packet(mode, b"".join(struct.pack("<BB20s", m, 4, b"mock") for m in ids))
        samples = [
            struct.pack(
                "<BBBhhh",
                m,
                0,
                0,
                round(self.positions.get((bus, m), 0.0) * 10000.0 / math.tau),
                round(self.velocities.get((bus, m), 0.0) * 4000.0 / math.tau),
                0,
            )
            for m in ids
        ]
        return packet(20, b"\x0b" + b"".join(samples))

    def _run(self) -> None:
        while not self.done.is_set():
            for key, _ in self.selector.select(0.01):
                bus = key.data
                try:
                    data = os.read(key.fd, 8192)
                except OSError:
                    continue
                buf = self.buffers[bus]
                buf.extend(data)
                while len(buf) >= 6:
                    lead, mode, size, hcrc, bcrc = struct.unpack_from("<BBHBB", buf)
                    if len(buf) < size + 6:
                        break
                    assert lead == 0xF7 and hcrc == crc8(buf[1:4]) and bcrc == crc8(buf[6:6 + size])
                    self.seen_modes.add(mode)
                    if mode not in ALLOWED_READONLY_MODES:
                        self.forbidden_modes.append((bus, mode))
                    del buf[:size + 6]
                    os.write(key.fd, self._respond(bus, mode))


def make_test_yaml(dst: Path, devices: dict[int, str]) -> None:
    text = MINIONE_YAML.read_text(encoding="utf-8")
    port_map = ", ".join(f"{b}: '{devices[b]}'" for b in sorted(BUSES))
    updated = text.replace(
        "can_ports: {1: auto, 2: auto, 4: auto, 5: auto, 7: auto}",
        f"can_ports: {{{port_map}}}",
    )
    dst.write_text(updated, encoding="utf-8")


def main() -> int:
    binary = find_binary()
    positions = {}
    for bus, count in BUSES.items():
        for mid in range(1, count + 1):
            positions[(bus, mid)] = round(0.1 * bus + 0.03 * mid, 4)

    with tempfile.TemporaryDirectory(prefix="minione_zero_test_") as tmp_dir:
        tmp = Path(tmp_dir)
        boards = ReadOnlyCheckedBoards(positions)
        boards.start()
        try:
            cfg_path = tmp / "minione.yaml"
            make_test_yaml(cfg_path, boards.devices)
            original_text = cfg_path.read_text(encoding="utf-8")

            # 1. Read-only mode must not edit YAML and must not send any hardware zero reset
            res = subprocess.run([str(binary), str(cfg_path), "7"], text=True, capture_output=True, timeout=15)
            assert res.returncode == 0, f"Read-only failed:\n{res.stderr}\n{res.stdout}"
            assert cfg_path.read_text(encoding="utf-8") == original_text
            assert not boards.forbidden_modes, f"Forbidden hardware commands sent: {boards.forbidden_modes}"
            print("[PASS] read-only query leaves YAML and motor hardware zero untouched")

            # 2. Apply on single CAN bus (CAN 7): updates only CAN 7 joints, preserves comments, no hardware reset
            res = subprocess.run([str(binary), str(cfg_path), "7", "--apply"], text=True, capture_output=True, timeout=15)
            assert res.returncode == 0, f"CAN 7 apply failed:\n{res.stderr}\n{res.stdout}"
            assert not boards.forbidden_modes, f"Forbidden hardware commands sent: {boards.forbidden_modes}"
            text_after = cfg_path.read_text(encoding="utf-8")
            assert "# CAN 为逻辑编号" in text_after, "Comments were not preserved!"
            parsed = yaml.safe_load(text_after)
            for name, item in parsed["joints"].items():
                if item["can"] == 7:
                    expected = positions[(7, item["id"])]
                    assert abs(item["zero_rad"] - expected) < 1e-3, f"{name}: {item['zero_rad']} != {expected}"
                else:
                    assert item.get("zero_rad", 0.0) == 0.0, f"Unselected joint {name} was modified!"
            print("[PASS] CAN 7 --apply updates YAML zero_rad only, preserves comments, zero hardware writes")

            # 3. Apply on single joint by name (l_elbow_pitch_joint -> CAN 4 ID 4)
            res = subprocess.run(
                [str(binary), str(cfg_path), "l_elbow_pitch_joint", "--apply"],
                text=True, capture_output=True, timeout=15,
            )
            assert res.returncode == 0, f"Single-joint apply failed:\n{res.stderr}\n{res.stdout}"
            assert not boards.forbidden_modes, f"Forbidden hardware commands sent: {boards.forbidden_modes}"
            parsed = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
            assert abs(parsed["joints"]["l_elbow_pitch_joint"]["zero_rad"] - positions[(4, 4)]) < 1e-3
            assert parsed["joints"]["l_arm_pitch_joint"].get("zero_rad", 0.0) == 0.0
            print("[PASS] single-joint --apply updates only that joint's zero_rad")

            # 4. Apply on all 21 joints (including updating previously written zero_rad values)
            positions[(7, 1)] = -0.45
            boards.positions[(7, 1)] = -0.45
            res = subprocess.run([str(binary), str(cfg_path), "all", "--apply"], text=True, capture_output=True, timeout=20)
            assert res.returncode == 0, f"all apply failed:\n{res.stderr}\n{res.stdout}"
            assert not boards.forbidden_modes, f"Forbidden hardware commands sent: {boards.forbidden_modes}"
            parsed = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
            for name, item in parsed["joints"].items():
                expected = positions[(item["can"], item["id"])]
                assert abs(item["zero_rad"] - expected) < 1e-3, f"{name}: {item['zero_rad']} != {expected}"
            print("[PASS] all --apply updates all 21 joints' zero_rad without touching motor hardware zero")

            # 5. Moving axis must fail cleanly and leave YAML unchanged
            before_fail = cfg_path.read_text(encoding="utf-8")
            boards.velocities[(1, 1)] = 0.25
            res = subprocess.run(
                [str(binary), str(cfg_path), "waist_yaw_joint", "--apply"],
                text=True, capture_output=True, timeout=15,
            )
            assert res.returncode != 0 and "moving axis" in res.stderr
            assert cfg_path.read_text(encoding="utf-8") == before_fail
            assert not boards.forbidden_modes
            print("[PASS] moving axis rejected safely without modifying YAML or hardware")

            # 6. Verify hardware.lock mutual exclusion for recalibrate_zero.sh, minione_zero, and minione_state
            lock_path = REPO_ROOT / "build" / "deployment" / "hardware.lock"
            lock_path.parent.mkdir(parents=True, exist_ok=True)
            holder = subprocess.Popen(["flock", "-n", "-F", str(lock_path), "sleep", "10"])
            try:
                # Give flock a moment to acquire the lock
                import time
                time.sleep(0.1)
                state_bin = REPO_ROOT / "build" / "minione-deploy" / "minione_state"
                recal_sh = REPO_ROOT / "minione_sdk" / "scripts" / "recalibrate_zero.sh"

                r_sh = subprocess.run([str(recal_sh), str(cfg_path), "7"], text=True, capture_output=True, timeout=10)
                assert r_sh.returncode != 0 and "硬件串口锁" in r_sh.stderr, r_sh.stderr

                r_zero = subprocess.run([str(binary), str(cfg_path), "7"], text=True, capture_output=True, timeout=10)
                assert r_zero.returncode != 0 and "hardware lock" in r_zero.stderr, r_zero.stderr

                r_state = subprocess.run([str(state_bin), str(cfg_path)], text=True, capture_output=True, timeout=10)
                assert r_state.returncode != 0 and "hardware lock" in r_state.stderr, r_state.stderr

                # Offline --check-config must still work even while hardware.lock is held
                r_chk = subprocess.run([str(state_bin), "--check-config", str(cfg_path)], text=True, capture_output=True, timeout=10)
                assert r_chk.returncode == 0, r_chk.stderr
            finally:
                holder.terminate()
                holder.wait(timeout=5)
            # After holder exits, recalibrate_zero.sh (which locks & execs minione_zero) must succeed cleanly
            boards.velocities[(1, 1)] = 0.0
            r_ok = subprocess.run([str(recal_sh), str(cfg_path), "7"], text=True, capture_output=True, timeout=15)
            assert r_ok.returncode == 0, f"recalibrate_zero.sh failed after lock release:\n{r_ok.stderr}\n{r_ok.stdout}"
            print("[PASS] hardware.lock blocks recalibrate_zero.sh, minione_zero, and minione_state (while allowing --check-config)")
        finally:
            boards.close()

    print("ALL minione_zero SOFTWARE CALIBRATION TESTS PASSED!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
