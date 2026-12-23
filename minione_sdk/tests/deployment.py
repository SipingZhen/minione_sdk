"""Run minione_node against five virtual boards and a synthetic ROS IMU."""
import csv
import math
import os
from pathlib import Path
import pty
import selectors
import signal
import struct
import subprocess
import tempfile
import threading
import time
import tty

import rclpy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger
import yaml

SDK = Path(__file__).resolve().parents[1]
BUSES = {1: 1, 2: 6, 7: 6, 4: 4, 5: 4}


def crc(data):
    value = 255
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x8c if value & 1 else 0)
    return value


def packet(mode, body):
    body = bytes(3) + body
    header = struct.pack("<BH", mode, len(body))
    return b"\xf7" + header + bytes((crc(header), crc(body))) + body


class Boards:
    def __init__(self):
        self.selector = selectors.DefaultSelector()
        self.devices = {}
        self.buffers = {}
        self.positions = {}
        self.velocities = {}
        self.torques = {}
        self.missing = None
        self.commands = set()
        self.stops = set()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        for bus in BUSES:
            master, slave = pty.openpty()
            tty.setraw(slave)
            self.devices[bus] = os.ttyname(slave)
            self.selector.register(master, selectors.EVENT_READ, bus)
            self.buffers[bus] = bytearray()

    def respond(self, bus, mode):
        ids = range(1, BUSES[bus] + 1)
        if mode == 1:
            return packet(mode, bytes((3, 0, 6, 0)))
        if mode in (2, 4):
            return packet(mode, b"\1")
        if mode == 21:
            return packet(mode, b"".join(bytes((m, 8, 6, 0)) for m in ids))
        if mode == 22:
            return packet(mode, b"".join(struct.pack("<BB20s", m, 4, b"mock") for m in ids))
        if mode == 0x82:
            self.commands.add(bus)
        elif mode == 0x85:
            self.stops.add(bus)
        elif mode != 20:
            raise ValueError(f"unexpected board command {mode}")
        samples = [struct.pack("<BBBhhh", m, 0, 0, round(self.positions.get((bus, m), 0)
                              * 10000 / math.tau), self.velocities.get((bus, m), 0), 123) for m in ids
                   if (bus, m) != self.missing]
        return packet(20, b"\x0b" + b"".join(samples))

    def run(self):
        while not self.done.is_set():
            for key, _ in self.selector.select(0.01):
                buf = self.buffers[key.data]
                buf.extend(os.read(key.fd, 8192))
                while len(buf) >= 6:
                    lead, mode, size, hcrc, bcrc = struct.unpack_from("<BBHBB", buf)
                    if len(buf) < size + 6:
                        break
                    assert lead == 0xf7 and hcrc == crc(buf[1:4]) and bcrc == crc(buf[6:6+size])
                    if mode == 0x82:
                        self.torques[key.data] = struct.unpack_from(f"<{BUSES[key.data]}h", buf, 8)
                    if mode == 0x85:
                        # The two control header bytes precede one stop bit per motor slot.
                        assert buf[8:6+size] == bytes([1]) * BUSES[key.data], "incomplete STOP frame"
                    del buf[:size+6]
                    os.write(key.fd, self.respond(key.data, mode))


def check_models(program, config, folder, env):
    # Append a short ModelProto.metadata_props string entry to a temporary copy.
    # These tests exercise the actual loader without adding a Python ONNX dependency.
    model = (SDK / "policy/policy.onnx").read_bytes()
    def with_frame(frame):
        entry = b"\x0a\x09imu_frame\x12" + bytes([len(frame)]) + frame
        return model + b"\x72" + bytes([len(entry)]) + entry

    path = folder / "check.onnx"
    for data, valid, expected in [
        (with_frame(b"waist_yaw_link"), True, "policy=waist_yaw_link"),
        (with_frame(b"unknown"), False, "unsupported ONNX imu_frame"),
        (model.replace(b"joint_stiffness", b"joint_stiffnesX"), False, "joint_stiffness is required"),
        (model.replace(b"263.000,263.000", b"-03.000,263.000"), False, "invalid ONNX joint_stiffness"),
    ]:
        path.write_bytes(data)
        result = subprocess.run([program, "--ros-args", "-p", "check_only:=true", "-p", f"config:={config}",
                                 "-p", f"policy_config:={SDK}/policy/locomotion.yaml",
                                 "-p", f"policy_model:={path}", "-p", "imu_frame:=waist_yaw_link"],
                                env=env, text=True, capture_output=True, timeout=10)
        assert (result.returncode == 0) == valid and expected in result.stdout + result.stderr, result
    print("ONNX frame and parameter checks passed")


def test(folder):
    hardware = Boards()
    config = yaml.safe_load((SDK / "config/minione.yaml").read_text())
    config.update(can_ports=hardware.devices, ankle_mode="direct")
    joints = config["joints"]
    for joint in joints.values():
        joint["max_effort_nm"] = 3
        if joint["can"] not in hardware.devices:
            raise RuntimeError("test expects exactly the virtual buses")
    joints["waist_yaw_joint"].update(direction=-1, ratio=2)
    policy = SDK / "policy/locomotion.yaml"
    run = yaml.safe_load(policy.read_text())["run"]
    stand = {(joints[name]["can"], joints[name]["id"]): angle
             for name, angle in zip(run["joint_names"], run["default_joint_pos"])}
    # These values must not override the model. Replay uses the same effective parameters.
    policy = folder / "mismatch.yaml"
    for key in ("action_scale", "joint_stiffness", "joint_damping"):
        run[key][0] *= 2
    policy.write_text(yaml.safe_dump({"run": run}))
    path = folder / "test.yaml"
    path.write_text(yaml.safe_dump(config, sort_keys=False))
    env = dict(os.environ, MINIONE_RECORD_DIR=str(folder / "sessions"), MINIONE_STAND_CONFIG="",
               MINIONE_CAN_PORTS=yaml.safe_dump(hardware.devices))
    node = rclpy.create_node("minione_offline_test")
    observed = {}
    for topic, cls in [("control_state", String), ("motor_states", JointState), ("/joint_states", JointState)]:
        node.create_subscription(cls, topic if topic.startswith("/") else "/minione/" + topic,
                                 lambda msg, key=topic: observed.update({key: msg}), 5)
    for topic in ("rl_observation", "rl_action", "rl_action_raw"):
        node.create_subscription(Float64MultiArray, "/minione/" + topic,
                                 lambda msg, key=topic: observed.update({key: msg}), rclpy.qos.qos_profile_sensor_data)
    node.create_subscription(String, "/minione/last_fault", lambda m: observed.update(fault=m), 1)
    pub = node.create_publisher(Imu, "/imu/data", 1)
    imu = Imu()
    imu.header.frame_id = "waist_yaw_link"
    imu.orientation.w = 1.
    def send_imu():
        imu.header.stamp = node.get_clock().now().to_msg()
        pub.publish(imu)
    timer = node.create_timer(0.01, send_imu)
    program = Path(os.environ["MINIONE_DEPLOY_BUILD"]) / "install/minione_sdk/lib/minione_sdk/minione_node"
    check_models(program, path, folder, env)
    hardware.thread.start()
    child = subprocess.Popen([program, "--ros-args", "-p", f"config:={path}",
                              "-p", f"policy_config:={policy}", "-p", f"policy_model:={SDK}/policy/policy.onnx",
                              "-p", "imu_frame:=waist_yaw_link", "-p", "stand_duration_ms:=400"], env=env)

    def wait(condition, seconds=5):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > deadline or child.poll() is not None or not hardware.thread.is_alive():
                raise RuntimeError(f"timeout, last state {observed.get('control_state')}")
            rclpy.spin_once(node, timeout_sec=0.02)

    def state(text):
        wait(lambda: text in observed.get("control_state", String()).data, 12)

    def request(name, success=True, enable=True):
        service = SetBool if name == "set_policy_enabled" else Trigger
        client = node.create_client(service, "/minione/" + name)
        assert client.wait_for_service(timeout_sec=2)
        result = client.call_async(service.Request(data=enable) if service == SetBool else service.Request())
        wait(result.done)
        assert result.result().success == success, result.result().message
        node.destroy_client(client)

    try:
        state("waiting for 7")
        wait(lambda: all(len(observed.get(key, JointState()).name) == 21
                         for key in ("motor_states", "/joint_states")))
        assert abs(observed["motor_states"].effort[0] - 1.23) < 1e-5
        assert abs(observed["/joint_states"].effort[0] + 2.46) < 1e-5
        request("set_policy_enabled", False)
        assert not hardware.commands
        request("confirm_zero")
        request("stand", False)
        state("INIT ready")
        request("stand")
        hardware.positions = stand.copy()
        state("STAND ready")
        # Past the initial arrival deadline a brief deviation only withdraws readiness.
        end = time.monotonic() + 3.2
        wait(lambda: time.monotonic() >= end)
        hardware.positions[1, 1] = -0.08
        state("STAND verifying")
        request("set_policy_enabled", False)
        hardware.positions[1, 1] = 0
        state("STAND ready")
        assert not hardware.stops
        request("set_policy_enabled")
        state("POLICY")
        assert hardware.commands == set(BUSES)
        wait(lambda: all(k in observed for k in ("rl_observation", "rl_action", "rl_action_raw")))
        assert len(observed["rl_action"].data) == len(observed["rl_action_raw"].data) == 21
        assert len(observed["rl_observation"].data) == 355
        # With direction=-1 and ratio=2 this is yaw=pi/4 and yaw rate=pi/2.
        hardware.positions[1, 1] = -math.pi / 2
        hardware.velocities[1, 1] = -2000
        imu.orientation.z, imu.orientation.w = math.sin(math.pi/8), math.cos(math.pi/8)
        imu.angular_velocity.x = math.sqrt(0.5)
        imu.angular_velocity.y = -math.sqrt(0.5)
        imu.angular_velocity.z = math.pi/2
        wait(lambda: all(abs(x - expected) < 1e-4 for x, expected in
                         zip(observed["rl_observation"].data[-68:-65], (1, 0, 0))))
        timer.cancel()
        wait(lambda: hardware.stops == set(BUSES))
        wait(lambda: "IMU" in observed.get("fault", String()).data)
        timer.reset()
        state("waiting for 7")
        # Exercise the same Request::Stop handler as Start during POLICY, with healthy sensors.
        hardware.positions.clear()
        hardware.velocities.clear()
        hardware.stops.clear()
        imu.orientation.z, imu.orientation.w = 0., 1.
        imu.angular_velocity.x = imu.angular_velocity.y = imu.angular_velocity.z = 0.
        # Do not rearm between resetting the timer and its first fresh IMU sample.
        send_imu()
        wait(lambda: all(abs(q) < 1e-5 for q in observed["/joint_states"].position))
        request("confirm_zero")
        state("INIT ready")
        request("stand")
        hardware.positions = stand.copy()
        state("STAND ready")
        hardware.commands.clear()
        request("set_policy_enabled")
        state("POLICY")
        wait(lambda: hardware.commands == set(BUSES))
        request("set_policy_enabled", enable=False)
        wait(lambda: hardware.stops == set(BUSES))
        hardware.commands.clear()
        end = time.monotonic() + 0.3
        wait(lambda: time.monotonic() >= end)
        assert not hardware.commands, "PD restarted after policy STOP"
        print("All 21 STOP slots received, no subsequent torque commands")
        child.send_signal(signal.SIGINT)
        child.wait(timeout=5)
        hardware.stops.clear()
        hardware.commands.clear()
        hardware.positions.clear()
        hardware.velocities.clear()
        # Exercise the built-in parallel transmissions on the external effort path.
        geometry = dict(crank_mm=32, half_width_mm=43.15, upper_height_mm=141,
                        lower_height_mm=78.5, max_actuator_effort_nm=[3, 3])
        config.update(ankle_mode="parallel", parallel_ankle={
            "left": dict(geometry, upper_slot="roll"), "right": dict(geometry, upper_slot="pitch")})
        path.write_text(yaml.safe_dump(config, sort_keys=False))
        hardware.missing = (2, 6)
        observed.clear()
        child = subprocess.Popen([program, "--ros-args", "-p", f"config:={path}",
                                  "-p", "allow_effort:=true"], env=dict(env, MINIONE_RECORD_DIR=""))
        effort = node.create_publisher(JointState, "/minione/effort_command", 1)
        enable = node.create_client(SetBool, "/minione/set_effort_enabled")
        wait(lambda: enable.service_is_ready() and effort.get_subscription_count() > 0)
        def authorize(value):
            reply = enable.call_async(SetBool.Request(data=value))
            wait(reply.done)
            return reply.result().success
        wait(lambda: len(observed.get("/joint_states", JointState()).name) == 19 and
             len(observed.get("motor_states", JointState()).name) == 20)
        assert not any(name.startswith("r_ankle") for name in observed["/joint_states"].name)
        assert not authorize(True)
        hardware.missing = None
        wait(lambda: len(observed["/joint_states"].name) == 21)
        msg = observed["/joint_states"]
        for side, sign in [("l", -1), ("r", 1)]:
            assert abs(msg.effort[msg.name.index(side + "_ankle_pitch_joint")] - sign*2.46) < 1e-5
            assert abs(msg.effort[msg.name.index(side + "_ankle_roll_joint")]) < 1e-5
        wait(lambda: authorize(True))
        command = JointState()
        command.name = list(joints)
        command.effort = [0.1] * len(joints)
        for side in ("l", "r"):
            command.effort[command.name.index(side + "_ankle_pitch_joint")] = 1.0
            command.effort[command.name.index(side + "_ankle_roll_joint")] = 43.15 / 32
        command.header.stamp = node.get_clock().now().to_msg()
        effort.publish(command)
        wait(lambda: hardware.commands == set(BUSES))
        # Right upper is ID 5, left upper is ID 6. Torque units are 0.01 Nm.
        assert hardware.torques[2][-2:] == (100, 0), hardware.torques
        assert hardware.torques[7][-2:] == (0, -100), hardware.torques
        wait(lambda: hardware.stops == set(BUSES))
        hardware.commands.clear()
        effort.publish(command)
        end = time.monotonic() + 0.10
        wait(lambda: time.monotonic() >= end)
        assert not hardware.commands
        assert not authorize(True)
        assert authorize(False) and authorize(True)
        effort.publish(command)
        end = time.monotonic() + 0.10
        wait(lambda: time.monotonic() >= end)
        assert not hardware.commands
        assert authorize(False) and authorize(True)
        command.header.stamp = node.get_clock().now().to_msg()
        effort.publish(command)
        wait(lambda: hardware.commands == set(BUSES))
        assert authorize(False)
    finally:
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
        child.wait(timeout=5)
        hardware.done.set()
        hardware.thread.join()
        node.destroy_node()
    session, = (folder / "sessions").iterdir()
    # Check the real ROS adapter's delivered targets, including the switch from INIT.
    # The test plant jumps directly to its final feedback, but the setpoint must not.
    with (session / "control.csv").open() as stream:
        motion = [(int(row["time_ns"]) / 1e9, float(row["l_arm_roll_joint/q_des"]))
                  for row in csv.DictReader(stream) if row["stage"] == "STAND" and row["active"] == "1"]
    goal = stand[joints["l_arm_roll_joint"]["can"], joints["l_arm_roll_joint"]["id"]]
    assert len(motion) > 100 and abs(motion[0][1]) < 0.015
    assert abs(motion[-1][1] - goal) < 1e-6
    for fraction in (0.25, 0.5, 0.75):
        target_time = motion[0][0] + 0.4 * fraction
        sample_time, value = min(motion, key=lambda sample: abs(sample[0] - target_time))
        assert abs(sample_time - target_time) < 0.025 and abs(value - fraction * goal) < 0.015
    subprocess.run([program.with_name("minione_replay"), session], check=True)
    actions = session / "policy.csv"
    rows = actions.read_text().splitlines()
    assert len(rows) > 1
    first = rows[1].split(",")
    first[-1] = str(float(first[-1]) + 1)
    rows[1] = ",".join(first)
    actions.write_text("\n".join(rows) + "\n")
    corrupt = subprocess.run([program.with_name("minione_replay"), session], capture_output=True, text=True)
    assert corrupt.returncode and "replay mismatch" in corrupt.stderr
    print("Virtual 21-axis deployment passed")


if __name__ == "__main__":
    os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="109")
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as tmp:
            test(Path(tmp))
    finally:
        rclpy.shutdown()
