#!/usr/bin/env python3

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET


SDK = Path(__file__).resolve().parents[1]
REPO = SDK.parent


def add_ramps(world):
    for name, x, z, pitch in (
        ("ramp_up", 3.0, 0.15, -0.15),
        ("platform", 5.0, 0.30, 0.0),
        ("ramp_down", 7.0, 0.15, 0.15),
    ):
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = f"{x} 0 {z} 0 {pitch} 0"
        link = ET.SubElement(model, "link", name="track")
        for kind in ("collision", "visual"):
            surface = ET.SubElement(link, kind, name="track")
            box = ET.SubElement(ET.SubElement(surface, "geometry"), "box")
            ET.SubElement(box, "size").text = "2.02 2 0.04"
            if kind == "visual":
                material = ET.SubElement(surface, "material")
                ET.SubElement(material, "ambient").text = "0.29 0.39 0.48 1"
                ET.SubElement(material, "diffuse").text = "0.29 0.39 0.48 1"


def add_contacts(model):
    for side, name in (("left", "l_ankle_roll_link"), ("right", "r_ankle_roll_link")):
        foot = model.find(f"link[@name='{name}']")
        collision = foot.find("collision") if foot is not None else None
        if collision is None:
            raise ValueError(f"foot collision is missing on {name}")
        sensor = ET.SubElement(foot, "sensor", name=f"{side}_foot_contact", type="contact")
        ET.SubElement(sensor, "always_on").text = "true"
        ET.SubElement(sensor, "update_rate").text = "100"
        contact = ET.SubElement(sensor, "contact")
        ET.SubElement(contact, "collision").text = collision.attrib["name"]


def add_motor_inertia(model, limits_file):
    with limits_file.open(encoding="utf-8") as stream:
        actuators = json.load(stream)["joints"]
    for joint in model.findall("joint"):
        name = joint.attrib["name"]
        if name not in actuators:
            continue
        # DART does not expose a joint armature in SDF. Approximate its effect
        # with the same additional moment about each axis of the child link.
        armature = actuators[name]["armature_kg_m2"]
        child = joint.findtext("child")
        inertia = model.find(f"./link[@name='{child}']/inertial/inertia")
        if inertia is None or not math.isfinite(armature) or armature < 0:
            raise ValueError(f"invalid motor inertia for {name}")
        for axis in ("ixx", "iyy", "izz"):
            moment = inertia.find(axis)
            moment.text = str(float(moment.text) + armature)


def create_world(gz, options, folder):
    urdf = REPO / "assets/robot/Minione/urdf/Minione_21dof.urdf"
    robot = ET.parse(urdf)
    for mesh in robot.findall(".//mesh"):
        mesh_path = (urdf.parent / mesh.attrib["filename"]).resolve(strict=True)
        mesh.attrib["filename"] = mesh_path.as_uri()
    urdf_path = folder / urdf.name
    robot.write(urdf_path, encoding="unicode")

    rendered = subprocess.run([gz, "sdf", "-p", str(urdf_path)], check=True, stdout=subprocess.PIPE, text=True)
    model = ET.fromstring(rendered.stdout).find("model")
    if model is None:
        raise ValueError("Gazebo did not convert the Minione URDF to an SDF model")
    model.set("name", "minione")
    add_motor_inertia(model, options.simulation_limits)
    model_pose = model.find("pose")
    if model_pose is None:
        model_pose = ET.Element("pose")
        model.insert(0, model_pose)
    # Supine, front (+X) facing up. Only explicit test modes start upright.
    model_pose.text = ("0 0 0.080 0 -1.5707963267948966 0" if options.start_grounded
                       else f"0 0 {options.spawn_height} 0 0 0")
    if options.fixed_base:
        joint = ET.SubElement(model, "joint", name="sim_base_fixture", type="fixed")
        ET.SubElement(joint, "parent").text = "world"
        ET.SubElement(joint, "child").text = "base_link"
    add_contacts(model)

    plugin = ET.SubElement(model, "plugin", filename=str(options.plugin), name="minione::GazeboSystem")
    ET.SubElement(plugin, "startup_status").text = str(folder / "startup.txt")
    ET.SubElement(plugin, "stance_config").text = str(SDK / "sim/standing.yaml")
    for key in ("robot_config", "policy_config", "model", "mode", "delay_ms", "policy_period_ms",
                "sine_joint", "topic_prefix", "log", "joystick_device", "stand_config"):
        value = getattr(options, key)
        if value is not None:
            name = {"model": "model_path", "log": "log_path"}.get(key, key)
            ET.SubElement(plugin, name).text = str(value)
    if options.match_effort_limits:
        ET.SubElement(plugin, "match_effort_limits").text = "true"
    if options.start_grounded:
        ET.SubElement(plugin, "start_grounded").text = "true"
        ET.SubElement(plugin, "spawn_height").text = str(options.spawn_height)

    world = ET.parse(SDK / "sim/minione_world.sdf")
    scene = world.find("world")
    shortcuts = scene.find("./gui/plugin[@filename='MinioneShortcuts']")
    if options.headless:
        scene.find("gui").remove(shortcuts)
    else:
        ET.SubElement(shortcuts, "lift_topic").text = options.topic_prefix + "/lift"
    if options.terrain == "ramps":
        add_ramps(scene)
    scene.append(model)
    world_path = folder / "minione.sdf"
    ET.indent(world, space="  ")
    world.write(world_path, encoding="unicode", xml_declaration=True)
    return world_path


def stop_process(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def rviz_environment():
    # ROS and Gazebo can use different Python, Qt and protobuf installations.
    result = subprocess.run(
        ["bash", "-ec", 'source "$1"; minione_workspace_env >&2; env -0',
         "minione-rviz", SDK / "scripts/environment.sh"],
        check=True, stdout=subprocess.PIPE,
    )
    env = dict(os.fsdecode(item).split("=", 1) for item in result.stdout.split(b"\0") if item)
    env["ROS_LOCALHOST_ONLY"] = "1"
    env["ROS_DOMAIN_ID"] = os.environ.get("MINIONE_SIM_ROS_DOMAIN_ID", "107")
    return env


def run_simulator(command, startup, env, options):
    ros = rviz_environment() if options.rviz else None
    with ExitStack() as stack:
        def start(args, **kwargs):
            child = subprocess.Popen(args, start_new_session=True, **kwargs)
            stack.callback(stop_process, child)
            return child

        process = start(command, env=env)
        deadline = time.monotonic() + 30
        while time.monotonic() < deadline:
            status = startup.read_text().strip() if startup.exists() else ""
            if status == "ready":
                break
            if status.startswith("error:"):
                raise ValueError(status.removeprefix("error:").strip())
            if process.poll() is not None:
                raise ValueError(f"Gazebo exited before the Minione plugin loaded (status {process.returncode})")
            time.sleep(0.05)
        else:
            raise ValueError("timed out waiting for the Minione plugin to load")
        if not ros:
            return process.wait()

        topic = options.topic_prefix + "/joint_states"
        print(f"Minione RViz: {topic} -> ROS_DOMAIN_ID={ros['ROS_DOMAIN_ID']}", flush=True)
        # Pass only JSON across the two environments. No ROS commands go to Gazebo.
        echo = start([command[0], "topic", "-e", "--json-output", "-t", topic],
                     env=env, stdout=subprocess.PIPE)
        with echo.stdout:
            bridge = start(["python3", SDK / "sim/rviz_bridge.py"], env=ros, stdin=echo.stdout)
        view = start(["ros2", "launch", "minione_sdk", "view_minione.launch.py",
                      "gazebo:=true", "close_with_rviz:=true"], env=ros)
        while process.poll() is None:
            if view.poll() is not None or bridge.poll() is not None or echo.poll() is not None:
                print("Minione RViz exited. Gazebo is still running.", file=sys.stderr)
                for child in (view, bridge, echo):
                    stop_process(child)
                break
            time.sleep(0.2)
        return process.wait()


def main():
    parser = argparse.ArgumentParser(description="Run the Minione Gazebo Harmonic simulation")
    parser.add_argument("--build-dir", type=Path, default=REPO / "build/minione-gazebo")
    parser.add_argument("--plugin", type=Path, help="path to libminione_gazebo.so")
    parser.add_argument("--robot-config", type=Path, default=SDK / "config/minione.yaml")
    parser.add_argument("--mode", choices=("hold", "sine", "policy"),
                        help="controller mode (default: lie on ground until lifted, then wait for INIT)")
    joystick = parser.add_mutually_exclusive_group()
    joystick.add_argument("--joystick", dest="joystick_device", default="/dev/input/js0",
                          help="Linux joystick path (default: /dev/input/js0)")
    joystick.add_argument("--no-joystick", dest="joystick_device", action="store_const", const=None,
                          help="use only Gazebo transport commands")
    parser.add_argument("--policy-config", type=Path)
    parser.add_argument("--stand-config", type=Path, help="optional STAND pose and gains in policy YAML format")
    parser.add_argument("--no-record", action="store_true", help="disable automatic recording in logs/sim")
    parser.add_argument("--model", type=Path, help="Minione locomotion ONNX model")
    parser.add_argument("--delay-ms", type=float, default=9.0)
    parser.add_argument("--policy-period-ms", type=float, default=20.0)
    parser.add_argument("--sine-joint", default="waist_yaw_joint")
    parser.add_argument("--spawn-height", type=float, default=0.565)
    parser.add_argument("--terrain", choices=("flat", "ramps"), default="flat")
    parser.add_argument("--fixed-base", action="store_true")
    parser.add_argument("--match-effort-limits", action="store_true",
                        help="also apply the hardware YAML effort caps to simulated torque")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--rviz", action=argparse.BooleanOptionalAction,
                        help="show live simulation feedback in RViz (default: on unless --headless)")
    parser.add_argument("--paused", action="store_true")
    parser.add_argument("--iterations", type=int)
    parser.add_argument("--topic-prefix", default="/minione")
    parser.add_argument("--log", type=Path, help="new CSV path for joint and IMU diagnostics")
    options = parser.parse_args()
    if options.rviz is None:
        options.rviz = not options.headless
    options.plugin = options.plugin or options.build_dir / "minione-deploy/sim/libminione_gazebo.so"
    interactive = options.mode is None
    options.start_grounded = interactive and not options.fixed_base
    options.mode = options.mode or "hold"
    if (interactive or options.mode == "policy") and options.model is None and options.policy_config is None:
        options.model = SDK / "policy/policy.onnx"
        options.policy_config = SDK / "policy/locomotion.yaml"
    if ((interactive or options.mode == "policy") and options.model is None) or (
        options.model is not None and options.policy_config is None
    ):
        parser.error("--mode policy requires --model and --policy-config")
    if options.iterations is not None and options.iterations < 1:
        parser.error("--iterations must be positive")
    if options.iterations is not None and options.paused:
        parser.error("--iterations requires an unpaused simulation")
    if not 0 <= options.delay_ms <= 1000 or not 1 <= options.policy_period_ms <= 1000:
        parser.error("delay and policy period are outside their supported ranges")
    if not math.isfinite(options.spawn_height) or options.spawn_height <= 0:
        parser.error("--spawn-height must be finite and positive")
    if not options.topic_prefix.startswith("/") or options.topic_prefix.endswith("/"):
        parser.error("--topic-prefix must be an absolute topic prefix with no trailing slash")
    for attribute in ("plugin", "robot_config", "policy_config", "model", "stand_config"):
        value = getattr(options, attribute)
        if value is not None:
            if not value.is_file():
                parser.error(f"{attribute.replace('_', '-')} does not exist: {value}")
            setattr(options, attribute, value.resolve())
    if options.log is not None:
        options.log = options.log.resolve()
        if options.log.exists() or not options.log.parent.is_dir():
            parser.error("--log requires a new file under an existing directory")
    options.simulation_limits = options.build_dir.resolve() / "minione-deploy/simulation_limits.json"
    if not options.simulation_limits.is_file():
        parser.error("simulation_limits.json is missing; run ./build.sh sim")
    gz = shutil.which("gz")
    if gz is None:
        parser.error("gz was not found. Activate a Gazebo Harmonic environment")

    env = dict(os.environ)
    env["MINIONE_RECORD_DIR"] = "" if options.no_record else str(REPO / "logs/sim")
    if not options.headless:
        gui_plugins = options.build_dir.resolve() / "minione-deploy/sim"
        if not (gui_plugins / "libMinioneShortcuts.so").is_file():
            parser.error("MinioneShortcuts is missing; run ./build.sh sim")
        env["GZ_GUI_PLUGIN_PATH"] = os.pathsep.join(
            value for value in (str(gui_plugins), env.get("GZ_GUI_PLUGIN_PATH")) if value
        )
    with tempfile.TemporaryDirectory(prefix="minione-gazebo-") as tmp:
        try:
            folder = Path(tmp)
            world_path = create_world(gz, options, folder)
            command = [gz, "sim", "-v", "3"]
            if options.headless:
                command.append("-s")
            if not options.paused:
                command.append("-r")
            if options.iterations is not None:
                command += ["--iterations", str(options.iterations)]
            return run_simulator(command + [str(world_path)], folder / "startup.txt", env, options)
        except (OSError, subprocess.CalledProcessError, ET.ParseError, ValueError) as error:
            parser.exit(1, f"minione gazebo: {error}\n")
        except KeyboardInterrupt:
            return 130


if __name__ == "__main__":
    # Background shells may ignore SIGINT. Children need it for orderly shutdown.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    raise SystemExit(main())
