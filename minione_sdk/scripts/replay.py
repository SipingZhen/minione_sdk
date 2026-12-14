"""Validate the recorded inference and PD streams, optionally display joint feedback."""
import argparse
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]


def frames(folder):
    with (folder / "joints.csv").open() as stream:
        names = [row["joint"] for row in csv.DictReader(stream)]
    previous = None
    elapsed = 0
    # Downsample only for display. The C++ validator processes every frame.
    with (folder / "control.csv").open() as stream:
        rows = csv.reader(stream)
        next(rows)
        for row in rows:
            stamp = int(row[0])
            if previous is not None:
                if previous <= stamp < previous + 20_000_000:
                    continue
                elapsed += stamp - previous if stamp >= previous else 20_000_000
            previous = stamp
            yield elapsed, names, row


def display(folder, speed, once):
    os.environ["ROS_DOMAIN_ID"] = os.getenv("MINIONE_REPLAY_ROS_DOMAIN_ID", "108")
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState
    from tf2_ros import TransformBroadcaster

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("minione_replay")
    clock_pub = node.create_publisher(Clock, "/clock", 1)
    joint_pub = node.create_publisher(JointState, "/joint_states", 1)
    transforms = TransformBroadcaster(node)
    view = subprocess.Popen(["ros2", "launch", "minione_sdk", "view_minione.launch.py",
                             "hardware:=false", "gazebo:=true", "close_with_rviz:=true"],
                            start_new_session=True)
    try:
        deadline = time.monotonic() + 25
        while not joint_pub.get_subscription_count() or not node.count_subscribers("/tf"):
            if view.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("RViz or robot_state_publisher did not start")
            time.sleep(0.1)
        start = time.monotonic()
        for elapsed, names, row in frames(folder):
            target = start + elapsed / (1e9 * speed)
            while target > time.monotonic():
                if view.poll() is not None:
                    return view.returncode
                time.sleep(max(0, min(target - time.monotonic(), 0.1)))
            if view.poll() is not None:
                return view.returncode
            clock = Clock()
            clock.clock.sec, clock.clock.nanosec = divmod(elapsed + 1_000_000_000, 1_000_000_000)
            state = JointState()
            state.header.stamp = clock.clock
            for index, name in enumerate(names):
                offset = 12 + 13 * index
                if row[offset] == "1":
                    state.name.append(name)
                    state.position.append(float(row[offset + 2]))
                    state.velocity.append(float(row[offset + 3]))
                    state.effort.append(float(row[offset + 4]))
            base = TransformStamped()
            base.header.stamp = clock.clock
            base.header.frame_id = "world"
            base.child_frame_id = "base_link"
            for axis, value in zip("xyz", row[5:8]):
                setattr(base.transform.translation, axis, float(value))
            q = list(map(float, row[8:12]))
            norm = math.sqrt(sum(x*x for x in q))
            for axis, value in zip("xyzw", q):
                setattr(base.transform.rotation, axis, value / norm)
            clock_pub.publish(clock)
            joint_pub.publish(state)
            transforms.sendTransform(base)
        print("RViz 回放结束", flush=True)
        if not once:
            return view.wait()
        time.sleep(0.5)
    finally:
        if view.poll() is None:
            os.killpg(view.pid, signal.SIGINT)
            try:
                view.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(view.pid, signal.SIGKILL)
                view.wait()
        node.destroy_node()
        rclpy.shutdown()
    return 0


def main():
    parser = argparse.ArgumentParser(prog="./replay.sh", description="离线复算策略和 PD，可选 RViz 反馈回放")
    parser.add_argument("session", nargs="?", default="latest", help="记录目录或 latest、real、sim")
    parser.add_argument("--rviz", action="store_true", help="显示记录的姿态和关节反馈")
    parser.add_argument("--once", action="store_true", help="播放结束后自动关闭 RViz")
    parser.add_argument("--speed", type=float, default=1.0, help="RViz 倍速")
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed 需要正数")
    if args.session in ("latest", "real", "sim"):
        sources = ("real", "sim") if args.session == "latest" else (args.session,)
        candidates = [path.parent for source in sources
                      for path in (ROOT / "logs" / source).glob("*/control.csv")]
        if not candidates:
            parser.error("没有找到记录")
        folder = max(candidates, key=lambda p: p.name)
    else:
        folder = Path(args.session).resolve()
    print(folder, flush=True)
    result = subprocess.run([os.environ["MINIONE_REPLAY_BINARY"], folder])
    if result.returncode or not args.rviz:
        return result.returncode
    return display(folder, args.speed, args.once)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (RuntimeError, OSError, ValueError) as error:
        sys.exit(str(error))
