"""Read Gazebo Model samples from stdin and publish the simulated robot to RViz."""

import json
import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster


def sample(model):
    # Gazebo's protobuf JSON omits zero-valued components.
    stamp = model["header"]["stamp"]
    clock = Clock()
    clock.clock.sec = int(stamp.get("sec", 0))
    clock.clock.nanosec = int(stamp.get("nsec", 0))
    state = JointState()
    state.header.stamp = clock.clock
    for joint in model["joint"]:
        axis = joint["axis1"]
        state.name.append(joint["name"])
        state.position.append(float(axis.get("position", 0)))
        state.velocity.append(float(axis.get("velocity", 0)))
        state.effort.append(float(axis.get("force", 0)))

    base = TransformStamped()
    base.header.stamp = clock.clock
    base.header.frame_id = "world"
    base.child_frame_id = "base_link"
    pose = model["pose"]
    for axis in "xyz":
        setattr(base.transform.translation, axis, float(pose["position"].get(axis, 0)))
    for axis in "xyzw":
        setattr(base.transform.rotation, axis, float(pose["orientation"].get(axis, 0)))
    return clock, state, base


def main():
    # The supervisor interrupts a potentially blocking read on simulator exit.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("minione_gazebo_feedback")
    clocks = node.create_publisher(Clock, "/clock", 1)
    joints = node.create_publisher(JointState, "/joint_states", 1)
    transforms = TransformBroadcaster(node)
    try:
        for line in sys.stdin:
            clock, state, base = sample(json.loads(line))
            clocks.publish(clock)
            joints.publish(state)
            transforms.sendTransform(base)
    except KeyboardInterrupt:
        pass
    except (KeyError, ValueError, TypeError) as error:
        sys.exit(f"Invalid Gazebo joint feedback ({error}). Rebuild with ./build.sh sim")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
