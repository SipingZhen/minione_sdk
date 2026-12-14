# BSD 3-Clause License
# Copyright (c) 2025-2026, Beijing Noetix Robotics TECHNOLOGY CO.,LTD.
# All rights reserved.

"""Articulation configurations for the Minione humanoid.

Two variants are provided:

* ``MINIONE_21DOF_CFG`` uses ``urdf/Minione_21dof.urdf``.  The original 25-joint
  Minione model has its head yaw/pitch and both wrist-roll joints changed to
  ``fixed`` there, so the articulation exposes exactly the same 21 active joints
  as the Bumi 4340 walkrun task: 12 leg joints (hip yaw/roll/pitch, knee, ankle
  pitch/roll), 1 waist yaw joint and 8 arm joints (shoulder pitch/roll/yaw and
  elbow pitch).
* ``MINIONE_25DOF_CFG`` uses ``urdf/Minione.urdf`` and actuates the full
  25-joint model, i.e. the 21 joints above plus head yaw/pitch and both
  wrist-roll joints.

Joint limits and PD gains are taken from
``assets/robots/Minione/mini_hi_pro_25dof_joint_pd.xlsx``:

* ``effort`` is the motor stall torque in Nm (not the continuous torque),
* ``velocity`` is the no-load speed in rpm, converted to rad/s here,
* ``Kp`` / ``Kd`` follow the BeyondMimic implicit-PD rule ``Kp = I_ref * w^2``
  and ``Kd = 2 * zeta * I_ref * w`` with ``w = 2*pi*10`` rad/s and ``zeta = 2``,
  where ``I_ref`` is the armature of the matching joint group in the official
  Mini Hi MJCF model (head 0.004383, arm 0.044277, wrist 0.008419,
  leg motor 0.066666).

Joint axis conventions differ from the Bumi 4340 URDF.  The default pose below
is therefore not the Bumi pose copied verbatim: the left/right leg pitch,
knee and ankle signs were mapped so that the physical pose is symmetric.
"""

import math


def _rpm_to_rad_per_s(rpm: float) -> float:
    """Convert a motor no-load speed from rpm to rad/s."""
    return 2.0 * math.pi * rpm / 60.0


# -- Head: HTDW-3532-02-DNE -------------------------------------------------
MINIONE_HEAD_EFFORT = 1.8
MINIONE_HEAD_VEL = round(_rpm_to_rad_per_s(290.0), 4)  # 30.3687 rad/s
MINIONE_HEAD_KP = 17.0
MINIONE_HEAD_KD = 1.0

# -- Arms (shoulder pitch/roll/yaw, elbow pitch): HTDW-5036-02-*NE ----------
MINIONE_ARM_EFFORT = 21.0
MINIONE_ARM_VEL = round(_rpm_to_rad_per_s(75.0), 4)  # 7.854 rad/s
MINIONE_ARM_KP = 175.0
MINIONE_ARM_KD = 11.0

# -- Wrists (wrist roll): HTDW-4438-30-NE -----------------------------------
MINIONE_WRIST_EFFORT = 10.0
MINIONE_WRIST_VEL = round(_rpm_to_rad_per_s(160.0), 4)  # 16.7552 rad/s
MINIONE_WRIST_KP = 33.0
MINIONE_WRIST_KD = 2.0

# -- Waist yaw: HTDW-6036-02-CNE --------------------------------------------
MINIONE_WAIST_EFFORT = 36.0
MINIONE_WAIST_VEL = round(_rpm_to_rad_per_s(60.0), 4)  # 6.2832 rad/s
MINIONE_WAIST_KP = 263.0
MINIONE_WAIST_KD = 17.0

# -- Legs -------------------------------------------------------------------
# Hip yaw uses the 6036 motor while hip pitch/roll and the knee use the 7535
# motor, hence the different torque limits.  The xlsx assigns the same
# Kp/Kd to all leg joints (leg-motor armature of the Mini Hi MJCF model).
MINIONE_LEG_YAW_EFFORT = 36.0
MINIONE_LEG_ROLL_EFFORT = 60.0
MINIONE_LEG_PITCH_EFFORT = 60.0
MINIONE_KNEE_EFFORT = 60.0

MINIONE_LEG_YAW_VEL = round(_rpm_to_rad_per_s(60.0), 4)  # 6.2832 rad/s
MINIONE_LEG_ROLL_VEL = round(_rpm_to_rad_per_s(60.0), 4)
MINIONE_LEG_PITCH_VEL = round(_rpm_to_rad_per_s(60.0), 4)
MINIONE_KNEE_VEL = round(_rpm_to_rad_per_s(60.0), 4)

MINIONE_LEG_YAW_KP = 263.0
MINIONE_LEG_ROLL_KP = 263.0
MINIONE_LEG_PITCH_KP = 263.0
MINIONE_KNEE_KP = 263.0

MINIONE_LEG_YAW_KD = 17.0
MINIONE_LEG_ROLL_KD = 17.0
MINIONE_LEG_PITCH_KD = 17.0
MINIONE_KNEE_KD = 17.0

# -- Ankles (pitch/roll): HTDW-6036-02-DNE ----------------------------------
MINIONE_ANKLE_EFFORT = 36.0
MINIONE_ANKLE_VEL = round(_rpm_to_rad_per_s(60.0), 4)
MINIONE_ANKLE_KP = 263.0
MINIONE_ANKLE_KD = 17.0

# Canonical order used by the policy action space, observations, AMP data and
# the left/right symmetry augmentation.  Keep all of them in this order.
MINIONE_21DOF_NAMES = [
    "l_leg_pitch_joint",
    "r_leg_pitch_joint",
    "waist_yaw_joint",
    "l_leg_roll_joint",
    "r_leg_roll_joint",
    "l_arm_pitch_joint",
    "r_arm_pitch_joint",
    "l_leg_yaw_joint",
    "r_leg_yaw_joint",
    "l_arm_roll_joint",
    "r_arm_roll_joint",
    "l_knee_pitch_joint",
    "r_knee_pitch_joint",
    "l_arm_yaw_joint",
    "r_arm_yaw_joint",
    "l_ankle_pitch_joint",
    "r_ankle_pitch_joint",
    "l_elbow_pitch_joint",
    "r_elbow_pitch_joint",
    "l_ankle_roll_joint",
    "r_ankle_roll_joint",
]

# 25-DoF order.  It keeps ``MINIONE_21DOF_NAMES`` as a subsequence and inserts
# the head pair next to the waist and each wrist roll next to its elbow, so the
# same joint keeps the same relative position in both variants.
MINIONE_25DOF_NAMES = [
    "l_leg_pitch_joint",
    "r_leg_pitch_joint",
    "waist_yaw_joint",
    "head_yaw_joint",
    "head_pitch_joint",
    "l_leg_roll_joint",
    "r_leg_roll_joint",
    "l_arm_pitch_joint",
    "r_arm_pitch_joint",
    "l_leg_yaw_joint",
    "r_leg_yaw_joint",
    "l_arm_roll_joint",
    "r_arm_roll_joint",
    "l_knee_pitch_joint",
    "r_knee_pitch_joint",
    "l_arm_yaw_joint",
    "r_arm_yaw_joint",
    "l_ankle_pitch_joint",
    "r_ankle_pitch_joint",
    "l_elbow_pitch_joint",
    "r_elbow_pitch_joint",
    "l_wrist_roll_joint",
    "r_wrist_roll_joint",
    "l_ankle_roll_joint",
    "r_ankle_roll_joint",
]

MINIONE_FEET_BODY_NAMES = ["l_ankle_roll_link", "r_ankle_roll_link"]

# Bumi-compatible AMP key-point set.  Bumi motion files contain 22 key bodies:
# the base, waist, both legs and both arms.  Minione's head and wrist bodies are
# intentionally excluded so the same 123-value motion frame format can be used
# by the 21-DoF task (and by the 25-DoF variant if the same AMP data is reused).
MINIONE_KEY_POS_NAMES = [
    "base_link",
    "l_leg_pitch_link",
    "r_leg_pitch_link",
    "waist_yaw_link",
    "l_leg_roll_link",
    "r_leg_roll_link",
    "l_arm_pitch_link",
    "r_arm_pitch_link",
    "l_leg_yaw_link",
    "r_leg_yaw_link",
    "l_arm_roll_link",
    "r_arm_roll_link",
    "l_knee_pitch_link",
    "r_knee_pitch_link",
    "l_arm_yaw_link",
    "r_arm_yaw_link",
    "l_ankle_pitch_link",
    "r_ankle_pitch_link",
    "l_elbow_pitch_link",
    "r_elbow_pitch_link",
    "l_ankle_roll_link",
    "r_ankle_roll_link",
]

# Default pose.  The legs stand in a light crouch: hip flexed 0.10 rad, knee
# flexed 0.20 rad, ankle dorsiflexed 0.10 rad.  The three angles add up to a flat
# foot that stays under the hip, which is what a walk/run task wants from a
# neutral pose.  Measured against the URDF collision meshes this leaves the shin
# 27 mm clear of the thigh, the foot 4 mm clear of the lower shin and the upper
# arm / forearm 38 mm / 91 mm clear of the torso.  The shoulder roll opens both
# arms 0.25 rad out from the torso, which keeps the elbow 80 mm and the hand
# 105 mm away from the thigh.
#
# With this crouch the ankle-roll link origins sit at z=0.51913 m below the root
# and the foot meshes extend another 0.037 m below those origins.  A root height
# of 0.586132 m therefore puts the lowest point of each foot 0.03 m above the
# ground plane.
#
# Note: a few collision vertices of the right foot coincide with the right shin
# at the ankle yoke at every joint angle.  That is a URDF modelling artefact, not
# a property of this pose, so it has to be handled in the USD import (collision
# filtering or contact offset) rather than here.
MINIONE_21DOF_DEFAULT_JOINT_POS = {
    # Legs: mirrored URDF axes, so a symmetric physical pose needs opposite signs
    # for hip and ankle pitch and the same sign for both knees.
    "l_leg_pitch_joint": 0.10,
    "r_leg_pitch_joint": -0.10,
    "l_leg_roll_joint": 0.0,
    "r_leg_roll_joint": 0.0,
    "l_leg_yaw_joint": 0.0,
    "r_leg_yaw_joint": 0.0,
    "l_knee_pitch_joint": -0.20,
    "r_knee_pitch_joint": -0.20,
    "l_ankle_pitch_joint": 0.10,
    "r_ankle_pitch_joint": -0.10,
    "l_ankle_roll_joint": 0.0,
    "r_ankle_roll_joint": 0.0,
    # Waist / arms.
    "waist_yaw_joint": 0.0,
    "l_arm_pitch_joint": 0.0,
    "r_arm_pitch_joint": 0.0,
    "l_arm_roll_joint": -0.25,
    "r_arm_roll_joint": 0.25,
    "l_arm_yaw_joint": 0.0,
    "r_arm_yaw_joint": 0.0,
    "l_elbow_pitch_joint": 0.0,
    "r_elbow_pitch_joint": 0.0,
}

MINIONE_25DOF_DEFAULT_JOINT_POS = {
    **MINIONE_21DOF_DEFAULT_JOINT_POS,
    # Head and wrists are straight in the nominal pose.
    "head_yaw_joint": 0.0,
    "head_pitch_joint": 0.0,
    "l_wrist_roll_joint": 0.0,
    "r_wrist_roll_joint": 0.0,
}

# Action scale: a full action command of 1.0 maps to 25 % of the effort limit.
MINIONE_ACTION_SCALE_RATIO = 0.25


MINIONE_SOFT_POS_LIMIT_FACTOR = 0.9


def _actuator_parameters(*, with_head: bool, with_wrist: bool) -> dict:
    actuators = {
        "legs": dict(
            joint_names_expr=[
                ".*_leg_yaw_joint",
                ".*_leg_roll_joint",
                ".*_leg_pitch_joint",
                ".*_knee_pitch_joint",
            ],
            effort_limit_sim={
                ".*_leg_yaw_joint": MINIONE_LEG_YAW_EFFORT,  # 36.0 Nm
                ".*_leg_roll_joint": MINIONE_LEG_ROLL_EFFORT,  # 60.0 Nm
                ".*_leg_pitch_joint": MINIONE_LEG_PITCH_EFFORT,  # 60.0 Nm
                ".*_knee_pitch_joint": MINIONE_KNEE_EFFORT,  # 60.0 Nm
            },
            velocity_limit_sim={
                ".*_leg_yaw_joint": MINIONE_LEG_YAW_VEL,  # 6.2832 rad/s
                ".*_leg_roll_joint": MINIONE_LEG_ROLL_VEL,  # 6.2832 rad/s
                ".*_leg_pitch_joint": MINIONE_LEG_PITCH_VEL,  # 6.2832 rad/s
                ".*_knee_pitch_joint": MINIONE_KNEE_VEL,  # 6.2832 rad/s
            },
            stiffness={
                ".*_leg_yaw_joint": MINIONE_LEG_YAW_KP,  # 263.0 Nm/rad
                ".*_leg_roll_joint": MINIONE_LEG_ROLL_KP,  # 263.0 Nm/rad
                ".*_leg_pitch_joint": MINIONE_LEG_PITCH_KP,  # 263.0 Nm/rad
                ".*_knee_pitch_joint": MINIONE_KNEE_KP,  # 263.0 Nm/rad
            },
            damping={
                ".*_leg_yaw_joint": MINIONE_LEG_YAW_KD,  # 17.0 Nm·s/rad
                ".*_leg_roll_joint": MINIONE_LEG_ROLL_KD,  # 17.0 Nm·s/rad
                ".*_leg_pitch_joint": MINIONE_LEG_PITCH_KD,  # 17.0 Nm·s/rad
                ".*_knee_pitch_joint": MINIONE_KNEE_KD,  # 17.0 Nm·s/rad
            },
            armature=0.01,
            min_delay=0,
            max_delay=4,
        ),
        "feet": dict(
            joint_names_expr=[".*_ankle_pitch_joint", ".*_ankle_roll_joint"],
            effort_limit_sim={
                ".*_ankle_pitch_joint": MINIONE_ANKLE_EFFORT * 1.5,  # 54.0 Nm
                ".*_ankle_roll_joint": MINIONE_ANKLE_EFFORT * 1.5,  # 54.0 Nm
            },
            velocity_limit_sim={
                ".*_ankle_pitch_joint": MINIONE_ANKLE_VEL,  # 6.2832 rad/s
                ".*_ankle_roll_joint": MINIONE_ANKLE_VEL,  # 6.2832 rad/s
            },
            stiffness={
                ".*_ankle_pitch_joint": MINIONE_ANKLE_KP,  # 263.0 Nm/rad
                ".*_ankle_roll_joint": MINIONE_ANKLE_KP,  # 263.0 Nm/rad
            },
            damping={
                ".*_ankle_pitch_joint": MINIONE_ANKLE_KD,  # 17.0 Nm·s/rad
                ".*_ankle_roll_joint": MINIONE_ANKLE_KD,  # 17.0 Nm·s/rad
            },
            armature=0.01,
            min_delay=0,
            max_delay=4,
        ),
        "waist": dict(
            joint_names_expr=["waist_yaw_joint"],
            effort_limit_sim=MINIONE_WAIST_EFFORT,  # 36.0 Nm
            velocity_limit_sim=MINIONE_WAIST_VEL,  # 6.2832 rad/s
            stiffness=MINIONE_WAIST_KP,  # 263.0 Nm/rad
            damping=MINIONE_WAIST_KD,  # 17.0 Nm·s/rad
            armature=0.01,
            min_delay=0,
            max_delay=4,
        ),
        "arms": dict(
            joint_names_expr=[
                ".*_arm_pitch_joint",
                ".*_arm_roll_joint",
                ".*_arm_yaw_joint",
                ".*_elbow_pitch_joint",
            ],
            effort_limit_sim=MINIONE_ARM_EFFORT,  # 21.0 Nm
            velocity_limit_sim=MINIONE_ARM_VEL,  # 7.854 rad/s
            stiffness=MINIONE_ARM_KP,  # 175.0 Nm/rad
            damping=MINIONE_ARM_KD,  # 11.0 Nm·s/rad
            armature=0.01,
            min_delay=0,
            max_delay=4,
        ),
    }
    # These groups only exist in the 25-DoF model; the 21-DoF URDF keeps the
    # corresponding joints ``fixed``, so they must not be actuated there.
    if with_head:
        actuators["head"] = dict(
            joint_names_expr=["head_yaw_joint", "head_pitch_joint"],
            effort_limit_sim=MINIONE_HEAD_EFFORT,  # 1.8 Nm
            velocity_limit_sim=MINIONE_HEAD_VEL,  # 30.3687 rad/s
            stiffness=MINIONE_HEAD_KP,  # 17.0 Nm/rad
            damping=MINIONE_HEAD_KD,  # 1.0 Nm·s/rad
            armature=0.01,
            min_delay=0,
            max_delay=4,
        )
    if with_wrist:
        actuators["wrists"] = dict(
            joint_names_expr=[".*_wrist_roll_joint"],
            effort_limit_sim=MINIONE_WRIST_EFFORT,  # 10.0 Nm
            velocity_limit_sim=MINIONE_WRIST_VEL,  # 16.7552 rad/s
            stiffness=MINIONE_WRIST_KP,  # 33.0 Nm/rad
            damping=MINIONE_WRIST_KD,  # 2.0 Nm·s/rad
            armature=0.01,
            min_delay=0,
            max_delay=4,
        )
    return actuators


def _joint_limits_21dof() -> dict:
    """Export the active joints' limits and armature without loading Isaac Lab."""
    from pathlib import Path
    import re
    import xml.etree.ElementTree as ET

    groups = _actuator_parameters(with_head=False, with_wrist=False).values()
    urdf = Path(__file__).with_name("urdf") / "Minione_21dof.urdf"
    positions = {
        joint.attrib["name"]: joint.find("limit").attrib
        for joint in ET.parse(urdf).getroot().findall("joint")
        if joint.attrib["type"] == "revolute"
    }
    if set(positions) != set(MINIONE_21DOF_NAMES):
        raise ValueError("Minione 21-DoF URDF and articulation joint names differ")

    def per_joint(params, field, joint):
        value = params[field]
        if isinstance(value, dict):
            (value,) = (limit for pattern, limit in value.items() if re.fullmatch(pattern, joint))
        return value

    limits = {}
    for joint in MINIONE_21DOF_NAMES:
        (params,) = (
            group for group in groups
            if any(re.fullmatch(pattern, joint) for pattern in group["joint_names_expr"])
        )
        limits[joint] = {
            "lower_rad": float(positions[joint]["lower"]),
            "upper_rad": float(positions[joint]["upper"]),
            "effort_nm": per_joint(params, "effort_limit_sim", joint),
            "velocity_rad_s": per_joint(params, "velocity_limit_sim", joint),
            "armature_kg_m2": params["armature"],
        }
    return {"soft_joint_pos_limit_factor": MINIONE_SOFT_POS_LIMIT_FACTOR, "joints": limits}


if __name__ == "__main__":
    import argparse
    import json
    from pathlib import Path

    parser = argparse.ArgumentParser(description="Export Minione simulation parameters")
    parser.add_argument("--joint-limits", required=True, action="store_true",
                        help="export the 21-axis simulation limits as JSON")
    parser.add_argument("--output", type=Path, help="write JSON to this file")
    args = parser.parse_args()
    limits = json.dumps(_joint_limits_21dof(), indent=2, allow_nan=False)
    if args.output is None:
        print(limits)
    else:
        args.output.write_text(limits + "\n", encoding="utf-8")
    raise SystemExit(0)


import isaaclab.sim as sim_utils
from isaaclab.assets.articulation import ArticulationCfg
from NoetixBumi.actuators import DelayedImplicitActuatorCfg
from NoetixBumi.assets import ASSET_DIR


def _make_minione_cfg(
    urdf_file: str,
    usd_dir: str,
    default_joint_pos: dict[str, float],
    *,
    with_head: bool,
    with_wrist: bool,
) -> ArticulationCfg:
    """Build the articulation config shared by the 21- and 25-DoF variants.

    Args:
        urdf_file: URDF file name inside ``assets/robots/Minione/urdf``.
        usd_dir: Cache directory used by the URDF importer.
        default_joint_pos: Default joint positions of the active joints.
        with_head: Whether the model actuates ``head_yaw_joint``/``head_pitch_joint``.
        with_wrist: Whether the model actuates both ``*_wrist_roll_joint``.

    Returns:
        The articulation configuration.
    """
    actuators = {
        name: DelayedImplicitActuatorCfg(**parameters)
        for name, parameters in _actuator_parameters(with_head=with_head, with_wrist=with_wrist).items()
    }

    return ArticulationCfg(
        spawn=sim_utils.UrdfFileCfg(
            fix_base=False,
            asset_path=f"{ASSET_DIR}/robots/Minione/urdf/{urdf_file}",
            usd_dir=usd_dir,
            merge_fixed_joints=True,
            activate_contact_sensors=True,
            # The URDFs now carry a primitive collision model (box / cylinder),
            # so keep those shapes exactly as authored: turning cylinders into
            # capsules would make every limb segment longer than the link it
            # belongs to and re-introduce the self-collisions the primitives
            # were sized to avoid.
            replace_cylinders_with_capsules=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                retain_accelerations=False,
                linear_damping=0.0,
                angular_damping=0.0,
                max_linear_velocity=1000.0,
                max_angular_velocity=1000.0,
                max_depenetration_velocity=1.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=True,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=4,
            ),
            joint_drive=sim_utils.UrdfConverterCfg.JointDriveCfg(
                gains=sim_utils.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0, damping=0)
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.586132),
            joint_pos=default_joint_pos,
            joint_vel={".*": 0.0},
        ),
        soft_joint_pos_limit_factor=MINIONE_SOFT_POS_LIMIT_FACTOR,
        actuators=actuators,
    )


def _make_action_scale(cfg: ArticulationCfg) -> dict[str, float]:
    """Derive a per-joint action scale from the actuator effort and stiffness."""
    action_scale = {}
    for actuator in cfg.actuators.values():
        effort = actuator.effort_limit_sim
        stiffness = actuator.stiffness
        names = actuator.joint_names_expr
        if not isinstance(effort, dict):
            effort = {name: effort for name in names}
        if not isinstance(stiffness, dict):
            stiffness = {name: stiffness for name in names}
        for name in names:
            if name in effort and name in stiffness and stiffness[name]:
                action_scale[name] = MINIONE_ACTION_SCALE_RATIO * effort[name] / stiffness[name]
    return action_scale


MINIONE_21DOF_CFG = _make_minione_cfg(
    urdf_file="Minione_21dof.urdf",
    usd_dir="/home/zsp/.cache/isaaclab/usd/Minione_21dof",
    default_joint_pos=MINIONE_21DOF_DEFAULT_JOINT_POS,
    with_head=False,
    with_wrist=False,
)

MINIONE_25DOF_CFG = _make_minione_cfg(
    urdf_file="Minione.urdf",
    usd_dir="/home/zsp/.cache/isaaclab/usd/Minione_25dof",
    default_joint_pos=MINIONE_25DOF_DEFAULT_JOINT_POS,
    with_head=True,
    with_wrist=True,
)

MINIONE_21DOF_ACTION_SCALE = _make_action_scale(MINIONE_21DOF_CFG)
MINIONE_25DOF_ACTION_SCALE = _make_action_scale(MINIONE_25DOF_CFG)
