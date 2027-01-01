from __future__ import annotations

import json
from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np


ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PACKAGE = ROOT / "config" / "pregrasp"


OBSERVATION_FIELDS = [
    *[f"robot_q_{i}" for i in range(6)],
    *[f"robot_qvel_{i}" for i in range(6)],
    *[f"target_{i}" for i in range(6)],
    "gripper_command_close",
    "cube_world_x", "cube_world_y", "cube_world_z",
    "cube_quat_w", "cube_quat_x", "cube_quat_y", "cube_quat_z",
    "cube_linear_world_x", "cube_linear_world_y", "cube_linear_world_z",
    "cube_angular_world_x", "cube_angular_world_y", "cube_angular_world_z",
    "cube_in_fixed_body_x", "cube_in_fixed_body_y", "cube_in_fixed_body_z",
    "cube_in_fixed_body_quat_w", "cube_in_fixed_body_quat_x",
    "cube_in_fixed_body_quat_y", "cube_in_fixed_body_quat_z",
    "fixed_collision_contact", "moving_collision_contact",
]


class SO101PregraspBCEnv(gym.Env):
    metadata = {"render_modes": []}
    JOINT_NAMES = [
        "shoulder_pan", "shoulder_lift", "elbow_flex",
        "wrist_flex", "wrist_roll", "gripper",
    ]
    ACTUATOR_NAMES = JOINT_NAMES.copy()

    def __init__(self, package_dir=DEFAULT_PACKAGE, condition="nominal", max_steps=400):
        super().__init__()
        self.package_dir = Path(package_dir).resolve()
        self.setup = json.loads((self.package_dir / "setup.json").read_text(encoding="utf-8"))
        self.model_path = (self.package_dir / self.setup["model_xml"]).resolve()
        # MuJoCo's Windows native file loader may reject non-ASCII paths.
        # Python reads the EXACT same XML/mesh bytes into its virtual filesystem;
        # compiler settings, mesh transforms, masses and contact physics stay intact.
        asset_root = self.model_path.parent
        assets = {p.relative_to(asset_root).as_posix(): p.read_bytes()
                  for p in asset_root.rglob("*") if p.is_file() and p.suffix.lower() in
                  (".xml", ".stl", ".obj", ".msh", ".png", ".jpg", ".jpeg", ".bmp")}
        self.model = mujoco.MjModel.from_xml_string(self.model_path.read_text(encoding="utf-8"), assets=assets)
        self.model.opt.noslip_iterations = 3
        self.data = mujoco.MjData(self.model)
        self.frame_skip = 10
        self.max_steps = int(max_steps)
        self.default_condition = condition
        self.delta_scale = np.asarray([0.035, 0.035, 0.040, 0.040, 0.050, 0.100])
        gripper = self.setup["gripper"]
        self.GRIPPER_COMMAND_THRESHOLD = float(gripper["command_threshold"])
        self.MAX_GRIPPER_DELTA = float(gripper["rate_limit_rad_per_rl_step"])
        self.GRIPPER_OPEN = float(gripper["open"])
        self.GRIPPER_CLOSED = float(gripper["closed"])
        self.nominal_arm_q = np.asarray(self.setup["nominal_arm_q"], dtype=np.float64)
        self.cube_initial_position = np.asarray(self.setup["cube_initial_pose"]["position"], dtype=np.float64)
        self.cube_initial_quaternion = np.asarray(self.setup["cube_initial_pose"]["quaternion_wxyz"], dtype=np.float64)

        self.joint_ids = np.asarray([
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            for name in self.JOINT_NAMES
        ])
        self.qpos_addr = self.model.jnt_qposadr[self.joint_ids].copy()
        self.qvel_addr = self.model.jnt_dofadr[self.joint_ids].copy()
        self.actuator_ids = np.asarray([
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            for name in self.ACTUATOR_NAMES
        ])
        self.ctrl_low = self.model.actuator_ctrlrange[self.actuator_ids, 0].copy()
        self.ctrl_high = self.model.actuator_ctrlrange[self.actuator_ids, 1].copy()
        self.cube_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "cube")
        self.cube_joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "cube_joint")
        self.cube_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "cube_geom")
        self.floor_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self.fixed_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "gripper")
        self.cube_qpos_addr = int(self.model.jnt_qposadr[self.cube_joint_id])
        self.cube_dof_addr = int(self.model.jnt_dofadr[self.cube_joint_id])
        self.fixed_geom_ids, self.moving_geom_ids = self._finger_collision_geoms()
        self.valid_conditions = self._load_valid_conditions()

        self.action_space = spaces.Box(-1.0, 1.0, shape=(6,), dtype=np.float32)
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(len(OBSERVATION_FIELDS),), dtype=np.float32
        )
        self.targets = np.zeros(6, dtype=np.float64)
        self.gripper_command = "OPEN"
        self.step_count = 0
        self.initial_cube_z = float(self.cube_initial_position[2])

    def _finger_collision_geoms(self):
        fixed, moving = [], []
        for geom_id in range(self.model.ngeom):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            collision = self.model.geom_contype[geom_id] or self.model.geom_conaffinity[geom_id]
            if collision and name.startswith("collision_candidate_fixed_"):
                fixed.append(geom_id)
            elif collision and name.startswith("collision_candidate_moving_"):
                moving.append(geom_id)
        if not fixed or not moving:
            raise RuntimeError("Compound fixed/moving collision groups were not found")
        return set(fixed), set(moving)

    def _load_valid_conditions(self):
        conditions = {
            "nominal": {
                "cube_xy_offset_m": [0.0, 0.0], "cube_yaw_deg": 0.0,
                "arm_q_offset_rad": [0.0] * 5,
            }
        }
        for item in self.setup["verified_perturbations"]:
            result = item.get("result")
            if result and result.get("success_1s") and result.get("success_3s"):
                spec = item["spec"]
                conditions[spec["trial"]] = {
                    "cube_xy_offset_m": spec["cube_xy_offset_m"],
                    "cube_yaw_deg": spec["cube_yaw_deg"],
                    "arm_q_offset_rad": spec["arm_q_offset_rad"],
                }
        return conditions

    def get_joint_positions(self):
        return self.data.qpos[self.qpos_addr].copy()

    def get_joint_velocities(self):
        return self.data.qvel[self.qvel_addr].copy()

    def contact_flags(self):
        fixed = moving = False
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            pair = {int(contact.geom1), int(contact.geom2)}
            if self.cube_geom_id not in pair:
                continue
            other = next(iter(pair - {self.cube_geom_id}), None)
            fixed |= other in self.fixed_geom_ids
            moving |= other in self.moving_geom_ids
        return bool(fixed), bool(moving)

    def floor_contact(self):
        for index in range(self.data.ncon):
            pair = {int(self.data.contact[index].geom1), int(self.data.contact[index].geom2)}
            if self.cube_geom_id in pair and self.floor_geom_id in pair:
                return True
        return False

    def hand_relative_cube_pose(self):
        hand_position = self.data.xpos[self.fixed_body_id].copy()
        hand_rotation = self.data.xmat[self.fixed_body_id].reshape(3, 3).copy()
        cube_position = self.data.xpos[self.cube_body_id].copy()
        cube_rotation = self.data.xmat[self.cube_body_id].reshape(3, 3).copy()
        return hand_rotation.T @ (cube_position - hand_position), hand_rotation.T @ cube_rotation

    @staticmethod
    def _matrix_to_quaternion(matrix):
        quat = np.empty(4, dtype=np.float64)
        mujoco.mju_mat2Quat(quat, np.asarray(matrix, dtype=np.float64).reshape(9))
        if quat[0] < 0:
            quat *= -1
        return quat

    def get_observation(self):
        robot_q = self.get_joint_positions()
        robot_qvel = self.get_joint_velocities()
        cube_pose = self.data.qpos[self.cube_qpos_addr:self.cube_qpos_addr + 7].copy()
        cube_velocity = self.data.qvel[self.cube_dof_addr:self.cube_dof_addr + 6].copy()
        relative_position, relative_rotation = self.hand_relative_cube_pose()
        fixed, moving = self.contact_flags()
        observation = np.concatenate([
            robot_q, robot_qvel, self.targets,
            [1.0 if self.gripper_command == "CLOSE" else 0.0],
            cube_pose[:3], cube_pose[3:7], cube_velocity[:3], cube_velocity[3:6],
            relative_position, self._matrix_to_quaternion(relative_rotation),
            [float(fixed), float(moving)],
        ])
        return observation.astype(np.float32)

    def _set_initial_state(self, condition):
        spec = self.valid_conditions[condition]
        mujoco.mj_resetData(self.model, self.data)
        arm_q = self.nominal_arm_q + np.asarray(spec["arm_q_offset_rad"])
        robot_q = np.concatenate([arm_q, [self.GRIPPER_OPEN]])
        self.data.qpos[self.qpos_addr] = robot_q
        yaw = np.deg2rad(float(spec["cube_yaw_deg"]))
        xy = np.asarray(spec["cube_xy_offset_m"])
        self.data.qpos[self.cube_qpos_addr:self.cube_qpos_addr + 7] = np.array([
            self.cube_initial_position[0] + xy[0],
            self.cube_initial_position[1] + xy[1],
            self.cube_initial_position[2],
            np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2),
        ])
        self.data.qvel[:] = 0.0
        self.data.qacc_warmstart[:] = 0.0
        self.targets = robot_q.copy()
        self.data.ctrl[self.actuator_ids] = self.targets
        self.gripper_command = "OPEN"
        mujoco.mj_forward(self.model, self.data)
        self.initial_cube_z = float(self.cube_initial_position[2])

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        condition = (options or {}).get("condition", self.default_condition)
        if condition not in self.valid_conditions:
            raise ValueError(f"Condition is not verified valid: {condition}")
        self._set_initial_state(condition)
        open_action = np.array([0, 0, 0, 0, 0, 1], dtype=np.float32)
        for _ in range(25):
            self._apply_action(open_action)
        self.step_count = 0
        return self.get_observation(), self.get_info()

    def _apply_action(self, action):
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self.targets[:5] += action[:5] * self.delta_scale[:5]
        self.targets[:5] = np.clip(self.targets[:5], self.ctrl_low[:5], self.ctrl_high[:5])
        if action[5] <= -self.GRIPPER_COMMAND_THRESHOLD:
            self.gripper_command = "CLOSE"
        elif action[5] >= self.GRIPPER_COMMAND_THRESHOLD:
            self.gripper_command = "OPEN"
        desired = self.GRIPPER_CLOSED if self.gripper_command == "CLOSE" else self.GRIPPER_OPEN
        self.targets[5] += np.clip(
            desired - self.targets[5], -self.MAX_GRIPPER_DELTA, self.MAX_GRIPPER_DELTA
        )
        self.targets[5] = np.clip(self.targets[5], self.ctrl_low[5], self.ctrl_high[5])
        self.data.ctrl[self.actuator_ids] = self.targets
        for _ in range(self.frame_skip):
            mujoco.mj_step(self.model, self.data)

    def get_info(self):
        fixed, moving = self.contact_flags()
        relative_position, relative_rotation = self.hand_relative_cube_pose()
        return {
            "cube_position": self.data.xpos[self.cube_body_id].copy(),
            "lift_height": float(self.data.xpos[self.cube_body_id, 2] - self.initial_cube_z),
            "fixed_contact": fixed, "moving_contact": moving,
            "floor_contact": self.floor_contact(),
            "gripper_command": self.gripper_command,
            "gripper_target": float(self.targets[5]),
            "gripper_qvel": float(self.get_joint_velocities()[5]),
            "hand_relative_position": relative_position,
            "hand_relative_rotation": relative_rotation,
        }

    def step(self, action):
        self._apply_action(action)
        self.step_count += 1
        truncated = self.step_count >= self.max_steps
        return self.get_observation(), 0.0, False, truncated, self.get_info()

    def close(self):
        pass


def rotation_difference_angle(rotation_a, rotation_b):
    relative = np.asarray(rotation_a).T @ np.asarray(rotation_b)
    cosine = np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.arccos(cosine))
