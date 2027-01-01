from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

class SO101ReachEnv(gym.Env):

    metadata = {
        "render_modes": []
    }

    JOINT_NAMES = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper",
    ]

    ACTUATOR_NAMES = [
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
        "gripper",
    ]

    # 우리가 직접 확인한 값
    GRIPPER_CLOSED = -0.1745
    GRIPPER_OPEN = 1.7453

    def __init__(
        self,
        randomize_cube=False,
    ):

        super().__init__()
        self.randomize_cube = randomize_cube

        # --------------------------------
        # MuJoCo 모델 로드
        # --------------------------------

        model_path = (
            Path(__file__).parent
            / "SO101"
            / "lift_scene.xml"
        )

        self.model = mujoco.MjModel.from_xml_path(
            str(model_path)
        )

        self.data = mujoco.MjData(
            self.model
        )

        # MuJoCo timestep = 0.002초라면
        # 10 step마다 RL action 하나
        #
        # 0.002 × 10 = 0.02초
        # 약 50 Hz
        self.frame_skip = 10

        self.max_steps = 250

        self.step_count = 0

        # --------------------------------
        # Joint ID 찾기
        # --------------------------------

        self.joint_ids = []

        for name in self.JOINT_NAMES:

            joint_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                name,
            )

            if joint_id == -1:
                raise RuntimeError(
                    f"Joint를 찾지 못함: {name}"
                )

            self.joint_ids.append(
                joint_id
            )

        # qpos 위치
        self.qpos_addr = np.array([
            self.model.jnt_qposadr[j]
            for j in self.joint_ids
        ])

        # qvel 위치
        self.qvel_addr = np.array([
            self.model.jnt_dofadr[j]
            for j in self.joint_ids
        ])

        # --------------------------------
        # Actuator ID 찾기
        # --------------------------------

        self.actuator_ids = []

        for name in self.ACTUATOR_NAMES:

            actuator_id = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_ACTUATOR,
                name,
            )

            if actuator_id == -1:
                raise RuntimeError(
                    f"Actuator를 찾지 못함: {name}"
                )

            self.actuator_ids.append(
                actuator_id
            )

        self.actuator_ids = np.array(
            self.actuator_ids
        )

        # actuator 제한
        self.ctrl_low = (
            self.model.actuator_ctrlrange[
                self.actuator_ids,
                0
            ].copy()
        )

        self.ctrl_high = (
            self.model.actuator_ctrlrange[
                self.actuator_ids,
                1
            ].copy()
        )

        # --------------------------------
        # Cube
        # --------------------------------

        self.cube_body_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_BODY,
            "cube",
        )

        self.cube_joint_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_JOINT,
            "cube_joint",
        )

        if self.cube_body_id == -1:
            raise RuntimeError(
                "cube body를 찾지 못했습니다."
            )

        if self.cube_joint_id == -1:
            raise RuntimeError(
                "cube_joint를 찾지 못했습니다."
            )

        self.cube_qpos_addr = (
            self.model.jnt_qposadr[
                self.cube_joint_id
            ]
        )

        # --------------------------------
        # End-Effector
        # --------------------------------

        self.gripper_site_id = mujoco.mj_name2id(
            self.model,
            mujoco.mjtObj.mjOBJ_SITE,
            "gripperframe",
        )

        if self.gripper_site_id == -1:
            raise RuntimeError(
                "gripperframe site를 찾지 못했습니다."
            )

        # --------------------------------
        # Action
        # --------------------------------
        #
        # [-1, 1] 범위 값 6개
        #

        self.action_space = spaces.Box(
            low=-1.0,
            high=1.0,
            shape=(6,),
            dtype=np.float32,
        )

        # 한 RL step에서 각 관절 target을
        # 얼마나 변경할 것인지
        self.delta_scale = np.array(
            [
                0.035,
                0.035,
                0.040,
                0.040,
                0.050,
                0.080,
            ],
            dtype=np.float64,
        )

        # --------------------------------
        # Observation
        # --------------------------------
        #
        # joint position       6
        # joint velocity       6
        # gripper xyz          3
        # cube xyz             3
        # cube-gripper xyz     3
        #
        # 총 21
        #

        self.observation_space = spaces.Box(
            low=-np.inf,
            high=np.inf,
            shape=(21,),
            dtype=np.float32,
        )

        self.targets = np.zeros(
            6,
            dtype=np.float64,
        )

        self.prev_distance = 0.0

    # --------------------------------
    # 로봇 관절 위치
    # --------------------------------

    def get_joint_positions(self):

        return np.array([
            self.data.qpos[a]
            for a in self.qpos_addr
        ])

    # --------------------------------
    # 관절 속도
    # --------------------------------

    def get_joint_velocities(self):

        return np.array([
            self.data.qvel[a]
            for a in self.qvel_addr
        ])

    # --------------------------------
    # Cube 위치
    # --------------------------------

    def get_cube_position(self):

        return self.data.xpos[
            self.cube_body_id
        ].copy()

    # --------------------------------
    # Gripper 위치
    # --------------------------------

    def get_gripper_position(self):

        return self.data.site_xpos[
            self.gripper_site_id
        ].copy()

    # --------------------------------
    # Observation
    # --------------------------------

    def get_observation(self):

        qpos = self.get_joint_positions()

        qvel = self.get_joint_velocities()

        gripper_pos = (
            self.get_gripper_position()
        )

        cube_pos = (
            self.get_cube_position()
        )

        relative_pos = (
            cube_pos - gripper_pos
        )

        observation = np.concatenate([
            qpos,
            qvel,
            gripper_pos,
            cube_pos,
            relative_pos,
        ])

        return observation.astype(
            np.float32
        )

    # --------------------------------
    # Reset
    # --------------------------------

    def reset(
        self,
        seed=None,
        options=None,
    ):

        super().reset(seed=seed)

        mujoco.mj_resetData(
            self.model,
            self.data,
        )

        # 처음 자세
        start_q = np.array(
            [
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                self.GRIPPER_OPEN,
            ],
            dtype=np.float64,
        )

        # 로봇 관절 초기 위치
        for value, addr in zip(
            start_q,
            self.qpos_addr,
        ):

            self.data.qpos[
                addr
            ] = value

        # --------------------------------
        # Cube 초기 위치
        # --------------------------------
        #
        # 수동 grasp에 성공했던 위치
        #

        qadr = self.cube_qpos_addr

        if self.randomize_cube:

            cube_x = float(
                self.np_random.uniform(
                    0.20,
                    0.24,
                )
            )

            cube_y = float(
                self.np_random.uniform(
                    -0.05,
                    0.05,
                )
            )

        else:

            cube_x = 0.22
            cube_y = 0.00

        self.data.qpos[
            qadr:qadr + 7
        ] = np.array([
            cube_x,
            cube_y,
            0.020,
            1.0,
            0.0,
            0.0,
            0.0,
        ])

        self.data.qvel[:] = 0.0

        # actuator target
        self.targets = start_q.copy()

        self.targets = np.clip(
            self.targets,
            self.ctrl_low,
            self.ctrl_high,
        )

        self.data.ctrl[
            self.actuator_ids
        ] = self.targets

        mujoco.mj_forward(
            self.model,
            self.data,
        )

        # cube가 바닥에 안정화될 시간
        for _ in range(50):

            mujoco.mj_step(
                self.model,
                self.data,
            )

        self.step_count = 0

        gripper_pos = (
            self.get_gripper_position()
        )

        cube_pos = (
            self.get_cube_position()
        )

        self.prev_distance = float(
            np.linalg.norm(
                cube_pos
                - gripper_pos
            )
        )

        observation = (
            self.get_observation()
        )

        info = {
            "distance":
                self.prev_distance
        }

        return observation, info

    # --------------------------------
    # Step
    # --------------------------------

    def step(self, action):

        self.step_count += 1

        action = np.asarray(
            action,
            dtype=np.float64,
        ).copy()

        action = np.clip(
            action,
            -1.0,
            1.0,
        )

        # 현재 Reach 학습에서는
        # gripper를 policy가 건드리지 못하게 함
        action[5] = 0.0

        # 현재 목표값에 delta 추가
        self.targets += (
            action
            * self.delta_scale
        )

        # actuator limit 적용
        self.targets = np.clip(
            self.targets,
            self.ctrl_low,
            self.ctrl_high,
        )

        # gripper는 항상 OPEN
        self.targets[5] = (
            self.GRIPPER_OPEN
        )

        self.data.ctrl[
            self.actuator_ids
        ] = self.targets

        # 물리 simulation 진행
        for _ in range(
            self.frame_skip
        ):

            mujoco.mj_step(
                self.model,
                self.data,
            )

        # --------------------------------
        # 거리 계산
        # --------------------------------

        gripper_pos = (
            self.get_gripper_position()
        )

        cube_pos = (
            self.get_cube_position()
        )

        distance = float(
            np.linalg.norm(
                cube_pos
                - gripper_pos
            )
        )

        # 이전보다 가까워진 정도
        progress = (
            self.prev_distance
            - distance
        )

        # --------------------------------
        # Reward
        # --------------------------------

        reward = (
            -5.0 * distance
            + 20.0 * progress
            - 0.001
            * np.sum(action ** 2)
        )

        # 블록과 3.5cm 이내면 성공
        success = (
            distance < 0.035
        )

        if success:

            reward += 20.0

        self.prev_distance = distance

        terminated = success

        truncated = (
            self.step_count
            >= self.max_steps
        )

        observation = (
            self.get_observation()
        )

        info = {
            "distance": distance,
            "success": success,
            "gripper_position":
                gripper_pos.copy(),
            "cube_position":
                cube_pos.copy(),
        }

        return (
            observation,
            float(reward),
            terminated,
            truncated,
            info,
        )
