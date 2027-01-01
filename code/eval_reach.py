from pathlib import Path
import time

import numpy as np
import mujoco.viewer

from stable_baselines3 import SAC

from so101_env import SO101ReachEnv

ROOT = Path(__file__).parent

MODEL_PATH = (
    ROOT
    / "models"
    / "reach_random_sac"
)

# 블록 위치를 랜덤하게 생성
env = SO101ReachEnv(
    randomize_cube=True
)

# 기존 고정 위치에서 학습했던 모델
model = SAC.load(
    str(MODEL_PATH)
)

NUM_EPISODES = 10

with mujoco.viewer.launch_passive(
    env.model,
    env.data,
    show_left_ui=True,
    show_right_ui=True,
) as viewer:

    viewer.cam.lookat[:] = [
        0.10,
        0.0,
        0.10,
    ]

    viewer.cam.distance = 0.65
    viewer.cam.azimuth = 140
    viewer.cam.elevation = -25

    for episode in range(
        1,
        NUM_EPISODES + 1
    ):

        if not viewer.is_running():
            break

        # 새로운 에피소드
        # 여기서 cube 위치도 새로 랜덤 생성됨
        obs, info = env.reset()

        print()
        print(
            "=============================="
        )

        print(
            "Episode:",
            episode
        )

        print(
            "초기 distance:",
            round(
                info["distance"],
                4
            )
        )

        step_count = 0

        while viewer.is_running():

            action, _ = model.predict(
                obs,
                deterministic=True,
            )

            (
                obs,
                reward,
                terminated,
                truncated,
                info,
            ) = env.step(action)

            step_count += 1

            viewer.sync()

            time.sleep(
                env.model.opt.timestep
                * env.frame_skip
            )

            if terminated or truncated:

                print(
                    "success:",
                    info["success"]
                )

                print(
                    "최종 distance:",
                    round(
                        info["distance"],
                        4
                    )
                )

                print(
                    "cube 위치:",
                    np.round(
                        info["cube_position"],
                        3
                    )
                )

                print(
                    "걸린 step:",
                    step_count
                )

                break

print()
print("==============================")
print("10 Episode 평가 완료")
