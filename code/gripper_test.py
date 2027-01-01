from pathlib import Path
import time

import mujoco
import mujoco.viewer

MODEL_PATH = (
    Path(__file__).parent
    / "SO101"
    / "lift_scene.xml"
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

gripper_id = mujoco.mj_name2id(
    model,
    mujoco.mjtObj.mjOBJ_ACTUATOR,
    "gripper",
)

if gripper_id == -1:
    raise RuntimeError(
        "gripper actuator를 찾지 못했습니다."
    )

low = model.actuator_ctrlrange[
    gripper_id, 0
]

high = model.actuator_ctrlrange[
    gripper_id, 1
]

print("gripper actuator ID:", gripper_id)
print("gripper control range:")
print("LOW :", low)
print("HIGH:", high)

data.ctrl[:] = 0.0

with mujoco.viewer.launch_passive(
    model,
    data,
    show_left_ui=True,
    show_right_ui=True,
) as viewer:

    start_time = time.time()

    while viewer.is_running():

        elapsed = (
            time.time() - start_time
        ) % 9.0

        # 0~3초
        if elapsed < 3:

            value = low

            print(
                "\r현재 gripper 값:",
                round(float(value), 3),
                "      ",
                end="",
            )

        # 3~6초
        elif elapsed < 6:

            value = high

            print(
                "\r현재 gripper 값:",
                round(float(value), 3),
                "      ",
                end="",
            )

        # 6~9초
        else:

            value = (
                low + high
            ) / 2

            print(
                "\r현재 gripper 값:",
                round(float(value), 3),
                "      ",
                end="",
            )

        data.ctrl[
            gripper_id
        ] = value

        mujoco.mj_step(
            model,
            data
        )

        viewer.sync()

        time.sleep(
            model.opt.timestep
        )
