from pathlib import Path
import time

import mujoco
import mujoco.viewer

MODEL_PATH = Path(
    r"C:\PBR\rl\SO101\lift_scene.xml"
)

model = mujoco.MjModel.from_xml_path(
    str(MODEL_PATH)
)

data = mujoco.MjData(model)

cube_body_id = mujoco.mj_name2id(
    model,
    mujoco.mjtObj.mjOBJ_BODY,
    "cube",
)

print("XML 로드 성공")
print("cube body ID:", cube_body_id)

mujoco.mj_forward(
    model,
    data
)

print(
    "초기 cube 위치:",
    data.xpos[cube_body_id]
)

with mujoco.viewer.launch_passive(
    model,
    data,
    show_left_ui=True,
    show_right_ui=True,
) as viewer:

    viewer.cam.lookat[:] = [
        0.10,
        0.00,
        0.10,
    ]

    viewer.cam.distance = 0.65
    viewer.cam.azimuth = 140
    viewer.cam.elevation = -25

    while viewer.is_running():

        mujoco.mj_step(
            model,
            data
        )

        viewer.sync()

        time.sleep(
            model.opt.timestep
        )
