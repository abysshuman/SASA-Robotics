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

ACTUATORS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

actuator_ids = {}

print("=== ACTUATOR 정보 ===")

for name in ACTUATORS:

    actuator_id = mujoco.mj_name2id(
        model,
        mujoco.mjtObj.mjOBJ_ACTUATOR,
        name,
    )

    if actuator_id == -1:
        raise RuntimeError(
            f"{name} actuator를 찾지 못했습니다."
        )

    actuator_ids[name] = actuator_id

    print(
        name,
        "ID:",
        actuator_id,
        "range:",
        model.actuator_ctrlrange[actuator_id],
    )

data.ctrl[:] = 0.0

with mujoco.viewer.launch_passive(
    model,
    data,
    show_left_ui=True,
    show_right_ui=True,
) as viewer:

    for name in ACTUATORS:

        if not viewer.is_running():
            break

        print()
        print("========================")
        print("현재 테스트:", name)
        print("========================")

        actuator_id = actuator_ids[name]

        # 해당 관절의 control range
        low = model.actuator_ctrlrange[
            actuator_id, 0
        ]

        high = model.actuator_ctrlrange[
            actuator_id, 1
        ]

        # 너무 끝까지 움직이지 않고
        # 중간 정도만 사용
        test_positive = high * 0.3
        test_negative = low * 0.3

        # ---------------------
        # 중앙
        # ---------------------
        print(name, "-> 0")

        data.ctrl[actuator_id] = 0.0

        start = time.time()

        while (
            viewer.is_running()
            and time.time() - start < 2
        ):

            mujoco.mj_step(model, data)
            viewer.sync()

            time.sleep(model.opt.timestep)

        # ---------------------
        # + 방향
        # ---------------------
        print(name, "->", test_positive)

        data.ctrl[actuator_id] = test_positive

        start = time.time()

        while (
            viewer.is_running()
            and time.time() - start < 2
        ):

            mujoco.mj_step(model, data)
            viewer.sync()

            time.sleep(model.opt.timestep)

        # ---------------------
        # - 방향
        # ---------------------
        print(name, "->", test_negative)

        data.ctrl[actuator_id] = test_negative

        start = time.time()

        while (
            viewer.is_running()
            and time.time() - start < 2
        ):

            mujoco.mj_step(model, data)
            viewer.sync()

            time.sleep(model.opt.timestep)

        # 다시 0
        data.ctrl[actuator_id] = 0.0

    print()
    print("모든 actuator 테스트 완료")

    while viewer.is_running():

        mujoco.mj_step(model, data)
        viewer.sync()

        time.sleep(model.opt.timestep)
