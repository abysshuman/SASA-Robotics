from pathlib import Path
import time
import msvcrt

import mujoco
import mujoco.viewer
import numpy as np

MODEL_PATH = (
    Path(__file__).parent
    / "SO101"
    / "lift_scene.xml"
)

GRIPPER_CLOSED = -0.1745
GRIPPER_OPEN = 1.7453

ACTUATORS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
]

model = mujoco.MjModel.from_xml_path(
    str(MODEL_PATH)
)

data = mujoco.MjData(model)

# -----------------------------
# Actuator ID 찾기
# -----------------------------

actuator_ids = []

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

    actuator_ids.append(actuator_id)

actuator_ids = np.array(
    actuator_ids,
    dtype=np.int32
)

# -----------------------------
# Cube / Gripper 위치 확인용
# -----------------------------

cube_body_id = mujoco.mj_name2id(
    model,
    mujoco.mjtObj.mjOBJ_BODY,
    "cube",
)

gripper_site_id = mujoco.mj_name2id(
    model,
    mujoco.mjtObj.mjOBJ_SITE,
    "gripperframe",
)

if cube_body_id == -1:
    raise RuntimeError("cube를 찾지 못했습니다.")

if gripper_site_id == -1:
    raise RuntimeError(
        "gripperframe을 찾지 못했습니다."
    )

# -----------------------------
# 제어 범위
# -----------------------------

ctrl_low = model.actuator_ctrlrange[
    actuator_ids, 0
]

ctrl_high = model.actuator_ctrlrange[
    actuator_ids, 1
]

# 초기 목표 각도
targets = np.zeros(
    6,
    dtype=np.float64
)

# 처음에는 gripper를 완전히 열어둠
targets[5] = GRIPPER_OPEN

data.ctrl[actuator_ids] = targets

# 현재 선택된 관절
selected = 0

# 한 번 키를 누를 때 움직이는 양
STEP = 0.05

def print_help():

    print()
    print("========================================")
    print("SO-101 수동 조종")
    print("========================================")
    print("1 : shoulder_pan")
    print("2 : shoulder_lift")
    print("3 : elbow_flex")
    print("4 : wrist_flex")
    print("5 : wrist_roll")
    print("6 : gripper")
    print()
    print("+ : 선택 관절 +방향")
    print("- : 선택 관절 -방향")
    print()
    print("O : gripper 완전히 열기")
    print("C : gripper 완전히 닫기")
    print()
    print("P : 현재 상태 출력")
    print("R : 로봇 목표값 초기화")
    print("Q : 종료")
    print("========================================")
    print()

def print_status():

    cube_pos = data.xpos[
        cube_body_id
    ].copy()

    gripper_pos = data.site_xpos[
        gripper_site_id
    ].copy()

    distance = np.linalg.norm(
        cube_pos - gripper_pos
    )

    print()
    print("------------ 현재 상태 ------------")

    for i, name in enumerate(ACTUATORS):

        marker = " <==" if i == selected else ""

        print(
            f"{i + 1}. {name:15s} "
            f"{targets[i]: .4f}"
            f"{marker}"
        )

    print()
    print(
        "Cube position:",
        np.round(cube_pos, 4)
    )

    print(
        "Gripper position:",
        np.round(gripper_pos, 4)
    )

    print(
        "Gripper-Cube distance:",
        round(float(distance), 4),
        "m"
    )

    print(
        "Cube height:",
        round(float(cube_pos[2]), 4),
        "m"
    )

    print("-----------------------------------")
    print()

print_help()

with mujoco.viewer.launch_passive(
    model,
    data,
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

    running = True

    while viewer.is_running() and running:

        # -------------------------
        # 키보드 입력
        # -------------------------

        if msvcrt.kbhit():

            key = msvcrt.getch()

            try:
                key = key.decode(
                    "utf-8"
                ).lower()
            except:
                key = ""

            # 관절 선택
            if key in [
                "1",
                "2",
                "3",
                "4",
                "5",
                "6",
            ]:

                selected = int(key) - 1

                print(
                    "선택:",
                    ACTUATORS[selected]
                )

            # + 방향
            elif key in ["+", "="]:

                targets[selected] += STEP

                targets[selected] = np.clip(
                    targets[selected],
                    ctrl_low[selected],
                    ctrl_high[selected],
                )

                print(
                    ACTUATORS[selected],
                    "=",
                    round(
                        float(
                            targets[selected]
                        ),
                        4,
                    ),
                )

            # - 방향
            elif key == "-":

                targets[selected] -= STEP

                targets[selected] = np.clip(
                    targets[selected],
                    ctrl_low[selected],
                    ctrl_high[selected],
                )

                print(
                    ACTUATORS[selected],
                    "=",
                    round(
                        float(
                            targets[selected]
                        ),
                        4,
                    ),
                )

            # gripper OPEN
            elif key == "o":

                targets[5] = GRIPPER_OPEN

                print(
                    "GRIPPER OPEN:",
                    GRIPPER_OPEN
                )

            # gripper CLOSE
            elif key == "c":

                targets[5] = GRIPPER_CLOSED

                print(
                    "GRIPPER CLOSE:",
                    GRIPPER_CLOSED
                )

            # 상태 출력
            elif key == "p":

                print_status()

            # 초기화
            elif key == "r":

                targets[:] = 0.0

                targets[5] = (
                    GRIPPER_OPEN
                )

                print("목표값 초기화")

            # 종료
            elif key == "q":

                running = False

        # -------------------------
        # 목표값 적용
        # -------------------------

        data.ctrl[
            actuator_ids
        ] = targets

        # -------------------------
        # MuJoCo 진행
        # -------------------------

        mujoco.mj_step(
            model,
            data
        )

        viewer.sync()

        time.sleep(
            model.opt.timestep
        )
