from pathlib import Path
import mujoco

MODEL_PATH = (
    Path(__file__).parent
    / "SO-ARM100"
    / "Simulation"
    / "SO101"
    / "scene.xml"
)

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))

print("MODEL:", MODEL_PATH)
print()
print("nq =", model.nq)
print("nv =", model.nv)
print("nu =", model.nu)

print("\n=== JOINTS ===")
for i in range(model.njnt):
    name = mujoco.mj_id2name(
        model,
        mujoco.mjtObj.mjOBJ_JOINT,
        i
    )

    print(
        i,
        name,
        "range =",
        model.jnt_range[i]
    )

print("\n=== ACTUATORS ===")
for i in range(model.nu):
    name = mujoco.mj_id2name(
        model,
        mujoco.mjtObj.mjOBJ_ACTUATOR,
        i
    )

    print(
        i,
        name,
        "ctrlrange =",
        model.actuator_ctrlrange[i]
    )

print("\n=== SITES ===")
for i in range(model.nsite):
    name = mujoco.mj_id2name(
        model,
        mujoco.mjtObj.mjOBJ_SITE,
        i
    )

    print(i, name)
