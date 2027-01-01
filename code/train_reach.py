from pathlib import Path
import argparse

from stable_baselines3 import SAC
from stable_baselines3.common.monitor import Monitor

from so101_env import SO101ReachEnv

# =============================
# 명령행 옵션
# =============================

parser = argparse.ArgumentParser()

parser.add_argument(
    "--steps",
    type=int,
    default=20_000,   # 기본값을 2만 step으로 변경
)

args = parser.parse_args()

# =============================
# 저장 폴더
# =============================

ROOT = Path(__file__).parent

MODEL_DIR = ROOT / "models"

MODEL_DIR.mkdir(
    exist_ok=True
)

# =============================
# 환경
# =============================

env = SO101ReachEnv(
    randomize_cube=True
)

env = Monitor(env)

# =============================
# SAC
# =============================

model = SAC(
    policy="MlpPolicy",
    env=env,

    learning_rate=3e-4,

    buffer_size=200_000,

    learning_starts=5_000,

    batch_size=256,

    gamma=0.99,

    train_freq=1,

    gradient_steps=1,

    verbose=1,

    device="auto",
)

# =============================
# 저장 경로
# =============================

save_path = (
    MODEL_DIR
    / "reach_random_sac"
)

print()
print("=============================")
print("SO-101 Random Reach 학습 시작")
print("Timesteps:", args.steps)
print("=============================")
print()

# =============================
# 학습
# =============================

try:

    model.learn(
        total_timesteps=args.steps
    )

    print()
    print("정상적으로 학습 완료")

except KeyboardInterrupt:

    print()
    print("=============================")
    print("Ctrl+C 입력")
    print("학습을 중간 종료합니다.")
    print("현재까지 학습한 모델을 저장합니다.")
    print("=============================")

finally:

    model.save(
        str(save_path)
    )

    env.close()

    print()
    print("=============================")
    print("모델 저장 완료")
    print(
        "저장:",
        str(save_path) + ".zip"
    )
    print("=============================")
