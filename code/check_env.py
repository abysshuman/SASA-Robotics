from stable_baselines3.common.env_checker import check_env

from so101_env import SO101ReachEnv

env = SO101ReachEnv()

print("=== Gymnasium 환경 검사 시작 ===")

check_env(
    env,
    warn=True,
)

print("=== 환경 검사 통과 ===")

obs, info = env.reset()

print()
print("Observation shape:")
print(obs.shape)

print()
print("초기 distance:")
print(info["distance"])

print()
print("Random action 테스트 시작")

for step in range(1000):

    action = (
        env.action_space.sample()
    )

    (
        obs,
        reward,
        terminated,
        truncated,
        info,
    ) = env.step(action)

    if step % 100 == 0:

        print(
            "step =",
            step,
            "| distance =",
            round(
                info["distance"],
                4
            ),
            "| reward =",
            round(
                reward,
                4
            ),
        )

    if terminated or truncated:

        obs, info = env.reset()

print()
print("=== Random action 테스트 완료 ===")
