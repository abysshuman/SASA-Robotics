"""Watch frozen V18 GRASP -> V24 SAC+original HOLD guard in one GUI.

The viewer owns separate rendering model/data, so GUI sync, sliders, mouse
perturbations and mj_forward never alter the policy's live physics. Only wall
clock playback speed changes. No training, teacher or scripted fallback.
"""
from __future__ import annotations

import argparse
import copy
import json
import threading
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

import mujoco
import numpy as np
import torch
from stable_baselines3 import SAC

from eval_v18_v24_composed_train import V24_RUN, attach_live, csv_write, dump, sha
from eval_v23_hold_velocity_guard_ab import HoldVelocityGuard
from pregrasp_bc_env_v13_absolute import SO101PregraspBCEnvV13Absolute
from pregrasp_lift_sac_env_v22 import TEACHER_MAX_DELTA
from pregrasp_recurrent_policy_v18 import RecurrentImitationActor
from train_pregrasp_lift_sac_v20 import ROOT, SEED, V18_DIR, load_inputs

RUNTIME = Path(__file__).resolve().parent

class AutonomousDemo:
    """The evaluated controller, with explicit user-triggered episode restart."""

    def __init__(self, condition):
        manifest, self.dataset, self.norm = load_inputs()
        allowed = sum((manifest["split"][k] for k in ("train", "validation", "test")), [])
        if condition not in allowed:
            raise ValueError("Unknown verified condition. Choose one of: " + ", ".join(allowed))
        self.condition = condition
        v18_meta_path = V18_DIR / "metadata.json"
        v24_meta_path = V24_RUN / "metadata.json"
        v18 = json.loads(v18_meta_path.read_text(encoding="utf-8"))
        v24 = json.loads(v24_meta_path.read_text(encoding="utf-8"))
        if v24["selected_checkpoint"]["additional_online_steps"] != 15000:
            raise RuntimeError("Expected the fixed V24 selected15k checkpoint")
        self.v18_path = (ROOT / v18["policy_path"]).resolve()
        self.v24_path = (ROOT / v24["selected_checkpoint"]["checkpoint"]).resolve()
        self.calibration = copy.deepcopy(v24["guard_calibration"])
        if (self.calibration["base_margin_rad"] != 0.0011680496717296764 or
                self.calibration["braking_deceleration_rad_s2"] != 0.015593978030406368):
            raise RuntimeError("Original HOLD guard constants changed")
        self.input_hashes = {str(p.resolve()): sha(p) for p in (
            self.v18_path, self.v24_path, v18_meta_path, v24_meta_path,
            RUNTIME / "eval_v18_v24_composed_train.py", RUNTIME / "eval_v23_hold_velocity_guard_ab.py",
            RUNTIME / "pregrasp_lift_sac_env_v20.py", RUNTIME / "pregrasp_lift_sac_env_v21.py",
            RUNTIME / "pregrasp_lift_sac_env_v22.py", RUNTIME / "pregrasp_bc_env.py",
            RUNTIME / "pregrasp_bc_env_v11.py", RUNTIME / "pregrasp_bc_env_v13_absolute.py")}
        self.actor = RecurrentImitationActor()
        self.actor.load_state_dict(torch.load(self.v18_path, map_location="cpu", weights_only=True)["state_dict"])
        self.actor.eval()
        self.sac = SAC.load(self.v24_path, device="cpu")
        self.sac.policy.set_training_mode(False)
        for model in (self.actor, self.sac.policy):
            for parameter in model.parameters():
                parameter.requires_grad_(False)
        package = manifest["source_package"]
        self.base = SO101PregraspBCEnvV13Absolute(package, condition=condition, max_steps=400)
        self.lift = HoldVelocityGuard(package, (ROOT / v24["snapshot_bank"]).resolve(), self.norm,
                                      level=4, max_steps=350, calibration=self.calibration)
        self.run_number = 0
        self.reset()

    def reset(self):
        # After a completed run, restore the original V18 absolute decoder
        # before the environment's unchanged pregrasp initialization/settling.
        if "_apply_action" in self.base.__dict__:
            del self.base._apply_action
        self.obs, self.info = self.base.reset(seed=SEED, options={"condition": self.condition})
        self.stage = "GRASP"; self.done = False; self.hidden = None
        self.global_step = 0; self.grasp_steps = 0; self.sac_steps = 0; self.ready_streak = 0
        self.grasp_ready_step = None; self.first5 = None; self.continuity = None
        self.hold = self.longest = self.hold_resets = self.bilateral_steps = 0
        self.reset_reasons = {}; self.max_relative = self.max_wrist = self.max_bound = 0.
        self.maximum_lift = float(self.info["lift_height"])
        self.maximum_valid_lift = 0.; self.reason = None
        self.rows = []; self.run_number += 1

    def tick(self):
        if self.done:
            return
        acting_stage = self.stage
        self.global_step += 1
        before = self.base.targets[:5].copy()
        if self.stage == "GRASP":
            with torch.no_grad():
                action, self.hidden = self.actor.step(torch.as_tensor(self.norm.apply(self.obs))[None, :], self.hidden)
            action = action[0].cpu().numpy()
            self.obs, _, term, trunc, self.info = self.base.step(action)
            self.grasp_steps += 1
            good = bool(self.info["gripper_command"] == "CLOSE"
                        and abs(self.info["gripper_target"] - self.base.GRIPPER_CLOSED) <= 1e-9
                        and self.info["fixed_contact"] and self.info["moving_contact"]
                        and abs(self.info["gripper_qvel"]) <= .05)
            self.ready_streak = self.ready_streak + 1 if good else 0
            if self.ready_streak >= 5:
                self.grasp_ready_step = self.grasp_steps
                reference = tuple(a.copy() for a in self.base.hand_relative_cube_pose())
                self.continuity = attach_live(self.lift, self.base, self.condition, reference,
                                              self.norm.apply(self.obs).copy())
                self.hidden = None
                self.obs = self.lift._observation()
                self.stage = "LIFT/HOLD"
                print(f"SWITCH at V18 step {self.grasp_steps}: same live physics/targets, no reset", flush=True)
            elif term or trunc:
                self.done = True; self.stage = "FAILED"; self.reason = "grasp_ready_not_acquired"
        else:
            action = self.sac.predict(self.obs, deterministic=True)[0]
            self.obs, _, term, trunc, self.info = self.lift.step(action)
            self.sac_steps += 1
            delta = self.base.targets[:5] - before
            excess = float(np.maximum(np.abs(delta) - TEACHER_MAX_DELTA, 0.).max())
            self.max_bound = max(self.max_bound, excess)
            if excess > 1e-12:
                raise RuntimeError("Bounded-delta violation")
            flags = {"height": self.info["lift_height"] >= .05,
                     "floor": not self.info["floor_contact"], "bilateral": bool(self.info["bilateral"]),
                     "relative": self.info["relative_position_error"] <= .01,
                     "joint": self.info["joint_limit_violation"] <= 1e-6,
                     "finite": bool(np.isfinite(self.base.data.qpos).all() and np.isfinite(self.base.data.qvel).all())}
            previous = self.hold
            self.hold = self.hold + 1 if all(flags.values()) else 0
            self.longest = max(self.longest, self.hold)
            if self.hold != self.info["valid_hold_steps"]:
                raise RuntimeError("Strict valid-hold counter mismatch")
            if previous and not self.hold:
                self.hold_resets += 1
                for key, value in flags.items():
                    if not value:
                        self.reset_reasons[key] = self.reset_reasons.get(key, 0) + 1
            if self.first5 is None and flags["height"]:
                self.first5 = self.sac_steps
            if all(flags.values()):
                self.maximum_valid_lift = max(self.maximum_valid_lift, float(self.info["lift_height"]))
            self.bilateral_steps += int(self.info["bilateral"])
            self.max_relative = max(self.max_relative, float(self.info["relative_position_error"]))
            q = self.base.get_joint_positions()[3]
            limits = self.base.model.jnt_range[self.base.joint_ids[3]]
            self.max_wrist = max(self.max_wrist, float(max(limits[0] - q, q - limits[1], 0.)))
            if term or trunc:
                self.done = True; self.reason = self.info["termination_reason"]
                self.stage = "SUCCESS" if self.longest >= 150 else "FAILED"
        self.maximum_lift = max(self.maximum_lift, float(self.info["lift_height"]))
        self.rows.append({"run": self.run_number, "condition": self.condition, "stage": acting_stage,
                          "global_step": self.global_step, "sac_step": self.sac_steps,
                          "time": float(self.base.data.time), "action": action.tolist(),
                          "targets": self.base.targets.tolist(), "qpos": self.base.data.qpos.tolist(),
                          "qvel": self.base.data.qvel.tolist(), "lift_height": float(self.info["lift_height"]),
                          "bilateral": bool(self.info["fixed_contact"] and self.info["moving_contact"]),
                          "hold": self.hold, "relative_translation": self.info.get("relative_position_error"),
                          "joint_violation": self.info.get("joint_limit_violation"),
                          "guard_active": bool(self.lift.hold_mode) if acting_stage != "GRASP" else False})

    def result(self):
        return {"run": self.run_number, "condition": self.condition, "stage": self.stage,
                "finished": self.done, "grasp_ready_step": self.grasp_ready_step,
                "switch_step": self.grasp_ready_step, "first_5cm_step": self.first5,
                "sac_steps": self.sac_steps, "maximum_raw_lift": self.maximum_lift,
                "maximum_valid_lift": self.maximum_valid_lift, "bilateral_duration": self.bilateral_steps,
                "maximum_relative_translation": self.max_relative, "maximum_wrist_exceed": self.max_wrist,
                "longest_valid_hold": self.longest, "hold_reset_count": self.hold_resets,
                "reset_reasons": self.reset_reasons, "success_1s": self.longest >= 50,
                "success_3s": self.longest >= 150, "termination_reason": self.reason,
                "target_bound_violation": self.max_bound,
                "switch_continuity_passed": self.continuity["all_checks_passed"] if self.continuity else None,
                "switch_target_jump": self.continuity["target_jump_max_rad"] if self.continuity else None}

    def save_run(self, out):
        dump(out / f"run_{self.run_number:03d}.json", self.result())
        csv_write(out / f"run_{self.run_number:03d}_steps.csv", self.rows)

    def close(self):
        if "_apply_action" in self.base.__dict__:
            del self.base._apply_action
        self.lift.close(); self.base.close(); self.dataset.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--condition", default="nominal", help="Default nominal; named conditions from original metadata only")
    parser.add_argument("--speed", type=float, default=1., help="Wall-clock playback multiplier; physics timestep is unchanged")
    parser.add_argument("--start-paused", action="store_true", help="Press Space to start")
    parser.add_argument("--headless", action="store_true", help="Controller verification only; no GUI; exits when finished")
    parser.add_argument("--exit-on-finish", action="store_true", help="Close GUI automatically after one run")
    args = parser.parse_args()
    if not np.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed must be positive and finite")
    torch.set_num_threads(1)
    stamp = datetime.now(timezone(timedelta(hours=9))).strftime("%Y%m%d_%H%M%S_%f")
    out = ROOT / "logs/v18_v24_viewer" / stamp; out.mkdir(parents=True)
    demo = AutonomousDemo(args.condition)
    report = {"condition": args.condition, "models": {"V18": str(demo.v18_path), "V24": str(demo.v24_path)},
              "mode": "headless" if args.headless else "GUI", "guard_calibration": demo.calibration,
              "teacher_actions": 0, "training_updates": 0, "physics_modified": False,
              "rendering_uses_separate_model_data": not args.headless, "runs": []}
    print("V18 GRASP -> V24 SAC + fixed HOLD guard (no training)", flush=True)
    print("Condition:", args.condition, "| Space: pause/resume | R: restart | Esc: close", flush=True)
    print("Logs:", out, flush=True)
    try:
        if args.headless:
            while not demo.done:
                demo.tick()
            demo.save_run(out); report["runs"].append(demo.result())
        else:
            import mujoco.viewer
            # Render objects are disposable. launch_passive invokes mj_forward
            # and viewer sync can accept mouse/UI edits, so NEVER bind it to
            # the live policy model/data used by the measured controller.
            print("Preparing isolated rendering model...", flush=True)
            render_model = copy.copy(demo.base.model)
            render_data = mujoco.MjData(render_model)
            mujoco.mj_copyData(render_data, render_model, demo.base.data)
            paused = threading.Event(); restart = threading.Event()
            if args.start_paused:
                paused.set()
            def key_callback(key):
                if key == 32:
                    paused.clear() if paused.is_set() else paused.set()
                elif key in (ord("R"), ord("r")):
                    restart.set()
            recorded = False
            print("Opening MuJoCo window...", flush=True)
            with mujoco.viewer.launch_passive(render_model, render_data, key_callback=key_callback,
                                              show_left_ui=False, show_right_ui=False) as viewer:
                print("GUI ready. Space: start/pause, R: replay", flush=True)
                viewer.cam.lookat[:] = [.12, 0., .16]
                viewer.cam.distance = .82; viewer.cam.azimuth = 140; viewer.cam.elevation = -23
                while viewer.is_running():
                    start = time.perf_counter()
                    if restart.is_set():
                        restart.clear()
                        if not recorded:
                            demo.save_run(out); report["runs"].append(demo.result())
                        demo.reset(); recorded = False
                        paused.clear()
                        print("RESTART", demo.run_number, flush=True)
                    if not paused.is_set() and not demo.done:
                        demo.tick()
                    if demo.done and not recorded:
                        demo.save_run(out); report["runs"].append(demo.result()); recorded = True
                        dump(out / "summary.json", report)
                        print(json.dumps(demo.result(), ensure_ascii=False), flush=True)
                    with viewer.lock():
                        mujoco.mj_copyData(render_data, render_model, demo.base.data)
                    state = "PAUSED" if paused.is_set() and not demo.done else demo.stage
                    viewer.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                        "V18 -> V24\nCondition\nStage\nLift\nValid HOLD\nGrasp ready\nControls",
                        f"Autonomous simulation\n{demo.condition}\n{state}\n{float(demo.info['lift_height'])*1000:.1f} mm\n"
                        f"{demo.hold}/150 ({demo.hold*.02:.2f}s)\n{demo.grasp_ready_step or '-'}\nSpace: pause | R: replay | Esc: close"))
                    viewer.sync(state_only=True)
                    if demo.done and args.exit_on_finish:
                        break
                    period = demo.base.model.opt.timestep * demo.base.frame_skip / args.speed
                    time.sleep(max(0., (1 / 30 if demo.done or paused.is_set() else period) - (time.perf_counter() - start)))
                if not recorded:
                    demo.save_run(out); report["runs"].append(demo.result())
        report["protected_files_unchanged"] = {p: sha(p) == digest for p, digest in demo.input_hashes.items()}
        if not all(report["protected_files_unchanged"].values()):
            raise RuntimeError("Frozen controller input changed")
        dump(out / "summary.json", report)
        print("FINISHED", out, flush=True)
    except BaseException as error:
        report["error"] = repr(error); dump(out / "summary.json", report)
        raise
    finally:
        demo.close()


if __name__ == "__main__":
    main()
