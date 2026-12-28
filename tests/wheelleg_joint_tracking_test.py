"""Day 7 关节跟踪/真实动力学实验 Python 回归。"""

from __future__ import annotations

import csv
import hashlib
import json
import math
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.joint_tracking import (  # noqa: E402
    DEFAULT_ACTIVE_LEG_POSITION_RAD,
    JointTrackingAdapter,
)
from hal.sim.wheelleg.constants import ACTIVE_16DOF_REFERENCE_INDICES  # noqa: E402
from hal.sim.wheelleg.tracking_experiments import (  # noqa: E402
    LIFT_DURATION_S,
    LIFT_SAMPLES,
    PROTECTION_SCENARIOS,
    STATIC_DURATION_S,
    STATIC_SAMPLES,
    _summarize_protection,
    run_tracking_experiments,
)


def check(condition: bool, message: str) -> None:
    """断言条件为真，否则抛出带说明的 AssertionError。

    参数：
        condition: 必须为真的条件。
        message: 失败说明。
    """
    if not condition:
        raise AssertionError(message)


def _artifact_hashes(directory: Path, names: tuple[str, ...]) -> dict[str, str]:
    """计算若干实验产物的 SHA-256，用于重复运行字节一致性比较。

    参数：
        directory: 产物目录。
        names: 文件名序列。
    返回：
        文件名到十六进制 SHA-256 的字典。
    """
    result = {}
    for name in names:
        path = directory / name
        check(path.is_file(), f"missing artifact: {name}")
        result[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    return result


def test_joint_tracking_adapter_statuses() -> None:
    """验证Python跟踪适配成功、急停、参考失效、观测超时自动停车/锁存/恢复与reset。"""
    # 使用轻量编码器等价观测，不在父进程加载约0.9GB的MuJoCo模型；
    # 真实模型只在三个隔离子进程中各自加载一次。
    leg_positions = np.zeros(12, dtype=np.float64)
    for active_index, reference_index in enumerate(
        ACTIVE_16DOF_REFERENCE_INDICES[:8]
    ):
        leg_positions[reference_index] = DEFAULT_ACTIVE_LEG_POSITION_RAD[active_index]
    observation = SimpleNamespace(
        time_s=0.0,
        base_position_m=np.array([0.0, 0.0, 0.42]),
        base_quaternion_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
        base_linear_velocity_mps=np.zeros(3),
        base_angular_velocity_rad_s=np.zeros(3),
        leg_joint_positions_rad=leg_positions,
        leg_joint_velocities_rad_s=np.zeros(12),
        wheel_positions_rad=np.zeros(4),
        wheel_velocities_rad_s=np.zeros(4),
        joint_torques_nm=np.zeros(16),
        wheel_contact_mask=15,
        motor_saturated_mask=0,
        age_s=0.0,
    )
    tracker = JointTrackingAdapter()
    positions = np.zeros(12, dtype=np.float64)
    positions[:8] = DEFAULT_ACTIVE_LEG_POSITION_RAD
    velocities = np.zeros(12, dtype=np.float64)
    reference = tracker.make_reference(positions, velocities)
    result = tracker.update(observation, reference, now_s=observation.time_s)
    check(result["status"] == 0 and result["status_name"] == "ok" and
          result["action_written"] and
          np.allclose(result["action"]["position_rad"][:8], positions[:8]) and
          np.allclose(result["action"]["velocity_rad_s"][8:12], 0.0) and
          result["diagnostics"]["update_count"] == 1 and
          result["diagnostics"]["max_position_error_rad"] == 0.0,
          "matching default reference succeeds and writes positions/zero wheels")
    check(result["action"]["joint_count"] == 12 and
          result["action"]["command_sequence"] == 1,
          "C ABI action count and sequence mapped")

    # 急停：安全保持当前位置和零轮速；锁存持续到reset。
    emergency = tracker.update(
        observation, reference, now_s=observation.time_s,
        config={"emergency_stop_requested": True},
    )
    check(emergency["status"] == 11 and
          emergency["status_name"] == "emergency_stop" and
          emergency["action_written"] and
          emergency["diagnostics"]["emergency_stop_latched"] and
          np.allclose(emergency["action"]["position_rad"][:8],
                      result["action"]["position_rad"][:8]) and
          np.allclose(emergency["action"]["velocity_rad_s"][8:12], 0.0),
          "emergency stop latches and emits hold-position/zero-wheel action")
    latched = tracker.update(observation, reference, now_s=observation.time_s)
    check(latched["status"] == 11 and latched["diagnostics"]["emergency_stop_latched"],
          "emergency latch persists without explicit request")
    tracker.reset()
    recovered = tracker.update(observation, reference, now_s=observation.time_s)
    check(recovered["status"] == 0 and not recovered["diagnostics"]["emergency_stop_latched"],
          "reset clears emergency latch")

    # 观测超时也必须显式写安全动作：轮速0、腿使用上一次有效指令锁存保持。
    stale = tracker.update(
        observation, reference, now_s=observation.time_s + 0.2
    )
    check(stale["status"] == 3 and stale["status_name"] == "stale_observation" and
          stale["action_written"] and
          stale["diagnostics"]["action_written"] and
          stale["diagnostics"]["consecutive_observation_loss_cycles"] == 1 and
          not stale["diagnostics"]["observation_loss_latched"] and
          np.allclose(stale["action"]["position_rad"][:8], positions[:8]) and
          np.allclose(stale["action"]["velocity_rad_s"][8:12], 0.0) and
          stale["diagnostics"]["last_status"] == 3,
          "stale observation writes trusted hold and explicitly zeroes all wheel targets")

    # 上游参考标记无效：返回 reference_unavailable 并写当前位置保持动作。
    invalid_reference = tracker.make_reference(
        positions, velocities, valid=False
    )
    unavailable = tracker.update(
        observation, invalid_reference, now_s=observation.time_s
    )
    actual_hold = np.array(
        [observation.leg_joint_positions_rad[i]
         for i in (1, 2, 4, 5, 7, 8, 10, 11)], dtype=np.float64
    )
    check(unavailable["status"] == 5 and
          unavailable["status_name"] == "reference_unavailable" and
          unavailable["action_written"] and
          np.allclose(unavailable["action"]["position_rad"][:8], actual_hold) and
          np.allclose(unavailable["action"]["velocity_rad_s"][8:12], 0.0),
          "invalid/IK-failed reference outputs measure-position hold action")
    # C ABI显式action_written：原始reference.valid=2在映射前被拒绝，不写动作，
    # Python不得再按状态码猜测action已更新。
    wheel_velocities = np.zeros(12, dtype=np.float64)
    wheel_velocities[8:12] = 3.0
    wheel_reference = tracker.make_reference(positions, wheel_velocities)
    tracker.reset()
    rearm_completed = tracker.update(
        observation, wheel_reference, now_s=observation.time_s
    )
    check(rearm_completed["status"] == 0 and
          rearm_completed["action_written"] and
          np.allclose(rearm_completed["action"]["velocity_rad_s"][8:12], 0.0),
          "reset from fault completes same-pose rearm with wheels0 on completion cycle")
    wheel_result = tracker.update(
        observation, wheel_reference, now_s=observation.time_s
    )
    check(wheel_result["status"] == 0 and
          np.allclose(wheel_result["action"]["velocity_rad_s"][8:12], 3.0) and
          wheel_result["diagnostics"]["action_written"],
          "pre-trigger wheel velocity target 3 rad/s and explicit action_written")
    bad_reference = tracker.make_reference(positions, velocities)
    bad_reference.valid = 2
    bad_result = tracker.update(
        observation, bad_reference, now_s=observation.time_s
    )
    check(bad_result["status"] == 4 and
          bad_result["status_name"] == "invalid_reference" and
          bad_result["action_written"] and
          bad_result["diagnostics"]["action_written"] and
          bad_result["diagnostics"]["last_status"] == 4 and
          np.allclose(bad_result["action"]["velocity_rad_s"][8:12], 0.0) and
          np.allclose(bad_result["action"]["position_rad"][:8], positions[:8]),
          "raw invalid reference writes hold/zero-wheel stop with action_written=true")
    # 同一周期非法参考 + 合法急停：急停优先并真正写停止动作。
    tracker.reset()
    tracker.update(observation, wheel_reference, now_s=observation.time_s)
    emergency_bad_reference = tracker.update(
        observation, bad_reference, now_s=observation.time_s,
        config={"emergency_stop_requested": True},
    )
    check(emergency_bad_reference["status"] == 11 and
          emergency_bad_reference["action_written"] and
          emergency_bad_reference["diagnostics"]["emergency_stop_latched"] and
          np.allclose(emergency_bad_reference["action"]["velocity_rad_s"][8:12], 0.0),
          "emergency priority over raw invalid reference writes zero wheel stop action")
    # 急停与观测超时同周期：仍下发轮速0安全保持，而不是保留旧3 rad/s指令。
    tracker.reset()
    tracker.update(observation, wheel_reference, now_s=observation.time_s)
    stale_emergency = tracker.update(
        observation, wheel_reference, now_s=observation.time_s + 0.2,
        config={"emergency_stop_requested": True},
    )
    check(stale_emergency["status"] == 11 and
          stale_emergency["action_written"] and
          stale_emergency["diagnostics"]["action_written"] and
          stale_emergency["diagnostics"]["emergency_stop_latched"] and
          np.allclose(stale_emergency["action"]["velocity_rad_s"][8:12], 0.0) and
          np.allclose(stale_emergency["action"]["position_rad"][:8], positions[:8]),
          "emergency with stale observation bypasses stale and overwrites wheel target with zero")
    # 独立急停接口不依赖普通配置；非法普通参数与急停同周期也不再被Python阻断。
    tracker.reset()
    tracker.request_emergency_stop()
    independent_emergency = tracker.update(
        observation, wheel_reference, now_s=observation.time_s,
        config={"max_command_rate_rad_s": 0.0},
    )
    check(independent_emergency["status"] == 11 and
          independent_emergency["action_written"] and
          independent_emergency["diagnostics"]["emergency_stop_latched"] and
          np.allclose(independent_emergency["action"]["velocity_rad_s"][8:12], 0.0),
          "Python request_emergency_stop latches independently of normal config")
    latched_bad_reference = tracker.update(
        observation, bad_reference, now_s=observation.time_s
    )
    check(latched_bad_reference["status"] == 11 and
          latched_bad_reference["action_written"] and
          latched_bad_reference["diagnostics"]["emergency_stop_latched"] and
          np.allclose(latched_bad_reference["action"]["velocity_rad_s"][8:12], 0.0),
          "internally latched Python/C ABI emergency bypasses raw invalid reference")
    tracker.reset()
    python_invalid_emergency = tracker.update(
        observation, wheel_reference, now_s=observation.time_s,
        config={"max_command_rate_rad_s": 0.0, "emergency_stop_requested": True},
    )
    check(python_invalid_emergency["status"] == 11 and
          python_invalid_emergency["action_written"] and
          python_invalid_emergency["diagnostics"]["emergency_stop_latched"] and
          np.allclose(python_invalid_emergency["action"]["velocity_rad_s"][8:12], 0.0),
          "Python invalid normal config + emergency does not raise or block stop action")
    tracker.reset()
    none_rate_emergency = tracker.update(
        observation, wheel_reference, now_s=observation.time_s,
        config={"emergency_stop_requested": True, "max_command_rate_rad_s": None},
    )
    check(none_rate_emergency["status"] == 11 and
          none_rate_emergency["action_written"] and
          none_rate_emergency["diagnostics"]["emergency_stop_latched"] and
          np.allclose(none_rate_emergency["action"]["velocity_rad_s"][8:12], 0.0),
          "emergency + None rate raises no TypeError and writes same-cycle stop")
    tracker.reset()
    damaged_observation = SimpleNamespace(**vars(observation))
    damaged_observation.joint_torques_nm = np.zeros(15, dtype=np.float64)
    damaged_emergency = tracker.update(
        damaged_observation, wheel_reference, now_s=observation.time_s,
        config={"emergency_stop_requested": True},
    )
    check(damaged_emergency["status"] == 11 and
          damaged_emergency["action_written"] and
          damaged_emergency["diagnostics"]["emergency_stop_latched"] and
          np.allclose(damaged_emergency["action"]["velocity_rad_s"][8:12], 0.0),
          "emergency + malformed 15-element torque observation still latches and stops")
    # 观测持续超时即使无急停也自动停车，达到阈值升级故障锁存；reset后可恢复。
    tracker.reset()
    tracker.update(observation, wheel_reference, now_s=observation.time_s)
    for cycle in range(1, 6):
        observation_timeout = tracker.update(
            observation, wheel_reference, now_s=observation.time_s + 0.2
        )
        if cycle < 5:
            check(observation_timeout["status"] == 3 and
                  observation_timeout["action_written"] and
                  observation_timeout["diagnostics"][
                      "consecutive_observation_loss_cycles"
                  ] == cycle and
                  not observation_timeout["diagnostics"]["observation_loss_latched"] and
                  np.allclose(observation_timeout["action"]["velocity_rad_s"][8:12], 0.0),
                  "short observation loss writes wheel stop and counts without latching")
        else:
            check(observation_timeout["status"] == 15 and
                  observation_timeout["status_name"] == "persistent_observation_loss" and
                  observation_timeout["action_written"] and
                  observation_timeout["diagnostics"]["observation_loss_latched"] and
                  np.allclose(observation_timeout["action"]["velocity_rad_s"][8:12], 0.0),
                  "persistent observation loss latches independent wheel-stop fault")
    fresh_after_latch = tracker.update(
        observation, wheel_reference, now_s=observation.time_s
    )
    check(fresh_after_latch["status"] == 15 and
          fresh_after_latch["action_written"] and
          fresh_after_latch["diagnostics"]["observation_loss_latched"] and
          np.allclose(fresh_after_latch["action"]["velocity_rad_s"][8:12], 0.0),
          "persistent observation-loss fault stays latched without explicit reset")
    tracker.reset()
    obs_recovered = tracker.update(
        observation, wheel_reference, now_s=observation.time_s
    )
    check(obs_recovered["status"] == 0 and
          obs_recovered["action_written"] and
          not obs_recovered["diagnostics"]["observation_loss_latched"] and
          obs_recovered["diagnostics"]["consecutive_observation_loss_cycles"] == 0 and
          np.allclose(obs_recovered["action"]["velocity_rad_s"][8:12], 0.0),
          "reset after observation-loss fault completes same-pose rearm wheels0")
    obs_resumed = tracker.update(
        observation, wheel_reference, now_s=observation.time_s
    )
    check(obs_resumed["status"] == 0 and
          np.allclose(obs_resumed["action"]["velocity_rad_s"][8:12], 3.0),
          "normal wheel target re-enabled next cycle after rearm completion")
    for bad_config in (
        {"max_command_rate_rad_s": float("nan")},
        {"max_tracking_error_cycles": 2.9},
        {"max_reference_loss_cycles": 0},
        {"max_observation_loss_cycles": 0},
        {"emergency_stop_requested": 2},
    ):
        try:
            tracker._make_config(bad_config)
        except ValueError:
            pass
        else:
            raise AssertionError(f"invalid tracking config accepted: {bad_config}")
    print(
        "PASS Python tracking adapter / ok + emergency hold/latch/reset + "
        "stale writes wheel-stop hold + observation loss latch/recovery + strict config"
    )
    tracker.close()


def test_invalid_state_rearm_and_frozen_clock() -> None:
    """验证NaN观测自动停车、reset平滑重使能，以及省略now_s时的单调冻结检测。"""
    active_positions = np.zeros(12, dtype=np.float64)
    for active_index, reference_index in enumerate(
        ACTIVE_16DOF_REFERENCE_INDICES[:8]
    ):
        active_positions[reference_index] = DEFAULT_ACTIVE_LEG_POSITION_RAD[active_index]
    observation = SimpleNamespace(
        time_s=0.0,
        base_position_m=np.array([0.0, 0.0, 0.42]),
        base_quaternion_wxyz=np.array([1.0, 0.0, 0.0, 0.0]),
        base_linear_velocity_mps=np.zeros(3),
        base_angular_velocity_rad_s=np.zeros(3),
        leg_joint_positions_rad=active_positions.copy(),
        leg_joint_velocities_rad_s=np.zeros(12),
        wheel_positions_rad=np.zeros(4),
        wheel_velocities_rad_s=np.zeros(4),
        joint_torques_nm=np.zeros(16),
        wheel_contact_mask=15,
        motor_saturated_mask=0,
        age_s=0.0,
    )
    positions = np.zeros(12, dtype=np.float64)
    positions[:8] = DEFAULT_ACTIVE_LEG_POSITION_RAD
    velocities = np.zeros(12, dtype=np.float64)
    velocities[8:12] = 3.0
    controller = JointTrackingAdapter()
    wheel_reference = controller.make_reference(positions, velocities)
    check(controller.update(
              observation, wheel_reference, now_s=observation.time_s
          )["status"] == 0,
          "precondition normal wheel drive before NaN injection")
    nan_positions = np.array(observation.leg_joint_positions_rad, copy=True)
    nan_positions[1] = np.nan
    nan_observation = SimpleNamespace(**vars(observation))
    nan_observation.leg_joint_positions_rad = nan_positions
    combined_bad_reference = controller.make_reference(positions, velocities)
    combined_bad_reference.valid = 2
    invalid = controller.update(
        nan_observation, combined_bad_reference, now_s=observation.time_s
    )
    check(invalid["status"] == 2 and
          invalid["status_name"] == "invalid_state" and
          invalid["action_written"] and
          invalid["diagnostics"]["action_written"] and
          invalid["diagnostics"]["consecutive_observation_loss_cycles"] == 1 and
          invalid["diagnostics"]["consecutive_reference_loss_cycles"] == 0 and
          np.allclose(invalid["action"]["velocity_rad_s"][8:12], 0.0) and
          np.allclose(invalid["action"]["position_rad"][:8], positions[:8]),
          "NaN observation + raw invalid reference prioritizes observation fault and writes stop")
    for cycle in range(2, 6):
        invalid = controller.update(
            nan_observation, wheel_reference, now_s=observation.time_s
        )
        if cycle < 5:
            check(invalid["status"] == 2 and invalid["action_written"] and
                  not invalid["diagnostics"]["observation_loss_latched"],
                  "repeated NaN invalid states count observation fault")
        else:
            check(invalid["status"] == 15 and invalid["action_written"] and
                  invalid["diagnostics"]["observation_loss_latched"] and
                  np.allclose(invalid["action"]["velocity_rad_s"][8:12], 0.0),
                  "continuous NaN invalid states latch persistent observation fault")
    check(controller.update(
              observation, wheel_reference, now_s=observation.time_s
          )["status"] == 15,
          "fresh observation does not clear latched NaN-induced fault")

    controller.reset()
    sagged_positions = np.array(active_positions, copy=True)
    for reference_index in ACTIVE_16DOF_REFERENCE_INDICES[:8]:
        sagged_positions[reference_index] += 0.12
    sagged = SimpleNamespace(**vars(observation))
    sagged.leg_joint_positions_rad = sagged_positions
    rearm_statuses = []
    rearm_action = None
    for _ in range(12):
        rearm_result = controller.update(
            sagged, wheel_reference, now_s=observation.time_s
        )
        rearm_statuses.append(rearm_result["status_name"])
        rearm_action = rearm_result["action"]
        if rearm_result["status"] == 0:
            break
        check(rearm_result["status"] == 16 and
              rearm_result["action_written"] and
              rearm_result["diagnostics"]["action_written"] and
              np.allclose(rearm_action["velocity_rad_s"][8:12], 0.0) and
              rearm_result["diagnostics"]["max_command_rate_rad_s"] <= 3.0 + 1e-9,
              "post-reset rearm emits bounded smooth commands and keeps wheels stopped")
    check(rearm_statuses[-1] == "ok" and "rearm_in_progress" in rearm_statuses and
          "command_rate_exceeded" not in rearm_statuses and
          rearm_action is not None and
          np.allclose(rearm_action["position_rad"][:8], positions[:8]),
          "reset rearm reaches stand target without command_rate_exceeded loop")
    resumed = controller.update(
        sagged, wheel_reference, now_s=observation.time_s
    )
    check(resumed["status"] == 0 and
          np.allclose(resumed["action"]["velocity_rad_s"][8:12], 3.0),
          "normal wheel motion re-enabled after smooth rearm completes")
    controller.request_emergency_stop()
    check(controller.update(
              sagged, wheel_reference, now_s=observation.time_s
          )["status"] == 11,
          "second emergency latch before dynamically tightened rearm")
    controller.reset()
    first_rearm = controller.update(
        sagged, wheel_reference, now_s=observation.time_s
    )
    check(first_rearm["status"] == 16 and
          first_rearm["diagnostics"]["max_command_rate_rad_s"] <= 3.0 + 1e-9,
          "second rearm starts under original 3 rad/s limit")
    tightened_statuses = []
    tightened_result = first_rearm
    for _ in range(100):
        tightened_result = controller.update(
            sagged, wheel_reference, now_s=observation.time_s,
            config={"max_command_rate_rad_s": 0.5},
        )
        tightened_statuses.append(tightened_result["status_name"])
        check(tightened_result["action_written"] and
              np.allclose(tightened_result["action"]["velocity_rad_s"][8:12], 0.0) and
              tightened_result["diagnostics"]["max_command_rate_rad_s"] <= 0.5 + 1e-9,
              "dynamically tightened rearm rate is revalidated every cycle without overshoot")
        if tightened_result["status"] == 0:
            break
    check(tightened_result["status"] == 0 and
          "command_rate_exceeded" not in tightened_statuses and
          np.allclose(tightened_result["action"]["position_rad"][:8], positions[:8]),
          "adaptive Python rearm replans remaining trajectory under narrowed 0.5 rad/s limit")

    clock_controller = JointTrackingAdapter()
    with patch(
        "hal.sim.wheelleg.joint_tracking.time.monotonic",
        side_effect=[10.0, 10.02, 10.20],
    ):
        first_default = clock_controller.update(observation, wheel_reference)
        second_default = clock_controller.update(observation, wheel_reference)
        frozen_default = clock_controller.update(observation, wheel_reference)
    check(first_default["status"] == 0 and second_default["status"] == 0 and
          frozen_default["status"] == 3 and
          frozen_default["action_written"] and
          frozen_default["diagnostics"]["consecutive_observation_loss_cycles"] == 1 and
          np.allclose(frozen_default["action"]["velocity_rad_s"][8:12], 0.0),
          "omitting now_s uses independent monotonic age and detects frozen old observation")
    clock_controller.close()
    controller.close()
    print(
        "PASS Python invalid NaN observation / persistent latch / smooth rearm recovery / "
        "monotonic frozen-observation detection"
    )


def test_observation_sync_probe() -> None:
    """在隔离子进程复核observe不推进时间、重复读取一致和新增几何字段。"""
    with tempfile.TemporaryDirectory(
        prefix="wheelleg_contact_probe_", dir=str(ROOT / "build")
    ) as temp_name:
        completed = subprocess.run(
            [sys.executable, "-m", "hal.sim.wheelleg.tracking_experiments",
             "--worker", "contact_probe", temp_name],
            cwd=str(ROOT), text=True, capture_output=True, check=False,
        )
        check(completed.returncode == 0,
              f"contact probe worker failed: {completed.stdout}\n{completed.stderr}")
        probe = json.loads(
            (Path(temp_name) / "contact_probe.json").read_text(encoding="utf-8")
        )
    check(probe["observe_does_not_advance_time"] and
          probe["observe_does_not_modify_qpos_qvel"] and
          probe["repeat_observation_identical_at_rest"] and
          probe["repeat_observation_identical_after_steps"] and
          probe["observed_time_matches_physics_time"] and
          probe["base_pose_joint_state_same_time"] and
          probe["actuator_torques_same_time"],
          "observe is non-advancing and consecutive reads of one state are identical")
    check(probe["new_wheel_fields_all_finite"] and
          probe["wheel_fk_available"] and
          probe["wheel_fk_profile"] == "12dof" and
          probe["wheel_world_shape"] == [4, 3] and
          probe["wheel_ground_gap_shape"] == [4] and
          probe["contact_flags_match_mask"] and
          probe["max_fk_geom_center_residual_mm"] < 1e-6 and
          probe["max_ground_gap_path_residual_mm"] < 1e-6 and
          abs(probe["stepped_time_s"] - 0.02) < 1e-12,
          "D11 wheel geometry paths finite, consistent, and aligned to same stepped time")
    print(
        "PASS D11 observation sync / non-advancing observe / repeated-read identical / "
        f"FK-geom residual {probe['max_fk_geom_center_residual_mm']:.3e} mm"
    )


def test_16dof_observation_probe() -> None:
    """验证16DOF参考模型不复用12DOF FK，但保留可用的MuJoCo几何真值。"""
    with tempfile.TemporaryDirectory(
        prefix="wheelleg_abduction_probe_", dir=str(ROOT / "build")
    ) as temp_name:
        completed = subprocess.run(
            [sys.executable, "-m", "hal.sim.wheelleg.tracking_experiments",
             "--worker", "abduction_probe", temp_name],
            cwd=str(ROOT), text=True, capture_output=True, check=False,
        )
        check(completed.returncode == 0,
              f"abduction probe worker failed: {completed.stdout}\n{completed.stderr}")
        probe = json.loads(
            (Path(temp_name) / "abduction_probe.json").read_text(encoding="utf-8")
        )
    check(probe["profile"] == "16dof_reference" and probe["dof"] == 16 and
          abs(probe["fl_hip_abduction_rad"] - 0.2) < 1e-12 and
          not probe["wheel_fk_available"] and
          probe["wheel_fk_profile"] is None and
          probe["path_a_is_null"],
          "16DOF observation explicitly marks 12DOF path-A FK unavailable (no wrong residual/gap)")
    check(probe["truth_centers_finite"] and probe["truth_gaps_finite"] and
          abs(probe["truth_ground_gap_mm"][0] - 24.93584647) < 1e-6 and
          probe["contact_mask"] == 14 and probe["contact_flags"] == [0, 1, 1, 1],
          "16DOF MuJoCo geometry truth still gives FL gap ~24.94mm and mask14 at abduction0.2rad")
    print(
        "PASS D11 16DOF profile / 12DOF FK marked unavailable / "
        f"MuJoCo truth FL gap {probe['truth_ground_gap_mm'][0]:.3f} mm / mask14"
    )


def test_three_dynamics_experiments() -> None:
    """运行三项实验并验证T2稳态、T3/T4接触几何、T5报告、provenance和重复性。"""
    report = run_tracking_experiments()
    results_dir = ROOT / "results"
    check(report["passed"] is True, "tracking experiment report must pass")
    check(report["experiment_order"] == ["static_stance", "fixed_lift", "free_lift"],
          "three experiments present in required order")
    model = report["model"]
    check(model["leg_actuator_mode"] == "position" and
          model["wheel_actuator_mode"] == "velocity" and
          model["leg_kp"] == 50.0 and model["leg_kd"] == 1.5 and
          model["wheel_kd"] == 1.0 and model["max_torque_nm"] == 17.0 and
          model["physics_dt_s"] == 0.002 and
          model["control_period_s"] == 0.02 and
          model["physics_steps_per_control"] == 10 and
          model["gravity_on"] and model["ground_contact_on"],
          "original MuJoCo actuator parameters/timebases preserved")
    static = report["experiments"]["static_stance"]
    fixed = report["experiments"]["fixed_lift"]
    free = report["experiments"]["free_lift"]
    check(static["sample_count"] == STATIC_SAMPLES == 251 and
          static["duration_s"] == STATIC_DURATION_S and
          fixed["sample_count"] == LIFT_SAMPLES == 176 and
          free["sample_count"] == LIFT_SAMPLES == 176 and
          fixed["duration_s"] == free["duration_s"] == LIFT_DURATION_S,
          "static 5 s/251 and both lift 3.5 s/176 sample counts")
    check(all(experiment["outcome"] != "tracking_failure"
              for experiment in (static, fixed, free)) and
          all(experiment["first_failure"] is None
              for experiment in (static, fixed, free)),
          "all 603 control cycles execute tracking with ok status")
    check(static["outcome"] == "completed" and fixed["outcome"] == "completed" and
          free["outcome"] == "goal_not_achieved" and
          free["failure_reason"] is not None and
          free["failure_reason"]["fl_wheel_airborne_samples"] == 0 and
          free["wheel_airborne_samples"] == [0, 0, 0, 83],
          "static/fixed completed; free-body lift captured non-fall goal failure")
    check(static["steady_state_phase"] == "static_hold" and
          static["steady_state_window_s"] == [4.0, 5.0] and
          fixed["steady_state_phase"] == "hold_lifted" and
          fixed["steady_state_window_s"] == [1.5, 2.0] and
          free["steady_state_phase"] == "hold_lifted" and
          free["steady_state_window_s"] == [1.5, 2.0],
          "steady-state window uses actual hold stage for lift experiments")
    check(static["steady_state_sample_count"] == 51 and
          abs(static["steady_state_start_time_s"] - 4.0) < 1e-9 and
          abs(static["steady_state_end_time_s"] - 5.0) < 1e-9 and
          fixed["steady_state_sample_count"] == 25 and
          abs(fixed["steady_state_start_time_s"] - 1.52) < 1e-9 and
          abs(fixed["steady_state_end_time_s"] - 2.0) < 1e-9 and
          free["steady_state_sample_count"] == 25 and
          abs(free["steady_state_start_time_s"] - 1.52) < 1e-9 and
          abs(free["steady_state_end_time_s"] - 2.0) < 1e-9 and
          abs(static["steady_state_rmse_rad"] - 0.058276302879004996) < 1e-12 and
          abs(fixed["steady_state_rmse_rad"] - 0.039193135125578225) < 1e-12 and
          abs(free["steady_state_rmse_rad"] - 0.09662306623944242) < 1e-12,
          "T2 lift hold_lifted strictly 25 frames t=1.52..2.00; static still last1s; RMSE matches phase definition")
    check(static["max_joint_tracking_error_rad"] < 0.2 and
          fixed["max_joint_tracking_error_rad"] < 0.2 and
          static["joint_position_rmse_rad"] < 0.1 and
          fixed["joint_position_rmse_rad"] < 0.1 and
          0.0 < static["steady_state_max_abs_mean_error_rad"] < 0.2,
          "static/fixed tracking errors remain bounded with honest magnitudes")
    check(fixed["max_base_tilt_deg"] < 0.05 and
          abs(fixed["end_base_height_m"] - 0.42) < 1e-3 and
          fixed["wheel_airborne_samples"][0] > 50 and
          fixed["wheel_contact_samples"][0] < fixed["sample_count"] and
          fixed["fl_wheel_longest_airborne_run"] > 20,
          "fixed base is level and FL wheel sustains airborne lift")
    check(static["wheel_airborne_samples"] == [0, 0, 0, 0] and
          static["max_wheel_contact_count"] == 4 and
          static["min_wheel_contact_count"] == 4 and
          static["max_base_tilt_deg"] < 2.0 and
          static["torque_saturation_samples"] == 0,
          "static ground contact/no fall/no saturation")
    check(free["max_base_tilt_deg"] > 10.0 and
          free["max_base_tilt_deg"] < 30.0 and
          free["max_abs_contact_wheel_velocity_rad_s"] < 2.0 and
          free["torque_saturation_samples"] == 0 and
          free["wheel_airborne_samples"][0] <= 5 and
          free["wheel_airborne_samples"][3] > 50,
          "free body tilt/unloading and wheel contact ground truth captured")
    check(all(experiment["wheel_world_coordinates_finite"] and
              experiment["wheel_contact_flags_match_mask"] and
              experiment["max_wheel_model_residual_mm"] < 1e-6
              for experiment in (static, fixed, free)) and
          fixed["max_wheel_ground_gap_mm"] > 80.0 and
          free["max_wheel_ground_gap_mm"] > 90.0 and
          fixed["min_wheel_ground_gap_mm"] < 0.0 and
          free["min_wheel_ground_gap_mm"] < 0.0,
          "T3/T4 finite four-wheel geometry, FK-geom residual <1e-6mm, positive airborne gaps and contact flags consistent")
    check(report["acceptance"]["steady_state_hold_lifted_exactly_25"] and
          report["acceptance"]["wheel_world_coordinates_all_finite"] and
          report["acceptance"]["wheel_contact_flags_consistent_with_mask"] and
          report["acceptance"]["fk_geom_wheel_center_max_residual_mm"] < 1e-6 and
          report["acceptance"]["contact_analysis_events_complete"],
          "D11 acceptance fields confirm steady-window, geometry and contact analysis")
    contact_analysis = report["contact_analysis"]
    events = contact_analysis["events"]
    check([band["name"] for band in contact_analysis["phase_bands"]] == [
              "hold_stance", "lift", "hold_lifted", "lower", "recover_stance",
          ] and
          [band["sample_count"] for band in contact_analysis["phase_bands"]] == [
              26, 50, 25, 50, 25,
          ],
          "T5 contact report marks five phases with actual sample counts")
    check(abs(events["fl_retraction_start"]["time_s"] - 0.52) < 1e-9 and
          events["fl_retraction_start"]["phase"] == "lift" and
          abs(events["rr_first_liftoff"]["time_s"] - 1.04) < 1e-9 and
          events["rr_first_liftoff"]["phase"] == "lift" and
          abs(events["max_body_tilt"]["time_s"] - 1.70) < 1e-9 and
          abs(events["max_body_tilt"]["tilt_deg"] - 22.1690249285314) < 1e-9 and
          abs(events["rr_recontact"]["time_s"] - 2.70) < 1e-9 and
          events["rr_recontact"]["phase"] == "lower" and
          contact_analysis["metrics"]["fl_airborne_samples"] == 0 and
          contact_analysis["metrics"]["rr_airborne_samples"] == 83 and
          "FL" in contact_analysis["narrative"] and
          "RR" in contact_analysis["narrative"],
          "T5 events: FL retract0.52s, RR liftoff1.04s, max tilt22.17deg@1.70s, RR recontact2.70s")
    check(all(experiment["torque_saturation_samples"] == 0 and
              experiment["torque_saturation_sample_ratio"] == 0.0 and
              experiment["max_joint_torque_nm"] < 17.0
              for experiment in (static, fixed, free)),
          "no torque saturation in any experiment under original limits")
    acceptance = report["acceptance"]
    check(acceptance["joint_command_position_violations"] == 0 and
          acceptance["joint_command_velocity_violations"] == 0 and
          acceptance["nonfinite_outputs"] == 0 and
          acceptance["control_period_s"] == 0.02 and
          acceptance["static_stance_completed"] and
          acceptance["fixed_body_lift_completed"] and
          acceptance["free_body_lift_completed_or_failure_captured"] and
          acceptance["protection_regression_passed"],
          "acceptance: zero command violations/nonfinite and all experiments handled")
    protection = report["protection_experiments"]
    check(report["protection_order"] == [
        "emergency_hold", "persistent_ik_failure_hold",
        "short_reference_loss_recovery", "observation_timeout_hold",
        "moving_observation_timeout", "moving_nan_observation",
        "observation_timeout_recovery", "post_fault_rearm_flow",
        "emergency_with_stale_observation", "moving_emergency_stop",
    ] and all(item["passed"] for item in protection.values()),
          "all ten 2-5 s dynamics protection scenarios pass")
    emergency_hold = protection["emergency_hold"]
    check(emergency_hold["hold_status_counts"] == {"emergency_stop": 151} and
          emergency_hold["action_written_hold_samples"] == 151 and
          emergency_hold["hold_target_latched_ever"] and
          emergency_hold["height_drop_during_hold_mm"] < 30.0 and
          emergency_hold["min_height_during_hold_m"] > 0.40 and
          abs(emergency_hold["height_timeline_mm"]["1s"] - 404.90123414741663) < 1e-6 and
          abs(emergency_hold["height_timeline_mm"]["2s"] - 404.0555826305991) < 1e-6,
          "emergency latches first hold target: height ~404.9mm at1s/~404.1mm at2s, not collapse")
    persistent = protection["persistent_ik_failure_hold"]
    check(persistent["hold_status_counts"].get("reference_unavailable", 0) == 4 and
          persistent["hold_status_counts"].get("persistent_reference_loss", 0) == 147 and
          persistent["reference_loss_latched_at_end"] and
          persistent["height_drop_during_hold_mm"] < 1.0 and
          persistent["min_height_during_hold_m"] > 0.416,
          "persistent IK failure upgrades to latched reference-loss and remains height-stable")
    short = protection["short_reference_loss_recovery"]
    check(short["hold_status_counts"].get("reference_unavailable", 0) >= 1 and
          short["hold_status_counts"].get("ok", 0) >= 1 and
          not short["reference_loss_latched_at_end"] and
          short["height_drop_during_hold_mm"] < 1.0,
          "short reference loss is recoverable and distinguished from persistent loss")
    timeout = protection["observation_timeout_hold"]
    check(timeout["hold_status_counts"] == {
              "persistent_observation_loss": 97, "stale_observation": 4
          } and
          timeout["action_written_hold_samples"] == 101 and
          timeout["observation_loss_latched_at_end"] and
          timeout["height_drop_during_hold_mm"] < 1.0,
          "observation timeout writes wheel stop, latches persistent fault at threshold, stable height")
    moving_timeout = protection["moving_observation_timeout"]
    check(moving_timeout["passed"] and
          moving_timeout["hold_status_counts"] == {
              "persistent_observation_loss": 147, "stale_observation": 4
          } and
          moving_timeout["action_written_hold_samples"] == 151 and
          moving_timeout["observation_loss_latched_at_end"] and
          abs(moving_timeout[
              "max_abs_wheel_target_before_trigger_rad_s"
          ] - 3.0) < 1e-12 and
          moving_timeout["first_hold_wheel_target_rad_s"] == 0.0 and
          abs(moving_timeout["fl_wheel_velocity_at_end_rad_s"]) < 0.05 and
          abs(moving_timeout["forward_displacement_during_hold_mm"]) < 20.0 and
          moving_timeout["height_drop_during_hold_mm"] < 10.0 and
          abs(moving_timeout["max_forward_displacement_mm"] - 44.31532224022916) < 1e-6 and
          abs(moving_timeout["time_to_peak_displacement_s"] - 0.26) < 1e-6 and
          abs(moving_timeout["body_settling_time_s"] - 2.596) < 1e-6 and
          abs(moving_timeout["wheel_settling_time_s"] - 2.104) < 1e-6,
          "moving observation timeout stops FL wheel and reports 2ms peak/settling performance")
    observation_recovery = protection["observation_timeout_recovery"]
    check(observation_recovery["passed"] and
          observation_recovery["hold_status_counts"].get("stale_observation", 0) == 2 and
          observation_recovery["hold_status_counts"].get("ok", 0) == 74 and
          observation_recovery["action_written_hold_samples"] == 76 and
          not observation_recovery["observation_loss_latched_at_end"] and
          abs(observation_recovery["first_hold_wheel_target_rad_s"]) < 1e-12 and
          observation_recovery["fl_wheel_velocity_at_end_rad_s"] > 2.0 and
          observation_recovery["forward_displacement_during_hold_mm"] > 300.0,
          "fresh observation after short timeout validates state, clears loss counter, re-enables wheel drive")
    moving_nan = protection["moving_nan_observation"]
    check(moving_nan["passed"] and
          moving_nan["hold_status_counts"] == {
              "invalid_state": 4, "persistent_observation_loss": 147
          } and
          moving_nan["action_written_hold_samples"] == 151 and
          moving_nan["observation_loss_latched_at_end"] and
          moving_nan["nan_observation_injected_samples"] == 151 and
          abs(moving_nan["fl_wheel_velocity_at_end_rad_s"]) < 0.05 and
          abs(moving_nan["forward_displacement_during_hold_mm"]) < 20.0 and
          abs(moving_nan["max_forward_displacement_mm"] - 44.31532224022916) < 1e-6 and
          abs(moving_nan["time_to_peak_displacement_s"] - 0.26) < 1e-6 and
          abs(moving_nan["body_settling_time_s"] - 2.596) < 1e-6 and
          abs(moving_nan["wheel_settling_time_s"] - 2.104) < 1e-6,
          "moving NaN encoder invalid_state stops and reports 2ms forward/settling performance")
    rearm = protection["post_fault_rearm_flow"]
    check(rearm["passed"] and
          rearm["hold_status_counts"] == {
              "ok": 124, "persistent_observation_loss": 46,
              "rearm_in_progress": 2, "stale_observation": 4,
          } and
          rearm["rearm_completed"] and
          rearm["rearm_completed_time_s"] is not None and
          abs(rearm["rearm_completed_time_s"] - 2.04) < 1e-9 and
          rearm["rearm_in_progress_cycles"] == 2 and
          rearm["command_rate_exceeded_cycles"] == 0 and
          rearm["max_command_rate_during_rearm_rad_s"] < 3.0 and
          not rearm["observation_loss_latched_at_end"] and
          rearm["fl_wheel_velocity_at_end_rad_s"] > 2.0 and
          rearm["forward_displacement_during_hold_mm"] > 600.0,
          "post-fault reset rearm smoothly reaches stance in2 cycles without command_rate loop then re-enables drive")
    moving_emergency = protection["moving_emergency_stop"]
    check(moving_emergency["passed"] and
          moving_emergency["hold_status_counts"] == {"emergency_stop": 151} and
          moving_emergency["action_written_hold_samples"] == 151 and
          abs(moving_emergency["max_abs_wheel_target_before_trigger_rad_s"] - 3.0) < 1e-12 and
          moving_emergency["first_hold_wheel_target_rad_s"] == 0.0 and
          abs(moving_emergency["max_forward_displacement_mm"] - 40.40187789075006) < 1e-6 and
          abs(moving_emergency["time_to_peak_displacement_s"] - 0.236) < 1e-6 and
          abs(moving_emergency["body_settling_time_s"] - 2.576) < 1e-6 and
          abs(moving_emergency["wheel_settling_time_s"] - 2.134) < 1e-6,
          "moving independent emergency reports 40.40mm peak/0.236s and 2.576s/2.134s settling")
    check(all(
        abs(protection[spec["name"]]["first_frame_wheel_target_rad_s"] -
            float(spec["pre_wheel_speed_rad_s"])) < 1e-12
        for spec in PROTECTION_SCENARIOS
    ), "every protection scenario starts with its declared fresh wheel target (no state residue)")
    with tempfile.TemporaryDirectory(
        prefix="wheelleg_tracking_order_", dir=str(ROOT / "build")
    ) as temp_name:
        completed = subprocess.run(
            [sys.executable, "-m", "hal.sim.wheelleg.tracking_experiments",
             "--worker", "protection", temp_name, "moving_nan_observation"],
            cwd=str(ROOT), text=True, capture_output=True, check=False,
        )
        check(completed.returncode == 0,
              f"standalone moving_nan worker failed: {completed.stdout}\n{completed.stderr}")
        standalone_rows = json.loads(
            (Path(temp_name) / "protection_rows.json").read_text(encoding="utf-8")
        )
    nan_spec = next(
        spec for spec in PROTECTION_SCENARIOS
        if spec["name"] == "moving_nan_observation"
    )
    standalone_summary = _summarize_protection(standalone_rows, nan_spec)
    check(standalone_rows[0]["target_wheel_velocity_0"] == 3.0 and
          standalone_summary == protection["moving_nan_observation"],
          "moving_nan metrics identical standalone vs full sequence: experiment ordering independent")
    stale_emergency = protection["emergency_with_stale_observation"]
    check(stale_emergency["hold_status_counts"] == {"emergency_stop": 101} and
          stale_emergency["action_written_hold_samples"] == 101 and
          abs(stale_emergency["max_abs_wheel_target_before_trigger_rad_s"] - 3.0) < 1e-12 and
          stale_emergency["first_hold_wheel_target_rad_s"] == 0.0 and
          stale_emergency["height_drop_during_hold_mm"] < 10.0,
          "stale+emergency same cycle stops wheels and stabilizes body")
    provenance = report["data_provenance"]
    check("base_height" in provenance["simulation_truth_only_not_directly_measurable"] and
          "wheel_contact_mask" in
          provenance["simulation_truth_only_not_directly_measurable"] and
          "wheel_geom_center_world_m" in
          provenance["simulation_truth_only_not_directly_measurable"] and
          "wheel_geom_ground_gap_m" in
          provenance["simulation_truth_only_not_directly_measurable"] and
          "actual_joint_position" in
          provenance["future_hardware_controller_observable_or_encoder_derived"] and
          "wheel_center_world_m" in
          provenance["future_hardware_controller_observable_or_encoder_derived"] and
          "wheel_ground_gap_m" in
          provenance["future_hardware_controller_observable_or_encoder_derived"] and
          "joint_torque" in
          provenance["future_hardware_can_estimate_from_motor_current_or_torque_sensor"],
          "simulation truth vs future-measurable provenance explicitly separated")

    csv_path = results_dir / "wheelleg_tracking.csv"
    with csv_path.open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        fieldnames = list(reader.fieldnames or [])
        rows = list(reader)
    required_columns = {
        "time_s", "base_height", "roll", "pitch", "wheel_contact_mask",
        "torque_saturation", "experiment", "tracking_status",
        "max_position_error_rad", "max_velocity_error_rad_s",
        "wheel_ground_gap_mm_0", "wheel_world_x_m_0",
        "wheel_geom_world_z_m_0", "wheel_model_residual_mm_0",
        "wheel_contact_0",
    }
    check(required_columns.issubset(fieldnames),
          "CSV has scalar research fields")
    for index in range(4):
        check(all(name in fieldnames for name in (
            f"wheel_world_x_m_{index}", f"wheel_world_y_m_{index}",
            f"wheel_world_z_m_{index}", f"wheel_ground_gap_mm_{index}",
            f"wheel_contact_{index}", f"wheel_geom_world_x_m_{index}",
            f"wheel_geom_ground_gap_mm_{index}",
            f"wheel_model_residual_mm_{index}",
        )), f"CSV has mandatory D11 contact fields for wheel {index}")
    for prefix in (
        "target_joint_position_", "actual_joint_position_",
        "joint_position_error_", "joint_velocity_", "joint_torque_",
        "wheel_velocity_", "target_wheel_position_x_",
        "actual_wheel_position_z_",
    ):
        check(sum(name.startswith(prefix) for name in fieldnames) >= 4,
              f"CSV has per-joint/wheel vector columns: {prefix}")
    check(len(rows) == 603, "CSV contains 603 control-cycle rows across experiments")
    counts = Counter(row["experiment"] for row in rows)
    check(counts == {"static_stance": 251, "fixed_lift": 176, "free_lift": 176},
          "CSV experiment row counts match durations")
    check(abs(float(rows[0]["time_s"])) < 1e-12 and
          abs(float(rows[250]["time_s"]) - 5.0) < 1e-9 and
          abs(float(rows[-1]["time_s"]) - 3.5) < 1e-9,
          "CSV time columns include initial and endpoint at 50 Hz")
    free_at_284 = [
        row for row in rows
        if row["experiment"] == "free_lift" and
        abs(float(row["time_s"]) - 2.84) < 1e-9
    ]
    check(len(free_at_284) == 1 and
          int(free_at_284[0]["wheel_contact_mask"]) == 15 and
          free["wheel_airborne_samples"] == [0, 0, 0, 83],
          "mj_forward aligns contact at t=2.84s to mask15; FL airborne0, RR83")
    for row in rows:
        for index in range(8):
            for prefix in (
                "target_joint_position_", "actual_joint_position_",
                "joint_position_error_", "joint_velocity_", "joint_torque_",
            ):
                check(math.isfinite(float(row[f"{prefix}{index}"])),
                      f"CSV finite {prefix}{index}")
        check(all(math.isfinite(float(row[f"wheel_velocity_{i}"])) for i in range(4)),
              "CSV finite wheel velocities")
        for index in range(4):
            for field_name in (
                f"wheel_world_x_m_{index}", f"wheel_world_y_m_{index}",
                f"wheel_world_z_m_{index}", f"wheel_ground_gap_mm_{index}",
                f"wheel_geom_world_x_m_{index}", f"wheel_geom_world_y_m_{index}",
                f"wheel_geom_world_z_m_{index}",
                f"wheel_geom_ground_gap_mm_{index}",
                f"wheel_model_residual_mm_{index}",
            ):
                check(math.isfinite(float(row[field_name])),
                      f"CSV finite D11 {field_name}")
            check(int(row[f"wheel_contact_{index}"]) ==
                  ((int(row["wheel_contact_mask"]) >> index) & 1) and
                  float(row[f"wheel_model_residual_mm_{index}"]) < 1e-6,
                  f"CSV wheel {index} contact flag equals mask and geometry residual bounded")
        check(int(row["wheel_contact_mask"]) in range(16) and
              int(row["torque_saturation"]) in (0, 1),
              "CSV contact mask/saturation valid")
        normal_forces = np.array([
            float(row[f"wheel_normal_force_n_{wheel}"]) for wheel in range(4)
        ])
        contact_counts = np.array([
            int(row[f"wheel_contact_count_{wheel}"]) for wheel in range(4)
        ])
        vertical_support = np.array([
            float(row[f"wheel_vertical_support_force_n_{wheel}"])
            for wheel in range(4)
        ])
        ground_support = np.array([
            float(row[f"wheel_ground_support_force_n_{wheel}"])
            for wheel in range(4)
        ])
        support_mask = sum(
            1 << wheel for wheel in range(4)
            if contact_counts[wheel] > 0 and
            ground_support[wheel] >= float(row["support_force_threshold_n"])
        )
        check(np.isfinite(normal_forces).all() and (normal_forces >= 0.0).all() and
              np.isfinite(vertical_support).all() and
              np.isfinite(ground_support).all() and
              np.all(contact_counts >= 0) and
              all(normal_forces[contact_counts == 0] == 0.0) and
              abs(float(row["total_normal_force_n"]) - float(normal_forces.sum())) < 1e-9 and
              abs(float(row["total_vertical_support_force_n"]) -
                  float(vertical_support.sum())) < 1e-9 and
              abs(float(row["total_ground_support_force_n"]) -
                  float(ground_support.sum())) < 1e-9 and
              np.allclose(vertical_support, normal_forces, rtol=0.0, atol=1e-9) and
              np.allclose(ground_support, normal_forces, rtol=0.0, atol=1e-9) and
              int(row["support_mask"]) == support_mask and
              int(row["wheel_support_mask"]) == support_mask and
              int(row["support_valid"]) == 1 and int(row["support_degenerate"]) == 0 and
              int(row["support_count"]) == int(row["support_polygon_vertex_count"]) and
              float(row["support_area_m2"]) > 0.0 and
              math.isfinite(float(row["stability_margin_m"])) and
              float(row["robot_mass_kg"]) > 0.0 and
              all(math.isfinite(float(row[f"com_world_{axis}_m"])) for axis in "xyz") and
              all(math.isfinite(float(row[f"com_body_{axis}_m"])) for axis in "xyz") and
              float(row["com_path_residual_m"]) < 1e-8 and
              all(math.isfinite(float(row[f"wheel_contact_center_world_{axis}_m_{wheel}"]))
                  for wheel in range(4) for axis in "xyz") and
              all(math.isfinite(float(
                  row[f"wheel_support_contact_center_world_{axis}_m_{wheel}"]
              ))
                  for wheel in range(4) for axis in "xyz"),
              "CSV D12 normal force/CoM/support fields finite and consistent")

    names = (
        "wheelleg_tracking.csv", "wheelleg_tracking_report.json",
        "wheelleg_tracking_protection.csv",
        "wheelleg_tracking_positions.svg", "wheelleg_tracking_errors.svg",
        "wheelleg_tracking_torques.svg", "wheelleg_tracking_base_attitude.svg",
        "wheelleg_contact_analysis.svg", "wheelleg_contact_report.json",
        "wheelleg_support_report.json",
        "wheelleg_support_normal_forces.svg", "wheelleg_support_com.svg",
        "wheelleg_support_polygons.svg", "wheelleg_support_margin.svg",
        "wheelleg_support_sync.svg",
    )
    before = _artifact_hashes(results_dir, names)
    title_expectations = {
        "wheelleg_tracking_positions.svg": "FL wheel center target vs FK actual",
        "wheelleg_tracking_errors.svg": "joint position tracking errors",
        "wheelleg_tracking_torques.svg": "FL hip/knee actuator torque",
        "wheelleg_tracking_base_attitude.svg": "base tilt and height",
    }
    for name, expected in title_expectations.items():
        text = (results_dir / name).read_text(encoding="utf-8")
        root = ET.fromstring(text)
        check(root.tag.endswith("svg") and expected in text and
              text.count("<polyline") >= 6,
              f"SVG parses and has curves: {name}")
    contact_svg_path = results_dir / "wheelleg_contact_analysis.svg"
    contact_svg_text = contact_svg_path.read_text(encoding="utf-8")
    contact_svg_root = ET.fromstring(contact_svg_text)
    check(contact_svg_root.tag.endswith("svg") and
          contact_svg_text.count("<polyline") >= 12 and
          all(marker in contact_svg_text for marker in (
              "A: FL target vs actual body-frame wheel-center height",
              "B: four-wheel world ground clearance",
              "C: four-wheel independent contact flags",
              "D: base attitude roll and pitch",
              "hold_stance", "lift", "hold_lifted", "lower", "recover_stance",
              "FL retract start 0.52s", "RR liftoff 1.04s",
              "max tilt 22.17deg @ 1.70s", "RR recontact 2.70s",
          )),
          "T5 contact SVG has four labeled panels, five phase bands and four event annotations")
    report_disk = json.loads(
        (results_dir / "wheelleg_tracking_report.json").read_text(encoding="utf-8")
    )
    check(report_disk == report, "written JSON report equals returned report")
    contact_report_disk = json.loads(
        (results_dir / "wheelleg_contact_report.json").read_text(encoding="utf-8")
    )
    check(contact_report_disk == report["contact_analysis"] and
          report["artifacts"]["contact_analysis_svg"] ==
          "results/wheelleg_contact_analysis.svg" and
          report["artifacts"]["contact_report"] ==
          "results/wheelleg_contact_report.json",
          "T5 contact report JSON equals nested report and artifact paths are declared")
    protection_path = results_dir / "wheelleg_tracking_protection.csv"
    with protection_path.open(encoding="utf-8", newline="") as stream:
        protection_rows = list(csv.DictReader(stream))
    protection_counts = Counter(row["experiment"] for row in protection_rows)
    check(len(protection_rows) == 1785 and protection_counts == {
        "emergency_hold": 201, "persistent_ik_failure_hold": 201,
        "short_reference_loss_recovery": 126, "observation_timeout_hold": 151,
        "moving_observation_timeout": 201, "moving_nan_observation": 201,
        "observation_timeout_recovery": 126, "post_fault_rearm_flow": 226,
        "emergency_with_stale_observation": 151, "moving_emergency_stop": 201,
    }, "protection CSV holds 1785 per-cycle rows for ten scenarios")
    protection_columns = set(protection_rows[0].keys())
    check({"time_s", "base_height", "tracking_status", "action_written",
           "hold_target_latched", "max_position_error_rad"}.issubset(protection_columns) and
          all(f"actual_joint_position_{i}" in protection_columns for i in range(8)) and
          all(f"joint_torque_{i}" in protection_columns for i in range(8)) and
          {"base_position_x_m", "observation_loss_latched",
           "consecutive_observation_loss_cycles", "max_command_rate_rad_s",
           "nan_observation_injected", "max_forward_displacement_mm",
           "time_to_peak_displacement_s", "body_settling_time_s",
           "wheel_settling_time_s"}.issubset(protection_columns),
          "protection CSV records height, joint changes, torques, action write flag/status")

    # 相同初始条件重复运行：全部实验产物逐字节一致。
    report_again = run_tracking_experiments()
    after = _artifact_hashes(results_dir, names)
    check(report_again == report and before == after,
          "same initial conditions reproduce identical report and byte artifacts")
    print(
        "PASS D11 T2 steady-state / fixed/free hold_lifted strictly25 samples; free RMSE "
        f"{free['steady_state_rmse_rad']:.6f} rad; "
        "PASS dynamics experiments / static251 + fixed176 + free176 all tracking ok / "
        f"static RMSE {static['joint_position_rmse_rad']:.4f} rad max torque "
        f"{static['max_joint_torque_nm']:.3f} Nm / fixed max joint error "
        f"{fixed['max_joint_tracking_error_rad']:.4f} rad FL airborne "
        f"{fixed['wheel_airborne_samples'][0]} samples / free tilt "
        f"{free['max_base_tilt_deg']:.2f} deg FL airborne "
        f"{free['wheel_airborne_samples'][0]} RR airborne "
        f"{free['wheel_airborne_samples'][3]} samples / outcome captured / "
        "zero command position/speed violations/nonfinite/saturation"
    )
    print(
        "PASS dynamics protection / emergency height 404.901mm@1s,404.056mm@2s; "
        "persistent IK height drop "
        f"{persistent['height_drop_during_hold_mm']:.3f}mm and latched; "
        "short loss recovers; stale+emergency wheel target 3→0 rad/s; "
        "moving timeout without emergency FL wheel "
        f"{moving_timeout['fl_wheel_velocity_at_end_rad_s']:.6f} rad/s / "
        f"displacement {moving_timeout['forward_displacement_during_hold_mm']:.3f}mm / "
        "short observation timeout resumes / NaN invalid_state stop "
        f"{moving_nan['fl_wheel_velocity_at_end_rad_s']:.6f} rad/s; "
        f"post-fault rearm {rearm['rearm_in_progress_cycles']} cycles with zero command-rate errors"
    )
    print(
        "PASS stop performance / NaN44.315mm@260ms body2.596s wheel2.104s; "
        "emergency40.402mm@236ms body2.576s wheel2.134s"
    )
    print(
        "PASS D11 T3/T4/T5 contact observation / FK-geom residual "
        f"{report['acceptance']['fk_geom_wheel_center_max_residual_mm']:.3e} mm / "
        "4 wheel world coords+gaps+contacts / five phases and events "
        "FL retract0.52s RR liftoff1.04s max tilt22.17deg@1.70s RR recontact2.70s"
    )
    print(
        "PASS research data / 603-row CSV + 1785-row protection CSV + report + 10 SVGs / "
        "finite fields + provenance separated / repeated run byte-identical"
    )


def main() -> int:
    """运行全部Day7跟踪Python回归。

    返回：
        通过返回0，否则AssertionError。
    """
    test_joint_tracking_adapter_statuses()
    test_invalid_state_rearm_and_frozen_clock()
    test_observation_sync_probe()
    test_16dof_observation_probe()
    test_three_dynamics_experiments()
    print(
        "PASS wheelleg joint tracking and dynamics validation / "
        "C++ core, real MuJoCo, research data"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
