"""在真实 MuJoCo 窗口中逐组运行 Phase-1 实验的可视化测试。

每一组都使用与正式实验相同的 C++ 控制器、模型、延迟队列和验收公式。
MuJoCo 查看器不是额外动画：控制器每个 20 ms 周期真实驱动 16 个执行器，
窗口里的轮腿机器人按当前工况前进、倒车或保持站姿。窗口左上角实时显示
目标、计时、速度、倾角、观测年龄和最终 PASS/FAIL。

运行：
    python -m hal.sim.wheelleg.visual_tests
    python -m hal.sim.wheelleg.visual_tests --dwell-s 1.0

按键：N 跳到下一组（当前组结束后），R 从头重播，关闭窗口退出。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from collections.abc import Iterable
from dataclasses import replace
from pathlib import Path

import numpy as np

from .constants import CONTROL_PERIOD_S, MAX_OBSERVATION_AGE_S
from .cpp_controller import (
    CppControllerLibraryError,
)
from .experiments import (
    PHASE1_EXPERIMENTS,
    ExperimentMetrics,
    ExperimentSpec,
    _build_experiment_metrics,
    expected_observation_age_ms,
)
from .model import WheelLegModel, WheelLegObservation
from .simulation import (
    ControlRecord,
    SimulationConfig,
    SimulationResult,
    WheelLegSimulation,
    _body_forward_vx,
)
from .unified_controller import UnifiedCppController

DEFAULT_DWELL_S = 1.5  # 每组结束后在窗口里停留显示结果的时间，单位 s。


class VisualTestSession:
    """不依赖窗口的可视化测试状态机，逐步推进物理并复用正式验收逻辑。"""

    def __init__(
        self,
        library_path: Path | str | None = None,
        specs: Iterable[ExperimentSpec] = PHASE1_EXPERIMENTS,
        dwell_s: float = DEFAULT_DWELL_S,
        model: WheelLegModel | None = None,
    ) -> None:
        """创建可视化会话并准备第一组工况。

        参数：
            library_path: 可选 C ABI 动态库路径；None 时使用默认构建产物。
            specs: 要依次显示的工况序列，默认是固定的全部 10 组 Phase-1 实验。
            dwell_s: 每组结束后在窗口中停留的秒数；必须有限且不小于 0。
            model: 可选已加载的 WheelLegModel；None 时加载仓库默认 MJCF。
        异常：
            ValueError: 工况序列为空或 dwell_s 非法。
            CppControllerLibraryError: 动态库缺失或 ABI 不兼容。
        """
        self.specs = tuple(specs)
        if not self.specs:
            raise ValueError("visual tests need at least one ExperimentSpec")
        if not math.isfinite(dwell_s) or dwell_s < 0.0:
            raise ValueError("dwell_s must be finite and non-negative")
        self.library_path = library_path
        self.dwell_s = float(dwell_s)
        self.model = model or WheelLegModel()
        self.case_index = 0
        self.results: list[ExperimentMetrics] = []
        self._prepare_case()

    def _prepare_case(self) -> None:
        """为当前工况重置模型、速度指令、历史队列、记录和峰值统计。"""
        self.spec = self.specs[self.case_index]
        self.controller = UnifiedCppController(
            library_path=self.library_path,
            kp=self.spec.kp,
            correction_limit_rad_s=self.spec.correction_limit_rad_s,
        )
        self.controller.linear_velocity_mps = self.spec.target_vx_mps
        self.simulation = WheelLegSimulation(
            model=self.model,
            controller=self.controller,
            config=SimulationConfig(
                duration_s=self.spec.duration_s,
                control_period_s=CONTROL_PERIOD_S,
                observation_delay_s=self.spec.delay_ms / 1000.0,
                max_observation_age_s=max(
                    MAX_OBSERVATION_AGE_S, self.spec.delay_ms / 1000.0
                ),
            ),
        )
        self.model.reset()
        self.model.data.time = 0.0
        initial = self.model.observe()
        self.history = self.simulation._new_history()
        self.records: list[ControlRecord] = []
        self.step_index = 0
        self.total_steps = int(
            round(self.spec.duration_s / self.model.physics_dt)
        )
        self.peak_tilt_deg = math.degrees(initial.tilt_rad)
        self.min_base_z_m = float(initial.base_position_m[2])
        self.max_obs_age_ms = 0.0
        self.last_forward_vx_mps = _body_forward_vx(initial)
        self.fallen = False
        self.case_done = False
        self.metrics: ExperimentMetrics | None = None
        self.expected_age_ms = expected_observation_age_ms(
            self.spec, self.model.physics_dt
        )

    @property
    def has_next(self) -> bool:
        """当前工况结束后是否还有下一组待运行工况。"""
        return self.case_index + 1 < len(self.specs)

    @property
    def all_completed(self) -> bool:
        """全部工况是否都已结束并产生验收指标。"""
        return len(self.results) == len(self.specs)

    @property
    def last_record(self) -> ControlRecord | None:
        """返回当前工况最近一条控制记录；启动前尚无记录时返回 None。"""
        return self.records[-1] if self.records else None

    def advance_physics_steps(self, steps: int | None = None) -> None:
        """推进当前工况的若干物理步，并在结束时计算验收结果。

        参数：
            steps: 要推进的物理步数；None 时推进一个控制周期对应的步数。
                当前工况结束后该调用不再推进，也不会重复记录结果。
        """
        if self.case_done:
            return
        count = self.simulation.control_every if steps is None else max(0, int(steps))
        for _ in range(count):
            if self.case_done:
                break
            truth = self.model.observe()
            if not np.isfinite(truth.base_position_m).all():
                raise RuntimeError("non-finite base state in MuJoCo simulation")
            self.history.append(truth)
            if self.step_index % self.simulation.control_every == 0:
                delayed = self.history[0]
                age_ms = (truth.time_s - delayed.time_s) * 1000.0
                self.simulation._check_observation_age(age_ms)
                observed = replace(delayed, age_s=age_ms / 1000.0)
                leg_targets, wheel_targets = self.controller.act(observed)
                self.model.set_action(leg_targets, wheel_targets)
                self.records.append(
                    self.simulation._record(
                        truth, delayed, wheel_targets, age_ms
                    )
                )
                self.max_obs_age_ms = max(self.max_obs_age_ms, age_ms)
                self.last_forward_vx_mps = _body_forward_vx(truth)

            self.model.step()
            self.step_index += 1
            after = self.model.observe()
            if not np.isfinite(after.base_position_m).all():
                raise RuntimeError("non-finite final base state in MuJoCo simulation")
            self.peak_tilt_deg = max(
                self.peak_tilt_deg, math.degrees(after.tilt_rad)
            )
            self.min_base_z_m = min(
                self.min_base_z_m, float(after.base_position_m[2])
            )
            if self.simulation._is_fallen(after):
                self.fallen = True
            if self.fallen or self.step_index >= self.total_steps:
                self._finish_case()
                break

    def _finish_case(self) -> None:
        """用当前真值和逐周期记录生成结果，并运行与正式实验相同的验收。"""
        final = self.model.observe()
        if not self.records:
            raise RuntimeError("visual test case ended without a control update")
        result = SimulationResult(
            result="FELL" if self.fallen else "UPRIGHT",
            stop_ms=final.time_s * 1000.0,
            control_updates=len(self.records),
            peak_tilt_deg=self.peak_tilt_deg,
            min_base_z_m=self.min_base_z_m,
            final_x_m=float(final.base_position_m[0]),
            final_y_m=float(final.base_position_m[1]),
            final_z_m=float(final.base_position_m[2]),
            final_yaw_deg=math.degrees(final.yaw_rad),
            max_observation_age_ms=self.max_obs_age_ms,
            physics_dt_ms=self.model.physics_dt * 1000.0,
            control_period_ms=self.simulation.config.control_period_s * 1000.0,
            records=list(self.records),
        )
        config = self.controller.config_dict
        self.metrics = _build_experiment_metrics(
            spec=self.spec,
            result=result,
            kp=float(config["kp"]),
            correction_limit_rad_s=float(config["correction_limit_rad_s"]),
            expected_observation_age_ms=self.expected_age_ms,
        )
        self.results.append(self.metrics)
        self.case_done = True

    def run_current_case(self) -> ExperimentMetrics:
        """不启动窗口，同步推进当前工况直到结束并返回验收指标。

        返回：
            当前工况的 ExperimentMetrics；窗口程序用 advance_physics_steps
            分帧驱动时得到相同结果。
        """
        while not self.case_done:
            self.advance_physics_steps()
        if self.metrics is None:
            raise AssertionError("completed visual case has no metrics")
        return self.metrics

    def next_case(self) -> bool:
        """进入下一组工况并重置模型与统计。

        返回：
            成功进入下一组返回 True；已经是最后一组则返回 False。
        异常：
            RuntimeError: 当前工况尚未结束时尝试切换。
        """
        if not self.case_done:
            raise RuntimeError("cannot advance before the current case finishes")
        if not self.has_next:
            return False
        self.case_index += 1
        self._prepare_case()
        return True

    def restart(self) -> None:
        """清除全部结果并从第一组工况重新开始。"""
        self.case_index = 0
        self.results.clear()
        self._prepare_case()


def format_console_result(
    metrics: ExperimentMetrics,
    index: int,
    total: int,
) -> str:
    """生成一组真实仿真结束时打印到终端的单行摘要。

    参数：
        metrics: 该组仿真结束后的完整验收指标。
        index: 当前工况的从 0 开始索引。
        total: 工况总数。
    返回：
        包含 PASS/FAIL、实测速度、倾角、最低高度和观测年龄的摘要文本。
    """
    status = "PASS" if metrics.acceptance_passed else "FAIL"
    text = (
        f"[{index + 1}/{total} {status}] {metrics.name} | "
        f"mean_vx={metrics.mean_forward_vx_last_1s:+.3f} m/s "
        f"err={metrics.steady_speed_error_mps:+.4f} | "
        f"peak_tilt={metrics.peak_tilt_deg:.3f} deg | "
        f"min_z={metrics.min_base_z_m:.4f} m | "
        f"obs_age={metrics.max_observation_age_ms:.1f}/"
        f"{metrics.expected_observation_age_ms:.1f} ms | "
        f"age_mismatch={metrics.observation_age_mismatch_updates}"
    )
    if not metrics.acceptance_passed:
        text += " | " + "; ".join(metrics.failed_criteria)
    return text


def format_hud(
    session: VisualTestSession,
    dwell_remaining_s: float = 0.0,
) -> str:
    """生成 MuJoCo 窗口左上角的实时测试抬头显示文本。

    参数：
        session: 当前可视化会话，可处于运行中、等待下一组或全部完成状态。
        dwell_remaining_s: 本组结果还要停留显示的剩余秒数。
    返回：
        多行 HUD 文本，含工况名、目标、延迟、计时、实时量和验收结论。
    """
    spec = session.spec
    total = len(session.specs)
    lines = [
        f"WHEEL-LEG VISUAL TEST   {session.case_index + 1}/{total}",
        f"Case: {spec.name}",
        (
            f"Target {spec.target_vx_mps:+.2f} m/s | Delay {spec.delay_ms:.0f} ms | "
            f"Sim time {session.model.data.time:.2f}/{spec.duration_s:.2f} s"
        ),
    ]
    metrics = session.metrics
    if session.case_done and metrics is not None:
        verdict = "PASS" if metrics.acceptance_passed else "FAIL"
        lines.extend(
            [
                f"RESULT: {verdict}   ({metrics.control_updates} control updates)",
                (
                    f"mean vx {metrics.mean_forward_vx_last_1s:+.3f} m/s | "
                    f"speed error {metrics.steady_speed_error_mps:+.4f} m/s"
                ),
                (
                    f"peak tilt {metrics.peak_tilt_deg:.3f} deg | "
                    f"min z {metrics.min_base_z_m:.4f} m | "
                    f"obs age {metrics.max_observation_age_ms:.1f}/"
                    f"{metrics.expected_observation_age_ms:.1f} ms | "
                    f"age mismatch {metrics.observation_age_mismatch_updates}"
                ),
            ]
        )
        if not metrics.acceptance_passed:
            lines.append("Reason: " + "; ".join(metrics.failed_criteria))
    else:
        last = session.last_record
        wheel_target = (
            f"{last.wheel_targets_rad_s[0]:+.2f}"
            if last is not None and last.wheel_targets_rad_s
            else "waiting"
        )
        lines.extend(
            [
                "STATUS: RUNNING",
                (
                    f"live vx {session.last_forward_vx_mps:+.3f} m/s | "
                    f"peak tilt {session.peak_tilt_deg:.3f} deg | "
                    f"min z {session.min_base_z_m:.4f} m"
                ),
                (
                    f"max obs age {session.max_obs_age_ms:.1f} ms | "
                    f"wheel target {wheel_target} rad/s"
                ),
            ]
        )

    if session.all_completed:
        passed = sum(1 for item in session.results if item.acceptance_passed)
        lines.append(
            f"ALL CASES COMPLETE: {passed}/{total} PASS | R replay | close window"
        )
    elif session.case_done and session.has_next:
        lines.append(
            f"Next case in {max(0.0, dwell_remaining_s):.1f} s | "
            "N next | R replay | close window"
        )
    elif session.case_done:
        lines.append("N restart | R replay | close window")
    else:
        lines.append("N next after result | R replay | close window")
    return "\n".join(lines)


def run_visual_tests(
    library_path: Path | str | None = None,
    dwell_s: float = DEFAULT_DWELL_S,
    specs: Iterable[ExperimentSpec] = PHASE1_EXPERIMENTS,
) -> tuple[bool, int, int]:
    """打开真实 MuJoCo 窗口，实时逐组运行实验并在 HUD 和终端显示验收结果。

    参数：
        library_path: 可选 C ABI 动态库路径；None 时使用默认构建产物。
        dwell_s: 每组结束后停留显示结果的时间，单位 s。
        specs: 要播放的工况序列，默认全部 10 组 Phase-1 实验。
    返回：
        (是否全部完成且全部通过, 已完成组数, 总组数)。
    异常：
        RuntimeError: 查看器无法启动或运行失败。
    """
    try:
        import mujoco
        import mujoco.viewer
    except ImportError as exc:  # pragma: no cover - optional dependency path
        raise RuntimeError(
            "MuJoCo viewer is unavailable; install hal/sim/wheelleg/requirements.txt"
        ) from exc

    session = VisualTestSession(
        library_path=library_path,
        specs=specs,
        dwell_s=dwell_s,
    )
    restart_requested = False
    next_requested = False

    def key_callback(keycode: int) -> None:
        """记录查看器按键：N 请求进入下一组，R 请求从头重播。

        参数：
            keycode: MuJoCo 查看器传入的按键编码。
        """
        nonlocal restart_requested, next_requested
        try:
            key = chr(keycode).lower()
        except (ValueError, OverflowError):
            return
        if key == "n":
            next_requested = True
        elif key == "r":
            restart_requested = True

    try:
        with mujoco.viewer.launch_passive(
            session.model.model,
            session.model.data,
            key_callback=key_callback,
            show_left_ui=False,
            show_right_ui=False,
        ) as viewer:
            viewer.cam.distance = 2.4
            viewer.cam.elevation = -18.0
            viewer.cam.azimuth = 135.0
            viewer.cam.lookat[:] = session.model.data.qpos[:3]
            dwell_until = 0.0
            last_hud_time = 0.0
            force_hud = True

            print(
                "visual test sequence: watch the robot and the top-left HUD; "
                "N=next after result, R=replay, close window to exit",
                flush=True,
            )
            while viewer.is_running():
                frame_started = time.perf_counter()
                now = frame_started

                if restart_requested:
                    restart_requested = False
                    next_requested = False
                    session.restart()
                    dwell_until = 0.0
                    force_hud = True
                    print("--- replay from case 1 ---", flush=True)
                elif next_requested:
                    next_requested = False
                    if session.case_done:
                        if not session.next_case():
                            session.restart()
                        dwell_until = 0.0
                        force_hud = True

                if not session.case_done:
                    session.advance_physics_steps()
                    if session.case_done and session.metrics is not None:
                        print(
                            format_console_result(
                                session.metrics,
                                session.case_index,
                                len(session.specs),
                            ),
                            flush=True,
                        )
                        dwell_until = time.perf_counter() + session.dwell_s
                        force_hud = True
                elif (
                    not session.all_completed
                    and session.has_next
                    and dwell_until > 0.0
                    and time.perf_counter() >= dwell_until
                ):
                    dwell_until = 0.0
                    session.next_case()
                    force_hud = True
                    print(
                        f"--- starting case {session.case_index + 1}/"
                        f"{len(session.specs)}: {session.spec.name} ---",
                        flush=True,
                    )

                viewer.cam.lookat[:] = session.model.data.qpos[:3]
                now = time.perf_counter()
                dwell_remaining = (
                    max(0.0, dwell_until - now)
                    if session.case_done and session.has_next
                    else 0.0
                )
                if force_hud or now - last_hud_time >= 0.05:
                    viewer.set_texts(
                        [
                            (
                                mujoco.mjtFontScale.mjFONTSCALE_150,
                                mujoco.mjtGridPos.mjGRID_TOPLEFT,
                                format_hud(session, dwell_remaining),
                                None,
                            )
                        ]
                    )
                    last_hud_time = now
                    force_hud = False
                viewer.sync()

                elapsed = time.perf_counter() - frame_started
                remaining = CONTROL_PERIOD_S - elapsed
                if remaining > 0.0:
                    time.sleep(remaining)
    except Exception as exc:
        if isinstance(exc, (KeyboardInterrupt, SystemExit)):
            raise
        raise RuntimeError(
            "failed to start or drive the visual test viewer. "
            "Use the headless experiment runner on a host without a display. "
            f"Original error: {exc}"
        ) from exc

    completed = len(session.results)
    all_passed = (
        completed == len(session.specs)
        and all(item.acceptance_passed for item in session.results)
    )
    print(
        f"visual tests closed: completed={completed}/{len(session.specs)} "
        f"all_passed={all_passed}",
        flush=True,
    )
    return all_passed, completed, len(session.specs)


def _parser() -> argparse.ArgumentParser:
    """创建可视化测试命令行参数解析器。"""
    parser = argparse.ArgumentParser(
        prog="python -m hal.sim.wheelleg.visual_tests",
        description=(
            "Open MuJoCo and watch the C++ velocity controller run the fixed "
            "Phase-1 experiment cases in real time."
        ),
    )
    parser.add_argument(
        "--library",
        type=Path,
        default=None,
        help="optional path to libwheelleg_velocity.so/.dll",
    )
    parser.add_argument(
        "--dwell-s",
        type=float,
        default=DEFAULT_DWELL_S,
        help="seconds to keep each PASS/FAIL result on screen (default 1.5)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """启动真实 MuJoCo 可视化测试并返回进程退出码。

    参数：
        argv: 可选命令行参数列表；None 时由 argparse 读取 sys.argv。
    返回：
        0 表示全部工况完成并通过；1 表示存在未通过工况；
        2 表示依赖、动态库、参数或查看器启动错误。
    """
    args = _parser().parse_args(argv)
    try:
        all_passed, completed, total = run_visual_tests(
            library_path=args.library,
            dwell_s=args.dwell_s,
        )
    except (CppControllerLibraryError, ImportError, RuntimeError, ValueError) as exc:
        print(f"wheelleg visual tests failed: {exc}", file=sys.stderr)
        return 2

    if completed != total:
        print(
            f"wheelleg visual tests stopped early after {completed}/{total} cases",
            file=sys.stderr,
        )
        return 2
    if not all_passed:
        print("wheelleg visual tests: one or more cases failed", file=sys.stderr)
        return 1
    print("PASS wheelleg visual simulation tests")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
