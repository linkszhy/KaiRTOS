"""12-DOF 统一控制器的固定 10 组轮腿仿真基线（由 Phase-1 v0.1 迁移）。

运行：

    python -m hal.sim.wheelleg.experiments --output results/wheelleg_phase1

每个实验都会写出逐控制周期 CSV，并汇总为 ``summary.csv`` / ``summary.json``。
所有工况使用同一个 C++ 控制律；最后一个工况把 Kp 和校正上限设为 0，
用于量化的纯前馈消融，不代表另一套控制器实现。
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import platform
import sys
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from .constants import CONTROL_PERIOD_S, MAX_OBSERVATION_AGE_S
from .cpp_controller import (
    CppControllerLibraryError,
    default_library_path,
)
from .unified_controller import UnifiedCppController
from .simulation import SimulationConfig, WheelLegSimulation

PHASE1_EXPERIMENT_SET = "phase1-baseline-v0.1"  # 写入汇总 JSON 的实验集版本名。
STEADY_STATE_WINDOW_S = 1.0                      # 稳态速度均值取运行结束前的最后 1 s。
# 这些阈值是当前名义仿真工况的验收门槛，不是对所有路面/硬件的性能承诺。
MAX_ABS_STEADY_SPEED_ERROR_MPS = 0.02  # 稳态平均速度与目标之差的绝对上限，单位 m/s。
MAX_PEAK_TILT_DEG = 2.0               # 允许的最大峰值倾角，单位度。
MIN_BASE_HEIGHT_M = 0.40              # 运行期间允许的最低机身高度，单位 m。
OBSERVATION_AGE_TOLERANCE_MS = 1e-6   # 观测年龄等于延迟期望值时的浮点比较容差，单位毫秒。


@dataclass(frozen=True)
class ExperimentSpec:
    """一个可重复执行的工况；默认时长 4 s、50 Hz、无观测延迟。"""

    name: str                                        # 工况唯一名，也用作逐周期 CSV 的文件名。
    target_vx_mps: float                             # 目标车身前进速度，单位 m/s；负数表示倒车。
    duration_s: float = 4.0                          # 仿真运行总时长，单位 s。
    delay_ms: float = 0.0                            # 观测历史延迟，单位毫秒。
    kp: float | None = None                          # 覆盖 Config.kp；None 表示沿用 C++ 默认增益。
    correction_limit_rad_s: float | None = None      # 覆盖反馈校正上限，单位 rad/s；None 表示沿用默认值。
    description: str = ""                            # 人类可读的工况用途说明，写入汇总。


# 固定顺序和数量，方便将 summary.csv 与历史基线逐行比较。
PHASE1_EXPERIMENTS: tuple[ExperimentSpec, ...] = (
    ExperimentSpec("stand_still", 0.0, description="零目标站姿保持"),
    ExperimentSpec("forward_0p1", 0.1, description="低速前进"),
    ExperimentSpec("forward_0p2", 0.2, description="常规前进基线"),
    ExperimentSpec("forward_0p4", 0.4, description="较高速前进，未触及 13 rad/s 轮速上限"),
    ExperimentSpec("reverse_0p1", -0.1, description="低速倒车"),
    ExperimentSpec("reverse_0p2", -0.2, description="常规倒车基线"),
    ExperimentSpec("delay_20ms_forward_0p2", 0.2, delay_ms=20.0,
                   description="20 ms 观测延迟"),
    ExperimentSpec("delay_40ms_forward_0p2", 0.2, delay_ms=40.0,
                   description="40 ms 观测延迟"),
    ExperimentSpec("delay_80ms_forward_0p2", 0.2, delay_ms=80.0,
                   description="80 ms 观测延迟，仍低于 100 ms 最大年龄"),
    ExperimentSpec(
        "feedforward_only_forward_0p2",
        0.2,
        kp=0.0,
        correction_limit_rad_s=0.0,
        description="Kp=0 的纯前馈消融，用来和闭环基线比较",
    ),
)


@dataclass(frozen=True)
class ExperimentMetrics:
    """一个实验的可比较结果；CSV 与 JSON 都由这个结构生成。"""

    name: str                                        # 工况唯一名，与 ExperimentSpec.name 对应。
    description: str                                 # 工况用途说明。
    target_vx_mps: float                             # 目标车身前进速度，单位 m/s。
    delay_ms: float                                  # 配置的观测历史延迟，单位毫秒。
    duration_s: float                                # 仿真运行总时长，单位 s。
    kp: float                                        # 本次实际使用的比例增益，单位 (rad/s)/(m/s)。
    correction_limit_rad_s: float                    # 本次实际使用的反馈校正上限，单位 rad/s。
    result: str                                      # MuJoCo 运行结论：UPRIGHT 或 FELL。
    stop_ms: float                                   # 仿真停止时的模型时间，单位毫秒。
    control_updates: int                             # 实际执行并记录的控制器更新次数。
    mean_forward_vx_last_1s: float                   # 最后 1 s 真值车身前进速度的均值，单位 m/s。
    steady_speed_error_mps: float                    # 上述均值减去目标速度，单位 m/s；带正负号。
    peak_tilt_deg: float                             # 整个运行期间的峰值倾角，单位度。
    min_base_z_m: float                              # 整个运行期间的最低机身高度，单位 m。
    final_x_m: float                                 # 停止时车身在世界系 x 方向的位置，单位 m。
    max_observation_age_ms: float                    # 控制器实际使用的观测最大年龄，单位毫秒。
    expected_observation_age_ms: float               # 按物理步长量化后的期望稳态观测年龄，单位毫秒。
    observation_age_mismatch_updates: int            # 达到期望延迟后，年龄不等于期望值的控制更新次数。
    wheel_saturated_updates: int                     # 最终轮速目标触及上限的控制周期数。
    acceptance_passed: bool                          # 是否通过全部验收门槛。
    failed_criteria: tuple[str, ...]                 # 未通过项的可读说明；空元组表示全部通过。


SUMMARY_COLUMNS = (
    "name",
    "description",
    "target_vx_mps",
    "delay_ms",
    "duration_s",
    "kp",
    "correction_limit_rad_s",
    "result",
    "stop_ms",
    "control_updates",
    "mean_forward_vx_last_1s",
    "steady_speed_error_mps",
    "peak_tilt_deg",
    "min_base_z_m",
    "final_x_m",
    "max_observation_age_ms",
    "expected_observation_age_ms",
    "observation_age_mismatch_updates",
    "wheel_saturated_updates",
    "acceptance_passed",
    "failed_criteria",
)


def _steady_mean_forward(records, stop_ms: float) -> float:
    """取最后 1 s 真值车身前进速度的平均值，避开启动瞬态。

    参数：
        records: 一轮仿真的逐控制周期 ControlRecord 列表。
        stop_ms: 仿真停止时刻，单位毫秒；用于确定最后 1 s 窗口。
    返回：
        窗口内真值车身前进速度的算术平均值，单位 m/s。
    """

    window_start_ms = stop_ms - STEADY_STATE_WINDOW_S * 1000.0
    tail = [
        float(record.forward_vx_mps)
        for record in records
        if record.forward_vx_mps is not None
        and record.t_ms >= window_start_ms - 1e-9
    ]
    if not tail:
        raise RuntimeError("steady-state window contains no control record")
    return sum(tail) / len(tail)


def expected_observation_age_ms(
    spec: ExperimentSpec,
    physics_dt_s: float,
) -> float:
    """按 MuJoCo 物理步长把配置延迟量化为控制器应实际看到的稳态年龄。

    参数：
        spec: 工况定义，读取其中的 ``delay_ms`` 设定延迟。
        physics_dt_s: 物理步长，单位秒，例如当前模型的 0.002 s。
    返回：
        延迟按物理步长向上量化后的期望年龄，单位毫秒。
    """
    return (
        math.ceil(spec.delay_ms / 1000.0 / physics_dt_s - 1e-12)
        * physics_dt_s
        * 1000.0
    )


def _acceptance_failures(
    spec: ExperimentSpec,
    metrics: ExperimentMetrics,
) -> tuple[str, ...]:
    """按 Phase-1 验收门槛返回未通过项；空元组表示通过。

    参数：
        spec: 该工况的目标速度、时长和延迟设置。
        metrics: 已从仿真结果计算出的验收指标。
    返回：
        每项未通过条件的可读字符串；全部通过时返回空元组。
    """

    failures: list[str] = []
    if metrics.result != "UPRIGHT":
        failures.append(f"result={metrics.result}")
    if metrics.peak_tilt_deg >= MAX_PEAK_TILT_DEG:
        failures.append(
            f"peak_tilt_deg={metrics.peak_tilt_deg:.3f} >= {MAX_PEAK_TILT_DEG:.3f}"
        )
    if metrics.min_base_z_m <= MIN_BASE_HEIGHT_M:
        failures.append(
            f"min_base_z_m={metrics.min_base_z_m:.4f} <= {MIN_BASE_HEIGHT_M:.3f}"
        )
    expected_updates = int(round(spec.duration_s / CONTROL_PERIOD_S))
    if metrics.control_updates != expected_updates:
        failures.append(
            f"control_updates={metrics.control_updates} != {expected_updates}"
        )
    if abs(metrics.steady_speed_error_mps) > MAX_ABS_STEADY_SPEED_ERROR_MPS:
        failures.append(
            "abs(steady_speed_error_mps)="
            f"{abs(metrics.steady_speed_error_mps):.4f} > "
            f"{MAX_ABS_STEADY_SPEED_ERROR_MPS:.4f}"
        )
    # 只检查“年龄不超过设定延迟”会放过“设定 80 ms、程序却始终用 0 ms 新帧”的
    # 回归。验收要求最长年龄确实达到量化后的设定值，并要求从达到该延迟起
    # 每个控制周期实际选择的历史帧年龄都与该值一致，而不只检查最后 1 s。
    if (
        abs(
            metrics.max_observation_age_ms
            - metrics.expected_observation_age_ms
        )
        > OBSERVATION_AGE_TOLERANCE_MS
    ):
        failures.append(
            f"max_observation_age_ms={metrics.max_observation_age_ms:.3f} != "
            f"expected_observation_age_ms={metrics.expected_observation_age_ms:.3f}"
        )
    if metrics.observation_age_mismatch_updates != 0:
        failures.append(
            "observation_age_mismatch_updates="
            f"{metrics.observation_age_mismatch_updates} != 0"
        )
    numeric_fields = (
        metrics.stop_ms,
        metrics.mean_forward_vx_last_1s,
        metrics.steady_speed_error_mps,
        metrics.peak_tilt_deg,
        metrics.min_base_z_m,
        metrics.final_x_m,
        metrics.max_observation_age_ms,
        metrics.expected_observation_age_ms,
    )
    if not all(math.isfinite(value) for value in numeric_fields):
        failures.append("non-finite metric")
    return tuple(failures)


def _build_experiment_metrics(
    spec: ExperimentSpec,
    result,
    kp: float,
    correction_limit_rad_s: float,
    expected_observation_age_ms: float,
) -> ExperimentMetrics:
    """从一次真实仿真结果计算指标并执行验收。

    参数：
        spec: 本次工况定义，提供目标速度、时长和设定延迟。
        result: WheelLegSimulation.run_headless() 返回的完整仿真结果。
        kp: 本次控制器实际使用的比例增益，单位 (rad/s)/(m/s)。
        correction_limit_rad_s: 本次实际使用的反馈校正上限，单位 rad/s。
        expected_observation_age_ms: 按模型物理步长量化后的期望稳态观测年龄，单位毫秒。
    返回：
        带实际延迟、稳态年龄偏差次数、验收结论和失败原因的 ExperimentMetrics。
    """

    mean_forward_vx = _steady_mean_forward(result.records, result.stop_ms)
    # 启动阶段历史队列尚未积累满，年龄从 0 逐步爬升是既定语义；
    # 从 t_ms 达到期望年龄起，每一次控制更新都必须使用完全相同的延迟。
    age_mismatch_updates = sum(
        1
        for record in result.records
        if record.t_ms >= expected_observation_age_ms - 1e-9
        and abs(record.age_ms - expected_observation_age_ms)
        > OBSERVATION_AGE_TOLERANCE_MS
    )
    metrics = ExperimentMetrics(
        name=spec.name,
        description=spec.description,
        target_vx_mps=spec.target_vx_mps,
        delay_ms=spec.delay_ms,
        duration_s=spec.duration_s,
        kp=kp,
        correction_limit_rad_s=correction_limit_rad_s,
        result=result.result,
        stop_ms=result.stop_ms,
        control_updates=result.control_updates,
        mean_forward_vx_last_1s=mean_forward_vx,
        steady_speed_error_mps=mean_forward_vx - spec.target_vx_mps,
        peak_tilt_deg=result.peak_tilt_deg,
        min_base_z_m=result.min_base_z_m,
        final_x_m=result.final_x_m,
        max_observation_age_ms=result.max_observation_age_ms,
        expected_observation_age_ms=expected_observation_age_ms,
        observation_age_mismatch_updates=age_mismatch_updates,
        wheel_saturated_updates=sum(
            1 for record in result.records if record.wheel_saturated == 1
        ),
        acceptance_passed=False,
        failed_criteria=(),
    )
    failures = _acceptance_failures(spec, metrics)
    return replace(
        metrics,
        acceptance_passed=not failures,
        failed_criteria=failures,
    )


def run_experiment(
    spec: ExperimentSpec,
    output_dir: Path | str,
    library_path: Path | str | None = None,
) -> ExperimentMetrics:
    """运行一个工况并把逐周期数据写到 ``output_dir/<name>.csv``。

    参数：
        spec: 工况定义，包含目标速度、时长、延迟和可选增益覆盖。
        output_dir: 保存逐周期 CSV 和汇总文件的目录，不存在时自动创建。
        library_path: 可选 C ABI 动态库路径；None 时使用默认构建产物。
    返回：
        带验收结论、诊断统计和稳态误差的 ExperimentMetrics。
    """

    # 延迟导入：只运行 C++ core/原生测试时不要求安装 MuJoCo。
    from .model import WheelLegModel

    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    model = WheelLegModel()
    # 仿真把延迟按物理步长向上量化到“ceil(delay/dt)*dt”；验收期望值必须使用
    # 同一个独立计算出的量化结果，不能直接采用程序自己报告的 max_age。
    expected_age_ms = expected_observation_age_ms(spec, model.physics_dt)
    controller = UnifiedCppController(
        library_path=library_path,
        kp=spec.kp,
        correction_limit_rad_s=spec.correction_limit_rad_s,
    )
    controller.linear_velocity_mps = spec.target_vx_mps
    simulation = WheelLegSimulation(
        model=model,
        controller=controller,
        config=SimulationConfig(
            duration_s=spec.duration_s,
            control_period_s=CONTROL_PERIOD_S,
            observation_delay_s=spec.delay_ms / 1000.0,
            max_observation_age_s=max(MAX_OBSERVATION_AGE_S, spec.delay_ms / 1000.0),
        ),
    )
    result = simulation.run_headless()
    simulation.write_csv(output / f"{spec.name}.csv", result.records)

    config = controller.config_dict
    return _build_experiment_metrics(
        spec=spec,
        result=result,
        kp=float(config["kp"]),
        correction_limit_rad_s=float(config["correction_limit_rad_s"]),
        expected_observation_age_ms=expected_age_ms,
    )


def _summary_row(metrics: ExperimentMetrics) -> dict[str, object]:
    """把单个实验结果转成适合写入 CSV 的列字典。

    ``failed_criteria`` 用分号拼接为文本，布尔验收结果写成 0/1，
    其余列按 SUMMARY_COLUMNS 的固定顺序提取。

    参数：
        metrics: 单个实验的完整指标对象。
    返回：
        只包含 SUMMARY_COLUMNS 规定列名的 CSV 行字典。
    """
    row = asdict(metrics)
    row["acceptance_passed"] = int(metrics.acceptance_passed)
    row["failed_criteria"] = "; ".join(metrics.failed_criteria)
    return {column: row[column] for column in SUMMARY_COLUMNS}


def run_phase1_experiments(
    output_dir: Path | str,
    library_path: Path | str | None = None,
) -> tuple[list[ExperimentMetrics], Path]:
    """按固定顺序运行全部 10 个工况并写出汇总。

    参数：
        output_dir: 逐周期 CSV、summary.csv 和 summary.json 的输出目录。
        library_path: 可选 C ABI 动态库路径；None 时使用默认构建产物。
    返回：
        (按固定顺序排列的 10 组指标, summary.csv 的路径)。
    """

    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    metrics: list[ExperimentMetrics] = []
    for spec in PHASE1_EXPERIMENTS:
        item = run_experiment(spec, output, library_path=library_path)
        metrics.append(item)
        status = "PASS" if item.acceptance_passed else "FAIL"
        print(
            f"{status} {item.name}: upright={item.result == 'UPRIGHT'} "
            f"steady_error={item.steady_speed_error_mps:+.5f} m/s "
            f"peak_tilt={item.peak_tilt_deg:.3f} deg "
            f"min_z={item.min_base_z_m:.4f} m "
            f"obs_age={item.max_observation_age_ms:.1f}/"
            f"{item.expected_observation_age_ms:.1f} ms "
            f"age_mismatch={item.observation_age_mismatch_updates} "
            f"saturated_updates={item.wheel_saturated_updates}",
            flush=True,
        )

    summary_csv = output / "summary.csv"
    with summary_csv.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=SUMMARY_COLUMNS)
        writer.writeheader()
        for item in metrics:
            writer.writerow(_summary_row(item))

    try:
        import mujoco
        import numpy

        mujoco_version = mujoco.__version__
        numpy_version = numpy.__version__
    except ImportError:  # 正常实验继续可用；版本只用于可复现记录。
        mujoco_version = "unavailable"
        numpy_version = "unavailable"

    default_config = UnifiedCppController(library_path=library_path).config_dict
    payload = {
        "schema": 1,
        "experiment_set": PHASE1_EXPERIMENT_SET,
        "all_passed": all(item.acceptance_passed for item in metrics),
        "passed_cases": sum(1 for item in metrics if item.acceptance_passed),
        "total_cases": len(metrics),
        "acceptance": {
            "steady_state_window_s": STEADY_STATE_WINDOW_S,
            "max_abs_steady_speed_error_mps": MAX_ABS_STEADY_SPEED_ERROR_MPS,
            "max_peak_tilt_deg": MAX_PEAK_TILT_DEG,
            "min_base_z_m": MIN_BASE_HEIGHT_M,
            "observation_age_tolerance_ms": OBSERVATION_AGE_TOLERANCE_MS,
        },
        "default_controller_config": {
            **default_config,
            "stance_rad": list(default_config["stance_rad"]),
        },
        "environment": {
            "python": platform.python_version(),
            "numpy": numpy_version,
            "mujoco": mujoco_version,
        },
        "experiments": [
            {**asdict(item), "failed_criteria": list(item.failed_criteria)}
            for item in metrics
        ],
    }
    summary_json = output / "summary.json"
    summary_json.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    return metrics, summary_csv


def _parser() -> argparse.ArgumentParser:
    """创建实验命令行的参数解析器，支持输出目录和动态库路径。"""
    parser = argparse.ArgumentParser(
        prog="python -m hal.sim.wheelleg.experiments",
        description="Run the fixed 10-case Phase-1 wheelleg velocity-controller experiment set.",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("results/wheelleg_phase1"),
        help="directory for per-case CSVs and summary files",
    )
    parser.add_argument(
        "--library",
        type=Path,
        default=None,
        help="optional path to libwheelleg_velocity.so/.dll",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """运行固定 10 组实验并按结果返回进程退出码。

    返回 0 表示 10 组全部通过验收，1 表示运行失败或存在未通过工况，
    2 表示缺少 NumPy/MuJoCo 等可选依赖。

    参数：
        argv: 可选命令行参数列表；None 时使用 sys.argv[1:]。
    """
    args = _parser().parse_args(argv)
    try:
        metrics, summary_csv = run_phase1_experiments(
            args.output, library_path=args.library
        )
    except ImportError as exc:
        print(f"wheelleg experiments need optional dependencies: {exc}", file=sys.stderr)
        return 2
    except (CppControllerLibraryError, OSError, RuntimeError, ValueError) as exc:
        print(f"wheelleg experiments failed: {exc}", file=sys.stderr)
        return 1

    passed = sum(1 for item in metrics if item.acceptance_passed)
    print(
        f"experiment_set={PHASE1_EXPERIMENT_SET} total={len(metrics)} "
        f"passed={passed} summary={summary_csv}"
    )
    if passed == len(metrics):
        print("PASS wheelleg Phase-1 experiment acceptance")
        return 0
    for item in metrics:
        if not item.acceptance_passed:
            print(
                f"FAIL {item.name}: " + "; ".join(item.failed_criteria),
                file=sys.stderr,
            )
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
