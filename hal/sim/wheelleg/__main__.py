"""Command line entry point for the wheelleg MuJoCo simulation."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .constants import (
    CONTROL_PERIOD_S,
    MANIFEST_JSON,
    MAX_OBSERVATION_AGE_S,
)


def _parser() -> argparse.ArgumentParser:
    """构造轮腿仿真命令行解析器，声明后端、观测延迟和 CSV 等选项。"""
    parser = argparse.ArgumentParser(
        prog="python3 -m hal.sim.wheelleg",
        description=(
            "Run the RC_WheelLeg 16-DOF MuJoCo model. The reference controller "
            "holds the training stance and can drive straight ahead."
        ),
    )
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="open MuJoCo's interactive viewer instead of running headless",
    )
    parser.add_argument(
        "--seconds",
        type=float,
        default=None,
        help="run time in seconds (headless defaults to 5.0; viewer uses no limit by default)",
    )
    parser.add_argument(
        "--vx",
        type=float,
        default=0.0,
        help="reference forward speed command in m/s, from -1.0 to 1.0 (default 0.0)",
    )
    parser.add_argument(
        "--controller",
        choices=("unified", "reference", "cpp"),
        default="unified",
        help=(
            "controller backend: unified C++ 12-DOF interface (default), legacy "
            "Python reference, or the original v0.1 C ABI implementation"
        ),
    )
    parser.add_argument(
        "--profile",
        choices=("12dof", "16dof_reference"),
        default="12dof",
        help="MuJoCo model profile: 12-DOF active robot (default) or full 16-DOF reference",
    )
    parser.add_argument(
        "--library",
        type=Path,
        default=None,
        help=(
            "path to libwheelleg_velocity.so/.dll for --controller cpp "
            "(default: build/libwheelleg_velocity.*)"
        ),
    )
    parser.add_argument(
        "--delay-ms",
        type=float,
        default=0.0,
        help="observation delay in milliseconds for this run (default 0)",
    )
    parser.add_argument(
        "--max-age-ms",
        type=float,
        default=MAX_OBSERVATION_AGE_S * 1000.0,
        help="maximum permitted observation age in milliseconds (default 100)",
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=None,
        help="write per-control-step observations and targets to this CSV file",
    )
    parser.add_argument(
        "--info",
        action="store_true",
        help="print model files and model consistency facts, then exit",
    )
    return parser


def _print_info(profile: str = "12dof") -> int:
    """加载指定 profile 的模型并打印尺寸、自由度、执行器契约和来源文件哈希。

    参数：
        profile: "12dof" 或 "16dof_reference"。
    """
    from .model import WheelLegModel

    model = WheelLegModel(profile=profile)
    facts = model.describe()
    manifest = json.loads(MANIFEST_JSON.read_text(encoding="utf-8"))
    print(f"scene_xml={facts['scene_xml']}")
    print(f"manifest={MANIFEST_JSON}")
    print(f"total_mass_kg={facts['total_mass_kg']:.4f}")
    print(f"profile={facts['profile']} dof={facts['dof']}")
    print(f"hip_abduction_actuated={facts['hip_abduction_actuated']}")
    print(f"nq={facts['nq']} nv={facts['nv']} nu={facts['nu']}")
    print(f"physics_timestep_s={facts['timestep_s']:.6f}")
    print(f"control_hz={facts['control_hz']}")
    print("leg_joints=" + ",".join(facts["leg_joint_names"]))
    print("wheel_joints=" + ",".join(facts["wheel_joint_names"]))
    print(
        "actuator_profile="
        f"leg_position_kp={facts['leg_position_kp']} "
        f"leg_position_kd={facts['leg_position_kd']} "
        f"wheel_velocity_kd={facts['wheel_velocity_kd']} "
        f"effort_limit_nm={facts['effort_limit_nm']}"
    )
    print("source_files:")
    for relative, info in manifest["files"].items():
        print(f"  {relative} sha256={info['sha256']} bytes={info['bytes']}")
    return 0


def main(argv: list[str] | None = None) -> int:
    """解析参数并运行查看器或无窗口仿真。

    返回 0 表示运行完成；1 表示仿真/查看器失败；2 表示依赖、
    控制器配置或命令行参数错误。

    参数：
        argv: 可选命令行参数列表；None 时由 argparse 读取 sys.argv。
    """
    parser = _parser()
    args = parser.parse_args(argv)

    try:
        from .control import StanceDriveController
        from .cpp_controller import CppControllerLibraryError, CppVelocityController
        from .model import WheelLegModel
        from .simulation import SimulationConfig, WheelLegSimulation
        from .unified_controller import UnifiedCppController
    except ImportError as exc:
        print(str(exc), file=sys.stderr)
        return 2

    if args.info:
        try:
            return _print_info(args.profile)
        except ImportError as exc:
            print(str(exc), file=sys.stderr)
            return 2

    if not (-1.0 <= args.vx <= 1.0):
        parser.error("--vx must be between -1.0 and 1.0")
    if args.delay_ms < 0:
        parser.error("--delay-ms must be non-negative")
    if args.max_age_ms <= 0:
        parser.error("--max-age-ms must be positive")
    if args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds must be positive")
    if args.viewer and args.csv is not None:
        parser.error("--csv is only available in headless mode")
    if args.library is not None and args.controller == "reference":
        parser.error("--library is only valid with a C++ controller backend")
    if args.viewer and args.seconds is not None and args.seconds <= 0:
        parser.error("--seconds must be positive")

    duration_s = args.seconds if args.seconds is not None else 5.0
    config = SimulationConfig(
        duration_s=duration_s,
        control_period_s=CONTROL_PERIOD_S,
        observation_delay_s=args.delay_ms / 1000.0,
        max_observation_age_s=args.max_age_ms / 1000.0,
    )
    try:
        model = WheelLegModel(profile=args.profile)
    except (ImportError, ValueError) as exc:
        print(f"wheelleg model error: {exc}", file=sys.stderr)
        return 2
    if args.controller == "unified":
        try:
            # 控制器拓扑必须跟模型 profile 一致，不能固定用默认 12-DOF。
            controller = UnifiedCppController(
                library_path=args.library, dof=model.dof
            )
            controller.linear_velocity_mps = args.vx
        except (CppControllerLibraryError, ValueError) as exc:
            print(f"wheelleg controller error: {exc}", file=sys.stderr)
            return 2
    elif args.controller == "cpp":
        try:
            controller = CppVelocityController(library_path=args.library)
            controller.linear_velocity_mps = args.vx
        except (CppControllerLibraryError, ValueError) as exc:
            print(f"wheelleg controller error: {exc}", file=sys.stderr)
            return 2
    else:
        controller = StanceDriveController()
        controller.linear_velocity_mps = args.vx

    try:
        simulation = WheelLegSimulation(
            model=model,
            controller=controller,
            config=config,
        )
    except (ImportError, ValueError) as exc:
        print(f"wheelleg simulation configuration error: {exc}", file=sys.stderr)
        return 2

    if args.viewer:
        try:
            simulation.run_viewer(max_duration_s=args.seconds)
        except (ImportError, RuntimeError, ValueError) as exc:
            print(f"wheelleg viewer error: {exc}", file=sys.stderr)
            return 1
        return 0

    try:
        result = simulation.run_headless()
        if args.csv is not None:
            simulation.write_csv(args.csv, result.records)
    except (ImportError, RuntimeError, ValueError, OSError) as exc:
        print(f"wheelleg simulation failed: {exc}", file=sys.stderr)
        return 1

    print(result.summary())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
