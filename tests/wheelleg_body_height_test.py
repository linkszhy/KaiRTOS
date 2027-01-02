"""D15 Python/ABI 与真实 MuJoCo P01–P05 回归。

P01–P05 在独立临时目录和独立子进程中运行，避免 MuJoCo 模型跨工况滞留内存；
失败直接抛出异常并以非零退出码结束。
"""

from __future__ import annotations

import ctypes
import json
import math
import os
import shutil
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from hal.sim.wheelleg.body_height import (  # noqa: E402
    BODY_HEIGHT_ABI_VERSION,
    BodyHeightAdapter,
    Config,
    default_config,
)
from hal.sim.wheelleg.body_height_experiments import (  # noqa: E402
    run_protection_scenarios,
)
from hal.sim.wheelleg.model import WheelLegModel  # noqa: E402


def check(condition: bool, message: str) -> None:
    if not condition:
        raise AssertionError(message)


def test_abi_and_validation() -> None:
    # Windows 上必须先构造 MuJoCo 模型，再加载 libwheelleg_kinematics；
    # 反向顺序会让模型编译进入病态慢路径（实测约 200 s/模型）。
    model = WheelLegModel()
    observation = model.observe()
    adapter = BodyHeightAdapter()
    try:
        check(adapter.lib.wheelleg_body_height_abi_version() == BODY_HEIGHT_ABI_VERSION,
              "ABI version must be 1")
        c_config = Config()
        check(
            adapter.lib.wheelleg_body_height_default_config(ctypes.byref(c_config)) == 0,
            "C default config call",
        )
        python_config = default_config()
        for field, _ctype in Config._fields_:
            check(
                getattr(c_config, field) == getattr(python_config, field),
                f"default config mismatch: {field}",
            )
        check(
            adapter.lib.wheelleg_body_height_default_config(None) == 17,
            "null default-config pointer must return invalid_argument",
        )
        handle = ctypes.c_void_p()
        check(adapter.lib.wheelleg_body_height_create(None) == 17,
              "create null out must return invalid_argument")
        check(adapter.lib.wheelleg_body_height_create(ctypes.byref(handle)) == 0
              and bool(handle.value), "create valid handle")
        check(adapter.lib.wheelleg_body_height_start(None, None, 0.0, None) == 17,
              "start null handle")
        adapter.lib.wheelleg_body_height_destroy(handle)
        adapter.lib.wheelleg_body_height_destroy(None)
        check(adapter.request_emergency_stop() == 0, "emergency request code")
        check(adapter.reset_for_recovery() == 0, "reset recovery code")

        check(adapter.initialize(observation, 0.0, python_config, 0.42) == 0,
              "initialize")
        # 非法整数 valid=2 走观测保护，而不是当作普通有效帧。
        status, output = adapter.update(observation, 0.0, python_config, valid=2)
        check(status == 14 and output["status"] == 14,
              "valid>1 must route to tracking failure")
        check(output["tracking"]["last_status"] == 2 and output["action_written"],
              "valid>1 must trigger invalid-state hold action")

        # Python 维度/有限性检查在进入 C ABI 前显式失败。
        bad_dimension = replace(
            observation,
            leg_joint_positions_rad=np.zeros(11, dtype=np.float64),
        )
        try:
            adapter.observation_struct(bad_dimension)
        except ValueError:
            pass
        else:
            raise AssertionError("wrong leg dimension must be rejected")
        bad_finite = replace(observation, time_s=float("nan"))
        try:
            adapter.observation_struct(bad_finite)
        except ValueError:
            pass
        else:
            raise AssertionError("non-finite observation time must be rejected")
        bad_base = observation.base_position_m.copy()
        bad_base[2] = float("nan")
        try:
            adapter.observation_struct(replace(observation, base_position_m=bad_base))
        except ValueError:
            pass
        else:
            raise AssertionError("non-finite valid observation must be rejected")
    finally:
        adapter.close()


def test_protection_dynamics() -> None:
    build = ROOT / "build"
    build.mkdir(exist_ok=True)
    directory = build / f"d15_protection_test_{os.getpid()}"
    if directory.exists():
        shutil.rmtree(directory, ignore_errors=True)
    directory.mkdir(parents=True, exist_ok=True)
    try:
        summary = run_protection_scenarios(directory)
        check(
            set(summary["scenarios"]) == {"P01", "P02", "P03", "P04", "P05"},
            "protection scenario set",
        )
        for name, scenario in summary["scenarios"].items():
            check(bool(scenario.get("PASS")), f"{name} must pass")
        p02 = summary["scenarios"]["P02"]["subcases"]
        check(bool(p02["short"]["PASS"]) and bool(p02["long"]["PASS"]),
              "P02 short and long subcases must both pass")
        check(summary["row_counts"]["P05"] == 726,
              "P05 must include three returns and post-return hold")
        for case_id in ("P01", "P02_short", "P02_long", "P03", "P04", "P05"):
            part = directory / f"protection_{case_id}_summary.json"
            check(part.is_file(), f"missing summary for {case_id}")
            json.loads(part.read_text(encoding="utf-8"))
        check((directory / "protection_trials.csv").is_file(),
              "protected trial CSV must be written")
    finally:
        # 构建目录是忽略产物；清理失败不影响测试结论，但成功时不留临时目录。
        shutil.rmtree(directory, ignore_errors=True)


if __name__ == "__main__":
    # 先跑子进程隔离的动力学回归，再在本进程加载 libwheelleg_kinematics；
    # 避免父进程持有该 DLL 时子进程 Windows MuJoCo 模型编译变慢。
    test_protection_dynamics()
    test_abi_and_validation()
    print("PASS D15 Python ctypes/ABI validation and P01-P05 MuJoCo protection")
