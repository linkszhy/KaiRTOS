"""从原始 16-DOF RC_WheelLeg MJCF 生成 12-DOF 主动自由度仿真模型。

12-DOF 方案不是重新建模：机身、腿长、质量、惯量、碰撞体、网格、执行器增益
和力矩上限全部沿用上游文件。唯一变化是按减配图取消四条腿的髋外展主动自由度：
删除四个 ``*_hip_abduction_joint`` 铰链和对应执行器，使这些 link 通过固定连接
保留在机身树上。随后把 ``meshdir`` 指向原始网格目录，保持资产只有一份来源。

运行（项目根目录）：
    python -m hal.sim.wheelleg.derive_12dof
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

from .constants import MJCF_DIR, MJCF_12DOF_DIR, SCENE_12DOF_XML, WHEELLEG_12DOF_XML

_ABDUCTION_SUFFIX = "_hip_abduction_joint"
_SOURCE_WHEEL_XML = MJCF_DIR / "wheelleg.xml"
_SOURCE_SCENE_XML = MJCF_DIR / "scene.xml"
_TARGET_WHEEL_XML = MJCF_12DOF_DIR / "wheelleg_12dof.xml"
_TARGET_SCENE_XML = SCENE_12DOF_XML


def _write_xml(tree: ET.ElementTree, path: Path) -> None:
    """以固定缩进写出派生 XML，便于 Git 审查和重复生成哈希比较。

    参数：
        tree: 已修改完成的 XML 树。
        path: 目标路径；父目录不存在时创建。
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space="  ")
    tree.write(path, encoding="utf-8", xml_declaration=True)


def build_12dof_model() -> tuple[str, str]:
    """从原始 MJCF 生成 12-DOF XML 文本，不修改任何原始文件。

    返回：
        (12-DOF 机器人 XML 文本, 12-DOF 场景 XML 文本)。
    """
    robot = ET.parse(_SOURCE_WHEEL_XML)
    root = robot.getroot()
    root.set("model", "wheelleg_12dof")
    compiler = root.find("compiler")
    if compiler is None:
        raise ValueError("source wheelleg MJCF is missing <compiler>")
    compiler.set("meshdir", "../mjcf/meshes/")

    removed_joints: set[str] = set()
    for body in root.findall(".//body"):
        for joint in list(body.findall("joint")):
            name = joint.get("name", "")
            if name.endswith(_ABDUCTION_SUFFIX):
                removed_joints.add(name)
                body.remove(joint)
    if removed_joints != {
        f"{leg}{_ABDUCTION_SUFFIX}" for leg in ("fl", "fr", "rl", "rr")
    }:
        raise ValueError(f"unexpected abduction joints: {sorted(removed_joints)}")

    actuator = root.find("actuator")
    if actuator is None:
        raise ValueError("source wheelleg MJCF is missing <actuator>")
    removed_actuators = 0
    for general in list(actuator):
        if general.get("joint", "") in removed_joints:
            actuator.remove(general)
            removed_actuators += 1
    if removed_actuators != 4:
        raise ValueError(f"expected 4 abduction actuators, removed {removed_actuators}")

    scene = ET.parse(_SOURCE_SCENE_XML)
    scene_root = scene.getroot()
    scene_root.set("model", "wheelleg_12dof_scene")
    include = scene_root.find("include")
    if include is None:
        raise ValueError("source scene MJCF is missing <include>")
    include.set("file", "wheelleg_12dof.xml")

    return (
        ET.tostring(root, encoding="unicode"),
        ET.tostring(scene_root, encoding="unicode"),
    )


def write_12dof_model() -> None:
    """把生成的 12-DOF 机器人 XML 与场景 XML 写到固定目录。"""
    robot_text, scene_text = build_12dof_model()
    robot_tree = ET.ElementTree(ET.fromstring(robot_text))
    scene_tree = ET.ElementTree(ET.fromstring(scene_text))
    _write_xml(robot_tree, _TARGET_WHEEL_XML)
    _write_xml(scene_tree, _TARGET_SCENE_XML)


def main() -> int:
    """生成 12-DOF 派生模型并打印输出路径。

    返回：
        成功返回 0。
    """
    write_12dof_model()
    print(f"wrote 12-DOF robot XML: {WHEELLEG_12DOF_XML}")
    print(f"wrote 12-DOF scene XML: {SCENE_12DOF_XML}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
