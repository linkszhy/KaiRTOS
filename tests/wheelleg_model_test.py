"""WheelLeg MJCF provenance and structure checks. Standard library only."""

from __future__ import annotations

import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MJCF = ROOT / "hal" / "sim" / "wheelleg" / "mjcf"
MANIFEST_PATH = MJCF / "MANIFEST.json"


def check(condition, message):
    """断言条件，失败时抛出带说明的 AssertionError。

    参数：
        condition: 期望为真的条件。
        message: 失败时的诊断说明。
    """
    if not condition:
        raise AssertionError(message)


def sha256(path):
    """分块计算文件 SHA-256 十六进制摘要。

    参数：
        path: 待读取文件路径。
    返回：
        大写十六进制 SHA-256 字符串。
    """
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest().upper()


def test_manifest():
    """核对 19 项来源文件哈希、清单结构和上游训练控制契约。"""
    manifest = json.loads(MANIFEST_PATH.read_text(encoding="utf-8"))
    check(manifest["schema"] == 1, "manifest schema")
    check(
        manifest["selected_tree"] == "05_software/train/rc_mjlab/mjcf",
        "wrong upstream model tree selected",
    )
    files = manifest["files"]
    check("wheelleg.xml" in files and "scene.xml" in files, "missing XML files")
    check(len(files) == 19, f"expected 19 model files, got {len(files)}")
    check(
        files["wheelleg.xml"]["sha256"]
        == "C4FC13B28BDC411B6972BF89DE23CA943EE748DC2B82C15BD83CFD3B0507C360",
        "authoritative wheelleg.xml changed",
    )
    check(
        files["scene.xml"]["sha256"]
        == "70C0EF003855AC69D96779E1D2DCFD361EEC018BD6EF71B6A6BC293876A69458",
        "authoritative scene.xml changed",
    )

    for relative, info in files.items():
        path = MJCF / relative
        check(path.is_file(), f"missing asset {relative}")
        actual = sha256(path)
        check(actual == info["sha256"], f"checksum mismatch for {relative}")
        check(path.stat().st_size == info["bytes"], f"size mismatch for {relative}")

    expected = {
        "scene.xml",
        "wheelleg.xml",
        *(f"meshes/{p.name}" for p in (MJCF / "meshes").glob("*.STL")),
    }
    check(set(files) == expected, "manifest and mesh directory are out of sync")

    facts = manifest["compiled_model_facts"]
    check(facts["total_mass_kg"] == 18.0377, "unexpected manifest mass")
    check(facts["nq"] == 23 and facts["nv"] == 22 and facts["nu"] == 16, "sizes")
    check(facts["scene_timestep_s"] == 0.002, "scene timestep")

    control = manifest["control_contract"]
    check(control["default_base_height_m"] == 0.42, "default height")
    check(
        control["default_leg_position_rad"]
        == [0.0, 0.550, -1.125] * 4,
        "default stance",
    )
    check(control["control_rate_hz"] == 50.0, "control rate")
    check(control["actor_observation_dim"] == 53, "actor observation dimension")
    check(control["action_dim"] == 16, "action dimension")
    print("PASS manifest / 19 byte-identical files and control contract")


def test_scene():
    """核对原始场景的 include、2 ms 步长、积分器和地面参数。"""
    scene = ET.parse(MJCF / "scene.xml").getroot()
    check(scene.attrib["model"] == "wheelleg_scene", "scene model name")
    include = scene.find("include")
    check(include is not None and include.attrib["file"] == "wheelleg.xml", "include")
    option = scene.find("option")
    check(option is not None, "scene option")
    check(option.attrib["timestep"] == "0.002", "scene timestep")
    check(option.attrib["integrator"] == "implicitfast", "integrator")
    check(option.attrib["gravity"] == "0 0 -9.81", "gravity")
    floor = scene.find(".//geom[@name='floor']")
    check(floor is not None and floor.attrib["type"] == "plane", "floor")
    check(floor.attrib["friction"] == "0.8 0.05 0.01", "floor friction")
    print("PASS scene / include, 2 ms timestep, implicitfast and floor")


def test_robot_xml():
    """核对原始机器人模型的 link、惯性、关节、执行器及双向映射。"""
    robot = ET.parse(MJCF / "wheelleg.xml").getroot()
    check(robot.attrib["model"] == "wheelleg", "robot model name")
    compiler = robot.find("compiler")
    check(compiler.attrib["angle"] == "radian", "angle unit")
    check(compiler.attrib["meshdir"] == "meshes/", "mesh directory")

    body_names = {body.attrib["name"] for body in robot.findall(".//body")}
    check("base_link" in body_names and "imu_link" in body_names, "base/IMU bodies")
    expected_name = {"base_link", "imu_link"}
    for leg in ("fl", "fr", "rl", "rr"):
        for link in ("hip_abduction_Link", "hip_pitch_Link", "knee_Link", "wheel_Link"):
            expected_name.add(f"{leg}_{link}")
    check(body_names == expected_name, "unexpected body set")

    meshes = robot.findall("./asset/mesh")
    check(len(meshes) == 17, f"expected 17 meshes, got {len(meshes)}")
    for mesh in meshes:
        path = MJCF / "meshes" / mesh.attrib["file"]
        check(path.is_file(), f"missing mesh {path.name}")
        check(mesh.attrib["name"] + ".STL" == mesh.attrib["file"], "mesh naming")

    joints = robot.findall(".//joint")
    named = [joint for joint in joints if "name" in joint.attrib]
    check(len(joints) == 17 and len(named) == 16, "one free joint plus 16 hinges")
    free_joint = next(joint for joint in joints if "name" not in joint.attrib)
    check(free_joint.attrib["type"] == "free", "base free joint")

    expected_ranges = {
        "hip_abduction_joint": (-0.436, 0.611),
        "hip_pitch_joint": (-2.58, 2.58),
        "knee_joint": (-2.65, 2.65),
    }
    for joint in named:
        name = joint.attrib["name"]
        check(joint.attrib.get("type", "hinge") == "hinge", f"{name} type")
        check(joint.attrib["actuatorfrcrange"] == "-17 17", f"{name} limit")
        suffix = name.split("_", 1)[1]
        if suffix == "wheel_joint":
            check(joint.attrib["axis"] == "0 1 0", f"{name} axis")
            check("range" not in joint.attrib, f"{name} should have no hard range")
        else:
            check(suffix in expected_ranges, f"unexpected joint {name}")
            low, high = map(float, joint.attrib["range"].split())
            expected_low, expected_high = expected_ranges[suffix]
            if suffix == "hip_abduction_joint" and name.startswith(("fr", "rr")):
                expected_low, expected_high = -expected_high, -expected_low
            check(
                abs(low - expected_low) < 1e-12
                and abs(high - expected_high) < 1e-12,
                f"{name} range",
            )
            expected_axis = "1 0 0" if suffix == "hip_abduction_joint" else "0 1 0"
            check(joint.attrib["axis"] == expected_axis, f"{name} axis")
        # Left/right abduction limits are mirrored in the source model.
        if suffix == "hip_abduction_joint":
            if name.startswith(("fr", "rr")):
                check(
                    abs(float(joint.attrib["range"].split()[0]) + 0.611) < 1e-12,
                    f"{name} mirrored range",
                )

    mass = sum(float(inertial.attrib["mass"]) for inertial in robot.findall(".//inertial"))
    check(abs(mass - 18.0377) < 1e-9, f"inertial mass sum {mass}")

    base = robot.find("./worldbody/body[@name='base_link']")
    check(base is not None and base.attrib.get("name") == "base_link", "base body")
    check(base.find("inertial").attrib["mass"] == "6.5377", "base mass")
    check(base.find("inertial").attrib["fullinertia"].startswith("0.0402"), "base inertia")

    actuators = robot.findall("./actuator/general")
    check(len(actuators) == 16, f"expected 16 actuators, got {len(actuators)}")
    check({a.attrib["joint"] for a in actuators} == {j.attrib["name"] for j in named},
          "actuator/joint bijection")
    print("PASS robot MJCF / 16 hinges, 16 actuators, inertias and limits")


def test_12dof_derivation():
    """核对 12-DOF 模型只移除四个髋外展主动关节/执行器且保留全部几何质量。"""
    source = ET.parse(MJCF / "wheelleg.xml").getroot()
    derived_dir = ROOT / "hal" / "sim" / "wheelleg" / "mjcf_12dof"
    derived = ET.parse(derived_dir / "wheelleg_12dof.xml").getroot()
    scene = ET.parse(derived_dir / "scene.xml").getroot()
    check(scene.find("include").attrib["file"] == "wheelleg_12dof.xml", "12-DOF scene include")

    def joint_names(root):
        """从 MJCF 根节点取出全部有名称的关节名。

        参数：
            root: ElementTree 根节点。
        返回：
            按文档顺序排列的关节名列表。
        """
        return [joint.attrib["name"] for joint in root.findall(".//joint") if "name" in joint.attrib]

    abduction = {name for name in joint_names(source) if name.endswith("_hip_abduction_joint")}
    check(len(abduction) == 4, "原模型应有四个髋外展关节")
    check(set(joint_names(derived)) == set(joint_names(source)) - abduction, "12-DOF 铰链集合")
    check(len(joint_names(derived)) == 12, "12-DOF 主动铰链数量")
    actuators = [
        item.attrib["joint"] for item in derived.findall("./actuator/general")
    ]
    check(len(actuators) == 12 and not (set(actuators) & abduction), "12-DOF 执行器数量/集合")
    check(
        derived.find("compiler").attrib["meshdir"] == "../mjcf/meshes/",
        "12-DOF 复用原始网格目录",
    )
    old_bodies = {body.attrib["name"] for body in source.findall(".//body")}
    new_bodies = {body.attrib["name"] for body in derived.findall(".//body")}
    check(old_bodies == new_bodies, "12-DOF 保留所有机身和腿部 link")
    old_mass = sum(float(item.attrib["mass"]) for item in source.findall(".//inertial"))
    new_mass = sum(float(item.attrib["mass"]) for item in derived.findall(".//inertial"))
    check(abs(old_mass - new_mass) < 1e-12 and abs(new_mass - 18.0377) < 1e-9, "12-DOF 质量守恒")
    check(
        len(derived.findall("./asset/mesh")) == len(source.findall("./asset/mesh")) == 17,
        "12-DOF 复用 17 个原始网格",
    )
    for body in derived.findall(".//body"):
        name = body.attrib["name"]
        if name in {"base_link", "imu_link"}:
            continue
        for suffix in ("_hip_pitch_Link", "_knee_Link", "_wheel_Link"):
            if name.endswith(suffix):
                check(body.find("joint") is not None, f"{name} 仍为活动 link")
                break
        else:
            check(name.endswith("_hip_abduction_Link") and body.find("joint") is None,
                  f"{name} 应通过固定连接保留")
    print("PASS 12-DOF derivation / 12 actuators, fixed hip abduction, 17 links and mass preserved")


def main():
    """运行来源清单、场景、原始机器人与 12-DOF 派生结构检查。"""
    test_manifest()
    test_scene()
    test_robot_xml()
    test_12dof_derivation()
    print("PASS wheelleg model provenance and structure")


if __name__ == "__main__":
    main()
