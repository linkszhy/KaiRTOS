#pragma once

// 12-DOF 轮腿的逐腿真实安装几何，逐项来自 mjcf_12dof/wheelleg_12dof.xml。
// 四条腿并不完全镜像对称，因此不能只保存一套“理想腿”后复制四次。

#include <array>
#include <cstddef>

namespace kairtos::wheelleg {

/// 三维向量，单位按字段语义为 m。
struct Vec3 {
    double x = 0.0;  ///< x 分量，单位 m。
    double y = 0.0;  ///< y 分量，单位 m。
    double z = 0.0;  ///< z 分量，单位 m。
};

/// wxyz 顺序的四元数，表示固定安装旋转。
struct Quaternion {
    double w = 1.0;  ///< 四元数实部。
    double x = 0.0;  ///< 四元数 x 分量。
    double y = 0.0;  ///< 四元数 y 分量。
    double z = 0.0;  ///< 四元数 z 分量。
};

/// 单条腿从基座到轮心的固定偏移与安装旋转；关节角由运动学函数另外传入。
struct LegGeometry {
    Vec3 base_to_abduction{};   ///< base_link 原点到固定髋外展 link 的偏移，单位 m。
    Vec3 abduction_to_hip{};    ///< 外展 link 到髋俯仰关节原点的偏移，单位 m。
    Vec3 hip_to_knee{};         ///< 髋俯仰原点到膝轴原点的固定偏移，单位 m。
    Vec3 knee_to_wheel{};       ///< 膝轴原点到轮轴原点的固定偏移，单位 m。
    Vec3 wheel_to_center{};     ///< 轮轴原点到轮碰撞圆柱几何中心的固定偏移，单位 m。
    Quaternion hip_rotation{};  ///< 固定连接到髋俯仰 link 的安装旋转（wxyz）。
    Quaternion knee_rotation{}; ///< 髋俯仰 link 到膝关节 link 的固定安装旋转（wxyz）。
};

/// 比较两个三维向量的三个分量是否完全相等。
/// @param left 左操作数。
/// @param right 右操作数。
/// @return x/y/z 都相等返回 true。
inline constexpr bool operator==(const Vec3& left, const Vec3& right) noexcept {
    return left.x == right.x && left.y == right.y && left.z == right.z;
}

/// 比较两个四元数的四个分量是否完全相等。
/// @param left 左操作数。
/// @param right 右操作数。
/// @return w/x/y/z 都相等返回 true。
inline constexpr bool operator==(const Quaternion& left, const Quaternion& right) noexcept {
    return left.w == right.w && left.x == right.x &&
        left.y == right.y && left.z == right.z;
}

/// 比较两组单腿几何参数是否逐项完全相等。
/// @param left 左操作数。
/// @param right 右操作数。
/// @return 五个偏移与两个固定旋转都相等返回 true。
inline constexpr bool operator==(const LegGeometry& left, const LegGeometry& right) noexcept {
    return left.base_to_abduction == right.base_to_abduction &&
        left.abduction_to_hip == right.abduction_to_hip &&
        left.hip_to_knee == right.hip_to_knee &&
        left.knee_to_wheel == right.knee_to_wheel &&
        left.wheel_to_center == right.wheel_to_center &&
        left.hip_rotation == right.hip_rotation &&
        left.knee_rotation == right.knee_rotation;
}

inline constexpr std::size_t kGeometryLegCount = 4;  ///< FL、FR、RL、RR 四条腿。

/// 四条腿的精确 CAD/MJCF 安装参数，顺序为 FL、FR、RL、RR；所有平移单位为 m。
/// 髋/膝主动旋转轴均为 +Y，正方向采用右手绕 +Y 旋转。
inline constexpr std::array<LegGeometry, kGeometryLegCount> kRobotLegGeometry = {{
    // FL：髋俯仰/膝安装有小角度固定旋转；后腿没有这两个 quat。
    {
        {0.32826, 0.066172, 0.053981},
        {0.06389, -0.027344, 0.00010727},
        {0.0, 0.1035, -0.25},
        {0.0, 0.014699, -0.20011},
        {0.0, 0.04074, 0.0},
        {0.999997, -0.0025023, 0.0, 0.0},
        {0.999997, 0.0025023, 0.0, 0.0},
    },
    // FR：与 FL 接近但 y 符号、髋/膝偏移和固定旋转不同。
    {
        {0.32826, -0.065853, 0.054034},
        {0.06389, 0.027311, -0.00036027},
        {-0.00075079, -0.1035, -0.25},
        {0.0, -0.018447, -0.1998},
        {0.0, -0.040735, 0.0},
        {0.999976, -0.00686995, 0.0, 0.0},
        {0.999976, 0.00686995, 0.0, 0.0},
    },
    // RL：后腿的固定安装四元数在 MJCF 中缺省，即单位四元数。
    {
        {-0.024743, 0.066141, 0.054034},
        {-0.06389, -0.027309, 0.00045509},
        {0.0, 0.099459, -0.25163},
        {0.0, 0.012475, -0.20027},
        {0.0, 0.040737, 0.0},
        {1.0, 0.0, 0.0, 0.0},
        {1.0, 0.0, 0.0, 0.0},
    },
    // RR：同样保留独立的 x/y/z 偏移，不能简单镜像 RL。
    {
        {-0.024743, -0.065884, 0.053981},
        {-0.06389, 0.027341, 0.00041625},
        {-0.00075079, -0.099408, -0.25165},
        {0.0, -0.012435, -0.20027},
        {0.0, -0.040737, 0.0},
        {1.0, 0.0, 0.0, 0.0},
        {1.0, 0.0, 0.0, 0.0},
    },
}};

}  // namespace kairtos::wheelleg
