#include "kairtos/wheelleg_kinematics.h"

#include "controllers/wheelleg/kinematics.hpp"
#include "controllers/wheelleg/robot_config.hpp"
#include "controllers/wheelleg/robot_topology.hpp"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>
#include <utility>

namespace {

using kairtos::wheelleg::KinematicsResult;
using kairtos::wheelleg::LegGeometry;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotState;
using kairtos::wheelleg::WheelPosition;

int failures = 0;
bool count_allocations = false;
std::size_t allocation_count = 0;

/// @brief 记录断言失败，便于一次看完所有回归项。
/// @param condition 期望为真的条件。
/// @param message 失败时输出的说明。
void check(bool condition, const char* message) {
    if (!condition) {
        std::fprintf(stderr, "FAIL: %s\n", message);
        ++failures;
    }
}

/// @brief 比较两个浮点数是否在容差内相等。
/// @param actual 实际值。
/// @param expected 期望值。
/// @param tolerance 绝对误差容差，默认 1e-12。
/// @return 误差不超过容差返回 true。
bool close(double actual, double expected, double tolerance = 1e-12) {
    return std::abs(actual - expected) <= tolerance;
}

/// @brief 构造 12-DOF 默认站姿状态，前 8 个关节来自 RobotConfig，四个轮角为 0。
/// @param config 12-DOF 配置。
/// @return valid=true 的完整 RobotState。
RobotState make_default_state(const RobotConfig& config) {
    RobotState state{};
    state.valid = true;
    state.joint_count = static_cast<std::uint32_t>(config.joint_count);
    for (std::size_t i = 0; i < config.joint_count; ++i) {
        state.joint_positions_rad[i] = config.default_joint_positions_rad[i];
    }
    return state;
}

/// @brief 构造用于比较新旧实现的哨兵结果，确认失败函数不改输出。
/// @return 所有轮心字段为非零标记值的结果。
KinematicsResult sentinel_result() {
    KinematicsResult result{};
    for (std::size_t leg = 0; leg < 4; ++leg) {
        result.wheel_positions[leg] = {123.0, 456.0, 789.0};
    }
    return result;
}

/// @brief 判断两个结果八个/十二个坐标字段是否完全相同。
/// @param left 实际结果。
/// @param right 预期哨兵结果。
/// @return xyz 均精确相等返回 true。
bool same_result(const KinematicsResult& left, const KinematicsResult& right) {
    for (std::size_t leg = 0; leg < 4; ++leg) {
        if (left.wheel_positions[leg].x != right.wheel_positions[leg].x ||
            left.wheel_positions[leg].y != right.wheel_positions[leg].y ||
            left.wheel_positions[leg].z != right.wheel_positions[leg].z) {
            return false;
        }
    }
    return true;
}

/// @brief 比较 C ABI 整机结果的四个轮心坐标是否与哨兵完全一致。
/// @param left C ABI 实际输出结果。
/// @param right C ABI 预期未修改结果。
/// @return 四个轮心的 xyz 都精确相等返回 true。
bool same_c_result(
    const WheelLegKinematicsResult& left,
    const WheelLegKinematicsResult& right
) {
    for (std::size_t leg = 0; leg < 4; ++leg) {
        if (left.wheel_positions[leg].x != right.wheel_positions[leg].x ||
            left.wheel_positions[leg].y != right.wheel_positions[leg].y ||
            left.wheel_positions[leg].z != right.wheel_positions[leg].z) {
            return false;
        }
    }
    return true;
}

/// @brief 验证四条腿的非对称几何都被保存在 RobotConfig 中。
void test_geometry_contract() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    check(config.leg_geometry == kairtos::wheelleg::kRobotLegGeometry,
          "RobotConfig must own the exact per-leg geometry");
    check(config.leg_geometry[0].wheel_to_center.y == 0.04074,
          "FL wheel center offset");
    check(config.leg_geometry[1].wheel_to_center.y == -0.040735,
          "FR wheel center offset is not a mirror-rounded copy");
    check(config.leg_geometry[2].hip_rotation.w == 1.0,
          "rear hip mount quaternion is identity");
    const RobotConfig reference16 = kairtos::wheelleg::make_wheelleg_16dof_config();
    check(reference16.leg_geometry == config.leg_geometry,
          "16-DOF reference keeps same physical geometry for future comparison");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(kairtos::wheelleg::valid_leg_geometry(config.leg_geometry[leg]),
              "default leg geometry must be valid");
    }
}

/// @brief 用理想对称平面二连杆验证解析公式与标准 +Y 旋转方向。
void test_planar_two_link_equation() {
    LegGeometry geometry{};
    geometry.hip_to_knee = {0.0, 0.0, -0.25};
    geometry.knee_to_wheel = {0.0, 0.0, -0.20};
    const double theta1 = 0.3;
    const double theta2 = -0.4;
    WheelPosition position{123.0, 456.0, 789.0};
    check(kairtos::wheelleg::forward_leg_kinematics(
              geometry, theta1, theta2, position),
          "ideal two-link geometry should solve");
    const double expected_x =
        -0.25 * std::sin(theta1) - 0.20 * std::sin(theta1 + theta2);
    const double expected_z =
        -0.25 * std::cos(theta1) - 0.20 * std::cos(theta1 + theta2);
    check(close(position.x, expected_x), "planar x = -L1 sin(q1) - L2 sin(q1+q2)");
    check(close(position.y, 0.0), "planar y stays zero");
    check(close(position.z, expected_z), "planar z = -L1 cos(q1) - L2 cos(q1+q2)");
}

/// @brief 验证默认站姿四轮坐标与题目给出的 MuJoCo 参考值一致。
void test_default_stance_reference() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_default_state(config);
    KinematicsResult result{};
    check(kairtos::wheelleg::forward_kinematics(state, config, result),
          "default stance must solve");
    const double expected[4][3] = {
        {0.370451, 0.196290, -0.327529},
        {0.369076, -0.205256, -0.325167},
        {-0.111243, 0.191503, -0.328097},
        {-0.111894, -0.191123, -0.327813},
    };
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(close(result.wheel_positions[leg].x, expected[leg][0], 1e-6),
              "default stance x (m)");
        check(close(result.wheel_positions[leg].y, expected[leg][1], 1e-6),
              "default stance y (m)");
        check(close(result.wheel_positions[leg].z, expected[leg][2], 1e-6),
              "default stance z (m)");
    }
}

/// @brief 验证 NaN、过期状态、错位关节拓扑、非法几何和 16-DOF 全部被拒绝且不写输出。
void test_invalid_inputs() {
    RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = make_default_state(config);
    KinematicsResult guarded = sentinel_result();
    const KinematicsResult sentinel = guarded;

    KinematicsResult valid_result{};
    check(kairtos::wheelleg::forward_kinematics(state, config, valid_result),
          "valid 12-DOF state should not be rejected");
    state.valid = false;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "invalid state must be rejected");
    check(same_result(guarded, sentinel), "invalid state keeps result unchanged");

    state = make_default_state(config);
    state.joint_count = 11;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "joint_count mismatch rejected");
    state = make_default_state(config);
    state.joint_positions_rad[7] = std::numeric_limits<double>::quiet_NaN();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "NaN hip/knee angle rejected");
    state = make_default_state(config);
    state.joint_positions_rad[10] = std::numeric_limits<double>::infinity();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "Inf in state positions rejected");
    check(same_result(guarded, sentinel), "failed state keeps result unchanged");

    // 每个异常用例都从干净默认状态开始，避免前一例残留的 Inf 掩盖后续拓扑检查失效。
    RobotConfig bad_config = config;
    state = make_default_state(config);
    bad_config.hip_abduction_actuated = true;
    check(!kairtos::wheelleg::forward_kinematics(state, bad_config, guarded),
          "hip abduction active topology rejected");

    RobotConfig state16_config = kairtos::wheelleg::make_wheelleg_16dof_config();
    RobotState state16{};
    state16.valid = true;
    state16.joint_count = 16;
    for (std::size_t i = 0; i < 16; ++i) {
        state16.joint_positions_rad[i] = state16_config.default_joint_positions_rad[i];
    }
    check(kairtos::wheelleg::valid_robot_topology(state16_config),
          "real 16-DOF reference topology itself is internally valid");
    check(!kairtos::wheelleg::forward_kinematics(state16, state16_config, guarded),
          "16-DOF topology must be rejected by kinematics");
    check(same_result(guarded, sentinel), "rejected topology keeps result unchanged");

    // 交换整组 FL/FR 关节后角色仍为“髋/膝”，必须靠 id、leg、name 和顺序共同拒绝。
    RobotConfig swapped = config;
    std::swap(swapped.joints[0], swapped.joints[2]);
    std::swap(swapped.joints[1], swapped.joints[3]);
    check(!kairtos::wheelleg::valid_robot_topology(swapped),
          "swapping FL and FR joint configs must fail topology validation");
    check(!kairtos::wheelleg::forward_kinematics(
              make_default_state(config), swapped, guarded),
          "swapped FL/FR topology must be rejected by forward kinematics");
    check(same_result(guarded, sentinel), "swapped topology keeps result unchanged");

    RobotConfig bad_id = config;
    bad_id.joints[0].id = 2;
    check(!kairtos::wheelleg::valid_robot_topology(bad_id), "joint id mismatch rejected");
    RobotConfig bad_leg = config;
    bad_leg.joints[0].leg = kairtos::wheelleg::LegId::front_right;
    check(!kairtos::wheelleg::valid_robot_topology(bad_leg), "joint leg mismatch rejected");
    RobotConfig bad_role = config;
    bad_role.joints[0].role = kairtos::wheelleg::JointRole::knee;
    check(!kairtos::wheelleg::valid_robot_topology(bad_role), "joint role mismatch rejected");
    RobotConfig bad_name = config;
    bad_name.joints[3].name = "fl_knee_joint";
    check(!kairtos::wheelleg::valid_robot_topology(bad_name), "joint name mismatch rejected");

    // 整机入口按配置 observation_timeout_s 检查 age_s；单腿离线函数不受时效限制。
    state = make_default_state(config);
    state.age_s = 0.1;
    KinematicsResult at_limit{};
    check(kairtos::wheelleg::forward_kinematics(state, config, at_limit),
          "age equal to 100 ms timeout must still be accepted");
    state.age_s = 0.100001;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "age beyond 100 ms timeout must be rejected");
    state.age_s = 1.0;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "one-second-old state must be rejected");
    check(same_result(guarded, sentinel), "stale state keeps result unchanged");
    state = make_default_state(config);
    state.age_s = std::numeric_limits<double>::quiet_NaN();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "NaN age rejected");
    state = make_default_state(config);
    state.age_s = -0.001;
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "negative age rejected");
    state = make_default_state(config);
    state.sample_time_s = std::numeric_limits<double>::infinity();
    check(!kairtos::wheelleg::forward_kinematics(state, config, guarded),
          "non-finite sample time rejected");
    RobotConfig bad_timeout = config;
    bad_timeout.observation_timeout_s = 0.0;
    check(!kairtos::wheelleg::forward_kinematics(
              make_default_state(bad_timeout), bad_timeout, guarded),
          "non-positive observation timeout rejected");

    // 单腿入口不接收 RobotState，仍可用于离线历史角度计算。
    WheelPosition offline_position{};
    check(kairtos::wheelleg::forward_leg_kinematics(
              config.leg_geometry[0], 0.55, -1.125, offline_position),
          "single-leg function remains usable offline without RobotState age");

    LegGeometry bad_geometry = config.leg_geometry[0];
    bad_geometry.hip_rotation = {0.0, 0.0, 0.0, 0.0};
    check(!kairtos::wheelleg::valid_leg_geometry(bad_geometry),
          "zero quaternion geometry rejected");
    WheelPosition position{123.0, 456.0, 789.0};
    check(!kairtos::wheelleg::forward_leg_kinematics(
              bad_geometry, 0.2, -0.4, position),
          "invalid geometry rejected");
    check(position.x == 123.0 && position.y == 456.0 && position.z == 789.0,
          "invalid geometry keeps single-leg output unchanged");
    check(!kairtos::wheelleg::forward_leg_kinematics(
              config.leg_geometry[0],
              std::numeric_limits<double>::quiet_NaN(), 0.0, position),
          "NaN angle rejected");
}

/// @brief 验证 C ABI 的默认几何、单腿/整机调用、空指针与错误保护。
void test_c_abi() {
    check(wheelleg_kinematics_abi_version() == 2U, "kinematics C ABI version");
    WheelLegKinematicsConfig c_config{};
    check(wheelleg_kinematics_default_config(&c_config) == 0, "C ABI default config");
    check(wheelleg_kinematics_default_config(nullptr) != 0, "C ABI null config");
    check(c_config.joint_count == 12 && c_config.hip_abduction_actuated == 0,
          "C ABI default topology");
    check(close(c_config.observation_timeout_s, 0.10),
          "C ABI default observation timeout");
    check(close(c_config.legs[0].wheel_to_center.y, 0.04074), "C ABI FL geometry");

    WheelLegKinematicsState c_state{};
    c_state.joint_count = 12;
    c_state.valid = 1;
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    for (std::size_t i = 0; i < 12; ++i) {
        c_state.joint_positions_rad[i] = robot.default_joint_positions_rad[i];
    }
    WheelLegKinematicsResult c_result{};
    check(wheelleg_kinematics_forward(&c_config, &c_state, &c_result) == 0,
          "C ABI forward kinematics");
    KinematicsResult cpp_result{};
    const RobotState state = make_default_state(robot);
    check(kairtos::wheelleg::forward_kinematics(state, robot, cpp_result),
          "C++ default stance result");
    for (std::size_t leg = 0; leg < 4; ++leg) {
        check(close(c_result.wheel_positions[leg].x, cpp_result.wheel_positions[leg].x),
              "C ABI x equals C++");
        check(close(c_result.wheel_positions[leg].y, cpp_result.wheel_positions[leg].y),
              "C ABI y equals C++");
        check(close(c_result.wheel_positions[leg].z, cpp_result.wheel_positions[leg].z),
              "C ABI z equals C++");
    }
    WheelLegKinematicsWheelPosition single{};
    check(wheelleg_kinematics_forward_leg(
              &c_config.legs[0], 0.550, -1.125, &single) == 0,
          "C ABI single-leg forward kinematics");
    check(close(single.x, cpp_result.wheel_positions[0].x), "C ABI FL equals integral FK");
    check(wheelleg_kinematics_forward(nullptr, &c_state, &c_result) != 0,
          "C ABI null config rejected");
    check(wheelleg_kinematics_forward_leg(nullptr, 0.0, 0.0, &single) != 0,
          "C ABI null leg rejected");

    WheelLegKinematicsResult guarded{};
    guarded.wheel_positions[0] = {11.0, 22.0, 33.0};
    const WheelLegKinematicsResult sentinel = guarded;
    WheelLegKinematicsState bad_state = c_state;
    bad_state.valid = 0;
    check(wheelleg_kinematics_forward(&c_config, &bad_state, &guarded) != 0,
          "C ABI invalid state rejected");
    check(guarded.wheel_positions[0].x == sentinel.wheel_positions[0].x,
          "C ABI failure keeps result unchanged");
    WheelLegKinematicsState age_state = c_state;
    age_state.age_s = 0.10;
    WheelLegKinematicsResult age_result{};
    check(wheelleg_kinematics_forward(&c_config, &age_state, &age_result) == 0,
          "C ABI accepts age equal to timeout");
    const WheelLegKinematicsResult age_sentinel = guarded;
    age_state.age_s = 0.100001;
    check(wheelleg_kinematics_forward(&c_config, &age_state, &guarded) != 0,
          "C ABI rejects age beyond timeout");
    age_state.age_s = 1.0;
    check(wheelleg_kinematics_forward(&c_config, &age_state, &guarded) != 0,
          "C ABI rejects one-second-old state");
    age_state.age_s = std::numeric_limits<double>::quiet_NaN();
    check(wheelleg_kinematics_forward(&c_config, &age_state, &guarded) != 0,
          "C ABI rejects NaN age");
    check(same_c_result(guarded, age_sentinel), "C ABI stale failure keeps result unchanged");
}

/// @brief 统计实时正运动学调用期间的全局 new 次数，确认栈上计算无堆分配。
void test_zero_allocation() {
    const RobotConfig config = kairtos::wheelleg::make_wheelleg_12dof_config();
    const RobotState state = make_default_state(config);
    KinematicsResult result{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 10000; ++i) {
        const bool solved = kairtos::wheelleg::forward_kinematics(state, config, result);
        (void)solved;
    }
    count_allocations = false;
    check(allocation_count == 0, "forward_kinematics allocated heap memory");

    WheelLegKinematicsConfig c_config{};
    wheelleg_kinematics_default_config(&c_config);
    WheelLegKinematicsState c_state{};
    c_state.joint_count = 12;
    c_state.valid = 1;
    for (std::size_t i = 0; i < 12; ++i) {
        c_state.joint_positions_rad[i] = config.default_joint_positions_rad[i];
    }
    WheelLegKinematicsResult c_result{};
    allocation_count = 0;
    count_allocations = true;
    for (int i = 0; i < 1000; ++i) {
        wheelleg_kinematics_forward(&c_config, &c_state, &c_result);
    }
    count_allocations = false;
    check(allocation_count == 0, "C ABI forward kinematics allocated heap memory");
}

}  // namespace

/// @brief 分配内存时按测试开关计数，用于检测正运动学实时路径的堆分配。
/// @param size 请求分配的字节数。
/// @return 分配成功的内存指针；失败时抛出 std::bad_alloc。
void* operator new(std::size_t size) {
    if (count_allocations) {
        ++allocation_count;
    }
    void* pointer = std::malloc(size == 0 ? 1 : size);
    if (pointer == nullptr) {
        throw std::bad_alloc();
    }
    return pointer;
}

/// @brief 对应全局 operator new 的释放函数。
/// @param pointer 待释放指针，允许为 nullptr。
void operator delete(void* pointer) noexcept {
    std::free(pointer);
}

/// @brief 对应带大小的全局 operator delete。
/// @param pointer 待释放指针，允许为 nullptr。
/// @param ignored_size 分配大小，本实现不使用。
void operator delete(void* pointer, std::size_t ignored_size) noexcept {
    (void)ignored_size;
    std::free(pointer);
}

/// @brief 运行全部正运动学原生测试并返回退出码。
/// @return 全部通过返回 0，否则返回 1。
int main() {
    test_geometry_contract();
    test_planar_two_link_equation();
    test_default_stance_reference();
    test_invalid_inputs();
    test_c_abi();
    test_zero_allocation();
    if (failures != 0) {
        std::fprintf(stderr, "FAIL: %d wheelleg kinematics assertion(s)\n", failures);
        return 1;
    }
    std::printf(
        "PASS wheelleg kinematics / 12-DOF geometry, planar equation, default stance, "
        "invalid inputs, C ABI, zero allocation\n"
    );
    return 0;
}
