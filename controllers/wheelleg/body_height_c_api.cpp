#include "kairtos/wheelleg_body_height.h"

#include "controllers/wheelleg/body_height.hpp"
#include "controllers/wheelleg/state_estimator.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <new>

struct WheelLegBodyHeightController {
    kairtos::wheelleg::WheelLegStateEstimator estimator{};
    kairtos::wheelleg::BodyHeightController impl{};
};

namespace {

using kairtos::wheelleg::BodyHeightCommand;
using kairtos::wheelleg::BodyHeightConfig;
using kairtos::wheelleg::BodyHeightController;
using kairtos::wheelleg::BodyHeightOutput;
using kairtos::wheelleg::BodyHeightStatus;
using kairtos::wheelleg::JointReference;
using kairtos::wheelleg::JointTrackingDiagnostics;
using kairtos::wheelleg::JointTrackingStatus;
using kairtos::wheelleg::RobotAction;
using kairtos::wheelleg::RobotConfig;
using kairtos::wheelleg::RobotObservation;
using kairtos::wheelleg::RobotState;
using kairtos::wheelleg::kJointCount12;

bool finite(double value) noexcept {
    return std::isfinite(value) != 0;
}

BodyHeightConfig to_cpp_config(
    const WheelLegBodyHeightConfig& source
) noexcept {
    BodyHeightConfig target{};
    target.max_up_offset_m = source.max_up_offset_m;
    target.max_down_offset_m = source.max_down_offset_m;
    target.max_vertical_speed_mps = source.max_vertical_speed_mps;
    target.max_vertical_acceleration_mps2 =
        source.max_vertical_acceleration_mps2;
    target.control_period_s = source.control_period_s;
    target.max_fk_error_m = source.max_fk_error_m;
    return target;
}

WheelLegBodyHeightConfig from_cpp_config(const BodyHeightConfig& source) noexcept {
    WheelLegBodyHeightConfig target{};
    target.max_up_offset_m = source.max_up_offset_m;
    target.max_down_offset_m = source.max_down_offset_m;
    target.max_vertical_speed_mps = source.max_vertical_speed_mps;
    target.max_vertical_acceleration_mps2 =
        source.max_vertical_acceleration_mps2;
    target.control_period_s = source.control_period_s;
    target.max_fk_error_m = source.max_fk_error_m;
    return target;
}

RobotObservation to_cpp_observation(
    const WheelLegControllerObservation& source
) noexcept {
    RobotObservation target{};
    target.sequence = source.sequence;
    target.joint_count = source.joint_count;
    target.valid = source.valid != 0U;
    target.sample_time_s = source.sample_time_s;
    for (std::size_t i = 0; i < 3; ++i) {
        target.base_position_m[i] = source.base_position_m[i];
        target.base_linear_velocity_world_mps[i] =
            source.base_linear_velocity_world_mps[i];
        target.base_angular_velocity_rad_s[i] =
            source.base_angular_velocity_rad_s[i];
    }
    for (std::size_t i = 0; i < 4; ++i) {
        target.base_quaternion_wxyz[i] = source.base_quaternion_wxyz[i];
    }
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.joint_positions_rad[i] = source.joint_positions_rad[i];
        target.joint_velocities_rad_s[i] = source.joint_velocities_rad_s[i];
        target.joint_torques_nm[i] = source.joint_torques_nm[i];
    }
    target.wheel_contact_mask = source.wheel_contact_mask;
    target.motor_saturated_mask = source.motor_saturated_mask;
    return target;
}

/// 原始观测经共享估计器转为 RobotState；失效/非法整数/非有限时间不抛异常，
/// 而是返回 valid=false 的状态，交由唯一的 JointTrackingController 走保持保护。
RobotState estimate_state(
    WheelLegBodyHeightController& controller,
    const WheelLegControllerObservation& observation,
    double now_s,
    const RobotConfig& robot
) noexcept {
    RobotState state{};
    if (observation.valid > 1U || observation.joint_count != kJointCount12) {
        state.sequence = observation.sequence;
        state.joint_count = observation.joint_count;
        state.valid = false;
        return state;
    }
    if (!controller.estimator.estimate(
            to_cpp_observation(observation), robot, now_s, state)) {
        state = RobotState{};
        state.sequence = observation.sequence;
        state.joint_count = observation.joint_count;
        state.sample_time_s = finite(observation.sample_time_s)
            ? observation.sample_time_s : 0.0;
        state.valid = false;
    }
    return state;
}

void from_cpp_action(
    const RobotAction& source,
    WheelLegControllerAction& target
) noexcept {
    target = WheelLegControllerAction{};
    target.command_sequence = source.command_sequence;
    target.joint_count = source.joint_count;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.position_rad[i] = source.position_rad[i];
        target.velocity_rad_s[i] = source.velocity_rad_s[i];
        target.torque_nm[i] = source.torque_nm[i];
    }
}

void from_cpp_diagnostics(
    const JointTrackingDiagnostics& source,
    WheelLegJointTrackingDiagnostics& target
) noexcept {
    target = WheelLegJointTrackingDiagnostics{};
    target.update_count = source.update_count;
    target.last_status = static_cast<int32_t>(source.last_status);
    target.consecutive_tracking_error_cycles =
        source.consecutive_tracking_error_cycles;
    target.tracking_error_latched = source.tracking_error_latched ? 1U : 0U;
    target.emergency_stop_latched = source.emergency_stop_latched ? 1U : 0U;
    target.max_position_error_rad = source.max_position_error_rad;
    target.max_velocity_error_rad_s = source.max_velocity_error_rad_s;
    target.max_reference_velocity_rad_s = source.max_reference_velocity_rad_s;
    target.max_wheel_velocity_rad_s = source.max_wheel_velocity_rad_s;
    target.max_command_rate_rad_s = source.max_command_rate_rad_s;
    target.max_command_step_rad = source.max_command_step_rad;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.position_error_rad[i] = source.position_error_rad[i];
        target.velocity_error_rad_s[i] = source.velocity_error_rad_s[i];
    }
    target.action_written = source.action_written ? 1U : 0U;
    target.reference_loss_latched = source.reference_loss_latched ? 1U : 0U;
    target.consecutive_reference_loss_cycles =
        source.consecutive_reference_loss_cycles;
    target.hold_target_latched = source.hold_target_latched ? 1U : 0U;
    target.observation_loss_latched = source.observation_loss_latched ? 1U : 0U;
    target.consecutive_observation_loss_cycles =
        source.consecutive_observation_loss_cycles;
}

void fill_output(
    const BodyHeightOutput& source,
    const BodyHeightController& controller,
    WheelLegBodyHeightOutput& target
) noexcept {
    target = WheelLegBodyHeightOutput{};
    target.status = static_cast<int32_t>(source.status);
    target.active = source.active ? 1U : 0U;
    target.finished = source.finished ? 1U : 0U;
    target.segment_faulted = source.segment_faulted ? 1U : 0U;
    target.action_written = source.action_written ? 1U : 0U;
    target.accepted_sequence = source.accepted_sequence;
    target.failed_leg_mask = source.failed_leg_mask;
    target.ik_status = static_cast<int32_t>(source.ik_status);
    for (std::size_t leg = 0; leg < 4; ++leg) {
        target.ik_leg_status[leg] = source.ik_leg_status[leg];
        target.ik_iterations[leg] = source.ik_iterations[leg];
        target.leg_fk_error_m[leg] = source.leg_fk_error_m[leg];
        target.leg_y_offset_m[leg] = source.leg_y_offset_m[leg];
        const auto& initial = controller.initial_wheels()[leg];
        target.initial_wheel_body_m[leg][0] = initial.x;
        target.initial_wheel_body_m[leg][1] = initial.y;
        target.initial_wheel_body_m[leg][2] = initial.z;
        const auto& desired = source.target_wheel_body_m[leg];
        target.target_wheel_body_m[leg][0] = desired.x;
        target.target_wheel_body_m[leg][1] = desired.y;
        target.target_wheel_body_m[leg][2] = desired.z;
        const auto& achieved = source.achieved_wheel_body_m[leg];
        target.achieved_wheel_body_m[leg][0] = achieved.x;
        target.achieved_wheel_body_m[leg][1] = achieved.y;
        target.achieved_wheel_body_m[leg][2] = achieved.z;
    }
    target.desired_height_offset_m = source.desired_height_offset_m;
    target.desired_vertical_speed_mps = source.desired_vertical_speed_mps;
    target.desired_vertical_acceleration_mps2 =
        source.desired_vertical_acceleration_mps2;
    target.max_fk_error_m = source.max_fk_error_m;
    target.max_y_offset_m = source.max_y_offset_m;
    for (std::size_t i = 0; i < 8; ++i) {
        target.target_joint_rad[i] = source.target_joint_rad[i];
        target.target_joint_velocity_rad_s[i] =
            source.target_joint_velocity_rad_s[i];
    }
    target.reference_valid = source.reference.valid ? 1U : 0U;
    target.reference_joint_count = source.reference.joint_count;
    for (std::size_t i = 0; i < kairtos::wheelleg::kMaxJointCount; ++i) {
        target.reference_position_rad[i] = source.reference.position_rad[i];
        target.reference_velocity_rad_s[i] = source.reference.velocity_rad_s[i];
    }
    target.tracking_status = static_cast<int32_t>(source.tracking_status);
    if (source.action_written) {
        from_cpp_action(source.action, target.action);
    }
    from_cpp_diagnostics(source.tracking, target.tracking);
    target.planned_elapsed_s = source.planned_elapsed_s;
}

}  // namespace

extern "C" {

uint32_t wheelleg_body_height_abi_version(void) {
    return WHEEL_LEG_BODY_HEIGHT_ABI_VERSION;
}

int wheelleg_body_height_default_config(WheelLegBodyHeightConfig* config) {
    if (config == nullptr) {
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    *config = from_cpp_config(BodyHeightConfig{});
    return WHEEL_LEG_BODY_HEIGHT_OK;
}

int wheelleg_body_height_create(WheelLegBodyHeightController** out) {
    if (out == nullptr) {
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    *out = nullptr;
    *out = new (std::nothrow) WheelLegBodyHeightController{};
    return *out == nullptr ? WHEEL_LEG_BODY_HEIGHT_NUMERIC_ERROR
                           : WHEEL_LEG_BODY_HEIGHT_OK;
}

void wheelleg_body_height_destroy(WheelLegBodyHeightController* controller) {
    delete controller;
}

int wheelleg_body_height_reset(WheelLegBodyHeightController* controller) {
    if (controller == nullptr) {
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    controller->impl.reset();
    return WHEEL_LEG_BODY_HEIGHT_OK;
}

int wheelleg_body_height_reset_for_recovery(
    WheelLegBodyHeightController* controller
) {
    if (controller == nullptr) {
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    controller->impl.reset_for_recovery();
    return WHEEL_LEG_BODY_HEIGHT_OK;
}

int wheelleg_body_height_request_emergency_stop(
    WheelLegBodyHeightController* controller
) {
    if (controller == nullptr) {
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    controller->impl.request_emergency_stop();
    return WHEEL_LEG_BODY_HEIGHT_OK;
}

int wheelleg_body_height_initialize(
    WheelLegBodyHeightController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegBodyHeightConfig* config,
    double measured_height_m
) {
    if (controller == nullptr || observation == nullptr || config == nullptr) {
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state{};
    if (observation->valid == 1U && observation->joint_count == kJointCount12) {
        if (!controller->estimator.estimate(
                to_cpp_observation(*observation), robot, now_s, state)) {
            state = RobotState{};
            state.sequence = observation->sequence;
            state.joint_count = observation->joint_count;
            state.valid = false;
        }
    } else {
        state.sequence = observation->sequence;
        state.joint_count = observation->joint_count;
        state.valid = false;
    }
    return static_cast<int>(controller->impl.initialize(
        state, robot, now_s, to_cpp_config(*config), measured_height_m));
}

int wheelleg_body_height_start(
    WheelLegBodyHeightController* controller,
    const WheelLegBodyHeightCommand* command,
    double now_s,
    const WheelLegBodyHeightConfig* config
) {
    if (controller == nullptr || command == nullptr || config == nullptr) {
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    BodyHeightCommand cpp{};
    cpp.sequence = command->sequence;
    cpp.height_offset_m = command->height_offset_m;
    cpp.duration_s = command->duration_s;
    return static_cast<int>(controller->impl.start(
        cpp, now_s, to_cpp_config(*config)));
}

int wheelleg_body_height_update(
    WheelLegBodyHeightController* controller,
    const WheelLegControllerObservation* observation,
    double now_s,
    const WheelLegBodyHeightConfig* config,
    WheelLegBodyHeightOutput* output
) {
    if (controller == nullptr || observation == nullptr ||
        config == nullptr || output == nullptr) {
        if (output != nullptr) {
            *output = WheelLegBodyHeightOutput{};
            output->status = WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
        }
        return WHEEL_LEG_BODY_HEIGHT_INVALID_ARGUMENT;
    }
    const RobotConfig robot = kairtos::wheelleg::make_wheelleg_12dof_config();
    RobotState state = estimate_state(*controller, *observation, now_s, robot);
    BodyHeightOutput cpp_output{};
    static const kairtos::wheelleg::JointTrackingConfig tracking{};
    const BodyHeightStatus status = controller->impl.update(
        state, robot, now_s, to_cpp_config(*config), tracking, cpp_output);
    fill_output(cpp_output, controller->impl, *output);
    return static_cast<int>(status);
}

const char* wheelleg_body_height_status_name(int status) {
    return kairtos::wheelleg::body_height_status_name(
        static_cast<BodyHeightStatus>(status));
}

}  // extern "C"
