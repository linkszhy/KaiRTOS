#include "kairtos/wheelleg_support_geometry.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "support_geometry.hpp"

namespace {

/// @brief 将C点数组转为C++固定容量点数组并检查有限性。
/// @param points C ABI输入点数组。
/// @param count 点数。
/// @param target 输出固定数组。
/// @return 全部有限返回true；含NaN/Inf返回false。
bool copy_points(
    const WheelLegSupportPoint2* points,
    std::uint32_t count,
    std::array<kairtos::wheelleg::SupportPoint2,
               kairtos::wheelleg::kMaxSupportPoints>& target
) noexcept {
    for (std::uint32_t index = 0U; index < count; ++index) {
        if (!std::isfinite(points[index].x) || !std::isfinite(points[index].y)) {
            return false;
        }
        target[index].x = points[index].x;
        target[index].y = points[index].y;
    }
    return true;
}

/// @brief 将C++凸包逐字段映射为C ABI结构。
/// @param source C++凸包。
/// @param target C ABI输出。
void from_cpp_polygon(
    const kairtos::wheelleg::SupportPolygon& source,
    WheelLegSupportPolygon& target
) noexcept {
    target = {};
    target.input_count = source.input_count;
    target.unique_count = source.unique_count;
    target.vertex_count = source.vertex_count;
    target.support_mask = source.support_mask;
    target.area_m2 = source.area_m2;
    target.valid = source.valid ? 1U : 0U;
    target.degenerate = source.degenerate ? 1U : 0U;
    for (std::uint32_t index = 0U;
         index < WHEEL_LEG_SUPPORT_GEOMETRY_MAX_POINTS; ++index) {
        target.vertices[index].x = source.vertices[index].x;
        target.vertices[index].y = source.vertices[index].y;
    }
}

/// @brief 将C ABI凸包映射回C++凸包供稳定裕度算法使用。
/// @param source C ABI输入凸包。
/// @return C++凸包副本。
kairtos::wheelleg::SupportPolygon to_cpp_polygon(
    const WheelLegSupportPolygon& source
) noexcept {
    kairtos::wheelleg::SupportPolygon target{};
    target.input_count = source.input_count;
    target.unique_count = source.unique_count;
    target.vertex_count = std::min<std::uint32_t>(
        source.vertex_count, static_cast<std::uint32_t>(
            kairtos::wheelleg::kMaxSupportPoints));
    target.support_mask = source.support_mask;
    target.area_m2 = source.area_m2;
    target.valid = source.valid == 1U;
    target.degenerate = source.degenerate != 0U;
    for (std::uint32_t index = 0U;
         index < WHEEL_LEG_SUPPORT_GEOMETRY_MAX_POINTS; ++index) {
        target.vertices[index].x = source.vertices[index].x;
        target.vertices[index].y = source.vertices[index].y;
    }
    return target;
}

}  // namespace

/// @return 支撑几何C ABI版本1。
uint32_t wheelleg_support_geometry_abi_version(void) {
    return WHEEL_LEG_SUPPORT_GEOMETRY_ABI_VERSION;
}

/// @brief 由世界XY支撑点构造凸包；原点/线段/共线返回显式退化状态。
/// @param points 输入点；count>0不能为NULL。
/// @param count 点数，0..16。
/// @param support_mask 有效轮位图。
/// @param polygon 输出凸包。
/// @return 0成功；1空指针/点数越界；2坐标非有限。
int wheelleg_support_geometry_compute_polygon(
    const WheelLegSupportPoint2* points,
    uint32_t count,
    uint32_t support_mask,
    WheelLegSupportPolygon* polygon
) {
    if (polygon == nullptr ||
        count > WHEEL_LEG_SUPPORT_GEOMETRY_MAX_POINTS ||
        (count > 0U && points == nullptr)) {
        if (polygon != nullptr) {
            *polygon = {};
            polygon->degenerate = 1U;
        }
        return WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_ARGUMENT;
    }
    std::array<kairtos::wheelleg::SupportPoint2,
               kairtos::wheelleg::kMaxSupportPoints> input{};
    if (count > 0U && !copy_points(points, count, input)) {
        *polygon = {};
        polygon->input_count = count;
        polygon->degenerate = 1U;
        return WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_VALUE;
    }
    const kairtos::wheelleg::SupportPolygon result =
        kairtos::wheelleg::compute_support_polygon(
            count > 0U ? input.data() : nullptr, count, support_mask);
    from_cpp_polygon(result, *polygon);
    return WHEEL_LEG_SUPPORT_GEOMETRY_OK;
}

/// @brief 计算CoM投影到CCW凸包各边直线的有符号最小距离。
/// @param polygon 支撑凸包。
/// @param com_projection_xy CoM世界XY投影。
/// @param state 输出状态；退化时valid=0、margin=NaN。
/// @return 0成功（含退化输出）；1空指针。
int wheelleg_support_geometry_compute_stability(
    const WheelLegSupportPolygon* polygon,
    const WheelLegSupportPoint2* com_projection_xy,
    WheelLegSupportState* state
) {
    if (state == nullptr) {
        return WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_ARGUMENT;
    }
    *state = {};
    state->stability_margin_m = std::numeric_limits<double>::quiet_NaN();
    if (polygon == nullptr || com_projection_xy == nullptr) {
        return WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_ARGUMENT;
    }
    const kairtos::wheelleg::SupportPolygon cpp_polygon = to_cpp_polygon(*polygon);
    const kairtos::wheelleg::SupportPoint2 com{
        com_projection_xy->x, com_projection_xy->y};
    const kairtos::wheelleg::SupportState result =
        kairtos::wheelleg::compute_static_stability_margin(cpp_polygon, com);
    state->stability_margin_m = result.stability_margin_m;
    state->support_area_m2 = result.support_area_m2;
    state->support_mask = result.support_mask;
    state->support_count = result.support_count;
    state->valid = result.valid ? 1U : 0U;
    return WHEEL_LEG_SUPPORT_GEOMETRY_OK;
}
