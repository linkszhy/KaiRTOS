#include "support_geometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace kairtos::wheelleg {
namespace {

/// @brief 判断二维点坐标是否全部有限。
/// @param point 待检查点。
/// @return x/y有限返回true。
bool finite_point(const SupportPoint2& point) noexcept {
    return std::isfinite(point.x) && std::isfinite(point.y);
}

/// @brief 判断两点是否在1e-12m容差内视为同一点。
/// @param left 左点。
/// @param right 右点。
/// @return 两坐标差绝对值均不超过容差返回true。
bool near_duplicate(
    const SupportPoint2& left,
    const SupportPoint2& right
) noexcept {
    constexpr double tolerance = 1e-12;
    return std::abs(left.x - right.x) <= tolerance &&
        std::abs(left.y - right.y) <= tolerance;
}

/// @brief 计算三点二维叉积(o→a)×(o→b)，用于单调链方向与共线判断。
/// @param o 基准点。
/// @param a 第一向量终点。
/// @param b 第二向量终点。
/// @return 有符号叉积。
double cross(
    const SupportPoint2& o,
    const SupportPoint2& a,
    const SupportPoint2& b
) noexcept {
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

/// @brief 计算CCW多边形面积（鞋带公式绝对值的一半）。
/// @param vertices 顶点数组。
/// @param count 顶点数量。
/// @return 面积，单位m²。
double polygon_area(
    const std::array<SupportPoint2, kMaxSupportPoints>& vertices,
    std::uint32_t count
) noexcept {
    if (count < 3U) {
        return 0.0;
    }
    double twice_area = 0.0;
    for (std::uint32_t index = 0U; index < count; ++index) {
        const SupportPoint2& current = vertices[index];
        const SupportPoint2& next = vertices[(index + 1U) % count];
        twice_area += current.x * next.y - next.x * current.y;
    }
    return std::abs(twice_area) * 0.5;
}

}  // namespace

/// @brief 用二维单调链凸包处理四/三/二/一点、重复点与共线点。
/// @param points 输入水平坐标数组；count>0时不能为nullptr。
/// @param count 输入点数，0..kMaxSupportPoints；越界/非有限坐标返回无效退化结果。
/// @param support_mask 调用方给出的有效轮位图，原样保存在结果中。
/// @return CCW凸包/面积；少于3个非共线点或共线面积0时valid=false、degenerate=true。
SupportPolygon compute_support_polygon(
    const SupportPoint2* points,
    std::size_t count,
    std::uint32_t support_mask
) noexcept {
    SupportPolygon polygon{};
    polygon.support_mask = support_mask;
    polygon.valid = false;
    polygon.degenerate = true;
    if (count > kMaxSupportPoints || (count > 0U && points == nullptr)) {
        return polygon;
    }
    polygon.input_count = static_cast<std::uint32_t>(count);
    if (count == 0U) {
        return polygon;
    }
    std::array<SupportPoint2, kMaxSupportPoints> sorted{};
    for (std::size_t index = 0U; index < count; ++index) {
        if (!finite_point(points[index])) {
            polygon.input_count = static_cast<std::uint32_t>(count);
            return polygon;
        }
        sorted[index] = points[index];
    }
    std::sort(
        sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(count),
        [](const SupportPoint2& left, const SupportPoint2& right) noexcept {
            return left.x < right.x || (left.x == right.x && left.y < right.y);
        }
    );
    std::array<SupportPoint2, kMaxSupportPoints> unique{};
    std::uint32_t unique_count = 0U;
    for (std::size_t index = 0U; index < count; ++index) {
        if (unique_count == 0U ||
            !near_duplicate(unique[unique_count - 1U], sorted[index])) {
            unique[unique_count++] = sorted[index];
        }
    }
    polygon.unique_count = unique_count;
    if (unique_count == 1U) {
        polygon.vertex_count = 1U;
        polygon.vertices[0] = unique[0];
        return polygon;
    }
    if (unique_count == 2U) {
        polygon.vertex_count = 2U;
        polygon.vertices[0] = unique[0];
        polygon.vertices[1] = unique[1];
        return polygon;
    }
    std::array<SupportPoint2, 2U * kMaxSupportPoints> hull{};
    std::uint32_t hull_count = 0U;
    for (std::uint32_t index = 0U; index < unique_count; ++index) {
        while (hull_count >= 2U &&
               cross(hull[hull_count - 2U], hull[hull_count - 1U],
                     unique[index]) <= 1e-15) {
            --hull_count;
        }
        hull[hull_count++] = unique[index];
    }
    const std::uint32_t lower_size = hull_count + 1U;
    for (std::uint32_t index = unique_count - 1U; index > 0U; --index) {
        while (hull_count >= lower_size &&
               cross(hull[hull_count - 2U], hull[hull_count - 1U],
                     unique[index - 1U]) <= 1e-15) {
            --hull_count;
        }
        hull[hull_count++] = unique[index - 1U];
    }
    if (hull_count > 1U) {
        --hull_count;
    }
    if (hull_count > kMaxSupportPoints) {
        return polygon;
    }
    polygon.vertex_count = hull_count;
    for (std::uint32_t index = 0U; index < hull_count; ++index) {
        polygon.vertices[index] = hull[index];
    }
    const double area_m2 = polygon_area(polygon.vertices, hull_count);
    if (hull_count < 3U || !(area_m2 > 1e-15) || !std::isfinite(area_m2)) {
        polygon.area_m2 = 0.0;
        return polygon;
    }
    polygon.area_m2 = area_m2;
    polygon.valid = true;
    polygon.degenerate = false;
    return polygon;
}

/// @brief 计算CoM投影到CCW凸包各边直线的有符号最小距离（内正外负）。
/// @param polygon compute_support_polygon的凸包结果；退化/无效返回margin=NaN、valid=false。
/// @param com_projection 整机CoM水平XY投影，必须有限。
/// @return 含裕度、面积、mask、去重支撑点数和valid的状态。
SupportState compute_static_stability_margin(
    const SupportPolygon& polygon,
    const SupportPoint2& com_projection
) noexcept {
    SupportState state{};
    state.support_area_m2 = polygon.area_m2;
    state.support_mask = static_cast<std::uint8_t>(polygon.support_mask & 0xFFU);
    state.support_count = static_cast<std::uint8_t>(
        std::min<std::uint32_t>(polygon.unique_count, 255U)
    );
    state.valid = false;
    if (!polygon.valid || polygon.vertex_count < 3U ||
        !finite_point(com_projection)) {
        return state;
    }
    double minimum_distance = std::numeric_limits<double>::infinity();
    for (std::uint32_t index = 0U; index < polygon.vertex_count; ++index) {
        const SupportPoint2& start = polygon.vertices[index];
        const SupportPoint2& end = polygon.vertices[
            (index + 1U) % polygon.vertex_count
        ];
        const double dx = end.x - start.x;
        const double dy = end.y - start.y;
        const double length = std::hypot(dx, dy);
        if (!(length > 1e-15) || !std::isfinite(length)) {
            return state;
        }
        // CCW凸包内部在每条有向边左侧：cross(edge, p-start)>=0，内正外负。
        const double signed_distance = (
            dx * (com_projection.y - start.y) -
            dy * (com_projection.x - start.x)
        ) / length;
        minimum_distance = std::min(minimum_distance, signed_distance);
    }
    if (!std::isfinite(minimum_distance)) {
        return state;
    }
    state.stability_margin_m = minimum_distance;
    state.valid = true;
    return state;
}

}  // namespace kairtos::wheelleg
