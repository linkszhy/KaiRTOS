#include "kairtos/wheelleg_support_geometry.h"
#include "controllers/wheelleg/support_geometry.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {

int failures = 0;

/// @brief 记录一个C++支撑几何断言并打印失败位置。
/// @param condition 断言条件。
/// @param message 失败说明。
/// @param line 断言所在行。
void expect(bool condition, const char* message, int line) {
    if (!condition) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, message);
        ++failures;
    }
}

#define EXPECT(condition, message) expect((condition), (message), __LINE__)

/// @brief 判断两个双精度值在给定绝对容差内相等。
/// @param left 左值。
/// @param right 右值。
/// @param tolerance 绝对容差。
/// @return 差值不超过容差返回true。
bool close(double left, double right, double tolerance = 1e-12) {
    return std::abs(left - right) <= tolerance;
}

/// @brief 验证完整四点多边形面积、CCW凸包以及内部/边界/外部裕度。
/// @return 无。
void test_convex_polygon_and_margin() {
    using namespace kairtos::wheelleg;
    std::array<SupportPoint2, 4> shuffled{{
        {1.0, 1.0}, {-1.0, 1.0}, {1.0, -1.0}, {-1.0, -1.0},
    }};
    const SupportPolygon polygon = compute_support_polygon(
        shuffled.data(), shuffled.size(), 15U);
    EXPECT(polygon.valid && !polygon.degenerate, "square is valid non-degenerate");
    EXPECT(polygon.input_count == 4U && polygon.unique_count == 4U,
           "square counts preserved");
    EXPECT(polygon.vertex_count == 4U, "square hull has four vertices");
    EXPECT(close(polygon.area_m2, 4.0), "square area 4 m2");
    EXPECT(polygon.vertices[0].x == -1.0 && polygon.vertices[0].y == -1.0,
           "hull starts at LL lexicographic point");
    const SupportState center = compute_static_stability_margin(polygon, {0.0, 0.0});
    EXPECT(center.valid && close(center.stability_margin_m, 1.0),
           "center inside square margin +1m");
    EXPECT(center.support_mask == 15U && center.support_count == 4U,
           "state mask/count propagated");
    const SupportState boundary = compute_static_stability_margin(polygon, {1.0, 0.0});
    EXPECT(boundary.valid && close(boundary.stability_margin_m, 0.0),
           "boundary point margin 0");
    const SupportState outside = compute_static_stability_margin(polygon, {2.0, 0.0});
    EXPECT(outside.valid && close(outside.stability_margin_m, -1.0),
           "outside point margin -1m (valid geometry, negative S)");
    const SupportState corner = compute_static_stability_margin(polygon, {1.0, 1.0});
    EXPECT(corner.valid && close(corner.stability_margin_m, 0.0),
           "corner boundary margin 0");
}

/// @brief 验证三支撑非共线三角形合法并正确计算面积与裕度。
/// @return 无。
void test_triangle() {
    using namespace kairtos::wheelleg;
    const std::array<SupportPoint2, 3> points{{
        {0.0, 0.0}, {2.0, 0.0}, {0.0, 2.0},
    }};
    const SupportPolygon polygon = compute_support_polygon(
        points.data(), points.size(), 7U);
    EXPECT(polygon.valid && !polygon.degenerate && polygon.vertex_count == 3U,
           "non-collinear triangle valid");
    EXPECT(close(polygon.area_m2, 2.0), "triangle area 2 m2");
    const SupportState state = compute_static_stability_margin(polygon, {0.5, 0.5});
    EXPECT(state.valid && close(state.stability_margin_m, 0.5),
           "triangle inside margin to nearest axis 0.5m");
    const SupportState outside = compute_static_stability_margin(polygon, {2.0, 2.0});
    EXPECT(outside.valid && outside.stability_margin_m < 0.0,
           "triangle outside gives negative margin");
}

/// @brief 验证空/点/线段/共线/重复点输入均返回显式退化状态且不伪造裕度。
/// @return 无。
void test_degenerate_states() {
    using namespace kairtos::wheelleg;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const SupportPolygon empty = compute_support_polygon(nullptr, 0U, 0U);
    EXPECT(!empty.valid && empty.degenerate && empty.vertex_count == 0U,
           "no support is explicit degenerate empty");
    const SupportPoint2 one{0.5, -0.25};
    const SupportPolygon point = compute_support_polygon(&one, 1U, 1U);
    EXPECT(!point.valid && point.degenerate && point.vertex_count == 1U,
           "one support is point degeneracy");
    EXPECT(point.vertices[0].x == 0.5 && point.vertices[0].y == -0.25,
           "point coordinates preserved");
    const std::array<SupportPoint2, 2> segment{{{0.0, 0.0}, {1.0, 0.0}}};
    const SupportPolygon line = compute_support_polygon(segment.data(), 2U, 3U);
    EXPECT(!line.valid && line.degenerate && line.vertex_count == 2U &&
           close(line.area_m2, 0.0), "two supports form degenerate segment");
    const std::array<SupportPoint2, 3> collinear{{
        {0.0, 0.0}, {1.0, 0.0}, {2.0, 0.0},
    }};
    const SupportPolygon flat = compute_support_polygon(
        collinear.data(), collinear.size(), 7U);
    EXPECT(!flat.valid && flat.degenerate && flat.vertex_count == 2U,
           "three collinear supports are not a triangle");
    const SupportState flat_state = compute_static_stability_margin(flat, {0.5, 0.0});
    EXPECT(!flat_state.valid && std::isnan(flat_state.stability_margin_m),
           "degenerate segment returns invalid/NaN margin, no fake S");
    const std::array<SupportPoint2, 4> repeated{{
        {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0},
    }};
    const SupportPolygon duplicated = compute_support_polygon(
        repeated.data(), repeated.size(), 15U);
    EXPECT(!duplicated.valid && duplicated.degenerate &&
           duplicated.unique_count == 1U && duplicated.vertex_count == 1U,
           "repeated points collapse to one unique point");
    const std::array<SupportPoint2, 5> square_with_duplicate{{
        {0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}, {1.0, 0.0},
    }};
    const SupportPolygon de_duplicated = compute_support_polygon(
        square_with_duplicate.data(), square_with_duplicate.size(), 15U);
    EXPECT(de_duplicated.valid && de_duplicated.unique_count == 4U &&
           de_duplicated.vertex_count == 4U && close(de_duplicated.area_m2, 1.0),
           "duplicate vertex does not create false area or invalidate square");
    (void)nan;
}

/// @brief 验证C ABI版本、状态映射、错误码和退化输出。
/// @return 无。
void test_c_abi() {
    EXPECT(wheelleg_support_geometry_abi_version() == 1U, "C ABI version 1");
    const std::array<WheelLegSupportPoint2, 4> points{{
        {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0},
    }};
    WheelLegSupportPolygon polygon{};
    EXPECT(wheelleg_support_geometry_compute_polygon(
               points.data(), static_cast<uint32_t>(points.size()), 15U,
               &polygon) == WHEEL_LEG_SUPPORT_GEOMETRY_OK,
           "C ABI full polygon status OK");
    EXPECT(polygon.valid == 1U && polygon.degenerate == 0U &&
           polygon.vertex_count == 4U && close(polygon.area_m2, 4.0),
           "C ABI polygon fields match C++");
    const WheelLegSupportPoint2 com{0.0, 0.0};
    WheelLegSupportState state{};
    EXPECT(wheelleg_support_geometry_compute_stability(
               &polygon, &com, &state) == WHEEL_LEG_SUPPORT_GEOMETRY_OK &&
           state.valid == 1U && close(state.stability_margin_m, 1.0),
           "C ABI stability center +1m");
    EXPECT(wheelleg_support_geometry_compute_polygon(
               nullptr, 1U, 0U, &polygon) ==
           WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_ARGUMENT,
           "C ABI null point pointer rejected");
    EXPECT(wheelleg_support_geometry_compute_polygon(
               points.data(), WHEEL_LEG_SUPPORT_GEOMETRY_MAX_POINTS + 1U, 0U,
               &polygon) == WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_ARGUMENT,
           "C ABI more than capacity rejected");
    const std::array<WheelLegSupportPoint2, 1> bad{{{std::nan(""), 0.0}}};
    EXPECT(wheelleg_support_geometry_compute_polygon(
               bad.data(), 1U, 1U, &polygon) ==
           WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_VALUE,
           "C ABI non-finite point rejected");
    const std::array<WheelLegSupportPoint2, 2> line{{
        {0.0, 0.0}, {1.0, 0.0},
    }};
    EXPECT(wheelleg_support_geometry_compute_polygon(
               line.data(), 2U, 3U, &polygon) ==
           WHEEL_LEG_SUPPORT_GEOMETRY_OK && polygon.valid == 0U &&
           polygon.degenerate == 1U, "C ABI segment returns OK + explicit invalid state");
    EXPECT(wheelleg_support_geometry_compute_stability(
               &polygon, &com, &state) == WHEEL_LEG_SUPPORT_GEOMETRY_OK &&
           state.valid == 0U && std::isnan(state.stability_margin_m),
           "C ABI degenerate stability is invalid/NaN, not fake margin");
    EXPECT(wheelleg_support_geometry_compute_stability(
               nullptr, &com, &state) ==
           WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_ARGUMENT,
           "C ABI null polygon rejected");
    EXPECT(noexcept(kairtos::wheelleg::compute_support_polygon(
               nullptr, 0U, 0U)), "C++ polygon API noexcept");
    EXPECT(noexcept(kairtos::wheelleg::compute_static_stability_margin(
               kairtos::wheelleg::SupportPolygon{}, {0.0, 0.0})),
           "C++ margin API noexcept");
}

}  // namespace

/// @brief 运行支撑几何数学/C ABI测试并返回进程退出码。
/// @return 全部通过0，否则1。
int main() {
    test_convex_polygon_and_margin();
    test_triangle();
    test_degenerate_states();
    test_c_abi();
    if (failures != 0) {
        std::fprintf(stderr, "wheelleg support geometry: %d failure(s)\n", failures);
        return 1;
    }
    std::printf(
        "PASS support geometry / quad triangle point segment collinear duplicate / "
        "interior boundary exterior margin / C ABI invalid+degenerate states\n");
    return 0;
}
