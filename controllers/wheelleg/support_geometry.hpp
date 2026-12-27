#ifndef KAIRTOS_WHEEL_LEG_SUPPORT_GEOMETRY_HPP
#define KAIRTOS_WHEEL_LEG_SUPPORT_GEOMETRY_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace kairtos::wheelleg {

/// 支撑点二维水平坐标；输入/输出只含X/Y，地面高度由调用方另行记录。
struct SupportPoint2 {
    double x = 0.0;  ///< 世界系x，单位m。
    double y = 0.0;  ///< 世界系y，单位m。
};

/// 最多同时输入16个支撑候选；默认四轮只有4个，重复/共线轮会降低有效顶点数。
inline constexpr std::size_t kMaxSupportPoints = 16U;

/// 二维支撑凸包；顶点按逆时针、无重复闭合点排列。
struct SupportPolygon {
    std::uint32_t input_count = 0U;   ///< 有效有限输入点数（含重复点）。
    std::uint32_t unique_count = 0U;  ///< 去除近重复点后的不同点数。
    std::uint32_t vertex_count = 0U;  ///< 逆时针凸包顶点数；退化时可为0/1/2。
    std::uint32_t support_mask = 0U;  ///< 调用方给出的有效支撑轮位图。
    std::array<SupportPoint2, kMaxSupportPoints> vertices{}; ///< CCW凸包顶点。
    double area_m2 = 0.0;             ///< 凸包面积，退化时为0。
    bool valid = false;               ///< 仅>=3个非共线点、面积>0时为true。
    bool degenerate = true;           ///< 无面积/点/线段/共线时true，不伪造正常裕度。
};

/// 准静态稳定状态；S只描述CoM投影相对支撑边界的几何裕度，不是动态抗倾倒预测。
struct SupportState {
    double stability_margin_m = std::numeric_limits<double>::quiet_NaN(); ///< 有符号最小边距，内正外负；退化无效为NaN。
    double support_area_m2 = 0.0;     ///< 有效支撑凸包面积，单位m²；退化0。
    std::uint8_t support_mask = 0U;   ///< 参与支撑的轮位图。
    std::uint8_t support_count = 0U;  ///< 去重后的有效支撑点数。
    bool valid = false;               ///< 仅非退化支撑且CoM投影有限时为true。
};

/// 用二维单调链凸包处理四/三/二/一点、重复点与共线点。
/// @param points 输入水平坐标数组；count>0时不能为nullptr。
/// @param count 输入点数，0..kMaxSupportPoints；超过上限或含非有限坐标返回无效退化结果。
/// @param support_mask 调用方给出的有效轮位图，原样保存在结果中。
/// @return CCW凸包/面积；少于3个非共线点或共线面积0时valid=false、degenerate=true。
SupportPolygon compute_support_polygon(
    const SupportPoint2* points,
    std::size_t count,
    std::uint32_t support_mask = 0U
) noexcept;

/// 计算CoM投影到CCW凸包各边直线的有符号最小距离（内正外负）。
/// @param polygon compute_support_polygon的凸包结果；退化或无效时返回valid=false、margin=NaN。
/// @param com_projection 整机CoM在世界地面水平面的XY投影；必须有限。
/// @return 含stability_margin_m、support_area_m2、support_mask、support_count、valid的状态。
SupportState compute_static_stability_margin(
    const SupportPolygon& polygon,
    const SupportPoint2& com_projection
) noexcept;

}  // namespace kairtos::wheelleg

#endif
