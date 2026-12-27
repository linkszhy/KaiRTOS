#ifndef KAIRTOS_WHEEL_LEG_SUPPORT_GEOMETRY_H
#define KAIRTOS_WHEEL_LEG_SUPPORT_GEOMETRY_H

#include "wheelleg_kinematics.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WHEEL_LEG_SUPPORT_GEOMETRY_ABI_VERSION 1U
#define WHEEL_LEG_SUPPORT_GEOMETRY_MAX_POINTS 16U
#define WHEEL_LEG_SUPPORT_GEOMETRY_OK 0
#define WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_ARGUMENT 1
#define WHEEL_LEG_SUPPORT_GEOMETRY_INVALID_VALUE 2

/** 二维水平支撑点（世界系XY，单位m）。 */
typedef struct WheelLegSupportPoint2 {
    double x; /**< 世界系x，单位m。 */
    double y; /**< 世界系y，单位m。 */
} WheelLegSupportPoint2;

/** 逆时针支撑凸包；退化时valid=0、degenerate=1，不伪造正常稳定裕度。 */
typedef struct WheelLegSupportPolygon {
    uint32_t input_count; /**< 有限输入点数（含重复点）。 */
    uint32_t unique_count; /**< 去除近重复点后的点数。 */
    uint32_t vertex_count; /**< 逆时针凸包顶点数，退化可为0/1/2。 */
    uint32_t support_mask; /**< 调用方给出的有效轮位图。 */
    double area_m2; /**< 凸包面积，单位m²；退化0。 */
    uint32_t valid; /**< 1表示至少3个非共线点且有正面积。 */
    uint32_t degenerate; /**< 1表示点/线段/共线/空集等退化状态。 */
    WheelLegSupportPoint2 vertices[WHEEL_LEG_SUPPORT_GEOMETRY_MAX_POINTS]; /**< CCW凸包顶点。 */
} WheelLegSupportPolygon;

/** 准静态支撑状态；只描述CoM投影相对支撑边界几何裕度，不是动态倾倒预测。 */
typedef struct WheelLegSupportState {
    double stability_margin_m; /**< 有符号最小边距，内正外负；无效退化时为NaN。 */
    double support_area_m2; /**< 有效支撑面积，m²；退化0。 */
    uint32_t support_mask; /**< 参与支撑的轮位图。 */
    uint32_t support_count; /**< 去重后的有效支撑点数。 */
    uint32_t valid; /**< 仅非退化支撑且CoM投影有限时为1。 */
} WheelLegSupportState;

/** @return 支撑几何C ABI版本，当前1。 */
WHEEL_LEG_KINEMATICS_API uint32_t wheelleg_support_geometry_abi_version(void);

/**
 * 由有效支撑点世界XY坐标构造二维凸包并计算面积。
 * 支持四/三/二/一点、重复点和共线；少于3个非共线点时valid=0、degenerate=1。
 * @param points 输入点数组；count>0不能为NULL，count=0允许NULL。
 * @param count 点数，必须<=WHEEL_LEG_SUPPORT_GEOMETRY_MAX_POINTS。
 * @param support_mask 有效轮位图，原样返回。
 * @param polygon 输出；失败时清零为无效退化结构。
 * @return 0成功；1空必需指针/点数越界；2含NaN/Inf坐标。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_support_geometry_compute_polygon(
    const WheelLegSupportPoint2* points,
    uint32_t count,
    uint32_t support_mask,
    WheelLegSupportPolygon* polygon
);

/**
 * 计算CoM世界XY投影到CCW凸包各边的有符号最小距离（内正外负）。
 * 退化/无效支撑返回valid=0、stability_margin_m=NaN；不得当作正常裕度。
 * @param polygon 上一步得到的凸包。
 * @param com_projection_xy 整机CoM在水平地面的XY投影。
 * @param state 输出支撑状态。
 * @return 0成功（包含输出valid=0的退化情形）；1空指针。
 */
WHEEL_LEG_KINEMATICS_API int wheelleg_support_geometry_compute_stability(
    const WheelLegSupportPolygon* polygon,
    const WheelLegSupportPoint2* com_projection_xy,
    WheelLegSupportState* state
);

#ifdef __cplusplus
}
#endif

#endif
