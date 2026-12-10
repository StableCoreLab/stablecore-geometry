#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "Core/CadGeometryTypes.h"
#include "Export/GeometryExport.h"
#include "Types/Geometry2d/SCPoint2.h"
#include "Types/Geometry3d/SCIntervald.h"
#include "Types/Geometry3d/SCPoint3.h"
#include "Types/Geometry3d/SCTransform3d.h"
#include "Types/SCGeometryEvidence.h"

namespace Geometry
{
    class SCCadCurve3d;
    class SCLineCurve3d;

    struct SCCurveClipRegion3d
    {
        SCTransform3d curveToLocal{};
        std::vector<std::vector<SCPoint2d>> rings{};
        bool inverted{false};
    };

    struct SCCurveRegionClipInterval
    {
        double min{0.0};
        double max{0.0};
        bool includeMin{true};
        bool includeMax{true};
    };

    struct SCCurveRegionClipPayload3d
    {
        std::vector<SCCurveRegionClipInterval> visibleIntervals{};
        std::vector<SCCurveRegionClipInterval> uncertainIntervals{};
        SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
        double parameterErrorBound{0.0};
        double sourceDistanceErrorBound{0.0};
    };

    struct SCCurveRegionClipResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCCurveRegionClipPayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    struct SCCurveRegionClipCapabilities
    {
        bool line{false};
        bool arc{false};
        bool affineConic{false};
        bool nonPeriodicContinuousDegreeOneRationalNurbs{false};
    };

    // `value` is the verified predicate value for the operation that produced it.
    struct SCGeometryPredicateResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        bool value{false};
        SCGeometryEvidenceStatus evidence{};
    };

    // distanceSquared bounds enclose the mathematical minimum, not a recomputed value from rounded queryPoint.
    struct SCurveClipProjectionPayload3d
    {
        double parameter{0.0};
        SCPoint3d queryPoint{};
        double parameterErrorBound{0.0};
        // 同时覆盖输出点到候选参数处的曲线点和到精确最优点的距离。
        double pointErrorBound{0.0};
        double minimumDistanceSquaredLowerBound{0.0};
        double minimumDistanceSquaredUpperBound{0.0};
        bool attained{false};
        SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
    };

    struct SCurveClipProjectionResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCurveClipProjectionPayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    [[nodiscard]] GEOMETRY_API SCCurveRegionClipResult3d ClipCurveToPolygonRegionsWithStatus(
        const SCCadCurve3d& curve, const SCIntervald& parameterRange,
        std::span<const SCCurveClipRegion3d> regions, const SCCadGeometryTolerance& tolerance = {},
        std::size_t maxWork = 1'000'000);

    [[nodiscard]] GEOMETRY_API SCCurveRegionClipCapabilities GetCurveRegionClipCapabilities();

    // 每条变换链按从局部坐标系到共同工程坐标系的顺序排列。
    [[nodiscard]] GEOMETRY_API SCGeometryPredicateResult3d VerifyCurveToClipMappingWithStatus(
        std::span<const SCTransform3d> sourceToProjectChain,
        std::span<const SCTransform3d> clipToProjectChain,
        const SCTransform3d& curveToLocal, std::size_t maxWork = 1'000'000);

    // 裁剪平面定义在所属坐标系中，第三轴按存储基向量的精确叉积构造。
    [[nodiscard]] GEOMETRY_API SCGeometryPredicateResult3d VerifyCurveToClipMappingWithStatus(
        std::span<const SCTransform3d> sourceToProjectChain,
        std::span<const SCTransform3d> clipOwnerToProjectChain,
        const SCPoint3d& clipOrigin, const SCVector3d& clipU, const SCVector3d& clipV,
        const SCTransform3d& curveToLocal, std::size_t maxWork = 1'000'000);

    struct SCCurveToClipMappingResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCTransform3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    // 构造可精确表示的局部 x/y 映射。结果的第三行和第三个平移分量为零。
    [[nodiscard]] GEOMETRY_API SCCurveToClipMappingResult3d BuildCurveToClipMappingWithStatus(
        std::span<const SCTransform3d> sourceToProjectChain,
        std::span<const SCTransform3d> clipOwnerToProjectChain,
        const SCPoint3d& clipOrigin, const SCVector3d& clipU, const SCVector3d& clipV,
        std::size_t maxWork = 1'000'000);

    struct SCClipDistanceBoundResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        double distanceUpperBound{0.0};
        SCGeometryEvidenceStatus evidence{};
    };

    // 按从源空间到目标空间的顺序组合线性部分，向上取界换算距离误差。
    [[nodiscard]] GEOMETRY_API SCClipDistanceBoundResult3d BoundCurveClipDistanceWithStatus(
        std::span<const SCTransform3d> sourceToTargetChain, double sourceDistanceErrorBound,
        std::size_t maxWork = 1'000'000);

    // 两条链通向同一参考系。原始链从宿主裁剪坐标出发，导出链从交换包 Owner 出发。
    // 调用方须确认宿主边界为原生多边形，且环对应关系与倒置标志来自原始记录。
    [[nodiscard]] GEOMETRY_API SCGeometryPredicateResult3d VerifyExportedClipPolygonWithStatus(
        std::span<const SCTransform3d> hostClipChain,
        std::span<const SCTransform3d> exportedOwnerChain,
        const SCPoint3d& exportedOrigin, const SCVector3d& exportedU, const SCVector3d& exportedV,
        std::span<const std::vector<SCPoint2d>> hostRings,
        std::span<const std::vector<SCPoint2d>> exportedRings,
        bool hostHasFiniteDepth, bool hostInverted, bool exportedInverted,
        std::size_t maxWork = 1'000'000);

    [[nodiscard]] GEOMETRY_API SCGeometryPredicateResult3d VerifyCadLineEndpointsWithStatus(
        const SCPoint3d& originalStart, const SCPoint3d& originalEnd,
        const SCLineCurve3d& adaptedLine, std::size_t maxWork = 1'000'000);

    [[nodiscard]] GEOMETRY_API SCGeometryPredicateResult3d ClassifyPointInClipStackWithStatus(
        const SCPoint3d& point, std::span<const SCCurveClipRegion3d> regions,
        std::size_t maxWork = 1'000'000);

    // 输入区间必须是按原生参数升序规范化的精确可见集，包含位参与最近点是否可取得的证明。
    [[nodiscard]] GEOMETRY_API SCurveClipProjectionResult3d ProjectPointToCurveClipIntervalsWithStatus(
        const SCLineCurve3d& curve, const SCTransform3d& curveToQuery, const SCPoint3d& queryPoint,
        std::span<const SCCurveRegionClipInterval> visibleIntervals,
        const SCCadGeometryTolerance& tolerance = {}, std::size_t maxWork = 1'000'000);
}
