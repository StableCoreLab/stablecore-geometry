#pragma once

#include <cmath>
#include <vector>

#include "Core/GeometryEvidence.h"

#include "Types/Geometry2d/SCPoint2.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"
#include "Types/Geometry3d/SCPlane.h"
#include "Types/Geometry3d/SCPoint3.h"
#include "Types/Geometry3d/SCVector3.h"
#include "Export/GeometryExport.h"
#include "Geometry2d/SCArcSegment2d.h"
#include "Geometry2d/SCLineSegment2d.h"
#include "Geometry2d/SCPolygon2d.h"
#include "Geometry2d/SCPolyline2d.h"
#include "Geometry2d/ISCSegment2d.h"
#include "Geometry3d/SCCurveOnSurface.h"
#include "Support/Epsilon.h"

namespace Geometry
{
    class ISCCurve3d;
    class SCBrepBody;
    class SCBrepFace;
    class PolyhedronBody;
    class PolyhedronFace3d;
    class TriangleMesh;

    enum class SCPointContainment2d
    {
        Outside,
        OnBoundary,
        Inside
    };

    enum class SCPointContainment3d
    {
        Outside,
        OnBoundary,
        Inside
    };

    enum class SCPointPlaneSide3d
    {
        Below,
        OnPlane,
        Above
    };

    struct SCPointContainmentFaceRecord3d
    {
        std::size_t shellIndex{0}, localFaceIndex{0}, faceIndex{0};
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        SCGeometryEvidenceStatus evidence{};
    };

    struct GEOMETRY_API SCPointContainment3dWithStatus
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCPointContainment3d payload{};
        SCGeometryEvidenceStatus evidence{};
        std::vector<SCPointContainmentFaceRecord3d> faces{};
    };
    struct GEOMETRY_API SCPointPlaneSide3dWithStatus
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCPointPlaneSide3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };
    // 旧三值入口在未知时返回 Outside/OnPlane；确定性消费者必须读取状态入口。
    [[nodiscard]] GEOMETRY_API SCPointPlaneSide3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const SCPlane& plane, const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const ISCCurve3d& target, const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const SCCurveOnSurface& target, const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const SCBrepFace& target, const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const SCBrepBody& target, const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const PolyhedronFace3d& target, const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const PolyhedronBody& target, const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3dWithStatus LocatePointWithStatus(
        const SCPoint3d& point, const TriangleMesh& target, const SCGeometryTolerance3d& tolerance = {});

    [[nodiscard]] GEOMETRY_API SCPointContainment2d LocatePoint(const SCPoint2d& point,
                                                              const SCLineSegment2d& segment,
                                                              double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCPointContainment2d LocatePoint(const SCPoint2d& point,
                                                              const SCArcSegment2d& segment,
                                                              double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCPointContainment2d LocatePoint(const SCPoint2d& point,
                                                              const ISCSegment2d& segment,
                                                              double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCPointContainment2d LocatePoint(const SCPoint2d& point,
                                                              const SCPolyline2d& polyline,
                                                              double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API SCPointContainment2d LocatePoint(const SCPoint2d& point,
                                                              const SCPolygon2d& polygon,
                                                              double eps = Geometry::kDefaultEpsilon);

    [[nodiscard]] GEOMETRY_API SCPointPlaneSide3d LocatePoint(const SCPoint3d& point,
                                                            const SCPlane& plane,
                                                            const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3d LocatePoint(const SCPoint3d& point,
                                                              const ISCCurve3d& curve,
                                                              const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3d LocatePoint(const SCPoint3d& point,
                                                              const SCCurveOnSurface& curveOnSurface,
                                                              const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3d LocatePoint(const SCPoint3d& point,
                                                              const PolyhedronFace3d& face,
                                                              const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3d LocatePoint(const SCPoint3d& point,
                                                              const PolyhedronBody& body,
                                                              const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3d LocatePoint(const SCPoint3d& point,
                                                              const SCBrepFace& face,
                                                              const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3d LocatePoint(const SCPoint3d& point,
                                                              const SCBrepBody& body,
                                                              const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCPointContainment3d LocatePoint(const SCPoint3d& point,
                                                              const TriangleMesh& mesh,
                                                              const SCGeometryTolerance3d& tolerance = {});

    // 二维线段方向关系的 eps 为弧度容差；长度仅用于判断方向是否可定义。
    [[nodiscard]] GEOMETRY_API bool IsParallel(const SCLineSegment2d& first,
                                               const SCLineSegment2d& second,
                                               double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API bool IsAntiParallel(const SCLineSegment2d& first,
                                                   const SCLineSegment2d& second,
                                                   double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API bool IsSameDirection(const SCLineSegment2d& first,
                                                    const SCLineSegment2d& second,
                                                    double eps = Geometry::kDefaultEpsilon);
    [[nodiscard]] GEOMETRY_API bool IsEqual(const SCLineSegment2d& first,
                                            const SCLineSegment2d& second,
                                            bool ignoreDirection = true,
                                            double eps = Geometry::kDefaultEpsilon);

    [[nodiscard]] GEOMETRY_API bool IsParallel(const SCVector3d& first,
                                               const SCVector3d& second,
                                               const SCGeometryTolerance3d& tolerance = {});
    [[nodiscard]] GEOMETRY_API bool IsPerpendicular(const SCVector3d& first,
                                                    const SCVector3d& second,
                                                    const SCGeometryTolerance3d& tolerance = {});

    // 平行线段在 first 方向上的一维投影区间关系分类。该分类不要求两条线段共线，
    // 仅在两者方向视为平行时比较各自在 first 方向上的投影区间重叠量。
    enum class SCParallelSegmentProjectionRelation2d
    {
        InvalidInput,
        NonParallel,
        NoPositiveLengthIntersection,
        EndpointTouch,
        PositiveLengthIntersection
    };

    // 类型化的平行投影容差：角度与长度分别独立校验，避免用单一数值同时表达两个量纲。
    // angularEpsilon 为单位方向叉积绝对值的无量纲阈值，合法范围严格为 (0, 1)；
    // projectionEpsilon 为投影区间坐标单位阈值，必须有限且为正。
    struct GEOMETRY_API SCParallelSegmentProjectionTolerance2d
    {
        double angularEpsilon{Geometry::kDefaultEpsilon};
        double projectionEpsilon{Geometry::kDefaultEpsilon};

        [[nodiscard]] bool IsValid() const;
    };

    [[nodiscard]] GEOMETRY_API SCParallelSegmentProjectionRelation2d
    ClassifyParallelSegmentProjection(const SCLineSegment2d& first,
                                      const SCLineSegment2d& second,
                                      const SCParallelSegmentProjectionTolerance2d& tolerance);

    struct GEOMETRY_API SCPolylineOverlapLength2dWithStatus
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        double firstPathLength{0.0};
        double secondPathLength{0.0};

        [[nodiscard]] bool IsValid() const
        {
            return payloadValid && (state == SCGeometryOperationState::HasResult ||
                                    state == SCGeometryOperationState::NoResult) &&
                   std::isfinite(firstPathLength) && firstPathLength >= 0.0 &&
                   std::isfinite(secondPathLength) && secondPathLength >= 0.0 &&
                   ((state == SCGeometryOperationState::HasResult &&
                     firstPathLength > 0.0 && secondPathLength > 0.0) ||
                    (state == SCGeometryOperationState::NoResult &&
                     firstPathLength == 0.0 && secondPathLength == 0.0));
        }
    };

    // 精确计算两条开放线/圆弧路径的曲线重合长度。eps 单位为路径坐标长度。
    // 无重合返回 NoResult 且 payloadValid=true；任一路径自重合导致唯一长度无法确定时返回 NonUnique，
    // 不返回部分累计值。
    [[nodiscard]] GEOMETRY_API SCPolylineOverlapLength2dWithStatus MeasurePolylineOverlapLength2d(
        const SCPolyline2d& first, const SCPolyline2d& second,
        double eps = Geometry::kDefaultEpsilon);
}  // namespace Geometry

