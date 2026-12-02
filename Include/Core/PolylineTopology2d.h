#pragma once

#include <cstddef>
#include <vector>

#include "Export/GeometryExport.h"
#include "Geometry2d/SCPolyline2d.h"
#include "Types/Geometry2d/SCPoint2.h"
#include "Support/Epsilon.h"

namespace Geometry
{
    struct GEOMETRY_API SCSharedEdgeSpan2d
    {
        std::size_t aEdgeIndex{0};
        std::size_t bEdgeIndex{0};
        SCPoint2d startPoint{};
        SCPoint2d endPoint{};
        double length{0.0};
        bool aDirectionAligned{true};
        bool bDirectionAligned{true};
    };

    struct GEOMETRY_API SCSharedEdgeResult2d
    {
        bool valid{false};
        std::vector<SCSharedEdgeSpan2d> spans{};
        double epsUsed{0.0};
    };

    struct GEOMETRY_API SCPolylineHitResult2d
    {
        bool hit{false};
        std::size_t segmentIndex{0};
        SCPoint2d nearestPoint{};
        double distance{0.0};
    };

    [[nodiscard]] GEOMETRY_API SCSharedEdgeResult2d FindSharedEdges(
        const SCPolyline2d& polylineA, const SCPolyline2d& polylineB,
        double eps = Geometry::kDefaultEpsilon);

    [[nodiscard]] GEOMETRY_API SCPolylineHitResult2d HitTestNearestSegment(
        const SCPoint2d& queryPoint, const SCPolyline2d& polyline,
        double eps = Geometry::kDefaultEpsilon);

    [[nodiscard]] GEOMETRY_API SCPolylineHitResult2d HitTestNearestSegment(
        const SCPoint2d& queryPoint, const SCPolyline2d& polyline,
        double maxDistance, double eps);

    [[nodiscard]] GEOMETRY_API SCPolyline2d InsertVertexOnEdge(
        const SCPolyline2d& polyline, std::size_t edgeIndex,
        const SCPoint2d& insertPoint, double eps = Geometry::kDefaultEpsilon);
}
