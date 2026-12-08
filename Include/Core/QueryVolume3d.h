#pragma once

#include <array>
#include <cstdint>

#include "Brep/SCConvexPolyhedron3d.h"
#include "Export/GeometryExport.h"
#include "Geometry3d/TriangleMesh.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"
#include "Types/SCGeometryEvidence.h"

namespace Geometry
{
    enum class SCGeometryRelation3d : std::uint8_t
    {
        Outside,
        BoundaryTouch,
        Intersects,
        Inside
    };

    enum class SCGeometryRelationStatus : std::uint8_t
    {
        Complete,
        InvalidInput,
        Incomplete,
        BudgetExhausted
    };

    struct GEOMETRY_API SCFiniteOrthographicQueryVolumeResult3d
    {
        SCGeometryRelationStatus status{SCGeometryRelationStatus::InvalidInput};
        bool payloadValid{false};
        SCConvexPolyhedron3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    [[nodiscard]] GEOMETRY_API SCFiniteOrthographicQueryVolumeResult3d
    BuildFiniteOrthographicQueryVolumeWithStatus(
        const std::array<SCPoint3d, 8>& orderedCorners,
        const SCGeometryTolerance3d& tolerance);

    struct GEOMETRY_API SCGeometryRelationPayload3d
    {
        SCGeometryRelation3d relation{SCGeometryRelation3d::Outside};
        bool allTrianglesInsideOrBoundaryTouch{false};
    };

    struct GEOMETRY_API SCGeometryRelationResult3d
    {
        SCGeometryRelationStatus status{SCGeometryRelationStatus::InvalidInput};
        bool payloadValid{false};
        SCGeometryRelationPayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    [[nodiscard]] GEOMETRY_API SCGeometryRelationResult3d
    RelateTriangleMeshToConvexVolumeWithStatus(
        const TriangleMesh& triangleMesh,
        const SCConvexPolyhedron3d& finiteConvexVolume,
        const SCGeometryTolerance3d& tolerance);
}
