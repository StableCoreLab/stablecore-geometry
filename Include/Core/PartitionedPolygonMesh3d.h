#pragma once

#include <cstddef>
#include <vector>

#include "Export/GeometryExport.h"
#include "Geometry3d/TriangleMesh.h"
#include "Types/Geometry2d/SCPoint2.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"

namespace Geometry
{
    struct GEOMETRY_API SCPartitionedPolygonMeshFace3d
    {
        // 全局平面节点索引构成的简单闭环，不重复首节点。
        std::vector<std::size_t> boundary{};
        // 与 boundary 逐项对应的绝对高程。
        std::vector<double> topElevations{};
        std::vector<double> bottomElevations{};
    };

    struct GEOMETRY_API SCPartitionedPolygonMeshInput3d
    {
        std::vector<SCPoint2d> planarVertices{};
        std::vector<SCPartitionedPolygonMeshFace3d> faces{};
    };

    enum class SCPartitionedPolygonMeshState
    {
        InvalidInput,
        HasResult,
        Unknown
    };

    enum class SCPartitionedPolygonMeshFailure
    {
        None,
        InvalidTolerance,
        EmptyInput,
        InvalidIndex,
        DuplicatePlanarVertex,
        UnusedPlanarVertex,
        InvalidBoundary,
        DegenerateBoundary,
        SelfIntersectingBoundary,
        InvalidPartitionTopology,
        InvalidSharedEdgeOrientation,
        OverlappingPartitionFaces,
        NonManifoldPartition,
        IncompleteOuterCoverage,
        DegenerateFace,
        InvalidElevationCount,
        NonFiniteInput,
        TopBottomIntersection,
        DegenerateInterface,
        SelfIntersectingSolid,
        DegenerateSolid,
        InvalidMeshTopology,
        DisconnectedSolid,
        UnsupportedGeometry,
        NoProof,
        Unrepresentable,
        WorkBudgetExceeded
    };

    struct GEOMETRY_API SCPartitionedPolygonMeshResult3d
    {
        SCPartitionedPolygonMeshState state{SCPartitionedPolygonMeshState::InvalidInput};
        SCPartitionedPolygonMeshFailure failure{SCPartitionedPolygonMeshFailure::None};
        bool payloadValid{false};
        TriangleMesh mesh{};
    };

    [[nodiscard]] GEOMETRY_API SCPartitionedPolygonMeshResult3d
    BuildPartitionedPolygonTriangleMeshWithStatus(
        const SCPartitionedPolygonMeshInput3d& input,
        const SCGeometryTolerance3d& tolerance = {},
        std::size_t maxWork = 1'000'000);
}