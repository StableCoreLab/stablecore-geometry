#pragma once

#include <cstddef>
#include <vector>

#include "Export/GeometryExport.h"
#include "Geometry3d/TriangleMesh.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"
#include "Types/Geometry2d/SCPoint2.h"

namespace Geometry
{
    // 顶、底轮廓按相同索引配对；高程为各边界点的绝对 Z 坐标。
    struct GEOMETRY_API SCPairedPolygonMeshInput3d
    {
        std::vector<SCPoint2d> topBoundary{};
        std::vector<double> topElevations{};
        std::vector<SCPoint2d> bottomBoundary{};
        std::vector<double> bottomElevations{};
    };

    // Unknown 表示当前预算或数值证明不足，且不携带部分网格。
    enum class SCPairedPolygonMeshState
    {
        InvalidInput,
        HasResult,
        Unknown
    };

    enum class SCPairedPolygonMeshFailure
    {
        None,
        InvalidTolerance,
        MismatchedVertexCount,
        InvalidElevationCount,
        NonFiniteInput,
        DegenerateBoundary,
        SelfIntersectingBoundary,
        OppositeWinding,
        DegenerateSolid,
        CapTriangulationFailed,
        DegenerateFace,
        SelfIntersectingSolid,
        InvalidMeshTopology,
        UnsupportedGeometry,
        NoProof,
        Unrepresentable,
        WorkBudgetExceeded
    };

    struct GEOMETRY_API SCPairedPolygonMeshResult3d
    {
        SCPairedPolygonMeshState state{SCPairedPolygonMeshState::InvalidInput};
        SCPairedPolygonMeshFailure failure{SCPairedPolygonMeshFailure::None};
        bool payloadValid{false};
        TriangleMesh mesh{};
    };

    // 构造并验证配对多边形封闭三角网格；所有计算共用 maxWork 工作预算。
    [[nodiscard]] GEOMETRY_API SCPairedPolygonMeshResult3d BuildPairedPolygonTriangleMeshWithStatus(
        const SCPairedPolygonMeshInput3d& input,
        const SCGeometryTolerance3d& tolerance = {},
        std::size_t maxWork = 1'000'000);
}
