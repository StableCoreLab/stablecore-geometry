#pragma once

#include "../Detail/GeometryWorkBudget.h"
#include "Geometry3d/TriangleMesh.h"

namespace Geometry::Detail
{
    enum class BudgetedMeshGeometryState
    {
        Valid,
        DegenerateFace,
        SelfIntersection,
        DegenerateSolid,
        NegativeVolume,
        NoProof,
        BudgetExceeded
    };

    [[nodiscard]] BudgetedMeshGeometryState ValidateMeshTriangleGeometryWithBudget(
        const TriangleMesh& mesh, double distanceEpsilon, GeometryWorkBudget& budget);
    [[nodiscard]] BudgetedMeshGeometryState ValidateMeshSelfIntersectionsWithBudget(
        const TriangleMesh& mesh, GeometryWorkBudget& budget);
    [[nodiscard]] BudgetedMeshGeometryState ValidateMeshSignedVolumeWithBudget(
        const TriangleMesh& mesh, GeometryWorkBudget& budget);
}