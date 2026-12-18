#pragma once

#include "../Detail/GeometryWorkBudget.h"
#include "Geometry3d/TriangleMesh.h"

namespace Geometry::Detail
{
    enum class BudgetedMeshTopologyState
    {
        Valid,
        Invalid,
        Disconnected,
        BudgetExceeded
    };

    [[nodiscard]] BudgetedMeshTopologyState ValidateClosedOrientedConnectedMeshWithBudget(
        const TriangleMesh& mesh, GeometryWorkBudget& budget);
}