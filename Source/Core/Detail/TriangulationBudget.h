#pragma once

#include <optional>
#include <vector>

#include "Core/Triangulation.h"
#include "../../Detail/GeometryWorkBudget.h"

namespace Geometry::Detail
{
    [[nodiscard]] std::optional<std::vector<SCTriangleIndex3>> TriangulateWithBudget(
        const SCPolygon2d& polygon, double tolerance, GeometryWorkBudget& budget, bool& budgetExceeded);
}
