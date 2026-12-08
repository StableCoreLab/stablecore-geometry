#pragma once

#include <cmath>

#include "Export/GeometryExport.h"
#include "Support/Epsilon.h"
#include "Types/SCGeometryEvidence.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"
#include "Types/Geometry3d/SCVector3.h"

namespace Geometry
{
    struct GEOMETRY_API SCVectorRotationTolerance3d
    {
        SCGeometryTolerance3d geometry{};
        double unitAxisEpsilon{Geometry::kDefaultEpsilon};

        [[nodiscard]] bool IsValid() const
        {
            return geometry.IsValid() && std::isfinite(unitAxisEpsilon) && unitAxisEpsilon >= 0.0 &&
                   unitAxisEpsilon < 1.0;
        }
    };

    struct GEOMETRY_API SCVectorRotationResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCVector3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    [[nodiscard]] GEOMETRY_API SCVectorRotationResult3d RotateVectorAroundAxisWithStatus(
        const SCVector3d& vector,
        const SCVector3d& unitAxis,
        double angleRadians,
        const SCVectorRotationTolerance3d& tolerance = {});
}
