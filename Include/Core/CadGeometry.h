#pragma once

#include "Export/GeometryExport.h"
#include "Core/CadGeometryTypes.h"
#include "Types/Geometry2d/SCPoint2.h"
#include "Types/Geometry3d/SCPoint3.h"
#include "Types/Geometry3d/SCVector3.h"
#include "Geometry2d/SCArcSegment2d.h"

namespace Geometry
{
    class SCCadCurve3d;
    struct GEOMETRY_API SCBulgeArcPayload2d
    {
        SCArcSegment2d arc{};
    };

    struct GEOMETRY_API SCBulgeArcResult2d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCBulgeArcPayload2d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    [[nodiscard]] GEOMETRY_API SCBulgeArcResult3d BulgeToArc(
        const SCPoint3d& startPoint, const SCPoint3d& endPoint,
        const SCVector3d& unitNormal, double bulge,
        const SCCadGeometryTolerance& tolerance = {});

    [[nodiscard]] GEOMETRY_API SCBulgeArcResult2d BulgeToArc(
        const SCPoint2d& startPoint, const SCPoint2d& endPoint,
        double bulge, double epsilon = kDefaultEpsilon);

    [[nodiscard]] GEOMETRY_API SCCurveDepthClipResult3d ClipCurveToDepthRangeWithStatus(
        const SCCadCurve3d& sourceCurve, const SCPoint3d& depthOrigin,
        const SCVector3d& unitDepthDirection, double nearDepthMm, double farDepthMm,
        const SCCadGeometryTolerance& tolerance = {});
    [[nodiscard]] GEOMETRY_API SCCadGeometryCapabilities GetCadGeometryCapabilities();
}
