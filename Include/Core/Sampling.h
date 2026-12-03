#pragma once

#include <vector>

#include "Export/GeometryExport.h"
#include "Core/CadGeometryTypes.h"
#include "Geometry2d/SCArcSegment2d.h"
#include "Geometry2d/SCLineSegment2d.h"
#include "Geometry2d/ISCSegment2d.h"
#include "Types/Geometry2d/SCPoint2.h"

namespace Geometry
{
    class SCCadCurve3d;
    [[nodiscard]] GEOMETRY_API SCCurveSamplingResult3d SampleCurve(
        const SCCadCurve3d& curve, const SCIntervald& parameterRange,
        double maxPhysicalError, std::size_t maxSamples,
        const SCCadGeometryTolerance& tolerance = {},
        const SCCurveSamplingOptions& options = {});
    // partCount 为零时返回空；partCount+1 超出 vector 容量时抛出 std::length_error。
    [[nodiscard]] GEOMETRY_API std::vector<SCPoint2d> Sample(const SCLineSegment2d& segment, std::size_t partCount);
    [[nodiscard]] GEOMETRY_API std::vector<SCPoint2d> Sample(const SCArcSegment2d& segment, std::size_t partCount);
    [[nodiscard]] GEOMETRY_API std::vector<SCPoint2d> Sample(const ISCSegment2d& segment, std::size_t partCount);
    // 非正或非有限最大角度返回两个端点；所需点数不可表示时抛出 std::length_error。
    [[nodiscard]] GEOMETRY_API std::vector<SCPoint2d> SampleByMaxAngle(const SCArcSegment2d& segment,
                                                                     double maxAngleRadians);
}  // namespace Geometry
