#pragma once

#include <cmath>
#include <cstddef>

#include "Export/GeometryExport.h"
#include "Support/Epsilon.h"
#include "Types/Geometry3d/SCPoint3.h"
#include "Types/Geometry3d/SCVector3.h"

namespace Geometry
{
    struct GEOMETRY_API SCGeometryTolerance3d
    {
        double distanceEpsilon{Geometry::kDefaultEpsilon};
        double angleEpsilon{Geometry::kDefaultAngleEpsilon};
        double parameterEpsilon{Geometry::kDefaultParameterEpsilon};
        double boxPadding{Geometry::kDefaultEpsilon};
        std::size_t maxIntersectionNodes{4096};
        std::size_t maxIntersectionIterations{32};

        [[nodiscard]] bool IsValid() const
        {
            return std::isfinite(distanceEpsilon) && distanceEpsilon >= 0.0 &&
                   std::isfinite(angleEpsilon) && angleEpsilon >= 0.0 &&
                   std::isfinite(parameterEpsilon) && parameterEpsilon >= 0.0 &&
                   std::isfinite(boxPadding) && boxPadding >= 0.0 &&
                   maxIntersectionNodes > 0 && maxIntersectionIterations > 0;
        }
    };

    struct GEOMETRY_API SCCurveEval3d
    {
        SCPoint3d point{};
        SCVector3d firstDerivative{};
        SCVector3d secondDerivative{};
        int derivativeOrder{0};

        [[nodiscard]] bool IsValid() const
        {
            if (!point.IsValid() || derivativeOrder < 0 || derivativeOrder > 2)
            { return false; }
            if (derivativeOrder >= 1 && !firstDerivative.IsValid())
            { return false; }
            if (derivativeOrder >= 2 && !secondDerivative.IsValid())
            { return false; }
            return true;
        }
    };

    struct GEOMETRY_API SCSurfaceEval3d
    {
        SCPoint3d point{};
        SCVector3d derivativeU{};
        SCVector3d derivativeV{};
        SCVector3d normal{};
        int derivativeOrder{0};

        [[nodiscard]] bool IsValid(double eps = Geometry::kDefaultEpsilon) const
        {
            if (!point.IsValid() || !std::isfinite(eps) || eps < 0.0 || derivativeOrder < 0 || derivativeOrder > 1)
            { return false; }
            if (derivativeOrder >= 1 &&
                (!derivativeU.IsValid() || !derivativeV.IsValid() || !normal.IsValid() ||
                 std::hypot(normal.x, normal.y, normal.z) <= eps))
            { return false; }
            return true;
        }
    };
}
