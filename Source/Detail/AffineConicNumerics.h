#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "Types/Geometry3d/SCIntervald.h"
#include "Types/Geometry3d/SCVector3.h"

namespace Geometry::Detail
{
    struct AffineConicPhase
    {
        double cosDelta{0.0};
        double sinDelta{0.0};
        double u{0.0};
        bool valid{false};
    };

    [[nodiscard]] inline bool Finite(double value) { return std::isfinite(value); }

    [[nodiscard]] inline bool StableUnit(const SCIntervald& range, double parameter, double& unit)
    {
        if (!Finite(parameter) || !range.IsValid()) return false;
        if (range.max == range.min) { if (parameter != range.min) return false; unit = 0.0; return true; }
        const double span = range.max - range.min;
        if (Finite(span) && (parameter - range.min == 0.0 || Finite(parameter - range.min)))
        {
            unit = (parameter - range.min) / span;
            return Finite(unit);
        }
        const double scale = std::max({std::abs(range.min), std::abs(range.max), std::abs(parameter)});
        if (scale == 0.0 || !Finite(scale)) return false;
        const double denominator = range.max / scale - range.min / scale;
        const double numerator = parameter / scale - range.min / scale;
        unit = numerator / denominator;
        return Finite(unit);
    }

    [[nodiscard]] inline bool EvaluatePhase(double sweep, double unit, AffineConicPhase& result)
    {
        if (!Finite(sweep) || !Finite(unit)) return false;
        result.u = unit;
        const double delta = sweep * unit;
        if (!Finite(delta)) return false;
        result.cosDelta = std::cos(delta);
        result.sinDelta = std::sin(delta);
        result.valid = Finite(result.cosDelta) && Finite(result.sinDelta);
        return result.valid;
    }

    [[nodiscard]] inline bool LinearlyIndependent(const SCVector3d& first, const SCVector3d& second,
                                                   double eps = 0.0)
    {
        if (!first.IsValid() || !second.IsValid()) return false;
        const double firstLength = first.Length();
        const double secondLength = second.Length();
        const double crossLength = Cross(first, second).Length();
        return Finite(firstLength) && Finite(secondLength) && Finite(crossLength) &&
               firstLength > eps && secondLength > eps && crossLength > eps * std::max(1.0, firstLength * secondLength);
    }

    [[nodiscard]] inline SCPoint3d InvalidPoint()
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        return {nan, nan, nan};
    }

    [[nodiscard]] inline SCVector3d InvalidVector()
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        return {nan, nan, nan};
    }
}
