#pragma once

#include "Geometry3d/SCNurbsCurve3d.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace Geometry::Detail
{
    struct HomogeneousNurbsControl
    {
        double x{0.0};
        double y{0.0};
        double z{0.0};
        double weight{0.0};
    };

    [[nodiscard]] inline HomogeneousNurbsControl InterpolateNurbsControl(
        const HomogeneousNurbsControl& first, const HomogeneousNurbsControl& second, double parameter)
    {
        return {std::fma(parameter, second.x - first.x, first.x),
                std::fma(parameter, second.y - first.y, first.y),
                std::fma(parameter, second.z - first.z, first.z),
                std::fma(parameter, second.weight - first.weight, first.weight)};
    }

    [[nodiscard]] inline bool BezierControlsForNurbsSpan(
        const SCNurbsCurve3d& curve, std::size_t span,
        std::vector<HomogeneousNurbsControl>& controls, double& coordinateScale)
    {
        const std::size_t degree = static_cast<std::size_t>(curve.Degree());
        const auto& knots = curve.Knots();
        const auto& points = curve.ControlPoints();
        const auto& weights = curve.Weights();
        if (span < degree || span >= points.size() || knots[span + 1] <= knots[span]) return false;
        double weightScale = 0.0;
        coordinateScale = 1.0;
        for (std::size_t j = 0; j <= degree; ++j)
        {
            const std::size_t index = span - degree + j;
            weightScale = std::max(weightScale, weights[index]);
            coordinateScale = std::max({coordinateScale, std::abs(points[index].x),
                                        std::abs(points[index].y), std::abs(points[index].z)});
        }
        if (!(weightScale > 0.0) || !std::isfinite(weightScale) || !std::isfinite(coordinateScale)) return false;

        std::vector<HomogeneousNurbsControl> active(degree + 1);
        for (std::size_t j = 0; j <= degree; ++j)
        {
            const std::size_t index = span - degree + j;
            const double weight = weights[index] / weightScale;
            if (weight < 64.0 * std::numeric_limits<double>::epsilon()) return false;
            active[j] = {points[index].x / coordinateScale * weight,
                         points[index].y / coordinateScale * weight,
                         points[index].z / coordinateScale * weight, weight};
        }
        controls.resize(degree + 1);
        for (std::size_t control = 0; control <= degree; ++control)
        {
            auto work = active;
            for (std::size_t level = 1; level <= degree; ++level)
            {
                const double argument = level <= degree - control ? knots[span] : knots[span + 1];
                for (std::size_t j = degree; j >= level; --j)
                {
                    const std::size_t index = span - degree + j;
                    const double denominator = knots[index + degree - level + 1] - knots[index];
                    if (!(denominator > 0.0) || !std::isfinite(denominator)) return false;
                    const double fraction = (argument - knots[index]) / denominator;
                    if (!std::isfinite(fraction) || fraction < 0.0 || fraction > 1.0) return false;
                    work[j] = InterpolateNurbsControl(work[j - 1], work[j], fraction);
                }
            }
            controls[control] = work[degree];
        }
        return true;
    }

    inline void SplitNurbsBezierControls(const std::vector<HomogeneousNurbsControl>& controls,
                                        std::vector<HomogeneousNurbsControl>& left,
                                        std::vector<HomogeneousNurbsControl>& right)
    {
        const std::size_t degree = controls.size() - 1;
        auto work = controls;
        left.resize(controls.size());
        right.resize(controls.size());
        for (std::size_t level = 0; level <= degree; ++level)
        {
            left[level] = work[0];
            right[degree - level] = work[degree - level];
            for (std::size_t j = 0; j < degree - level; ++j)
                work[j] = InterpolateNurbsControl(work[j], work[j + 1], 0.5);
        }
    }

    [[nodiscard]] inline bool NurbsBezierRoundoffBound(int degree, std::size_t subdivisionDepth,
                                                        double coordinateScale, double minimumWeight,
                                                        double& roundoff)
    {
        if (degree < 1 || !std::isfinite(coordinateScale) || coordinateScale <= 0.0 ||
            !std::isfinite(minimumWeight) || minimumWeight <= 0.0)
            return false;
        // The extraction is a sequence of convex interpolations of normalized
        // homogeneous coordinates. Bound their accumulated error, then lower the
        // denominator bound by that error before dehomogenizing.
        const double order = static_cast<double>(degree) + 1.0;
        const double depth = static_cast<double>(subdivisionDepth) + 1.0;
        const double work = 4096.0 * order * order * order * depth;
        const double epsilon = std::numeric_limits<double>::epsilon();
        const double relativeWork = work * epsilon;
        if (!std::isfinite(work) || !std::isfinite(relativeWork) || relativeWork >= 0.5)
            return false;
        const double gamma = std::nextafter(relativeWork / (1.0 - relativeWork),
            std::numeric_limits<double>::infinity());
        const double underflow = std::nextafter(work * std::numeric_limits<double>::denorm_min(),
            std::numeric_limits<double>::infinity());
        const double homogeneousError = std::nextafter(gamma + underflow,
            std::numeric_limits<double>::infinity());
        const double denominatorLower = std::nextafter(minimumWeight - homogeneousError,
            -std::numeric_limits<double>::infinity());
        if (!(denominatorLower > 0.0)) return false;

        // For |numerator| <= 1 + error and denominator >= denominatorLower,
        // perturbing both homogeneous components contributes at most this
        // quotient bound. Include the final division and coordinate rescaling.
        const double quotientError = std::nextafter(
            2.0 * (1.0 + homogeneousError) * homogeneousError /
                (denominatorLower * denominatorLower),
            std::numeric_limits<double>::infinity());
        const double outputWork = 8.0 * epsilon;
        const double outputGamma = std::nextafter(outputWork / (1.0 - outputWork),
            std::numeric_limits<double>::infinity());
        const double outputError = std::nextafter(
            quotientError * (1.0 + outputGamma) +
                outputGamma * (1.0 + homogeneousError) / denominatorLower,
            std::numeric_limits<double>::infinity());
        roundoff = std::nextafter(outputError * coordinateScale,
            std::numeric_limits<double>::infinity());
        return std::isfinite(roundoff);
    }

    [[nodiscard]] inline bool NurbsBezierControlPoint(const HomogeneousNurbsControl& control,
                                                       double coordinateScale, SCPoint3d& point)
    {
        if (!(control.weight > 0.0) || !std::isfinite(control.weight)) return false;
        point = {control.x / control.weight * coordinateScale,
                 control.y / control.weight * coordinateScale,
                 control.z / control.weight * coordinateScale};
        return point.IsValid();
    }

    [[nodiscard]] inline bool SplitNurbsBezierAt(const std::vector<HomogeneousNurbsControl>& controls,
        double parameter, std::vector<HomogeneousNurbsControl>& left,
        std::vector<HomogeneousNurbsControl>& right)
    {
        if (controls.empty() || !std::isfinite(parameter) || parameter < 0.0 || parameter > 1.0) return false;
        const std::size_t degree = controls.size() - 1;
        auto work = controls;
        left.resize(controls.size());
        right.resize(controls.size());
        left[0] = work[0];
        right[degree] = work[degree];
        for (std::size_t level = 1; level <= degree; ++level)
        {
            for (std::size_t i = 0; i <= degree - level; ++i)
                work[i] = InterpolateNurbsControl(work[i], work[i + 1], parameter);
            left[level] = work[0];
            right[degree - level] = work[degree - level];
        }
        return true;
    }

    [[nodiscard]] inline bool RestrictNurbsBezierControls(
        const std::vector<HomogeneousNurbsControl>& controls, double first, double second,
        std::vector<HomogeneousNurbsControl>& restricted)
    {
        if (controls.empty() || !std::isfinite(first) || !std::isfinite(second) ||
            first < 0.0 || second > 1.0 || first > second) return false;
        if (first == 0.0 && second == 1.0) { restricted = controls; return true; }
        std::vector<HomogeneousNurbsControl> prefix;
        std::vector<HomogeneousNurbsControl> suffix;
        if (second < 1.0)
        {
            if (!SplitNurbsBezierAt(controls, second, prefix, suffix)) return false;
        }
        else prefix = controls;
        if (first == 0.0) { restricted = std::move(prefix); return true; }
        if (!(second > 0.0)) return false;
        std::vector<HomogeneousNurbsControl> discarded;
        return SplitNurbsBezierAt(prefix, first / second, discarded, restricted);
    }
}
