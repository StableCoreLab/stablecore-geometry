#pragma once

#include "Export/GeometryExport.h"
#include "Types/Geometry3d/CadGeometryTypes3d.h"
#include "Geometry3d/ISCCurve3d.h"

namespace Geometry
{
    class GEOMETRY_API SCTransformedCurve3d final : public ISCCurve3d
    {
    public:
        SCTransformedCurve3d() = default;
        SCTransformedCurve3d(std::unique_ptr<ISCCurve3d> sourceCurve,
                             const SCIntervald& retainedRange,
                             const SCTransform3d& worldToLogical,
                             const SCCadGeometryTolerance& tolerance = {});
        SCTransformedCurve3d(const SCTransformedCurve3d& other);
        SCTransformedCurve3d& operator=(const SCTransformedCurve3d& other);
        SCTransformedCurve3d(SCTransformedCurve3d&&) noexcept = default;
        SCTransformedCurve3d& operator=(SCTransformedCurve3d&&) noexcept = default;

        [[nodiscard]] bool IsValid(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] SCIntervald ParameterRange() const override { return retainedRange_; }
        [[nodiscard]] bool IsClosed(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] bool IsPeriodic(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] SCPoint3d PointAt(double parameter) const override;
        [[nodiscard]] SCCurveEval3d Evaluate(double parameter, int derivativeOrder = 1) const override;
        [[nodiscard]] SCGeometryCurveBoundsResult3d BoundsWithStatus(
            const SCCadGeometryTolerance& tolerance = {}) const;
        [[nodiscard]] SCTransformedCurveEvaluationResult3d EvaluateWithStatus(
            double parameter, int derivativeOrder,
            const SCCadGeometryTolerance& tolerance = {}) const;
        [[nodiscard]] SCBox3d Bounds() const override;
        [[nodiscard]] std::unique_ptr<ISCCurve3d> Clone() const override;
        [[nodiscard]] const ISCCurve3d* SourceCurve() const { return source_.get(); }
        [[nodiscard]] const SCTransform3d& Transform() const { return transform_; }

    private:
        std::unique_ptr<ISCCurve3d> source_{};
        SCIntervald retainedRange_{};
        SCTransform3d transform_{};
        SCCadGeometryTolerance tolerance_{};
    };

    [[nodiscard]] GEOMETRY_API SCTransformCurveParameterRangeResult3d TransformCurveParameterRangeWithStatus(
        const ISCCurve3d& sourceCurve, const SCIntervald& retainedRange,
        const SCTransform3d& worldToLogical,
        const SCCadGeometryTolerance& tolerance = {});
}
