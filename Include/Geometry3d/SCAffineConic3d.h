#pragma once

#include "Export/GeometryExport.h"
#include "Types/Geometry3d/CadGeometryTypes3d.h"
#include "Geometry3d/ISCCurve3d.h"

namespace Geometry
{
    class GEOMETRY_API SCAffineConic3d : public ISCCurve3d
    {
    public:
        SCAffineConic3d() = default;
        SCAffineConic3d(const SCPoint3d& center, const SCVector3d& axisU,
                        const SCVector3d& axisV, double startAngle,
                        double sweepAngle, const SCIntervald& parameterRange);

        [[nodiscard]] bool IsValid(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] SCIntervald ParameterRange() const override { return parameterRange_; }
        [[nodiscard]] bool IsClosed(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] bool IsPeriodic(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] SCPoint3d PointAt(double parameter) const override;
        [[nodiscard]] SCVector3d TangentAt(double parameter) const;
        [[nodiscard]] SCCurveEval3d Evaluate(double parameter, int derivativeOrder = 1) const override;
        [[nodiscard]] SCAffineConicEvaluationResult3d EvaluateWithStatus(
            double parameter, int derivativeOrder,
            const SCCadGeometryTolerance& tolerance = {}) const;
        [[nodiscard]] SCBox3d Bounds() const override;
        [[nodiscard]] std::unique_ptr<ISCCurve3d> Clone() const override;

        [[nodiscard]] const SCPoint3d& Center() const { return center_; }
        [[nodiscard]] const SCVector3d& AxisU() const { return axisU_; }
        [[nodiscard]] const SCVector3d& AxisV() const { return axisV_; }
        [[nodiscard]] double StartAngle() const { return startAngle_; }
        [[nodiscard]] double SweepAngle() const { return sweepAngle_; }

    private:
        SCPoint3d center_{};
        SCVector3d axisU_{};
        SCVector3d axisV_{};
        double startAngle_{0.0};
        double sweepAngle_{0.0};
        SCIntervald parameterRange_{};
    };

    struct GEOMETRY_API SCAffineConicTransformResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCAffineConic3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    [[nodiscard]] GEOMETRY_API SCAffineConicTransformResult3d TransformAffineConicWithStatus(
        const SCAffineConic3d& conic, const SCTransform3d& transform,
        const SCCadGeometryTolerance& tolerance = {});
}
