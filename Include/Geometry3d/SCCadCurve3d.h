#pragma once

#include "Export/GeometryExport.h"
#include "Geometry3d/ISCCurve3d.h"
#include "Types/Geometry3d/SCArcSegment3d.h"

namespace Geometry
{
    class SCLineCurve3d;
    class SCNurbsCurve3d;
    class SCAffineConic3d;

    class GEOMETRY_API SCCadCurve3d final : public ISCCurve3d
    {
    public:
        SCCadCurve3d() = default;
        SCCadCurve3d(const SCCadCurve3d& other);
        SCCadCurve3d& operator=(const SCCadCurve3d& other);
        SCCadCurve3d(SCCadCurve3d&&) noexcept = default;
        SCCadCurve3d& operator=(SCCadCurve3d&&) noexcept = default;
        ~SCCadCurve3d() override = default;

        [[nodiscard]] static SCCadCurve3d FromLineCurve(const SCLineCurve3d& curve);
        [[nodiscard]] static SCCadCurve3d FromArcSegment(
            const SCArcSegment3d& arc, SCIntervald parameterRange = {0.0, 1.0});
        [[nodiscard]] static SCCadCurve3d FromAffineConic(const SCAffineConic3d& conic);
        [[nodiscard]] static SCCadCurve3d FromNurbs(const SCNurbsCurve3d& curve);

        [[nodiscard]] bool IsValid(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] SCIntervald ParameterRange() const override;
        [[nodiscard]] bool IsClosed(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] bool IsPeriodic(const SCGeometryTolerance3d& tolerance = {}) const override;
        [[nodiscard]] SCPoint3d PointAt(double parameter) const override;
        [[nodiscard]] SCCurveEval3d Evaluate(double parameter, int derivativeOrder = 1) const override;
        [[nodiscard]] SCBox3d Bounds() const override;
        [[nodiscard]] std::unique_ptr<ISCCurve3d> Clone() const override;
        [[nodiscard]] const ISCCurve3d* SourceCurve() const { return source_.get(); }
        [[nodiscard]] bool TryGetArcSegment(SCArcSegment3d& arc) const;

    private:
        explicit SCCadCurve3d(std::unique_ptr<ISCCurve3d> source) : source_(std::move(source)) {}
        std::unique_ptr<ISCCurve3d> source_{};
    };
}
