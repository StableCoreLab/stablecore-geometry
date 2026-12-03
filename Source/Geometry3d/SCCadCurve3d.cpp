#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace Geometry
{
    namespace
    {
        class ArcCurveAdapter final : public ISCCurve3d
        {
        public:
            ArcCurveAdapter(SCArcSegment3d arc, SCIntervald range) : arc_(arc), range_(range) {}
            bool IsValid(const SCGeometryTolerance3d& t = {}) const override
            {
                const double normalLength = arc_.unitNormal.Length();
                const double radialLength = arc_.startRadialUnit.Length();
                return t.IsValid() && range_.IsValid() && arc_.center.IsValid() && arc_.unitNormal.IsValid() &&
                    arc_.startRadialUnit.IsValid() && std::isfinite(arc_.radius) && arc_.radius > t.distanceEpsilon &&
                    std::isfinite(arc_.signedSweepRad) && arc_.signedSweepRad != 0.0 &&
                    std::isfinite(normalLength) && std::isfinite(radialLength) &&
                    std::abs(normalLength - 1.0) <= t.angleEpsilon &&
                    std::abs(radialLength - 1.0) <= t.angleEpsilon &&
                    std::abs(Dot(arc_.unitNormal, arc_.startRadialUnit)) <= t.angleEpsilon;
            }
            SCIntervald ParameterRange() const override { return range_; }
            bool IsClosed(const SCGeometryTolerance3d& t = {}) const override
            { return IsValid(t) && PointAt(range_.min).AlmostEquals(PointAt(range_.max), t.distanceEpsilon); }
            bool IsPeriodic(const SCGeometryTolerance3d&) const override { return false; }
            SCPoint3d PointAt(double parameter) const override
            {
                double u = 0.0;
                const double span = range_.max - range_.min;
                if (!std::isfinite(parameter) || !range_.Contains(parameter, 0.0) ||
                    (span == 0.0 && parameter != range_.min)) return InvalidPoint();
                if (span != 0.0) u = (parameter - range_.min) / span;
                const double angle = arc_.signedSweepRad * u;
                const SCVector3d v = Cross(arc_.unitNormal, arc_.startRadialUnit);
                return arc_.center + (arc_.startRadialUnit * std::cos(angle) + v * std::sin(angle)) * arc_.radius;
            }
            SCCurveEval3d Evaluate(double parameter, int order = 1) const override
            {
                order = std::clamp(order, 0, 2);
                SCCurveEval3d e{}; e.point=PointAt(parameter); e.derivativeOrder=order;
                const double span=range_.max-range_.min;
                if(order>0 && span!=0.0 && e.point.IsValid()) {
                    double u=(parameter-range_.min)/span, angle=arc_.signedSweepRad*u;
                    auto v=Cross(arc_.unitNormal,arc_.startRadialUnit);
                    e.firstDerivative=(v*std::cos(angle)-arc_.startRadialUnit*std::sin(angle))*(arc_.radius*arc_.signedSweepRad/span);
                    if(order>1) e.secondDerivative=(arc_.startRadialUnit*std::cos(angle)+v*std::sin(angle))*(-arc_.radius*arc_.signedSweepRad*arc_.signedSweepRad/(span*span));
                }
                return e;
            }
            SCBox3d Bounds() const override { return {}; }
            std::unique_ptr<ISCCurve3d> Clone() const override { return std::make_unique<ArcCurveAdapter>(*this); }
            const SCArcSegment3d& Arc() const { return arc_; }
        private:
            static SCPoint3d InvalidPoint() { double n=std::numeric_limits<double>::quiet_NaN(); return {n,n,n}; }
            SCArcSegment3d arc_{}; SCIntervald range_{};
        };
    }

    SCCadCurve3d::SCCadCurve3d(const SCCadCurve3d& other)
        : source_(other.source_ ? other.source_->Clone() : nullptr) {}

    SCCadCurve3d& SCCadCurve3d::operator=(const SCCadCurve3d& other)
    {
        if (this != &other) source_ = other.source_ ? other.source_->Clone() : nullptr;
        return *this;
    }

    SCCadCurve3d SCCadCurve3d::FromLineCurve(const SCLineCurve3d& curve)
    { return curve.IsValid() ? SCCadCurve3d(curve.Clone()) : SCCadCurve3d{}; }

    SCCadCurve3d SCCadCurve3d::FromArcSegment(const SCArcSegment3d& arc, SCIntervald range)
    {
        auto adapter=std::make_unique<ArcCurveAdapter>(arc,range);
        return adapter->IsValid() ? SCCadCurve3d(std::move(adapter)) : SCCadCurve3d{};
    }

    SCCadCurve3d SCCadCurve3d::FromAffineConic(const SCAffineConic3d& conic)
    { return conic.IsValid() ? SCCadCurve3d(conic.Clone()) : SCCadCurve3d{}; }

    SCCadCurve3d SCCadCurve3d::FromNurbs(const SCNurbsCurve3d& curve)
    { return curve.IsValid() ? SCCadCurve3d(curve.Clone()) : SCCadCurve3d{}; }

    bool SCCadCurve3d::IsValid(const SCGeometryTolerance3d& tolerance) const
    {
        if(!source_||!source_->IsValid(tolerance))return false;
        if(const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(source_.get());nurbs&&nurbs->IsPeriodic(tolerance))
        { SCCadGeometryTolerance cadTolerance{};cadTolerance.geometry=tolerance;const auto contract=nurbs->ValidatePeriodicContract(cadTolerance);return contract.state==SCGeometryOperationState::HasResult&&contract.payloadValid&&contract.payload.valid; }
        return true;
    }
    SCIntervald SCCadCurve3d::ParameterRange() const { return source_ ? source_->ParameterRange() : SCIntervald{}; }
    bool SCCadCurve3d::IsClosed(const SCGeometryTolerance3d& tolerance) const
    { return IsValid(tolerance) && source_->IsClosed(tolerance); }
    bool SCCadCurve3d::IsPeriodic(const SCGeometryTolerance3d& tolerance) const
    {
        if(!IsValid(tolerance))return false;
        if(const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(source_.get()))
        { SCCadGeometryTolerance cadTolerance{};cadTolerance.geometry=tolerance;const auto contract=nurbs->ValidatePeriodicContract(cadTolerance);return contract.state==SCGeometryOperationState::HasResult&&contract.payloadValid&&contract.payload.valid; }
        return source_->IsPeriodic(tolerance);
    }
    SCPoint3d SCCadCurve3d::PointAt(double parameter) const
    {
        if(!source_)return {NAN,NAN,NAN};
        if(const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(source_.get()))
        { const auto normalized=nurbs->NormalizeParameter(parameter);if(!normalized.payloadValid)return {NAN,NAN,NAN};return nurbs->PointAt(normalized.payload.parameter); }
        return source_->PointAt(parameter);
    }
    SCCurveEval3d SCCadCurve3d::Evaluate(double parameter, int derivativeOrder) const
    {
        if(!source_)return SCCurveEval3d{SCPoint3d{NAN,NAN,NAN},{},{},0};
        if(const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(source_.get()))
        { const auto normalized=nurbs->NormalizeParameter(parameter);if(!normalized.payloadValid)return SCCurveEval3d{SCPoint3d{NAN,NAN,NAN},{},{},0};return nurbs->Evaluate(normalized.payload.parameter,derivativeOrder); }
        return source_->Evaluate(parameter,derivativeOrder);
    }
    SCBox3d SCCadCurve3d::Bounds() const { return source_ ? source_->Bounds() : SCBox3d{}; }
    std::unique_ptr<ISCCurve3d> SCCadCurve3d::Clone() const { return std::make_unique<SCCadCurve3d>(*this); }
    bool SCCadCurve3d::TryGetArcSegment(SCArcSegment3d& arc) const
    {
        const auto* adapter=dynamic_cast<const ArcCurveAdapter*>(source_.get());
        if(!adapter)return false;
        arc=adapter->Arc();
        return true;
    }
}
