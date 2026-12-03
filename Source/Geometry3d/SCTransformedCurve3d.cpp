#include "Geometry3d/SCTransformedCurve3d.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"

#include <cmath>
#include <limits>

namespace Geometry
{
    namespace
    {
        [[nodiscard]] SCGeometryEvidenceStatus Evidence(SCGeometryFailureReason reason=SCGeometryFailureReason::None)
        { SCGeometryEvidenceStatus e{}; e.region=SCGeometryEvidenceState::Verified; e.reasons=reason; return e; }
        [[nodiscard]] SCPoint3d InvalidPoint() { const double n=std::numeric_limits<double>::quiet_NaN(); return {n,n,n}; }
        [[nodiscard]] bool IsFiniteTransform(const SCTransform3d& transform)
        {
            const double values[]{transform.linear.m00, transform.linear.m01, transform.linear.m02,
                transform.linear.m10, transform.linear.m11, transform.linear.m12,
                transform.linear.m20, transform.linear.m21, transform.linear.m22,
                transform.translation.x, transform.translation.y, transform.translation.z};
            for (double value : values)
                if (!std::isfinite(value)) return false;
            return true;
        }

        [[nodiscard]] bool HasNonFiniteCurveData(const ISCCurve3d& curve)
        {
            if (const auto* transformed = dynamic_cast<const SCTransformedCurve3d*>(&curve))
                return !IsFiniteTransform(transformed->Transform()) ||
                    (transformed->SourceCurve() && HasNonFiniteCurveData(*transformed->SourceCurve()));
            if (const auto* cad = dynamic_cast<const SCCadCurve3d*>(&curve))
            {
                if (!cad->SourceCurve()) return false;
                SCArcSegment3d arc{};
                if (cad->TryGetArcSegment(arc))
                    return !arc.center.IsValid() || !arc.unitNormal.IsValid() || !arc.startRadialUnit.IsValid() ||
                        !std::isfinite(arc.radius) || !std::isfinite(arc.signedSweepRad);
                return HasNonFiniteCurveData(*cad->SourceCurve());
            }
            if (const auto* conic = dynamic_cast<const SCAffineConic3d*>(&curve))
                return !conic->Center().IsValid() || !conic->AxisU().IsValid() || !conic->AxisV().IsValid() ||
                    !std::isfinite(conic->StartAngle()) || !std::isfinite(conic->SweepAngle()) ||
                    !std::isfinite(conic->ParameterRange().min) || !std::isfinite(conic->ParameterRange().max);
            if (const auto* nurbs = dynamic_cast<const SCNurbsCurve3d*>(&curve))
            {
                for (const auto& point : nurbs->ControlPoints())
                    if (!point.IsValid()) return true;
                for (double weight : nurbs->Weights())
                    if (!std::isfinite(weight)) return true;
                for (double knot : nurbs->Knots())
                    if (!std::isfinite(knot)) return true;
                return false;
            }
            if (const auto* line = dynamic_cast<const SCLineCurve3d*>(&curve))
            {
                const auto& sourceLine = line->Line();
                return !sourceLine.origin.IsValid() || !sourceLine.direction.IsValid() ||
                    !std::isfinite(line->ParameterRange().min) || !std::isfinite(line->ParameterRange().max);
            }
            return false;
        }

        [[nodiscard]] SCTransformedCurveEvaluationResult3d EvaluateCadCurveWithStatus(
            const ISCCurve3d& curve, double parameter, int derivativeOrder,
            const SCCadGeometryTolerance& tolerance)
        {
            SCTransformedCurveEvaluationResult3d result{};
            result.evidence = Evidence();
            if (const auto* transformed = dynamic_cast<const SCTransformedCurve3d*>(&curve))
                return transformed->EvaluateWithStatus(parameter, derivativeOrder, tolerance);
            if (const auto* cad = dynamic_cast<const SCCadCurve3d*>(&curve))
            {
                if (cad->SourceCurve())
                    return EvaluateCadCurveWithStatus(*cad->SourceCurve(), parameter, derivativeOrder, tolerance);
                result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
                return result;
            }
            if (const auto* conic = dynamic_cast<const SCAffineConic3d*>(&curve))
            {
                const auto evaluation = conic->EvaluateWithStatus(parameter, derivativeOrder, tolerance);
                result.state = evaluation.state;
                result.payloadValid = evaluation.payloadValid;
                result.payload = evaluation.payload;
                result.evidence = evaluation.evidence;
                return result;
            }
            if (const auto* nurbs = dynamic_cast<const SCNurbsCurve3d*>(&curve))
            {
                const auto normalized = nurbs->NormalizeParameter(parameter, tolerance);
                if (normalized.state != SCGeometryOperationState::HasResult || !normalized.payloadValid)
                {
                    result.state = normalized.state;
                    result.evidence = normalized.evidence;
                    return result;
                }
                parameter = normalized.payload.parameter;
            }
            const SCCurveEval3d evaluation = curve.Evaluate(parameter, derivativeOrder);
            if (!evaluation.IsValid())
            {
                result.state = SCGeometryOperationState::Unknown;
                result.evidence.reasons = SCGeometryFailureReason::EvaluationUnavailable;
                return result;
            }
            result.state = SCGeometryOperationState::HasResult;
            result.payloadValid = true;
            result.payload = evaluation;
            result.evidence.reasons = SCGeometryFailureReason::None;
            return result;
        }

        [[nodiscard]] bool PeriodicContractAllows(const ISCCurve3d& source,
            const SCCadGeometryTolerance& tolerance, SCGeometryOperationState& state,
            SCGeometryFailureReason& reason)
        {
            const ISCCurve3d* current=&source;
            while(current)
            {
                if(const auto* transformed=dynamic_cast<const SCTransformedCurve3d*>(current))current=transformed->SourceCurve();
                else if(const auto* cad=dynamic_cast<const SCCadCurve3d*>(current))current=cad->SourceCurve();
                else break;
            }
            const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(current);
            if(!nurbs||!nurbs->IsPeriodic())return true;
            const auto contract=nurbs->ValidatePeriodicContract(tolerance);
            if(contract.state!=SCGeometryOperationState::HasResult||!contract.payloadValid)
            {state=contract.state;reason=contract.evidence.reasons;return false;}
            if(!contract.payload.valid)
            {state=SCGeometryOperationState::InvalidInput;reason=SCGeometryFailureReason::PeriodicContractInvalid;return false;}
            return true;
        }
    }

    SCTransformedCurve3d::SCTransformedCurve3d(std::unique_ptr<ISCCurve3d> source,
        const SCIntervald& range,const SCTransform3d& transform,const SCCadGeometryTolerance& tolerance)
        : source_(std::move(source)),retainedRange_(range),transform_(transform),tolerance_(tolerance)
    {
        if (!IsValid(tolerance.geometry)) { source_.reset(); retainedRange_={}; }
    }
    SCTransformedCurve3d::SCTransformedCurve3d(const SCTransformedCurve3d& o)
        : source_(o.source_?o.source_->Clone():nullptr),retainedRange_(o.retainedRange_),transform_(o.transform_),tolerance_(o.tolerance_) {}
    SCTransformedCurve3d& SCTransformedCurve3d::operator=(const SCTransformedCurve3d& o)
    { if(this!=&o){source_=o.source_?o.source_->Clone():nullptr;retainedRange_=o.retainedRange_;transform_=o.transform_;tolerance_=o.tolerance_;} return *this; }
    bool SCTransformedCurve3d::IsValid(const SCGeometryTolerance3d& t) const
    { return source_ && t.IsValid() && tolerance_.IsValid() && source_->IsValid(t) && retainedRange_.IsValid() &&
        source_->ParameterRange().IsValid() && retainedRange_.min>=source_->StartParameter() &&
        retainedRange_.max<=source_->EndParameter() && transform_.IsValid(); }
    bool SCTransformedCurve3d::IsClosed(const SCGeometryTolerance3d& t) const
    { return IsValid(t) && transform_.Apply(source_->PointAt(retainedRange_.min)).AlmostEquals(transform_.Apply(source_->PointAt(retainedRange_.max)),t.distanceEpsilon); }
    bool SCTransformedCurve3d::IsPeriodic(const SCGeometryTolerance3d& t) const
    {
        if(!IsValid(t)||retainedRange_.min!=source_->StartParameter()||retainedRange_.max!=source_->EndParameter())return false;
        SCCadGeometryTolerance cadTolerance{};
        cadTolerance.geometry = t;
        if(const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(source_.get()))
        { const auto contract=nurbs->ValidatePeriodicContract(cadTolerance);return contract.state==SCGeometryOperationState::HasResult&&contract.payloadValid&&contract.payload.valid; }
        if(const auto* cad=dynamic_cast<const SCCadCurve3d*>(source_.get()))
        { const auto* nested=dynamic_cast<const SCNurbsCurve3d*>(cad->SourceCurve());if(nested){const auto contract=nested->ValidatePeriodicContract(cadTolerance);return contract.state==SCGeometryOperationState::HasResult&&contract.payloadValid&&contract.payload.valid;} }
        return source_->IsPeriodic(t);
    }
    SCPoint3d SCTransformedCurve3d::PointAt(double p) const
    { const auto result=EvaluateWithStatus(p,0,tolerance_);return result.payloadValid?result.payload.point:InvalidPoint(); }
    SCCurveEval3d SCTransformedCurve3d::Evaluate(double p,int order) const
    { auto r=EvaluateWithStatus(p,order,tolerance_); if(r.payloadValid)return r.payload; SCCurveEval3d e{};e.point=InvalidPoint();return e; }
    SCTransformedCurveEvaluationResult3d SCTransformedCurve3d::EvaluateWithStatus(
        double parameter, int derivativeOrder, const SCCadGeometryTolerance& tolerance) const
    {
        SCTransformedCurveEvaluationResult3d result{};
        result.evidence = Evidence();
        if (!tolerance.IsValid() || !IsValid(tolerance.geometry) || derivativeOrder < 0 || derivativeOrder > 2)
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }
        if (!std::isfinite(parameter))
        {
            result.evidence.reasons = SCGeometryFailureReason::NonFinite;
            return result;
        }
        if (parameter < retainedRange_.min || parameter > retainedRange_.max)
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
            return result;
        }

        const auto sourceEvaluation = EvaluateCadCurveWithStatus(
            *source_, parameter, derivativeOrder, tolerance);
        if (sourceEvaluation.state != SCGeometryOperationState::HasResult || !sourceEvaluation.payloadValid)
        {
            result.state = sourceEvaluation.state;
            result.evidence = sourceEvaluation.evidence;
            return result;
        }
        result.payload = sourceEvaluation.payload;
        result.payload.point = transform_.Apply(sourceEvaluation.payload.point);
        if (derivativeOrder > 0)
            result.payload.firstDerivative = transform_.Apply(sourceEvaluation.payload.firstDerivative);
        if (derivativeOrder > 1)
            result.payload.secondDerivative = transform_.Apply(sourceEvaluation.payload.secondDerivative);
        if (!result.payload.IsValid())
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }
        result.state = SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.evidence = sourceEvaluation.evidence;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }

    SCBox3d SCTransformedCurve3d::Bounds() const { auto r=BoundsWithStatus(tolerance_);return r.state==SCGeometryOperationState::HasResult&&r.payloadValid?r.payload.box:SCBox3d{}; }
    std::unique_ptr<ISCCurve3d> SCTransformedCurve3d::Clone() const{return std::make_unique<SCTransformedCurve3d>(*this);}
    SCTransformCurveParameterRangeResult3d TransformCurveParameterRangeWithStatus(const ISCCurve3d& source,const SCIntervald& range,const SCTransform3d& transform,const SCCadGeometryTolerance& tol)
    {
        SCTransformCurveParameterRangeResult3d r{};r.evidence=Evidence();
        if (!tol.IsValid())
        {
            r.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return r;
        }
        if (!range.IsValid())
        {
            r.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
            return r;
        }
        if (!transform.IsValid())
        {
            r.evidence.reasons = SCGeometryFailureReason::NonFinite;
            return r;
        }
        if (!PeriodicContractAllows(source, tol, r.state, r.evidence.reasons)) return r;
        if (!source.IsValid(tol.geometry))
        {
            r.evidence.reasons = HasNonFiniteCurveData(source)
                ? SCGeometryFailureReason::NonFinite : SCGeometryFailureReason::InvalidInput;
            return r;
        }
        if (range.min < source.StartParameter() || range.max > source.EndParameter())
        {
            r.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
            return r;
        }
        auto clone = source.Clone();
        if (!clone || !clone->IsValid(tol.geometry))
        {
            r.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return r;
        }
        auto view = std::make_shared<SCTransformedCurve3d>(std::move(clone), range, transform, tol);
        if (!view->IsValid(tol.geometry))
        {
            r.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return r;
        }
        r.state=SCGeometryOperationState::HasResult;r.payloadValid=true;r.payload.curve=view;r.payload.parameterRange=range;r.evidence.reasons=SCGeometryFailureReason::None;return r;
    }
}
