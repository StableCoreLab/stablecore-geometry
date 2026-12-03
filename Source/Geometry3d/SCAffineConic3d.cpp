#include "Geometry3d/SCAffineConic3d.h"
#include "../Detail/AffineConicNumerics.h"
#include "../Detail/TransformNumerics.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace Geometry
{
    namespace
    {
        [[nodiscard]] SCGeometryEvidenceStatus Evidence(SCGeometryFailureReason reason = SCGeometryFailureReason::None)
        {
            SCGeometryEvidenceStatus evidence{};
            evidence.region = SCGeometryEvidenceState::Verified;
            evidence.hit = SCGeometryEvidenceState::Verified;
            evidence.reasons = reason;
            return evidence;
        }

        [[nodiscard]] bool ValidCadTolerance(const SCCadGeometryTolerance& tolerance)
        {
            return tolerance.IsValid();
        }
    }

    SCAffineConic3d::SCAffineConic3d(const SCPoint3d& center, const SCVector3d& axisU,
                                     const SCVector3d& axisV, double startAngle,
                                     double sweepAngle, const SCIntervald& parameterRange)
        : center_(center), axisU_(axisU), axisV_(axisV), startAngle_(startAngle), sweepAngle_(sweepAngle),
          parameterRange_(parameterRange)
    {
        if (!IsValid())
        {
            center_ = {};
            axisU_ = {};
            axisV_ = {};
            startAngle_ = 0.0;
            sweepAngle_ = 0.0;
            parameterRange_ = {};
        }
    }

    bool SCAffineConic3d::IsValid(const SCGeometryTolerance3d& tolerance) const
    {
        return tolerance.IsValid() && center_.IsValid() && axisU_.IsValid() && axisV_.IsValid() &&
               std::isfinite(startAngle_) && std::isfinite(sweepAngle_) && parameterRange_.IsValid() &&
               Detail::LinearlyIndependent(axisU_, axisV_, 0.0);
    }

    bool SCAffineConic3d::IsClosed(const SCGeometryTolerance3d& tolerance) const
    {
        return IsValid(tolerance) && std::abs(std::remainder(sweepAngle_, 2.0 * std::numbers::pi)) <= tolerance.angleEpsilon;
    }

    bool SCAffineConic3d::IsPeriodic(const SCGeometryTolerance3d& tolerance) const
    {
        return IsValid(tolerance) && parameterRange_.Length() > 0.0 &&
               std::abs(std::remainder(sweepAngle_, 2.0 * std::numbers::pi)) == 0.0;
    }

    SCAffineConicEvaluationResult3d SCAffineConic3d::EvaluateWithStatus(
        double parameter, int derivativeOrder, const SCCadGeometryTolerance& tolerance) const
    {
        SCAffineConicEvaluationResult3d result{};
        result.evidence = Evidence();
        if (!ValidCadTolerance(tolerance) || !IsValid(tolerance.geometry))
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }
        if (!std::isfinite(parameter))
        {
            result.evidence.reasons = SCGeometryFailureReason::NonFinite;
            return result;
        }
        if (!parameterRange_.Contains(parameter, 0.0))
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
            return result;
        }
        if (derivativeOrder < 0 || derivativeOrder > 2)
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }

        double unit = 0.0;
        if (!Detail::StableUnit(parameterRange_, parameter, unit))
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
            return result;
        }
        const double c0 = std::cos(startAngle_);
        const double s0 = std::sin(startAngle_);
        if (!std::isfinite(c0) || !std::isfinite(s0))
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::NoProof;
            return result;
        }
        const SCVector3d a = axisU_ * c0 + axisV_ * s0;
        const SCVector3d b = axisV_ * c0 - axisU_ * s0;
        Detail::AffineConicPhase phase{};
        if (!Detail::EvaluatePhase(sweepAngle_, unit, phase))
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }
        const SCVector3d radial = a * phase.cosDelta + b * phase.sinDelta;
        const SCPoint3d point = center_ + radial;
        const double span = parameterRange_.max - parameterRange_.min;
        SCVector3d first{};
        SCVector3d second{};
        if (span != 0.0)
        {
            const double omega = sweepAngle_ / span;
            if (!std::isfinite(omega))
            {
                result.state = SCGeometryOperationState::Unknown;
                result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                return result;
            }
            first = (b * phase.cosDelta - a * phase.sinDelta) * omega;
            if (derivativeOrder >= 2)
            {
                second = (radial * -1.0) * (omega * omega);
            }
        }
        result.payload.point = point;
        result.payload.derivativeOrder = derivativeOrder;
        result.payload.firstDerivative = first;
        result.payload.secondDerivative = second;
        if (!result.payload.IsValid())
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }
        result.state = SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }

    SCPoint3d SCAffineConic3d::PointAt(double parameter) const
    {
        const auto result = EvaluateWithStatus(parameter, 0, SCCadGeometryTolerance{});
        return result.payloadValid ? result.payload.point : Detail::InvalidPoint();
    }

    SCVector3d SCAffineConic3d::TangentAt(double parameter) const
    {
        const auto result = EvaluateWithStatus(parameter, 1, SCCadGeometryTolerance{});
        return result.payloadValid ? result.payload.firstDerivative : Detail::InvalidVector();
    }

    SCCurveEval3d SCAffineConic3d::Evaluate(double parameter, int derivativeOrder) const
    {
        const auto result = EvaluateWithStatus(parameter, derivativeOrder, SCCadGeometryTolerance{});
        if (result.payloadValid) return result.payload;
        SCCurveEval3d invalid{};
        invalid.point = Detail::InvalidPoint();
        return invalid;
    }

    SCBox3d SCAffineConic3d::Bounds() const
    {
        if (!IsValid()) return {};
        const SCVector3d extent{std::hypot(axisU_.x, axisV_.x), std::hypot(axisU_.y, axisV_.y),
                                std::hypot(axisU_.z, axisV_.z)};
        const SCPoint3d minimum{center_.x - extent.x, center_.y - extent.y, center_.z - extent.z};
        const SCPoint3d maximum{center_.x + extent.x, center_.y + extent.y, center_.z + extent.z};
        return minimum.IsValid() && maximum.IsValid() ? SCBox3d::FromMinMax(minimum, maximum) : SCBox3d{};
    }

    std::unique_ptr<ISCCurve3d> SCAffineConic3d::Clone() const
    {
        return std::make_unique<SCAffineConic3d>(*this);
    }

    SCAffineConicTransformResult3d TransformAffineConicWithStatus(
        const SCAffineConic3d& conic, const SCTransform3d& transform,
        const SCCadGeometryTolerance& tolerance)
    {
        SCAffineConicTransformResult3d result{};
        result.evidence = Evidence();
        if (!tolerance.IsValid() || !conic.IsValid(tolerance.geometry) || !transform.IsValid())
        {
            result.evidence.reasons = !tolerance.IsValid() ? SCGeometryFailureReason::InvalidInput :
                SCGeometryFailureReason::NonFinite;
            return result;
        }
        const Detail::TransformRank3d rank = Detail::VerifyTransformRank3d(transform.linear);
        if (rank == Detail::TransformRank3d::Singular)
        {
            result.evidence.reasons = SCGeometryFailureReason::SingularTransform;
            return result;
        }
        if (rank == Detail::TransformRank3d::Unknown)
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::NoProof;
            return result;
        }
        const SCAffineConic3d transformed(transform.Apply(conic.Center()), transform.Apply(conic.AxisU()),
                                          transform.Apply(conic.AxisV()), conic.StartAngle(), conic.SweepAngle(),
                                          conic.ParameterRange());
        if (!transformed.IsValid(tolerance.geometry))
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }
        result.state = SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.payload = transformed;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }
}

