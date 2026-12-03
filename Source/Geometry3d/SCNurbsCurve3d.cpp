#include "Geometry3d/SCNurbsCurve3d.h"
#include "../Detail/NurbsBasis.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdint>

namespace Geometry
{
    bool SCNurbsCurve3d::IsValid(const SCGeometryTolerance3d& tolerance) const
    {
        if (!tolerance.IsValid() || !Detail::ValidKnots(knots_, controlPoints_.size(), degree_) ||
            weights_.size() != controlPoints_.size())
        {
            return false;
        }

        for (const SCPoint3d& point : controlPoints_)
        {
            if (!point.IsValid())
            {
                return false;
            }
        }

        for (double weight : weights_)
        {
            if (!std::isfinite(weight) || weight <= 0.0)
            {
                return false;
            }
        }

        return true;
    }

    SCCurveEval3d SCNurbsCurve3d::Evaluate(double parameter, int derivativeOrder) const
    {
        derivativeOrder = std::clamp(derivativeOrder, 0, 2);
        SCCurveEval3d eval{};
        eval.point.x=std::numeric_limits<double>::quiet_NaN();
        eval.derivativeOrder = derivativeOrder;
        if (!IsValid() || !std::isfinite(parameter))
        {
            return eval;
        }
        return Detail::EvaluateValidatedNurbsCurve(*this, parameter, derivativeOrder);
    }

    SCCadGeometryValidationResult SCNurbsCurve3d::ValidatePeriodicContract(
        const SCCadGeometryTolerance& tolerance) const
    {
        SCCadGeometryValidationResult result{};
        result.evidence.region = SCGeometryEvidenceState::Verified;
        if (!tolerance.IsValid())
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }
        if (!IsValid(tolerance.geometry))
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }
        result.state = SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.payload.valid = true;
        result.payload.issue = SCCadGeometryValidationIssue::None;
        result.evidence.reasons = SCGeometryFailureReason::None;
        if (!periodic_)
            return result;

        const SCIntervald range = ParameterRange();
        const double period = range.max - range.min;
        if (!range.IsValid() || !std::isfinite(period) || period <= 0.0)
        {
            result.payload.valid = false;
            result.payload.issue = SCCadGeometryValidationIssue::PeriodicContractInvalid;
            result.evidence.reasons = SCGeometryFailureReason::PeriodicContractInvalid;
            return result;
        }
        const std::size_t controlCount = controlPoints_.size();
        const std::size_t degree = static_cast<std::size_t>(degree_);
        if (degree == 0 || controlCount <= degree)
        {
            result.payload.valid = false;
            result.payload.issue = SCCadGeometryValidationIssue::PeriodicContractInvalid;
            result.evidence.reasons = SCGeometryFailureReason::PeriodicContractInvalid;
            return result;
        }
        const std::size_t cyclicShift = controlCount - degree;
        for (std::size_t i = 0; i <= degree; ++i)
        {
            const std::size_t shifted = i + cyclicShift;
            if (shifted >= knots_.size() ||
                std::abs((knots_[shifted] - knots_[i]) - period) > tolerance.geometry.parameterEpsilon)
            {
                result.payload.valid = false;
                result.payload.issue = SCCadGeometryValidationIssue::PeriodicContractInvalid;
                result.payload.location.knotIndex = i;
                result.evidence.reasons = SCGeometryFailureReason::PeriodicContractInvalid;
                return result;
            }
        }
        for (std::size_t i = 0; i < degree; ++i)
        {
            const std::size_t shifted = i + cyclicShift;
            const SCVector3d delta = controlPoints_[shifted] - controlPoints_[i];
            const double weightScale = std::max({1.0, std::abs(weights_[i]), std::abs(weights_[shifted])});
            if (!delta.IsValid() || delta.Length() > tolerance.geometry.distanceEpsilon ||
                std::abs(weights_[shifted] - weights_[i]) > tolerance.relativeSingularValueEpsilon * weightScale)
            {
                result.payload.valid = false;
                result.payload.issue = SCCadGeometryValidationIssue::PeriodicContractInvalid;
                result.payload.location.controlPointIndex = i;
                result.evidence.reasons = SCGeometryFailureReason::PeriodicContractInvalid;
                return result;
            }
        }

        const auto first = Evaluate(range.min, std::min(degree_, 2));
        const auto last = Evaluate(range.max, std::min(degree_, 2));
        if (!first.IsValid() || !last.IsValid())
        {
            result.state = SCGeometryOperationState::Unknown;
            result.payloadValid = false;
            result.evidence.reasons = SCGeometryFailureReason::NoProof;
            return result;
        }
        bool matches = first.point.AlmostEquals(last.point, tolerance.geometry.distanceEpsilon);
        if (degree_ >= 1)
        {
            const double scale = std::max({1.0, first.firstDerivative.Length(), last.firstDerivative.Length()});
            const double derivativeDifference = (first.firstDerivative - last.firstDerivative).Length();
            matches = matches && std::isfinite(scale) && std::isfinite(derivativeDifference) &&
                      derivativeDifference <= tolerance.relativeSingularValueEpsilon * scale;
        }
        if (degree_ >= 2)
        {
            const double scale = std::max({1.0, first.secondDerivative.Length(), last.secondDerivative.Length()});
            const double derivativeDifference = (first.secondDerivative - last.secondDerivative).Length();
            matches = matches && std::isfinite(scale) && std::isfinite(derivativeDifference) &&
                      derivativeDifference <= tolerance.relativeSingularValueEpsilon * scale;
        }
        if (!matches)
        {
            result.payload.valid = false;
            result.payload.issue = SCCadGeometryValidationIssue::PeriodicContractInvalid;
            result.evidence.reasons = SCGeometryFailureReason::PeriodicContractInvalid;
        }
        return result;
    }

    SCNurbsParameterResult SCNurbsCurve3d::NormalizeParameter(
        double parameter, const SCCadGeometryTolerance& tolerance) const
    {
        SCNurbsParameterResult result{};
        result.evidence.region = SCGeometryEvidenceState::Verified;
        if (!tolerance.IsValid() || !IsValid(tolerance.geometry) || !std::isfinite(parameter))
        {
            result.evidence.reasons = !std::isfinite(parameter) ? SCGeometryFailureReason::NonFinite :
                SCGeometryFailureReason::InvalidInput;
            return result;
        }
        const SCIntervald range = ParameterRange();
        if (!periodic_)
        {
            if (parameter < range.min || parameter > range.max)
            {
                result.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
                return result;
            }
            result.state = SCGeometryOperationState::HasResult;
            result.payloadValid = true;
            result.payload = {parameter, parameter, false, false};
            result.evidence.reasons = SCGeometryFailureReason::None;
            return result;
        }
        const auto contract = ValidatePeriodicContract(tolerance);
        if (contract.state != SCGeometryOperationState::HasResult || !contract.payloadValid)
        {
            result.state = contract.state;
            result.evidence.reasons = contract.evidence.reasons;
            return result;
        }
        if (!contract.payload.valid)
        {
            result.evidence.reasons = SCGeometryFailureReason::PeriodicContractInvalid;
            return result;
        }
        const double period = range.max - range.min;
        if (!std::isfinite(period) || period <= 0.0)
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
            return result;
        }
        double normalized = parameter;
        if (parameter == range.max)
            normalized = range.min;
        else if (parameter < range.min || parameter > range.max)
        {
            const double quotient = (parameter - range.min) / period;
            if (!std::isfinite(quotient) || std::abs(quotient) > 4503599627370496.0)
            {
                result.state = SCGeometryOperationState::Unknown;
                result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                return result;
            }
            double offset = std::fmod(parameter - range.min, period);
            if (offset < 0.0) offset += period;
            normalized = range.min + offset;
            if (normalized >= range.max) normalized = range.min;
        }
        result.state = SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.payload.inputParameter = parameter;
        result.payload.parameter = normalized;
        result.payload.wrapped = normalized != parameter;
        result.payload.canonicalEndpoint = normalized == range.min;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }

    namespace Detail
    {
        [[nodiscard]] SCCurveEval3d EvaluateValidatedNurbsCurve(const SCNurbsCurve3d& curve,
                                                                double parameter,
                                                                int derivativeOrder)
        {
            derivativeOrder = std::clamp(derivativeOrder, 0, 2);
            SCCurveEval3d eval{};
            eval.point.x=std::numeric_limits<double>::quiet_NaN();
            eval.derivativeOrder = derivativeOrder;
            if (!std::isfinite(parameter))
            {
                return eval;
            }
            const auto basis = EvaluateLocalNurbsBasis(
                curve.knots_, curve.controlPoints_.size(), curve.degree_, parameter);
            NurbsWeightedSum sum(curve.controlPoints_, curve.weights_, basis.value,
                                 basis.firstControlIndex, basis.value.size());
            for (std::size_t i = 0; i < basis.value.size(); ++i)
            {
                const std::size_t index = basis.firstControlIndex + i;
                sum.Add(curve.controlPoints_[index], curve.weights_[index], basis.value[i],
                        derivativeOrder >= 1 ? basis.first[i] : 0.0,
                        derivativeOrder >= 2 ? basis.second[i] : 0.0);
            }
            if (sum.weight <= 0.0 || !std::isfinite(sum.weight))
            {
                return eval;
            }
            const SCVector3d point = sum.Point();
            eval.point = SCPoint3d{point.x, point.y, point.z};
            if (derivativeOrder >= 1)
            {
                eval.firstDerivative = sum.First();
            }
            if (derivativeOrder >= 2)
            {
                eval.secondDerivative = sum.Second(eval.firstDerivative);
            }
            return eval;
        }
    }
}  // namespace Geometry
