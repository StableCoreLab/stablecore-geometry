#include "Core/Transform3d.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace Geometry
{
    namespace
    {
        SCVectorRotationResult3d InvalidRotation(SCGeometryFailureReason reason)
        {
            SCVectorRotationResult3d result{};
            result.state = SCGeometryOperationState::InvalidInput;
            result.payloadValid = false;
            result.evidence.reasons = reason;
            return result;
        }

        SCVectorRotationResult3d UnknownRotation(SCGeometryFailureReason reason)
        {
            SCVectorRotationResult3d result{};
            result.state = SCGeometryOperationState::Unknown;
            result.payloadValid = false;
            result.evidence.region = SCGeometryEvidenceState::Unknown;
            result.evidence.negativeCompleteness = SCGeometryEvidenceState::Unknown;
            result.evidence.reasons = reason;
            return result;
        }

        bool LengthWasPreserved(double originalLength, double rotatedLength,
                                const SCVectorRotationTolerance3d& tolerance)
        {
            if (!std::isfinite(originalLength) || !std::isfinite(rotatedLength)) return false;
            if (originalLength == 0.0) return rotatedLength == 0.0;

            const double machineBound = 64.0 * std::numeric_limits<double>::epsilon();
            if (originalLength <= 1.0)
            {
                const double absoluteError = std::abs(rotatedLength - originalLength);
                const double axisBound = 8.0 * tolerance.unitAxisEpsilon * originalLength;
                return std::isfinite(absoluteError) &&
                       absoluteError <= machineBound + axisBound;
            }

            const double relativeError = std::abs(rotatedLength / originalLength - 1.0);
            const double axisBound = 8.0 * tolerance.unitAxisEpsilon;
            return std::isfinite(relativeError) && relativeError <= machineBound + axisBound;
        }
    }

    SCVectorRotationResult3d RotateVectorAroundAxisWithStatus(
        const SCVector3d& vector,
        const SCVector3d& unitAxis,
        double angleRadians,
        const SCVectorRotationTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !vector.IsValid() || !unitAxis.IsValid() || !std::isfinite(angleRadians))
        {
            return InvalidRotation(SCGeometryFailureReason::InvalidInput);
        }

        const double axisLength = std::hypot(unitAxis.x, unitAxis.y, unitAxis.z);
        if (!std::isfinite(axisLength) || axisLength <= 0.0 ||
            std::abs(axisLength - 1.0) > tolerance.unitAxisEpsilon)
        {
            return InvalidRotation(SCGeometryFailureReason::InvalidNormal);
        }

        if (angleRadians == 0.0)
        {
            SCVectorRotationResult3d result{};
            result.state = SCGeometryOperationState::HasResult;
            result.payloadValid = true;
            result.payload = vector;
            result.evidence.region = SCGeometryEvidenceState::Verified;
            result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
            result.evidence.reasons = SCGeometryFailureReason::None;
            return result;
        }

        const double cosine = std::cos(angleRadians);
        const double sine = std::sin(angleRadians);
        const SCVector3d axis = unitAxis / axisLength;
        const SCVector3d cross = Cross(axis, vector);
        const double projection = Dot(axis, vector);
        if (!std::isfinite(cosine) || !std::isfinite(sine) || !cross.IsValid() || !std::isfinite(projection))
        {
            return UnknownRotation(SCGeometryFailureReason::Unrepresentable);
        }

        const double sineHalf = std::sin(angleRadians * 0.5);
        const double oneMinusCosine = 2.0 * sineHalf * sineHalf;
        if (!std::isfinite(sineHalf) || !std::isfinite(oneMinusCosine))
        {
            return UnknownRotation(SCGeometryFailureReason::Unrepresentable);
        }
        const SCVector3d rotated{
            vector.x * cosine + cross.x * sine + axis.x * projection * oneMinusCosine,
            vector.y * cosine + cross.y * sine + axis.y * projection * oneMinusCosine,
            vector.z * cosine + cross.z * sine + axis.z * projection * oneMinusCosine};
        if (!rotated.IsValid())
        {
            return UnknownRotation(SCGeometryFailureReason::Unrepresentable);
        }

        if (!LengthWasPreserved(vector.Length(), rotated.Length(), tolerance))
        {
            return UnknownRotation(SCGeometryFailureReason::NoProof);
        }

        SCVectorRotationResult3d result{};
        result.state = SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.payload = rotated;
        result.evidence.region = SCGeometryEvidenceState::Verified;
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }
}
