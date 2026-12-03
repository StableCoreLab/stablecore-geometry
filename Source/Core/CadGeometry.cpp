#include "Core/CadGeometry.h"
#include "Core/Measure.h"
#include "Core/Sampling.h"
#include "Core/Validation.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "../Detail/NurbsBezier.h"
#include "../Detail/NurbsBernsteinRoots.h"
#include "../Detail/TransformNumerics.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Types/Geometry3d/SCMatrix3d.h"

#include <algorithm>
#include <cmath>

#include <limits>
#include <numbers>
#include <numeric>
#include <cstdint>
#include <functional>
#include <initializer_list>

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

        [[nodiscard]] bool Finite(double value) { return std::isfinite(value); }

        [[nodiscard]] std::optional<int> ExactBernsteinValueSign(
            const std::vector<Detail::TransformExpansion3d>& coefficients, double parameter)
        {
            if (coefficients.empty() || !Finite(parameter) || parameter < 0.0 || parameter > 1.0)
                return std::nullopt;
            const auto oneMinus = Detail::TransformExpansionAdd(
                {{1.0}, true}, Detail::TransformExpansionNegate({{parameter}, true}));
            if (!oneMinus.valid) return std::nullopt;
            auto work = coefficients;
            for (std::size_t remaining = work.size() - 1; remaining > 0; --remaining)
            {
                for (std::size_t index = 0; index < remaining; ++index)
                {
                    const auto left = Detail::TransformExpansionMultiply(work[index], oneMinus);
                    const auto right = Detail::TransformExpansionMultiply(
                        work[index + 1], {{parameter}, true});
                    work[index] = Detail::TransformExpansionAdd(left, right);
                    if (!work[index].valid) return std::nullopt;
                }
            }
            return Detail::TransformExpansionSign(work.front());
        }

        struct SCScalarInterval
        {
            double min{0.0};
            double max{0.0};
        };

        [[nodiscard]] bool DepthIntervalFromBox(const SCBox3d& box, const SCPoint3d& origin,
            const SCVector3d& direction, SCScalarInterval& depth)
        {
            if (!box.IsValid() || !origin.IsValid() || !direction.IsValid()) return false;
            const auto down = [](double value)
            { return std::nextafter(value, -std::numeric_limits<double>::infinity()); };
            const auto up = [](double value)
            { return std::nextafter(value, std::numeric_limits<double>::infinity()); };
            const double minimums[] = {box.MinPoint().x, box.MinPoint().y, box.MinPoint().z};
            const double maximums[] = {box.MaxPoint().x, box.MaxPoint().y, box.MaxPoint().z};
            const double origins[] = {origin.x, origin.y, origin.z};
            const double directions[] = {direction.x, direction.y, direction.z};
            SCScalarInterval sum{};
            for (int axis = 0; axis < 3; ++axis)
            {
                const double rawCoordinateMin = minimums[axis] - origins[axis];
                const double rawCoordinateMax = maximums[axis] - origins[axis];
                if (!Finite(rawCoordinateMin) || !Finite(rawCoordinateMax)) return false;
                const double coordinateMin = down(rawCoordinateMin);
                const double coordinateMax = up(rawCoordinateMax);
                double rawTermMin = 0.0, rawTermMax = 0.0;
                if (directions[axis] >= 0.0)
                {
                    rawTermMin = coordinateMin * directions[axis];
                    rawTermMax = coordinateMax * directions[axis];
                }
                else
                {
                    rawTermMin = coordinateMax * directions[axis];
                    rawTermMax = coordinateMin * directions[axis];
                }
                if (!Finite(rawTermMin) || !Finite(rawTermMax)) return false;
                const double termMin = down(rawTermMin);
                const double termMax = up(rawTermMax);
                const double rawSumMin = sum.min + termMin;
                const double rawSumMax = sum.max + termMax;
                if (!Finite(rawSumMin) || !Finite(rawSumMax)) return false;
                sum.min = down(rawSumMin);
                sum.max = up(rawSumMax);
                if (!Finite(sum.min) || !Finite(sum.max)) return false;
            }
            depth = sum;
            return true;
        }

        [[nodiscard]] SCBulgeArcResult3d Bulge3dFailure(SCGeometryFailureReason reason)
        {
            SCBulgeArcResult3d result{};
            result.evidence = Evidence(reason);
            return result;
        }

        [[nodiscard]] bool PeriodicContractAllows(const SCCadCurve3d& curve,
            const SCCadGeometryTolerance& tolerance, SCGeometryOperationState& state,
            SCGeometryFailureReason& reason)
        {
            const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(curve.SourceCurve());
            if(!nurbs||!nurbs->IsPeriodic())return true;
            const auto contract=nurbs->ValidatePeriodicContract(tolerance);
            if(contract.state!=SCGeometryOperationState::HasResult||!contract.payloadValid)
            { state=contract.state;reason=contract.evidence.reasons;return false; }
            if(!contract.payload.valid)
            { state=SCGeometryOperationState::InvalidInput;reason=SCGeometryFailureReason::PeriodicContractInvalid;return false; }
            return true;
        }

        [[nodiscard]] bool UnitVector(const SCVector3d& value, double epsilon, SCVector3d& normalized)
        {
            if (!value.IsValid()) return false;
            const double length = value.Length();
            if (!Finite(length) || length <= 0.0 || std::abs(length - 1.0) > epsilon) return false;
            normalized = value / length;
            return normalized.IsValid();
        }

        template <typename Result>
        void MarkSuccess(Result& result)
        {
            result.state = SCGeometryOperationState::HasResult;
            result.payloadValid = true;
            result.evidence = Evidence();
        }

        [[nodiscard]] SCCadGeometryValidationResult ValidationFailure(
            SCCadGeometryValidationIssue issue, SCGeometryFailureReason reason,
            SCCadGeometryValidationLocation location = {})
        {
            SCCadGeometryValidationResult result{};
            result.evidence = Evidence(reason);
            result.payload.issue = issue;
            result.payload.location = location;
            return result;
        }



        [[nodiscard]] SCCadGeometryValidationResult ValidationSuccess(bool valid,
                                                                        SCCadGeometryValidationIssue issue = SCCadGeometryValidationIssue::None,
                                                                        SCCadGeometryValidationLocation location = {})
        {
            SCCadGeometryValidationResult result{};
            result.state = SCGeometryOperationState::HasResult;
            result.payloadValid = true;
            result.payload.valid = valid;
            result.payload.issue = issue;
            result.payload.location = location;
            result.evidence = Evidence(valid ? SCGeometryFailureReason::None : SCGeometryFailureReason::InvalidInput);
            return result;
        }

        [[nodiscard]] SCCadGeometryValidationResult ValidationObjectFailure(
            SCCadGeometryValidationIssue issue, SCGeometryFailureReason reason,
            SCCadGeometryValidationLocation location = {})
        {
            auto result = ValidationSuccess(false, issue, location);
            result.evidence.reasons = reason;
            return result;
        }

        [[nodiscard]] std::optional<std::size_t> FirstNonFiniteCoordinate(
            std::initializer_list<double> coordinates)
        {
            std::size_t index = 0;
            for (const double coordinate : coordinates)
            {
                if (!Finite(coordinate)) return index;
                ++index;
            }
            return std::nullopt;
        }

        [[nodiscard]] SCCadGeometryValidationResult NonFiniteCoordinateFailure(std::size_t coordinateIndex)
        {
            SCCadGeometryValidationLocation location{};
            location.coordinateIndex = coordinateIndex;
            return ValidationObjectFailure(SCCadGeometryValidationIssue::NonFinite,
                                           SCGeometryFailureReason::NonFinite, location);
        }

    }

    bool SCCadGeometryTolerance::IsValid() const
    {
        return geometry.IsValid() && Finite(unitLengthEpsilon) && unitLengthEpsilon >= 0.0 && unitLengthEpsilon < 1.0 &&
               Finite(relativeSingularValueEpsilon) && relativeSingularValueEpsilon > 0.0 &&
               maxSubdivisionDepth > 0 && maxRootIsolationIterations > 0 && maxRootIsolationNodes > 0;
    }

    SCBulgeArcResult3d BulgeToArc(const SCPoint3d& startPoint, const SCPoint3d& endPoint,
                                  const SCVector3d& unitNormal, double bulge,
                                  const SCCadGeometryTolerance& tolerance)
    {
        if (!tolerance.IsValid()) return Bulge3dFailure(SCGeometryFailureReason::InvalidInput);
        if (!startPoint.IsValid() || !endPoint.IsValid() || !unitNormal.IsValid() || !Finite(bulge))
            return Bulge3dFailure(SCGeometryFailureReason::NonFinite);
        SCVector3d normal{};
        if (!UnitVector(unitNormal, tolerance.unitLengthEpsilon, normal))
            return Bulge3dFailure(SCGeometryFailureReason::InvalidNormal);
        const SCVector3d chord = endPoint - startPoint;
        if(!chord.IsValid())
        { auto result=Bulge3dFailure(SCGeometryFailureReason::Unrepresentable);result.state=SCGeometryOperationState::Unknown;return result; }
        const double orthogonal = Dot(chord, normal);
        if (!Finite(orthogonal))
        { auto result=Bulge3dFailure(SCGeometryFailureReason::Unrepresentable);result.state=SCGeometryOperationState::Unknown;return result; }
        if (std::abs(orthogonal) > tolerance.geometry.distanceEpsilon)
            return Bulge3dFailure(SCGeometryFailureReason::InvalidBasis);
        const double chordLength = chord.Length();
        if (!Finite(chordLength))
        { auto result=Bulge3dFailure(SCGeometryFailureReason::Unrepresentable);result.state=SCGeometryOperationState::Unknown;return result; }
        if (chordLength <= tolerance.geometry.distanceEpsilon)
            return Bulge3dFailure(SCGeometryFailureReason::Degenerate);
        if (bulge == 0.0) return Bulge3dFailure(SCGeometryFailureReason::Degenerate);

        const SCVector3d axisU = chord / chordLength;
        const SCVector3d axisV = Cross(normal, axisU);
        const double absBulge = std::abs(bulge);
        double radiusFactor = 0.0;
        double offsetFactor = 0.0;
        if (absBulge >= 1.0)
        {
            const double inverse = 1.0 / absBulge;
            radiusFactor = absBulge * (1.0 + inverse * inverse);
            offsetFactor = std::copysign(inverse - absBulge, -bulge);
        }
        else
        {
            radiusFactor = (1.0 / absBulge) * (1.0 + absBulge * absBulge);
            offsetFactor = (1.0 / bulge) - bulge;
        }
        const double radius = (chordLength / 4.0) * radiusFactor;
        const double offset = (chordLength / 4.0) * offsetFactor;
        if (!Finite(radius) || !Finite(offset) || radius <= 0.0)
        { auto result=Bulge3dFailure(SCGeometryFailureReason::Unrepresentable);result.state=SCGeometryOperationState::Unknown;return result; }
        const SCPoint3d midpoint = startPoint + chord * 0.5;
        const SCPoint3d center = midpoint + axisV * offset;
        const SCVector3d radial = startPoint - center;
        const SCVector3d startRadial = radial / radius;
        const double sweep = 4.0 * std::atan(bulge);
        if (!center.IsValid() || !startRadial.IsValid() || !Finite(sweep) ||
            std::abs(startRadial.Length() - 1.0) > 128.0 * std::numeric_limits<double>::epsilon())
        { auto result=Bulge3dFailure(SCGeometryFailureReason::Unrepresentable);result.state=SCGeometryOperationState::Unknown;return result; }
        const SCVector3d radialEnd=startRadial*std::cos(sweep)+Cross(normal,startRadial)*std::sin(sweep);
        const SCPoint3d reconstructedEnd=center+radialEnd*radius;
        if(!reconstructedEnd.IsValid()||std::hypot(reconstructedEnd.x-endPoint.x,reconstructedEnd.y-endPoint.y,reconstructedEnd.z-endPoint.z)>tolerance.geometry.distanceEpsilon)
        { auto result=Bulge3dFailure(SCGeometryFailureReason::Unrepresentable);result.state=SCGeometryOperationState::Unknown;return result; }

        SCBulgeArcResult3d result{};
        result.payload.arc = SCArcSegment3d{center, normal, startRadial, radius, sweep};
        result.payload.axisU = axisU;
        result.payload.axisV = axisV;
        result.payload.startAngle = 0.0;
        result.payload.parameterRange = {0.0, 1.0};
        MarkSuccess(result);
        return result;
    }

    SCBulgeArcResult2d BulgeToArc(const SCPoint2d& startPoint, const SCPoint2d& endPoint,
                                  double bulge, double epsilon)
    {
        SCBulgeArcResult2d result{};
        result.evidence = Evidence();
        if (!startPoint.IsValid() || !endPoint.IsValid() || !Finite(bulge) || !Finite(epsilon) || epsilon < 0.0)
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }
        const SCVector2d chord = endPoint - startPoint;
        const double length = chord.Length();
        if (!Finite(length))
        {
            result.state=SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }
        if (length <= epsilon || bulge == 0.0)
        {
            result.evidence.reasons = SCGeometryFailureReason::Degenerate;
            return result;
        }
        const SCVector2d u = chord / length;
        const SCVector2d v{-u.y, u.x};
        const double magnitude=std::abs(bulge);
        const double factor=magnitude>=1.0 ? magnitude*(1.0+1.0/(magnitude*magnitude)) :
            (1.0/magnitude)*(1.0+magnitude*magnitude);
        const double offsetFactor=magnitude>=1.0 ? std::copysign(1.0/magnitude-magnitude,-bulge) : 1.0/bulge-bulge;
        const double radius=(length/4.0)*factor;
        const double offset=(length/4.0)*offsetFactor;
        const SCPoint2d center = startPoint + chord * 0.5 + v * offset;
        const double startAngle = std::atan2(startPoint.y - center.y, startPoint.x - center.x);
        const double sweep = 4.0 * std::atan(bulge);
        if (!center.IsValid() || !Finite(radius) || radius<=0.0 || !Finite(startAngle) || !Finite(sweep))
        {
            result.state=SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }
        result.payload.arc = SCArcSegment2d::FromCenterRadiusStartSweep(center, radius, startAngle, sweep);
        if (!result.payload.arc.IsValid() ||
            !result.payload.arc.StartPoint().AlmostEquals(startPoint,epsilon) ||
            !result.payload.arc.EndPoint().AlmostEquals(endPoint,epsilon))
        {
            result.state=SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }
        MarkSuccess(result);
        return result;
    }

    SCCurveDepthClipResult3d ClipCurveToDepthRangeWithStatus(
        const SCCadCurve3d& curve, const SCPoint3d& origin, const SCVector3d& direction,
        double nearDepth, double farDepth, const SCCadGeometryTolerance& tolerance)
    {
        SCCurveDepthClipResult3d result{};
        result.evidence = Evidence();
        if (!tolerance.IsValid() || !origin.IsValid() || !direction.IsValid() ||
            !Finite(nearDepth) || !Finite(farDepth) || nearDepth > farDepth)
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }
        if (!PeriodicContractAllows(curve, tolerance, result.state, result.evidence.reasons)) return result;
        if (!curve.IsValid(tolerance.geometry))
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
            return result;
        }
        SCVector3d checkedDirection{};
        if (!UnitVector(direction, tolerance.unitLengthEpsilon, checkedDirection))
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidNormal;
            return result;
        }

        const SCIntervald range = curve.ParameterRange();
        const double span = range.max - range.min;
        if (!range.IsValid() || !Finite(span))
        {
            result.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
            return result;
        }
        const auto* line = dynamic_cast<const SCLineCurve3d*>(curve.SourceCurve());
        const auto* conic = dynamic_cast<const SCAffineConic3d*>(curve.SourceCurve());
        const auto* nurbs = dynamic_cast<const SCNurbsCurve3d*>(curve.SourceCurve());
        SCArcSegment3d arc{};
        const bool isArc = curve.TryGetArcSegment(arc);
        if (!line && !conic && !nurbs && !isArc)
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof;
            return result;
        }
        if (nurbs)
        {
            const auto validation = ValidateCadGeometry(*nurbs, tolerance);
            if (validation.state != SCGeometryOperationState::HasResult || !validation.payloadValid)
            {
                result.state = validation.state;
                result.evidence.reasons = validation.evidence.reasons;
                return result;
            }
            if (!validation.payload.valid)
            {
                result.state = SCGeometryOperationState::InvalidInput;
                result.evidence.reasons = validation.evidence.reasons;
                return result;
            }
        }

        const double twoPi = 2.0 * std::numbers::pi;
        double depthConstant = 0.0;
        double cosineCoefficient = 0.0;
        double sineCoefficient = 0.0;
        double angleStart = 0.0;
        double angleSweep = 0.0;
        double lineSlope = 0.0;
        if (line)
        {
            const auto lineData = line->Line();
            lineSlope = Dot(lineData.direction, direction);
            depthConstant = Dot(lineData.origin - origin, direction);
            if (!Finite(lineSlope) || !Finite(depthConstant))
            {
                result.state = SCGeometryOperationState::Unknown;
                result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                return result;
            }
        }
        else if (isArc)
        {
            const SCVector3d radial = arc.startRadialUnit;
            const SCVector3d tangent = Cross(arc.unitNormal, radial);
            depthConstant = Dot(arc.center - origin, direction);
            cosineCoefficient = arc.radius * Dot(radial, direction);
            sineCoefficient = arc.radius * Dot(tangent, direction);
            angleSweep = arc.signedSweepRad;
        }
        else if (conic)
        {
            depthConstant = Dot(conic->Center() - origin, direction);
            const double cosine = Dot(conic->AxisU(), direction);
            const double sine = Dot(conic->AxisV(), direction);
            const double start = conic->StartAngle();
            angleStart = 0.0;
            angleSweep = conic->SweepAngle();
            if (std::abs(start) > 0x1p48 || std::abs(angleSweep) > 0x1p48)
            {
                result.state = SCGeometryOperationState::Unknown;
                result.evidence.reasons = SCGeometryFailureReason::NoProof;
                return result;
            }
            const double c = std::cos(start);
            const double s = std::sin(start);
            cosineCoefficient = cosine * c + sine * s;
            sineCoefficient = -cosine * s + sine * c;
        }
        if (!Finite(depthConstant) || !Finite(cosineCoefficient) || !Finite(sineCoefficient) ||
            !Finite(angleSweep))
        {
            result.state = SCGeometryOperationState::Unknown;
            result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
            return result;
        }

        const auto depthAt = [&](double parameter, double& depth) -> bool
        {
            if (nurbs)
            {
                const SCPoint3d point = curve.PointAt(parameter);
                if (!point.IsValid()) return false;
                const double value = Dot(point - origin, direction);
                if (!Finite(value)) return false;
                depth = value;
                return true;
            }
            if (line)
            {
                const double product = lineSlope * parameter;
                if (!Finite(product)) return false;
                depth = depthConstant + product;
                return Finite(depth);
            }
            const double u = span == 0.0 ? 0.0 : (parameter - range.min) / span;
            const double angle = angleStart + angleSweep * u;
            if (!Finite(u) || !Finite(angle)) return false;
            depth = depthConstant + cosineCoefficient * std::cos(angle) + sineCoefficient * std::sin(angle);
            return Finite(depth);
        };

        struct Event
        {
            double parameter;
            SCCurveDepthBoundarySource source;
        };
        std::vector<Event> events{{range.min, SCCurveDepthBoundarySource::SourceStart},
                                  {range.max, SCCurveDepthBoundarySource::SourceEnd}};
        const auto appendEvent = [&](double parameter, SCCurveDepthBoundarySource source)
        {
            if (parameter >= range.min && parameter <= range.max && Finite(parameter))
                events.push_back({parameter, source});
        };
        const auto unknown = [&](SCGeometryFailureReason reason)
        {
            result.state = SCGeometryOperationState::Unknown;
            result.payloadValid = false;
            result.payload = {};
            result.evidence.reasons = reason;
            return result;
        };
        std::size_t isolationIterations = 0;
        std::size_t isolationNodes = 0;
        const auto consumeIteration = [&](std::size_t count = 1)
        {
            if (count > tolerance.maxRootIsolationIterations - isolationIterations) return false;
            isolationIterations += count;
            return true;
        };
        const auto consumeNode = [&]()
        {
            if (isolationNodes == tolerance.maxRootIsolationNodes) return false;
            ++isolationNodes;
            return true;
        };
        const auto appendRootEvent = [&](double parameter, SCCurveDepthBoundarySource source)
        {
            if (!consumeNode()) return false;
            appendEvent(parameter, source);
            return true;
        };
        if (nurbs)
        {
            const auto& knots = nurbs->Knots();
            const auto& controls = nurbs->ControlPoints();
            const auto& weights = nurbs->Weights();
            const std::size_t controlCount = controls.size();

            for (std::size_t knotIndex = 0; knotIndex < knots.size();)
            {
                const double knot = knots[knotIndex];
                std::size_t runEnd = knotIndex + 1;
                while (runEnd < knots.size() && knots[runEnd] == knot) ++runEnd;
                const std::size_t multiplicity = runEnd - knotIndex;
                const bool internalKnot = knot > nurbs->StartParameter() && knot < nurbs->EndParameter();
                if (internalKnot && knot > range.min && knot <= range.max)
                {
                    const std::size_t degree = static_cast<std::size_t>(nurbs->Degree());
                    if (knotIndex == 0 || runEnd >= knots.size() || knotIndex <= degree ||
                        runEnd - 1 >= controlCount)
                        return unknown(SCGeometryFailureReason::NoProof);
                    std::vector<Detail::HomogeneousNurbsControl> leftControls;
                    std::vector<Detail::HomogeneousNurbsControl> rightControls;
                    double leftScale = 1.0, rightScale = 1.0;
                    if (!Detail::BezierControlsForNurbsSpan(*nurbs, knotIndex - 1, leftControls, leftScale) ||
                        !Detail::BezierControlsForNurbsSpan(*nurbs, runEnd - 1, rightControls, rightScale) ||
                        leftControls.empty() || rightControls.empty())
                        return unknown(SCGeometryFailureReason::NoProof);
                    SCPoint3d leftLimit{}, rightLimit{};
                    if (!Detail::NurbsBezierControlPoint(leftControls.back(), leftScale, leftLimit) ||
                        !Detail::NurbsBezierControlPoint(rightControls.front(), rightScale, rightLimit))
                        return unknown(SCGeometryFailureReason::NoProof);
                    const SCPoint3d actualValue = nurbs->PointAt(knot);
                    if (!actualValue.IsValid()) return unknown(SCGeometryFailureReason::NoProof);
                    const auto samePoint = [](const SCPoint3d& first, const SCPoint3d& second)
                    {
                        return first.x == second.x && first.y == second.y && first.z == second.z;
                    };
                    if (!samePoint(leftLimit, rightLimit) || !samePoint(rightLimit, actualValue))
                    {
                        const double leftGap = std::hypot(leftLimit.x - rightLimit.x,
                            leftLimit.y - rightLimit.y, leftLimit.z - rightLimit.z);
                        const double valueGap = std::hypot(rightLimit.x - actualValue.x,
                            rightLimit.y - actualValue.y, rightLimit.z - actualValue.z);
                        if (!Finite(leftGap) || !Finite(valueGap))
                            return unknown(SCGeometryFailureReason::NoProof);
                        if (leftGap > tolerance.geometry.distanceEpsilon ||
                            valueGap > tolerance.geometry.distanceEpsilon)
                            return unknown(multiplicity > degree
                                ? SCGeometryFailureReason::UnsupportedCurve
                                : SCGeometryFailureReason::NoProof);
                        return unknown(SCGeometryFailureReason::NoProof);
                    }
                }
                knotIndex = runEnd;
            }
            if (nearDepth == farDepth && range.min < range.max)
            {
                const std::size_t degree = static_cast<std::size_t>(nurbs->Degree());
                bool hasIntersectingSpan = false;
                bool entireRangeCoplanar = true;
                for (std::size_t spanIndex = degree; spanIndex < controlCount; ++spanIndex)
                {
                    const double spanStart = knots[spanIndex];
                    const double spanEnd = knots[spanIndex + 1];
                    if (!(spanStart < spanEnd) || spanEnd <= range.min || spanStart >= range.max) continue;
                    hasIntersectingSpan = true;
                    for (std::size_t controlIndex = spanIndex - degree;
                         controlIndex <= spanIndex; ++controlIndex)
                    {
                        const auto sign = Detail::ExactDepthDifferenceSign3d(
                            controls[controlIndex], origin, direction, nearDepth);
                        if (!sign.has_value() || *sign != 0)
                        {
                            entireRangeCoplanar = false;
                            break;
                        }
                    }
                    if (!entireRangeCoplanar) break;
                }
                if (hasIntersectingSpan && entireRangeCoplanar)
                {
                    result.payload.boundaries.push_back({range.min,
                        SCCurveDepthBoundarySource::SourceStart | SCCurveDepthBoundarySource::CoPlanarStart |
                            SCCurveDepthBoundarySource::NearDepth | SCCurveDepthBoundarySource::FarDepth,
                        0.0, true, true});
                    result.payload.boundaries.push_back({range.max,
                        SCCurveDepthBoundarySource::SourceEnd | SCCurveDepthBoundarySource::CoPlanarEnd |
                            SCCurveDepthBoundarySource::NearDepth | SCCurveDepthBoundarySource::FarDepth,
                        0.0, true, true});
                    result.payload.visibleIntervals.push_back({range, 0, 1});
                    result.payload.quality = SCGeometryResultQuality::Exact;
                    result.state = SCGeometryOperationState::HasResult;
                    result.payloadValid = true;
                    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
                    result.evidence.reasons = SCGeometryFailureReason::None;
                    return result;
                }
            }

            if (nurbs->Degree() > 1)
            {
                if (range.min == range.max)
                {
                    double depth = 0.0;
                    if (!depthAt(range.min, depth)) return unknown(SCGeometryFailureReason::Unrepresentable);
                    if (depth < nearDepth || depth > farDepth)
                    {
                        result.payload.quality = SCGeometryResultQuality::Exact;
                        result.state = SCGeometryOperationState::NoResult;
                        result.payloadValid = true;
                        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
                        result.evidence.reasons = SCGeometryFailureReason::None;
                        return result;
                    }
                    auto source = SCCurveDepthBoundarySource::SourceStart | SCCurveDepthBoundarySource::SourceEnd;
                    if (depth == nearDepth) source |= SCCurveDepthBoundarySource::NearDepth;
                    if (depth == farDepth) source |= SCCurveDepthBoundarySource::FarDepth;
                    result.payload.boundaries.push_back({range.min, source, 0.0, true, true});
                    result.payload.visibleIntervals.push_back({range, 0, 0});
                    result.payload.quality = SCGeometryResultQuality::Exact;
                    result.state = SCGeometryOperationState::HasResult;
                    result.payloadValid = true;
                    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
                    result.evidence.reasons = SCGeometryFailureReason::None;
                    return result;
                }
                bool allVisible = true;
                bool allOutside = true;
                std::size_t visitedSpans = 0;
                const std::size_t degree = static_cast<std::size_t>(nurbs->Degree());
                const bool clampedStart = std::all_of(knots.begin(), knots.begin() +
                    static_cast<std::ptrdiff_t>(degree + 1),
                    [start = knots[degree]](double knot) { return knot == start; });
                const bool clampedEnd = std::all_of(knots.begin() +
                    static_cast<std::ptrdiff_t>(controlCount), knots.end(),
                    [end = knots[controlCount]](double knot) { return knot == end; });
                for (std::size_t spanIndex = degree; spanIndex < controlCount; ++spanIndex)
                {
                    const double spanStart = knots[spanIndex];
                    const double spanEnd = knots[spanIndex + 1];
                    if (!(spanStart < spanEnd) || spanEnd <= range.min || spanStart >= range.max) continue;
                    ++visitedSpans;
                    const SCIntervald clippedSpan{std::max(spanStart, range.min),
                                                  std::min(spanEnd, range.max)};
                    const auto bounds = BoundsWithStatus(*nurbs, clippedSpan, tolerance);
                    if (bounds.state != SCGeometryOperationState::HasResult || !bounds.payloadValid ||
                        !bounds.payload.coverageProven ||
                        bounds.payload.quality != SCGeometryResultQuality::Conservative)
                    {
                        allVisible = false;
                        allOutside = false;
                        break;
                    }
                    SCScalarInterval depthInterval{};
                    if (!DepthIntervalFromBox(bounds.payload.box, origin, direction, depthInterval))
                        return unknown(SCGeometryFailureReason::Unrepresentable);
                    const bool spanVisible = depthInterval.min >= nearDepth && depthInterval.max <= farDepth;
                    const bool spanOutside = depthInterval.max < nearDepth || depthInterval.min > farDepth;
                    allVisible &= spanVisible;
                    allOutside &= spanOutside;
                    if (!allVisible && !allOutside) break;
                }
                if (visitedSpans == 0) return unknown(SCGeometryFailureReason::NoProof);
                if (allVisible)
                {
                    result.payload.quality = SCGeometryResultQuality::Exact;
                    if (range.min == range.max)
                    {
                        result.payload.boundaries.push_back({range.min,
                            SCCurveDepthBoundarySource::SourceStart | SCCurveDepthBoundarySource::SourceEnd,
                            0.0, true, true});
                        result.payload.visibleIntervals.push_back({range, 0, 0});
                    }
                    else
                    {
                        result.payload.boundaries.push_back({range.min,
                            SCCurveDepthBoundarySource::SourceStart, 0.0, true, true});
                        result.payload.boundaries.push_back({range.max,
                            SCCurveDepthBoundarySource::SourceEnd, 0.0, true, true});
                        result.payload.visibleIntervals.push_back({range, 0, 1});
                    }
                    result.state = SCGeometryOperationState::HasResult;
                    result.payloadValid = true;
                    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
                    result.evidence.reasons = SCGeometryFailureReason::None;
                    return result;
                }
                if (allOutside)
                {
                    result.payload.quality = SCGeometryResultQuality::Exact;
                    result.state = SCGeometryOperationState::NoResult;
                    result.payloadValid = true;
                    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
                    result.evidence.reasons = SCGeometryFailureReason::None;
                    return result;
                }

                struct RootBand
                {
                    SCIntervald parameterRange{};
                    double representative{0.0};
                    double errorBound{0.0};
                    SCCurveDepthBoundarySource source{SCCurveDepthBoundarySource::None};
                    std::size_t boundaryIndex{0};
                };
                std::vector<RootBand> rootBands;
                std::vector<bool> coplanarAtNear(controlCount, false);
                std::vector<bool> coplanarAtFar(controlCount, false);
                const std::array<std::pair<double, SCCurveDepthBoundarySource>, 2> planes{{
                    {nearDepth, SCCurveDepthBoundarySource::NearDepth},
                    {farDepth, SCCurveDepthBoundarySource::FarDepth}}};
                for (std::size_t spanIndex = degree; spanIndex < controlCount; ++spanIndex)
                {
                    const double spanStart = knots[spanIndex];
                    const double spanEnd = knots[spanIndex + 1];
                    if (!(spanStart < spanEnd) || spanEnd <= range.min || spanStart >= range.max) continue;
                    const double spanWidth = spanEnd - spanStart;
                    if (!Finite(spanWidth) || spanWidth <= 0.0)
                        return unknown(SCGeometryFailureReason::Unrepresentable);
                    const auto isolatePlane = [&](double planeDepth, SCCurveDepthBoundarySource source)
                    {
                        std::vector<Detail::SCOutwardInterval> coefficients;
                        if (!Detail::NurbsDepthBernsteinCoefficients(
                                *nurbs, spanIndex, origin, direction, planeDepth, coefficients))
                            return false;
                        bool spanCoplanar = true;
                        for (std::size_t controlIndex = spanIndex - degree;
                             controlIndex <= spanIndex; ++controlIndex)
                        {
                            if (!consumeIteration())
                            {
                                result.evidence.reasons = SCGeometryFailureReason::SearchIncomplete |
                                    SCGeometryFailureReason::NoProof;
                                return false;
                            }
                            const auto sign = Detail::ExactDepthDifferenceSign3d(
                                controls[controlIndex], origin, direction, planeDepth);
                            if (!sign.has_value()) return false;
                            spanCoplanar &= *sign == 0;
                        }
                        if (planeDepth == nearDepth) coplanarAtNear[spanIndex] = spanCoplanar;
                        if (planeDepth == farDepth) coplanarAtFar[spanIndex] = spanCoplanar;
                        if (spanCoplanar)
                        {
                            const double coplanarStart = std::max(spanStart, range.min);
                            const double coplanarEnd = std::min(spanEnd, range.max);
                            RootBand startBand{};
                            startBand.parameterRange = {coplanarStart, coplanarStart};
                            startBand.representative = coplanarStart;
                            startBand.source = source | SCCurveDepthBoundarySource::CoPlanarStart;
                            rootBands.push_back(startBand);
                            if (coplanarEnd != coplanarStart)
                            {
                                RootBand endBand{};
                                endBand.parameterRange = {coplanarEnd, coplanarEnd};
                                endBand.representative = coplanarEnd;
                                endBand.source = source | SCCurveDepthBoundarySource::CoPlanarEnd;
                                rootBands.push_back(endBand);
                            }
                            return true;
                        }
                        if (clampedStart && spanIndex == degree && range.min == nurbs->StartParameter())
                        {
                            const auto endpointSign = Detail::ExactDepthDifferenceSign3d(
                                nurbs->ControlPoints().front(), origin, direction, planeDepth);
                            if (!endpointSign.has_value()) return false;
                            if (*endpointSign == 0) coefficients.front() = Detail::ExactInterval(0.0);
                        }
                        if (clampedEnd && spanIndex + 1 == controlCount && range.max == nurbs->EndParameter())
                        {
                            const auto endpointSign = Detail::ExactDepthDifferenceSign3d(
                                nurbs->ControlPoints().back(), origin, direction, planeDepth);
                            if (!endpointSign.has_value()) return false;
                            if (*endpointSign == 0) coefficients.back() = Detail::ExactInterval(0.0);
                        }
                        const auto exactFullMultiplicityKnotEndpointSign = [&](double knot, bool rightSide)
                            -> std::optional<int>
                        {
                            const auto first = std::lower_bound(knots.begin(), knots.end(), knot);
                            if (first == knots.end() || *first != knot) return std::nullopt;
                            const std::size_t runStart = static_cast<std::size_t>(first - knots.begin());
                            std::size_t runEnd = runStart + 1;
                            while (runEnd < knots.size() && knots[runEnd] == knot) ++runEnd;
                            const std::size_t multiplicity = runEnd - runStart;
                            if (knot <= nurbs->StartParameter() || knot >= nurbs->EndParameter() ||
                                (multiplicity != degree && multiplicity != degree + 1))
                                return std::nullopt;
                            std::size_t controlIndex = 0;
                            if (rightSide)
                            {
                                if (spanIndex != runEnd - 1 || runEnd <= degree) return std::nullopt;
                                controlIndex = runEnd - 1 - degree;
                            }
                            else
                            {
                                if (runStart == 0 || spanIndex != runStart - 1) return std::nullopt;
                                controlIndex = runStart - 1;
                            }
                            if (controlIndex >= controls.size()) return std::nullopt;
                            return Detail::ExactDepthDifferenceSign3d(
                                controls[controlIndex], origin, direction, planeDepth);
                        };
                        if (const auto knotStartSign = exactFullMultiplicityKnotEndpointSign(spanStart, true);
                            knotStartSign.has_value() && *knotStartSign == 0)
                            coefficients.front() = Detail::ExactInterval(0.0);
                        if (const auto knotEndSign = exactFullMultiplicityKnotEndpointSign(spanEnd, false);
                            knotEndSign.has_value() && *knotEndSign == 0)
                            coefficients.back() = Detail::ExactInterval(0.0);
                        std::vector<Detail::TransformExpansion3d> exactCoefficients;
                        if (controlCount == degree + 1 && spanIndex == degree && clampedStart && clampedEnd)
                        {
                            exactCoefficients.reserve(controlCount);
                            for (std::size_t controlIndex = 0; controlIndex < controlCount; ++controlIndex)
                            {
                                const auto depth = Detail::ExactDepthDifferenceExpansion3d(
                                    controls[controlIndex], origin, direction, planeDepth);
                                if (!depth)
                                {
                                    exactCoefficients.clear();
                                    break;
                                }
                                auto homogeneous = Detail::TransformExpansionMultiply(
                                    *depth, {{weights[controlIndex]}, true});
                                if (!homogeneous.valid)
                                {
                                    exactCoefficients.clear();
                                    break;
                                }
                                exactCoefficients.push_back(std::move(homogeneous));
                            }
                        }
                        else
                        {
                            std::vector<Detail::TransformExpansion3d> extracted;
                            if (Detail::ExactNurbsDepthBernsteinCoefficients(
                                    *nurbs, spanIndex, origin, direction, planeDepth, extracted))
                                exactCoefficients = std::move(extracted);
                        }
                        const double requestedWidth = tolerance.geometry.parameterEpsilon / spanWidth;
                        if (!Finite(requestedWidth) || requestedWidth < 0.0) return false;
                        const std::size_t rootBandStart = rootBands.size();
                        std::optional<Detail::SCOutwardInterval> exactTangent;
                        bool exactTangentAttempted = false;
                        double targetWidth = std::min(1.0, requestedWidth);
                        while (targetWidth >= 0.0)
                        {
                            const std::size_t remainingIterations =
                                tolerance.maxRootIsolationIterations - isolationIterations;
                            const std::size_t remainingNodes =
                                tolerance.maxRootIsolationNodes - isolationNodes;
                            if (remainingIterations == 0 || remainingNodes == 0)
                            {
                                result.evidence.reasons = SCGeometryFailureReason::SearchIncomplete |
                                    SCGeometryFailureReason::NoProof;
                                return false;
                            }
                            std::vector<Detail::SCBernsteinRootInterval> isolated;
                            std::size_t iterationsUsed = 0;
                            std::size_t nodesUsed = 0;
                            bool budgetExhausted = false;
                            bool proofFailed = false;
                            bool complete = false;
                            if (!exactTangentAttempted)
                            {
                                exactTangentAttempted = true;
                                exactTangent = Detail::ExactQuadraticTangencyRootInterval(
                                    exactCoefficients, remainingIterations, &iterationsUsed,
                                    &budgetExhausted, &proofFailed);
                            }
                            if (!exactTangent && !budgetExhausted && !proofFailed)
                            {
                                std::size_t quarticIterations = 0;
                                exactTangent = Detail::ExactQuarticEvenSquareRootInterval(
                                    exactCoefficients, remainingIterations - iterationsUsed,
                                    &quarticIterations, &budgetExhausted, &proofFailed);
                                iterationsUsed += quarticIterations;
                            }
                            if (budgetExhausted)
                            {
                                result.evidence.reasons = SCGeometryFailureReason::SearchIncomplete |
                                    SCGeometryFailureReason::NoProof;
                                return false;
                            }
                            if (proofFailed)
                            {
                                result.evidence.reasons = SCGeometryFailureReason::NoProof;
                                return false;
                            }
                            bool squareFreeIsolationUsed = false;
                            if (!exactTangent && exactCoefficients.size() >= 4)
                            {
                                bool exactSignsAvailable = true;
                                bool havePreviousSign = false;
                                int previousSign = 0;
                                std::size_t signVariations = 0;
                                for (const auto& coefficient : exactCoefficients)
                                {
                                    const auto sign = Detail::TransformExpansionSign(coefficient);
                                    if (!sign.has_value())
                                    {
                                        exactSignsAvailable = false;
                                        break;
                                    }
                                    if (*sign == 0) continue;
                                    if (havePreviousSign && previousSign != *sign) ++signVariations;
                                    previousSign = *sign;
                                    havePreviousSign = true;
                                }
                                if (exactSignsAvailable && signVariations > 1)
                                {
                                    auto squareFree = Detail::ExactSquareFreeBernsteinCoefficients(
                                        exactCoefficients, remainingIterations - iterationsUsed);
                                    iterationsUsed += squareFree.iterationsUsed;
                                    if (squareFree.budgetExhausted)
                                    {
                                        budgetExhausted = true;
                                    }
                                    else if (squareFree.valid && squareFree.hasRepeatedRoots)
                                    {
                                        squareFreeIsolationUsed = true;
                                        if (iterationsUsed >= remainingIterations)
                                        {
                                            budgetExhausted = true;
                                        }
                                        else
                                        {
                                            std::size_t squareFreeIterations = 0;
                                            bool squareFreeBudgetExhausted = false;
                                            complete = Detail::IsolateBernsteinRoots(
                                                squareFree.coefficients, targetWidth,
                                                remainingIterations - iterationsUsed, remainingNodes,
                                                isolated, &squareFreeIterations, &nodesUsed,
                                                &squareFreeBudgetExhausted, squareFree.exactCoefficients);
                                            iterationsUsed += squareFreeIterations;
                                            budgetExhausted = squareFreeBudgetExhausted;
                                        }
                                    }
                                }
                            }
                            if (budgetExhausted)
                            {
                                result.evidence.reasons = SCGeometryFailureReason::SearchIncomplete |
                                    SCGeometryFailureReason::NoProof;
                                return false;
                            }
                            if (exactTangent)
                            {
                                isolated.push_back({exactTangent->lower, exactTangent->upper});
                                nodesUsed = 1;
                                complete = true;
                            }
                            else if (!squareFreeIsolationUsed)
                            {
                                if (iterationsUsed >= remainingIterations)
                                {
                                    budgetExhausted = true;
                                }
                                else
                                {
                                    std::size_t regularIterations = 0;
                                    bool regularBudgetExhausted = false;
                                    complete = Detail::IsolateBernsteinRoots(
                                        coefficients, targetWidth, remainingIterations - iterationsUsed,
                                        remainingNodes, isolated, &regularIterations, &nodesUsed,
                                        &regularBudgetExhausted, exactCoefficients);
                                    iterationsUsed += regularIterations;
                                    budgetExhausted = regularBudgetExhausted;
                                }
                            }
                            isolationIterations += iterationsUsed;
                            isolationNodes += nodesUsed;
                            if (!complete)
                            {
                                if (budgetExhausted)
                                    result.evidence.reasons = SCGeometryFailureReason::SearchIncomplete |
                                        SCGeometryFailureReason::NoProof;
                                return false;
                            }
                            rootBands.resize(rootBandStart);
                            bool refineForSpatialError = false;
                            const auto parameterForUnit = [&](double unit, bool lower, double& parameter)
                            {
                                if (unit == 0.0) { parameter = spanStart; return true; }
                                if (unit == 1.0) { parameter = spanEnd; return true; }
                                const double exactCandidate = std::lerp(spanStart, spanEnd, unit);
                                if (Finite(exactCandidate))
                                {
                                    const auto exactWidth = Detail::TransformExpansionAdd(
                                        {{spanEnd}, true}, Detail::TransformExpansionNegate({{spanStart}, true}));
                                    const auto exactOffset = Detail::TransformExpansionMultiply(
                                        exactWidth, {{unit}, true});
                                    const auto exactMapped = Detail::TransformExpansionAdd(
                                        {{spanStart}, true}, exactOffset);
                                    const auto exactDifference = Detail::TransformExpansionAdd(
                                        exactMapped, Detail::TransformExpansionNegate({{exactCandidate}, true}));
                                    if (exactWidth.valid && exactOffset.valid && exactMapped.valid &&
                                        exactDifference.valid &&
                                        Detail::TransformExpansionSign(exactDifference) == std::optional<int>{0})
                                    {
                                        parameter = exactCandidate;
                                        return true;
                                    }
                                }
                                Detail::SCOutwardInterval widthInterval{};
                                Detail::SCOutwardInterval offset{};
                                Detail::SCOutwardInterval mapped{};
                                if (!Detail::OutwardSubtract(Detail::ExactInterval(spanEnd),
                                        Detail::ExactInterval(spanStart), widthInterval) ||
                                    !Detail::OutwardMultiply(widthInterval, Detail::ExactInterval(unit), offset) ||
                                    !Detail::OutwardAdd(Detail::ExactInterval(spanStart), offset, mapped))
                                    return false;
                                parameter = lower ? mapped.lower : mapped.upper;
                                return Finite(parameter);
                            };
                            for (const auto& root : isolated)
                            {
                                RootBand band{};
                                if (!parameterForUnit(root.lower, true, band.parameterRange.min) ||
                                    !parameterForUnit(root.upper, false, band.parameterRange.max))
                                    return false;
                                if (!band.parameterRange.IsValid()) return false;
                                if (band.parameterRange.max < range.min || band.parameterRange.min > range.max)
                                    continue;
                                if (band.parameterRange.min < range.min || band.parameterRange.max > range.max)
                                    return false;
                                band.representative = std::midpoint(
                                    band.parameterRange.min, band.parameterRange.max);
                                band.errorBound = std::max(
                                    band.representative - band.parameterRange.min,
                                    band.parameterRange.max - band.representative);
                                band.source = source;
                                if (!Finite(band.errorBound) ||
                                    band.errorBound > tolerance.geometry.parameterEpsilon)
                                    return false;

                                if (band.parameterRange.min == band.parameterRange.max)
                                {
                                    rootBands.push_back(std::move(band));
                                    continue;
                                }
                                const auto bandBounds = BoundsWithStatus(*nurbs, band.parameterRange, tolerance);
                                if (bandBounds.state != SCGeometryOperationState::HasResult ||
                                    !bandBounds.payloadValid || !bandBounds.payload.coverageProven ||
                                    bandBounds.payload.quality != SCGeometryResultQuality::Conservative)
                                {
                                    result.evidence.reasons = bandBounds.evidence.reasons == SCGeometryFailureReason::None
                                        ? SCGeometryFailureReason::NoProof : bandBounds.evidence.reasons;
                                    return false;
                                }
                                const auto& box = bandBounds.payload.box;
                                const auto& boxMin = box.MinPoint();
                                const auto& boxMax = box.MaxPoint();
                                const double diameter = std::nextafter(std::hypot(
                                    boxMax.x - boxMin.x, boxMax.y - boxMin.y, boxMax.z - boxMin.z),
                                    std::numeric_limits<double>::infinity());
                                if (!Finite(diameter))
                                {
                                    result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                                    return false;
                                }
                                if (diameter > tolerance.geometry.distanceEpsilon)
                                {
                                    refineForSpatialError = true;
                                    break;
                                }
                                rootBands.push_back(std::move(band));
                            }
                            if (!refineForSpatialError) return true;
                            if (exactTangent || targetWidth == 0.0) return false;
                            rootBands.resize(rootBandStart);
                            const double refinedWidth = targetWidth * 0.5;
                            if (!(refinedWidth > 0.0 && refinedWidth < targetWidth)) return false;
                            targetWidth = refinedWidth;
                        }
                        return false;
                    };

                    if (nearDepth == farDepth)
                    {
                        if (!isolatePlane(nearDepth,
                            SCCurveDepthBoundarySource::NearDepth | SCCurveDepthBoundarySource::FarDepth))
                            return unknown(result.evidence.reasons == SCGeometryFailureReason::None
                                ? SCGeometryFailureReason::NoProof : result.evidence.reasons);
                    }
                    else
                    {
                        if (!isolatePlane(nearDepth, SCCurveDepthBoundarySource::NearDepth) ||
                            !isolatePlane(farDepth, SCCurveDepthBoundarySource::FarDepth))
                            return unknown(result.evidence.reasons == SCGeometryFailureReason::None
                                ? SCGeometryFailureReason::NoProof : result.evidence.reasons);
                    }
                }
                std::sort(rootBands.begin(), rootBands.end(), [](const RootBand& first, const RootBand& second)
                {
                    if (first.parameterRange.min != second.parameterRange.min)
                        return first.parameterRange.min < second.parameterRange.min;
                    return first.parameterRange.max < second.parameterRange.max;
                });
                std::vector<RootBand> uniqueRootBands;
                uniqueRootBands.reserve(rootBands.size());
                for (auto& band : rootBands)
                {
                    if (!uniqueRootBands.empty() &&
                        band.parameterRange.min == band.parameterRange.max &&
                        uniqueRootBands.back().parameterRange.min == band.parameterRange.min &&
                        uniqueRootBands.back().parameterRange.max == band.parameterRange.max)
                    {
                        uniqueRootBands.back().source |= band.source;
                        uniqueRootBands.back().errorBound = std::max(
                            uniqueRootBands.back().errorBound, band.errorBound);
                        continue;
                    }
                    uniqueRootBands.push_back(std::move(band));
                }
                rootBands = std::move(uniqueRootBands);
                for (std::size_t index = 1; index < rootBands.size(); ++index)
                {
                    if (rootBands[index].parameterRange.min <= rootBands[index - 1].parameterRange.max)
                        return unknown(SCGeometryFailureReason::NoProof);
                }

                result.payload.boundaries.reserve(rootBands.size() + 2);
                result.payload.uncertainParameterRanges.reserve(rootBands.size());
                result.payload.boundaries.push_back({range.min,
                    SCCurveDepthBoundarySource::SourceStart, 0.0, true, true});
                bool hasApproximateRoot = false;
                for (auto& band : rootBands)
                {
                    if (band.parameterRange.min == range.min && band.parameterRange.max == range.min)
                    {
                        band.boundaryIndex = 0;
                        result.payload.boundaries[0].source |= band.source;
                    }
                    else
                    {
                        band.boundaryIndex = result.payload.boundaries.size();
                        result.payload.boundaries.push_back({band.representative, band.source,
                            band.errorBound, true, true});
                    }
                    if (band.parameterRange.min == band.parameterRange.max)
                        continue;
                    hasApproximateRoot = true;
                    result.payload.uncertainParameterRanges.push_back(band.parameterRange);
                }
                std::size_t sourceEndBoundaryIndex = result.payload.boundaries.size();
                if (!rootBands.empty() && rootBands.back().parameterRange.min == range.max &&
                    rootBands.back().parameterRange.max == range.max)
                {
                    sourceEndBoundaryIndex = rootBands.back().boundaryIndex;
                    result.payload.boundaries[sourceEndBoundaryIndex].source |= SCCurveDepthBoundarySource::SourceEnd;
                }
                else
                {
                    result.payload.boundaries.push_back({range.max,
                        SCCurveDepthBoundarySource::SourceEnd, 0.0, true, true});
                }

                for (std::size_t gapIndex = 0; gapIndex <= rootBands.size(); ++gapIndex)
                {
                    const double gapStart = gapIndex == 0 ? range.min
                        : rootBands[gapIndex - 1].parameterRange.max;
                    const double gapEnd = gapIndex == rootBands.size() ? range.max
                        : rootBands[gapIndex].parameterRange.min;
                    if (!(gapStart < gapEnd)) continue;
                    const double sample = std::midpoint(gapStart, gapEnd);
                    if (!(sample > gapStart && sample < gapEnd))
                        return unknown(SCGeometryFailureReason::NoProof);
                    std::size_t sampleSpan = degree;
                    while (sampleSpan < controlCount &&
                           !(sample >= knots[sampleSpan] && sample <= knots[sampleSpan + 1]))
                        ++sampleSpan;
                    if (sampleSpan >= controlCount || !(knots[sampleSpan] < knots[sampleSpan + 1]))
                        return unknown(SCGeometryFailureReason::NoProof);
                    if (coplanarAtNear[sampleSpan] || coplanarAtFar[sampleSpan])
                    {
                        const std::size_t startBoundary = gapIndex == 0
                            ? 0 : rootBands[gapIndex - 1].boundaryIndex;
                        const std::size_t endBoundary = gapIndex == rootBands.size()
                            ? sourceEndBoundaryIndex : rootBands[gapIndex].boundaryIndex;
                        result.payload.visibleIntervals.push_back({{gapStart, gapEnd}, startBoundary, endBoundary});
                        continue;
                    }
                    Detail::SCOutwardInterval parameterNumerator{};
                    Detail::SCOutwardInterval parameterDenominator{};
                    Detail::SCOutwardInterval localParameter{};
                    if (!Detail::OutwardSubtract(Detail::ExactInterval(sample),
                            Detail::ExactInterval(knots[sampleSpan]), parameterNumerator) ||
                        !Detail::OutwardSubtract(Detail::ExactInterval(knots[sampleSpan + 1]),
                            Detail::ExactInterval(knots[sampleSpan]), parameterDenominator) ||
                        !Detail::OutwardDivide(parameterNumerator, parameterDenominator, localParameter))
                        return unknown(SCGeometryFailureReason::Unrepresentable);
                    std::vector<Detail::SCOutwardInterval> nearCoefficients;
                    std::vector<Detail::SCOutwardInterval> farCoefficients;
                    Detail::SCOutwardInterval nearValue{};
                    Detail::SCOutwardInterval farValue{};
                    if (!Detail::NurbsDepthBernsteinCoefficients(
                            *nurbs, sampleSpan, origin, direction, nearDepth, nearCoefficients) ||
                        !Detail::NurbsDepthBernsteinCoefficients(
                            *nurbs, sampleSpan, origin, direction, farDepth, farCoefficients) ||
                        !Detail::EvaluateBernsteinIntervals(nearCoefficients, localParameter, nearValue) ||
                        !Detail::EvaluateBernsteinIntervals(farCoefficients, localParameter, farValue))
                        return unknown(SCGeometryFailureReason::NoProof);
                    bool gapVisible = nearValue.lower >= 0.0 && farValue.upper <= 0.0;
                    bool gapOutside = nearValue.upper < 0.0 || farValue.lower > 0.0;
                    if (!gapVisible && !gapOutside)
                    {
                        const auto exactGapSign = [&](double planeDepth) -> std::optional<int>
                        {
                            const double exactLocalParameter = std::midpoint(
                                localParameter.lower, localParameter.upper);
                            const auto exactSpanWidth = Detail::TransformExpansionAdd(
                                {{knots[sampleSpan + 1]}, true},
                                Detail::TransformExpansionNegate({{knots[sampleSpan]}, true}));
                            const auto exactOffset = Detail::TransformExpansionMultiply(
                                exactSpanWidth, {{exactLocalParameter}, true});
                            const auto exactMappedSample = Detail::TransformExpansionAdd(
                                {{knots[sampleSpan]}, true}, exactOffset);
                            const auto exactSampleDifference = Detail::TransformExpansionAdd(
                                exactMappedSample, Detail::TransformExpansionNegate({{sample}, true}));
                            if (!exactSpanWidth.valid || !exactOffset.valid || !exactMappedSample.valid ||
                                !exactSampleDifference.valid ||
                                Detail::TransformExpansionSign(exactSampleDifference) != std::optional<int>{0})
                                return std::nullopt;
                            std::vector<Detail::TransformExpansion3d> exactCoefficients;
                            if (!Detail::ExactNurbsDepthBernsteinCoefficients(
                                    *nurbs, sampleSpan, origin, direction, planeDepth, exactCoefficients))
                                return std::nullopt;
                            return ExactBernsteinValueSign(exactCoefficients, exactLocalParameter);
                        };
                        const auto exactNearSign = exactGapSign(nearDepth);
                        const auto exactFarSign = nearDepth == farDepth
                            ? exactNearSign : exactGapSign(farDepth);
                        if (exactNearSign && exactFarSign)
                        {
                            gapVisible = *exactNearSign >= 0 && *exactFarSign <= 0;
                            gapOutside = *exactNearSign < 0 || *exactFarSign > 0;
                        }
                    }
                    if (!gapVisible && !gapOutside) { return unknown(SCGeometryFailureReason::NoProof); }
                    if (gapVisible)
                    {
                        const std::size_t startBoundary = gapIndex == 0
                            ? 0 : rootBands[gapIndex - 1].boundaryIndex;
                        const std::size_t endBoundary = gapIndex == rootBands.size()
                            ? sourceEndBoundaryIndex : rootBands[gapIndex].boundaryIndex;
                        result.payload.visibleIntervals.push_back({{gapStart, gapEnd}, startBoundary, endBoundary});
                    }
                }
                for (const auto& band : rootBands)
                {
                    if (band.parameterRange.min != band.parameterRange.max) continue;
                    const double parameter = band.parameterRange.min;
                    const bool alreadyCovered = std::any_of(result.payload.visibleIntervals.begin(),
                        result.payload.visibleIntervals.end(), [parameter](const auto& interval)
                        {
                            return interval.parameterRange.min <= parameter &&
                                   parameter <= interval.parameterRange.max;
                        });
                    if (!alreadyCovered)
                        result.payload.visibleIntervals.push_back({{parameter, parameter},
                            band.boundaryIndex, band.boundaryIndex});
                }
                std::sort(result.payload.visibleIntervals.begin(), result.payload.visibleIntervals.end(),
                    [](const auto& first, const auto& second)
                    {
                        if (first.parameterRange.min != second.parameterRange.min)
                            return first.parameterRange.min < second.parameterRange.min;
                        return first.parameterRange.max < second.parameterRange.max;
                    });
                std::vector<SCCurveDepthVisibleInterval3d> mergedVisibleIntervals;
                mergedVisibleIntervals.reserve(result.payload.visibleIntervals.size());
                for (const auto& interval : result.payload.visibleIntervals)
                {
                    if (!mergedVisibleIntervals.empty() &&
                        interval.parameterRange.min <= mergedVisibleIntervals.back().parameterRange.max)
                    {
                        auto& previous = mergedVisibleIntervals.back();
                        if (interval.parameterRange.max > previous.parameterRange.max)
                        {
                            previous.parameterRange.max = interval.parameterRange.max;
                            previous.endBoundaryIndex = interval.endBoundaryIndex;
                        }
                    }
                    else
                    {
                        mergedVisibleIntervals.push_back(interval);
                    }
                }
                result.payload.visibleIntervals = std::move(mergedVisibleIntervals);
                if (rootBands.empty() && result.payload.visibleIntervals.empty())
                {
                    result.payload = {};
                    result.payload.quality = SCGeometryResultQuality::Exact;
                    result.state = SCGeometryOperationState::NoResult;
                }
                else
                {
                    result.payload.quality = hasApproximateRoot
                        ? SCGeometryResultQuality::VerifiedApproximation
                        : SCGeometryResultQuality::Exact;
                    result.state = SCGeometryOperationState::HasResult;
                }
                result.payloadValid = true;
                result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
                result.evidence.reasons = SCGeometryFailureReason::None;
                return result;
            }

            for (std::size_t spanIndex = 1; spanIndex < controlCount; ++spanIndex)
            {
                const double knotStart = knots[spanIndex];
                const double knotEnd = knots[spanIndex + 1];
                if (!(knotStart < knotEnd) || knotEnd <= range.min || knotStart >= range.max) continue;
                if (!consumeNode() || !consumeIteration())
                    return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                const double firstDepth = Dot(controls[spanIndex - 1] - origin, direction);
                const double lastDepth = Dot(controls[spanIndex] - origin, direction);
                if (!Finite(firstDepth) || !Finite(lastDepth))
                    return unknown(SCGeometryFailureReason::Unrepresentable);
                if (!consumeIteration(2))
                    return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                if (firstDepth == lastDepth)
                {
                    if (firstDepth == nearDepth || firstDepth == farDepth)
                    {
                        auto source = SCCurveDepthBoundarySource::None;
                        if (firstDepth == nearDepth) source |= SCCurveDepthBoundarySource::NearDepth;
                        if (firstDepth == farDepth) source |= SCCurveDepthBoundarySource::FarDepth;
                        appendEvent(std::max(knotStart, range.min), source | SCCurveDepthBoundarySource::CoPlanarStart);
                        appendEvent(std::min(knotEnd, range.max), source | SCCurveDepthBoundarySource::CoPlanarEnd);
                    }
                    continue;
                }
                for (const auto [depth, source] : {
                         std::pair{nearDepth, SCCurveDepthBoundarySource::NearDepth},
                         std::pair{farDepth, SCCurveDepthBoundarySource::FarDepth}})
                {
                    if (depth < std::min(firstDepth, lastDepth) || depth > std::max(firstDepth, lastDepth)) continue;
                    const double firstDistance = std::abs(depth - firstDepth);
                    const double lastDistance = std::abs(lastDepth - depth);
                    const double firstTerm = weights[spanIndex - 1] * firstDistance;
                    const double lastTerm = weights[spanIndex] * lastDistance;
                    const double scale = std::max(firstTerm, lastTerm);
                    if (!Finite(firstTerm) || !Finite(lastTerm) || !Finite(scale))
                        return unknown(SCGeometryFailureReason::Unrepresentable);
                    const double firstScaled = firstTerm / scale;
                    const double lastScaled = lastTerm / scale;
                    const double unit = firstScaled / (firstScaled + lastScaled);
                    const double parameter = std::lerp(knotStart, knotEnd, unit);
                    if (!Finite(unit) || !Finite(parameter))
                        return unknown(SCGeometryFailureReason::Unrepresentable);
                    if (!consumeIteration() || !appendRootEvent(parameter, source))
                        return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                }
            }
        }
        else if (line)
        {
            if (lineSlope != 0.0)
            {
                for (const auto [depth, source] : {
                         std::pair{nearDepth, SCCurveDepthBoundarySource::NearDepth},
                         std::pair{farDepth, SCCurveDepthBoundarySource::FarDepth}})
                {
                    if (!consumeIteration())
                        return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                    const double delta = depth - depthConstant;
                    const double parameter = delta / lineSlope;
                    if (!Finite(delta) || !Finite(parameter)) return unknown(SCGeometryFailureReason::Unrepresentable);
                    if (parameter >= range.min && parameter <= range.max &&
                        (!consumeIteration() || !appendRootEvent(parameter, source)))
                        return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                }
            }
            else
            {
                if (!consumeIteration(2))
                    return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                if (depthConstant == nearDepth || depthConstant == farDepth)
                {
                    auto source = SCCurveDepthBoundarySource::None;
                    if (depthConstant == nearDepth) source |= SCCurveDepthBoundarySource::NearDepth;
                    if (depthConstant == farDepth) source |= SCCurveDepthBoundarySource::FarDepth;
                    appendEvent(range.min, source | SCCurveDepthBoundarySource::CoPlanarStart);
                    appendEvent(range.max, source | SCCurveDepthBoundarySource::CoPlanarEnd);
                }
            }
        }
        else
        {
            const double amplitude = std::hypot(cosineCoefficient, sineCoefficient);
            if (!Finite(amplitude)) return unknown(SCGeometryFailureReason::Unrepresentable);
            const double u0 = span == 0.0 ? 0.0 : 0.0;
            const double u1 = span == 0.0 ? 0.0 : 1.0;
            const double theta0 = angleStart + angleSweep * u0;
            const double theta1 = angleStart + angleSweep * u1;
            if (!Finite(theta0) || !Finite(theta1) || std::max(std::abs(theta0), std::abs(theta1)) > 0x1p48)
                return unknown(SCGeometryFailureReason::NoProof);
            if (amplitude == 0.0)
            {
                if (!consumeIteration(2))
                    return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                if (depthConstant == nearDepth || depthConstant == farDepth)
                {
                    auto source = SCCurveDepthBoundarySource::None;
                    if (depthConstant == nearDepth) source |= SCCurveDepthBoundarySource::NearDepth;
                    if (depthConstant == farDepth) source |= SCCurveDepthBoundarySource::FarDepth;
                    appendEvent(range.min, source | SCCurveDepthBoundarySource::CoPlanarStart);
                    appendEvent(range.max, source | SCCurveDepthBoundarySource::CoPlanarEnd);
                }
            }
            else if (angleSweep != 0.0)
            {
                const double phase = std::atan2(sineCoefficient, cosineCoefficient);
                for (const auto [depth, source] : {
                         std::pair{nearDepth, SCCurveDepthBoundarySource::NearDepth},
                         std::pair{farDepth, SCCurveDepthBoundarySource::FarDepth}})
                {
                    if (!consumeIteration())
                        return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                    const double normalized = (depth - depthConstant) / amplitude;
                    if (!Finite(normalized)) return unknown(SCGeometryFailureReason::Unrepresentable);
                    if (normalized < -1.0 || normalized > 1.0) continue;
                    const double offset = std::acos(std::clamp(normalized, -1.0, 1.0));
                    for (const double baseAngle : {phase + offset, phase - offset})
                    {
                        const double minimumK = std::ceil((std::min(theta0, theta1) - baseAngle) / twoPi);
                        const double maximumK = std::floor((std::max(theta0, theta1) - baseAngle) / twoPi);
                        if (!Finite(minimumK) || !Finite(maximumK) || maximumK - minimumK >
                            static_cast<double>(tolerance.maxRootIsolationNodes))
                            return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                        for (double k = minimumK; k <= maximumK; k += 1.0)
                        {
                            const double angle = baseAngle + k * twoPi;
                            const double u = (angle - theta0) / angleSweep;
                            const double parameter = std::lerp(range.min, range.max, u);
                            if (!Finite(parameter)) return unknown(SCGeometryFailureReason::Unrepresentable);
                            if (!consumeIteration() ||
                                (parameter >= range.min && parameter <= range.max &&
                                 !appendRootEvent(parameter, source)))
                                return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
                        }
                    }
                }
            }
            else
            {
                if (!consumeIteration(2))
                    return unknown(SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof);
            }
        }
        if (range.min == range.max)
        {
            auto source = SCCurveDepthBoundarySource::None;
            for (const Event& event : events) source |= event.source;
            events.assign(1, Event{range.min, source});
        }
        std::sort(events.begin(), events.end(), [](const Event& a, const Event& b)
        {
            if (a.parameter != b.parameter) return a.parameter < b.parameter;
            return static_cast<std::uint32_t>(a.source) < static_cast<std::uint32_t>(b.source);
        });
        std::vector<Event> uniqueEvents;
        for (const Event& event : events)
        {
            if (!uniqueEvents.empty() && uniqueEvents.back().parameter == event.parameter)
                uniqueEvents.back().source |= event.source;
            else
                uniqueEvents.push_back(event);
        }
        events = std::move(uniqueEvents);

        const auto hasSource = [](SCCurveDepthBoundarySource source, SCCurveDepthBoundarySource flag)
        {
            return (static_cast<std::uint32_t>(source) & static_cast<std::uint32_t>(flag)) != 0;
        };
        std::vector<double> partition;
        partition.reserve(events.size());
        for (const Event& event : events)
        {
            partition.push_back(event.parameter);
            double depth = 0.0;
            if (!depthAt(event.parameter, depth)) return unknown(SCGeometryFailureReason::Unrepresentable);
            if ((depth >= nearDepth && depth <= farDepth) ||
                hasSource(event.source, SCCurveDepthBoundarySource::NearDepth) ||
                hasSource(event.source, SCCurveDepthBoundarySource::FarDepth))
                result.payload.boundaries.push_back({event.parameter, event.source, 0.0, true, true});
        }
        const auto boundaryIndex = [&](double parameter) -> std::optional<std::size_t>
        {
            for (std::size_t i = 0; i < result.payload.boundaries.size(); ++i)
                if (result.payload.boundaries[i].parameter == parameter) return i;
            return std::nullopt;
        };
        for (std::size_t i = 1; i < partition.size(); ++i)
        {
            const double first = partition[i - 1];
            const double last = partition[i];
            const double middle = std::midpoint(first, last);
            double depth = 0.0;
            if (!depthAt(middle, depth)) return unknown(SCGeometryFailureReason::Unrepresentable);
            if (depth >= nearDepth && depth <= farDepth)
                result.payload.visibleIntervals.push_back({{first, last}, boundaryIndex(first), boundaryIndex(last)});
        }
        std::vector<SCCurveDepthVisibleInterval3d> mergedIntervals;
        for (const auto& interval : result.payload.visibleIntervals)
        {
            if (!mergedIntervals.empty() &&
                mergedIntervals.back().parameterRange.max == interval.parameterRange.min)
            {
                mergedIntervals.back().parameterRange.max = interval.parameterRange.max;
                mergedIntervals.back().endBoundaryIndex = interval.endBoundaryIndex;
            }
            else
            {
                mergedIntervals.push_back(interval);
            }
        }
        result.payload.visibleIntervals = std::move(mergedIntervals);        for (const Event& event : events)
        {
            double depth = 0.0;
            if (!depthAt(event.parameter, depth)) return unknown(SCGeometryFailureReason::Unrepresentable);
            const bool onDepthBoundary = hasSource(event.source, SCCurveDepthBoundarySource::NearDepth) ||
                hasSource(event.source, SCCurveDepthBoundarySource::FarDepth);
            const bool visible = (depth >= nearDepth && depth <= farDepth) || onDepthBoundary;
            const bool covered = std::any_of(result.payload.visibleIntervals.begin(), result.payload.visibleIntervals.end(),
                [&](const auto& interval)
                { return event.parameter >= interval.parameterRange.min && event.parameter <= interval.parameterRange.max; });
            if (visible && !covered)
            {
                const auto index = boundaryIndex(event.parameter);
                result.payload.visibleIntervals.push_back({{event.parameter, event.parameter}, index, index});
            }
        }
        std::sort(result.payload.visibleIntervals.begin(), result.payload.visibleIntervals.end(),
            [](const auto& a, const auto& b)
            {
                if (a.parameterRange.min != b.parameterRange.min)
                    return a.parameterRange.min < b.parameterRange.min;
                return a.parameterRange.max < b.parameterRange.max;
            });
        result.payload.quality = SCGeometryResultQuality::Exact;
        result.state = result.payload.visibleIntervals.empty() ? SCGeometryOperationState::NoResult
                                                               : SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }
    SCCurveSamplingResult3d SampleCurve(const SCCadCurve3d& curve, const SCIntervald& range,
        double maxPhysicalError, std::size_t maxSamples, const SCCadGeometryTolerance& tolerance,
        const SCCurveSamplingOptions& options)
    {
        SCCurveSamplingResult3d result{};
        result.evidence=Evidence();
        if(!tolerance.IsValid()||!range.IsValid()||!Finite(maxPhysicalError)||
           maxPhysicalError<0.0||maxSamples==0)
        { result.evidence.reasons=SCGeometryFailureReason::InvalidInput;return result; }
        if(!PeriodicContractAllows(curve,tolerance,result.state,result.evidence.reasons))return result;
        if(!curve.IsValid(tolerance.geometry))
        { result.evidence.reasons=SCGeometryFailureReason::InvalidInput;return result; }
        if(range.min<curve.StartParameter()||range.max>curve.EndParameter())
        { result.evidence.reasons=SCGeometryFailureReason::InvalidParameterRange;return result; }
        result.payload.parameterRange=range;
        const auto* line=dynamic_cast<const SCLineCurve3d*>(curve.SourceCurve());
        if(range.min==range.max)
        {
            if(maxSamples<1){result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded;return result;}
            const auto point=curve.PointAt(range.min);if(!point.IsValid()){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result;}
            result.payload.samples.push_back({range.min,false,point});
            result.payload.quality=SCGeometryResultQuality::Exact;result.payload.achievedError=0.0;result.payload.achievedErrorValid=true;result.payload.errorProven=true;
            result.state=SCGeometryOperationState::HasResult;result.payloadValid=true;result.evidence.reasons=SCGeometryFailureReason::None;return result;
        }
        if(line)
        {
            if(maxSamples<2){result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded;return result;}
            auto a=curve.PointAt(range.min),b=curve.PointAt(range.max);if(!a.IsValid()||!b.IsValid()){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result;}
            result.payload.samples={{range.min,false,a},{range.max,false,b}};result.payload.quality=SCGeometryResultQuality::Exact;result.payload.achievedError=0;result.payload.achievedErrorValid=true;result.payload.errorProven=true;
            result.state=SCGeometryOperationState::HasResult;result.payloadValid=true;result.evidence.reasons=SCGeometryFailureReason::None;return result;
        }
        SCArcSegment3d arc{};
        if(curve.TryGetArcSegment(arc))
        {
            if(maxPhysicalError==0.0){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result;}
            if(maxSamples<2){result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded;return result;}
            const auto domain=curve.ParameterRange();const double span=domain.max-domain.min;
            const double ua=span==0.0?0.0:(range.min-domain.min)/span;
            const double ub=span==0.0?0.0:(range.max-domain.min)/span;
            const double sweep=std::abs(arc.signedSweepRad*(ub-ua));
            if(!Finite(sweep)){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result;}
            const std::size_t budget=maxSamples-1;
            const double minimumPieces=std::ceil(sweep/std::numbers::pi);
            if(!Finite(minimumPieces)||minimumPieces>=static_cast<double>(maxSamples)){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded;return result;}
            std::size_t low=std::max<std::size_t>(1,static_cast<std::size_t>(minimumPieces));
            const auto upperError=[&](std::size_t pieces){const double quarter=sweep/(4.0*static_cast<double>(pieces));const double sine=std::sin(quarter);const double raw=2.0*arc.radius*sine*sine;const double roundoff=64.0*std::numeric_limits<double>::epsilon()*std::max(arc.radius,raw);return std::nextafter(raw+roundoff,std::numeric_limits<double>::infinity());};
            if(!Finite(upperError(low))){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result;}
            if(upperError(low)>maxPhysicalError){std::size_t left=low,right=budget;while(left<right){const auto mid=left+(right-left)/2;if(upperError(mid)<=maxPhysicalError)right=mid;else left=mid+1;}low=left;}
            const double achieved=upperError(low);
            if(!Finite(achieved)||achieved>maxPhysicalError){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded|SCGeometryFailureReason::NoProof;return result;}
            result.payload.samples.reserve(low+1);
            for(std::size_t i=0;i<=low;++i){const double parameter=i==0?range.min:(i==low?range.max:std::lerp(range.min,range.max,static_cast<double>(i)/static_cast<double>(low)));const auto point=curve.PointAt(parameter);if(!Finite(parameter)||!point.IsValid()){result.payload.samples.clear();result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result;}if(!result.payload.samples.empty()&&parameter<=result.payload.samples.back().parameter){result.payload.samples.clear();result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result;}result.payload.samples.push_back({parameter,false,point});}
            result.payload.quality=SCGeometryResultQuality::VerifiedApproximation;result.payload.achievedError=achieved;result.payload.achievedErrorValid=true;result.payload.errorProven=true;
            result.state=SCGeometryOperationState::HasResult;result.payloadValid=true;result.evidence.reasons=SCGeometryFailureReason::None;return result;
        }
        if(const auto* conic=dynamic_cast<const SCAffineConic3d*>(curve.SourceCurve()))
        {
            if(maxPhysicalError==0.0)
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
            if(maxSamples<2)
            { result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded;return result; }
            const auto domain=conic->ParameterRange();
            const double domainSpan=domain.max-domain.min;
            const double rangeSpan=range.max-range.min;
            if(!Finite(domainSpan)||!Finite(rangeSpan)||domainSpan<=0.0)
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result; }
            const double u0=(range.min-domain.min)/domainSpan;
            const double u1=(range.max-domain.min)/domainSpan;
            const double angleSpan=std::abs(conic->SweepAngle()*(u1-u0));
            const double axisScale=conic->AxisU().Length()+conic->AxisV().Length();
            const auto& center=conic->Center();
            const double coordinateScale=std::max({1.0,std::abs(center.x)+axisScale,std::abs(center.y)+axisScale,std::abs(center.z)+axisScale});
            const double roundoff=128.0*std::numeric_limits<double>::epsilon()*coordinateScale;
            if(!Finite(angleSpan)||!Finite(axisScale)||!Finite(roundoff))
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result; }
            const double availableError=maxPhysicalError-roundoff;
            if(availableError<=0.0)
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
            const bool fullPeriodicRange=conic->IsPeriodic(tolerance.geometry) &&
                range.min==domain.min && range.max==domain.max;
            const bool repeatCanonicalEndpoint=fullPeriodicRange && options.repeatPeriodicStart;
            const std::size_t maximumPieces=fullPeriodicRange && !repeatCanonicalEndpoint ? maxSamples : maxSamples-1;
            const double required=angleSpan*std::sqrt(axisScale/(8.0*availableError));
            if(!Finite(required)||required>=static_cast<double>(std::numeric_limits<std::size_t>::max())||
               required>static_cast<double>(maximumPieces))
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded|SCGeometryFailureReason::NoProof;return result; }
            const std::size_t minimumPieces=fullPeriodicRange?3u:1u;
            const std::size_t pieces=std::max<std::size_t>(minimumPieces,static_cast<std::size_t>(std::ceil(required)));
            const std::size_t outputCount=fullPeriodicRange && !repeatCanonicalEndpoint ? pieces : pieces+1;
            if(outputCount>maxSamples)
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded;return result; }
            const double perPieceAngle=angleSpan/static_cast<double>(pieces);
            double achieved=std::nextafter(axisScale*perPieceAngle*perPieceAngle/8.0+roundoff,std::numeric_limits<double>::infinity());
            if(!Finite(achieved)||achieved>maxPhysicalError)
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof|SCGeometryFailureReason::SampleBudgetExceeded;return result; }
            result.payload.samples.reserve(outputCount);
            const auto evaluatePoint=[&](double parameter, SCPoint3d& point)->bool {
                const auto evaluated=conic->EvaluateWithStatus(parameter,0,tolerance);
                if(evaluated.state!=SCGeometryOperationState::HasResult||!evaluated.payloadValid||!evaluated.payload.point.IsValid())
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=evaluated.evidence.reasons|SCGeometryFailureReason::NoProof;return false; }
                point=evaluated.payload.point;
                return true;
            };
            SCPoint3d periodicEnd{};
            if(fullPeriodicRange)
            {
                SCPoint3d firstPoint{};
                if(!evaluatePoint(range.min,firstPoint)||!evaluatePoint(range.max,periodicEnd))
                    return result;
                const double closureError=std::hypot(firstPoint.x-periodicEnd.x,firstPoint.y-periodicEnd.y,
                                                     firstPoint.z-periodicEnd.z);
                if(!Finite(closureError)||closureError>tolerance.geometry.distanceEpsilon)
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
                achieved=std::nextafter(achieved+closureError,std::numeric_limits<double>::infinity());
                if(!Finite(achieved)||achieved>maxPhysicalError)
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
            }
            const std::size_t lastIndex=fullPeriodicRange&&!repeatCanonicalEndpoint?pieces-1:pieces;
            for(std::size_t i=0;i<=lastIndex;++i)
            {
                const double parameter=i==0?range.min:(i==pieces?range.max:std::lerp(range.min,range.max,static_cast<double>(i)/static_cast<double>(pieces)));
                SCPoint3d point{};
                if(i==pieces&&fullPeriodicRange) point=periodicEnd;
                else if(!evaluatePoint(parameter,point)) { result.payload.samples.clear();return result; }
                if(!result.payload.samples.empty()&&parameter<=result.payload.samples.back().parameter)
                { result.payload.samples.clear();result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
                result.payload.samples.push_back({parameter,i==pieces&&repeatCanonicalEndpoint,point});
            }
            result.payload.quality=SCGeometryResultQuality::VerifiedApproximation;result.payload.achievedError=achieved;
            result.payload.achievedErrorValid=true;result.payload.errorProven=true;result.state=SCGeometryOperationState::HasResult;
            result.payloadValid=true;result.evidence.reasons=SCGeometryFailureReason::None;return result;
        }
        if(const auto* nurbs=dynamic_cast<const SCNurbsCurve3d*>(curve.SourceCurve()))
        {
            if(maxPhysicalError==0.0)
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
            if(maxSamples<2)
            { result.evidence.reasons=SCGeometryFailureReason::SampleBudgetExceeded;return result; }
            if(nurbs->IsPeriodic())
            {
                const auto contract=nurbs->ValidatePeriodicContract(tolerance);
                if(contract.state!=SCGeometryOperationState::HasResult||!contract.payloadValid)
                { result.state=contract.state;result.evidence.reasons=contract.evidence.reasons;return result; }
                if(!contract.payload.valid)
                { result.evidence.reasons=SCGeometryFailureReason::PeriodicContractInvalid;return result; }
            }
            const auto domain=nurbs->ParameterRange();
            const bool fullPeriodicRange=nurbs->IsPeriodic()&&range.min==domain.min&&range.max==domain.max;
            const bool repeatCanonicalEndpoint=fullPeriodicRange&&options.repeatPeriodicStart;
            const std::size_t internalLimit=fullPeriodicRange&&!repeatCanonicalEndpoint&&maxSamples<std::numeric_limits<std::size_t>::max()
                ?maxSamples+1:maxSamples;
            auto unknown=[&](SCGeometryFailureReason reasons)
            {
                result.state=SCGeometryOperationState::Unknown;
                result.evidence.reasons=reasons|SCGeometryFailureReason::NoProof;
                if(!result.payload.samples.empty())
                {
                    result.payload.quality=SCGeometryResultQuality::UnverifiedApproximation;
                    result.payload.achievedErrorValid=false;
                    result.payload.errorProven=false;
                    result.payloadValid=true;
                }
                return result;
            };
            const auto distanceToSegment=[](const SCPoint3d& point,const SCPoint3d& first,const SCPoint3d& last)->double
            {
                const SCVector3d chord=last-first;
                const double scale=std::max({std::abs(chord.x),std::abs(chord.y),std::abs(chord.z)});
                if(!Finite(scale))return std::numeric_limits<double>::infinity();
                if(scale==0.0)return std::hypot(point.x-first.x,point.y-first.y,point.z-first.z);
                const SCVector3d scaled=chord/scale;
                const double scaledLength=std::hypot(scaled.x,scaled.y,scaled.z);
                const SCVector3d unit=scaled/scaledLength;
                const SCVector3d offset=point-first;
                const double length=scale*scaledLength;
                const double along=std::clamp(Dot(offset,unit),0.0,length);
                const SCPoint3d nearest=first+unit*along;
                return std::hypot(point.x-nearest.x,point.y-nearest.y,point.z-nearest.z);
            };
            const auto parameterBreaks=[&]()
            {
                std::vector<double> values{range.min};
                const auto& knots=nurbs->Knots();
                for(std::size_t i=static_cast<std::size_t>(nurbs->Degree());i<nurbs->ControlPoints().size();++i)
                    if(knots[i]>range.min&&knots[i]<range.max)values.push_back(knots[i]);
                values.push_back(range.max);
                std::sort(values.begin(),values.end());
                values.erase(std::unique(values.begin(),values.end()),values.end());
                return values;
            }();
            const auto firstPoint=curve.PointAt(range.min);
            if(!firstPoint.IsValid())return unknown(SCGeometryFailureReason::Unrepresentable);
            result.payload.samples.push_back({range.min,false,firstPoint});
            std::size_t emitted=1;
            double achieved=0.0;
            SCGeometryFailureReason subdivisionFailure=SCGeometryFailureReason::NoProof;
            for(std::size_t interval=1;interval<parameterBreaks.size();++interval)
            {
                const double intervalStart=parameterBreaks[interval-1];
                const double intervalEnd=parameterBreaks[interval];
                const double middle=std::midpoint(intervalStart,intervalEnd);
                std::size_t span=static_cast<std::size_t>(nurbs->Degree());
                for(;span<nurbs->ControlPoints().size();++span)
                    if(nurbs->Knots()[span]<nurbs->Knots()[span+1]&&middle>=nurbs->Knots()[span]&&middle<=nurbs->Knots()[span+1])break;
                if(span>=nurbs->ControlPoints().size())return unknown(SCGeometryFailureReason::NoProof);
                std::vector<Detail::HomogeneousNurbsControl> fullControls,restricted;
                double coordinateScale=1.0;
                if(!Detail::BezierControlsForNurbsSpan(*nurbs,span,fullControls,coordinateScale))
                    return unknown(SCGeometryFailureReason::NoProof);
                const double knotSpan=nurbs->Knots()[span+1]-nurbs->Knots()[span];
                const double firstUnit=(intervalStart-nurbs->Knots()[span])/knotSpan;
                const double lastUnit=(intervalEnd-nurbs->Knots()[span])/knotSpan;
                if(!Detail::RestrictNurbsBezierControls(fullControls,firstUnit,lastUnit,restricted))
                    return unknown(SCGeometryFailureReason::NoProof);

                std::function<bool(const std::vector<Detail::HomogeneousNurbsControl>&,double,double,std::size_t)> subdivide;
                subdivide=[&](const std::vector<Detail::HomogeneousNurbsControl>& controls,double start,double end,std::size_t depth)->bool
                {
                    SCPoint3d hullStart{},hullEnd{};
                    if(!Detail::NurbsBezierControlPoint(controls.front(),coordinateScale,hullStart)||
                       !Detail::NurbsBezierControlPoint(controls.back(),coordinateScale,hullEnd))return false;
                    double hullError=0.0;
                    for(const auto& control:controls)
                    {
                        SCPoint3d point{};
                        if(!Detail::NurbsBezierControlPoint(control,coordinateScale,point))return false;
                        hullError=std::max(hullError,distanceToSegment(point,hullStart,hullEnd));
                    }
                    double minimumWeight=1.0;
                    for(const auto& control:controls)minimumWeight=std::min(minimumWeight,control.weight);
                    double roundoff=0.0;
                    if(!Detail::NurbsBezierRoundoffBound(nurbs->Degree(),depth,coordinateScale,minimumWeight,roundoff))
                        return false;
                    const double startError=distanceToSegment(curve.PointAt(start),hullStart,hullStart);
                    const double endError=distanceToSegment(curve.PointAt(end),hullEnd,hullEnd);
                    const double bound=std::nextafter(hullError+std::max(startError,endError)+roundoff,
                                                      std::numeric_limits<double>::infinity());
                    if(!Finite(bound))return false;
                    if(bound<=maxPhysicalError)
                    {
                        if(emitted>=internalLimit)
                        { subdivisionFailure=SCGeometryFailureReason::SampleBudgetExceeded;return false; }
                        const auto endpoint=curve.PointAt(end);
                        if(!endpoint.IsValid())return false;
                        if(end<=result.payload.samples.back().parameter)return false;
                        result.payload.samples.push_back({end,false,endpoint});
                        ++emitted;
                        achieved=std::max(achieved,bound);
                        return true;
                    }
                    if(depth>=tolerance.maxSubdivisionDepth)
                    { subdivisionFailure=SCGeometryFailureReason::SubdivisionDepthExceeded;return false; }
                    const double parameterMiddle=std::midpoint(start,end);
                    if(!(parameterMiddle>start&&parameterMiddle<end))return false;
                    std::vector<Detail::HomogeneousNurbsControl> left,right;
                    Detail::SplitNurbsBezierControls(controls,left,right);
                    return subdivide(left,start,parameterMiddle,depth+1)&&subdivide(right,parameterMiddle,end,depth+1);
                };
                subdivisionFailure=SCGeometryFailureReason::NoProof;
                if(!subdivide(restricted,intervalStart,intervalEnd,0))return unknown(subdivisionFailure);
            }
            if(fullPeriodicRange)
            {
                if(result.payload.samples.empty())return unknown(SCGeometryFailureReason::NoProof);
                const auto& start=result.payload.samples.front().point;
                const auto& end=result.payload.samples.back().point;
                const double closure=std::hypot(start.x-end.x,start.y-end.y,start.z-end.z);
                if(!Finite(closure)||closure>tolerance.geometry.distanceEpsilon)
                    return unknown(SCGeometryFailureReason::PeriodicContractInvalid);
                achieved=std::nextafter(achieved+closure,std::numeric_limits<double>::infinity());
                if(achieved>maxPhysicalError)return unknown(SCGeometryFailureReason::NoProof);
                if(repeatCanonicalEndpoint)result.payload.samples.back().canonicalEndpoint=true;
                else result.payload.samples.pop_back();
            }
            result.payload.quality=SCGeometryResultQuality::VerifiedApproximation;
            result.payload.achievedError=achieved;result.payload.achievedErrorValid=true;result.payload.errorProven=true;
            result.state=SCGeometryOperationState::HasResult;result.payloadValid=true;result.evidence.reasons=SCGeometryFailureReason::None;
            return result;
        }
        result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::UnsupportedCurve|SCGeometryFailureReason::NoProof;
        return result;
    }

    SCCadGeometryCapabilities GetCadGeometryCapabilities()
    {
        SCCadGeometryCapabilities result{};
        result.algorithmVersion = 4;
        result.bulgeToArc = true;
        result.boundsLineArcNurbs = true;
        result.boundsAffineConic = true;
        result.cadValidation = true;
        result.affineConicTransform = true;
        result.transformedCurveView = true;
        result.controlledSampling = true;
        result.periodicNurbsParameter = true;
        result.curveDepthClipping = true;
        result.curveCurveIntersection = true;
        return result;
    }

    SCCadGeometryValidationResult ValidateCadGeometry(const SCPoint2d& point, const SCCadGeometryTolerance& tolerance)
    {
        if(!tolerance.IsValid())return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,SCGeometryFailureReason::InvalidInput);
        if (const auto coordinate = FirstNonFiniteCoordinate({point.x, point.y}))
            return NonFiniteCoordinateFailure(*coordinate);
        return ValidationSuccess(true);
    }
    SCCadGeometryValidationResult ValidateCadGeometry(const SCVector2d& vector, const SCCadGeometryTolerance& tolerance)
    {
        if(!tolerance.IsValid())return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,SCGeometryFailureReason::InvalidInput);
        if (const auto coordinate = FirstNonFiniteCoordinate({vector.x, vector.y}))
            return NonFiniteCoordinateFailure(*coordinate);
        const double length=vector.Length();if(!Finite(length)||length<=0.0||std::abs(length-1.0)>tolerance.unitLengthEpsilon)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidNormal,SCGeometryFailureReason::InvalidNormal);
        return ValidationSuccess(true);
    }
    SCCadGeometryValidationResult ValidateCadGeometry(const SCArcSegment2d& arc,const SCCadGeometryTolerance& tolerance)
    {
        if(!tolerance.IsValid())return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,SCGeometryFailureReason::InvalidInput);
        if(!arc.center.IsValid()||!Finite(arc.radius)||!Finite(arc.startAngle)||!Finite(arc.sweepAngle))
            return ValidationObjectFailure(SCCadGeometryValidationIssue::NonFinite,SCGeometryFailureReason::NonFinite);
        if(arc.radius<=tolerance.geometry.distanceEpsilon||arc.sweepAngle==0.0)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::Degenerate,SCGeometryFailureReason::Degenerate);
        return arc.IsValid(tolerance.geometry.distanceEpsilon)?ValidationSuccess(true):
            ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidBasis,SCGeometryFailureReason::InvalidBasis);
    }

    SCCadGeometryValidationResult ValidateCadGeometry(const SCPoint3d& point, const SCCadGeometryTolerance& tolerance)
    {
        if (!tolerance.IsValid()) return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,
                                                              SCGeometryFailureReason::InvalidInput);
        if (const auto coordinate = FirstNonFiniteCoordinate({point.x, point.y, point.z}))
            return NonFiniteCoordinateFailure(*coordinate);
        return ValidationSuccess(true);
    }

    SCCadGeometryValidationResult ValidateCadGeometry(const SCVector3d& vector, const SCCadGeometryTolerance& tolerance)
    {
        if (!tolerance.IsValid()) return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,
                                                              SCGeometryFailureReason::InvalidInput);
        if (const auto coordinate = FirstNonFiniteCoordinate({vector.x, vector.y, vector.z}))
            return NonFiniteCoordinateFailure(*coordinate);
        const double length = vector.Length();
        if (!Finite(length) || length <= 0.0 || std::abs(length - 1.0) > tolerance.unitLengthEpsilon)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidNormal, SCGeometryFailureReason::InvalidNormal);
        return ValidationSuccess(true);
    }

    SCCadGeometryValidationResult ValidateCadGeometry(const SCTransform3d& transform,
                                                       const SCCadGeometryTolerance& tolerance)
    {
        if (!tolerance.IsValid()) return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,
                                                              SCGeometryFailureReason::InvalidInput);
        if (!transform.IsValid())
        {
            if (const auto coordinate = FirstNonFiniteCoordinate({
                    transform.linear.m00, transform.linear.m01, transform.linear.m02,
                    transform.linear.m10, transform.linear.m11, transform.linear.m12,
                    transform.linear.m20, transform.linear.m21, transform.linear.m22,
                    transform.translation.x, transform.translation.y, transform.translation.z}))
                return NonFiniteCoordinateFailure(*coordinate);
            return ValidationObjectFailure(SCCadGeometryValidationIssue::NonFinite,
                                           SCGeometryFailureReason::NonFinite);
        }
        const auto rank = Detail::VerifyTransformRank3d(transform.linear);
        if (rank == Detail::TransformRank3d::Singular)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::SingularTransform,
                                           SCGeometryFailureReason::SingularTransform);
        if (rank == Detail::TransformRank3d::Unknown)
        {
            auto result = ValidationFailure(SCCadGeometryValidationIssue::None, SCGeometryFailureReason::NoProof);
            result.state = SCGeometryOperationState::Unknown;
            return result;
        }
        const auto condition = Detail::ClassifyTransformCondition3d(
            transform.linear, tolerance.relativeSingularValueEpsilon);
        if (condition == Detail::TransformCondition3d::IllConditioned)
        {
            auto result=ValidationSuccess(true,SCCadGeometryValidationIssue::IllConditionedTransform);
            result.evidence.reasons=SCGeometryFailureReason::IllConditionedTransform;
            return result;
        }
        if (condition == Detail::TransformCondition3d::Unknown)
        {
            auto result=ValidationFailure(SCCadGeometryValidationIssue::None, SCGeometryFailureReason::NoProof);
            result.state=SCGeometryOperationState::Unknown;
            return result;
        }
        return ValidationSuccess(true);
    }

    SCCadGeometryValidationResult ValidateCadGeometry(const SCArcSegment3d& arc,
                                                       const SCCadGeometryTolerance& tolerance)
    {
        if (!tolerance.IsValid()) return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,
                                                              SCGeometryFailureReason::InvalidInput);
        if (!arc.center.IsValid() || !arc.unitNormal.IsValid() || !arc.startRadialUnit.IsValid() ||
            !Finite(arc.radius) || !Finite(arc.signedSweepRad))
            return ValidationObjectFailure(SCCadGeometryValidationIssue::NonFinite, SCGeometryFailureReason::NonFinite);
        SCVector3d normal{};
        if (!UnitVector(arc.unitNormal, tolerance.unitLengthEpsilon, normal))
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidNormal, SCGeometryFailureReason::InvalidNormal);
        if (!UnitVector(arc.startRadialUnit, tolerance.unitLengthEpsilon, normal) ||
            std::abs(Dot(arc.unitNormal, arc.startRadialUnit)) > tolerance.geometry.angleEpsilon)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidBasis, SCGeometryFailureReason::InvalidBasis);
        if (arc.radius <= tolerance.geometry.distanceEpsilon || arc.signedSweepRad == 0.0)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::Degenerate, SCGeometryFailureReason::Degenerate);
        return ValidationSuccess(true);
    }

    SCCadGeometryValidationResult ValidateCadGeometry(const SCAffineConic3d& conic,
                                                       const SCCadGeometryTolerance& tolerance)
    {
        if (!tolerance.IsValid()) return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,
                                                              SCGeometryFailureReason::InvalidInput);
        if (!conic.Center().IsValid() || !conic.AxisU().IsValid() || !conic.AxisV().IsValid() ||
            !Finite(conic.StartAngle()) || !Finite(conic.SweepAngle()))
            return ValidationObjectFailure(SCCadGeometryValidationIssue::NonFinite,
                                           SCGeometryFailureReason::NonFinite);
        if (!conic.ParameterRange().IsValid())
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidParameterRange,
                                           SCGeometryFailureReason::InvalidParameterRange);
        if (std::abs(conic.SweepAngle()) <= tolerance.geometry.angleEpsilon)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::Degenerate,
                                           SCGeometryFailureReason::Degenerate);
        if (!conic.IsValid(tolerance.geometry))
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidBasis,
                                           SCGeometryFailureReason::InvalidBasis);
        return ValidationSuccess(true);
    }

    SCCadGeometryValidationResult ValidateCadGeometry(const SCNurbsCurve3d& curve,
                                                       const SCCadGeometryTolerance& tolerance)
    {
        if (!tolerance.IsValid())
            return ValidationFailure(SCCadGeometryValidationIssue::InvalidTolerance,
                                     SCGeometryFailureReason::InvalidInput);

        const auto& controlPoints = curve.ControlPoints();
        const auto& knots = curve.Knots();
        const auto& weights = curve.Weights();
        const int degree = curve.Degree();
        const std::size_t count = controlPoints.size();
        if (degree < 1 || count <= static_cast<std::size_t>(degree) ||
            knots.size() != count + static_cast<std::size_t>(degree) + 1)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidKnot,
                                           SCGeometryFailureReason::InvalidKnot);

        for (std::size_t i = 0; i < controlPoints.size(); ++i)
        {
            if (!controlPoints[i].IsValid())
            {
                SCCadGeometryValidationLocation location{};
                location.controlPointIndex = i;
                return ValidationObjectFailure(SCCadGeometryValidationIssue::NonFinite,
                                               SCGeometryFailureReason::NonFinite, location);
            }
        }
        if (weights.size() != count)
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidWeight,
                                           SCGeometryFailureReason::InvalidWeight);
        for (std::size_t i = 0; i < weights.size(); ++i)
        {
            if (!Finite(weights[i]) || weights[i] <= 0.0)
            {
                SCCadGeometryValidationLocation location{};
                location.weightIndex = i;
                const auto issue = Finite(weights[i]) ? SCCadGeometryValidationIssue::InvalidWeight
                                                       : SCCadGeometryValidationIssue::NonFinite;
                const auto reason = Finite(weights[i]) ? SCGeometryFailureReason::InvalidWeight
                                                        : SCGeometryFailureReason::NonFinite;
                return ValidationObjectFailure(issue, reason, location);
            }
        }
        std::size_t knotMultiplicity = 0;
        for (std::size_t i = 0; i < knots.size(); ++i)
        {
            if (!Finite(knots[i]) || (i > 0 && knots[i] < knots[i - 1]))
            {
                SCCadGeometryValidationLocation location{};
                location.knotIndex = i;
                const auto issue = Finite(knots[i]) ? SCCadGeometryValidationIssue::InvalidKnot
                                                     : SCCadGeometryValidationIssue::NonFinite;
                const auto reason = Finite(knots[i]) ? SCGeometryFailureReason::InvalidKnot
                                                      : SCGeometryFailureReason::NonFinite;
                return ValidationObjectFailure(issue, reason, location);
            }
            knotMultiplicity = i > 0 && knots[i] == knots[i - 1] ? knotMultiplicity + 1 : 1;
            if (knotMultiplicity > static_cast<std::size_t>(degree) + 1)
            {
                SCCadGeometryValidationLocation location{};
                location.knotIndex = i;
                return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidKnot,
                                               SCGeometryFailureReason::InvalidKnot, location);
            }
        }
        if (!(knots[static_cast<std::size_t>(degree)] < knots[count]))
            return ValidationObjectFailure(SCCadGeometryValidationIssue::InvalidParameterRange,
                                           SCGeometryFailureReason::InvalidParameterRange);
        if (curve.IsPeriodic()) return curve.ValidatePeriodicContract(tolerance);
        return ValidationSuccess(true);
    }
}
