#include "Core/Intersection.h"

#include "Core/Metrics.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Geometry3d/SCTransformedCurve3d.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <numeric>
#include <vector>

namespace Geometry
{
namespace
{
constexpr double kTwoPi = 2.0 * std::numbers::pi;

double Norm(const SCVector3d& v) { return std::hypot(v.x, v.y, v.z); }
bool Finite(double v) { return std::isfinite(v); }
bool InRange(const SCIntervald& r, double p, double eps) { return r.Contains(p, eps); }
enum class ParameterMappingStatus { Mapped, Outside, Invalid };
double ClampParameter(const SCIntervald& r, double p) { return std::clamp(p, r.min, r.max); }

SCGeometryEvidenceStatus Evidence(SCGeometryFailureReason reason)
{
    SCGeometryEvidenceStatus e{};
    e.region = SCGeometryEvidenceState::Verified;
    e.reasons = reason;
    return e;
}

bool ValidQueryRange(const SCIntervald& query, const SCIntervald& source, double eps)
{
    return query.IsValid() && source.IsValid() && Finite(eps) && eps >= 0.0 &&
           query.min >= source.min && query.max <= source.max;
}

bool Supported(const ISCCurve3d& curve)
{
    if (dynamic_cast<const SCLineCurve3d*>(&curve) || dynamic_cast<const SCAffineConic3d*>(&curve) ||
        dynamic_cast<const SCNurbsCurve3d*>(&curve) || dynamic_cast<const SCTransformedCurve3d*>(&curve))
        return true;
    if (const auto* cad = dynamic_cast<const SCCadCurve3d*>(&curve))
    {
        SCArcSegment3d arc{};
        return cad->TryGetArcSegment(arc) || (cad->SourceCurve() && Supported(*cad->SourceCurve()));
    }
    return false;
}

bool TryLine(const ISCCurve3d& curve, SCLine3d& line)
{
    if (const auto* c = dynamic_cast<const SCLineCurve3d*>(&curve)) { line = c->Line(); return true; }
    if (const auto* c = dynamic_cast<const SCNurbsCurve3d*>(&curve))
    {
        const auto range = c->ParameterRange();
        const auto& points = c->ControlPoints();
        const auto& weights = c->Weights();
        if (c->Degree() != 1 || points.size() != 2 || weights.size() != 2 ||
            !range.IsValid() || range.max <= range.min ||
            std::abs(weights[0] - weights[1]) > std::numeric_limits<double>::epsilon() *
                std::max({1.0, std::abs(weights[0]), std::abs(weights[1])})) return false;
        const SCPoint3d start = c->PointAt(range.min);
        const SCPoint3d end = c->PointAt(range.max);
        const double span = range.max - range.min;
        const SCVector3d direction = (end - start) / span;
        line = SCLine3d::FromOriginAndDirection(start - direction * range.min, direction);
        return line.IsValid();
    }
    if (const auto* c = dynamic_cast<const SCTransformedCurve3d*>(&curve))
    {
        SCLine3d sourceLine{};
        if (!c->SourceCurve() || !TryLine(*c->SourceCurve(), sourceLine)) return false;
        const auto range = c->ParameterRange();
        if (!range.IsValid() || range.max <= range.min) return false;
        const SCPoint3d start = c->PointAt(range.min);
        const SCPoint3d end = c->PointAt(range.max);
        const SCVector3d direction = (end - start) / (range.max - range.min);
        line = SCLine3d::FromOriginAndDirection(start - direction * range.min, direction);
        return line.IsValid();
    }
    if (const auto* c = dynamic_cast<const SCCadCurve3d*>(&curve))
        return c->SourceCurve() && TryLine(*c->SourceCurve(), line);
    return false;
}

struct ArcData { SCArcSegment3d arc{}; SCIntervald range{}; };
struct ConicData
{
    SCPoint3d center{};
    SCVector3d axisU{};
    SCVector3d axisV{};
    double startAngle{0.0};
    double sweepAngle{0.0};
    SCIntervald range{};
};

bool TryConic(const ISCCurve3d& curve, ConicData& data)
{
    if (const auto* c = dynamic_cast<const SCAffineConic3d*>(&curve))
    {
        data.center = c->Center(); data.axisU = c->AxisU(); data.axisV = c->AxisV();
        data.startAngle = c->StartAngle(); data.sweepAngle = c->SweepAngle(); data.range = c->ParameterRange();
        return data.range.IsValid();
    }
    if (const auto* c = dynamic_cast<const SCCadCurve3d*>(&curve))
        return c->SourceCurve() && TryConic(*c->SourceCurve(), data);
    return false;
}

bool TryArc(const ISCCurve3d& curve, ArcData& data)
{
    const auto* c = dynamic_cast<const SCCadCurve3d*>(&curve);
    return c && c->TryGetArcSegment(data.arc) && (data.range = curve.ParameterRange()).IsValid();
}

ParameterMappingStatus MapArcParameterAtPoint(const ArcData& data, const SCPoint3d& point,
                                           double& parameter, double angularEpsilon)
{
    const SCVector3d radial = (point - data.arc.center).Normalized();
    const SCVector3d side = Cross(data.arc.unitNormal, data.arc.startRadialUnit);
    if (!radial.IsValid() || !side.IsValid() || data.arc.signedSweepRad == 0.0) return ParameterMappingStatus::Invalid;
    double delta = std::atan2(Dot(radial, side), Dot(radial, data.arc.startRadialUnit));
    if (data.arc.signedSweepRad > 0.0)
    {
        if (delta < 0.0 && delta > -angularEpsilon) delta = 0.0;
        while (delta < 0.0) delta += kTwoPi;
        if (delta > data.arc.signedSweepRad + angularEpsilon) return ParameterMappingStatus::Outside;
    }
    else
    {
        if (delta > 0.0 && delta < angularEpsilon) delta = 0.0;
        while (delta > 0.0) delta -= kTwoPi;
        if (delta < data.arc.signedSweepRad - angularEpsilon) return ParameterMappingStatus::Outside;
    }
    const double unit = delta / data.arc.signedSweepRad;
    if (!Finite(unit)) return ParameterMappingStatus::Invalid;
    if (unit < -angularEpsilon || unit > 1.0 + angularEpsilon) return ParameterMappingStatus::Outside;
    parameter = data.range.min + (data.range.max - data.range.min) * std::clamp(unit, 0.0, 1.0);
    return Finite(parameter) ? ParameterMappingStatus::Mapped : ParameterMappingStatus::Invalid;
}

ParameterMappingStatus MapConicParameterAtPoint(const ConicData& data, const SCPoint3d& point,
                                              double& parameter, double angularEpsilon)
{
    const SCVector3d value = point - data.center;
    const double aa = Dot(data.axisU, data.axisU), ab = Dot(data.axisU, data.axisV), bb = Dot(data.axisV, data.axisV);
    const double determinant = aa * bb - ab * ab;
    if (!Finite(determinant) || std::abs(determinant) <= std::numeric_limits<double>::epsilon()) return ParameterMappingStatus::Invalid;
    const double ru = Dot(value, data.axisU), rv = Dot(value, data.axisV);
    const double x = (ru * bb - rv * ab) / determinant;
    const double y = (rv * aa - ru * ab) / determinant;
    if (!Finite(x) || !Finite(y)) return ParameterMappingStatus::Invalid;
    if (std::abs(x * x + y * y - 1.0) > 1e-7) return ParameterMappingStatus::Outside;
    double delta = std::atan2(y, x) - data.startAngle;
    if (data.sweepAngle > 0.0)
    {
        while (delta < 0.0) delta += kTwoPi;
        if (delta > data.sweepAngle + angularEpsilon) return ParameterMappingStatus::Outside;
    }
    else
    {
        while (delta > 0.0) delta -= kTwoPi;
        if (delta < data.sweepAngle - angularEpsilon) return ParameterMappingStatus::Outside;
    }
    const double unit = delta / data.sweepAngle;
    if (!Finite(unit)) return ParameterMappingStatus::Invalid;
    if (unit < -angularEpsilon || unit > 1.0 + angularEpsilon) return ParameterMappingStatus::Outside;
    parameter = data.range.min + (data.range.max - data.range.min) * std::clamp(unit, 0.0, 1.0);
    return Finite(parameter) ? ParameterMappingStatus::Mapped : ParameterMappingStatus::Invalid;
}
SCPoint3d ConicPointAtPhase(const ConicData& data, double phase)
{
    return data.center + data.axisU * std::cos(phase) + data.axisV * std::sin(phase);
}

SCPoint3d ArcPointAtPhase(const ArcData& data, double phase)
{
    const SCVector3d side = Cross(data.arc.unitNormal, data.arc.startRadialUnit);
    return data.arc.center + (data.arc.startRadialUnit * std::cos(phase) + side * std::sin(phase)) * data.arc.radius;
}

double ArcPhaseAtPoint(const ArcData& data, const SCPoint3d& point)
{
    const SCVector3d radial = (point - data.arc.center).Normalized();
    const SCVector3d side = Cross(data.arc.unitNormal, data.arc.startRadialUnit);
    return std::atan2(Dot(radial, side), Dot(radial, data.arc.startRadialUnit));
}

bool AddPoint(SCCurveCurveIntersections3dWithStatus& result, const ISCCurve3d& first,
              const SCIntervald& firstRange, const ISCCurve3d& second, const SCIntervald& secondRange,
              double firstParameter, double secondParameter, const SCGeometryTolerance3d& tolerance,
              SCCurveIntersectionKind kind)
{
    if (!InRange(firstRange, firstParameter, tolerance.parameterEpsilon) ||
        !InRange(secondRange, secondParameter, tolerance.parameterEpsilon)) return false;
    firstParameter = ClampParameter(firstRange, firstParameter);
    secondParameter = ClampParameter(secondRange, secondParameter);
    const SCPoint3d firstPoint = first.PointAt(firstParameter);
    const SCPoint3d secondPoint = second.PointAt(secondParameter);
    if (!firstPoint.IsValid() || !secondPoint.IsValid()) return false;
    const double residual = Norm(firstPoint - secondPoint);
    if (!Finite(residual) || residual > tolerance.distanceEpsilon) return false;
    for (const auto& old : result.intersections)
        if (std::abs(old.firstParameter - firstParameter) <= tolerance.parameterEpsilon &&
            std::abs(old.secondParameter - secondParameter) <= tolerance.parameterEpsilon) return true;
    SCCurveCurveIntersection3d hit{};
    hit.firstParameter = firstParameter; hit.secondParameter = secondParameter;
    hit.firstPoint = firstPoint; hit.secondPoint = secondPoint;
    hit.point = SCPoint3d{std::midpoint(firstPoint.x, secondPoint.x),
                          std::midpoint(firstPoint.y, secondPoint.y),
                          std::midpoint(firstPoint.z, secondPoint.z)};
    hit.kind = kind; hit.residual = residual; hit.residualBound = residual;
    hit.residualValid = true; hit.residualBoundValid = true;
    if (!hit.IsValid()) return false;
    result.intersections.push_back(hit);
    return true;
}

bool AddPointIfInQuery(SCCurveCurveIntersections3dWithStatus& result, const ISCCurve3d& first,
                      const SCIntervald& firstRange, const ISCCurve3d& second,
                      const SCIntervald& secondRange, double firstParameter, double secondParameter,
                      const SCGeometryTolerance3d& tolerance, SCCurveIntersectionKind kind)
{
    if (!InRange(firstRange, firstParameter, tolerance.parameterEpsilon) ||
        !InRange(secondRange, secondParameter, tolerance.parameterEpsilon))
        return true;
    return AddPoint(result, first, firstRange, second, secondRange,
                    firstParameter, secondParameter, tolerance, kind);
}

void FinalizeDiscrete(SCCurveCurveIntersections3dWithStatus& result)
{
    std::sort(result.intersections.begin(), result.intersections.end(), [](const auto& a, const auto& b) {
        return a.firstParameter != b.firstParameter ? a.firstParameter < b.firstParameter :
                                                       a.secondParameter < b.secondParameter;
    });
    result.state = result.intersections.empty() ? SCGeometryOperationState::NoResult :
                                                   SCGeometryOperationState::HasResult;
    result.payloadValid = true;
    result.evidence.hit = result.intersections.empty() ? SCGeometryEvidenceState::NotApplicable :
                                                          SCGeometryEvidenceState::Verified;
    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
}

bool AddLineLine(const ISCCurve3d& firstCurve, const SCIntervald& firstRange,
                 const ISCCurve3d& secondCurve, const SCIntervald& secondRange,
                 SCCurveCurveIntersections3dWithStatus& result, const SCGeometryTolerance3d& tolerance)
{
    SCLine3d first{}, second{};
    if (!TryLine(firstCurve, first) || !TryLine(secondCurve, second)) return false;
    const SCVector3d cross = Cross(first.direction, second.direction);
    const double cross2 = cross.LengthSquared();
    const double d1 = Norm(first.direction), d2 = Norm(second.direction);
    const SCVector3d delta = second.origin - first.origin;
    if (!Finite(cross2) || !Finite(d1) || !Finite(d2)) return false;
    if (cross2 <= tolerance.angleEpsilon * tolerance.angleEpsilon * d1 * d1 * d2 * d2)
    {
        const double separation = Norm(Cross(delta, first.direction)) / d1;
        if (!Finite(separation) || separation > tolerance.distanceEpsilon)
        {
            result.state = SCGeometryOperationState::NoResult; result.payloadValid = true;
            result.evidence = Evidence(SCGeometryFailureReason::None);
            result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
            return true;
        }
        const double d1Squared = Dot(first.direction, first.direction);
        const double alpha = Dot(second.direction, first.direction) / d1Squared;
        const double offset = Dot(delta, first.direction) / d1Squared;
        if (!Finite(alpha) || std::abs(alpha) <= tolerance.parameterEpsilon) return false;
        const double mapped0 = offset + alpha * secondRange.min;
        const double mapped1 = offset + alpha * secondRange.max;
        const SCIntervald mapped{std::min(mapped0, mapped1), std::max(mapped0, mapped1)};
        const SCIntervald overlap{std::max(firstRange.min, mapped.min), std::min(firstRange.max, mapped.max)};
        if (overlap.min > overlap.max + tolerance.parameterEpsilon)
        {
            result.state = SCGeometryOperationState::NoResult; result.payloadValid = true;
            result.evidence = Evidence(SCGeometryFailureReason::None);
            result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
            return true;
        }
        const double first0 = overlap.min, first1 = overlap.max;
        const double second0 = (first0 - offset) / alpha, second1 = (first1 - offset) / alpha;
        if (std::abs(first1 - first0) <= tolerance.parameterEpsilon)
        {
            if (!AddPointIfInQuery(result, firstCurve, firstRange, secondCurve, secondRange, first0,
                                   std::midpoint(second0, second1), tolerance, SCCurveIntersectionKind::Point))
                return false;
            result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
        }
        SCCurveCurveOverlap3d overlapResult{};
        overlapResult.firstParameterRange = {first0, first1};
        overlapResult.secondParameterRange = {std::min(second0, second1), std::max(second0, second1)};
        overlapResult.firstStartPoint = firstCurve.PointAt(first0);
        overlapResult.firstEndPoint = firstCurve.PointAt(first1);
        overlapResult.secondStartPoint = secondCurve.PointAt(second0);
        overlapResult.secondEndPoint = secondCurve.PointAt(second1);
        overlapResult.reverseParameterization = alpha < 0.0;
        overlapResult.residualBound = std::max(Norm(overlapResult.firstStartPoint - overlapResult.secondStartPoint),
                                                Norm(overlapResult.firstEndPoint - overlapResult.secondEndPoint));
        overlapResult.residualBoundValid = Finite(overlapResult.residualBound) &&
                                            overlapResult.residualBound <= tolerance.distanceEpsilon;
        if (!overlapResult.IsValid()) return false;
        result.overlaps.push_back(overlapResult);
        result.state = SCGeometryOperationState::NonUnique; result.payloadValid = true;
        result.evidence = Evidence(SCGeometryFailureReason::NonUnique);
        result.evidence.hit = SCGeometryEvidenceState::Verified;
        return true;
    }
    const double firstParameter = Dot(Cross(delta, second.direction), cross) / cross2;
    const double secondParameter = Dot(Cross(delta, first.direction), cross) / cross2;
    if (!Finite(firstParameter) || !Finite(secondParameter) ||
        Norm(first.PointAt(firstParameter) - second.PointAt(secondParameter)) > tolerance.distanceEpsilon)
    {
        result.state = SCGeometryOperationState::NoResult; result.payloadValid = true;
        result.evidence = Evidence(SCGeometryFailureReason::None);
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        return true;
    }
    if (!AddPointIfInQuery(result, firstCurve, firstRange, secondCurve, secondRange,
                           firstParameter, secondParameter, tolerance, SCCurveIntersectionKind::Point))
        return false;
    result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
}

bool AddLineConic(const ISCCurve3d& firstCurve, const SCIntervald& firstRange,
                  const ISCCurve3d& secondCurve, const SCIntervald& secondRange,
                  SCCurveCurveIntersections3dWithStatus& result,
                  const SCGeometryTolerance3d& tolerance, bool firstIsLine)
{
    SCLine3d line{}; ConicData conic{};
    if (firstIsLine ? (!TryLine(firstCurve, line) || !TryConic(secondCurve, conic))
                    : (!TryLine(secondCurve, line) || !TryConic(firstCurve, conic))) return false;
    if (std::abs(conic.sweepAngle) > kTwoPi + tolerance.angleEpsilon)
        return false;
    const SCIntervald& conicQueryRange = firstIsLine ? secondRange : firstRange;
    const double conicParameterSpan = conic.range.max - conic.range.min;
    const double conicQueryAngularSpan = conicParameterSpan > 0.0
        ? std::abs(conic.sweepAngle *
                   (conicQueryRange.max - conicQueryRange.min) / conicParameterSpan)
        : 0.0;
    if (!Finite(conicQueryAngularSpan) || conicQueryAngularSpan > kTwoPi + tolerance.angleEpsilon)
        return false;
    const SCVector3d normal = Cross(conic.axisU, conic.axisV);
    const double denominator = Dot(normal, line.direction);
    const double offset = Dot(normal, conic.center - line.origin);
    std::vector<double> parameters;
    bool tangent = false;
    if (std::abs(denominator) > tolerance.angleEpsilon * Norm(normal) * Norm(line.direction))
        parameters.push_back(offset / denominator);
    else if (std::abs(offset) <= tolerance.distanceEpsilon * Norm(normal))
    {
        const double aa = Dot(conic.axisU, conic.axisU), ab = Dot(conic.axisU, conic.axisV), bb = Dot(conic.axisV, conic.axisV);
        const double determinant = aa * bb - ab * ab;
        if (!Finite(determinant) || std::abs(determinant) <= std::numeric_limits<double>::epsilon()) return false;
        const SCVector3d originValue = line.origin - conic.center;
        const SCVector3d directionValue = line.direction;
        const double ou = (Dot(originValue, conic.axisU) * bb - Dot(originValue, conic.axisV) * ab) / determinant;
        const double ov = (Dot(originValue, conic.axisV) * aa - Dot(originValue, conic.axisU) * ab) / determinant;
        const double du = (Dot(directionValue, conic.axisU) * bb - Dot(directionValue, conic.axisV) * ab) / determinant;
        const double dv = (Dot(directionValue, conic.axisV) * aa - Dot(directionValue, conic.axisU) * ab) / determinant;
        const double qa = du * du + dv * dv, qb = 2.0 * (ou * du + ov * dv), qc = ou * ou + ov * ov - 1.0;
        const double discriminant = qb * qb - 4.0 * qa * qc;
        if (!Finite(discriminant)) return false;
        if (std::abs(qa) <= std::numeric_limits<double>::epsilon()) return false;
        if (discriminant < -tolerance.distanceEpsilon * tolerance.distanceEpsilon)
        { result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true; }
        if (std::abs(discriminant) <= tolerance.distanceEpsilon * tolerance.distanceEpsilon)
        {
            tangent = true;
            parameters.push_back(-qb / (2.0 * qa));
        }
        else
        {
            const double root = std::sqrt(std::max(0.0, discriminant));
            parameters.push_back((-qb - root) / (2.0 * qa));
            parameters.push_back((-qb + root) / (2.0 * qa));
        }
    }
    for (const double lineParameter : parameters)
    {
        const SCPoint3d point = line.PointAt(lineParameter);
        double conicParameter = 0.0;
        if (!point.IsValid()) return false;
        const ParameterMappingStatus mapping =
            MapConicParameterAtPoint(conic, point, conicParameter, tolerance.angleEpsilon);
        if (mapping == ParameterMappingStatus::Invalid) return false;
        if (mapping == ParameterMappingStatus::Outside) continue;
        if (!AddPointIfInQuery(result, firstCurve, firstRange, secondCurve, secondRange,
                               firstIsLine ? lineParameter : conicParameter,
                               firstIsLine ? conicParameter : lineParameter, tolerance,
                               tangent ? SCCurveIntersectionKind::Tangent : SCCurveIntersectionKind::Point))
            return false;
    }
    result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
}

bool AddLineArc(const ISCCurve3d& firstCurve, const SCIntervald& firstRange,
                const ISCCurve3d& secondCurve, const SCIntervald& secondRange,
                SCCurveCurveIntersections3dWithStatus& result,
                const SCGeometryTolerance3d& tolerance, bool firstIsLine)
{
    SCLine3d line{}; ArcData arc{};
    if (firstIsLine ? (!TryLine(firstCurve, line) || !TryArc(secondCurve, arc))
                    : (!TryLine(secondCurve, line) || !TryArc(firstCurve, arc))) return false;
    if (std::abs(arc.arc.signedSweepRad) > kTwoPi + tolerance.angleEpsilon)
        return false;
    const SCIntervald& arcQueryRange = firstIsLine ? secondRange : firstRange;
    const double arcParameterSpan = arc.range.max - arc.range.min;
    const double arcQueryAngularSpan = arcParameterSpan > 0.0
        ? std::abs(arc.arc.signedSweepRad *
                   (arcQueryRange.max - arcQueryRange.min) / arcParameterSpan)
        : 0.0;
    if (!Finite(arcQueryAngularSpan) || arcQueryAngularSpan > kTwoPi + tolerance.angleEpsilon)
        return false;
    const double denominator = Dot(arc.arc.unitNormal, line.direction);
    const double offset = Dot(arc.arc.unitNormal, arc.arc.center - line.origin);
    std::vector<double> lineParameters;
    bool tangent = false;
    if (std::abs(denominator) > tolerance.angleEpsilon * Norm(line.direction))
        lineParameters.push_back(offset / denominator);
    else if (std::abs(offset) <= tolerance.distanceEpsilon)
    {
        const SCVector3d relative = line.origin - arc.arc.center;
        const double a = Dot(line.direction, line.direction);
        const double b = 2.0 * Dot(relative, line.direction);
        const double c = Dot(relative, relative) - arc.arc.radius * arc.arc.radius;
        const double discriminant = b * b - 4.0 * a * c;
        if (!Finite(discriminant)) return false;
        if (discriminant < -tolerance.distanceEpsilon * tolerance.distanceEpsilon)
        {
            result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
        }
        if (std::abs(discriminant) <= tolerance.distanceEpsilon * tolerance.distanceEpsilon)
        {
            tangent = true;
            lineParameters.push_back(-b / (2.0 * a));
        }
        else
        {
            const double root = std::sqrt(std::max(0.0, discriminant));
            lineParameters.push_back((-b - root) / (2.0 * a));
            lineParameters.push_back((-b + root) / (2.0 * a));
        }
    }
    for (double lineParameter : lineParameters)
    {
        const SCPoint3d point = line.PointAt(lineParameter);
        double arcParameter = 0.0;
        if (!point.IsValid()) return false;
        if (std::abs(Norm(point - arc.arc.center) - arc.arc.radius) > tolerance.distanceEpsilon) continue;
        const ParameterMappingStatus mapping =
            MapArcParameterAtPoint(arc, point, arcParameter, tolerance.angleEpsilon);
        if (mapping == ParameterMappingStatus::Invalid) return false;
        if (mapping == ParameterMappingStatus::Outside) continue;
        if (!AddPointIfInQuery(result, firstCurve, firstRange, secondCurve, secondRange,
                               firstIsLine ? lineParameter : arcParameter,
                               firstIsLine ? arcParameter : lineParameter, tolerance,
                               tangent ? SCCurveIntersectionKind::Tangent : SCCurveIntersectionKind::Point))
            return false;
    }
    result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
}

bool AddArcArc(const ISCCurve3d& firstCurve, const SCIntervald& firstRange,
               const ISCCurve3d& secondCurve, const SCIntervald& secondRange,
               SCCurveCurveIntersections3dWithStatus& result, const SCGeometryTolerance3d& tolerance)
{
    ArcData first{}, second{};
    if (!TryArc(firstCurve, first) || !TryArc(secondCurve, second)) return false;
    if (std::abs(first.arc.signedSweepRad) > kTwoPi + tolerance.angleEpsilon ||
        std::abs(second.arc.signedSweepRad) > kTwoPi + tolerance.angleEpsilon)
        return false;
    const double normalAngle = Norm(Cross(first.arc.unitNormal, second.arc.unitNormal));
    const SCVector3d centers = second.arc.center - first.arc.center;
    if (normalAngle > tolerance.angleEpsilon) return false;
    if (std::abs(Dot(first.arc.unitNormal, centers)) > tolerance.distanceEpsilon)
    {
        result.state = SCGeometryOperationState::NoResult; result.payloadValid = true;
        result.evidence = Evidence(SCGeometryFailureReason::None);
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        return true;
    }
    const double distance = Norm(centers);
    const bool sameCircle = distance <= tolerance.distanceEpsilon &&
                            std::abs(first.arc.radius - second.arc.radius) <= tolerance.distanceEpsilon;
    if (sameCircle)
    {
        const auto appendOverlap = [&](double first0, double first1, double second0, double second1)
        {
            SCCurveCurveOverlap3d overlap{};
            overlap.firstParameterRange = {std::min(first0, first1), std::max(first0, first1)};
            overlap.secondParameterRange = {std::min(second0, second1), std::max(second0, second1)};
            overlap.firstStartPoint = firstCurve.PointAt(first0);
            overlap.firstEndPoint = firstCurve.PointAt(first1);
            overlap.secondStartPoint = secondCurve.PointAt(second0);
            overlap.secondEndPoint = secondCurve.PointAt(second1);
            overlap.reverseParameterization = (first1 - first0) * (second1 - second0) < 0.0;
            overlap.residualBound = std::max(
                Norm(overlap.firstStartPoint - overlap.secondStartPoint),
                Norm(overlap.firstEndPoint - overlap.secondEndPoint));
            overlap.residualBoundValid = Finite(overlap.residualBound) &&
                                         overlap.residualBound <= tolerance.distanceEpsilon;
            if (!overlap.IsValid()) return false;
            result.overlaps.push_back(overlap);
            return true;
        };
        const double firstParameterSpan = first.range.max - first.range.min;
        const double secondParameterSpan = second.range.max - second.range.min;
        const double firstQueryAngularSpan = firstParameterSpan > 0.0
            ? std::abs(first.arc.signedSweepRad * (firstRange.max - firstRange.min) / firstParameterSpan)
            : 0.0;
        const double secondQueryAngularSpan = secondParameterSpan > 0.0
            ? std::abs(second.arc.signedSweepRad * (secondRange.max - secondRange.min) / secondParameterSpan)
            : 0.0;
        if (!Finite(firstQueryAngularSpan) || !Finite(secondQueryAngularSpan) ||
            firstQueryAngularSpan > kTwoPi + tolerance.angleEpsilon ||
            secondQueryAngularSpan > kTwoPi + tolerance.angleEpsilon)
            return false;
        const bool firstCoversFullCircle = firstParameterSpan > 0.0 &&
            std::abs(first.arc.signedSweepRad * (firstRange.max - firstRange.min) / firstParameterSpan) >=
                kTwoPi - tolerance.angleEpsilon;
        const bool secondCoversFullCircle = secondParameterSpan > 0.0 &&
            std::abs(second.arc.signedSweepRad * (secondRange.max - secondRange.min) / secondParameterSpan) >=
                kTwoPi - tolerance.angleEpsilon;
        if (firstCoversFullCircle || secondCoversFullCircle)
        {
            const bool fullIsFirst = firstCoversFullCircle;
            const ArcData& fullData = fullIsFirst ? first : second;
            const ArcData& partialData = fullIsFirst ? second : first;
            const ISCCurve3d& fullCurve = fullIsFirst ? firstCurve : secondCurve;
            const ISCCurve3d& partialCurve = fullIsFirst ? secondCurve : firstCurve;
            const SCIntervald& fullRange = fullIsFirst ? firstRange : secondRange;
            const SCIntervald& partialRange = fullIsFirst ? secondRange : firstRange;
            const double fullParameterSpan = fullRange.max - fullRange.min;
            const double partialParameterSpan = partialData.range.max - partialData.range.min;
            const double partialAngularSpan = partialParameterSpan > 0.0
                ? std::abs(partialData.arc.signedSweepRad *
                           (partialRange.max - partialRange.min) / partialParameterSpan)
                : 0.0;
            if (!(fullParameterSpan > 0.0) || !(partialParameterSpan > 0.0) ||
                !Finite(partialAngularSpan) || partialAngularSpan <= tolerance.angleEpsilon ||
                partialAngularSpan > kTwoPi + tolerance.angleEpsilon)
                return false;

            double fullStart = 0.0;
            if (MapArcParameterAtPoint(fullData, partialCurve.PointAt(partialRange.min), fullStart,
                                       tolerance.angleEpsilon) != ParameterMappingStatus::Mapped)
                return false;
            const auto fullStartEvaluation = fullCurve.Evaluate(fullStart, 1);
            const auto partialStartEvaluation = partialCurve.Evaluate(partialRange.min, 1);
            if (!fullStartEvaluation.IsValid() || !partialStartEvaluation.IsValid()) return false;
            const double fullTangentLength = Norm(fullStartEvaluation.firstDerivative);
            const double partialTangentLength = Norm(partialStartEvaluation.firstDerivative);
            const double tangentDot = Dot(fullStartEvaluation.firstDerivative,
                                          partialStartEvaluation.firstDerivative);
            if (!Finite(fullTangentLength) || !Finite(partialTangentLength) ||
                !Finite(tangentDot) || fullTangentLength <= 0.0 || partialTangentLength <= 0.0 ||
                std::abs(tangentDot) <= tolerance.angleEpsilon * fullTangentLength * partialTangentLength)
                return false;

            const double fullParameterDistance = fullParameterSpan * partialAngularSpan / kTwoPi;
            const double direction = tangentDot > 0.0 ? 1.0 : -1.0;
            const double unwrappedEnd = fullStart + direction * fullParameterDistance;
            const double partialStart = partialRange.min;
            const double partialEnd = partialRange.max;
            const auto appendPiece = [&](double full0, double full1,
                                         double distance0, double distance1)
            {
                if (std::abs(distance1 - distance0) <= tolerance.parameterEpsilon) return true;
                const double partial0 = partialStart +
                    (partialEnd - partialStart) * distance0 / fullParameterDistance;
                const double partial1 = partialStart +
                    (partialEnd - partialStart) * distance1 / fullParameterDistance;
                return fullIsFirst
                    ? appendOverlap(full0, full1, partial0, partial1)
                    : appendOverlap(partial0, partial1, full0, full1);
            };

            bool appended = false;
            if (unwrappedEnd >= fullRange.min - tolerance.parameterEpsilon &&
                unwrappedEnd <= fullRange.max + tolerance.parameterEpsilon)
            {
                appended = appendPiece(fullStart, std::clamp(unwrappedEnd, fullRange.min, fullRange.max),
                                       0.0, fullParameterDistance);
            }
            else if (direction > 0.0 && unwrappedEnd > fullRange.max)
            {
                const double firstDistance = fullRange.max - fullStart;
                appended = appendPiece(fullStart, fullRange.max, 0.0, firstDistance);
                appended = appendPiece(fullRange.min, unwrappedEnd - fullParameterSpan,
                                       firstDistance, fullParameterDistance) && appended;
            }
            else if (direction < 0.0 && unwrappedEnd < fullRange.min)
            {
                const double firstDistance = fullStart - fullRange.min;
                appended = appendPiece(fullStart, fullRange.min, 0.0, firstDistance);
                appended = appendPiece(fullRange.max, unwrappedEnd + fullParameterSpan,
                                       firstDistance, fullParameterDistance) && appended;
            }
            if (appended)
            {
                std::sort(result.overlaps.begin(), result.overlaps.end(), [](const auto& lhs, const auto& rhs)
                {
                    return lhs.firstParameterRange.min != rhs.firstParameterRange.min
                        ? lhs.firstParameterRange.min < rhs.firstParameterRange.min
                        : lhs.secondParameterRange.min < rhs.secondParameterRange.min;
                });
                result.state = SCGeometryOperationState::NonUnique;
                result.payloadValid = true;
                result.evidence = Evidence(SCGeometryFailureReason::NonUnique);
                result.evidence.hit = SCGeometryEvidenceState::Verified;
                return true;
            }
            return false;
        }
        std::vector<SCPoint3d> boundaryPoints{ArcPointAtPhase(first, 0.0),
                                               firstCurve.PointAt(firstRange.min), firstCurve.PointAt(firstRange.max),
                                               secondCurve.PointAt(secondRange.min), secondCurve.PointAt(secondRange.max)};
        std::vector<double> phases;
        for (const auto& p : boundaryPoints)
        {
            if (!p.IsValid()) return false;
            const double phase = ArcPhaseAtPoint(first, p);
            if (!Finite(phase)) return false;
            const double normalizedPhase = std::fmod(phase + kTwoPi, kTwoPi);
            if (!Finite(normalizedPhase)) return false;
            phases.push_back(normalizedPhase);
        }
        phases.push_back(0.0); phases.push_back(kTwoPi);
        std::sort(phases.begin(), phases.end());
        phases.erase(std::unique(phases.begin(), phases.end(), [&](double a, double b) {
            return std::abs(a - b) <= tolerance.angleEpsilon;
        }), phases.end());
        for (std::size_t i = 0; i + 1 < phases.size(); ++i)
        {
            const double a0 = phases[i], a1 = phases[i + 1];
            if (a1 - a0 <= tolerance.angleEpsilon) continue;
            const SCPoint3d middlePoint = ArcPointAtPhase(first, std::midpoint(a0, a1));
            double fmid = 0.0, smid = 0.0;
            const ParameterMappingStatus firstMiddleStatus =
                MapArcParameterAtPoint(first, middlePoint, fmid, tolerance.angleEpsilon);
            const ParameterMappingStatus secondMiddleStatus =
                MapArcParameterAtPoint(second, middlePoint, smid, tolerance.angleEpsilon);
            if (firstMiddleStatus == ParameterMappingStatus::Invalid ||
                secondMiddleStatus == ParameterMappingStatus::Invalid) return false;
            if (firstMiddleStatus == ParameterMappingStatus::Outside ||
                secondMiddleStatus == ParameterMappingStatus::Outside ||
                !InRange(firstRange, fmid, tolerance.parameterEpsilon) ||
                !InRange(secondRange, smid, tolerance.parameterEpsilon)) continue;
            const SCPoint3d p0 = ArcPointAtPhase(first, a0), p1 = ArcPointAtPhase(first, a1);
            double f0 = 0.0, f1 = 0.0, s0 = 0.0, s1 = 0.0;
            const ParameterMappingStatus firstStartStatus =
                MapArcParameterAtPoint(first, p0, f0, tolerance.angleEpsilon);
            const ParameterMappingStatus firstEndStatus =
                MapArcParameterAtPoint(first, p1, f1, tolerance.angleEpsilon);
            const ParameterMappingStatus secondStartStatus =
                MapArcParameterAtPoint(second, p0, s0, tolerance.angleEpsilon);
            const ParameterMappingStatus secondEndStatus =
                MapArcParameterAtPoint(second, p1, s1, tolerance.angleEpsilon);
            if (firstStartStatus == ParameterMappingStatus::Invalid ||
                firstEndStatus == ParameterMappingStatus::Invalid ||
                secondStartStatus == ParameterMappingStatus::Invalid ||
                secondEndStatus == ParameterMappingStatus::Invalid) return false;
            if (firstStartStatus == ParameterMappingStatus::Outside ||
                firstEndStatus == ParameterMappingStatus::Outside ||
                secondStartStatus == ParameterMappingStatus::Outside ||
                secondEndStatus == ParameterMappingStatus::Outside) continue;
            if (!appendOverlap(f0, f1, s0, s1)) return false;
        }
        std::sort(result.overlaps.begin(), result.overlaps.end(), [](const auto& lhs, const auto& rhs)
        {
            return lhs.firstParameterRange.min != rhs.firstParameterRange.min
                ? lhs.firstParameterRange.min < rhs.firstParameterRange.min
                : lhs.secondParameterRange.min < rhs.secondParameterRange.min;
        });
        std::vector<SCCurveCurveOverlap3d> mergedOverlaps;
        for (const auto& current : result.overlaps)
        {
            if (!mergedOverlaps.empty())
            {
                auto& previous = mergedOverlaps.back();
                const bool firstRangesTouch = std::abs(previous.firstParameterRange.max -
                                                       current.firstParameterRange.min) <= tolerance.parameterEpsilon;
                const bool secondRangesTouch =
                    std::abs(previous.secondParameterRange.max - current.secondParameterRange.min) <=
                        tolerance.parameterEpsilon ||
                    std::abs(previous.secondParameterRange.min - current.secondParameterRange.max) <=
                        tolerance.parameterEpsilon;
                if (firstRangesTouch && secondRangesTouch &&
                    previous.reverseParameterization == current.reverseParameterization)
                {
                    SCCurveCurveOverlap3d merged = previous;
                    merged.firstParameterRange.max = std::max(
                        merged.firstParameterRange.max, current.firstParameterRange.max);
                    merged.secondParameterRange.min = std::min(
                        merged.secondParameterRange.min, current.secondParameterRange.min);
                    merged.secondParameterRange.max = std::max(
                        merged.secondParameterRange.max, current.secondParameterRange.max);
                    const double firstStart = merged.firstParameterRange.min;
                    const double firstEnd = merged.firstParameterRange.max;
                    const double secondStart = merged.reverseParameterization
                        ? merged.secondParameterRange.max : merged.secondParameterRange.min;
                    const double secondEnd = merged.reverseParameterization
                        ? merged.secondParameterRange.min : merged.secondParameterRange.max;
                    merged.firstStartPoint = firstCurve.PointAt(firstStart);
                    merged.firstEndPoint = firstCurve.PointAt(firstEnd);
                    merged.secondStartPoint = secondCurve.PointAt(secondStart);
                    merged.secondEndPoint = secondCurve.PointAt(secondEnd);
                    merged.residualBound = std::max(
                        Norm(merged.firstStartPoint - merged.secondStartPoint),
                        Norm(merged.firstEndPoint - merged.secondEndPoint));
                    merged.residualBoundValid = Finite(merged.residualBound) &&
                        merged.residualBound <= tolerance.distanceEpsilon;
                    if (merged.IsValid())
                    {
                        previous = merged;
                        continue;
                    }
                }
            }
            mergedOverlaps.push_back(current);
        }
        result.overlaps = std::move(mergedOverlaps);
        if (!result.overlaps.empty())
        {
            result.state = SCGeometryOperationState::NonUnique; result.payloadValid = true;
            result.evidence = Evidence(SCGeometryFailureReason::NonUnique);
            result.evidence.hit = SCGeometryEvidenceState::Verified; return true;
        }
        for (const auto& point : boundaryPoints)
        {
            double f = 0.0, s = 0.0;
            const ParameterMappingStatus firstStatus =
                MapArcParameterAtPoint(first, point, f, tolerance.angleEpsilon);
            const ParameterMappingStatus secondStatus =
                MapArcParameterAtPoint(second, point, s, tolerance.angleEpsilon);
            if (firstStatus == ParameterMappingStatus::Invalid ||
                secondStatus == ParameterMappingStatus::Invalid) return false;
            if (firstStatus == ParameterMappingStatus::Mapped &&
                secondStatus == ParameterMappingStatus::Mapped &&
                !AddPointIfInQuery(result, firstCurve, firstRange, secondCurve, secondRange, f, s, tolerance,
                                   SCCurveIntersectionKind::Point))
                return false;
        }
        result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
    }
    if (!(distance > tolerance.distanceEpsilon) || distance > first.arc.radius + second.arc.radius + tolerance.distanceEpsilon ||
        distance < std::abs(first.arc.radius - second.arc.radius) - tolerance.distanceEpsilon)
    {
        result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
    }
    const SCVector3d axis = centers / distance;
    const SCVector3d side = Cross(first.arc.unitNormal, axis);
    const double x = (first.arc.radius * first.arc.radius - second.arc.radius * second.arc.radius + distance * distance) /
                     (2.0 * distance);
    const double h2 = first.arc.radius * first.arc.radius - x * x;
    if (h2 < -tolerance.distanceEpsilon * tolerance.distanceEpsilon)
    {
        result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
    }
    const double h = std::sqrt(std::max(0.0, h2));
    const SCPoint3d base = first.arc.center + axis * x;
    const std::array<SCPoint3d, 2> points{base + side * h, base - side * h};
    for (const auto& point : points)
    {
        double f = 0.0, s = 0.0;
        const ParameterMappingStatus firstStatus =
            MapArcParameterAtPoint(first, point, f, tolerance.angleEpsilon);
        const ParameterMappingStatus secondStatus =
            MapArcParameterAtPoint(second, point, s, tolerance.angleEpsilon);
        if (firstStatus == ParameterMappingStatus::Invalid ||
            secondStatus == ParameterMappingStatus::Invalid) return false;
        if (firstStatus == ParameterMappingStatus::Mapped &&
            secondStatus == ParameterMappingStatus::Mapped &&
            !AddPointIfInQuery(result, firstCurve, firstRange, secondCurve, secondRange, f, s, tolerance,
                               h <= tolerance.distanceEpsilon ? SCCurveIntersectionKind::Tangent : SCCurveIntersectionKind::Point))
            return false;
    }
    result.evidence = Evidence(SCGeometryFailureReason::None); FinalizeDiscrete(result); return true;
}

bool SolveClosest(const ISCCurve3d& first, const SCIntervald& firstRange,
                  const ISCCurve3d& second, const SCIntervald& secondRange,
                  double& u, double& v, const SCGeometryTolerance3d& tolerance)
{
    for (std::size_t i = 0; i < tolerance.maxIntersectionIterations; ++i)
    {
        const auto a = first.Evaluate(u, 1), b = second.Evaluate(v, 1);
        if (!a.IsValid() || !b.IsValid()) return false;
        const SCVector3d d = a.point - b.point;
        const double aa = Dot(a.firstDerivative, a.firstDerivative);
        const double ab = -Dot(a.firstDerivative, b.firstDerivative);
        const double bb = Dot(b.firstDerivative, b.firstDerivative);
        const double det = aa * bb - ab * ab;
        if (!Finite(det) || std::abs(det) <= std::numeric_limits<double>::epsilon() * std::max(1.0, aa * bb))
            return Norm(d) <= tolerance.distanceEpsilon;
        const double ru = -Dot(a.firstDerivative, d), rv = Dot(b.firstDerivative, d);
        const double du = (ru * bb - ab * rv) / det, dv = (aa * rv - ab * ru) / det;
        if (!Finite(du) || !Finite(dv)) return false;
        const double nu = ClampParameter(firstRange, u + du), nv = ClampParameter(secondRange, v + dv);
        u = nu; v = nv;
        if (std::abs(du) <= tolerance.parameterEpsilon && std::abs(dv) <= tolerance.parameterEpsilon)
            return Norm(first.PointAt(u) - second.PointAt(v)) <= tolerance.distanceEpsilon;
    }
    return Norm(first.PointAt(u) - second.PointAt(v)) <= tolerance.distanceEpsilon;
}
}

SCCurveCurveIntersections3dWithStatus IntersectCurvesWithStatus(
    const ISCCurve3d& firstCurve, const SCIntervald& firstRange,
    const ISCCurve3d& secondCurve, const SCIntervald& secondRange,
    const SCGeometryTolerance3d& tolerance)
{
    SCCurveCurveIntersections3dWithStatus result{};
    result.evidence = Evidence(SCGeometryFailureReason::InvalidInput);
    if (!tolerance.IsValid() || !firstCurve.IsValid(tolerance) || !secondCurve.IsValid(tolerance) ||
        !ValidQueryRange(firstRange, firstCurve.ParameterRange(), tolerance.parameterEpsilon) ||
        !ValidQueryRange(secondRange, secondCurve.ParameterRange(), tolerance.parameterEpsilon)) return result;
    if (!Supported(firstCurve) || !Supported(secondCurve))
    {
        result.state = SCGeometryOperationState::Unknown;
        result.evidence = Evidence(SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof);
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Unknown;
        return result;
    }
    if (AddLineLine(firstCurve, firstRange, secondCurve, secondRange, result, tolerance) ||
        AddLineArc(firstCurve, firstRange, secondCurve, secondRange, result, tolerance, true) ||
        AddLineArc(firstCurve, firstRange, secondCurve, secondRange, result, tolerance, false) ||
        AddLineConic(firstCurve, firstRange, secondCurve, secondRange, result, tolerance, true) ||
        AddLineConic(firstCurve, firstRange, secondCurve, secondRange, result, tolerance, false) ||
        AddArcArc(firstCurve, firstRange, secondCurve, secondRange, result, tolerance)) return result;
    result.intersections.clear();
    result.overlaps.clear();
    const SCBox3d firstBounds = firstCurve.Bounds(), secondBounds = secondCurve.Bounds();
    if (firstBounds.IsValid() && secondBounds.IsValid() && !Intersects(firstBounds, secondBounds, tolerance.distanceEpsilon))
    {
        result.state = SCGeometryOperationState::NoResult; result.payloadValid = true;
        result.evidence = Evidence(SCGeometryFailureReason::None);
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified; return result;
    }
    const std::size_t samples = std::clamp<std::size_t>(
        static_cast<std::size_t>(std::sqrt(static_cast<double>(std::max<std::size_t>(1, tolerance.maxIntersectionNodes)))), 2, 64);
    const std::size_t total = samples * samples;
    bool incomplete = total > tolerance.maxIntersectionNodes;
    std::size_t processed = 0;
    for (std::size_t i = 0; i < samples && processed < tolerance.maxIntersectionNodes; ++i)
    {
        const double u0 = std::lerp(firstRange.min, firstRange.max, static_cast<double>(i) / static_cast<double>(samples - 1));
        for (std::size_t j = 0; j < samples && processed < tolerance.maxIntersectionNodes; ++j)
        {
            ++processed;
            const double v0 = std::lerp(secondRange.min, secondRange.max, static_cast<double>(j) / static_cast<double>(samples - 1));
            double u = u0, v = v0;
            if (!SolveClosest(firstCurve, firstRange, secondCurve, secondRange, u, v, tolerance)) continue;
            const auto a = firstCurve.Evaluate(u, 1), b = secondCurve.Evaluate(v, 1);
            if (!a.IsValid() || !b.IsValid()) { incomplete = true; continue; }
            const double scale = std::max({1.0, Norm(a.firstDerivative), Norm(b.firstDerivative)});
            const auto kind = Norm(Cross(a.firstDerivative, b.firstDerivative)) <= tolerance.angleEpsilon * scale
                                  ? SCCurveIntersectionKind::Tangent : SCCurveIntersectionKind::Point;
            AddPoint(result, firstCurve, firstRange, secondCurve, secondRange, u, v, tolerance, kind);
        }
    }
    std::sort(result.intersections.begin(), result.intersections.end(), [](const auto& a, const auto& b) {
        return a.firstParameter != b.firstParameter ? a.firstParameter < b.firstParameter : a.secondParameter < b.secondParameter;
    });
    result.state = SCGeometryOperationState::Unknown;
    result.payloadValid = false;
    const SCGeometryFailureReason reason = incomplete
        ? (SCGeometryFailureReason::SearchIncomplete | SCGeometryFailureReason::NoProof)
        : SCGeometryFailureReason::NoProof;
    result.evidence = Evidence(reason);
    result.evidence.hit = result.intersections.empty() ? SCGeometryEvidenceState::NotApplicable :
                                                          SCGeometryEvidenceState::Unknown;
    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Unknown;
    result.intersections.clear();
    return result;
}
}
