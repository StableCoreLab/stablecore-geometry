#include "Core/PolylineTopology2d.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include "Core/Intersection.h"
#include "Core/Relation.h"
#include "Geometry2d/SCArcSegment2d.h"
#include "Geometry2d/SCLineSegment2d.h"

namespace Geometry
{
    namespace
    {
        bool ValidEps(double eps) { return std::isfinite(eps) && eps > 0.0; }
        SCSharedEdgeResult2d InvalidShared() { return {}; }

        bool GetLine(const SCPolyline2d& polyline, std::size_t index, SCLineSegment2d& line)
        {
            auto segment = polyline.SegmentAt(index);
            if (!segment || segment->Kind() != SCSegmentKind2d::Line) return false;
            line = static_cast<const SCLineSegment2d&>(*segment);
            return line.startPoint.IsValid() && line.endPoint.IsValid();
        }

        bool PreflightIntersectLineLine(const SCLineSegment2d& first, const SCLineSegment2d& second, double eps)
        {
            const SCPoint2d p = first.startPoint;
            const SCPoint2d q = second.startPoint;
            const SCVector2d r = first.endPoint - first.startPoint;
            const SCVector2d s = second.endPoint - second.startPoint;
            const SCVector2d qp = q - p;
            const double firstLength = std::hypot(r.x, r.y);
            const double secondLength = std::hypot(s.x, s.y);
            if (!r.IsValid() || !s.IsValid() || !qp.IsValid() || !std::isfinite(firstLength) ||
                !std::isfinite(secondLength) || firstLength <= eps || secondLength <= eps)
                return false;

            const double firstParameterTolerance = eps / firstLength;
            const double secondParameterTolerance = eps / secondLength;
            const double determinant = Cross(r, s);
            const double offsetCross = Cross(qp, r);
            const double parallelThreshold = eps * std::max(firstLength, secondLength);
            const double collinearThreshold = eps * firstLength;
            if (!std::isfinite(firstParameterTolerance) || !std::isfinite(secondParameterTolerance) ||
                !std::isfinite(determinant) || !std::isfinite(offsetCross) ||
                !std::isfinite(parallelThreshold) || !std::isfinite(collinearThreshold))
                return false;

            const auto pointOnFirst = [&](double parameter, SCPoint2d& point) {
                point = {p.x + r.x * parameter, p.y + r.y * parameter};
                return point.IsValid();
            };
            if (std::abs(determinant) <= parallelThreshold)
            {
                if (std::abs(offsetCross) > collinearThreshold) return true;
                const double rr = Dot(r, r);
                const double ss = Dot(s, s);
                const SCVector2d secondEndFromFirst = second.endPoint - p;
                if (!(rr > 0.0) || !(ss > 0.0) || !std::isfinite(rr) || !std::isfinite(ss) ||
                    !secondEndFromFirst.IsValid())
                    return false;
                double t0 = Dot(qp, r) / rr;
                double t1 = Dot(secondEndFromFirst, r) / rr;
                if (!std::isfinite(t0) || !std::isfinite(t1)) return false;
                if (t0 > t1) std::swap(t0, t1);
                const double overlapStart = std::max(0.0, t0);
                const double overlapEnd = std::min(1.0, t1);
                if (!std::isfinite(overlapStart) || !std::isfinite(overlapEnd)) return false;
                if (overlapEnd + firstParameterTolerance < overlapStart) return true;
                SCPoint2d firstPoint{}, secondPoint{};
                if (!pointOnFirst(overlapStart, firstPoint) || !pointOnFirst(overlapEnd, secondPoint)) return false;
                const SCVector2d firstOffset = firstPoint - second.startPoint;
                const SCVector2d secondOffset = secondPoint - second.startPoint;
                const double firstParameterOnSecond = Dot(firstOffset, s) / ss;
                const double secondParameterOnSecond = Dot(secondOffset, s) / ss;
                return firstOffset.IsValid() && secondOffset.IsValid() &&
                    std::isfinite(firstParameterOnSecond) && std::isfinite(secondParameterOnSecond);
            }

            const double numeratorFirst = Cross(qp, s);
            const double t = numeratorFirst / determinant;
            const double u = offsetCross / determinant;
            if (!std::isfinite(numeratorFirst) || !std::isfinite(t) || !std::isfinite(u)) return false;
            if (t < -firstParameterTolerance || t > 1.0 + firstParameterTolerance ||
                u < -secondParameterTolerance || u > 1.0 + secondParameterTolerance)
                return true;
            const double clampedT = std::clamp(t, 0.0, 1.0);
            SCPoint2d intersectionPoint{};
            return pointOnFirst(clampedT, intersectionPoint);
        }

        struct SharedEdgeCandidate
        {
            SCSharedEdgeSpan2d span{};
            double aStartParameter{0.0};
        };

        bool AddOverlap(std::vector<SharedEdgeCandidate>& candidates, const SCLineSegment2d& a,
                        const SCLineSegment2d& b, std::size_t ai, std::size_t bi, double eps)
        {
            const auto hits = IntersectAll(a, b, eps);
            for (const auto& hit : hits)
            {
                if (hit.kind != SCIntersectionKind2d::Overlap) continue;
                if (hit.pointCount != 2 || !hit.points[0].IsValid() || !hit.points[1].IsValid()) return false;
                const auto& p0 = hit.points[0];
                const auto& p1 = hit.points[1];
                const double length = std::hypot(p1.point.x - p0.point.x, p1.point.y - p0.point.y);
                if (!std::isfinite(length)) return false;
                if (length <= eps) continue;
                const bool firstIsStart = p0.point.x < p1.point.x ||
                    (p0.point.x == p1.point.x && p0.point.y <= p1.point.y);
                const auto& start = firstIsStart ? p0 : p1;
                const auto& end = firstIsStart ? p1 : p0;
                candidates.push_back({{ai, bi, start.point, end.point, length,
                                      start.parameterOnFirst < end.parameterOnFirst,
                                      start.parameterOnSecond < end.parameterOnSecond},
                                     start.parameterOnFirst});
            }
            return true;
        }

        double NormalizeAngle(double angle)
        {
            const double twoPi = 2.0 * std::numbers::pi_v<double>;
            angle = std::fmod(angle, twoPi);
            return angle < 0.0 ? angle + twoPi : angle;
        }

        double SignedAngleDelta(double start, double end)
        {
            return NormalizeAngle(end - start);
        }

        double ArcParameter(const SCArcSegment2d& segment, double angle)
        {
            if (segment.sweepAngle >= 0.0)
                return SignedAngleDelta(segment.startAngle, angle) / segment.sweepAngle;
            return -SignedAngleDelta(angle, segment.startAngle) / segment.sweepAngle;
        }

        bool ProjectArc(const SCPoint2d& point, const SCArcSegment2d& segment,
                        double eps, SCPoint2d& projected, double& parameter, double& distance)
        {
            if (!segment.IsValid(eps)) return false;
            const double dx = 0.5 * point.x - 0.5 * segment.center.x;
            const double dy = 0.5 * point.y - 0.5 * segment.center.y;
            const double angle = std::atan2(dy, dx);
            const double raw = ArcParameter(segment, angle);
            const double length = segment.Length(eps);
            if (!std::isfinite(raw) || !std::isfinite(length) || !(length > 0.0)) return false;
            if (raw > 1.0)
            {
                const SCPoint2d start = segment.StartPoint();
                const SCPoint2d end = segment.EndPoint();
                const double startDistance = std::hypot(point.x - start.x, point.y - start.y);
                const double endDistance = std::hypot(point.x - end.x, point.y - end.y);
                if (!std::isfinite(startDistance) || !std::isfinite(endDistance)) return false;
                parameter = startDistance <= endDistance ? 0.0 : 1.0;
            }
            else parameter = std::clamp(raw, 0.0, 1.0);
            projected = segment.PointAt(parameter, eps);
            distance = std::hypot(point.x - projected.x, point.y - projected.y);
            return projected.IsValid() && std::isfinite(distance);
        }

        bool ProjectLine(const SCPoint2d& point, const SCLineSegment2d& segment,
                         double eps, SCPoint2d& projected, double& parameter, double& distance)
        {
            const SCVector2d direction = segment.endPoint - segment.startPoint;
            const double length = std::hypot(direction.x, direction.y);
            if (!std::isfinite(length) || !(length > eps)) return false;
            const SCVector2d unit{direction.x / length, direction.y / length};
            const double dx = 0.5 * point.x - 0.5 * segment.startPoint.x;
            const double dy = 0.5 * point.y - 0.5 * segment.startPoint.y;
            const double raw = ((dx * unit.x + dy * unit.y) / length) * 2.0;
            if (!std::isfinite(raw)) return false;
            parameter = std::clamp(raw, 0.0, 1.0);
            projected = {std::lerp(segment.startPoint.x, segment.endPoint.x, parameter),
                         std::lerp(segment.startPoint.y, segment.endPoint.y, parameter)};
            distance = std::hypot(point.x - projected.x, point.y - projected.y);
            return projected.IsValid() && std::isfinite(distance);
        }
    }

    SCSharedEdgeResult2d FindSharedEdges(const SCPolyline2d& a, const SCPolyline2d& b, double eps)
    {
        if (!ValidEps(eps) || !a.IsClosed() || !b.IsClosed() || a.VertexCount() < 3 || b.VertexCount() < 3 ||
            !a.IsValid(eps) || !b.IsValid(eps)) return InvalidShared();
        SCSharedEdgeResult2d result;
        result.valid = true;
        result.epsUsed = eps;
        if (a.HasNonLineSegments() || b.HasNonLineSegments()) return result;
        std::vector<SharedEdgeCandidate> candidates;
        for (std::size_t ai = 0; ai < a.SegmentCount(); ++ai)
        {
            SCLineSegment2d first;
            if (!GetLine(a, ai, first)) return InvalidShared();
            for (std::size_t bi = 0; bi < b.SegmentCount(); ++bi)
            {
                SCLineSegment2d second;
                if (!GetLine(b, bi, second)) return InvalidShared();
                const double angleEps = std::min(eps, std::nextafter(std::numbers::pi_v<double> / 2.0, 0.0));
                if (!IsParallel(first, second, angleEps)) continue;
                const double angularThreshold = std::min(std::sin(angleEps), std::nextafter(1.0, 0.0));
                const auto relation = ClassifyParallelSegmentProjection(
                    first, second, SCParallelSegmentProjectionTolerance2d{angularThreshold, eps});
                if (relation == SCParallelSegmentProjectionRelation2d::InvalidInput) return InvalidShared();
                if (relation != SCParallelSegmentProjectionRelation2d::PositiveLengthIntersection) continue;
                if (!PreflightIntersectLineLine(first, second, eps)) return InvalidShared();
                if (!AddOverlap(candidates, first, second, ai, bi, eps)) return InvalidShared();
            }
        }
        std::stable_sort(candidates.begin(), candidates.end(), [](const auto& x, const auto& y) {
            if (x.span.aEdgeIndex != y.span.aEdgeIndex) return x.span.aEdgeIndex < y.span.aEdgeIndex;
            if (x.aStartParameter != y.aStartParameter) return x.aStartParameter < y.aStartParameter;
            if (x.span.bEdgeIndex != y.span.bEdgeIndex) return x.span.bEdgeIndex < y.span.bEdgeIndex;
            if (x.span.startPoint.x != y.span.startPoint.x) return x.span.startPoint.x < y.span.startPoint.x;
            return x.span.startPoint.y < y.span.startPoint.y;
        });
        candidates.erase(std::unique(candidates.begin(), candidates.end(), [](const auto& x, const auto& y) {
            return x.span.aEdgeIndex == y.span.aEdgeIndex && x.span.bEdgeIndex == y.span.bEdgeIndex &&
                   x.span.startPoint.x == y.span.startPoint.x && x.span.startPoint.y == y.span.startPoint.y &&
                   x.span.endPoint.x == y.span.endPoint.x && x.span.endPoint.y == y.span.endPoint.y;
        }), candidates.end());
        result.spans.reserve(candidates.size());
        for (const auto& candidate : candidates) result.spans.push_back(candidate.span);
        return result;
    }

    SCPolylineHitResult2d HitTestNearestSegment(const SCPoint2d& point, const SCPolyline2d& polyline, double eps)
    {
        SCPolylineHitResult2d result;
        if (!ValidEps(eps) || !point.IsValid() || !polyline.IsValid(eps)) return result;
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < polyline.SegmentCount(); ++i)
        {
            auto segment = polyline.SegmentAt(i);
            if (!segment) continue;
            SCPoint2d projected;
            double parameter = 0.0, distance = 0.0;
            bool ok = false;
            if (segment->Kind() == SCSegmentKind2d::Line)
                ok = ProjectLine(point, static_cast<const SCLineSegment2d&>(*segment), eps, projected, parameter, distance);
            else
            {
                ok = ProjectArc(point, static_cast<const SCArcSegment2d&>(*segment), eps,
                                projected, parameter, distance);
            }
            if (ok && distance < best) { best = distance; result = {true, i, projected, distance}; }
        }
        return result;
    }

    SCPolylineHitResult2d HitTestNearestSegment(const SCPoint2d& point, const SCPolyline2d& polyline, double maxDistance, double eps)
    {
        if (!std::isfinite(maxDistance) || maxDistance < 0.0) return {};
        auto result = HitTestNearestSegment(point, polyline, eps);
        if (!result.hit || result.distance > maxDistance) return {};
        return result;
    }

    SCPolyline2d InsertVertexOnEdge(const SCPolyline2d& polyline, std::size_t edgeIndex,
                                    const SCPoint2d& point, double eps)
    {
        if (!ValidEps(eps) || !point.IsValid() || !polyline.IsValid(eps) || polyline.HasNonLineSegments() ||
            edgeIndex >= polyline.SegmentCount()) return {};
        auto segment = polyline.SegmentAt(edgeIndex);
        if (!segment || segment->Kind() != SCSegmentKind2d::Line) return {};
        const auto& line = static_cast<const SCLineSegment2d&>(*segment);
        SCPoint2d projected; double parameter = 0.0, distance = 0.0;
        if (!ProjectLine(point, line, eps, projected, parameter, distance) || distance > eps) return {};
        if (std::hypot(point.x-line.startPoint.x, point.y-line.startPoint.y) <= eps ||
            std::hypot(point.x-line.endPoint.x, point.y-line.endPoint.y) <= eps) return polyline;
        std::vector<SCPoint2d> vertices;
        for (std::size_t i = 0; i < polyline.VertexCount(); ++i)
        {
            vertices.push_back(polyline.VertexAt(i));
            if (i == edgeIndex) vertices.push_back(point);
        }
        return SCPolyline2d(std::move(vertices), polyline.IsClosed() ? SCPolylineClosure::Closed : SCPolylineClosure::Open);
    }
}
