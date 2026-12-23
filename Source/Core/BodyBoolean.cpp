#include "Core/BodyBoolean.h"
#include "Detail/PlanarBodyCsg.h"

#include <algorithm>
#include <numeric>
#include "Support/StableNumerics.h"
#include <array>
#include <cmath>
#include <limits>
#include <iterator>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "Brep/BrepConversion.h"
#include "Brep/PolyhedronFace3d.h"
#include "Brep/PolyhedronLoop3d.h"
#include "../Brep/LoopGeometry.h"
#include "Core/Measure.h"
#include "Core/MeshConversion.h"
#include "Core/Relation.h"
#include "Core/Validation.h"
#include "Geometry2d/SCPolygon2d.h"
#include "Geometry2d/SCPolyline2d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCPlaneSurface.h"
#include "Support/Epsilon.h"

namespace Geometry
{
    namespace
    {
        [[nodiscard]] double ResolveTolerance(const BodyBooleanOptions3d& options)
        {
            return options.tolerance.distanceEpsilon;
        }

        [[nodiscard]] double ResolveAngularTolerance(const BodyBooleanOptions3d& options)
        {
            return options.tolerance.angleEpsilon;
        }

        [[nodiscard]] BodyBooleanResult3d MakeInvalidInputResult()
        {
            BodyBooleanResult3d result;
            result.issue = BodyBooleanIssue3d::InvalidInput;
            result.message =
                "Body boolean input must satisfy the valid closed single-shell manifold contract, including "
                "consistent edge endpoints and planar face boundaries.";
            return result;
        }

        [[nodiscard]] BodyBooleanResult3d MakeUnsupportedResult()
        {
            BodyBooleanResult3d result;
            result.issue = BodyBooleanIssue3d::UnsupportedOperation;
            result.message =
                "The body boolean input is outside the supported geometry contract: only closed single-shell bodies "
                "with planar support surfaces and straight boundary edges are accepted; shell-level operations, "
                "multi-shell inputs, curved edges, and non-planar support surfaces are unsupported.";
            return result;
        }

        [[nodiscard]] BodyBooleanResult3d MakeNumericalUncertaintyResult()
        {
            BodyBooleanResult3d result;
            result.issue = BodyBooleanIssue3d::NumericalUncertainty;
            result.message =
                "The body boolean result could not be proven valid at the requested geometry tolerance.";
            return result;
        }

        [[nodiscard]] bool BoundsLexicographicallyLess(const SCBox3d& first, const SCBox3d& second);

        [[nodiscard]] bool IsClosedManifold(const SCBrepBody& body, const SCGeometryTolerance3d& tolerance)
        {
            if (!body.IsValid(tolerance) || body.ShellCount() == 0)
            {
                return false;
            }

            std::vector<std::size_t> bodyEdgeUses(body.EdgeCount(), 0U);
            std::vector<int> bodyEdgeOrientationBalance(body.EdgeCount(), 0);
            for (const SCBrepShell& shell : body.Shells())
            {
                if (!shell.IsClosed())
                {
                    return false;
                }

                std::vector<std::size_t> uses(body.EdgeCount(), 0U);
                std::vector<int> orientationBalance(body.EdgeCount(), 0);
                std::map<std::size_t, std::vector<std::pair<std::size_t, std::size_t>>> vertexLinks;
                const auto validateLoop = [&](const SCBrepLoop& loop) {
                    if (loop.CoedgeCount() < 3)
                    {
                        return false;
                    }

                    std::size_t expectedStart = static_cast<std::size_t>(-1);
                    std::size_t firstStart = static_cast<std::size_t>(-1);
                    std::vector<std::size_t> loopStarts;
                    std::vector<std::size_t> loopEnds;
                    loopStarts.reserve(loop.CoedgeCount());
                    loopEnds.reserve(loop.CoedgeCount());
                    for (const SCBrepCoedge& coedge : loop.Coedges())
                    {
                        std::size_t start = 0;
                        std::size_t end = 0;
                        if (!Detail::TryGetCoedgeVertexIndices(body.Edges(), body.VertexCount(), coedge, start, end) ||
                            start == end ||
                            (expectedStart != static_cast<std::size_t>(-1) && expectedStart != start))
                        {
                            return false;
                        }

                        if (firstStart == static_cast<std::size_t>(-1))
                        {
                            firstStart = start;
                        }
                        loopStarts.push_back(start);
                        loopEnds.push_back(end);
                        expectedStart = end;
                        ++uses[coedge.EdgeIndex()];
                        orientationBalance[coedge.EdgeIndex()] += coedge.Reversed() ? -1 : 1;
                        ++bodyEdgeUses[coedge.EdgeIndex()];
                        bodyEdgeOrientationBalance[coedge.EdgeIndex()] += coedge.Reversed() ? -1 : 1;
                    }
                    if (expectedStart != firstStart)
                    {
                        return false;
                    }
                    for (std::size_t index = 0; index < loopStarts.size(); ++index)
                    {
                        const std::size_t vertex = loopStarts[index];
                        const std::size_t previous = loopStarts[(index + loopStarts.size() - 1) % loopStarts.size()];
                        const std::size_t next = loopEnds[index];
                        if (previous == next)
                        {
                            return false;
                        }
                        vertexLinks[vertex].emplace_back(previous, next);
                    }
                    return true;
                };

                for (const SCBrepFace& face : shell.Faces())
                {
                    if (!validateLoop(face.OuterLoopRef()))
                    {
                        return false;
                    }
                    for (const SCBrepLoop& hole : face.HoleLoops())
                    {
                        if (!validateLoop(hole))
                        {
                            return false;
                        }
                    }
                }

                for (std::size_t edgeIndex = 0; edgeIndex < body.EdgeCount(); ++edgeIndex)
                {
                    if (uses[edgeIndex] != 0U &&
                        (uses[edgeIndex] != 2U || orientationBalance[edgeIndex] != 0))
                    {
                        return false;
                    }
                }
                for (const auto& [vertex, corners] : vertexLinks)
                {
                    (void)vertex;
                    std::map<std::size_t, std::vector<std::size_t>> linkGraph;
                    for (const auto& [previous, next] : corners)
                    {
                        linkGraph[previous].push_back(next);
                        linkGraph[next].push_back(previous);
                    }
                    if (linkGraph.empty() || std::any_of(linkGraph.begin(), linkGraph.end(), [](const auto& entry) {
                            return entry.second.size() != 2U;
                        }))
                    {
                        return false;
                    }
                    std::set<std::size_t> visitedLinkVertices;
                    std::vector<std::size_t> pending{linkGraph.begin()->first};
                    while (!pending.empty())
                    {
                        const std::size_t current = pending.back();
                        pending.pop_back();
                        if (!visitedLinkVertices.insert(current).second)
                        {
                            continue;
                        }
                        for (const std::size_t neighbor : linkGraph[current])
                        {
                            pending.push_back(neighbor);
                        }
                    }
                    if (visitedLinkVertices.size() != linkGraph.size())
                    {
                        return false;
                    }
                }
            }
            for (std::size_t edgeIndex = 0; edgeIndex < body.EdgeCount(); ++edgeIndex)
            {
                if (bodyEdgeUses[edgeIndex] != 2U || bodyEdgeOrientationBalance[edgeIndex] != 0)
                {
                    return false;
                }
            }
            return true;
        }

        [[nodiscard]] bool IsClosedManifoldSingleShell(const SCBrepBody& body,
                                                        const SCGeometryTolerance3d& tolerance)
        {
            return body.ShellCount() == 1 && IsClosedManifold(body, tolerance);
        }

        [[nodiscard]] bool HasConsistentEdgeEndpoints(const SCBrepBody& body, const SCGeometryTolerance3d& tolerance)
        {
            for (const SCBrepEdge& edge : body.Edges())
            {
                if (edge.Curve() == nullptr || edge.StartVertexIndex() >= body.VertexCount() ||
                    edge.EndVertexIndex() >= body.VertexCount())
                {
                    return false;
                }

                const SCPoint3d curveStart = edge.Curve()->PointAt(edge.Curve()->StartParameter());
                const SCPoint3d curveEnd = edge.Curve()->PointAt(edge.Curve()->EndParameter());
                if (!curveStart.IsValid() || !curveEnd.IsValid() ||
                    !curveStart.AlmostEquals(body.VertexAtRef(edge.StartVertexIndex()).Point(), tolerance.distanceEpsilon) ||
                    !curveEnd.AlmostEquals(body.VertexAtRef(edge.EndVertexIndex()).Point(), tolerance.distanceEpsilon))
                {
                    return false;
                }
            }
            return true;
        }

        [[nodiscard]] bool HasPlanarFaceBoundariesConsistentWithSupport(
            const SCBrepBody& body, const SCGeometryTolerance3d& tolerance)
        {
            const auto loopLiesOnPlane = [&](const SCBrepLoop& loop, const SCPlane& plane) {
                std::vector<SCPoint3d> vertices;
                if (!Detail::AppendLoopVertices(body, loop, vertices, tolerance.distanceEpsilon))
                {
                    return false;
                }

                return std::all_of(vertices.begin(), vertices.end(), [&](const SCPoint3d& vertex) {
                    return std::abs(plane.SignedDistanceTo(vertex, tolerance.distanceEpsilon)) <=
                           tolerance.distanceEpsilon;
                });
            };
            for (const SCBrepShell& shell : body.Shells())
            {
                for (const SCBrepFace& face : shell.Faces())
                {
                    const auto* planeSurface = dynamic_cast<const SCPlaneSurface*>(face.SupportSurface());
                    if (planeSurface == nullptr)
                    {
                        continue;
                    }

                    SCPlane plane;
                    if (!Detail::TryActualPlane(*planeSurface, tolerance, plane))
                    {
                        return false;
                    }
                    if (!loopLiesOnPlane(face.OuterLoopRef(), plane))
                    {
                        return false;
                    }
                    for (const SCBrepLoop& hole : face.HoleLoops())
                    {
                        if (!loopLiesOnPlane(hole, plane))
                        {
                            return false;
                        }
                    }
                }
            }
            return true;
        }

        [[nodiscard]] bool HasValidPlanarFaceRegions(const SCBrepBody& body,
                                                       const SCGeometryTolerance3d& tolerance)
        {
            for (const SCBrepShell& shell : body.Shells())
            {
                for (const SCBrepFace& face : shell.Faces())
                {
                    const auto* planeSurface = dynamic_cast<const SCPlaneSurface*>(face.SupportSurface());
                    if (planeSurface == nullptr)
                    {
                        continue;
                    }
                    SCPlane plane;
                    if (!Detail::TryActualPlane(*planeSurface, tolerance, plane))
                    {
                        return false;
                    }
                    const SCVector3d normal = plane.UnitNormal(tolerance.distanceEpsilon);
                    if (!normal.IsValid())
                    {
                        return false;
                    }
                    SCVector3d referenceAxis{1.0, 0.0, 0.0};
                    if (std::abs(Dot(normal, referenceAxis)) > 0.8)
                    {
                        referenceAxis = SCVector3d{0.0, 1.0, 0.0};
                    }
                    const SCVector3d rawU = Cross(referenceAxis, normal);
                    const double uLength = std::hypot(rawU.x, rawU.y, rawU.z);
                    if (!std::isfinite(uLength) || uLength <= tolerance.angleEpsilon)
                    {
                        return false;
                    }
                    const SCVector3d u = rawU / uLength;
                    const SCVector3d v = Cross(normal, u);
                    double coordinateScale = 0.0;
                    const auto updateCoordinateScale = [&](const SCBrepLoop& loop) {
                        std::vector<SCPoint3d> points;
                        if (!Detail::AppendLoopVertices(body, loop, points, tolerance.distanceEpsilon) ||
                            points.size() < 3U)
                        {
                            return false;
                        }
                        for (const SCPoint3d& point : points)
                        {
                            coordinateScale = std::max({coordinateScale, std::abs(point.x), std::abs(point.y),
                                                        std::abs(point.z)});
                        }
                        return true;
                    };
                    if (!updateCoordinateScale(face.OuterLoopRef()))
                    {
                        return false;
                    }
                    for (const SCBrepLoop& hole : face.HoleLoops())
                    {
                        if (!updateCoordinateScale(hole))
                        {
                            return false;
                        }
                    }
                    const double regionEpsilon =
                        tolerance.distanceEpsilon > 0.0
                            ? tolerance.distanceEpsilon
                            : std::max(std::numeric_limits<double>::denorm_min(),
                                       64.0 * std::numeric_limits<double>::epsilon() * coordinateScale);
                    if (!std::isfinite(regionEpsilon) || regionEpsilon <= 0.0)
                    {
                        return false;
                    }
                    const auto projectLoop = [&](const SCBrepLoop& loop, SCPolyline2d& projected) {
                        std::vector<SCPoint3d> points3d;
                        if (!Detail::AppendLoopVertices(body, loop, points3d, tolerance.distanceEpsilon) ||
                            points3d.size() < 3U)
                        {
                            return false;
                        }
                        std::vector<SCPoint2d> points2d;
                        points2d.reserve(points3d.size());
                        for (const SCPoint3d& point : points3d)
                        {
                            const SCVector3d delta = point - plane.origin;
                            const double x = Dot(delta, u);
                            const double y = Dot(delta, v);
                            if (!std::isfinite(x) || !std::isfinite(y))
                            {
                                return false;
                            }
                            points2d.emplace_back(x, y);
                        }
                        projected = SCPolyline2d(std::move(points2d), SCPolylineClosure::Closed);
                        return projected.IsValid(regionEpsilon);
                    };

                    SCPolyline2d outer;
                    if (!projectLoop(face.OuterLoopRef(), outer))
                    {
                        return false;
                    }
                    std::vector<SCPolyline2d> holes;
                    holes.reserve(face.HoleCount());
                    for (const SCBrepLoop& hole : face.HoleLoops())
                    {
                        SCPolyline2d projectedHole;
                        if (!projectLoop(hole, projectedHole))
                        {
                            return false;
                        }
                        holes.push_back(std::move(projectedHole));
                    }
                    if (!Validate(SCPolygon2d(std::move(outer), std::move(holes)), regionEpsilon).valid)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        [[nodiscard]] bool IsStraightBrepEdge(const SCBrepEdge& edge)
        {
            return dynamic_cast<const SCLineCurve3d*>(edge.Curve()) != nullptr;
        }

        [[nodiscard]] bool HasOnlyStraightEdges(const SCBrepBody& body)
        {
            return std::all_of(body.Edges().begin(), body.Edges().end(), [](const SCBrepEdge& edge) {
                return IsStraightBrepEdge(edge);
            });
        }

        [[nodiscard]] bool HasOnlyPlanarSupportSurfaces(const SCBrepBody& body)
        {
            for (const SCBrepShell& shell : body.Shells())
            {
                for (const SCBrepFace& face : shell.Faces())
                {
                    if (dynamic_cast<const SCPlaneSurface*>(face.SupportSurface()) == nullptr)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        [[nodiscard]] BodyBooleanResult3d MakeSingleBodyResult(SCBrepBody body, const char* message)
        {
            BodyBooleanResult3d result;
            result.issue = BodyBooleanIssue3d::None;
            result.body = std::move(body);
            result.message = message;
            return result;
        }

        struct BooleanSolid3d
        {
            std::vector<SCPlane> planes{};
            std::vector<SCPoint3d> vertices{};
        };

        [[nodiscard]] bool HasPoint(const std::vector<SCPoint3d>& points, const SCPoint3d& point, const double epsilon)
        {
            return std::any_of(points.begin(), points.end(), [&](const SCPoint3d& candidate) {
                return candidate.AlmostEquals(point, epsilon);
            });
        }

        [[nodiscard]] bool TryBuildBooleanSolid(const SCBrepBody& body,
                                                const SCGeometryTolerance3d& tolerance,
                                                BooleanSolid3d& solid)
        {
            const double epsilon = tolerance.distanceEpsilon;
            if (!IsClosedManifoldSingleShell(body, tolerance))
            {
                return false;
            }

            BooleanSolid3d candidate;
            const SCBrepShell& shell = body.ShellAtRef(0);
            candidate.planes.reserve(shell.FaceCount());
            for (const SCBrepFace& face : shell.Faces())
            {
                const auto* planeSurface = dynamic_cast<const SCPlaneSurface*>(face.SupportSurface());
                std::vector<SCPoint3d> outerVertices;
                if (planeSurface == nullptr || face.HoleCount() != 0 ||
                    !Detail::AppendLoopVertices(body, face.OuterLoopRef(), outerVertices, epsilon))
                {
                    return false;
                }
                for (const SCBrepCoedge& coedge : face.OuterLoopRef().Coedges())
                {
                    if (coedge.EdgeIndex() >= body.EdgeCount() || !IsStraightBrepEdge(body.EdgeAtRef(coedge.EdgeIndex())))
                    {
                        return false;
                    }
                }

                SCPlane actualPlane;
                if (!Detail::TryActualPlane(*planeSurface, tolerance, actualPlane))
                {
                    return false;
                }
                const SCVector3d normal = actualPlane.normal;
                if (!normal.IsValid())
                {
                    return false;
                }
                candidate.planes.push_back(SCPlane::FromPointAndNormal(actualPlane.origin, normal));
                for (const SCPoint3d& vertex : outerVertices)
                {
                    if (!vertex.IsValid())
                    {
                        return false;
                    }
                    if (!HasPoint(candidate.vertices, vertex, epsilon))
                    {
                        candidate.vertices.push_back(vertex);
                    }
                }
            }

            if (candidate.vertices.size() < 4 || candidate.planes.size() < 4)
            {
                return false;
            }

            SCPoint3d center{};
            for (const SCPoint3d& vertex : candidate.vertices)
            {
                center.x += vertex.x;
                center.y += vertex.y;
                center.z += vertex.z;
            }
            const double inverseCount = 1.0 / static_cast<double>(candidate.vertices.size());
            center.x *= inverseCount;
            center.y *= inverseCount;
            center.z *= inverseCount;

            for (SCPlane& plane : candidate.planes)
            {
                if (plane.SignedDistanceTo(center, epsilon) > epsilon)
                {
                    plane.normal = -plane.normal;
                }
            }

            for (const SCPlane& plane : candidate.planes)
            {
                for (const SCPoint3d& vertex : candidate.vertices)
                {
                    if (plane.SignedDistanceTo(vertex, epsilon) > epsilon)
                    {
                        return false;
                    }
                }
            }

            solid = std::move(candidate);
            return true;
        }

        [[nodiscard]] double UnorientedNormalAngle(const SCVector3d& first, const SCVector3d& second)
        {
            return std::asin(std::min(1.0, Cross(first, second).Length()));
        }

        [[nodiscard]] bool AreCoplanar(const SCPlane& first,
                                       const SCPlane& second,
                                       const double distanceEpsilon,
                                       const double angleEpsilon)
        {
            const SCVector3d firstNormal = first.UnitNormal(distanceEpsilon);
            const SCVector3d secondNormal = second.UnitNormal(distanceEpsilon);
            return firstNormal.IsValid() && secondNormal.IsValid() &&
                   UnorientedNormalAngle(firstNormal, secondNormal) <= angleEpsilon &&
                   std::abs(first.SignedDistanceTo(second.origin, distanceEpsilon)) <= distanceEpsilon;
        }

        [[nodiscard]] bool TryIntersectThreePlanes(const SCPlane& first,
                                                   const SCPlane& second,
                                                   const SCPlane& third,
                                                   const double distanceEpsilon,
                                                   const double angleEpsilon,
                                                   SCPoint3d& point)
        {
            const SCVector3d firstNormal = first.UnitNormal(distanceEpsilon);
            const SCVector3d secondNormal = second.UnitNormal(distanceEpsilon);
            const SCVector3d thirdNormal = third.UnitNormal(distanceEpsilon);
            const double denominator = Dot(firstNormal, Cross(secondNormal, thirdNormal));
            if (std::asin(std::min(1.0, std::abs(denominator))) <= angleEpsilon)
            {
                return false;
            }

            const double firstOffset = Dot(firstNormal, first.origin - SCPoint3d{});
            const double secondOffset = Dot(secondNormal, second.origin - SCPoint3d{});
            const double thirdOffset = Dot(thirdNormal, third.origin - SCPoint3d{});
            const SCVector3d numerator = firstOffset * Cross(secondNormal, thirdNormal) +
                                         secondOffset * Cross(thirdNormal, firstNormal) +
                                         thirdOffset * Cross(firstNormal, secondNormal);
            point = SCPoint3d{numerator.x / denominator, numerator.y / denominator, numerator.z / denominator};
            return point.IsValid();
        }

        [[nodiscard]] bool IsInsideAllHalfSpaces(const std::vector<SCPlane>& planes,
                                                 const SCPoint3d& point,
                                                 const double epsilon)
        {
            return std::all_of(planes.begin(), planes.end(), [&](const SCPlane& plane) {
                return plane.SignedDistanceTo(point, epsilon) <= epsilon;
            });
        }

        [[nodiscard]] bool ProvesBodyInsideConvexSolid(const SCBrepBody& body,
                                                       const BooleanSolid3d& convexSolid,
                                                       const SCGeometryTolerance3d& tolerance)
        {
            if (!body.IsValid(tolerance) || body.VertexCount() == 0U || convexSolid.planes.size() < 4U)
            {
                return false;
            }
            double coordinateScale = 1.0;
            for (const SCBrepVertex& vertex : body.Vertices())
            {
                const SCPoint3d& point = vertex.Point();
                coordinateScale = std::max({coordinateScale, std::abs(point.x), std::abs(point.y), std::abs(point.z)});
            }
            const double roundoffBound =
                128.0 * std::numeric_limits<double>::epsilon() * coordinateScale;
            if (!std::isfinite(roundoffBound))
            {
                return false;
            }
            for (const SCBrepVertex& vertex : body.Vertices())
            {
                for (const SCPlane& plane : convexSolid.planes)
                {
                    const double distance = plane.SignedDistanceTo(vertex.Point(), tolerance.distanceEpsilon);
                    if (!std::isfinite(distance) || distance > roundoffBound)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        enum class ConvexIntersectionAttempt
        {
            Unsupported,
            NumericalUncertainty,
            Empty,
            Success
        };

        [[nodiscard]] bool HasSeparatingAxis(const BooleanSolid3d& firstSolid,
                                             const BooleanSolid3d& secondSolid,
                                             const SCVector3d& axis)
        {
            double firstMin = std::numeric_limits<double>::infinity();
            double firstMax = -std::numeric_limits<double>::infinity();
            double secondMin = std::numeric_limits<double>::infinity();
            double secondMax = -std::numeric_limits<double>::infinity();
            std::vector<SCPoint3d> firstMinPoints;
            std::vector<SCPoint3d> firstMaxPoints;
            std::vector<SCPoint3d> secondMinPoints;
            std::vector<SCPoint3d> secondMaxPoints;
            const SCPoint3d reference = firstSolid.vertices.front();
            for (const SCPoint3d& point : firstSolid.vertices)
            {
                const double projection = Dot(point - reference, axis);
                if (!std::isfinite(projection))
                {
                    return false;
                }
                if (projection < firstMin)
                {
                    firstMin = projection;
                    firstMinPoints.clear();
                    firstMinPoints.push_back(point);
                }
                else if (projection == firstMin)
                {
                    firstMinPoints.push_back(point);
                }
                if (projection > firstMax)
                {
                    firstMax = projection;
                    firstMaxPoints.clear();
                    firstMaxPoints.push_back(point);
                }
                else if (projection == firstMax)
                {
                    firstMaxPoints.push_back(point);
                }
            }
            for (const SCPoint3d& point : secondSolid.vertices)
            {
                const double projection = Dot(point - reference, axis);
                if (!std::isfinite(projection))
                {
                    return false;
                }
                if (projection < secondMin)
                {
                    secondMin = projection;
                    secondMinPoints.clear();
                    secondMinPoints.push_back(point);
                }
                else if (projection == secondMin)
                {
                    secondMinPoints.push_back(point);
                }
                if (projection > secondMax)
                {
                    secondMax = projection;
                    secondMaxPoints.clear();
                    secondMaxPoints.push_back(point);
                }
                else if (projection == secondMax)
                {
                    secondMaxPoints.push_back(point);
                }
            }
            const double overlap = std::min(firstMax, secondMax) - std::max(firstMin, secondMin);
            const double projectionScale =
                std::max({1.0, std::abs(firstMin), std::abs(firstMax), std::abs(secondMin), std::abs(secondMax)});
            const double roundoffBound =
                32.0 * std::numeric_limits<double>::epsilon() * projectionScale;
            const auto pointsMatchAtRoundoff = [](const SCPoint3d& first, const SCPoint3d& second) {
                const double coordinateScale =
                    std::max({1.0, std::abs(first.x), std::abs(first.y), std::abs(first.z),
                              std::abs(second.x), std::abs(second.y), std::abs(second.z)});
                const double bound = 128.0 * std::numeric_limits<double>::epsilon() * coordinateScale;
                return std::abs(first.x - second.x) <= bound && std::abs(first.y - second.y) <= bound &&
                       std::abs(first.z - second.z) <= bound;
            };
            const auto supportsSharePoint = [&](const std::vector<SCPoint3d>& firstPoints,
                                                const std::vector<SCPoint3d>& secondPoints) {
                return std::any_of(firstPoints.begin(), firstPoints.end(), [&](const SCPoint3d& firstPoint) {
                    return std::any_of(secondPoints.begin(), secondPoints.end(), [&](const SCPoint3d& secondPoint) {
                        return pointsMatchAtRoundoff(firstPoint, secondPoint);
                    });
                });
            };
            const bool contactWitness =
                (firstMaxPoints.size() > 0U && secondMinPoints.size() > 0U &&
                 supportsSharePoint(firstMaxPoints, secondMinPoints)) ||
                (secondMaxPoints.size() > 0U && firstMinPoints.size() > 0U &&
                 supportsSharePoint(secondMaxPoints, firstMinPoints));
            return std::isfinite(overlap) && std::isfinite(roundoffBound) &&
                   (overlap < -roundoffBound || (std::abs(overlap) <= roundoffBound && contactWitness));
        }

        [[nodiscard]] bool HasNoPositiveConvexIntersection(const SCBrepBody& first,
                                                           const SCBrepBody& second,
                                                           const BooleanSolid3d& firstSolid,
                                                           const BooleanSolid3d& secondSolid,
                                                           const SCGeometryTolerance3d& tolerance);

        [[nodiscard]] bool TriangleSeparatedFromConvexSolid(const SCTriangle3d& triangle,
                                                               const BooleanSolid3d& solid,
                                                               const SCVector3d& candidateAxis,
                                                               const double distanceEpsilon)
        {
            const double axisLength = std::hypot(candidateAxis.x, candidateAxis.y, candidateAxis.z);
            if (!std::isfinite(axisLength) || axisLength <= 0.0)
            {
                return false;
            }
            const SCVector3d axis = candidateAxis / axisLength;
            const SCPoint3d reference = triangle.a;
            const auto project = [&](const SCPoint3d& point) { return Dot(point - reference, axis); };
            const std::array<SCPoint3d, 3> trianglePoints{triangle.a, triangle.b, triangle.c};
            std::array<double, 3> triangleProjections{};
            for (std::size_t index = 0; index < trianglePoints.size(); ++index)
            {
                triangleProjections[index] = project(trianglePoints[index]);
                if (!std::isfinite(triangleProjections[index]))
                {
                    return false;
                }
            }
            const double triangleMin = *std::min_element(triangleProjections.begin(), triangleProjections.end());
            const double triangleMax = *std::max_element(triangleProjections.begin(), triangleProjections.end());
            double solidMin = std::numeric_limits<double>::infinity();
            double solidMax = -std::numeric_limits<double>::infinity();
            std::vector<SCPoint3d> solidMinPoints;
            std::vector<SCPoint3d> solidMaxPoints;
            for (const SCPoint3d& vertex : solid.vertices)
            {
                const double value = project(vertex);
                if (!std::isfinite(value))
                {
                    return false;
                }
                if (value < solidMin)
                {
                    solidMin = value;
                    solidMinPoints.clear();
                    solidMinPoints.push_back(vertex);
                }
                else if (value == solidMin)
                {
                    solidMinPoints.push_back(vertex);
                }
                if (value > solidMax)
                {
                    solidMax = value;
                    solidMaxPoints.clear();
                    solidMaxPoints.push_back(vertex);
                }
                else if (value == solidMax)
                {
                    solidMaxPoints.push_back(vertex);
                }
            }
            const double scale = std::max({1.0, std::abs(triangleMin), std::abs(triangleMax),
                                           std::abs(solidMin), std::abs(solidMax)});
            const double roundoff = 128.0 * std::numeric_limits<double>::epsilon() * scale;
            const double firstGap = solidMin - triangleMax;
            const double secondGap = triangleMin - solidMax;
            const double gap = std::max(firstGap, secondGap);
            return std::isfinite(gap) && std::isfinite(roundoff) &&
                   (gap > distanceEpsilon + roundoff || gap >= -roundoff);
        }

        [[nodiscard]] bool ProvesConvexVolumeDisjointFromBodyBoundary(const SCBrepBody& boundaryBody,
                                                                       const SCBrepBody& convexBody,
                                                                       const BooleanSolid3d& convexSolid,
                                                                       const SCGeometryTolerance3d& tolerance)
        {
            const auto coordinate = [](const SCPoint3d& point, const std::size_t axis) {
                return axis == 0U ? point.x : (axis == 1U ? point.y : point.z);
            };
            for (std::size_t axis = 0; axis < 3U; ++axis)
            {
                double boundaryMin = std::numeric_limits<double>::infinity();
                double boundaryMax = -std::numeric_limits<double>::infinity();
                double convexMin = std::numeric_limits<double>::infinity();
                double convexMax = -std::numeric_limits<double>::infinity();
                for (const SCBrepVertex& vertex : boundaryBody.Vertices())
                {
                    boundaryMin = std::min(boundaryMin, coordinate(vertex.Point(), axis));
                    boundaryMax = std::max(boundaryMax, coordinate(vertex.Point(), axis));
                }
                for (const SCPoint3d& point : convexSolid.vertices)
                {
                    convexMin = std::min(convexMin, coordinate(point, axis));
                    convexMax = std::max(convexMax, coordinate(point, axis));
                }
                const double overlap = std::min(boundaryMax, convexMax) - std::max(boundaryMin, convexMin);
                const double scale = std::max({1.0, std::abs(boundaryMin), std::abs(boundaryMax),
                                               std::abs(convexMin), std::abs(convexMax)});
                const double roundoff = 128.0 * std::numeric_limits<double>::epsilon() * scale;
                if (std::isfinite(overlap) && overlap > 0.0 && overlap <= roundoff)
                {
                    return false;
                }
            }
            const PolyhedronMeshConversion3d converted = ConvertToTriangleMesh(boundaryBody, tolerance);
            if (!converted.success || !converted.mesh.IsValid(tolerance.distanceEpsilon) ||
                convexSolid.vertices.size() < 4U || convexSolid.planes.size() < 4U)
            {
                return false;
            }
            std::vector<SCVector3d> convexEdges;
            convexEdges.reserve(convexBody.EdgeCount());
            for (const SCBrepEdge& edge : convexBody.Edges())
            {
                if (edge.StartVertexIndex() >= convexBody.VertexCount() ||
                    edge.EndVertexIndex() >= convexBody.VertexCount())
                {
                    return false;
                }
                const SCVector3d direction = convexBody.VertexAtRef(edge.EndVertexIndex()).Point() -
                                             convexBody.VertexAtRef(edge.StartVertexIndex()).Point();
                const double length = std::hypot(direction.x, direction.y, direction.z);
                if (!std::isfinite(length) || length <= tolerance.distanceEpsilon)
                {
                    return false;
                }
                convexEdges.push_back(direction / length);
            }
            if (convexEdges.empty())
            {
                return false;
            }

            for (const TriangleMesh::TriangleIndices& indices : converted.mesh.Triangles())
            {
                if (indices[0] >= converted.mesh.VertexCount() || indices[1] >= converted.mesh.VertexCount() ||
                    indices[2] >= converted.mesh.VertexCount())
                {
                    return false;
                }
                const SCTriangle3d triangle{converted.mesh.Vertices()[indices[0]],
                                            converted.mesh.Vertices()[indices[1]],
                                            converted.mesh.Vertices()[indices[2]]};
                const SCVector3d firstEdge = triangle.b - triangle.a;
                const SCVector3d secondEdge = triangle.c - triangle.b;
                const SCVector3d thirdEdge = triangle.a - triangle.c;
                bool separated = false;
                for (const SCPlane& plane : convexSolid.planes)
                {
                    if (TriangleSeparatedFromConvexSolid(triangle, convexSolid, plane.normal,
                                                         tolerance.distanceEpsilon))
                    {
                        separated = true;
                        break;
                    }
                }
                if (!separated && TriangleSeparatedFromConvexSolid(
                                      triangle, convexSolid, Cross(firstEdge, secondEdge), tolerance.distanceEpsilon))
                {
                    separated = true;
                }
                for (const SCVector3d& triangleEdge : {firstEdge, secondEdge, thirdEdge})
                {
                    if (separated)
                    {
                        break;
                    }
                    for (const SCVector3d& convexEdge : convexEdges)
                    {
                        if (TriangleSeparatedFromConvexSolid(
                                triangle, convexSolid, Cross(triangleEdge, convexEdge), tolerance.distanceEpsilon))
                        {
                            separated = true;
                            break;
                        }
                    }
                }
                if (!separated)
                {
                    return false;
                }
            }

            SCPoint3d interior{};
            for (const SCPoint3d& vertex : convexSolid.vertices)
            {
                interior.x += vertex.x;
                interior.y += vertex.y;
                interior.z += vertex.z;
            }
            const double inverseCount = 1.0 / static_cast<double>(convexSolid.vertices.size());
            interior.x *= inverseCount;
            interior.y *= inverseCount;
            interior.z *= inverseCount;
            for (const SCPlane& plane : convexSolid.planes)
            {
                const double distance = plane.SignedDistanceTo(interior, 0.0);
                if (!std::isfinite(distance) || distance >= -tolerance.distanceEpsilon)
                {
                    return false;
                }
            }
            const SCPointContainment3dWithStatus location = LocatePointWithStatus(interior, boundaryBody, tolerance);
            return location.state == SCGeometryOperationState::HasResult && location.payloadValid &&
                   location.payload == SCPointContainment3d::Outside;
        }

        [[nodiscard]] bool TrianglePairHasCertifiedSeparation(const SCTriangle3d& first,
                                                               const SCTriangle3d& second,
                                                               const double distanceEpsilon)
        {
            const std::array<SCVector3d, 3> firstEdges{first.b - first.a, first.c - first.b, first.a - first.c};
            const std::array<SCVector3d, 3> secondEdges{second.b - second.a, second.c - second.b,
                                                        second.a - second.c};
            const SCVector3d firstNormal = Cross(firstEdges[0], firstEdges[1]);
            const SCVector3d secondNormal = Cross(secondEdges[0], secondEdges[1]);
            const auto separates = [&](const SCVector3d& rawAxis) {
                const double length = std::hypot(rawAxis.x, rawAxis.y, rawAxis.z);
                if (!std::isfinite(length) || length <= 0.0)
                {
                    return false;
                }
                const SCVector3d axis = rawAxis / length;
                const auto project = [&](const SCPoint3d& point) { return Dot(point - first.a, axis); };
                const std::array<double, 3> firstProjection{project(first.a), project(first.b), project(first.c)};
                const std::array<double, 3> secondProjection{project(second.a), project(second.b), project(second.c)};
                if (!std::all_of(firstProjection.begin(), firstProjection.end(), [](double value) {
                        return std::isfinite(value);
                    }) ||
                    !std::all_of(secondProjection.begin(), secondProjection.end(), [](double value) {
                        return std::isfinite(value);
                    }))
                {
                    return false;
                }
                const double firstMin = *std::min_element(firstProjection.begin(), firstProjection.end());
                const double firstMax = *std::max_element(firstProjection.begin(), firstProjection.end());
                const double secondMin = *std::min_element(secondProjection.begin(), secondProjection.end());
                const double secondMax = *std::max_element(secondProjection.begin(), secondProjection.end());
                const double scale = std::max({1.0, std::abs(firstMin), std::abs(firstMax),
                                               std::abs(secondMin), std::abs(secondMax)});
                const double roundoff = 64.0 * std::numeric_limits<double>::epsilon() * scale;
                const double gap = std::max(secondMin - firstMax, firstMin - secondMax);
                return std::isfinite(gap) && std::isfinite(roundoff) && gap > distanceEpsilon + roundoff;
            };

            if (separates(firstNormal) || separates(secondNormal))
            {
                return true;
            }
            for (const SCVector3d& firstEdge : firstEdges)
            {
                if (separates(Cross(firstNormal, firstEdge)))
                {
                    return true;
                }
            }
            for (const SCVector3d& secondEdge : secondEdges)
            {
                if (separates(Cross(secondNormal, secondEdge)))
                {
                    return true;
                }
            }
            for (const SCVector3d& firstEdge : firstEdges)
            {
                for (const SCVector3d& secondEdge : secondEdges)
                {
                    if (separates(Cross(firstEdge, secondEdge)))
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        [[nodiscard]] bool TryFindInteriorWitness(const SCBrepBody& body,
                                                   const TriangleMesh& mesh,
                                                   const SCGeometryTolerance3d& tolerance,
                                                   SCPoint3d& witness)
        {
            for (const TriangleMesh::TriangleIndices& indices : mesh.Triangles())
            {
                const SCTriangle3d triangle{mesh.Vertices()[indices[0]], mesh.Vertices()[indices[1]],
                                            mesh.Vertices()[indices[2]]};
                const SCVector3d rawNormal = Cross(triangle.b - triangle.a, triangle.c - triangle.a);
                const double normalLength = std::hypot(rawNormal.x, rawNormal.y, rawNormal.z);
                if (!std::isfinite(normalLength) || normalLength <= 0.0)
                {
                    continue;
                }
                const SCVector3d normal = rawNormal / normalLength;
                const SCPoint3d center{(triangle.a.x + triangle.b.x + triangle.c.x) / 3.0,
                                       (triangle.a.y + triangle.b.y + triangle.c.y) / 3.0,
                                       (triangle.a.z + triangle.b.z + triangle.c.z) / 3.0};
                const double coordinateScale = std::max({1.0, std::abs(center.x), std::abs(center.y), std::abs(center.z)});
                const double offset = std::max(4.0 * tolerance.distanceEpsilon,
                                               256.0 * std::numeric_limits<double>::epsilon() * coordinateScale);
                for (const double side : {-1.0, 1.0})
                {
                    const SCPoint3d candidate = center + normal * (side * offset);
                    const SCPointContainment3dWithStatus location = LocatePointWithStatus(candidate, body, tolerance);
                    if (location.state == SCGeometryOperationState::HasResult && location.payloadValid &&
                        location.payload == SCPointContainment3d::Inside)
                    {
                        witness = candidate;
                        return true;
                    }
                }
            }
            return false;
        }

        [[nodiscard]] bool ProvesBodyBoundariesDisjoint(const SCBrepBody& first,
                                                         const SCBrepBody& second,
                                                         const SCGeometryTolerance3d& tolerance)
        {
            const PolyhedronMeshConversion3d firstMesh = ConvertToTriangleMesh(first, tolerance);
            const PolyhedronMeshConversion3d secondMesh = ConvertToTriangleMesh(second, tolerance);
            if (!firstMesh.success || !secondMesh.success ||
                !firstMesh.mesh.IsValid(tolerance.distanceEpsilon) ||
                !secondMesh.mesh.IsValid(tolerance.distanceEpsilon))
            {
                return false;
            }
            for (const TriangleMesh::TriangleIndices& firstIndices : firstMesh.mesh.Triangles())
            {
                const SCTriangle3d firstTriangle{firstMesh.mesh.Vertices()[firstIndices[0]],
                                                 firstMesh.mesh.Vertices()[firstIndices[1]],
                                                 firstMesh.mesh.Vertices()[firstIndices[2]]};
                for (const TriangleMesh::TriangleIndices& secondIndices : secondMesh.mesh.Triangles())
                {
                    const SCTriangle3d secondTriangle{secondMesh.mesh.Vertices()[secondIndices[0]],
                                                      secondMesh.mesh.Vertices()[secondIndices[1]],
                                                      secondMesh.mesh.Vertices()[secondIndices[2]]};
                    if (!TrianglePairHasCertifiedSeparation(firstTriangle, secondTriangle,
                                                            tolerance.distanceEpsilon))
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        [[nodiscard]] bool ProvesDisjointBodyBoundaries(const SCBrepBody& first,
                                                         const SCBrepBody& second,
                                                         const SCGeometryTolerance3d& tolerance)
        {
            if (!ProvesBodyBoundariesDisjoint(first, second, tolerance))
            {
                return false;
            }
            const PolyhedronMeshConversion3d firstMesh = ConvertToTriangleMesh(first, tolerance);
            const PolyhedronMeshConversion3d secondMesh = ConvertToTriangleMesh(second, tolerance);
            if (!firstMesh.success || !secondMesh.success)
            {
                return false;
            }
            SCPoint3d firstWitness{};
            SCPoint3d secondWitness{};
            if (!TryFindInteriorWitness(first, firstMesh.mesh, tolerance, firstWitness) ||
                !TryFindInteriorWitness(second, secondMesh.mesh, tolerance, secondWitness))
            {
                return false;
            }
            const SCPointContainment3dWithStatus firstInSecond = LocatePointWithStatus(firstWitness, second, tolerance);
            const SCPointContainment3dWithStatus secondInFirst = LocatePointWithStatus(secondWitness, first, tolerance);
            return firstInSecond.state == SCGeometryOperationState::HasResult && firstInSecond.payloadValid &&
                   secondInFirst.state == SCGeometryOperationState::HasResult && secondInFirst.payloadValid &&
                   firstInSecond.payload == SCPointContainment3d::Outside &&
                   secondInFirst.payload == SCPointContainment3d::Outside;
        }

        [[nodiscard]] bool ProvesNoPositiveIntersection(const SCBrepBody& first,
                                                         const SCBrepBody& second,
                                                         const SCGeometryTolerance3d& tolerance)
        {
            std::array<double, 3> firstMin{std::numeric_limits<double>::infinity(),
                                           std::numeric_limits<double>::infinity(),
                                           std::numeric_limits<double>::infinity()};
            std::array<double, 3> firstMax{-std::numeric_limits<double>::infinity(),
                                           -std::numeric_limits<double>::infinity(),
                                           -std::numeric_limits<double>::infinity()};
            std::array<double, 3> secondMin{std::numeric_limits<double>::infinity(),
                                            std::numeric_limits<double>::infinity(),
                                            std::numeric_limits<double>::infinity()};
            std::array<double, 3> secondMax{-std::numeric_limits<double>::infinity(),
                                            -std::numeric_limits<double>::infinity(),
                                            -std::numeric_limits<double>::infinity()};
            const auto includeVertices = [](const SCBrepBody& body,
                                            std::array<double, 3>& minimum,
                                            std::array<double, 3>& maximum) {
                if (body.VertexCount() == 0U)
                {
                    return false;
                }
                for (const SCBrepVertex& vertex : body.Vertices())
                {
                    const SCPoint3d& point = vertex.Point();
                    const std::array<double, 3> coordinates{point.x, point.y, point.z};
                    for (std::size_t axis = 0; axis < coordinates.size(); ++axis)
                    {
                        if (!std::isfinite(coordinates[axis]))
                        {
                            return false;
                        }
                        minimum[axis] = std::min(minimum[axis], coordinates[axis]);
                        maximum[axis] = std::max(maximum[axis], coordinates[axis]);
                    }
                }
                return true;
            };
            if (includeVertices(first, firstMin, firstMax) && includeVertices(second, secondMin, secondMax))
            {
                for (std::size_t axis = 0; axis < firstMin.size(); ++axis)
                {
                    const double overlap = std::min(firstMax[axis], secondMax[axis]) -
                                           std::max(firstMin[axis], secondMin[axis]);
                    if (std::isfinite(overlap) && overlap <= 0.0)
                    {
                        return true;
                    }
                    const double scale = std::max({1.0, std::abs(firstMin[axis]), std::abs(firstMax[axis]),
                                                   std::abs(secondMin[axis]), std::abs(secondMax[axis])});
                    const double roundoff = 128.0 * std::numeric_limits<double>::epsilon() * scale;
                    if (std::isfinite(overlap) && overlap > 0.0 && overlap <= roundoff)
                    {
                        return false;
                    }
                }
            }

            BooleanSolid3d firstSolid;
            BooleanSolid3d secondSolid;
            const bool firstIsConvex = TryBuildBooleanSolid(first, tolerance, firstSolid);
            const bool secondIsConvex = TryBuildBooleanSolid(second, tolerance, secondSolid);
            if (firstIsConvex && secondIsConvex &&
                HasNoPositiveConvexIntersection(first, second, firstSolid, secondSolid, tolerance))
            {
                return true;
            }
            if (ProvesDisjointBodyBoundaries(first, second, tolerance))
            {
                return true;
            }
            return (firstIsConvex && ProvesConvexVolumeDisjointFromBodyBoundary(
                                         second, first, firstSolid, tolerance)) ||
                   (secondIsConvex && ProvesConvexVolumeDisjointFromBodyBoundary(
                                          first, second, secondSolid, tolerance));
        }

        [[nodiscard]] bool HasNoPositiveConvexIntersection(const SCBrepBody& first,
                                                           const SCBrepBody& second,
                                                           const BooleanSolid3d& firstSolid,
                                                           const BooleanSolid3d& secondSolid,
                                                           const SCGeometryTolerance3d& tolerance)
        {
            const auto separates = [&](const SCVector3d& candidateAxis) {
                const double length = std::hypot(candidateAxis.x, candidateAxis.y, candidateAxis.z);
                if (!std::isfinite(length) || length <= tolerance.angleEpsilon)
                {
                    return false;
                }
                const SCVector3d axis = candidateAxis / length;
                return axis.IsValid() &&
                       HasSeparatingAxis(firstSolid, secondSolid, axis);
            };
            for (const SCPlane& plane : firstSolid.planes)
            {
                if (separates(plane.normal))
                {
                    return true;
                }
            }
            for (const SCPlane& plane : secondSolid.planes)
            {
                if (separates(plane.normal))
                {
                    return true;
                }
            }

            std::vector<SCVector3d> firstEdges;
            std::vector<SCVector3d> secondEdges;
            const auto collectEdgeDirections = [&](const SCBrepBody& body, std::vector<SCVector3d>& directions) {
                directions.reserve(body.EdgeCount());
                for (const SCBrepEdge& edge : body.Edges())
                {
                    if (edge.StartVertexIndex() >= body.VertexCount() || edge.EndVertexIndex() >= body.VertexCount())
                    {
                        return false;
                    }
                    const SCVector3d delta = body.VertexAtRef(edge.EndVertexIndex()).Point() -
                                             body.VertexAtRef(edge.StartVertexIndex()).Point();
                    const double length = std::hypot(delta.x, delta.y, delta.z);
                    if (!std::isfinite(length) || length <= tolerance.distanceEpsilon)
                    {
                        return false;
                    }
                    directions.push_back(delta / length);
                }
                return !directions.empty();
            };
            if (!collectEdgeDirections(first, firstEdges) || !collectEdgeDirections(second, secondEdges))
            {
                return false;
            }
            for (const SCVector3d& firstEdge : firstEdges)
            {
                for (const SCVector3d& secondEdge : secondEdges)
                {
                    const SCVector3d edgeAxis = Cross(firstEdge, secondEdge);
                    const double length = std::hypot(edgeAxis.x, edgeAxis.y, edgeAxis.z);
                    if (!std::isfinite(length))
                    {
                        return false;
                    }
                    if (length > tolerance.angleEpsilon && separates(edgeAxis))
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        struct ContactPoint2d
        {
            double x{0.0};
            double y{0.0};
        };

        [[nodiscard]] double SignedArea2d(const std::vector<ContactPoint2d>& polygon)
        {
            double twiceArea = 0.0;
            for (std::size_t index = 0; index < polygon.size(); ++index)
            {
                const ContactPoint2d& current = polygon[index];
                const ContactPoint2d& next = polygon[(index + 1) % polygon.size()];
                twiceArea += current.x * next.y - current.y * next.x;
            }
            return 0.5 * twiceArea;
        }

        [[nodiscard]] double Cross2d(const ContactPoint2d& edgeStart,
                                     const ContactPoint2d& edgeEnd,
                                     const ContactPoint2d& point)
        {
            return (edgeEnd.x - edgeStart.x) * (point.y - edgeStart.y) -
                   (edgeEnd.y - edgeStart.y) * (point.x - edgeStart.x);
        }

        [[nodiscard]] std::vector<ContactPoint2d> ClipConvexPolygon2d(
            std::vector<ContactPoint2d> subject,
            const std::vector<ContactPoint2d>& clip,
            const double distanceEpsilon)
        {
            const double clipOrientation = SignedArea2d(clip) >= 0.0 ? 1.0 : -1.0;
            for (std::size_t edgeIndex = 0; edgeIndex < clip.size() && !subject.empty(); ++edgeIndex)
            {
                const ContactPoint2d edgeStart = clip[edgeIndex];
                const ContactPoint2d edgeEnd = clip[(edgeIndex + 1) % clip.size()];
                const double edgeLength = std::hypot(edgeEnd.x - edgeStart.x, edgeEnd.y - edgeStart.y);
                const double sideTolerance = distanceEpsilon * edgeLength;
                if (!std::isfinite(edgeLength) || !std::isfinite(sideTolerance) || edgeLength == 0.0)
                {
                    return {};
                }
                std::vector<ContactPoint2d> output;
                output.reserve(subject.size() + 1U);
                ContactPoint2d previous = subject.back();
                double previousSide = clipOrientation * Cross2d(edgeStart, edgeEnd, previous);
                bool previousInside = previousSide >= -sideTolerance;
                for (const ContactPoint2d& current : subject)
                {
                    const double currentSide = clipOrientation * Cross2d(edgeStart, edgeEnd, current);
                    const bool currentInside = currentSide >= -sideTolerance;
                    if (currentInside != previousInside)
                    {
                        const double denominator = previousSide - currentSide;
                        if (std::isfinite(denominator) && denominator != 0.0)
                        {
                            const double parameter = previousSide / denominator;
                            output.push_back({previous.x + parameter * (current.x - previous.x),
                                              previous.y + parameter * (current.y - previous.y)});
                        }
                    }
                    if (currentInside)
                    {
                        output.push_back(current);
                    }
                    previous = current;
                    previousSide = currentSide;
                    previousInside = currentInside;
                }
                subject = std::move(output);
            }
            return subject;
        }

        [[nodiscard]] bool HasPositiveAreaFaceContact(const SCBrepBody& first,
                                                       const SCBrepBody& second,
                                                       const SCGeometryTolerance3d& tolerance)
        {
            const auto appendProjected = [&](const SCBrepBody& body,
                                             const SCBrepFace& face,
                                             const SCPlane& referencePlane,
                                             const SCVector3d& u,
                                             const SCVector3d& v,
                                             std::vector<ContactPoint2d>& polygon) {
                std::vector<SCPoint3d> vertices;
                if (!Detail::AppendLoopVertices(body, face.OuterLoopRef(), vertices, tolerance.distanceEpsilon) ||
                    vertices.size() < 3U)
                {
                    return false;
                }
                polygon.reserve(vertices.size());
                for (const SCPoint3d& point : vertices)
                {
                    const SCVector3d delta = point - referencePlane.origin;
                    const double x = Dot(delta, u);
                    const double y = Dot(delta, v);
                    if (!std::isfinite(x) || !std::isfinite(y))
                    {
                        return false;
                    }
                    polygon.push_back({x, y});
                }
                return std::isfinite(SignedArea2d(polygon)) && std::abs(SignedArea2d(polygon)) > 0.0;
            };

            for (const SCBrepFace& firstFace : first.ShellAtRef(0).Faces())
            {
                const auto* firstSurface = dynamic_cast<const SCPlaneSurface*>(firstFace.SupportSurface());
                SCPlane firstPlane;
                if (firstSurface == nullptr || firstFace.HoleCount() != 0 ||
                    !Detail::TryActualPlane(*firstSurface, tolerance, firstPlane))
                {
                    continue;
                }
                const SCVector3d normal = firstPlane.UnitNormal(tolerance.distanceEpsilon);
                if (!normal.IsValid())
                {
                    continue;
                }
                const SCVector3d referenceAxis = std::abs(normal.x) < 0.8 ? SCVector3d{1.0, 0.0, 0.0}
                                                                           : SCVector3d{0.0, 1.0, 0.0};
                const SCVector3d rawU = Cross(referenceAxis, normal);
                const double uLength = std::hypot(rawU.x, rawU.y, rawU.z);
                if (!std::isfinite(uLength) || uLength <= tolerance.angleEpsilon)
                {
                    continue;
                }
                const SCVector3d u = rawU / uLength;
                const SCVector3d v = Cross(normal, u);
                std::vector<ContactPoint2d> firstPolygon;
                if (!appendProjected(first, firstFace, firstPlane, u, v, firstPolygon))
                {
                    continue;
                }
                for (const SCBrepFace& secondFace : second.ShellAtRef(0).Faces())
                {
                    const auto* secondSurface = dynamic_cast<const SCPlaneSurface*>(secondFace.SupportSurface());
                    SCPlane secondPlane;
                    if (secondSurface == nullptr || secondFace.HoleCount() != 0 ||
                        !Detail::TryActualPlane(*secondSurface, tolerance, secondPlane))
                    {
                        continue;
                    }
                    const double supportScale = std::max({1.0,
                                                          std::abs(firstPlane.origin.x),
                                                          std::abs(firstPlane.origin.y),
                                                          std::abs(firstPlane.origin.z),
                                                          std::abs(secondPlane.origin.x),
                                                          std::abs(secondPlane.origin.y),
                                                          std::abs(secondPlane.origin.z)});
                    const double supportRoundoffBound =
                        16.0 * std::numeric_limits<double>::epsilon() * supportScale;
                    if (!std::isfinite(supportRoundoffBound) ||
                        !AreCoplanar(firstPlane, secondPlane, supportRoundoffBound, tolerance.angleEpsilon) ||
                        Dot(normal, secondPlane.UnitNormal(tolerance.distanceEpsilon)) >= 0.0)
                    {
                        continue;
                    }
                    std::vector<ContactPoint2d> secondPolygon;
                    if (!appendProjected(second, secondFace, firstPlane, u, v, secondPolygon))
                    {
                        continue;
                    }
                    const std::vector<ContactPoint2d> overlap =
                        ClipConvexPolygon2d(firstPolygon, secondPolygon, tolerance.distanceEpsilon);
                    if (overlap.size() < 3U)
                    {
                        continue;
                    }
                    double scale = 0.0;
                    for (std::size_t index = 0; index < overlap.size(); ++index)
                    {
                        const ContactPoint2d& point = overlap[index];
                        const ContactPoint2d& next = overlap[(index + 1) % overlap.size()];
                        scale = std::max(scale, std::hypot(next.x - point.x, next.y - point.y));
                    }
                    const double areaThreshold = tolerance.distanceEpsilon * scale;
                    const double area = std::abs(SignedArea2d(overlap));
                    if (std::isfinite(area) && std::isfinite(areaThreshold) && area > areaThreshold)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        [[nodiscard]] ConvexIntersectionAttempt TryBuildConvexIntersection(
            const SCBrepBody& first,
            const SCBrepBody& second,
            const SCGeometryTolerance3d& tolerance,
            SCBrepBody& result)
        {
            const double epsilon = tolerance.distanceEpsilon;
            const double angleEpsilon = tolerance.angleEpsilon;
            BooleanSolid3d firstSolid;
            BooleanSolid3d secondSolid;
            if (!TryBuildBooleanSolid(first, tolerance, firstSolid) ||
                !TryBuildBooleanSolid(second, tolerance, secondSolid))
            {
                return ConvexIntersectionAttempt::Unsupported;
            }

            const auto hasAxisAlignedPlanes = [&](const BooleanSolid3d& solid) {
                return std::all_of(solid.planes.begin(), solid.planes.end(), [&](const SCPlane& plane) {
                    const double x = std::abs(plane.normal.x);
                    const double y = std::abs(plane.normal.y);
                    const double z = std::abs(plane.normal.z);
                    return (x >= 1.0 - angleEpsilon && y <= angleEpsilon && z <= angleEpsilon) ||
                           (y >= 1.0 - angleEpsilon && x <= angleEpsilon && z <= angleEpsilon) ||
                           (z >= 1.0 - angleEpsilon && x <= angleEpsilon && y <= angleEpsilon);
                });
            };
            if (hasAxisAlignedPlanes(firstSolid) && hasAxisAlignedPlanes(secondSolid))
            {
                for (std::size_t axis = 0; axis < 3U; ++axis)
                {
                    const auto coordinate = [axis](const SCPoint3d& point) {
                        return axis == 0U ? point.x : (axis == 1U ? point.y : point.z);
                    };
                    double firstMin = std::numeric_limits<double>::infinity();
                    double firstMax = -std::numeric_limits<double>::infinity();
                    double secondMin = std::numeric_limits<double>::infinity();
                    double secondMax = -std::numeric_limits<double>::infinity();
                    for (const SCPoint3d& point : firstSolid.vertices)
                    {
                        firstMin = std::min(firstMin, coordinate(point));
                        firstMax = std::max(firstMax, coordinate(point));
                    }
                    for (const SCPoint3d& point : secondSolid.vertices)
                    {
                        secondMin = std::min(secondMin, coordinate(point));
                        secondMax = std::max(secondMax, coordinate(point));
                    }
                    const double overlap = std::min(firstMax, secondMax) - std::max(firstMin, secondMin);
                    const double scale = std::max({1.0, std::abs(firstMin), std::abs(firstMax),
                                                   std::abs(secondMin), std::abs(secondMax)});
                    const double roundoff = 64.0 * std::numeric_limits<double>::epsilon() * scale;
                    if (std::isfinite(overlap) && overlap > 0.0 && overlap <= roundoff)
                    {
                        return ConvexIntersectionAttempt::Unsupported;
                    }
                }
            }

            if (HasNoPositiveConvexIntersection(first, second, firstSolid, secondSolid, tolerance))
            {
                return ConvexIntersectionAttempt::Empty;
            }

            std::vector<SCPlane> planes = firstSolid.planes;
            for (const SCPlane& secondPlane : secondSolid.planes)
            {
                bool redundant = false;
                for (const SCPlane& existingPlane : planes)
                {
                    if (!AreCoplanar(existingPlane, secondPlane, epsilon, angleEpsilon))
                    {
                        continue;
                    }
                    const double alignment = Dot(existingPlane.normal, secondPlane.normal);
                    const double coordinateScale =
                        std::max({1.0, std::abs(existingPlane.origin.x), std::abs(existingPlane.origin.y),
                                  std::abs(existingPlane.origin.z), std::abs(secondPlane.origin.x),
                                  std::abs(secondPlane.origin.y), std::abs(secondPlane.origin.z)});
                    const double roundoff =
                        128.0 * std::numeric_limits<double>::epsilon() * coordinateScale;
                    const double offset = std::abs(existingPlane.SignedDistanceTo(secondPlane.origin, 0.0));
                    if (!std::isfinite(alignment) || !std::isfinite(roundoff) || !std::isfinite(offset) ||
                        offset > roundoff)
                    {
                        return ConvexIntersectionAttempt::Unsupported;
                    }
                    if (alignment < 0.0)
                    {
                        return ConvexIntersectionAttempt::Empty;
                    }
                    redundant = true;
                    break;
                }
                if (!redundant)
                {
                    planes.push_back(secondPlane);
                }
            }
            std::vector<SCPoint3d> vertices;
            for (std::size_t firstIndex = 0; firstIndex < planes.size(); ++firstIndex)
            {
                for (std::size_t secondIndex = firstIndex + 1; secondIndex < planes.size(); ++secondIndex)
                {
                    for (std::size_t thirdIndex = secondIndex + 1; thirdIndex < planes.size(); ++thirdIndex)
                    {
                        SCPoint3d point;
                        if (TryIntersectThreePlanes(
                                planes[firstIndex], planes[secondIndex], planes[thirdIndex], epsilon, angleEpsilon, point) &&
                            IsInsideAllHalfSpaces(planes, point, epsilon) && !HasPoint(vertices, point, epsilon))
                        {
                            vertices.push_back(point);
                        }
                    }
                }
            }
            if (vertices.size() < 4)
            {
                return ConvexIntersectionAttempt::NumericalUncertainty;
            }

            std::vector<PolyhedronFace3d> faces;
            for (const SCPlane& plane : planes)
            {
                std::vector<SCPoint3d> faceVertices;
                for (const SCPoint3d& vertex : vertices)
                {
                    if (std::abs(plane.SignedDistanceTo(vertex, epsilon)) <= epsilon &&
                        !HasPoint(faceVertices, vertex, epsilon))
                    {
                        faceVertices.push_back(vertex);
                    }
                }
                if (faceVertices.size() < 3)
                {
                    continue;
                }

                SCPoint3d faceCenter{};
                for (const SCPoint3d& vertex : faceVertices)
                {
                    faceCenter.x += vertex.x;
                    faceCenter.y += vertex.y;
                    faceCenter.z += vertex.z;
                }
                const double inverseCount = 1.0 / static_cast<double>(faceVertices.size());
                faceCenter.x *= inverseCount;
                faceCenter.y *= inverseCount;
                faceCenter.z *= inverseCount;

                const SCVector3d normal = plane.UnitNormal(epsilon);
                const SCVector3d reference = std::abs(normal.x) < 0.8 ? SCVector3d{1.0, 0.0, 0.0} : SCVector3d{0.0, 1.0, 0.0};
                const SCVector3d uAxis = Cross(reference, normal).Normalized(epsilon);
                const SCVector3d vAxis = Cross(normal, uAxis).Normalized(epsilon);
                if (!uAxis.IsValid() || !vAxis.IsValid())
                {
                    return ConvexIntersectionAttempt::NumericalUncertainty;
                }
                std::sort(faceVertices.begin(), faceVertices.end(), [&](const SCPoint3d& left, const SCPoint3d& right) {
                    const SCVector3d leftOffset = left - faceCenter;
                    const SCVector3d rightOffset = right - faceCenter;
                    return std::atan2(Dot(leftOffset, vAxis), Dot(leftOffset, uAxis)) <
                           std::atan2(Dot(rightOffset, vAxis), Dot(rightOffset, uAxis));
                });
                faces.emplace_back(plane, PolyhedronLoop3d(std::move(faceVertices)));
            }

            const PolyhedronBrepBodyConversion3d converted = ConvertToBrepBody(PolyhedronBody(std::move(faces)), epsilon);
            if (!converted.success ||
                !IsClosedManifoldSingleShell(converted.body, tolerance))
            {
                return ConvexIntersectionAttempt::NumericalUncertainty;
            }
            const auto smallVolume = Detail::MagnitudeWithinPower(Geometry::Volume(converted.body, epsilon), epsilon, 3);
            if (!smallVolume || *smallVolume)
            {
                return ConvexIntersectionAttempt::NumericalUncertainty;
            }

            result = converted.body;
            return ConvexIntersectionAttempt::Success;
        }

        [[nodiscard]] BodyBooleanResult3d MakeMultiBodyResult(std::vector<SCBrepBody> bodies, const char* message)
        {
            BodyBooleanResult3d result;
            result.issue = BodyBooleanIssue3d::None;
            std::sort(bodies.begin(), bodies.end(), [](const SCBrepBody& first, const SCBrepBody& second) {
                return BoundsLexicographicallyLess(first.Bounds(), second.Bounds());
            });
            result.bodies = std::move(bodies);
            result.message = message;
            return result;
        }

        [[nodiscard]] BodyBooleanResult3d MakeEmptyResult(const char* message)
        {
            BodyBooleanResult3d result;
            result.issue = BodyBooleanIssue3d::None;
            result.producedEmptyResult = true;
            result.message = message;
            return result;
        }

        [[nodiscard]] BodyBooleanResult3d ValidateBooleanResult(BodyBooleanResult3d result,
                                                                 const SCGeometryTolerance3d& tolerance)
        {
            if (result.issue != BodyBooleanIssue3d::None)
            {
                result.body = SCBrepBody{};
                result.bodies.clear();
                result.producedEmptyResult = false;
                return result;
            }

            const bool hasBody = result.body.FaceCount() > 0;
            const bool hasBodies = !result.bodies.empty();
            const unsigned int payloadKinds = static_cast<unsigned int>(hasBody) +
                                              static_cast<unsigned int>(hasBodies) +
                                              static_cast<unsigned int>(result.producedEmptyResult);
            if (payloadKinds != 1U || (hasBody && !IsClosedManifold(result.body, tolerance)) ||
                (hasBodies && result.bodies.size() < 2U))
            {
                BodyBooleanResult3d uncertain = MakeNumericalUncertaintyResult();
                uncertain.message += " Result payload shape or shell topology validation failed.";
                return uncertain;
            }

            const auto hasPositiveFiniteVolume = [&](const SCBrepBody& body) {
                const double volume = Geometry::Volume(body, tolerance);
                return IsClosedManifold(body, tolerance) && std::isfinite(volume) && volume > 0.0;
            };
            if ((hasBody && !hasPositiveFiniteVolume(result.body)) ||
                (hasBodies && !std::all_of(result.bodies.begin(), result.bodies.end(), hasPositiveFiniteVolume)))
            {
                BodyBooleanResult3d uncertain = MakeNumericalUncertaintyResult();
                uncertain.message += " Result component volume validation failed.";
                return uncertain;
            }
            return result;
        }

        [[nodiscard]] BodyBooleanResult3d RunGeneralPlanarCsg(const SCBrepBody& first,
                                                               const SCBrepBody& second,
                                                               const BodyBooleanOptions3d& options,
                                                               Detail::PlanarBodyCsgOperation3d operation)
        {
            const auto uncertain = [](const std::string& reason) {
                BodyBooleanResult3d result = MakeNumericalUncertaintyResult();
                result.message += std::string(" Verification stage: ") + reason + ".";
                return result;
            };
            const Detail::PlanarBodyCsgResult3d csg =
                Detail::RunPlanarBodyCsg3d(first, second, operation, options.tolerance);
            if (!csg.success)
            {
                if (operation == Detail::PlanarBodyCsgOperation3d::Intersection &&
                    csg.diagnostic == "splitter returned an unproven empty boundary" &&
                    ProvesNoPositiveIntersection(first, second, options.tolerance))
                {
                    return MakeEmptyResult("Triangle/convex separation and an exterior interior witness proved the regularized intersection empty.");
                }
                BodyBooleanResult3d result = MakeNumericalUncertaintyResult();
                if (!csg.diagnostic.empty())
                {
                    result.message += " Internal CSG stage: " + csg.diagnostic + ".";
                }
                return result;
            }
            if (csg.producedEmptyResult)
            {
                return MakeEmptyResult("The planar CSG kernel proved that the regularized result is empty.");
            }
            if (csg.bodies.empty())
            {
                return uncertain("empty payload contract");
            }

            const auto evaluateMembership = [&](const SCPoint3d& point, bool& inside) {
                const SCPointContainment3dWithStatus firstLocation =
                    LocatePointWithStatus(point, first, options.tolerance);
                const SCPointContainment3dWithStatus secondLocation =
                    LocatePointWithStatus(point, second, options.tolerance);
                if (firstLocation.state != SCGeometryOperationState::HasResult || !firstLocation.payloadValid ||
                    secondLocation.state != SCGeometryOperationState::HasResult || !secondLocation.payloadValid ||
                    firstLocation.payload == SCPointContainment3d::OnBoundary ||
                    secondLocation.payload == SCPointContainment3d::OnBoundary)
                {
                    return false;
                }
                const bool inFirst = firstLocation.payload == SCPointContainment3d::Inside;
                const bool inSecond = secondLocation.payload == SCPointContainment3d::Inside;
                switch (operation)
                {
                    case Detail::PlanarBodyCsgOperation3d::Union:
                        inside = inFirst || inSecond;
                        break;
                    case Detail::PlanarBodyCsgOperation3d::Intersection:
                        inside = inFirst && inSecond;
                        break;
                    case Detail::PlanarBodyCsgOperation3d::Difference:
                        inside = inFirst && !inSecond;
                        break;
                }
                return true;
            };
            for (const SCBrepBody& body : csg.bodies)
            {
                for (const SCBrepShell& shell : body.Shells())
                {
                    for (const SCBrepFace& face : shell.Faces())
                    {
                        const auto* planeSurface = dynamic_cast<const SCPlaneSurface*>(face.SupportSurface());
                        if (planeSurface == nullptr)
                        {
                            return uncertain("boundary coverage face support");
                        }
                        const SCVector3d supportNormal =
                            planeSurface->SupportPlane().UnitNormal(options.tolerance.distanceEpsilon);
                        if (!supportNormal.IsValid())
                        {
                            return uncertain("boundary coverage support normal");
                        }
                        const auto collectLoopPoints = [&](const SCBrepLoop& loop, std::vector<SCPoint3d>& points) {
                            points.clear();
                            points.reserve(loop.CoedgeCount());
                            for (const SCBrepCoedge& coedge : loop.Coedges())
                            {
                                std::size_t startVertex = 0;
                                std::size_t endVertex = 0;
                                if (!Detail::TryGetCoedgeVertexIndices(body.Edges(), body.VertexCount(), coedge,
                                                                       startVertex, endVertex))
                                {
                                    return false;
                                }
                                points.push_back(body.VertexAtRef(startVertex).Point());
                            }
                            return points.size() >= 3U;
                        };
                        std::vector<SCPoint3d> outerPoints;
                        if (!collectLoopPoints(face.OuterLoopRef(), outerPoints))
                        {
                            return uncertain("boundary coverage outer loop topology");
                        }
                        std::vector<PolyhedronLoop3d> holeLoops;
                        holeLoops.reserve(face.HoleCount());
                        for (const SCBrepLoop& hole : face.HoleLoops())
                        {
                            std::vector<SCPoint3d> holePoints;
                            if (!collectLoopPoints(hole, holePoints))
                            {
                                return uncertain("boundary coverage hole loop topology");
                            }
                            holeLoops.emplace_back(std::move(holePoints));
                        }
                        const PolyhedronFace3d polygonFace(planeSurface->SupportPlane(),
                                                           PolyhedronLoop3d(std::move(outerPoints)),
                                                           std::move(holeLoops));
                        const PolyhedronMeshConversion3d faceMesh =
                            ConvertToTriangleMesh(polygonFace, options.tolerance.distanceEpsilon);
                        if (!faceMesh.success || faceMesh.mesh.TriangleCount() == 0U)
                        {
                            return uncertain("boundary coverage face triangulation");
                        }
                        for (std::size_t triangleIndex = 0;
                             triangleIndex < faceMesh.mesh.TriangleCount();
                             ++triangleIndex)
                        {
                            bool provenTriangle = false;
                            std::string witnessFailure;
                            const SCTriangle3d triangle = faceMesh.mesh.TriangleAt(triangleIndex);
                            constexpr std::array<std::array<double, 3>, 7> barycentricSamples{{
                                {1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0}, {0.6, 0.2, 0.2},
                                {0.2, 0.6, 0.2}, {0.2, 0.2, 0.6},
                                {0.3713906763541037, 0.52999894000318, 0.0986103836427163},
                                {0.52999894000318, 0.0986103836427163, 0.3713906763541037},
                                {0.0986103836427163, 0.3713906763541037, 0.52999894000318}}};
                            for (const auto& weights : barycentricSamples)
                            {
                                const SCPoint3d sample{triangle.a.x * weights[0] + triangle.b.x * weights[1] +
                                                           triangle.c.x * weights[2],
                                                       triangle.a.y * weights[0] + triangle.b.y * weights[1] +
                                                           triangle.c.y * weights[2],
                                                       triangle.a.z * weights[0] + triangle.b.z * weights[1] +
                                                           triangle.c.z * weights[2]};
                                const double coordinateScale = std::max({1.0, std::abs(sample.x), std::abs(sample.y),
                                                                         std::abs(sample.z)});
                                const double edgeScale = std::min({(triangle.b - triangle.a).Length(),
                                                                   (triangle.c - triangle.b).Length(),
                                                                   (triangle.a - triangle.c).Length()});
                                if (!sample.IsValid() || !std::isfinite(edgeScale) || edgeScale <= 0.0)
                                {
                                    return uncertain("boundary coverage triangle witness construction");
                                }
                                constexpr std::array<double, 9> offsetScales{16.0, 64.0, 256.0, 512.0, 1024.0,
                                                                             2048.0, 4096.0, 8192.0, 16384.0};
                                for (const double scale : offsetScales)
                                {
                                    const double offset = std::max(
                                        scale * options.tolerance.distanceEpsilon,
                                        256.0 * std::numeric_limits<double>::epsilon() * coordinateScale);
                                    if (!std::isfinite(offset) || offset <= options.tolerance.distanceEpsilon)
                                    {
                                        continue;
                                    }
                                    const SCPoint3d outsidePoint = sample + supportNormal * offset;
                                    const SCPoint3d insidePoint = sample - supportNormal * offset;
                                    bool outsideIsResult = false;
                                    bool insideIsResult = false;
                                    if (!outsidePoint.IsValid() || !insidePoint.IsValid())
                                    {
                                        continue;
                                    }
                                    if (!evaluateMembership(outsidePoint, outsideIsResult))
                                    {
                                        const auto firstLocation =
                                            LocatePointWithStatus(outsidePoint, first, options.tolerance);
                                        const auto secondLocation =
                                            LocatePointWithStatus(outsidePoint, second, options.tolerance);
                                        witnessFailure = "outside witness unknown at " + std::to_string(sample.x) + "," +
                                                         std::to_string(sample.y) + "," + std::to_string(sample.z) +
                                                         " normal " + std::to_string(supportNormal.x) + "," +
                                                         std::to_string(supportNormal.y) + "," +
                                                         std::to_string(supportNormal.z) + " offset " +
                                                         std::to_string(offset) + " (states " +
                                                         std::to_string(static_cast<int>(firstLocation.state)) + "," +
                                                         std::to_string(static_cast<int>(secondLocation.state)) + ")";
                                        continue;
                                    }
                                    if (!evaluateMembership(insidePoint, insideIsResult))
                                    {
                                        witnessFailure = "inside witness unknown at " + std::to_string(sample.x) + "," +
                                                         std::to_string(sample.y) + "," + std::to_string(sample.z);
                                        continue;
                                    }
                                    if (outsideIsResult || !insideIsResult)
                                    {
                                        witnessFailure = outsideIsResult ? "outside boundary witness belongs to result"
                                                                         : "inside boundary witness is outside result";
                                        continue;
                                    }
                                    provenTriangle = true;
                                    break;
                                }
                                if (provenTriangle)
                                {
                                    break;
                                }
                            }
                            if (!provenTriangle)
                            {
                                const std::string failure = witnessFailure.empty()
                                                                ? "boundary triangle membership witnesses could not be proven"
                                                                : witnessFailure;
                                return uncertain("triangle " + std::to_string(triangleIndex) + ": " + failure);
                            }
                        }
                    }
                }
            }

            std::string measurementFailure;
            const auto computeVolumeAndArea = [&](const SCBrepBody& body,
                                                  double& volume,
                                                  double& area) {
                volume = Geometry::Volume(body, options.tolerance);
                area = 0.0;
                if (!std::isfinite(volume) || volume <= 0.0)
                {
                    measurementFailure = "non-positive or non-finite body volume (" + std::to_string(volume) + ")";
                    return false;
                }
                const auto loopArea = [&](const SCBrepLoop& loop,
                                          const SCVector3d& unitNormal,
                                          double& loopAreaValue) {
                    SCVector3d twiceArea{};
                    SCPoint3d reference{};
                    bool hasReference = false;
                    std::vector<SCPoint3d> points;
                    points.reserve(loop.CoedgeCount());
                    for (const SCBrepCoedge& coedge : loop.Coedges())
                    {
                        std::size_t startVertex = 0;
                        std::size_t endVertex = 0;
                        if (!Detail::TryGetCoedgeVertexIndices(body.Edges(), body.VertexCount(), coedge,
                                                               startVertex, endVertex))
                        {
                            return false;
                        }
                        const SCPoint3d point = body.VertexAtRef(startVertex).Point();
                        if (!hasReference)
                        {
                            reference = point;
                            hasReference = true;
                        }
                        points.push_back(point);
                    }
                    if (points.size() < 3)
                    {
                        return false;
                    }
                    for (std::size_t index = 0; index < points.size(); ++index)
                    {
                        twiceArea = twiceArea +
                                    Cross(points[index] - reference,
                                          points[(index + 1) % points.size()] - reference);
                    }
                    loopAreaValue = 0.5 * std::abs(Dot(twiceArea, unitNormal));
                    return std::isfinite(loopAreaValue) && loopAreaValue > 0.0;
                };
                for (const SCBrepShell& shell : body.Shells())
                {
                    for (const SCBrepFace& face : shell.Faces())
                    {
                        const auto* planeSurface = dynamic_cast<const SCPlaneSurface*>(face.SupportSurface());
                        if (planeSurface == nullptr)
                        {
                            measurementFailure = "result face does not have a planar support";
                            return false;
                        }
                        const SCVector3d unitNormal =
                            planeSurface->SupportPlane().UnitNormal(options.tolerance.distanceEpsilon);
                        if (!unitNormal.IsValid())
                        {
                            measurementFailure = "result face has an invalid support normal";
                            return false;
                        }
                        double faceArea = 0.0;
                        if (!loopArea(face.OuterLoopRef(), unitNormal, faceArea))
                        {
                            measurementFailure = "result face has an invalid outer boundary area";
                            return false;
                        }
                        for (const SCBrepLoop& hole : face.HoleLoops())
                        {
                            double holeArea = 0.0;
                            if (!loopArea(hole, unitNormal, holeArea))
                            {
                                measurementFailure = "result face has an invalid hole boundary area";
                                return false;
                            }
                            faceArea -= holeArea;
                        }
                        if (!std::isfinite(faceArea) || faceArea <= 0.0)
                        {
                            measurementFailure = "result face has a non-positive filled area";
                            return false;
                        }
                        area += faceArea;
                    }
                }
                if (!std::isfinite(area) || area <= 0.0)
                {
                    measurementFailure = "non-positive or non-finite accumulated area";
                    return false;
                }
                return true;
            };

            double resultVolume = 0.0;
            double resultArea = 0.0;
            for (const SCBrepBody& body : csg.bodies)
            {
                double bodyVolume = 0.0;
                double bodyArea = 0.0;
                if (!IsClosedManifold(body, options.tolerance))
                {
                    return uncertain("result shell topology");
                }
                if (!computeVolumeAndArea(body, bodyVolume, bodyArea))
                {
                    return uncertain(measurementFailure.c_str());
                }
                resultVolume += bodyVolume;
                resultArea += bodyArea;
            }
            if (!std::isfinite(resultVolume) || !std::isfinite(resultArea))
            {
                return uncertain("non-finite accumulated result measure");
            }

            // Union 降级标志：当独立求交不可用且交集也未被证明为空时，Union 以交集=0
            // 为假设执行体积守恒校验。此时结果体积未经独立交集体积证实，需在返回 message
            // 中标注，让调用方可感知验证强度降级。Difference 路径在同样情形仍返回 uncertain。
            bool unionDegraded = false;
            if (operation == Detail::PlanarBodyCsgOperation3d::Intersection)
            {
                const double firstVolume = Geometry::Volume(first, options.tolerance);
                const double secondVolume = Geometry::Volume(second, options.tolerance);
                const double comparisonScale = std::max({std::abs(firstVolume),
                                                         std::abs(secondVolume),
                                                         std::abs(resultVolume)});
                const double roundoffBound = 128.0 * std::numeric_limits<double>::epsilon() * comparisonScale *
                                             static_cast<double>(first.FaceCount() + second.FaceCount() +
                                                                 csg.bodies.size());
                const double geometricBound = options.tolerance.distanceEpsilon * resultArea;
                const double allowedError = roundoffBound + geometricBound;
                if (!std::isfinite(firstVolume) || !std::isfinite(secondVolume) ||
                    !std::isfinite(allowedError) || firstVolume <= 0.0 || secondVolume <= 0.0 ||
                    resultVolume > std::min(firstVolume, secondVolume) + allowedError)
                {
                    return uncertain("intersection exceeds an input volume");
                }
            }

            if (operation != Detail::PlanarBodyCsgOperation3d::Intersection)
            {
                Detail::PlanarBodyCsgResult3d intersection;
                bool emptyIntersectionProven = false;
                bool intersectionVolumeKnown = false;
                SCBrepBody convexIntersectionBody;
                const ConvexIntersectionAttempt convexIntersection =
                    TryBuildConvexIntersection(first, second, options.tolerance, convexIntersectionBody);
                if (convexIntersection == ConvexIntersectionAttempt::Success)
                {
                    intersection.bodies.push_back(std::move(convexIntersectionBody));
                    intersection.success = true;
                    intersectionVolumeKnown = true;
                }
                else if (convexIntersection == ConvexIntersectionAttempt::Empty)
                {
                    emptyIntersectionProven = true;
                }
                else
                {
                    intersection = Detail::RunPlanarBodyCsg3d(
                        first, second, Detail::PlanarBodyCsgOperation3d::Intersection, options.tolerance);
                }
                if (!emptyIntersectionProven &&
                    (!intersection.success || intersection.producedEmptyResult || intersection.bodies.empty()))
                {
                    emptyIntersectionProven =
                        !intersection.success &&
                        intersection.diagnostic == "splitter returned an unproven empty boundary" &&
                        ProvesNoPositiveIntersection(first, second, options.tolerance);
                    if (!emptyIntersectionProven && operation != Detail::PlanarBodyCsgOperation3d::Union)
                    {
                        return uncertain("independent intersection volume unavailable");
                    }
                    // Union 在此豁免 uncertain：交集体积将按 0 假设继续校验，标记降级。
                    if (!emptyIntersectionProven && operation == Detail::PlanarBodyCsgOperation3d::Union)
                    {
                        unionDegraded = true;
                    }
                }
                if (!emptyIntersectionProven && intersection.success &&
                    !intersection.producedEmptyResult && !intersection.bodies.empty())
                {
                    intersectionVolumeKnown = true;
                }
                double intersectionVolume = 0.0;
                double intersectionArea = 0.0;
                if (intersectionVolumeKnown)
                {
                    for (const SCBrepBody& body : intersection.bodies)
                    {
                        double bodyVolume = 0.0;
                        double bodyArea = 0.0;
                        if (!IsClosedManifold(body, options.tolerance))
                        {
                            return uncertain("intersection shell topology");
                        }
                        if (!computeVolumeAndArea(body, bodyVolume, bodyArea))
                        {
                            return uncertain("intersection volume or face area");
                        }
                        intersectionVolume += bodyVolume;
                        intersectionArea += bodyArea;
                    }
                }
                const double firstVolume = Geometry::Volume(first, options.tolerance);
                const double secondVolume = Geometry::Volume(second, options.tolerance);
                const double expectedVolume = operation == Detail::PlanarBodyCsgOperation3d::Union
                                                  ? firstVolume + secondVolume - intersectionVolume
                                                  : firstVolume - intersectionVolume;
                const double comparisonScale = std::max({std::abs(firstVolume),
                                                         std::abs(secondVolume),
                                                         std::abs(intersectionVolume),
                                                         std::abs(resultVolume)});
                const double roundoffBound = 128.0 * std::numeric_limits<double>::epsilon() * comparisonScale *
                                             static_cast<double>(first.FaceCount() + second.FaceCount() +
                                                                 csg.bodies.size() + intersection.bodies.size());
                const double geometricBound = options.tolerance.distanceEpsilon *
                                              (resultArea + intersectionArea);
                const double allowedError = roundoffBound + geometricBound;
                if (!std::isfinite(firstVolume) || !std::isfinite(secondVolume) ||
                    !std::isfinite(expectedVolume) || !std::isfinite(allowedError) || expectedVolume <= 0.0 ||
                    std::abs(resultVolume - expectedVolume) > allowedError)
                {
                    return uncertain("volume conservation mismatch");
                }
            }
            if (csg.bodies.size() == 1)
            {
                return unionDegraded
                           ? MakeSingleBodyResult(csg.bodies.front(),
                                                  "Validated planar polyhedral CSG result. "
                                                  "Intersection volume not independently verified.")
                           : MakeSingleBodyResult(csg.bodies.front(), "Validated planar polyhedral CSG result.");
            }
            return unionDegraded
                       ? MakeMultiBodyResult(csg.bodies,
                                             "Validated planar polyhedral CSG result components. "
                                             "Intersection volume not independently verified.")
                       : MakeMultiBodyResult(csg.bodies, "Validated planar polyhedral CSG result components.");
        }

        [[nodiscard]] bool HasFaces(const SCBrepBody& body)
        {
            return body.FaceCount() > 0;
        }

        [[nodiscard]] bool HasFaces(const PolyhedronBody& body)
        {
            return body.FaceCount() > 0;
        }

        [[nodiscard]] bool NearlyEqual(double left, double right, double epsilon)
        {
            return std::abs(left - right) <= epsilon;
        }

        [[nodiscard]] bool NearlyEqualScaled(double left, double right, double epsilon)
        {
            if (!std::isfinite(left) || !std::isfinite(right) || !std::isfinite(epsilon) || epsilon<0) return false;
            if (left==right) return true;
            const double scale = std::max(std::abs(left), std::abs(right));
            const auto absolute=Detail::MagnitudeWithinPower(std::abs(left-right),epsilon,3);
            return (absolute && *absolute) || std::abs(left/scale-right/scale)<=epsilon;
        }

        [[nodiscard]] bool BoundsEqual(const SCBox3d& left, const SCBox3d& right, double epsilon)
        {
            return left.IsValid() && right.IsValid() && NearlyEqual(left.MinPoint().x, right.MinPoint().x, epsilon) &&
                   NearlyEqual(left.MinPoint().y, right.MinPoint().y, epsilon) &&
                   NearlyEqual(left.MinPoint().z, right.MinPoint().z, epsilon) &&
                   NearlyEqual(left.MaxPoint().x, right.MaxPoint().x, epsilon) &&
                   NearlyEqual(left.MaxPoint().y, right.MaxPoint().y, epsilon) &&
                   NearlyEqual(left.MaxPoint().z, right.MaxPoint().z, epsilon);
        }

        [[nodiscard]] bool BoundsLexicographicallyLess(const SCBox3d& first, const SCBox3d& second)
        {
            if (first.MinPoint().x != second.MinPoint().x)
            {
                return first.MinPoint().x < second.MinPoint().x;
            }
            if (first.MinPoint().y != second.MinPoint().y)
            {
                return first.MinPoint().y < second.MinPoint().y;
            }
            if (first.MinPoint().z != second.MinPoint().z)
            {
                return first.MinPoint().z < second.MinPoint().z;
            }
            if (first.MaxPoint().x != second.MaxPoint().x)
            {
                return first.MaxPoint().x < second.MaxPoint().x;
            }
            if (first.MaxPoint().y != second.MaxPoint().y)
            {
                return first.MaxPoint().y < second.MaxPoint().y;
            }
            if (first.MaxPoint().z != second.MaxPoint().z)
            {
                return first.MaxPoint().z < second.MaxPoint().z;
            }
            return false;
        }

        [[nodiscard]] bool BoundsDisjoint(const SCBox3d& left, const SCBox3d& right, double epsilon)
        {
            return left.IsValid() && right.IsValid() &&
                   (left.MaxPoint().x < right.MinPoint().x - epsilon ||
                    right.MaxPoint().x < left.MinPoint().x - epsilon ||
                    left.MaxPoint().y < right.MinPoint().y - epsilon ||
                    right.MaxPoint().y < left.MinPoint().y - epsilon ||
                    left.MaxPoint().z < right.MinPoint().z - epsilon ||
                    right.MaxPoint().z < left.MinPoint().z - epsilon);
        }

        [[nodiscard]] double BoxVolume(const SCBox3d& box)
        {
            if (!box.IsValid())
            {
                return 0.0;
            }

            return box.Width() * box.Height() * box.Depth();
        }

        [[nodiscard]] bool HasPositiveBoxVolume(const SCBox3d& box, double epsilon)
        {
            return box.IsValid() && box.Width() > epsilon && box.Height() > epsilon && box.Depth() > epsilon;
        }

        [[nodiscard]] double CoordinateAt(const SCPoint3d& point, int axis)
        {
            switch (axis)
            {
                case 0:
                    return point.x;
                case 1:
                    return point.y;
                default:
                    return point.z;
            }
        }

        [[nodiscard]] double BoxMinAt(const SCBox3d& box, int axis)
        {
            return CoordinateAt(box.MinPoint(), axis);
        }

        [[nodiscard]] double BoxMaxAt(const SCBox3d& box, int axis)
        {
            return CoordinateAt(box.MaxPoint(), axis);
        }

        [[nodiscard]] double NormalAt(const SCVector3d& vector, int axis)
        {
            switch (axis)
            {
                case 0:
                    return vector.x;
                case 1:
                    return vector.y;
                default:
                    return vector.z;
            }
        }

        [[nodiscard]] bool CoordinateMatchesEitherBoundary(double value,
                                                           double minValue,
                                                           double maxValue,
                                                           double epsilon)
        {
            return NearlyEqual(value, minValue, epsilon) || NearlyEqual(value, maxValue, epsilon);
        }

        [[nodiscard]] bool PointCyclesAreEquivalent(const std::vector<SCPoint3d>& first,
                                                     const std::vector<SCPoint3d>& second,
                                                     const double epsilon)
        {
            if (first.size() != second.size() || first.empty())
            {
                return false;
            }

            for (std::size_t offset = 0; offset < second.size(); ++offset)
            {
                bool sameDirection = true;
                bool oppositeDirection = true;
                for (std::size_t index = 0; index < first.size() && (sameDirection || oppositeDirection); ++index)
                {
                    sameDirection = sameDirection &&
                                    first[index].AlmostEquals(second[(offset + index) % second.size()], epsilon);
                    oppositeDirection = oppositeDirection &&
                                        first[index].AlmostEquals(
                                            second[(offset + second.size() - index) % second.size()], epsilon);
                }
                if (sameDirection || oppositeDirection)
                {
                    return true;
                }
            }
            return false;
        }

        [[nodiscard]] bool LoopsAreGeometricallyEquivalent(const SCBrepBody& first,
                                                            const SCBrepLoop& firstLoop,
                                                            const SCBrepBody& second,
                                                            const SCBrepLoop& secondLoop,
                                                            const double epsilon)
        {
            std::vector<SCPoint3d> firstVertices;
            std::vector<SCPoint3d> secondVertices;
            return Detail::AppendLoopVertices(first, firstLoop, firstVertices, epsilon) &&
                   Detail::AppendLoopVertices(second, secondLoop, secondVertices, epsilon) &&
                   PointCyclesAreEquivalent(firstVertices, secondVertices, epsilon);
        }

        [[nodiscard]] bool FaceSupportsAreGeometricallyEquivalent(const SCBrepFace& first,
                                                                   const SCBrepFace& second,
                                                                   const double distanceEpsilon,
                                                                   const double angleEpsilon)
        {
            if (first.SupportSurface() == second.SupportSurface())
            {
                return true;
            }

            const auto* firstPlaneSurface = dynamic_cast<const SCPlaneSurface*>(first.SupportSurface());
            const auto* secondPlaneSurface = dynamic_cast<const SCPlaneSurface*>(second.SupportSurface());
            if (firstPlaneSurface == nullptr || secondPlaneSurface == nullptr)
            {
                return false;
            }

            SCPlane firstPlane, secondPlane;
            SCGeometryTolerance3d planeTolerance{};
            planeTolerance.distanceEpsilon = distanceEpsilon;
            planeTolerance.angleEpsilon = angleEpsilon;
            if (!Detail::TryActualPlane(*firstPlaneSurface, planeTolerance, firstPlane) ||
                !Detail::TryActualPlane(*secondPlaneSurface, planeTolerance, secondPlane)) return false;
            const SCVector3d firstNormal = firstPlane.UnitNormal(distanceEpsilon);
            const SCVector3d secondNormal = secondPlane.UnitNormal(distanceEpsilon);
            return firstNormal.IsValid() && secondNormal.IsValid() &&
                   UnorientedNormalAngle(firstNormal, secondNormal) <= angleEpsilon &&
                   std::abs(firstPlane.SignedDistanceTo(secondPlane.origin, distanceEpsilon)) <= distanceEpsilon;
        }

        [[nodiscard]] bool FacesAreGeometricallyEquivalent(const SCBrepBody& first,
                                                            const SCBrepFace& firstFace,
                                                            const SCBrepBody& second,
                                                            const SCBrepFace& secondFace,
                                                            const double distanceEpsilon,
                                                            const double angleEpsilon)
        {
            if (!FaceSupportsAreGeometricallyEquivalent(firstFace, secondFace, distanceEpsilon, angleEpsilon) ||
                !LoopsAreGeometricallyEquivalent(
                    first, firstFace.OuterLoopRef(), second, secondFace.OuterLoopRef(), distanceEpsilon) ||
                firstFace.HoleCount() != secondFace.HoleCount())
            {
                return false;
            }

            std::vector<bool> matched(secondFace.HoleCount(), false);
            for (const SCBrepLoop& firstHole : firstFace.HoleLoops())
            {
                bool found = false;
                for (std::size_t index = 0; index < secondFace.HoleCount(); ++index)
                {
                    if (!matched[index] && LoopsAreGeometricallyEquivalent(
                                               first, firstHole, second, secondFace.HoleAtRef(index), distanceEpsilon))
                    {
                        matched[index] = true;
                        found = true;
                        break;
                    }
                }
                if (!found)
                {
                    return false;
                }
            }
            return true;
        }

        [[nodiscard]] bool BodiesAreGeometricallyEquivalent(const SCBrepBody& first,
                                                             const SCBrepBody& second,
                                                             const double distanceEpsilon,
                                                             const double angleEpsilon)
        {
            if (&first == &second)
            {
                return true;
            }
            if (first.FaceCount() != second.FaceCount() || first.EdgeCount() != second.EdgeCount() ||
                first.VertexCount() != second.VertexCount() || first.ShellCount() != second.ShellCount())
            {
                return false;
            }

            std::vector<SCBrepFace> secondFaces;
            for (const SCBrepShell& shell : second.Shells())
            {
                secondFaces.insert(secondFaces.end(), shell.Faces().begin(), shell.Faces().end());
            }
            std::vector<bool> matched(secondFaces.size(), false);
            for (const SCBrepShell& shell : first.Shells())
            {
                for (const SCBrepFace& firstFace : shell.Faces())
                {
                    bool found = false;
                    for (std::size_t index = 0; index < secondFaces.size(); ++index)
                    {
                        if (!matched[index] &&
                            FacesAreGeometricallyEquivalent(
                                first, firstFace, second, secondFaces[index], distanceEpsilon, angleEpsilon))
                        {
                            matched[index] = true;
                            found = true;
                            break;
                        }
                    }
                    if (!found)
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        [[nodiscard]] bool FaceMatchesAxisAlignedBox(
            const SCBrepBody& body, const SCBrepFace& face, const SCBox3d& box, double epsilon, int& axis, bool& onMaxSide)
        {
            if (face.HoleCount() != 0 || face.OuterLoopRef().CoedgeCount() != 4)
            {
                return false;
            }

            const auto* planeSurface = dynamic_cast<const SCPlaneSurface*>(face.SupportSurface());
            if (planeSurface == nullptr)
            {
                return false;
            }

            std::vector<SCPoint3d> outerVertices;
            if (!Detail::AppendLoopVertices(body, face.OuterLoopRef(), outerVertices, epsilon) ||
                outerVertices.size() != 4)
            {
                return false;
            }

            SCPlane actualPlane;
            SCGeometryTolerance3d planeTolerance{};
            planeTolerance.distanceEpsilon = epsilon;
            if (!Detail::TryActualPlane(*planeSurface, planeTolerance, actualPlane)) return false;
            const SCVector3d unitNormal = actualPlane.normal;
            if (!unitNormal.IsValid())
            {
                return false;
            }

            axis = -1;
            if (std::abs(unitNormal.x) > epsilon && std::abs(unitNormal.y) <= epsilon &&
                std::abs(unitNormal.z) <= epsilon)
            {
                axis = 0;
            } else if (std::abs(unitNormal.y) > epsilon && std::abs(unitNormal.x) <= epsilon &&
                       std::abs(unitNormal.z) <= epsilon)
            {
                axis = 1;
            } else if (std::abs(unitNormal.z) > epsilon && std::abs(unitNormal.x) <= epsilon &&
                       std::abs(unitNormal.y) <= epsilon)
            {
                axis = 2;
            }

            if (axis < 0)
            {
                return false;
            }

            const double faceCoordinate = CoordinateAt(outerVertices[0], axis);
            const bool onMinSide = NearlyEqual(faceCoordinate, BoxMinAt(box, axis), epsilon);
            onMaxSide = NearlyEqual(faceCoordinate, BoxMaxAt(box, axis), epsilon);
            if (onMinSide == onMaxSide)
            {
                return false;
            }

            const double normalComponent = NormalAt(unitNormal, axis);
            if ((onMaxSide && normalComponent <= 0.0) || (onMinSide && normalComponent >= 0.0))
            {
                return false;
            }

            const int otherAxis0 = (axis + 1) % 3;
            const int otherAxis1 = (axis + 2) % 3;
            std::array<bool, 4> seenCorners{};
            for (const SCPoint3d& vertex : outerVertices)
            {
                if (!NearlyEqual(CoordinateAt(vertex, axis), faceCoordinate, epsilon))
                {
                    return false;
                }

                const double coordinate0 = CoordinateAt(vertex, otherAxis0);
                const double coordinate1 = CoordinateAt(vertex, otherAxis1);
                if (!CoordinateMatchesEitherBoundary(
                        coordinate0, BoxMinAt(box, otherAxis0), BoxMaxAt(box, otherAxis0), epsilon) ||
                    !CoordinateMatchesEitherBoundary(
                        coordinate1, BoxMinAt(box, otherAxis1), BoxMaxAt(box, otherAxis1), epsilon))
                {
                    return false;
                }

                const bool bit0 = NearlyEqual(coordinate0, BoxMaxAt(box, otherAxis0), epsilon);
                const bool bit1 = NearlyEqual(coordinate1, BoxMaxAt(box, otherAxis1), epsilon);
                const std::size_t cornerIndex =
                    static_cast<std::size_t>(bit0 ? 1 : 0) + static_cast<std::size_t>(bit1 ? 2 : 0);
                seenCorners[cornerIndex] = true;
            }

            return seenCorners[0] && seenCorners[1] && seenCorners[2] && seenCorners[3];
        }

        [[nodiscard]] bool TryExtractAxisAlignedBoxFromBrep(const SCBrepBody& body, double epsilon, SCBox3d& box)
        {
            if (body.ShellCount() != 1)
            {
                return false;
            }

            box = body.Bounds();
            if (!HasPositiveBoxVolume(box, epsilon))
            {
                return false;
            }

            std::array<bool, 6> seenFaces{};
            const SCBrepShell& shell = body.ShellAtRef(0);
            for (std::size_t faceIndex = 0; faceIndex < shell.FaceCount(); ++faceIndex)
            {
                int axis = -1;
                bool onMaxSide = false;
                if (!FaceMatchesAxisAlignedBox(body, shell.FaceAtRef(faceIndex), box, epsilon, axis, onMaxSide))
                {
                    return false;
                }

                const std::size_t slot = static_cast<std::size_t>(axis * 2 + (onMaxSide ? 1 : 0));
                if (seenFaces[slot])
                {
                    return false;
                }
                seenFaces[slot] = true;
            }

            return seenFaces[0] && seenFaces[1] && seenFaces[2] && seenFaces[3] && seenFaces[4] && seenFaces[5];
        }

        [[nodiscard]] bool TryComputePositiveIntersectionBox(const SCBox3d& first,
                                                             const SCBox3d& second,
                                                             double epsilon,
                                                             SCBox3d& overlap)
        {
            if (!first.IsValid() || !second.IsValid())
            {
                return false;
            }

            overlap = SCBox3d::FromMinMax(SCPoint3d{std::max(first.MinPoint().x, second.MinPoint().x),
                                                std::max(first.MinPoint().y, second.MinPoint().y),
                                                std::max(first.MinPoint().z, second.MinPoint().z)},
                                        SCPoint3d{std::min(first.MaxPoint().x, second.MaxPoint().x),
                                                std::min(first.MaxPoint().y, second.MaxPoint().y),
                                                std::min(first.MaxPoint().z, second.MaxPoint().z)});
            return HasPositiveBoxVolume(overlap, epsilon);
        }

        [[nodiscard]] bool TryComputeIntersectionBox(const SCBox3d& first,
                                                     const SCBox3d& second,
                                                     double epsilon,
                                                     SCBox3d& overlap)
        {
            if (!first.IsValid() || !second.IsValid())
            {
                return false;
            }

            overlap = SCBox3d::FromMinMax(SCPoint3d{std::max(first.MinPoint().x, second.MinPoint().x),
                                                std::max(first.MinPoint().y, second.MinPoint().y),
                                                std::max(first.MinPoint().z, second.MinPoint().z)},
                                        SCPoint3d{std::min(first.MaxPoint().x, second.MaxPoint().x),
                                                std::min(first.MaxPoint().y, second.MaxPoint().y),
                                                std::min(first.MaxPoint().z, second.MaxPoint().z)});
            (void)epsilon;
            return overlap.IsValid();
        }

        [[nodiscard]] PolyhedronBody BuildAxisAlignedBoxPolyhedronBody(const SCBox3d& box)
        {
            const SCPoint3d minPoint = box.MinPoint();
            const SCPoint3d maxPoint = box.MaxPoint();

            return PolyhedronBody({
                PolyhedronFace3d(
                    SCPlane::FromPointAndNormal(SCPoint3d{minPoint.x, minPoint.y, minPoint.z}, SCVector3d{0.0, 0.0, -1.0}),
                    PolyhedronLoop3d({
                        SCPoint3d{minPoint.x, minPoint.y, minPoint.z},
                        SCPoint3d{minPoint.x, maxPoint.y, minPoint.z},
                        SCPoint3d{maxPoint.x, maxPoint.y, minPoint.z},
                        SCPoint3d{maxPoint.x, minPoint.y, minPoint.z},
                    })),
                PolyhedronFace3d(
                    SCPlane::FromPointAndNormal(SCPoint3d{minPoint.x, minPoint.y, maxPoint.z}, SCVector3d{0.0, 0.0, 1.0}),
                    PolyhedronLoop3d({
                        SCPoint3d{minPoint.x, minPoint.y, maxPoint.z},
                        SCPoint3d{maxPoint.x, minPoint.y, maxPoint.z},
                        SCPoint3d{maxPoint.x, maxPoint.y, maxPoint.z},
                        SCPoint3d{minPoint.x, maxPoint.y, maxPoint.z},
                    })),
                PolyhedronFace3d(
                    SCPlane::FromPointAndNormal(SCPoint3d{minPoint.x, minPoint.y, minPoint.z}, SCVector3d{0.0, -1.0, 0.0}),
                    PolyhedronLoop3d({
                        SCPoint3d{minPoint.x, minPoint.y, minPoint.z},
                        SCPoint3d{maxPoint.x, minPoint.y, minPoint.z},
                        SCPoint3d{maxPoint.x, minPoint.y, maxPoint.z},
                        SCPoint3d{minPoint.x, minPoint.y, maxPoint.z},
                    })),
                PolyhedronFace3d(
                    SCPlane::FromPointAndNormal(SCPoint3d{maxPoint.x, minPoint.y, minPoint.z}, SCVector3d{1.0, 0.0, 0.0}),
                    PolyhedronLoop3d({
                        SCPoint3d{maxPoint.x, minPoint.y, minPoint.z},
                        SCPoint3d{maxPoint.x, maxPoint.y, minPoint.z},
                        SCPoint3d{maxPoint.x, maxPoint.y, maxPoint.z},
                        SCPoint3d{maxPoint.x, minPoint.y, maxPoint.z},
                    })),
                PolyhedronFace3d(
                    SCPlane::FromPointAndNormal(SCPoint3d{minPoint.x, maxPoint.y, minPoint.z}, SCVector3d{0.0, 1.0, 0.0}),
                    PolyhedronLoop3d({
                        SCPoint3d{minPoint.x, maxPoint.y, minPoint.z},
                        SCPoint3d{minPoint.x, maxPoint.y, maxPoint.z},
                        SCPoint3d{maxPoint.x, maxPoint.y, maxPoint.z},
                        SCPoint3d{maxPoint.x, maxPoint.y, minPoint.z},
                    })),
                PolyhedronFace3d(
                    SCPlane::FromPointAndNormal(SCPoint3d{minPoint.x, minPoint.y, minPoint.z}, SCVector3d{-1.0, 0.0, 0.0}),
                    PolyhedronLoop3d({
                        SCPoint3d{minPoint.x, minPoint.y, minPoint.z},
                        SCPoint3d{minPoint.x, minPoint.y, maxPoint.z},
                        SCPoint3d{minPoint.x, maxPoint.y, maxPoint.z},
                        SCPoint3d{minPoint.x, maxPoint.y, minPoint.z},
                    })),
            });
        }

        [[nodiscard]] BodyBooleanResult3d MakeAxisAlignedBoxResult(const SCBox3d& box,
                                                                   double epsilon,
                                                                   const char* message)
        {
            const PolyhedronBrepBodyConversion3d converted =
                ConvertToBrepBody(BuildAxisAlignedBoxPolyhedronBody(box), epsilon);
            if (!converted.success)
            {
                return MakeUnsupportedResult();
            }

            return MakeSingleBodyResult(converted.body, message);
        }

        [[nodiscard]] bool FaceMatchesAxisAlignedBox(
            const PolyhedronFace3d& face, const SCBox3d& box, double epsilon, int& axis, bool& onMaxSide)
        {
            if (face.HoleCount() != 0 || face.OuterLoopRef().VertexCount() != 4)
            {
                return false;
            }

            const SCVector3d unitNormal = face.SupportPlane().UnitNormal(epsilon);
            if (!unitNormal.IsValid())
            {
                return false;
            }

            axis = -1;
            if (std::abs(unitNormal.x) > epsilon && std::abs(unitNormal.y) <= epsilon &&
                std::abs(unitNormal.z) <= epsilon)
            {
                axis = 0;
            } else if (std::abs(unitNormal.y) > epsilon && std::abs(unitNormal.x) <= epsilon &&
                       std::abs(unitNormal.z) <= epsilon)
            {
                axis = 1;
            } else if (std::abs(unitNormal.z) > epsilon && std::abs(unitNormal.x) <= epsilon &&
                       std::abs(unitNormal.y) <= epsilon)
            {
                axis = 2;
            }

            if (axis < 0)
            {
                return false;
            }

            const double faceCoordinate = CoordinateAt(face.OuterLoopRef().VertexAt(0), axis);
            const bool onMinSide = NearlyEqual(faceCoordinate, BoxMinAt(box, axis), epsilon);
            onMaxSide = NearlyEqual(faceCoordinate, BoxMaxAt(box, axis), epsilon);
            if (onMinSide == onMaxSide)
            {
                return false;
            }

            const double normalComponent = NormalAt(unitNormal, axis);
            if ((onMaxSide && normalComponent <= 0.0) || (onMinSide && normalComponent >= 0.0))
            {
                return false;
            }

            const int otherAxis0 = (axis + 1) % 3;
            const int otherAxis1 = (axis + 2) % 3;
            std::array<bool, 4> seenCorners{};
            for (const SCPoint3d& vertex : face.OuterLoopRef().Vertices())
            {
                if (!NearlyEqual(CoordinateAt(vertex, axis), faceCoordinate, epsilon))
                {
                    return false;
                }

                const double coordinate0 = CoordinateAt(vertex, otherAxis0);
                const double coordinate1 = CoordinateAt(vertex, otherAxis1);
                if (!CoordinateMatchesEitherBoundary(
                        coordinate0, BoxMinAt(box, otherAxis0), BoxMaxAt(box, otherAxis0), epsilon) ||
                    !CoordinateMatchesEitherBoundary(
                        coordinate1, BoxMinAt(box, otherAxis1), BoxMaxAt(box, otherAxis1), epsilon))
                {
                    return false;
                }

                const bool high0 = NearlyEqual(coordinate0, BoxMaxAt(box, otherAxis0), epsilon);
                const bool high1 = NearlyEqual(coordinate1, BoxMaxAt(box, otherAxis1), epsilon);
                const std::size_t cornerIndex = (high0 ? 2U : 0U) + (high1 ? 1U : 0U);
                if (seenCorners[cornerIndex])
                {
                    return false;
                }
                seenCorners[cornerIndex] = true;
            }

            return seenCorners[0] && seenCorners[1] && seenCorners[2] && seenCorners[3];
        }

        [[nodiscard]] bool TryExtractAxisAlignedBox(const PolyhedronBody& body, double epsilon, SCBox3d& box)
        {
            if (!body.IsValid(epsilon) || body.FaceCount() != 6)
            {
                return false;
            }

            box = body.Bounds();
            if (!HasPositiveBoxVolume(box, epsilon))
            {
                return false;
            }

            std::array<bool, 6> seenFaces{};
            for (std::size_t faceIndex = 0; faceIndex < body.FaceCount(); ++faceIndex)
            {
                int axis = -1;
                bool onMaxSide = false;
                if (!FaceMatchesAxisAlignedBox(body.FaceAtRef(faceIndex), box, epsilon, axis, onMaxSide))
                {
                    return false;
                }

                const std::size_t slot = static_cast<std::size_t>(axis * 2 + (onMaxSide ? 1 : 0));
                if (seenFaces[slot])
                {
                    return false;
                }
                seenFaces[slot] = true;
            }

            return seenFaces[0] && seenFaces[1] && seenFaces[2] && seenFaces[3] && seenFaces[4] && seenFaces[5];
        }

        [[nodiscard]] bool TryExtractAxisAlignedBox(const SCBrepBody& body, double epsilon, SCBox3d& box)
        {
            if (TryExtractAxisAlignedBoxFromBrep(body, epsilon, box))
            {
                return true;
            }

            const BrepBodyConversion3d converted = ConvertToPolyhedronBody(body, epsilon);
            if (!converted.success)
            {
                return false;
            }

            return TryExtractAxisAlignedBox(converted.body, epsilon, box);
        }

        [[nodiscard]] bool TryComputeSingleBoxUnion(
            const SCBox3d& first, const SCBox3d& second, const SCBox3d& overlap, double epsilon, SCBox3d& united)
        {
            united = SCBox3d::FromMinMax(SCPoint3d{std::min(first.MinPoint().x, second.MinPoint().x),
                                               std::min(first.MinPoint().y, second.MinPoint().y),
                                               std::min(first.MinPoint().z, second.MinPoint().z)},
                                       SCPoint3d{std::max(first.MaxPoint().x, second.MaxPoint().x),
                                               std::max(first.MaxPoint().y, second.MaxPoint().y),
                                               std::max(first.MaxPoint().z, second.MaxPoint().z)});
            if (!HasPositiveBoxVolume(united, epsilon) || BoundsDisjoint(first, second, 0.0))
            {
                return false;
            }

            const double unionVolume = BoxVolume(first) + BoxVolume(second) - BoxVolume(overlap);
            return NearlyEqualScaled(BoxVolume(united), unionVolume, epsilon);
        }

        [[nodiscard]] std::vector<double> CollectBoxCoordinates(const SCBox3d& first,
                                                                const SCBox3d& second,
                                                                const int axis,
                                                                const double epsilon)
        {
            std::vector<double> coordinates{
                BoxMinAt(first, axis), BoxMaxAt(first, axis), BoxMinAt(second, axis), BoxMaxAt(second, axis)};
            std::sort(coordinates.begin(), coordinates.end());

            std::vector<double> unique;
            unique.reserve(coordinates.size());
            for (const double coordinate : coordinates)
            {
                if (unique.empty() || !NearlyEqual(unique.back(), coordinate, epsilon))
                {
                    unique.push_back(coordinate);
                }
            }
            return unique;
        }

        [[nodiscard]] bool ContainsPoint(const SCBox3d& box, const SCPoint3d& point, const double epsilon)
        {
            return point.x >= box.MinPoint().x - epsilon && point.x <= box.MaxPoint().x + epsilon &&
                   point.y >= box.MinPoint().y - epsilon && point.y <= box.MaxPoint().y + epsilon &&
                   point.z >= box.MinPoint().z - epsilon && point.z <= box.MaxPoint().z + epsilon;
        }

        [[nodiscard]] PolyhedronFace3d MakeAxisAlignedCellFace(const SCPoint3d& minPoint,
                                                               const SCPoint3d& maxPoint,
                                                               const int axis,
                                                               const bool onMaxSide)
        {
            if (axis == 0)
            {
                const double x = onMaxSide ? maxPoint.x : minPoint.x;
                const SCVector3d normal{onMaxSide ? 1.0 : -1.0, 0.0, 0.0};
                const std::vector<SCPoint3d> vertices = onMaxSide ? std::vector<SCPoint3d>{{x, minPoint.y, minPoint.z},
                                                                                           {x, maxPoint.y, minPoint.z},
                                                                                           {x, maxPoint.y, maxPoint.z},
                                                                                           {x, minPoint.y, maxPoint.z}}
                                                                  : std::vector<SCPoint3d>{{x, minPoint.y, minPoint.z},
                                                                                           {x, minPoint.y, maxPoint.z},
                                                                                           {x, maxPoint.y, maxPoint.z},
                                                                                           {x, maxPoint.y, minPoint.z}};
                return PolyhedronFace3d(SCPlane::FromPointAndNormal(vertices.front(), normal),
                                        PolyhedronLoop3d(vertices));
            }

            if (axis == 1)
            {
                const double y = onMaxSide ? maxPoint.y : minPoint.y;
                const SCVector3d normal{0.0, onMaxSide ? 1.0 : -1.0, 0.0};
                const std::vector<SCPoint3d> vertices = onMaxSide ? std::vector<SCPoint3d>{{minPoint.x, y, minPoint.z},
                                                                                           {minPoint.x, y, maxPoint.z},
                                                                                           {maxPoint.x, y, maxPoint.z},
                                                                                           {maxPoint.x, y, minPoint.z}}
                                                                  : std::vector<SCPoint3d>{{minPoint.x, y, minPoint.z},
                                                                                           {maxPoint.x, y, minPoint.z},
                                                                                           {maxPoint.x, y, maxPoint.z},
                                                                                           {minPoint.x, y, maxPoint.z}};
                return PolyhedronFace3d(SCPlane::FromPointAndNormal(vertices.front(), normal),
                                        PolyhedronLoop3d(vertices));
            }

            const double z = onMaxSide ? maxPoint.z : minPoint.z;
            const SCVector3d normal{0.0, 0.0, onMaxSide ? 1.0 : -1.0};
            const std::vector<SCPoint3d> vertices = onMaxSide ? std::vector<SCPoint3d>{{minPoint.x, minPoint.y, z},
                                                                                       {maxPoint.x, minPoint.y, z},
                                                                                       {maxPoint.x, maxPoint.y, z},
                                                                                       {minPoint.x, maxPoint.y, z}}
                                                              : std::vector<SCPoint3d>{{minPoint.x, minPoint.y, z},
                                                                                       {minPoint.x, maxPoint.y, z},
                                                                                       {maxPoint.x, maxPoint.y, z},
                                                                                       {maxPoint.x, minPoint.y, z}};
            return PolyhedronFace3d(SCPlane::FromPointAndNormal(vertices.front(), normal), PolyhedronLoop3d(vertices));
        }

        [[nodiscard]] bool TryBuildFaceConnectedBoxUnion(const SCBox3d& first,
                                                         const SCBox3d& second,
                                                         const double epsilon,
                                                         SCBrepBody& result)
        {
            if (BoundsDisjoint(first, second, 0.0))
            {
                return false;
            }
            const std::vector<double> x = CollectBoxCoordinates(first, second, 0, epsilon);
            const std::vector<double> y = CollectBoxCoordinates(first, second, 1, epsilon);
            const std::vector<double> z = CollectBoxCoordinates(first, second, 2, epsilon);
            if (x.size() < 2 || y.size() < 2 || z.size() < 2)
            {
                return false;
            }

            const std::size_t xCount = x.size() - 1;
            const std::size_t yCount = y.size() - 1;
            const std::size_t zCount = z.size() - 1;
            const auto cellIndex = [yCount, zCount](const std::size_t ix, const std::size_t iy, const std::size_t iz) {
                return (ix * yCount + iy) * zCount + iz;
            };
            std::vector<bool> occupied(xCount * yCount * zCount, false);
            std::size_t occupiedCount = 0;
            for (std::size_t ix = 0; ix < xCount; ++ix)
            {
                for (std::size_t iy = 0; iy < yCount; ++iy)
                {
                    for (std::size_t iz = 0; iz < zCount; ++iz)
                    {
                        const SCPoint3d center{
                            std::midpoint(x[ix], x[ix + 1]), std::midpoint(y[iy], y[iy + 1]), std::midpoint(z[iz], z[iz + 1])};
                        const std::size_t index = cellIndex(ix, iy, iz);
                        occupied[index] =
                            ContainsPoint(first, center, epsilon) || ContainsPoint(second, center, epsilon);
                        occupiedCount += occupied[index] ? 1U : 0U;
                    }
                }
            }
            if (occupiedCount == 0)
            {
                return false;
            }

            std::vector<bool> visited(occupied.size(), false);
            std::vector<std::size_t> pending;
            const std::size_t seed =
                static_cast<std::size_t>(std::find(occupied.begin(), occupied.end(), true) - occupied.begin());
            pending.push_back(seed);
            visited[seed] = true;
            std::size_t connectedCount = 0;
            while (!pending.empty())
            {
                const std::size_t current = pending.back();
                pending.pop_back();
                ++connectedCount;
                const std::size_t iz = current % zCount;
                const std::size_t flattened = current / zCount;
                const std::size_t iy = flattened % yCount;
                const std::size_t ix = flattened / yCount;
                const std::array<std::array<std::size_t, 3>, 6> neighbors{{
                    {{ix > 0 ? ix - 1 : xCount, iy, iz}},
                    {{ix + 1 < xCount ? ix + 1 : xCount, iy, iz}},
                    {{ix, iy > 0 ? iy - 1 : yCount, iz}},
                    {{ix, iy + 1 < yCount ? iy + 1 : yCount, iz}},
                    {{ix, iy, iz > 0 ? iz - 1 : zCount}},
                    {{ix, iy, iz + 1 < zCount ? iz + 1 : zCount}},
                }};
                for (const auto& neighbor : neighbors)
                {
                    if (neighbor[0] >= xCount || neighbor[1] >= yCount || neighbor[2] >= zCount)
                    {
                        continue;
                    }
                    const std::size_t neighborIndex = cellIndex(neighbor[0], neighbor[1], neighbor[2]);
                    if (occupied[neighborIndex] && !visited[neighborIndex])
                    {
                        visited[neighborIndex] = true;
                        pending.push_back(neighborIndex);
                    }
                }
            }
            if (connectedCount != occupiedCount)
            {
                return false;
            }

            std::vector<PolyhedronFace3d> faces;
            for (std::size_t ix = 0; ix < xCount; ++ix)
            {
                for (std::size_t iy = 0; iy < yCount; ++iy)
                {
                    for (std::size_t iz = 0; iz < zCount; ++iz)
                    {
                        if (!occupied[cellIndex(ix, iy, iz)])
                        {
                            continue;
                        }

                        const SCPoint3d minPoint{x[ix], y[iy], z[iz]};
                        const SCPoint3d maxPoint{x[ix + 1], y[iy + 1], z[iz + 1]};
                        for (int axis = 0; axis < 3; ++axis)
                        {
                            for (const bool onMaxSide : {false, true})
                            {
                                std::size_t neighborX = ix;
                                std::size_t neighborY = iy;
                                std::size_t neighborZ = iz;
                                bool hasNeighbor = false;
                                if (axis == 0)
                                {
                                    if (onMaxSide && ix + 1 < xCount)
                                    {
                                        neighborX = ix + 1;
                                        hasNeighbor = true;
                                    } else if (!onMaxSide && ix > 0)
                                    {
                                        neighborX = ix - 1;
                                        hasNeighbor = true;
                                    }
                                } else if (axis == 1)
                                {
                                    if (onMaxSide && iy + 1 < yCount)
                                    {
                                        neighborY = iy + 1;
                                        hasNeighbor = true;
                                    } else if (!onMaxSide && iy > 0)
                                    {
                                        neighborY = iy - 1;
                                        hasNeighbor = true;
                                    }
                                } else
                                {
                                    if (onMaxSide && iz + 1 < zCount)
                                    {
                                        neighborZ = iz + 1;
                                        hasNeighbor = true;
                                    } else if (!onMaxSide && iz > 0)
                                    {
                                        neighborZ = iz - 1;
                                        hasNeighbor = true;
                                    }
                                }

                                if (!hasNeighbor || !occupied[cellIndex(neighborX, neighborY, neighborZ)])
                                {
                                    faces.push_back(MakeAxisAlignedCellFace(minPoint, maxPoint, axis, onMaxSide));
                                }
                            }
                        }
                    }
                }
            }

            const PolyhedronBrepBodyConversion3d converted =
                ConvertToBrepBody(PolyhedronBody(std::move(faces)), epsilon);
            if (!converted.success || !converted.body.IsValid() || converted.body.ShellCount() != 1 ||
                !converted.body.ShellAtRef(0).IsClosed())
            {
                return false;
            }

            result = converted.body;
            return true;
        }

        [[nodiscard]] bool TryComputeSingleBoxDifference(const SCBox3d& first,
                                                         const SCBox3d& overlap,
                                                         double epsilon,
                                                         SCBox3d& difference)
        {
            std::vector<SCBox3d> candidates;
            candidates.reserve(6);

            auto addCandidate = [&](const SCPoint3d& minPoint, const SCPoint3d& maxPoint) {
                const SCBox3d candidate = SCBox3d::FromMinMax(minPoint, maxPoint);
                if (HasPositiveBoxVolume(candidate, epsilon))
                {
                    candidates.push_back(candidate);
                }
            };

            addCandidate(SCPoint3d{first.MinPoint().x, first.MinPoint().y, first.MinPoint().z},
                         SCPoint3d{overlap.MinPoint().x, first.MaxPoint().y, first.MaxPoint().z});
            addCandidate(SCPoint3d{overlap.MaxPoint().x, first.MinPoint().y, first.MinPoint().z},
                         SCPoint3d{first.MaxPoint().x, first.MaxPoint().y, first.MaxPoint().z});
            addCandidate(SCPoint3d{overlap.MinPoint().x, first.MinPoint().y, first.MinPoint().z},
                         SCPoint3d{overlap.MaxPoint().x, overlap.MinPoint().y, first.MaxPoint().z});
            addCandidate(SCPoint3d{overlap.MinPoint().x, overlap.MaxPoint().y, first.MinPoint().z},
                         SCPoint3d{overlap.MaxPoint().x, first.MaxPoint().y, first.MaxPoint().z});
            addCandidate(SCPoint3d{overlap.MinPoint().x, overlap.MinPoint().y, first.MinPoint().z},
                         SCPoint3d{overlap.MaxPoint().x, overlap.MaxPoint().y, overlap.MinPoint().z});
            addCandidate(SCPoint3d{overlap.MinPoint().x, overlap.MinPoint().y, overlap.MaxPoint().z},
                         SCPoint3d{overlap.MaxPoint().x, overlap.MaxPoint().y, first.MaxPoint().z});

            if (candidates.size() != 1)
            {
                return false;
            }

            difference = candidates.front();
            return NearlyEqualScaled(BoxVolume(difference), BoxVolume(first) - BoxVolume(overlap), epsilon);
        }

        [[nodiscard]] bool TryDetectFaceTouchingDifferenceIdentity(const SCBox3d& first,
                                                                   const SCBox3d& second,
                                                                   double epsilon)
        {
            if (!first.IsValid() || !second.IsValid())
            {
                return false;
            }

            std::size_t positiveOverlapAxes = 0;
            std::size_t touchingAxes = 0;
            for (int axis = 0; axis < 3; ++axis)
            {
                const double firstMin = BoxMinAt(first, axis);
                const double firstMax = BoxMaxAt(first, axis);
                const double secondMin = BoxMinAt(second, axis);
                const double secondMax = BoxMaxAt(second, axis);
                const double overlapMin = std::max(firstMin, secondMin);
                const double overlapMax = std::min(firstMax, secondMax);
                if (overlapMax > overlapMin + epsilon)
                {
                    ++positiveOverlapAxes;
                    continue;
                }

                const bool touchesOnMax = NearlyEqual(firstMax, secondMin, epsilon);
                const bool touchesOnMin = NearlyEqual(secondMax, firstMin, epsilon);
                if (!touchesOnMax && !touchesOnMin)
                {
                    return false;
                }

                ++touchingAxes;
            }

            return positiveOverlapAxes == 2U && touchingAxes == 1U;
        }

        [[nodiscard]] bool BoxContains(const SCBox3d& container, const SCBox3d& containee, double epsilon)
        {
            if (!container.IsValid() || !containee.IsValid())
            {
                return false;
            }

            return container.MinPoint().x <= containee.MinPoint().x + epsilon &&
                   container.MinPoint().y <= containee.MinPoint().y + epsilon &&
                   container.MinPoint().z <= containee.MinPoint().z + epsilon &&
                   container.MaxPoint().x >= containee.MaxPoint().x - epsilon &&
                   container.MaxPoint().y >= containee.MaxPoint().y - epsilon &&
                   container.MaxPoint().z >= containee.MaxPoint().z - epsilon;
        }

        [[nodiscard]] bool ProvesBodyStrictlyInsideBody(const SCBrepBody& inner,
                                                            const SCBrepBody& outer,
                                                            const SCGeometryTolerance3d& tolerance)
        {
            if (!BoxContains(outer.Bounds(), inner.Bounds(), 0.0) ||
                !ProvesBodyBoundariesDisjoint(inner, outer, tolerance))
            {
                return false;
            }
            const PolyhedronMeshConversion3d innerMesh = ConvertToTriangleMesh(inner, tolerance);
            if (!innerMesh.success || !innerMesh.mesh.IsValid(tolerance.distanceEpsilon))
            {
                return false;
            }
            SCPoint3d interiorWitness{};
            if (!TryFindInteriorWitness(inner, innerMesh.mesh, tolerance, interiorWitness))
            {
                return false;
            }
            const SCPointContainment3dWithStatus location = LocatePointWithStatus(interiorWitness, outer, tolerance);
            return location.state == SCGeometryOperationState::HasResult && location.payloadValid &&
                   location.payload == SCPointContainment3d::Inside;
        }

        [[nodiscard]] bool TryDetectNonVolumeTouchingIntersectionEmpty(const SCBox3d& first,
                                                                       const SCBox3d& second,
                                                                       double epsilon)
        {
            if (!first.IsValid() || !second.IsValid() || BoundsDisjoint(first, second, epsilon))
            {
                return false;
            }

            std::size_t positiveOverlapAxes = 0;
            std::size_t touchingAxes = 0;
            for (int axis = 0; axis < 3; ++axis)
            {
                const double firstMin = BoxMinAt(first, axis);
                const double firstMax = BoxMaxAt(first, axis);
                const double secondMin = BoxMinAt(second, axis);
                const double secondMax = BoxMaxAt(second, axis);
                const double overlapMin = std::max(firstMin, secondMin);
                const double overlapMax = std::min(firstMax, secondMax);
                if (overlapMax > overlapMin)
                {
                    ++positiveOverlapAxes;
                    continue;
                }

                if (firstMax == secondMin || secondMax == firstMin)
                {
                    ++touchingAxes;
                    continue;
                }

                return false;
            }

            return positiveOverlapAxes < 3U && touchingAxes > 0U;
        }

        [[nodiscard]] bool TryDetectEdgeOrVertexTouchingUnionAsMultiBody(const SCBox3d& first,
                                                                         const SCBox3d& second,
                                                                         double epsilon)
        {
            if (!TryDetectNonVolumeTouchingIntersectionEmpty(first, second, epsilon))
            {
                return false;
            }

            return !TryDetectFaceTouchingDifferenceIdentity(first, second, epsilon) &&
                   !TryDetectFaceTouchingDifferenceIdentity(second, first, epsilon);
        }

        [[nodiscard]] BodyBooleanResult3d IntersectClosedSubset(const SCBrepBody& first,
                                                                const SCBrepBody& second,
                                                                const BodyBooleanOptions3d& options)
        {
            const double epsilon = ResolveTolerance(options);
            if (BodiesAreGeometricallyEquivalent(first, second, epsilon, ResolveAngularTolerance(options)))
            {
                return MakeSingleBodyResult(first, "Deterministic identical-body intersection subset.");
            }
            if (BoundsDisjoint(first.Bounds(), second.Bounds(), 0.0))
            {
                return MakeEmptyResult("Exact bounds separation proved the regularized intersection empty.");
            }
            BooleanSolid3d firstConvexSolid;
            if (TryBuildBooleanSolid(first, options.tolerance, firstConvexSolid) &&
                ProvesBodyInsideConvexSolid(second, firstConvexSolid, options.tolerance))
            {
                return MakeSingleBodyResult(second, "Convex half-space proof established body containment for intersection.");
            }
            BooleanSolid3d secondConvexSolid;
            if (TryBuildBooleanSolid(second, options.tolerance, secondConvexSolid) &&
                ProvesBodyInsideConvexSolid(first, secondConvexSolid, options.tolerance))
            {
                return MakeSingleBodyResult(first, "Convex half-space proof established body containment for intersection.");
            }
            if (ProvesBodyStrictlyInsideBody(second, first, options.tolerance))
            {
                return MakeSingleBodyResult(second, "Separated boundaries and an interior witness proved body containment for intersection.");
            }
            if (ProvesBodyStrictlyInsideBody(first, second, options.tolerance))
            {
                return MakeSingleBodyResult(first, "Separated boundaries and an interior witness proved body containment for intersection.");
            }
            if (BoundsDisjoint(first.Bounds(), second.Bounds(), epsilon))
            {
                return MakeEmptyResult("Deterministic disjoint-body empty intersection subset.");
            }

            SCBox3d firstBox;
            SCBox3d secondBox;
            SCBox3d overlapBox;
            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox))
            {
                if (BoxContains(firstBox, secondBox, epsilon))
                {
                    return MakeSingleBodyResult(second,
                                                "Deterministic axis-aligned contained-body "
                                                "intersection subset.");
                }

                if (BoxContains(secondBox, firstBox, epsilon))
                {
                    return MakeSingleBodyResult(first,
                                                "Deterministic axis-aligned contained-body "
                                                "intersection subset.");
                }
            }

            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryComputePositiveIntersectionBox(firstBox, secondBox, epsilon, overlapBox))
            {
                return MakeAxisAlignedBoxResult(overlapBox,
                                                epsilon,
                                                "Deterministic axis-aligned overlap-box intersection "
                                                "subset.");
            }

            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryDetectNonVolumeTouchingIntersectionEmpty(firstBox, secondBox, epsilon))
            {
                return MakeEmptyResult(
                    "Deterministic axis-aligned touching empty intersection "
                    "subset.");
            }

            SCBrepBody convexIntersection;
            const ConvexIntersectionAttempt convexAttempt =
                TryBuildConvexIntersection(first, second, options.tolerance, convexIntersection);
            if (convexAttempt == ConvexIntersectionAttempt::Empty)
            {
                return MakeEmptyResult("Separating axis proved the regularized convex intersection empty.");
            }
            if (convexAttempt == ConvexIntersectionAttempt::Success)
            {
                return MakeSingleBodyResult(
                    std::move(convexIntersection), "Deterministic positive-volume convex polyhedral intersection subset.");
            }
            if (convexAttempt == ConvexIntersectionAttempt::NumericalUncertainty)
            {
                return MakeNumericalUncertaintyResult();
            }

            return RunGeneralPlanarCsg(first, second, options, Detail::PlanarBodyCsgOperation3d::Intersection);
        }

        [[nodiscard]] BodyBooleanResult3d UnionClosedSubset(const SCBrepBody& first,
                                                            const SCBrepBody& second,
                                                            const BodyBooleanOptions3d& options)
        {
            const double epsilon = ResolveTolerance(options);
            if (BodiesAreGeometricallyEquivalent(first, second, epsilon, ResolveAngularTolerance(options)))
            {
                return MakeSingleBodyResult(first, "Deterministic identical-body union subset.");
            }
            if (BoundsDisjoint(first.Bounds(), second.Bounds(), 0.0))
            {
                return MakeMultiBodyResult({first, second}, "Exact bounds separation proved the union components disjoint.");
            }
            BooleanSolid3d firstConvexSolid;
            if (TryBuildBooleanSolid(first, options.tolerance, firstConvexSolid) &&
                ProvesBodyInsideConvexSolid(second, firstConvexSolid, options.tolerance))
            {
                return MakeSingleBodyResult(first, "Convex half-space proof established body containment for union.");
            }
            BooleanSolid3d secondConvexSolid;
            if (TryBuildBooleanSolid(second, options.tolerance, secondConvexSolid) &&
                ProvesBodyInsideConvexSolid(first, secondConvexSolid, options.tolerance))
            {
                return MakeSingleBodyResult(second, "Convex half-space proof established body containment for union.");
            }
            if (ProvesBodyStrictlyInsideBody(second, first, options.tolerance))
            {
                return MakeSingleBodyResult(first, "Separated boundaries and an interior witness proved body containment for union.");
            }
            if (ProvesBodyStrictlyInsideBody(first, second, options.tolerance))
            {
                return MakeSingleBodyResult(second, "Separated boundaries and an interior witness proved body containment for union.");
            }
            if (BoundsDisjoint(first.Bounds(), second.Bounds(), epsilon))
            {
                return MakeMultiBodyResult({first, second}, "Deterministic disjoint-body union subset.");
            }

            SCBox3d firstBox;
            SCBox3d secondBox;
            SCBox3d overlapBox;
            SCBox3d unionBox;
            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox))
            {
                if (BoxContains(firstBox, secondBox, epsilon))
                {
                    return MakeSingleBodyResult(first,
                                                "Deterministic axis-aligned "
                                                "contained-body union subset.");
                }

                if (BoxContains(secondBox, firstBox, epsilon))
                {
                    return MakeSingleBodyResult(second,
                                                "Deterministic axis-aligned "
                                                "contained-body union subset.");
                }
            }

            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryComputeIntersectionBox(firstBox, secondBox, epsilon, overlapBox) &&
                TryComputeSingleBoxUnion(firstBox, secondBox, overlapBox, epsilon, unionBox))
            {
                return MakeAxisAlignedBoxResult(
                    unionBox, epsilon, "Deterministic axis-aligned overlap-box union subset.");
            }

            SCBrepBody orthogonalUnion;
            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryBuildFaceConnectedBoxUnion(firstBox, secondBox, epsilon, orthogonalUnion))
            {
                return MakeSingleBodyResult(std::move(orthogonalUnion),
                                            "Deterministic face-connected axis-aligned box union subset.");
            }

            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryDetectEdgeOrVertexTouchingUnionAsMultiBody(firstBox, secondBox, epsilon))
            {
                return MakeMultiBodyResult({first, second},
                                           "Deterministic axis-aligned edge/vertex-touching "
                                           "multi-body union subset.");
            }

            BooleanSolid3d firstSolid;
            BooleanSolid3d secondSolid;
            if (TryBuildBooleanSolid(first, options.tolerance, firstSolid) &&
                TryBuildBooleanSolid(second, options.tolerance, secondSolid) &&
                HasNoPositiveConvexIntersection(first, second, firstSolid, secondSolid, options.tolerance) &&
                !HasPositiveAreaFaceContact(first, second, options.tolerance))
            {
                return MakeMultiBodyResult({first, second},
                                           "Separating axes proved convex edge/vertex contact; kept bodies separate.");
            }

            return RunGeneralPlanarCsg(first, second, options, Detail::PlanarBodyCsgOperation3d::Union);
        }

        [[nodiscard]] BodyBooleanResult3d DifferenceClosedSubset(const SCBrepBody& first,
                                                                 const SCBrepBody& second,
                                                                 const BodyBooleanOptions3d& options)
        {
            const double epsilon = ResolveTolerance(options);
            if (BodiesAreGeometricallyEquivalent(first, second, epsilon, ResolveAngularTolerance(options)))
            {
                return MakeEmptyResult("Deterministic identical-body difference empty subset.");
            }
            if (BoundsDisjoint(first.Bounds(), second.Bounds(), 0.0))
            {
                return MakeSingleBodyResult(first, "Exact bounds separation proved the difference equals the left body.");
            }
            BooleanSolid3d secondConvexSolid;
            if (TryBuildBooleanSolid(second, options.tolerance, secondConvexSolid) &&
                ProvesBodyInsideConvexSolid(first, secondConvexSolid, options.tolerance))
            {
                return MakeEmptyResult("Convex half-space proof established that the right body covers the left body.");
            }

            if (ProvesBodyStrictlyInsideBody(first, second, options.tolerance))
            {
                return MakeEmptyResult("Separated boundaries and an interior witness proved the right body covers the left body.");
            }
            if (BoundsDisjoint(first.Bounds(), second.Bounds(), epsilon))
            {
                return MakeSingleBodyResult(first, "Deterministic disjoint-body difference subset.");
            }

            SCBox3d firstBox;
            SCBox3d secondBox;
            SCBox3d overlapBox;
            SCBox3d differenceBox;
            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryComputePositiveIntersectionBox(firstBox, secondBox, epsilon, overlapBox) &&
                TryComputeSingleBoxDifference(firstBox, overlapBox, epsilon, differenceBox))
            {
                return MakeAxisAlignedBoxResult(differenceBox,
                                                epsilon,
                                                "Deterministic axis-aligned overlap-box difference "
                                                "subset.");
            }

            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) && BoxContains(secondBox, firstBox, epsilon))
            {
                return MakeEmptyResult(
                    "Deterministic axis-aligned contained difference empty "
                    "subset.");
            }

            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryDetectFaceTouchingDifferenceIdentity(firstBox, secondBox, epsilon))
            {
                return MakeSingleBodyResult(first, "Deterministic face-touching external difference subset.");
            }

            if (TryExtractAxisAlignedBox(first, epsilon, firstBox) &&
                TryExtractAxisAlignedBox(second, epsilon, secondBox) &&
                TryDetectEdgeOrVertexTouchingUnionAsMultiBody(firstBox, secondBox, epsilon))
            {
                return MakeSingleBodyResult(first,
                                            "Deterministic edge/vertex-touching external difference "
                                            "subset.");
            }

            BooleanSolid3d firstSolid;
            BooleanSolid3d secondSolid;
            if (TryBuildBooleanSolid(first, options.tolerance, firstSolid) &&
                TryBuildBooleanSolid(second, options.tolerance, secondSolid) &&
                HasNoPositiveConvexIntersection(first, second, firstSolid, secondSolid, options.tolerance))
            {
                return MakeSingleBodyResult(first,
                                            "Separating axes proved convex contact has no positive-volume difference.");
            }

            return RunGeneralPlanarCsg(first, second, options, Detail::PlanarBodyCsgOperation3d::Difference);
        }

        [[nodiscard]] BodyBooleanResult3d MakeResultForBrepBodies(const SCBrepBody& first,
                                                                  const SCBrepBody& second,
                                                                  const BodyBooleanOptions3d& options,
                                                                  const char operation)
        {
            const double epsilon = ResolveTolerance(options);
            if (!options.tolerance.IsValid() || !HasFaces(first) || !HasFaces(second) ||
                !first.IsValid(options.tolerance) || !second.IsValid(options.tolerance) ||
                !HasConsistentEdgeEndpoints(first, options.tolerance) ||
                !HasConsistentEdgeEndpoints(second, options.tolerance) ||
                !HasPlanarFaceBoundariesConsistentWithSupport(first, options.tolerance) ||
                !HasPlanarFaceBoundariesConsistentWithSupport(second, options.tolerance) ||
                !HasValidPlanarFaceRegions(first, options.tolerance) ||
                !HasValidPlanarFaceRegions(second, options.tolerance))
            {
                return MakeInvalidInputResult();
            }
            if (options.operateOnShells || first.ShellCount() != 1 || second.ShellCount() != 1)
            {
                return MakeUnsupportedResult();
            }
            if (!IsClosedManifold(first, options.tolerance) || !IsClosedManifold(second, options.tolerance))
            {
                return MakeInvalidInputResult();
            }
            if (!HasOnlyPlanarSupportSurfaces(first) || !HasOnlyPlanarSupportSurfaces(second) ||
                !HasOnlyStraightEdges(first) || !HasOnlyStraightEdges(second))
            {
                return MakeUnsupportedResult();
            }

            switch (operation)
            {
                case 'i':
                    return IntersectClosedSubset(first, second, options);
                case 'u':
                    return UnionClosedSubset(first, second, options);
                case 'd':
                    return DifferenceClosedSubset(first, second, options);
                default:
                    return MakeUnsupportedResult();
            }
        }

        [[nodiscard]] BodyBooleanResult3d MakeResultForPolyhedronBodies(const PolyhedronBody& first,
                                                                        const PolyhedronBody& second,
                                                                        const BodyBooleanOptions3d& options,
                                                                        const char operation)
        {
            const double epsilon = ResolveTolerance(options);
            if (!options.tolerance.IsValid() || !HasFaces(first) || !HasFaces(second) || !first.IsValid(epsilon) ||
                !second.IsValid(epsilon))
            {
                return MakeInvalidInputResult();
            }

            const PolyhedronBrepBodyConversion3d firstConversion = ConvertToBrepBody(first, epsilon);
            const PolyhedronBrepBodyConversion3d secondConversion = ConvertToBrepBody(second, epsilon);
            if (!firstConversion.success || !secondConversion.success)
            {
                return MakeInvalidInputResult();
            }

            return MakeResultForBrepBodies(firstConversion.body, secondConversion.body, options, operation);
        }
    }  // namespace

    BodyBooleanCapabilities3d GetBodyBooleanCapabilities3d()
    {
        BodyBooleanCapabilities3d capabilities;
        capabilities.coplanarSupportPlaneOperations = true;
        capabilities.nonPlanarSupportSurfaces = false;
        capabilities.nonConvexBodies = true;
        capabilities.multiShellBodies = false;
        capabilities.curvedBoundaries = false;
        capabilities.generalUnion = true;
        capabilities.generalDifference = true;
        capabilities.generalIntersection = true;
        capabilities.generalBrepCsg = false;
        return capabilities;
    }

    BodyBooleanResult3d IntersectBodies(const SCBrepBody& first, const SCBrepBody& second, BodyBooleanOptions3d options)
    {
        return ValidateBooleanResult(MakeResultForBrepBodies(first, second, options, 'i'), options.tolerance);
    }

    BodyBooleanResult3d UnionBodies(const SCBrepBody& first, const SCBrepBody& second, BodyBooleanOptions3d options)
    {
        return ValidateBooleanResult(MakeResultForBrepBodies(first, second, options, 'u'), options.tolerance);
    }

    BodyBooleanResult3d DifferenceBodies(const SCBrepBody& first, const SCBrepBody& second, BodyBooleanOptions3d options)
    {
        return ValidateBooleanResult(MakeResultForBrepBodies(first, second, options, 'd'), options.tolerance);
    }

    BodyBooleanResult3d IntersectBodies(const PolyhedronBody& first,
                                        const PolyhedronBody& second,
                                        BodyBooleanOptions3d options)
    {
        return ValidateBooleanResult(MakeResultForPolyhedronBodies(first, second, options, 'i'), options.tolerance);
    }

    BodyBooleanResult3d UnionBodies(const PolyhedronBody& first,
                                    const PolyhedronBody& second,
                                    BodyBooleanOptions3d options)
    {
        return ValidateBooleanResult(MakeResultForPolyhedronBodies(first, second, options, 'u'), options.tolerance);
    }

    BodyBooleanResult3d DifferenceBodies(const PolyhedronBody& first,
                                         const PolyhedronBody& second,
                                         BodyBooleanOptions3d options)
    {
        return ValidateBooleanResult(MakeResultForPolyhedronBodies(first, second, options, 'd'), options.tolerance);
    }
}  // namespace Geometry
