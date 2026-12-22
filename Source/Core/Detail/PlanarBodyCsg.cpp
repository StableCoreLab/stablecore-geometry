#include "PlanarBodyCsg.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <limits>
#include <memory>
#include <numeric>
#include <tuple>
#include <cstdint>
#include <utility>
#include <vector>

#include "Brep/BrepConversion.h"
#include "Brep/PolyhedronFace3d.h"
#include "Brep/PolyhedronLoop3d.h"
#include "Core/Measure.h"
#include "Core/Relation.h"
#include "Core/MeshConversion.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Types/Geometry3d/SCLine3d.h"
#include "Geometry3d/SCPlaneSurface.h"

namespace Geometry::Detail
{
    namespace
    {
        using TopologyEventId = std::uint64_t;

        struct Polygon3d
        {
            std::vector<SCPoint3d> vertices{};
            std::vector<TopologyEventId> vertexEvents{};
            TopologyEventId planeEvent{0};
            SCPlane plane{};
        };

        [[nodiscard]] bool MakePlane(const std::vector<SCPoint3d>& vertices,
                                     const SCGeometryTolerance3d& tolerance,
                                     SCPlane& plane)
        {
            if (vertices.size() < 3)
            {
                return false;
            }
            for (std::size_t i = 1; i + 1 < vertices.size(); ++i)
            {
                const SCVector3d firstEdge = vertices[i] - vertices[0];
                const SCVector3d secondEdge = vertices[i + 1] - vertices[0];
                const SCVector3d normal = Cross(firstEdge, secondEdge);
                const double length = std::hypot(normal.x, normal.y, normal.z);
                const double firstLength = std::hypot(firstEdge.x, firstEdge.y, firstEdge.z);
                const double secondLength = std::hypot(secondEdge.x, secondEdge.y, secondEdge.z);
                const double scale = std::max(firstLength, secondLength);
                if (!std::isfinite(length) || !std::isfinite(scale) || scale <= tolerance.distanceEpsilon)
                {
                    continue;
                }
                const double areaTolerance = tolerance.distanceEpsilon * scale;
                if (!std::isfinite(areaTolerance) || length <= areaTolerance)
                {
                    continue;
                }
                plane = SCPlane::FromPointAndNormal(vertices[0], normal / length);
                return plane.IsValid(tolerance.distanceEpsilon);
            }
            return false;
        }

        [[nodiscard]] bool PointLexicographicallyLess(const SCPoint3d& first, const SCPoint3d& second)
        {
            return std::tie(first.x, first.y, first.z) < std::tie(second.x, second.y, second.z);
        }

        void CanonicalizePolygonStart(Polygon3d& polygon)
        {
            if (polygon.vertices.empty())
            {
                return;
            }
            const auto first = std::min_element(polygon.vertices.begin(), polygon.vertices.end(),
                                                PointLexicographicallyLess);
            const std::size_t offset = static_cast<std::size_t>(first - polygon.vertices.begin());
            std::rotate(polygon.vertices.begin(), first, polygon.vertices.end());
            if (polygon.vertexEvents.size() == polygon.vertices.size())
            {
                std::rotate(polygon.vertexEvents.begin(), polygon.vertexEvents.begin() + offset,
                            polygon.vertexEvents.end());
            }
            polygon.plane.origin = polygon.vertices.front();
        }

        void CanonicalizePolygons(std::vector<Polygon3d>& polygons)
        {
            for (Polygon3d& polygon : polygons)
            {
                CanonicalizePolygonStart(polygon);
            }
            std::sort(polygons.begin(), polygons.end(), [](const Polygon3d& first, const Polygon3d& second) {
                const double firstDistance = Dot(first.plane.normal, first.plane.origin - SCPoint3d{});
                const double secondDistance = Dot(second.plane.normal, second.plane.origin - SCPoint3d{});
                const auto firstPlane = std::tie(first.plane.normal.x,
                                                 first.plane.normal.y,
                                                 first.plane.normal.z,
                                                 firstDistance);
                const auto secondPlane = std::tie(second.plane.normal.x,
                                                  second.plane.normal.y,
                                                  second.plane.normal.z,
                                                  secondDistance);
                if (firstPlane != secondPlane)
                {
                    return firstPlane < secondPlane;
                }
                return std::lexicographical_compare(first.vertices.begin(), first.vertices.end(),
                                                    second.vertices.begin(), second.vertices.end(),
                                                    PointLexicographicallyLess);
            });
        }

        [[nodiscard]] double SignedVolume(const std::vector<Polygon3d>& polygons)
        {
            SCPoint3d reference{};
            std::size_t count = 0;
            for (const Polygon3d& polygon : polygons)
            {
                for (const SCPoint3d& point : polygon.vertices)
                {
                    reference.x += point.x;
                    reference.y += point.y;
                    reference.z += point.z;
                    ++count;
                }
            }
            if (count == 0)
            {
                return 0.0;
            }
            const double inverseCount = 1.0 / static_cast<double>(count);
            reference.x *= inverseCount;
            reference.y *= inverseCount;
            reference.z *= inverseCount;

            double volume = 0.0;
            for (const Polygon3d& polygon : polygons)
            {
                for (std::size_t i = 1; i + 1 < polygon.vertices.size(); ++i)
                {
                    const SCVector3d a = polygon.vertices[0] - reference;
                    const SCVector3d b = polygon.vertices[i] - reference;
                    const SCVector3d c = polygon.vertices[i + 1] - reference;
                    volume += Dot(a, Cross(b, c)) / 6.0;
                }
            }
            return volume;
        }

        [[nodiscard]] bool MeshToPolygons(const SCBrepBody& body,
                                          const SCGeometryTolerance3d& tolerance,
                                          std::uint64_t sourceNamespace,
                                          std::vector<Polygon3d>& polygons)
        {
            const PolyhedronMeshConversion3d converted = ConvertToTriangleMesh(body, tolerance);
            if (!converted.success || !converted.mesh.IsValid(tolerance.distanceEpsilon))
            {
                return false;
            }

            std::vector<Polygon3d> candidate;
            candidate.reserve(converted.mesh.TriangleCount());
            for (const auto& triangle : converted.mesh.Triangles())
            {
                Polygon3d polygon;
                polygon.vertices = {converted.mesh.Vertices()[triangle[0]],
                                    converted.mesh.Vertices()[triangle[1]],
                                    converted.mesh.Vertices()[triangle[2]]};
                polygon.vertexEvents = {(sourceNamespace << 62U) | (static_cast<TopologyEventId>(triangle[0]) + 1U),
                                        (sourceNamespace << 62U) | (static_cast<TopologyEventId>(triangle[1]) + 1U),
                                        (sourceNamespace << 62U) | (static_cast<TopologyEventId>(triangle[2]) + 1U)};
                if (!MakePlane(polygon.vertices, tolerance, polygon.plane))
                {
                    return false;
                }
                candidate.push_back(std::move(polygon));
            }

            const double volume = SignedVolume(candidate);
            if (!std::isfinite(volume) || std::abs(volume) <= tolerance.distanceEpsilon *
                    tolerance.distanceEpsilon * tolerance.distanceEpsilon)
            {
                return false;
            }
            if (volume < 0.0)
            {
                for (Polygon3d& polygon : candidate)
                {
                    std::reverse(polygon.vertices.begin(), polygon.vertices.end());
                    std::reverse(polygon.vertexEvents.begin(), polygon.vertexEvents.end());
                    polygon.plane.normal = -polygon.plane.normal;
                }
            }
            CanonicalizePolygons(candidate);
            polygons = std::move(candidate);
            return true;
        }

        [[nodiscard]] bool AreCoplanarPlanes(const SCPlane& first,
                                              const SCPlane& second,
                                              const SCGeometryTolerance3d& tolerance)
        {
            const double alignment = Dot(first.normal, second.normal);
            const SCVector3d normalCross = Cross(first.normal, second.normal);
            const double crossLength = std::hypot(normalCross.x, normalCross.y, normalCross.z);
            if (!std::isfinite(alignment) || !std::isfinite(crossLength) ||
                std::atan2(crossLength, std::abs(alignment)) > tolerance.angleEpsilon)
            {
                return false;
            }
            const double offset = std::abs(first.SignedDistanceTo(second.origin, tolerance.distanceEpsilon));
            return std::isfinite(offset) && offset <= tolerance.distanceEpsilon;
        }

        class TopologyEventRegistry
        {
        public:
            [[nodiscard]] TopologyEventId InternPlane(const SCPlane& plane,
                                                       const SCGeometryTolerance3d& tolerance)
            {
                for (std::size_t index = 0; index < planes_.size(); ++index)
                {
                    if (AreCoplanarPlanes(planes_[index], plane, tolerance))
                    {
                        return static_cast<TopologyEventId>(index) + 1U;
                    }
                }
                planes_.push_back(plane);
                return static_cast<TopologyEventId>(planes_.size());
            }

            void RegisterSourceVertices(const std::vector<Polygon3d>& polygons)
            {
                for (const Polygon3d& polygon : polygons)
                {
                    for (std::size_t index = 0; index < polygon.vertices.size(); ++index)
                    {
                        sourceVertices_.emplace_back(polygon.vertices[index], polygon.vertexEvents[index]);
                    }
                }
            }

            [[nodiscard]] TopologyEventId InternEdgePlane(TopologyEventId first,
                                                           TopologyEventId second,
                                                           TopologyEventId plane,
                                                           const SCPoint3d& point,
                                                           const SCPoint3d& edgeStart,
                                                           const SCPoint3d& edgeEnd,
                                                           const SCGeometryTolerance3d& tolerance)
            {
                const TopologyEventId planeIntersection = InternPlaneIntersection(point, tolerance);
                if (planeIntersection != 0U)
                {
                    return planeIntersection;
                }
                bool ambiguousSourceEvent = false;
                const TopologyEventId existing = FindSourceVertexEvent(
                    point, tolerance, [&](const SCPoint3d& candidate) {
                        return plane > 0U && plane <= planes_.size() &&
                               std::abs(planes_[static_cast<std::size_t>(plane - 1U)].SignedDistanceTo(
                                   candidate, tolerance.distanceEpsilon)) <= tolerance.distanceEpsilon &&
                               PointOnSegment(candidate, edgeStart, edgeEnd, tolerance.distanceEpsilon);
                    }, ambiguousSourceEvent);
                if (existing != 0U)
                {
                    return existing;
                }
                if (ambiguousSourceEvent)
                {
                    return 0U;
                }
                bool ambiguousGeneratedEvent = false;
                const TopologyEventId generated = FindGeneratedEvent(
                    point, tolerance, [&](const SCPoint3d& candidate) {
                        return plane > 0U && plane <= planes_.size() &&
                               std::abs(planes_[static_cast<std::size_t>(plane - 1U)].SignedDistanceTo(
                                   candidate, tolerance.distanceEpsilon)) <= tolerance.distanceEpsilon &&
                               PointOnSegmentAtMachineRoundoff(candidate, edgeStart, edgeEnd);
                    }, ambiguousGeneratedEvent);
                if (generated != 0U || ambiguousGeneratedEvent)
                {
                    return generated;
                }
                if (second < first)
                {
                    std::swap(first, second);
                }
                const auto key = std::make_tuple(first, second, plane);
                const auto [found, inserted] = edgePlaneEvents_.try_emplace(key, nextEvent_);
                if (inserted)
                {
                    generatedEvents_.emplace_back(point, found->second);
                    ++nextEvent_;
                }
                return found->second;
            }

            [[nodiscard]] TopologyEventId InternEdgeEdge(TopologyEventId firstStart,
                                                          TopologyEventId firstEnd,
                                                          TopologyEventId secondStart,
                                                          TopologyEventId secondEnd,
                                                          const SCPoint3d& point,
                                                          const SCPoint3d& firstEdgeStart,
                                                          const SCPoint3d& firstEdgeEnd,
                                                          const SCPoint3d& secondEdgeStart,
                                                          const SCPoint3d& secondEdgeEnd,
                                                          const SCGeometryTolerance3d& tolerance)
            {
                const TopologyEventId planeIntersection = InternPlaneIntersection(point, tolerance);
                if (planeIntersection != 0U)
                {
                    return planeIntersection;
                }
                bool ambiguousSourceEvent = false;
                const TopologyEventId existing = FindSourceVertexEvent(
                    point, tolerance, [&](const SCPoint3d& candidate) {
                        return PointOnSegment(candidate, firstEdgeStart, firstEdgeEnd, tolerance.distanceEpsilon) &&
                               PointOnSegment(candidate, secondEdgeStart, secondEdgeEnd, tolerance.distanceEpsilon);
                    }, ambiguousSourceEvent);
                if (existing != 0U)
                {
                    return existing;
                }
                if (ambiguousSourceEvent)
                {
                    return 0U;
                }
                bool ambiguousGeneratedEvent = false;
                const TopologyEventId generated = FindGeneratedEvent(
                    point, tolerance, [&](const SCPoint3d& candidate) {
                        return PointOnSegmentAtMachineRoundoff(candidate, firstEdgeStart, firstEdgeEnd) &&
                               PointOnSegmentAtMachineRoundoff(candidate, secondEdgeStart, secondEdgeEnd);
                    }, ambiguousGeneratedEvent);
                if (generated != 0U || ambiguousGeneratedEvent)
                {
                    return generated;
                }
                if (firstEnd < firstStart)
                {
                    std::swap(firstStart, firstEnd);
                }
                if (secondEnd < secondStart)
                {
                    std::swap(secondStart, secondEnd);
                }
                if (std::tie(secondStart, secondEnd) < std::tie(firstStart, firstEnd))
                {
                    std::swap(firstStart, secondStart);
                    std::swap(firstEnd, secondEnd);
                }
                const auto key = std::make_tuple(firstStart, firstEnd, secondStart, secondEnd);
                const auto [found, inserted] = edgeEdgeEvents_.try_emplace(key, nextEvent_);
                if (inserted)
                {
                    generatedEvents_.emplace_back(point, found->second);
                    ++nextEvent_;
                }
                return found->second;
            }

            [[nodiscard]] bool MergeVertexEvents(TopologyEventId first,
                                                 TopologyEventId second,
                                                 const SCPoint3d& firstPoint,
                                                 const SCPoint3d& secondPoint)
            {
                if (first == 0U || second == 0U || !firstPoint.IsValid() || !secondPoint.IsValid())
                {
                    return false;
                }
                const TopologyEventId firstRoot = ResolveVertexEvent(first);
                const TopologyEventId secondRoot = ResolveVertexEvent(second);
                VertexEventCoordinateCluster cluster{};
                if (const auto found = vertexEventCoordinates_.find(firstRoot); found != vertexEventCoordinates_.end())
                {
                    cluster = found->second;
                }
                else
                {
                    IncludePoint(cluster, firstPoint);
                }
                if (secondRoot != firstRoot)
                {
                    if (const auto found = vertexEventCoordinates_.find(secondRoot);
                        found != vertexEventCoordinates_.end())
                    {
                        IncludeCluster(cluster, found->second);
                    }
                    else
                    {
                        IncludePoint(cluster, secondPoint);
                    }
                }
                IncludePoint(cluster, firstPoint);
                IncludePoint(cluster, secondPoint);
                const double roundoff = 128.0 * std::numeric_limits<double>::epsilon() * cluster.scale;
                if (cluster.maxX - cluster.minX > roundoff || cluster.maxY - cluster.minY > roundoff ||
                    cluster.maxZ - cluster.minZ > roundoff)
                {
                    return false;
                }
                if (firstRoot != secondRoot)
                {
                    const TopologyEventId root = std::min(firstRoot, secondRoot);
                    const TopologyEventId child = std::max(firstRoot, secondRoot);
                    vertexEventParents_[child] = root;
                    vertexEventCoordinates_[root] = cluster;
                    vertexEventCoordinates_.erase(child);
                }
                else
                {
                    vertexEventCoordinates_[firstRoot] = cluster;
                }
                return true;
            }

            [[nodiscard]] TopologyEventId CanonicalVertexEvent(TopologyEventId event) const
            {
                return ResolveVertexEvent(event);
            }

            [[nodiscard]] TopologyEventId InternSharedBoundaryEdge(TopologyEventId firstPlane,
                                                                      TopologyEventId secondPlane,
                                                                      TopologyEventId firstStart,
                                                                      TopologyEventId firstEnd,
                                                                      TopologyEventId secondStart,
                                                                      TopologyEventId secondEnd)
            {
                if (secondPlane < firstPlane)
                {
                    std::swap(firstPlane, secondPlane);
                }
                std::array<TopologyEventId, 2> firstEndpoint{firstStart, secondEnd};
                std::array<TopologyEventId, 2> secondEndpoint{firstEnd, secondStart};
                std::sort(firstEndpoint.begin(), firstEndpoint.end());
                std::sort(secondEndpoint.begin(), secondEndpoint.end());
                if (secondEndpoint < firstEndpoint)
                {
                    std::swap(firstEndpoint, secondEndpoint);
                }
                const auto key = std::make_tuple(firstPlane,
                                                 secondPlane,
                                                 firstEndpoint[0],
                                                 firstEndpoint[1],
                                                 secondEndpoint[0],
                                                 secondEndpoint[1]);
                const auto [found, inserted] = sharedBoundaryEdgeEvents_.try_emplace(key, nextEvent_);
                if (inserted)
                {
                    ++nextEvent_;
                }
                return found->second;
            }

            [[nodiscard]] TopologyEventId CanonicalEventAt(const SCPoint3d& point,
                                                             const SCGeometryTolerance3d& tolerance)
            {
                return InternPlaneIntersection(point, tolerance);
            }

        private:
            [[nodiscard]] TopologyEventId InternPlaneIntersection(const SCPoint3d& point,
                                                                   const SCGeometryTolerance3d& tolerance)
            {
                std::vector<TopologyEventId> incidentPlanes;
                for (std::size_t index = 0; index < planes_.size(); ++index)
                {
                    const double distance = std::abs(planes_[index].SignedDistanceTo(point, tolerance.distanceEpsilon));
                    if (std::isfinite(distance) && distance <= tolerance.distanceEpsilon)
                    {
                        incidentPlanes.push_back(static_cast<TopologyEventId>(index) + 1U);
                    }
                }
                if (incidentPlanes.size() < 3U)
                {
                    return 0U;
                }
                bool hasIndependentTriple = false;
                for (std::size_t first = 0; first + 2U < incidentPlanes.size() && !hasIndependentTriple; ++first)
                {
                    for (std::size_t second = first + 1U;
                         second + 1U < incidentPlanes.size() && !hasIndependentTriple;
                         ++second)
                    {
                        for (std::size_t third = second + 1U; third < incidentPlanes.size(); ++third)
                        {
                            const SCVector3d& a = planes_[static_cast<std::size_t>(incidentPlanes[first] - 1U)].normal;
                            const SCVector3d& b = planes_[static_cast<std::size_t>(incidentPlanes[second] - 1U)].normal;
                            const SCVector3d& c = planes_[static_cast<std::size_t>(incidentPlanes[third] - 1U)].normal;
                            const double determinant = Dot(a, Cross(b, c));
                            if (std::isfinite(determinant) && std::abs(determinant) > tolerance.angleEpsilon)
                            {
                                hasIndependentTriple = true;
                                break;
                            }
                        }
                    }
                }
                if (!hasIndependentTriple)
                {
                    return 0U;
                }
                const auto [found, inserted] = planeIntersectionEvents_.try_emplace(incidentPlanes, nextEvent_);
                if (inserted)
                {
                    ++nextEvent_;
                }
                return found->second;
            }

            [[nodiscard]] static bool PointOnSegmentAtMachineRoundoff(const SCPoint3d& point,
                                                                            const SCPoint3d& start,
                                                                            const SCPoint3d& end)
            {
                const SCVector3d edge = end - start;
                const double lengthSquared = Dot(edge, edge);
                const double length = std::sqrt(lengthSquared);
                const double coordinateScale = std::max({1.0, std::abs(point.x), std::abs(point.y), std::abs(point.z),
                                                         std::abs(start.x), std::abs(start.y), std::abs(start.z),
                                                         std::abs(end.x), std::abs(end.y), std::abs(end.z)});
                const double roundoff = 64.0 * std::numeric_limits<double>::epsilon() * coordinateScale;
                if (!point.IsValid() || !start.IsValid() || !end.IsValid() || !std::isfinite(length) ||
                    length <= roundoff)
                {
                    return false;
                }
                const double parameter = Dot(point - start, edge) / lengthSquared;
                if (!std::isfinite(parameter) || parameter < -roundoff / length ||
                    parameter > 1.0 + roundoff / length)
                {
                    return false;
                }
                const SCPoint3d projection = start + edge * std::clamp(parameter, 0.0, 1.0);
                const SCVector3d residual = point - projection;
                const double distance = std::hypot(residual.x, residual.y, residual.z);
                return std::isfinite(distance) && distance <= roundoff;
            }

            [[nodiscard]] TopologyEventId ResolveVertexEvent(TopologyEventId event) const
            {
                TopologyEventId root = event;
                while (true)
                {
                    const auto parent = vertexEventParents_.find(root);
                    if (parent == vertexEventParents_.end() || parent->second == root)
                    {
                        break;
                    }
                    root = parent->second;
                }
                TopologyEventId current = event;
                while (current != root)
                {
                    const auto parent = vertexEventParents_.find(current);
                    if (parent == vertexEventParents_.end())
                    {
                        break;
                    }
                    const TopologyEventId next = parent->second;
                    parent->second = root;
                    current = next;
                }
                return root;
            }

            template <typename Predicate>
            [[nodiscard]] TopologyEventId FindGeneratedEvent(const SCPoint3d& point,
                                                              const SCGeometryTolerance3d& tolerance,
                                                              Predicate&& predicate,
                                                              bool& ambiguous) const
            {
                const double coordinateScale = std::max({1.0, std::abs(point.x), std::abs(point.y), std::abs(point.z)});
                const double roundoff = 64.0 * std::numeric_limits<double>::epsilon() * coordinateScale;
                TopologyEventId event = 0U;
                SCPoint3d matchedPoint{};
                for (const auto& [candidate, candidateEvent] : generatedEvents_)
                {
                    if (std::abs(candidate.x - point.x) > roundoff ||
                        std::abs(candidate.y - point.y) > roundoff ||
                        std::abs(candidate.z - point.z) > roundoff || !predicate(candidate))
                    {
                        continue;
                    }
                    if (event == 0U)
                    {
                        event = candidateEvent;
                        matchedPoint = candidate;
                        continue;
                    }
                    const double identityRoundoff = 64.0 * std::numeric_limits<double>::epsilon() * coordinateScale;
                    if (candidateEvent == event ||
                        (std::abs(candidate.x - matchedPoint.x) <= identityRoundoff &&
                         std::abs(candidate.y - matchedPoint.y) <= identityRoundoff &&
                         std::abs(candidate.z - matchedPoint.z) <= identityRoundoff))
                    {
                        event = std::min(event, candidateEvent);
                        continue;
                    }
                    ambiguous = true;
                    return 0U;
                }
                return event;
            }

            template <typename Predicate>
            [[nodiscard]] TopologyEventId FindSourceVertexEvent(const SCPoint3d& point,
                                                                 const SCGeometryTolerance3d& tolerance,
                                                                 Predicate&& predicate,
                                                                 bool& ambiguous)
            {
                TopologyEventId event = 0U;
                SCPoint3d matchedPoint{};
                for (const auto& [candidate, candidateEvent] : sourceVertices_)
                {
                    if (!candidate.AlmostEquals(point, tolerance.distanceEpsilon) || !predicate(candidate))
                    {
                        continue;
                    }
                    if (event == 0U)
                    {
                        event = candidateEvent;
                        matchedPoint = candidate;
                        continue;
                    }
                    if (candidateEvent == event)
                    {
                        continue;
                    }
                    if (candidate.x == matchedPoint.x && candidate.y == matchedPoint.y && candidate.z == matchedPoint.z)
                    {
                        event = std::min(event, candidateEvent);
                        continue;
                    }
                    ambiguous = true;
                    return 0U;
                }
                return event;
            }

            [[nodiscard]] static bool PointOnSegment(const SCPoint3d& point,
                                                     const SCPoint3d& start,
                                                     const SCPoint3d& end,
                                                     double epsilon)
            {
                const SCVector3d edge = end - start;
                const double lengthSquared = Dot(edge, edge);
                if (!std::isfinite(lengthSquared) || lengthSquared <= 0.0)
                {
                    return false;
                }
                const double parameter = Dot(point - start, edge) / lengthSquared;
                if (!std::isfinite(parameter) || parameter < 0.0 || parameter > 1.0)
                {
                    return false;
                }
                return (start + edge * parameter).AlmostEquals(point, epsilon);
            }

            std::vector<SCPlane> planes_{};
            std::vector<std::pair<SCPoint3d, TopologyEventId>> sourceVertices_{};
            std::vector<std::pair<SCPoint3d, TopologyEventId>> generatedEvents_{};
            struct VertexEventCoordinateCluster
            {
                double minX{0.0};
                double minY{0.0};
                double minZ{0.0};
                double maxX{0.0};
                double maxY{0.0};
                double maxZ{0.0};
                double scale{1.0};
                bool initialized{false};
            };

            static void IncludePoint(VertexEventCoordinateCluster& cluster, const SCPoint3d& point)
            {
                if (!cluster.initialized)
                {
                    cluster.minX = cluster.maxX = point.x;
                    cluster.minY = cluster.maxY = point.y;
                    cluster.minZ = cluster.maxZ = point.z;
                    cluster.scale = std::max({1.0, std::abs(point.x), std::abs(point.y), std::abs(point.z)});
                    cluster.initialized = true;
                    return;
                }
                cluster.minX = std::min(cluster.minX, point.x);
                cluster.minY = std::min(cluster.minY, point.y);
                cluster.minZ = std::min(cluster.minZ, point.z);
                cluster.maxX = std::max(cluster.maxX, point.x);
                cluster.maxY = std::max(cluster.maxY, point.y);
                cluster.maxZ = std::max(cluster.maxZ, point.z);
                cluster.scale = std::max({cluster.scale, std::abs(point.x), std::abs(point.y), std::abs(point.z)});
            }

            static void IncludeCluster(VertexEventCoordinateCluster& target,
                                       const VertexEventCoordinateCluster& source)
            {
                if (!source.initialized)
                {
                    return;
                }
                IncludePoint(target, {source.minX, source.minY, source.minZ});
                IncludePoint(target, {source.maxX, source.maxY, source.maxZ});
                target.scale = std::max(target.scale, source.scale);
            }

            mutable std::map<TopologyEventId, TopologyEventId> vertexEventParents_{};
            std::map<TopologyEventId, VertexEventCoordinateCluster> vertexEventCoordinates_{};
            std::map<std::tuple<TopologyEventId, TopologyEventId, TopologyEventId>, TopologyEventId>
                edgePlaneEvents_{};
            std::map<std::tuple<TopologyEventId, TopologyEventId, TopologyEventId, TopologyEventId>, TopologyEventId>
                edgeEdgeEvents_{};
            std::map<std::vector<TopologyEventId>, TopologyEventId> planeIntersectionEvents_{};
            std::map<std::tuple<TopologyEventId,
                                TopologyEventId,
                                TopologyEventId,
                                TopologyEventId,
                                TopologyEventId,
                                TopologyEventId>, TopologyEventId> sharedBoundaryEdgeEvents_{};
            TopologyEventId nextEvent_{3ULL << 62U};
        };

        void AssignPlaneEvents(std::vector<Polygon3d>& polygons,
                               TopologyEventRegistry& events,
                               const SCGeometryTolerance3d& tolerance)
        {
            for (Polygon3d& polygon : polygons)
            {
                polygon.planeEvent = events.InternPlane(polygon.plane, tolerance);
            }
        }

        [[nodiscard]] bool MakeArrangementFragment(const std::vector<SCPoint3d>& inputVertices,
                                                    const std::vector<TopologyEventId>& inputEvents,
                                                    const SCPlane& sourcePlane,
                                                    const SCGeometryTolerance3d& tolerance,
                                                    Polygon3d& fragment,
                                                    bool& hasArea)
        {
            if (inputVertices.size() != inputEvents.size())
            {
                return false;
            }
            std::vector<SCPoint3d> vertices;
            std::vector<TopologyEventId> vertexEvents;
            vertices.reserve(inputVertices.size());
            vertexEvents.reserve(inputEvents.size());
            for (std::size_t index = 0; index < inputVertices.size(); ++index)
            {
                const auto existing = std::find(vertexEvents.begin(), vertexEvents.end(), inputEvents[index]);
                if (existing != vertexEvents.end())
                {
                    const std::size_t existingIndex = static_cast<std::size_t>(existing - vertexEvents.begin());
                    if (!vertices[existingIndex].AlmostEquals(inputVertices[index], tolerance.distanceEpsilon))
                    {
                        return false;
                    }
                    continue;
                }
                if (std::any_of(vertices.begin(), vertices.end(), [&](const SCPoint3d& point) {
                        return point.AlmostEquals(inputVertices[index], tolerance.distanceEpsilon);
                    }))
                {
                    // Coincidence without shared event identity is ambiguous topology.
                    return false;
                }
                vertices.push_back(inputVertices[index]);
                vertexEvents.push_back(inputEvents[index]);
            }
            if (vertices.size() < 3U)
            {
                hasArea = false;
                return true;
            }
            if (!MakePlane(vertices, tolerance, fragment.plane))
            {
                return false;
            }
            if (Dot(fragment.plane.normal, sourcePlane.normal) < 0.0)
            {
                std::reverse(vertices.begin(), vertices.end());
                std::reverse(vertexEvents.begin(), vertexEvents.end());
                fragment.plane.normal = -fragment.plane.normal;
            }
            fragment.vertices = std::move(vertices);
            fragment.vertexEvents = std::move(vertexEvents);
            hasArea = true;
            return true;
        }

        [[nodiscard]] bool SplitPolygonByCoplanarEdge(const Polygon3d& polygon,
                                                       const SCPoint3d& edgeStart,
                                                       TopologyEventId edgeStartEvent,
                                                       const SCPoint3d& edgeEnd,
                                                       TopologyEventId edgeEndEvent,
                                                       const SCGeometryTolerance3d& tolerance,
                                                       TopologyEventRegistry& events,
                                                       std::vector<Polygon3d>& fragments,
                                                       bool& split)
        {
            if (polygon.vertices.size() != polygon.vertexEvents.size())
            {
                return false;
            }
            const SCVector3d edge = edgeEnd - edgeStart;
            const SCVector3d rawNormal = Cross(polygon.plane.normal, edge);
            const double normalLength = std::hypot(rawNormal.x, rawNormal.y, rawNormal.z);
            if (!std::isfinite(normalLength) || normalLength <= tolerance.distanceEpsilon)
            {
                return false;
            }
            const SCVector3d cutNormal = rawNormal / normalLength;
            std::vector<double> distances;
            distances.reserve(polygon.vertices.size());
            bool hasFront = false;
            bool hasBack = false;
            for (const SCPoint3d& point : polygon.vertices)
            {
                const double distance = Dot(point - edgeStart, cutNormal);
                if (!std::isfinite(distance))
                {
                    return false;
                }
                distances.push_back(distance);
                hasFront = hasFront || distance > tolerance.distanceEpsilon;
                hasBack = hasBack || distance < -tolerance.distanceEpsilon;
            }
            split = hasFront && hasBack;
            if (!split)
            {
                fragments.push_back(polygon);
                return true;
            }

            std::vector<SCPoint3d> frontVertices;
            std::vector<SCPoint3d> backVertices;
            std::vector<TopologyEventId> frontEvents;
            std::vector<TopologyEventId> backEvents;
            for (std::size_t index = 0; index < polygon.vertices.size(); ++index)
            {
                const std::size_t next = (index + 1U) % polygon.vertices.size();
                const SCPoint3d& current = polygon.vertices[index];
                const SCPoint3d& following = polygon.vertices[next];
                const double currentDistance = distances[index];
                const double nextDistance = distances[next];
                if (currentDistance >= -tolerance.distanceEpsilon)
                {
                    frontVertices.push_back(current);
                    frontEvents.push_back(polygon.vertexEvents[index]);
                }
                if (currentDistance <= tolerance.distanceEpsilon)
                {
                    backVertices.push_back(current);
                    backEvents.push_back(polygon.vertexEvents[index]);
                }
                if ((currentDistance > tolerance.distanceEpsilon && nextDistance < -tolerance.distanceEpsilon) ||
                    (currentDistance < -tolerance.distanceEpsilon && nextDistance > tolerance.distanceEpsilon))
                {
                    const double denominator = currentDistance - nextDistance;
                    if (!std::isfinite(denominator) || denominator == 0.0)
                    {
                        return false;
                    }
                    const double parameter = currentDistance / denominator;
                    if (!std::isfinite(parameter) || parameter <= 0.0 || parameter >= 1.0)
                    {
                        return false;
                    }
                    const SCPoint3d intersection = current + (following - current) * parameter;
                    if (!intersection.IsValid() ||
                        std::abs(Dot(intersection - edgeStart, cutNormal)) > tolerance.distanceEpsilon)
                    {
                        return false;
                    }
                    const TopologyEventId intersectionEvent = events.InternEdgeEdge(
                        polygon.vertexEvents[index],
                        polygon.vertexEvents[next],
                        edgeStartEvent,
                        edgeEndEvent,
                        intersection,
                        current,
                        following,
                        edgeStart,
                        edgeEnd,
                        tolerance);
                    if (intersectionEvent == 0U)
                    {
                        return false;
                    }
                    frontVertices.push_back(intersection);
                    backVertices.push_back(intersection);
                    frontEvents.push_back(intersectionEvent);
                    backEvents.push_back(intersectionEvent);
                }
            }
            Polygon3d front;
            Polygon3d back;
            front.planeEvent = polygon.planeEvent;
            back.planeEvent = polygon.planeEvent;
            bool hasFrontArea = false;
            bool hasBackArea = false;
            if (!MakeArrangementFragment(frontVertices, frontEvents, polygon.plane, tolerance, front, hasFrontArea) ||
                !MakeArrangementFragment(backVertices, backEvents, polygon.plane, tolerance, back, hasBackArea) ||
                !hasFrontArea || !hasBackArea)
            {
                // A positive-area fragment must not disappear during arrangement splitting.
                return false;
            }
            fragments.push_back(std::move(front));
            fragments.push_back(std::move(back));
            return true;
        }

        [[nodiscard]] bool SplitByCoplanarArrangementEdges(std::vector<Polygon3d>& subjects,
                                                            const std::vector<Polygon3d>& cutters,
                                                            const SCGeometryTolerance3d& tolerance,
                                                            TopologyEventRegistry& events)
        {
            std::vector<Polygon3d> arranged;
            for (const Polygon3d& subject : subjects)
            {
                std::vector<Polygon3d> fragments{subject};
                for (const Polygon3d& cutter : cutters)
                {
                    if (!AreCoplanarPlanes(subject.plane, cutter.plane, tolerance))
                    {
                        continue;
                    }
                    for (std::size_t edgeIndex = 0; edgeIndex < cutter.vertices.size(); ++edgeIndex)
                    {
                        const SCPoint3d& edgeStart = cutter.vertices[edgeIndex];
                        const SCPoint3d& edgeEnd = cutter.vertices[(edgeIndex + 1U) % cutter.vertices.size()];
                        std::vector<Polygon3d> nextFragments;
                        for (const Polygon3d& fragment : fragments)
                        {
                            bool split = false;
                            if (!SplitPolygonByCoplanarEdge(fragment,
                                                            edgeStart,
                                                            cutter.vertexEvents[edgeIndex],
                                                            edgeEnd,
                                                            cutter.vertexEvents[(edgeIndex + 1U) % cutter.vertices.size()],
                                                            tolerance,
                                                            events,
                                                            nextFragments,
                                                            split))
                            {
                                return false;
                            }
                        }
                        fragments = std::move(nextFragments);
                    }
                }
                arranged.insert(arranged.end(),
                                std::make_move_iterator(fragments.begin()),
                                std::make_move_iterator(fragments.end()));
            }
            subjects = std::move(arranged);
            return true;
        }

        [[nodiscard]] bool BuildCoplanarArrangement(std::vector<Polygon3d>& first,
                                                     std::vector<Polygon3d>& second,
                                                     const SCGeometryTolerance3d& tolerance,
                                                     TopologyEventRegistry& events)
        {
            const std::vector<Polygon3d> originalFirst = first;
            const std::vector<Polygon3d> originalSecond = second;
            return SplitByCoplanarArrangementEdges(first, originalSecond, tolerance, events) &&
                   SplitByCoplanarArrangementEdges(second, originalFirst, tolerance, events);
        }

        enum class PlaneSide : unsigned char
        {
            Coplanar,
            Front,
            Back,
            Spanning
        };

        class BspNode
        {
        public:
            explicit BspNode(const SCGeometryTolerance3d& tolerance,
                             TopologyEventRegistry& events,
                             std::size_t maxDepth = 32)
                : tolerance_(tolerance), events_(events), maxDepth_(maxDepth)
            {
            }

            BspNode(const BspNode& other)
                : tolerance_(other.tolerance_),
                  events_(other.events_),
                  maxDepth_(other.maxDepth_),
                  planeEvent_(other.planeEvent_),
                  plane_(other.plane_),
                  polygons_(other.polygons_),
                  valid_(other.valid_),
                  diagnostic_(other.diagnostic_)
            {
                if (other.front_)
                {
                    front_ = std::make_unique<BspNode>(*other.front_);
                }
                if (other.back_)
                {
                    back_ = std::make_unique<BspNode>(*other.back_);
                }
            }

            void Invert()
            {
                for (Polygon3d& polygon : polygons_)
                {
                    std::reverse(polygon.vertices.begin(), polygon.vertices.end());
                    std::reverse(polygon.vertexEvents.begin(), polygon.vertexEvents.end());
                    polygon.plane.normal = -polygon.plane.normal;
                    polygon.plane.origin = polygon.vertices.front();
                }
                plane_.normal = -plane_.normal;
                if (front_)
                {
                    front_->Invert();
                }
                if (back_)
                {
                    back_->Invert();
                }
                front_.swap(back_);
            }

            [[nodiscard]] std::vector<Polygon3d> AllPolygons() const
            {
                std::vector<Polygon3d> result = polygons_;
                if (front_)
                {
                    std::vector<Polygon3d> frontPolygons = front_->AllPolygons();
                    result.insert(result.end(), frontPolygons.begin(), frontPolygons.end());
                }
                if (back_)
                {
                    std::vector<Polygon3d> backPolygons = back_->AllPolygons();
                    result.insert(result.end(), backPolygons.begin(), backPolygons.end());
                }
                return result;
            }

            [[nodiscard]] std::vector<Polygon3d> ClipPolygons(const std::vector<Polygon3d>& polygons,
                                                               std::size_t depth = 0)
            {
                if (!valid_ || depth > maxDepth_)
                {
                    MarkInvalid("BSP clipping recursion limit exceeded");
                    return {};
                }
                if (!hasPlane_)
                {
                    return polygons;
                }

                std::vector<Polygon3d> frontPolygons;
                std::vector<Polygon3d> backPolygons;
                for (const Polygon3d& polygon : polygons)
                {
                    Split(polygon, frontPolygons, backPolygons, depth + 1);
                    if (!valid_)
                    {
                        return {};
                    }
                }
                if (front_)
                {
                    frontPolygons = front_->ClipPolygons(frontPolygons, depth + 1);
                }
                if (back_)
                {
                    backPolygons = back_->ClipPolygons(backPolygons, depth + 1);
                }
                else
                {
                    backPolygons.clear();
                }
                frontPolygons.insert(frontPolygons.end(), backPolygons.begin(), backPolygons.end());
                return frontPolygons;
            }

            void ClipTo(BspNode& other)
            {
                polygons_ = other.ClipPolygons(polygons_);
                if (front_)
                {
                    front_->ClipTo(other);
                    if (!front_->valid_)
                    {
                        MarkInvalid(front_->diagnostic_.c_str());
                    }
                }
                if (back_)
                {
                    back_->ClipTo(other);
                    if (!back_->valid_)
                    {
                        MarkInvalid(back_->diagnostic_.c_str());
                    }
                }
                if (!other.valid_)
                {
                    MarkInvalid(other.diagnostic_.c_str());
                }
            }

            void Build(const std::vector<Polygon3d>& polygons, std::size_t depth = 0)
            {
                if (depth == 0 && !hasPlane_)
                {
                    const std::size_t maximum = std::numeric_limits<std::size_t>::max();
                    const std::size_t sizeBasedLimit =
                        polygons.size() > (maximum - 16U) / 2U
                            ? maximum
                            : std::max<std::size_t>(32U, polygons.size() * 2U + 16U);
                    // Keep recursive BSP traversal bounded even for adversarial polygon orderings.
                    maxDepth_ = std::min<std::size_t>(sizeBasedLimit, 256U);
                }
                if (!valid_ || depth > maxDepth_)
                {
                    MarkInvalid("BSP construction recursion limit exceeded");
                    return;
                }
                if (polygons.empty())
                {
                    return;
                }
                if (!hasPlane_)
                {
                    plane_ = polygons.front().plane;
                    planeEvent_ = polygons.front().planeEvent;
                    hasPlane_ = true;
                }

                std::vector<Polygon3d> frontPolygons;
                std::vector<Polygon3d> backPolygons;
                for (const Polygon3d& polygon : polygons)
                {
                    std::vector<Polygon3d> coplanarFront;
                    std::vector<Polygon3d> coplanarBack;
                    Split(polygon, frontPolygons, backPolygons, depth + 1, &coplanarFront, &coplanarBack);
                    polygons_.insert(polygons_.end(), coplanarFront.begin(), coplanarFront.end());
                    polygons_.insert(polygons_.end(), coplanarBack.begin(), coplanarBack.end());
                    if (!valid_)
                    {
                        return;
                    }
                }
                if (!frontPolygons.empty())
                {
                    if (!front_)
                    {
                        front_ = std::make_unique<BspNode>(tolerance_, events_, maxDepth_);
                    }
                    front_->Build(frontPolygons, depth + 1);
                    if (!front_->valid_)
                    {
                        MarkInvalid(front_->diagnostic_.c_str());
                    }
                }
                if (!backPolygons.empty())
                {
                    if (!back_)
                    {
                        back_ = std::make_unique<BspNode>(tolerance_, events_, maxDepth_);
                    }
                    back_->Build(backPolygons, depth + 1);
                    if (!back_->valid_)
                    {
                        MarkInvalid(back_->diagnostic_.c_str());
                    }
                }
            }

            [[nodiscard]] bool IsValid() const
            {
                return valid_;
            }

            [[nodiscard]] const std::string& Diagnostic() const
            {
                return diagnostic_;
            }

        private:
            void MarkInvalid(const char* message)
            {
                valid_ = false;
                if (diagnostic_.empty() && message != nullptr)
                {
                    diagnostic_ = message;
                }
            }

            void Split(const Polygon3d& polygon,
                       std::vector<Polygon3d>& frontPolygons,
                       std::vector<Polygon3d>& backPolygons,
                       std::size_t depth,
                       std::vector<Polygon3d>* coplanarFront = nullptr,
                       std::vector<Polygon3d>* coplanarBack = nullptr)
            {
                if (depth > maxDepth_ || polygon.vertices.size() < 3)
                {
                    MarkInvalid("invalid BSP polygon or recursion limit");
                    return;
                }
                const double epsilon = tolerance_.distanceEpsilon;
                std::vector<double> distances;
                distances.reserve(polygon.vertices.size());
                bool hasFront = false;
                bool hasBack = false;
                for (const SCPoint3d& vertex : polygon.vertices)
                {
                    const double distance = plane_.SignedDistanceTo(vertex, epsilon);
                    if (!std::isfinite(distance))
                    {
                        MarkInvalid("non-finite BSP plane distance");
                        return;
                    }
                    distances.push_back(distance);
                    hasFront = hasFront || distance > epsilon;
                    hasBack = hasBack || distance < -epsilon;
                }

                if (!hasFront && !hasBack)
                {
                    const double alignment = Dot(plane_.normal, polygon.plane.normal);
                    const SCVector3d normalCross = Cross(plane_.normal, polygon.plane.normal);
                    const double crossLength = std::hypot(normalCross.x, normalCross.y, normalCross.z);
                    const double angularDifference =
                        std::isfinite(alignment) && std::isfinite(crossLength)
                            ? std::atan2(crossLength, std::abs(alignment))
                            : std::numeric_limits<double>::infinity();
                    if (!std::isfinite(alignment) || angularDifference > tolerance_.angleEpsilon)
                    {
                        // Distance coincidence alone cannot turn a near-parallel pair into coplanar geometry.
                        const std::string diagnostic =
                            "distance-coincident planes exceed angular tolerance (angle=" +
                            std::to_string(angularDifference) + ", angleTolerance=" +
                            std::to_string(tolerance_.angleEpsilon) + ")";
                        MarkInvalid(diagnostic.c_str());
                        return;
                    }
                    std::vector<Polygon3d>* destination = alignment >= 0.0 ? coplanarFront : coplanarBack;
                    if (destination != nullptr)
                    {
                        destination->push_back(polygon);
                    }
                    else
                    {
                        (alignment >= 0.0 ? frontPolygons : backPolygons).push_back(polygon);
                    }
                    return;
                }
                if (!hasBack)
                {
                    frontPolygons.push_back(polygon);
                    return;
                }
                if (!hasFront)
                {
                    backPolygons.push_back(polygon);
                    return;
                }

                if (polygon.vertices.size() != polygon.vertexEvents.size() || planeEvent_ == 0)
                {
                    MarkInvalid("BSP polygon is missing topology event identity");
                    return;
                }
                std::vector<SCPoint3d> frontVertices;
                std::vector<SCPoint3d> backVertices;
                std::vector<TopologyEventId> frontEvents;
                std::vector<TopologyEventId> backEvents;
                for (std::size_t i = 0; i < polygon.vertices.size(); ++i)
                {
                    const std::size_t next = (i + 1) % polygon.vertices.size();
                    const SCPoint3d& current = polygon.vertices[i];
                    const SCPoint3d& following = polygon.vertices[next];
                    const double currentDistance = distances[i];
                    const double nextDistance = distances[next];
                    if (currentDistance >= -epsilon)
                    {
                        frontVertices.push_back(current);
                        frontEvents.push_back(polygon.vertexEvents[i]);
                    }
                    if (currentDistance <= epsilon)
                    {
                        backVertices.push_back(current);
                        backEvents.push_back(polygon.vertexEvents[i]);
                    }
                    if ((currentDistance > epsilon && nextDistance < -epsilon) ||
                        (currentDistance < -epsilon && nextDistance > epsilon))
                    {
                        const double denominator = currentDistance - nextDistance;
                        if (!std::isfinite(denominator) || std::abs(denominator) <= epsilon)
                        {
                            MarkInvalid("invalid BSP edge-plane denominator");
                            return;
                        }
                        const double parameter = currentDistance / denominator;
                        if (!(parameter > 0.0 && parameter < 1.0) || !std::isfinite(parameter))
                        {
                            MarkInvalid("BSP edge-plane parameter is out of range");
                            return;
                        }
                        const SCPoint3d intersection = current + (following - current) * parameter;
                        const double residual = std::abs(plane_.SignedDistanceTo(intersection, epsilon));
                        if (!intersection.IsValid() || !std::isfinite(residual) || residual > epsilon)
                        {
                            MarkInvalid("BSP intersection point failed plane residual check");
                            return;
                        }
                        const TopologyEventId intersectionEvent = events_.InternEdgePlane(
                            polygon.vertexEvents[i],
                            polygon.vertexEvents[next],
                            planeEvent_,
                            intersection,
                            current,
                            following,
                            tolerance_);
                        if (intersectionEvent == 0U)
                        {
                            MarkInvalid("BSP intersection has ambiguous source vertex identity");
                            return;
                        }
                        frontVertices.push_back(intersection);
                        backVertices.push_back(intersection);
                        frontEvents.push_back(intersectionEvent);
                        backEvents.push_back(intersectionEvent);
                    }
                }
                Polygon3d front;
                Polygon3d back;
                bool hasFrontFragment = false;
                bool hasBackFragment = false;
                front.planeEvent = polygon.planeEvent;
                back.planeEvent = polygon.planeEvent;
                if (!MakeFragment(frontVertices, frontEvents, polygon.plane, front, hasFrontFragment) ||
                    !MakeFragment(backVertices, backEvents, polygon.plane, back, hasBackFragment))
                {
                    MarkInvalid("BSP fragment construction failed");
                    return;
                }
                if (hasFrontFragment)
                {
                    frontPolygons.push_back(std::move(front));
                }
                if (hasBackFragment)
                {
                    backPolygons.push_back(std::move(back));
                }
            }

            [[nodiscard]] bool MakeFragment(const std::vector<SCPoint3d>& vertices,
                                            const std::vector<TopologyEventId>& vertexEvents,
                                            const SCPlane& sourcePlane,
                                            Polygon3d& fragment,
                                            bool& hasArea) const
            {
                if (vertices.size() != vertexEvents.size())
                {
                    return false;
                }
                std::vector<SCPoint3d> clean;
                std::vector<TopologyEventId> cleanEvents;
                clean.reserve(vertices.size());
                cleanEvents.reserve(vertexEvents.size());
                for (std::size_t index = 0; index < vertices.size(); ++index)
                {
                    if (std::find(cleanEvents.begin(), cleanEvents.end(), vertexEvents[index]) != cleanEvents.end())
                    {
                        continue;
                    }
                    if (std::any_of(clean.begin(), clean.end(), [&](const SCPoint3d& existing) {
                            return existing.AlmostEquals(vertices[index], tolerance_.distanceEpsilon);
                        }))
                    {
                        return false;
                    }
                    clean.push_back(vertices[index]);
                    cleanEvents.push_back(vertexEvents[index]);
                }
                if (clean.size() < 3)
                {
                    hasArea = false;
                    return true;
                }

                double largestCrossLength = 0.0;
                double scale = 0.0;
                for (std::size_t first = 1; first < clean.size(); ++first)
                {
                    const SCVector3d firstEdge = clean[first] - clean[0];
                    scale = std::max(scale, std::hypot(firstEdge.x, firstEdge.y, firstEdge.z));
                    for (std::size_t second = first + 1; second < clean.size(); ++second)
                    {
                        const SCVector3d secondEdge = clean[second] - clean[0];
                        const SCVector3d cross = Cross(firstEdge, secondEdge);
                        const double crossLength = std::hypot(cross.x, cross.y, cross.z);
                        if (!std::isfinite(crossLength))
                        {
                            return false;
                        }
                        largestCrossLength = std::max(largestCrossLength, crossLength);
                    }
                }
                const double areaThreshold = tolerance_.distanceEpsilon * scale;
                if (!std::isfinite(scale) || !std::isfinite(areaThreshold))
                {
                    return false;
                }
                if (largestCrossLength <= areaThreshold)
                {
                    hasArea = false;
                    return true;
                }
                if (!MakePlane(clean, tolerance_, fragment.plane))
                {
                    return false;
                }
                if (Dot(fragment.plane.normal, sourcePlane.normal) < 0.0)
                {
                    std::reverse(clean.begin(), clean.end());
                    std::reverse(cleanEvents.begin(), cleanEvents.end());
                    fragment.plane.normal = -fragment.plane.normal;
                }
                fragment.vertices = std::move(clean);
                fragment.vertexEvents = std::move(cleanEvents);
                hasArea = true;
                return true;
            }

            SCGeometryTolerance3d tolerance_{};
            TopologyEventRegistry& events_;
            std::size_t maxDepth_{32};
            TopologyEventId planeEvent_{0};
            SCPlane plane_{};
            std::vector<Polygon3d> polygons_{};
            std::unique_ptr<BspNode> front_{};
            std::unique_ptr<BspNode> back_{};
            bool hasPlane_{false};
            bool valid_{true};
            std::string diagnostic_{};
        };

        struct PolygonEdgeRef
        {
            std::size_t polygonIndex{0};
            SCPoint3d start{};
            SCPoint3d end{};
            TopologyEventId startEvent{0};
            TopologyEventId endEvent{0};
            TopologyEventId planeEvent{0};
            SCPlane supportPlane{};
        };

        [[nodiscard]] bool MergeShellBodies(const std::vector<SCBrepBody>& sourceBodies,
                                               const std::vector<std::size_t>& shellIndices,
                                               const SCGeometryTolerance3d& tolerance,
                                               SCBrepBody& merged)
        {
            std::vector<SCBrepVertex> vertices;
            std::vector<SCBrepEdge> edges;
            std::vector<SCBrepShell> shells;
            shells.reserve(shellIndices.size());
            for (const std::size_t shellIndex : shellIndices)
            {
                if (shellIndex >= sourceBodies.size() || sourceBodies[shellIndex].ShellCount() != 1)
                {
                    return false;
                }
                const SCBrepBody& source = sourceBodies[shellIndex];
                const std::size_t vertexOffset = vertices.size();
                const std::size_t edgeOffset = edges.size();
                vertices.insert(vertices.end(), source.Vertices().begin(), source.Vertices().end());
                for (const SCBrepEdge& edge : source.Edges())
                {
                    if (edge.StartVertexIndex() >= source.VertexCount() || edge.EndVertexIndex() >= source.VertexCount())
                    {
                        return false;
                    }
                    const SCPoint3d start = source.VertexAtRef(edge.StartVertexIndex()).Point();
                    const SCPoint3d end = source.VertexAtRef(edge.EndVertexIndex()).Point();
                    const SCVector3d direction = end - start;
                    const auto curve = std::make_shared<SCLineCurve3d>(
                        SCLineCurve3d::FromLine(SCLine3d::FromOriginAndDirection(start, direction), SCIntervald{0.0, 1.0}));
                    edges.emplace_back(curve, edge.StartVertexIndex() + vertexOffset, edge.EndVertexIndex() + vertexOffset);
                }

                const auto remapLoop = [edgeOffset](const SCBrepLoop& sourceLoop) {
                    std::vector<SCBrepCoedge> coedges;
                    coedges.reserve(sourceLoop.CoedgeCount());
                    for (const SCBrepCoedge& coedge : sourceLoop.Coedges())
                    {
                        coedges.emplace_back(coedge.EdgeIndex() + edgeOffset, coedge.Reversed());
                    }
                    return SCBrepLoop(std::move(coedges));
                };

                std::vector<SCBrepFace> faces;
                const SCBrepShell& sourceShell = source.ShellAtRef(0);
                faces.reserve(sourceShell.FaceCount());
                for (const SCBrepFace& face : sourceShell.Faces())
                {
                    const auto* planeSurface = dynamic_cast<const SCPlaneSurface*>(face.SupportSurface());
                    if (planeSurface == nullptr)
                    {
                        return false;
                    }
                    auto support = std::make_shared<SCPlaneSurface>(
                        SCPlaneSurface::FromPlane(planeSurface->SupportPlane(), planeSurface->URange(),
                                                  planeSurface->VRange(), tolerance.distanceEpsilon));
                    std::vector<SCBrepLoop> holes;
                    holes.reserve(face.HoleCount());
                    for (const SCBrepLoop& hole : face.HoleLoops())
                    {
                        holes.push_back(remapLoop(hole));
                    }
                    faces.emplace_back(std::move(support), remapLoop(face.OuterLoopRef()), std::move(holes));
                }
                shells.emplace_back(std::move(faces), sourceShell.IsClosed());
            }

            SCBrepBody candidate(std::move(vertices), std::move(edges), std::move(shells));
            if (!candidate.IsValid(tolerance))
            {
                return false;
            }
            merged = std::move(candidate);
            return true;
        }

        struct ShellCandidate
        {
            SCBrepBody body{};
            double signedVolume{0.0};
            SCPoint3d samplePoint{};
        };

        [[nodiscard]] bool ReconstructBodies(const std::vector<Polygon3d>& polygons,
                                             const SCGeometryTolerance3d& tolerance,
                                             TopologyEventRegistry& events,
                                             std::vector<SCBrepBody>& bodies,
                                             std::string& diagnostic)
        {
            struct SourceVertex
            {
                SCPoint3d point{};
                TopologyEventId event{0};
            };
            std::vector<SourceVertex> sourceVertices;
            for (const Polygon3d& polygon : polygons)
            {
                if (polygon.vertices.size() != polygon.vertexEvents.size())
                {
                    diagnostic = "output polygon lost topology event identities";
                    return false;
                }
                for (std::size_t index = 0; index < polygon.vertices.size(); ++index)
                {
                    sourceVertices.push_back({polygon.vertices[index], polygon.vertexEvents[index]});
                }
            }
            std::vector<Polygon3d> conformed = polygons;
            for (Polygon3d& polygon : conformed)
            {
                std::vector<SCPoint3d> splitVertices;
                std::vector<TopologyEventId> splitEvents;
                for (std::size_t edgeIndex = 0; edgeIndex < polygon.vertices.size(); ++edgeIndex)
                {
                    const SCPoint3d& start = polygon.vertices[edgeIndex];
                    const SCPoint3d& end = polygon.vertices[(edgeIndex + 1) % polygon.vertices.size()];
                    const SCVector3d edge = end - start;
                    const double edgeLength = std::hypot(edge.x, edge.y, edge.z);
                    const double edgeLengthSquared = Dot(edge, edge);
                    if (!std::isfinite(edgeLength) || !std::isfinite(edgeLengthSquared) ||
                        edgeLength <= tolerance.distanceEpsilon || edgeLengthSquared <= 0.0)
                    {
                        diagnostic = "degenerate edge before topology event conformance";
                        return false;
                    }
                    std::vector<std::tuple<double, SCPoint3d, TopologyEventId>> interiorVertices;
                    const double parameterMargin = tolerance.distanceEpsilon / edgeLength;
                    for (const SourceVertex& candidate : sourceVertices)
                    {
                        const double parameter = Dot(candidate.point - start, edge) / edgeLengthSquared;
                        if (!std::isfinite(parameter) || parameter <= parameterMargin ||
                            parameter >= 1.0 - parameterMargin)
                        {
                            continue;
                        }
                        const SCPoint3d projection = start + edge * parameter;
                        if (projection.AlmostEquals(candidate.point, tolerance.distanceEpsilon))
                        {
                            interiorVertices.emplace_back(parameter, candidate.point, candidate.event);
                        }
                    }
                    std::sort(interiorVertices.begin(), interiorVertices.end(), [](const auto& first,
                                                                                   const auto& second) {
                        if (std::get<0>(first) != std::get<0>(second))
                        {
                            return std::get<0>(first) < std::get<0>(second);
                        }
                        return std::get<2>(first) < std::get<2>(second);
                    });
                    if (edgeIndex == 0)
                    {
                        splitVertices.push_back(start);
                        splitEvents.push_back(polygon.vertexEvents[edgeIndex]);
                    }
                    for (const auto& [parameter, candidate, event] : interiorVertices)
                    {
                        (void)parameter;
                        if (splitVertices.back().AlmostEquals(candidate, tolerance.distanceEpsilon))
                        {
                            if (splitEvents.back() != event)
                            {
                                diagnostic = "coincident T-junction vertices have different event identities";
                                return false;
                            }
                            continue;
                        }
                        splitVertices.push_back(candidate);
                        splitEvents.push_back(event);
                    }
                    if (edgeIndex + 1 < polygon.vertices.size())
                    {
                        splitVertices.push_back(end);
                        splitEvents.push_back(polygon.vertexEvents[(edgeIndex + 1) % polygon.vertices.size()]);
                    }
                }
                polygon.vertices = std::move(splitVertices);
                polygon.vertexEvents = std::move(splitEvents);
            }

            std::vector<PolygonEdgeRef> edges;
            for (std::size_t polygonIndex = 0; polygonIndex < conformed.size(); ++polygonIndex)
            {
                const Polygon3d& polygon = conformed[polygonIndex];
                if (polygon.vertices.size() < 3 || polygon.vertices.size() != polygon.vertexEvents.size() ||
                    !polygon.plane.IsValid(tolerance.distanceEpsilon))
                {
                    diagnostic = "invalid output polygon";
                    return false;
                }
                for (std::size_t index = 0; index < polygon.vertices.size(); ++index)
                {
                    const std::size_t next = (index + 1U) % polygon.vertices.size();
                    const SCPoint3d& start = polygon.vertices[index];
                    const SCPoint3d& end = polygon.vertices[next];
                    if (start.AlmostEquals(end, tolerance.distanceEpsilon))
                    {
                        diagnostic = "degenerate output edge";
                        return false;
                    }
                    edges.push_back({polygonIndex,
                                     start,
                                     end,
                                     polygon.vertexEvents[index],
                                     polygon.vertexEvents[next],
                                     polygon.planeEvent,
                                     polygon.plane});
                }
            }

            const auto pointsMatchAtRoundoff = [](const SCPoint3d& first, const SCPoint3d& second) {
                const double scale = std::max({1.0, std::abs(first.x), std::abs(first.y), std::abs(first.z),
                                               std::abs(second.x), std::abs(second.y), std::abs(second.z)});
                const double bound = 128.0 * std::numeric_limits<double>::epsilon() * scale;
                return std::abs(first.x - second.x) <= bound && std::abs(first.y - second.y) <= bound &&
                       std::abs(first.z - second.z) <= bound;
            };
            const auto supportsShareBoundaryLine = [&](const PolygonEdgeRef& first, const PolygonEdgeRef& second) {
                if (AreCoplanarPlanes(first.supportPlane, second.supportPlane, tolerance))
                {
                    return true;
                }
                return std::abs(first.supportPlane.SignedDistanceTo(second.start, tolerance.distanceEpsilon)) <=
                           tolerance.distanceEpsilon &&
                       std::abs(first.supportPlane.SignedDistanceTo(second.end, tolerance.distanceEpsilon)) <=
                           tolerance.distanceEpsilon &&
                       std::abs(second.supportPlane.SignedDistanceTo(first.start, tolerance.distanceEpsilon)) <=
                           tolerance.distanceEpsilon &&
                       std::abs(second.supportPlane.SignedDistanceTo(first.end, tolerance.distanceEpsilon)) <=
                           tolerance.distanceEpsilon;
            };

            // Establish endpoint-event equivalence from a unique, fully reversed support-constrained edge witness.
            // The later adjacency pass consumes only canonical event IDs.
            std::vector<unsigned char> witnessMatched(edges.size(), 0U);
            for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex)
            {
                if (witnessMatched[edgeIndex] != 0U)
                {
                    continue;
                }
                const PolygonEdgeRef& edge = edges[edgeIndex];
                std::size_t counterpart = edges.size();
                for (std::size_t candidateIndex = edgeIndex + 1U; candidateIndex < edges.size(); ++candidateIndex)
                {
                    if (witnessMatched[candidateIndex] != 0U)
                    {
                        continue;
                    }
                    const PolygonEdgeRef& candidate = edges[candidateIndex];
                    if (pointsMatchAtRoundoff(edge.start, candidate.end) &&
                        pointsMatchAtRoundoff(edge.end, candidate.start) && supportsShareBoundaryLine(edge, candidate))
                    {
                        if (counterpart != edges.size())
                        {
                            diagnostic = "shared support edge witness is ambiguous";
                            return false;
                        }
                        counterpart = candidateIndex;
                    }
                }
                if (counterpart == edges.size())
                {
                    continue;
                }
                if (!events.MergeVertexEvents(edge.startEvent, edges[counterpart].endEvent, edge.start,
                                              edges[counterpart].end) ||
                    !events.MergeVertexEvents(edge.endEvent, edges[counterpart].startEvent, edge.end,
                                              edges[counterpart].start))
                {
                    diagnostic = "transitive topology event merge exceeded the machine-roundoff coordinate bound";
                    return false;
                }
                witnessMatched[edgeIndex] = 1U;
                witnessMatched[counterpart] = 1U;
            }

            for (Polygon3d& polygon : conformed)
            {
                for (TopologyEventId& event : polygon.vertexEvents)
                {
                    event = events.CanonicalVertexEvent(event);
                }
            }
            for (PolygonEdgeRef& edge : edges)
            {
                const Polygon3d& polygon = conformed[edge.polygonIndex];
                const auto vertex = std::find_if(polygon.vertices.begin(), polygon.vertices.end(), [&](const SCPoint3d& p) {
                    return pointsMatchAtRoundoff(p, edge.start);
                });
                if (vertex == polygon.vertices.end())
                {
                    diagnostic = "canonicalized output edge lost its start vertex";
                    return false;
                }
                const std::size_t vertexIndex = static_cast<std::size_t>(vertex - polygon.vertices.begin());
                edge.startEvent = polygon.vertexEvents[vertexIndex];
                edge.endEvent = polygon.vertexEvents[(vertexIndex + 1U) % polygon.vertices.size()];
            }

            std::vector<std::vector<std::size_t>> adjacency(polygons.size());
            struct SharedBoundaryEdgeEvent
            {
                TopologyEventId event{0};
                std::size_t firstEdge{0};
                std::size_t secondEdge{0};
            };
            std::vector<SharedBoundaryEdgeEvent> sharedBoundaryEvents;
            std::vector<unsigned char> matched(edges.size(), 0U);
            for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex)
            {
                if (matched[edgeIndex] != 0U)
                {
                    continue;
                }
                std::size_t counterpart = edges.size();
                const PolygonEdgeRef& edge = edges[edgeIndex];
                for (std::size_t candidateIndex = edgeIndex + 1U; candidateIndex < edges.size(); ++candidateIndex)
                {
                    if (matched[candidateIndex] != 0U)
                    {
                        continue;
                    }
                    const PolygonEdgeRef& candidate = edges[candidateIndex];
                    const bool eventIdentityMatch = edge.startEvent == candidate.endEvent &&
                                                    edge.endEvent == candidate.startEvent;
                    const bool geometricallyReversed =
                        edge.start.AlmostEquals(candidate.end, tolerance.distanceEpsilon) &&
                        edge.end.AlmostEquals(candidate.start, tolerance.distanceEpsilon);
                    if (eventIdentityMatch)
                    {
                        if (!geometricallyReversed)
                        {
                            diagnostic = "canonical shared boundary event endpoints disagree with the reversed edge geometry";
                            return false;
                        }
                        if (counterpart != edges.size())
                        {
                            diagnostic = "canonical shared boundary event matches multiple reversed edges";
                            return false;
                        }
                        counterpart = candidateIndex;
                    }
                }
                if (counterpart == edges.size())
                {
                    diagnostic = "unmatched output boundary topology event edge after canonicalization";
                    return false;
                }
                const PolygonEdgeRef& matchedEdge = edges[edgeIndex];
                const PolygonEdgeRef& matchedCounterpart = edges[counterpart];
                const TopologyEventId sharedEvent = events.InternSharedBoundaryEdge(
                    matchedEdge.planeEvent,
                    matchedCounterpart.planeEvent,
                    matchedEdge.startEvent,
                    matchedEdge.endEvent,
                    matchedCounterpart.startEvent,
                    matchedCounterpart.endEvent);
                if (sharedEvent == 0U)
                {
                    diagnostic = "shared boundary event could not be canonicalized";
                    return false;
                }
                matched[edgeIndex] = 1U;
                matched[counterpart] = 1U;
                sharedBoundaryEvents.push_back({sharedEvent, edgeIndex, counterpart});
            }
            for (const SharedBoundaryEdgeEvent& sharedEvent : sharedBoundaryEvents)
            {
                const std::size_t firstPolygon = edges[sharedEvent.firstEdge].polygonIndex;
                const std::size_t secondPolygon = edges[sharedEvent.secondEdge].polygonIndex;
                if (sharedEvent.event == 0U || firstPolygon == secondPolygon)
                {
                    diagnostic = "invalid canonical shared boundary edge event";
                    return false;
                }
                adjacency[firstPolygon].push_back(secondPolygon);
                adjacency[secondPolygon].push_back(firstPolygon);
            }

            std::vector<unsigned char> visited(conformed.size(), 0U);
            std::vector<ShellCandidate> shellCandidates;
            for (std::size_t seed = 0; seed < conformed.size(); ++seed)
            {
                if (visited[seed] != 0U)
                {
                    continue;
                }
                std::vector<std::size_t> component{seed};
                visited[seed] = 1U;
                for (std::size_t cursor = 0; cursor < component.size(); ++cursor)
                {
                    for (const std::size_t neighbor : adjacency[component[cursor]])
                    {
                        if (visited[neighbor] == 0U)
                        {
                            visited[neighbor] = 1U;
                            component.push_back(neighbor);
                        }
                    }
                }

                std::vector<Polygon3d> componentPolygons;
                componentPolygons.reserve(component.size());
                for (const std::size_t polygonIndex : component)
                {
                    componentPolygons.push_back(conformed[polygonIndex]);
                }

                struct PlanarGroup
                {
                    TopologyEventId planeEvent{0};
                    SCPlane plane{};
                    std::vector<std::size_t> polygons{};
                };
                std::vector<PlanarGroup> planarGroups;
                std::vector<std::size_t> groupForPolygon(conformed.size(), conformed.size());
                for (const std::size_t polygonIndex : component)
                {
                    const Polygon3d& polygon = conformed[polygonIndex];
                    const SCVector3d polygonNormal = polygon.plane.UnitNormal(tolerance.distanceEpsilon);
                    std::size_t groupIndex = planarGroups.size();
                    for (std::size_t candidate = 0; candidate < planarGroups.size(); ++candidate)
                    {
                        const SCVector3d groupNormal = planarGroups[candidate].plane.UnitNormal(tolerance.distanceEpsilon);
                        if (planarGroups[candidate].planeEvent == polygon.planeEvent &&
                            Dot(groupNormal, polygonNormal) > 0.0)
                        {
                            groupIndex = candidate;
                            break;
                        }
                    }
                    if (groupIndex == planarGroups.size())
                    {
                        planarGroups.push_back({polygon.planeEvent, polygon.plane, {}});
                    }
                    planarGroups[groupIndex].polygons.push_back(polygonIndex);
                    groupForPolygon[polygonIndex] = groupIndex;
                }

                std::vector<std::size_t> edgeCounterpart(edges.size(), edges.size());
                for (const SharedBoundaryEdgeEvent& sharedEvent : sharedBoundaryEvents)
                {
                    edgeCounterpart[sharedEvent.firstEdge] = sharedEvent.secondEdge;
                    edgeCounterpart[sharedEvent.secondEdge] = sharedEvent.firstEdge;
                }

                struct BoundaryCycle
                {
                    std::vector<SCPoint3d> points{};
                    double signedArea{0.0};
                };
                std::vector<PolyhedronFace3d> faces;
                for (std::size_t groupIndex = 0; groupIndex < planarGroups.size(); ++groupIndex)
                {
                    const PlanarGroup& group = planarGroups[groupIndex];
                    std::vector<std::size_t> boundaryEdges;
                    for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex)
                    {
                        const PolygonEdgeRef& edge = edges[edgeIndex];
                        if (groupForPolygon[edge.polygonIndex] != groupIndex)
                        {
                            continue;
                        }
                        const std::size_t counterpart = edgeCounterpart[edgeIndex];
                        if (counterpart == edges.size() ||
                            groupForPolygon[edges[counterpart].polygonIndex] != groupIndex)
                        {
                            boundaryEdges.push_back(edgeIndex);
                        }
                    }
                    if (boundaryEdges.empty())
                    {
                        diagnostic = "coplanar output region has no boundary edges";
                        return false;
                    }

                    std::vector<unsigned char> cycleEdgeUsed(edges.size(), 0U);
                    std::vector<BoundaryCycle> cycles;
                    for (const std::size_t seedEdge : boundaryEdges)
                    {
                        if (cycleEdgeUsed[seedEdge] != 0U)
                        {
                            continue;
                        }
                        BoundaryCycle cycle;
                        const TopologyEventId startEvent = edges[seedEdge].startEvent;
                        std::size_t currentEdge = seedEdge;
                        for (std::size_t step = 0; step <= boundaryEdges.size(); ++step)
                        {
                            if (cycleEdgeUsed[currentEdge] != 0U)
                            {
                                diagnostic = "coplanar boundary cycle reuses an edge before closing";
                                return false;
                            }
                            cycleEdgeUsed[currentEdge] = 1U;
                            cycle.points.push_back(edges[currentEdge].start);
                            const TopologyEventId endEvent = edges[currentEdge].endEvent;
                            if (endEvent == startEvent)
                            {
                                break;
                            }
                            std::size_t nextEdge = edges.size();
                            for (const std::size_t candidate : boundaryEdges)
                            {
                                if (cycleEdgeUsed[candidate] == 0U && edges[candidate].startEvent == endEvent)
                                {
                                    if (nextEdge != edges.size())
                                    {
                                        diagnostic = "coplanar region boundary branches at a vertex";
                                        return false;
                                    }
                                    nextEdge = candidate;
                                }
                            }
                            if (nextEdge == edges.size())
                            {
                                diagnostic = "coplanar region boundary is open";
                                return false;
                            }
                            currentEdge = nextEdge;
                        }
                        if (cycle.points.size() < 3 || edges[currentEdge].endEvent != startEvent)
                        {
                            diagnostic = "coplanar region boundary cycle did not close";
                            return false;
                        }
                        SCVector3d areaVector{};
                        const SCPoint3d origin = cycle.points.front();
                        for (std::size_t index = 0; index < cycle.points.size(); ++index)
                        {
                            areaVector = areaVector + Cross(cycle.points[index] - origin,
                                                            cycle.points[(index + 1U) % cycle.points.size()] - origin);
                        }
                        cycle.signedArea = 0.5 * Dot(areaVector, group.plane.UnitNormal(tolerance.distanceEpsilon));
                        if (!std::isfinite(cycle.signedArea) ||
                            std::abs(cycle.signedArea) <= tolerance.distanceEpsilon * tolerance.distanceEpsilon)
                        {
                            diagnostic = "coplanar region contains a degenerate boundary cycle";
                            return false;
                        }
                        cycles.push_back(std::move(cycle));
                    }

                    const bool containsHole = std::any_of(cycles.begin(), cycles.end(), [](const BoundaryCycle& cycle) {
                        return cycle.signedArea < 0.0;
                    });
                    if (!containsHole)
                    {
                        for (const std::size_t polygonIndex : group.polygons)
                        {
                            const Polygon3d& polygon = conformed[polygonIndex];
                            faces.emplace_back(polygon.plane, PolyhedronLoop3d(polygon.vertices));
                        }
                        continue;
                    }

                    const auto project = [&](const SCPoint3d& point, const SCVector3d& u, const SCVector3d& v) {
                        const SCVector3d delta = point - group.plane.origin;
                        return std::array<double, 2>{Dot(delta, u), Dot(delta, v)};
                    };
                    const SCVector3d normal = group.plane.UnitNormal(tolerance.distanceEpsilon);
                    const SCVector3d axis = std::abs(normal.x) <= std::abs(normal.y) && std::abs(normal.x) <= std::abs(normal.z)
                                                ? SCVector3d{1.0, 0.0, 0.0}
                                                : (std::abs(normal.y) <= std::abs(normal.z) ? SCVector3d{0.0, 1.0, 0.0}
                                                                                           : SCVector3d{0.0, 0.0, 1.0});
                    const SCVector3d u = Cross(normal, axis).Normalized(tolerance.distanceEpsilon);
                    const SCVector3d v = Cross(normal, u).Normalized(tolerance.distanceEpsilon);
                    const auto containsPoint = [&](const BoundaryCycle& cycle, const SCPoint3d& point) {
                        const auto query = project(point, u, v);
                        bool inside = false;
                        for (std::size_t index = 0, previous = cycle.points.size() - 1U;
                             index < cycle.points.size(); previous = index++)
                        {
                            const auto a = project(cycle.points[index], u, v);
                            const auto b = project(cycle.points[previous], u, v);
                            if ((a[1] > query[1]) != (b[1] > query[1]) &&
                                query[0] < (b[0] - a[0]) * (query[1] - a[1]) / (b[1] - a[1]) + a[0])
                            {
                                inside = !inside;
                            }
                        }
                        return inside;
                    };

                    std::vector<std::size_t> outerCycles;
                    for (std::size_t cycleIndex = 0; cycleIndex < cycles.size(); ++cycleIndex)
                    {
                        if (cycles[cycleIndex].signedArea > 0.0)
                        {
                            outerCycles.push_back(cycleIndex);
                        }
                    }
                    if (outerCycles.empty())
                    {
                        diagnostic = "coplanar region has no positively oriented outer boundary";
                        return false;
                    }
                    std::vector<std::vector<PolyhedronLoop3d>> holesByOuter(outerCycles.size());
                    for (std::size_t cycleIndex = 0; cycleIndex < cycles.size(); ++cycleIndex)
                    {
                        if (cycles[cycleIndex].signedArea > 0.0)
                        {
                            continue;
                        }
                        std::size_t owner = outerCycles.size();
                        double smallestArea = std::numeric_limits<double>::infinity();
                        for (std::size_t outerIndex = 0; outerIndex < outerCycles.size(); ++outerIndex)
                        {
                            const BoundaryCycle& outer = cycles[outerCycles[outerIndex]];
                            const double area = std::abs(outer.signedArea);
                            if (area < smallestArea && containsPoint(outer, cycles[cycleIndex].points.front()))
                            {
                                owner = outerIndex;
                                smallestArea = area;
                            }
                        }
                        if (owner == outerCycles.size())
                        {
                            diagnostic = "coplanar inner boundary has no containing outer boundary";
                            return false;
                        }
                        holesByOuter[owner].emplace_back(cycles[cycleIndex].points);
                    }
                    for (std::size_t outerIndex = 0; outerIndex < outerCycles.size(); ++outerIndex)
                    {
                        const BoundaryCycle& outer = cycles[outerCycles[outerIndex]];
                        faces.emplace_back(group.plane, PolyhedronLoop3d(outer.points),
                                           std::move(holesByOuter[outerIndex]));
                    }
                }
                const double signedVolume = SignedVolume(componentPolygons);
                const PolyhedronBrepBodyConversion3d converted =
                    ConvertToBrepBody(PolyhedronBody(std::move(faces)), tolerance.distanceEpsilon);
                if (!std::isfinite(signedVolume) ||
                    std::abs(signedVolume) <= tolerance.distanceEpsilon * tolerance.distanceEpsilon *
                                                   tolerance.distanceEpsilon ||
                    !converted.success || !converted.body.IsValid(tolerance) || converted.body.ShellCount() != 1 ||
                    !converted.body.ShellAtRef(0).IsClosed())
                {
                    diagnostic = "component B-rep conversion or oriented volume check failed";
                    return false;
                }
                shellCandidates.push_back(
                    {converted.body, signedVolume, componentPolygons.front().vertices.front()});
            }

            std::vector<std::size_t> parent(shellCandidates.size(), shellCandidates.size());
            for (std::size_t child = 0; child < shellCandidates.size(); ++child)
            {
                double smallestContainerVolume = std::numeric_limits<double>::infinity();
                for (std::size_t container = 0; container < shellCandidates.size(); ++container)
                {
                    if (container == child)
                    {
                        continue;
                    }
                    const SCPointContainment3dWithStatus location =
                        LocatePointWithStatus(shellCandidates[child].samplePoint, shellCandidates[container].body,
                                              tolerance);
                    if (location.state != SCGeometryOperationState::HasResult || !location.payloadValid)
                    {
                        diagnostic = "shell nesting classification was not proven";
                        return false;
                    }
                    if (location.payload == SCPointContainment3d::OnBoundary)
                    {
                        diagnostic = "shell nesting sample lies on another shell boundary";
                        return false;
                    }
                    if (location.payload == SCPointContainment3d::Inside)
                    {
                        const double containerVolume = std::abs(shellCandidates[container].signedVolume);
                        const double childVolume = std::abs(shellCandidates[child].signedVolume);
                        if (!std::isfinite(containerVolume) || containerVolume <= childVolume ||
                            containerVolume >= smallestContainerVolume)
                        {
                            if (containerVolume <= childVolume)
                            {
                                diagnostic = "shell containment volume order is inconsistent";
                                return false;
                            }
                            continue;
                        }
                        parent[child] = container;
                        smallestContainerVolume = containerVolume;
                    }
                }
            }

            std::vector<std::size_t> depth(shellCandidates.size(), shellCandidates.size());
            for (std::size_t shellIndex = 0; shellIndex < shellCandidates.size(); ++shellIndex)
            {
                std::vector<unsigned char> path(shellCandidates.size(), 0U);
                std::size_t current = shellIndex;
                std::size_t currentDepth = 0;
                while (parent[current] != shellCandidates.size())
                {
                    if (path[current] != 0U)
                    {
                        diagnostic = "cyclic shell nesting relation";
                        return false;
                    }
                    path[current] = 1U;
                    current = parent[current];
                    ++currentDepth;
                }
                depth[shellIndex] = currentDepth;
                const bool expectedPositive = currentDepth % 2U == 0U;
                if ((shellCandidates[shellIndex].signedVolume > 0.0) != expectedPositive)
                {
                    diagnostic = "shell orientation does not alternate with nesting depth";
                    return false;
                }
            }

            std::vector<SCBrepBody> sourceShellBodies;
            sourceShellBodies.reserve(shellCandidates.size());
            for (const ShellCandidate& candidate : shellCandidates)
            {
                sourceShellBodies.push_back(candidate.body);
            }
            std::vector<unsigned char> assigned(shellCandidates.size(), 0U);
            std::vector<SCBrepBody> candidateBodies;
            for (std::size_t shellIndex = 0; shellIndex < shellCandidates.size(); ++shellIndex)
            {
                if (depth[shellIndex] % 2U != 0U)
                {
                    continue;
                }
                std::vector<std::size_t> groupedShells{shellIndex};
                assigned[shellIndex] = 1U;
                for (std::size_t child = 0; child < shellCandidates.size(); ++child)
                {
                    if (parent[child] == shellIndex && depth[child] == depth[shellIndex] + 1U)
                    {
                        groupedShells.push_back(child);
                        assigned[child] = 1U;
                    }
                }
                SCBrepBody groupedBody;
                if (!MergeShellBodies(sourceShellBodies, groupedShells, tolerance, groupedBody))
                {
                    diagnostic = "nested shells could not be grouped into one body";
                    return false;
                }
                candidateBodies.push_back(std::move(groupedBody));
            }
            if (std::any_of(assigned.begin(), assigned.end(), [](unsigned char value) { return value == 0U; }))
            {
                diagnostic = "one or more cavity shells have no containing material component";
                return false;
            }
            bodies = std::move(candidateBodies);
            return !bodies.empty();
        }

        [[nodiscard]] bool RunBsp(std::vector<Polygon3d> first,
                                  std::vector<Polygon3d> second,
                                  PlanarBodyCsgOperation3d operation,
                                  const SCGeometryTolerance3d& tolerance,
                                  TopologyEventRegistry& events,
                                  std::vector<Polygon3d>& output,
                                  std::string& diagnostic)
        {
            BspNode a(tolerance, events);
            BspNode b(tolerance, events);
            a.Build(first);
            b.Build(second);
            if (!a.IsValid() || !b.IsValid())
            {
                diagnostic = !a.IsValid() ? a.Diagnostic() : b.Diagnostic();
                return false;
            }

            if (operation == PlanarBodyCsgOperation3d::Union)
            {
                a.ClipTo(b);
                b.ClipTo(a);
                b.Invert();
                b.ClipTo(a);
                b.Invert();
                auto remaining = b.AllPolygons();
                a.Build(remaining);
                output = a.AllPolygons();
            }
            else if (operation == PlanarBodyCsgOperation3d::Difference)
            {
                a.Invert();
                a.ClipTo(b);
                b.ClipTo(a);
                b.Invert();
                b.ClipTo(a);
                b.Invert();
                auto remaining = b.AllPolygons();
                a.Build(remaining);
                a.Invert();
                output = a.AllPolygons();
            }
            else
            {
                a.Invert();
                b.ClipTo(a);
                b.Invert();
                a.ClipTo(b);
                b.ClipTo(a);
                auto remaining = b.AllPolygons();
                a.Build(remaining);
                a.Invert();
                output = a.AllPolygons();
            }
            if (!a.IsValid() || !b.IsValid())
            {
                diagnostic = !a.IsValid() ? a.Diagnostic() : b.Diagnostic();
                return false;
            }
            return true;
        }
    }

    PlanarBodyCsgResult3d RunPlanarBodyCsg3d(const SCBrepBody& first,
                                              const SCBrepBody& second,
                                              PlanarBodyCsgOperation3d operation,
                                              const SCGeometryTolerance3d& tolerance)
    {
        PlanarBodyCsgResult3d result;
        if (!tolerance.IsValid())
        {
            return result;
        }
        std::vector<Polygon3d> firstPolygons;
        std::vector<Polygon3d> secondPolygons;
        if (!MeshToPolygons(first, tolerance, 1U, firstPolygons) ||
            !MeshToPolygons(second, tolerance, 2U, secondPolygons))
        {
            result.diagnostic = "input triangulation failed";
            return result;
        }
        TopologyEventRegistry topologyEvents;
        AssignPlaneEvents(firstPolygons, topologyEvents, tolerance);
        AssignPlaneEvents(secondPolygons, topologyEvents, tolerance);
        topologyEvents.RegisterSourceVertices(firstPolygons);
        topologyEvents.RegisterSourceVertices(secondPolygons);
        const auto canonicalizeVertexEvents = [&](std::vector<Polygon3d>& polygons) {
            for (Polygon3d& polygon : polygons)
            {
                for (std::size_t index = 0; index < polygon.vertices.size(); ++index)
                {
                    const TopologyEventId event = topologyEvents.CanonicalEventAt(polygon.vertices[index], tolerance);
                    if (event != 0U)
                    {
                        polygon.vertexEvents[index] = event;
                    }
                }
            }
        };
        canonicalizeVertexEvents(firstPolygons);
        canonicalizeVertexEvents(secondPolygons);
        if (!BuildCoplanarArrangement(firstPolygons, secondPolygons, tolerance, topologyEvents))
        {
            result.diagnostic = "coplanar face arrangement could not prove a fragment";
            return result;
        }
        std::vector<Polygon3d> outputPolygons;
        if (!RunBsp(std::move(firstPolygons), std::move(secondPolygons), operation, tolerance, topologyEvents,
                    outputPolygons, result.diagnostic))
        {
            if (result.diagnostic.empty())
            {
                result.diagnostic = "BSP splitting failed";
            }
            return result;
        }
        CanonicalizePolygons(outputPolygons);
        if (outputPolygons.empty())
        {
            // Empty output from the splitter alone does not prove an empty regularized solid.
            result.diagnostic = "splitter returned an unproven empty boundary";
            return result;
        }

        if (!ReconstructBodies(outputPolygons, tolerance, topologyEvents, result.bodies, result.diagnostic))
        {
            result.bodies.clear();
            return result;
        }
        result.success = true;
        return result;
    }
}
