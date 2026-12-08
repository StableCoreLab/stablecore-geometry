#include "Core/QueryVolume3d.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace Geometry
{
    namespace
    {
        using Vector = SCVector3d;

        bool FiniteVector(const Vector& value)
        {
            return value.IsValid() && std::isfinite(value.Length());
        }

        bool AlmostEqual(double lhs, double rhs, double epsilon)
        {
            return std::isfinite(lhs) && std::isfinite(rhs) && std::abs(lhs - rhs) <= epsilon;
        }

        Vector Unit(const Vector& value);

        bool SameDirection(const Vector& lhs, const Vector& rhs, double angleEpsilon)
        {
            const Vector leftUnit = Unit(lhs);
            const Vector rightUnit = Unit(rhs);
            const double threshold = std::cos(angleEpsilon);
            return FiniteVector(leftUnit) && FiniteVector(rightUnit) && std::isfinite(threshold) &&
                   Dot(leftUnit, rightUnit) >= threshold;
        }

        bool OppositeDirection(const Vector& lhs, const Vector& rhs, double angleEpsilon)
        {
            const Vector leftUnit = Unit(lhs);
            const Vector rightUnit = Unit(rhs);
            const double threshold = std::cos(angleEpsilon);
            return FiniteVector(leftUnit) && FiniteVector(rightUnit) && std::isfinite(threshold) &&
                   Dot(leftUnit, rightUnit) <= -threshold;
        }

        bool Perpendicular(const Vector& lhs, const Vector& rhs, double angleEpsilon)
        {
            const Vector leftUnit = Unit(lhs);
            const Vector rightUnit = Unit(rhs);
            const double threshold = std::sin(angleEpsilon);
            return FiniteVector(leftUnit) && FiniteVector(rightUnit) && std::isfinite(threshold) &&
                   std::abs(Dot(leftUnit, rightUnit)) <= threshold;
        }

        bool IsQueryToleranceValid(const SCGeometryTolerance3d& tolerance)
        {
            return tolerance.IsValid() && tolerance.angleEpsilon < 1.0;
        }

        Vector Unit(const Vector& value)
        {
            const double scale = std::max({std::abs(value.x), std::abs(value.y), std::abs(value.z)});
            if (!(scale > 0.0) || !std::isfinite(scale)) return {};
            const Vector scaled = value / scale;
            const double length = std::hypot(scaled.x, scaled.y, scaled.z);
            return std::isfinite(length) && length > 0.0 ? scaled / length : Vector{};
        }

        SCPlane PlaneInside(const SCPoint3d& a, const SCPoint3d& b, const SCPoint3d& c,
                            const SCPoint3d& interior)
        {
            Vector normal = Unit(Cross(b - a, c - a));
            if (!FiniteVector(normal)) return {};
            const Vector interiorOffset = interior - a;
            if (!FiniteVector(interiorOffset)) return {};
            const double interiorSide = Dot(interiorOffset, normal);
            const double orientationEpsilon =
                64.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, interiorOffset.Length());
            if (!std::isfinite(interiorSide) || !std::isfinite(orientationEpsilon) ||
                std::abs(interiorSide) <= orientationEpsilon)
            {
                return {};
            }
            if (interiorSide > 0.0) normal = -normal;
            return SCPlane::FromPointAndNormal(a, normal);
        }

        SCGeometryEvidenceStatus InvalidEvidence(SCGeometryFailureReason reason)
        {
            SCGeometryEvidenceStatus evidence{};
            evidence.reasons = reason;
            return evidence;
        }

        SCGeometryEvidenceStatus IncompleteEvidence(SCGeometryFailureReason reason)
        {
            SCGeometryEvidenceStatus evidence{};
            evidence.region = SCGeometryEvidenceState::Unknown;
            evidence.negativeCompleteness = SCGeometryEvidenceState::Unknown;
            evidence.reasons = reason;
            return evidence;
        }

        bool IsSeparated(double triangleMin, double triangleMax,
                         double volumeMin, double volumeMax, double epsilon)
        {
            return triangleMax < volumeMin - epsilon || triangleMin > volumeMax + epsilon;
        }

        bool ProjectTriangle(const SCTriangle3d& triangle, const Vector& axis,
                             double& minimum, double& maximum)
        {
            minimum = maximum = Dot(SCVector3d{triangle.a.x, triangle.a.y, triangle.a.z}, axis);
            const double b = Dot(SCVector3d{triangle.b.x, triangle.b.y, triangle.b.z}, axis);
            const double c = Dot(SCVector3d{triangle.c.x, triangle.c.y, triangle.c.z}, axis);
            if (!std::isfinite(minimum) || !std::isfinite(b) || !std::isfinite(c)) return false;
            minimum = std::min({minimum, b, c});
            maximum = std::max({maximum, b, c});
            return true;
        }

        bool ProjectVolume(const SCConvexPolyhedron3d& volume, const Vector& axis,
                           double& minimum, double& maximum)
        {
            minimum = maximum = Dot(SCVector3d{volume.Vertices()[0].x, volume.Vertices()[0].y,
                                                volume.Vertices()[0].z}, axis);
            if (!std::isfinite(minimum)) return false;
            for (std::size_t i = 1; i < volume.VertexCount(); ++i)
            {
                const SCPoint3d& vertex = volume.Vertices()[i];
                const double projection = Dot(SCVector3d{vertex.x, vertex.y, vertex.z}, axis);
                if (!std::isfinite(projection)) return false;
                minimum = std::min(minimum, projection);
                maximum = std::max(maximum, projection);
            }
            return true;
        }

        bool AddAxis(std::array<Vector, 43>& axes, std::size_t& count, const Vector& candidate,
                     double angleEpsilon)
        {
            if (!candidate.IsValid()) return false;
            if (candidate.x == 0.0 && candidate.y == 0.0 && candidate.z == 0.0) return true;
            const Vector axis = Unit(candidate);
            if (!FiniteVector(axis)) return false;
            const double duplicateThreshold = std::cos(angleEpsilon);
            for (std::size_t i = 0; i < count; ++i)
            {
                if (std::abs(Dot(axes[i], axis)) >= duplicateThreshold) return true;
            }
            if (count >= axes.size()) return false;
            axes[count++] = axis;
            return true;
        }
    }

    SCFiniteOrthographicQueryVolumeResult3d BuildFiniteOrthographicQueryVolumeWithStatus(
        const std::array<SCPoint3d, 8>& corners, const SCGeometryTolerance3d& tolerance)
    {
        SCFiniteOrthographicQueryVolumeResult3d result{};
        result.evidence = InvalidEvidence(SCGeometryFailureReason::InvalidInput);
        if (!IsQueryToleranceValid(tolerance)) return result;
        for (const SCPoint3d& point : corners) if (!point.IsValid()) return result;

        const Vector nearU = corners[1] - corners[0];
        const Vector nearV = corners[3] - corners[0];
        const Vector nearBackU = corners[2] - corners[3];
        const Vector nearBackV = corners[2] - corners[1];
        const Vector depth = corners[4] - corners[0];
        const double uLength = nearU.Length();
        const double vLength = nearV.Length();
        const double depthLength = depth.Length();
        if (!FiniteVector(nearU) || !FiniteVector(nearV) || !FiniteVector(nearBackU) ||
            !FiniteVector(nearBackV) || !FiniteVector(depth))
        {
            result.status = SCGeometryRelationStatus::Incomplete;
            result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
            return result;
        }
        if (!(uLength > tolerance.distanceEpsilon) || !(vLength > tolerance.distanceEpsilon) ||
            !(depthLength > tolerance.distanceEpsilon) ||
            !Perpendicular(nearU, nearV, tolerance.angleEpsilon) ||
            !AlmostEqual(nearBackU.Length(), uLength, tolerance.distanceEpsilon) ||
            !AlmostEqual(nearBackV.Length(), vLength, tolerance.distanceEpsilon) ||
            !SameDirection(nearBackU, nearU, tolerance.angleEpsilon) ||
            !SameDirection(nearBackV, nearV, tolerance.angleEpsilon))
        {
            return result;
        }

        const Vector nearNormalRaw = Cross(nearU, nearV);
        if (!nearNormalRaw.IsValid() || !std::isfinite(nearNormalRaw.Length()))
        {
            result.status = SCGeometryRelationStatus::Incomplete;
            result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
            return result;
        }
        const Vector nearNormal = Unit(nearNormalRaw);
        if (!FiniteVector(nearNormal)) return result;
        if (!OppositeDirection(depth, nearNormal, tolerance.angleEpsilon)) return result;

        const Vector farU = corners[5] - corners[4];
        const Vector farV = corners[7] - corners[4];
        const Vector farBackU = corners[6] - corners[7];
        const Vector farBackV = corners[6] - corners[5];
        if (!FiniteVector(farU) || !FiniteVector(farV) ||
            !FiniteVector(farBackU) || !FiniteVector(farBackV))
        {
            result.status = SCGeometryRelationStatus::Incomplete;
            result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
            return result;
        }
        if (!AlmostEqual(farU.Length(), uLength, tolerance.distanceEpsilon) ||
            !AlmostEqual(farV.Length(), vLength, tolerance.distanceEpsilon) ||
            !Perpendicular(farU, farV, tolerance.angleEpsilon) ||
            !AlmostEqual(farBackU.Length(), uLength, tolerance.distanceEpsilon) ||
            !AlmostEqual(farBackV.Length(), vLength, tolerance.distanceEpsilon) ||
            !SameDirection(farBackU, farU, tolerance.angleEpsilon) ||
            !SameDirection(farBackV, farV, tolerance.angleEpsilon) ||
            !SameDirection(farU, nearU, tolerance.angleEpsilon) ||
            !SameDirection(farV, nearV, tolerance.angleEpsilon))
        {
            return result;
        }

        const std::array<Vector, 4> depths{{corners[4] - corners[0], corners[5] - corners[1],
                                             corners[6] - corners[2], corners[7] - corners[3]}};
        for (const Vector& edge : depths)
        {
            if (!FiniteVector(edge))
            {
                result.status = SCGeometryRelationStatus::Incomplete;
                result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
                return result;
            }
            if (!AlmostEqual(edge.Length(), depthLength, tolerance.distanceEpsilon) ||
                !OppositeDirection(edge, nearNormal, tolerance.angleEpsilon) ||
                !Perpendicular(edge, nearU, tolerance.angleEpsilon) ||
                !Perpendicular(edge, nearV, tolerance.angleEpsilon))
            {
                return result;
            }
        }
        for (std::size_t index = 1; index < depths.size(); ++index)
        {
            const Vector difference = depths[index] - depths[0];
            if (!FiniteVector(difference))
            {
                result.status = SCGeometryRelationStatus::Incomplete;
                result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
                return result;
            }
            if (difference.Length() > tolerance.distanceEpsilon)
            {
                return result;
            }
        }

        const SCPoint3d center{(corners[0].x + corners[1].x + corners[2].x + corners[3].x +
                                corners[4].x + corners[5].x + corners[6].x + corners[7].x) / 8.0,
                               (corners[0].y + corners[1].y + corners[2].y + corners[3].y +
                                corners[4].y + corners[5].y + corners[6].y + corners[7].y) / 8.0,
                               (corners[0].z + corners[1].z + corners[2].z + corners[3].z +
                                corners[4].z + corners[5].z + corners[6].z + corners[7].z) / 8.0};
        if (!center.IsValid())
        {
            result.status = SCGeometryRelationStatus::Incomplete;
            result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
            return result;
        }

        SCConvexPolyhedron3d::PlaneArray planes{
            PlaneInside(corners[0], corners[3], corners[2], center),
            PlaneInside(corners[4], corners[5], corners[6], center),
            PlaneInside(corners[0], corners[1], corners[5], center),
            PlaneInside(corners[1], corners[2], corners[6], center),
            PlaneInside(corners[2], corners[3], corners[7], center),
            PlaneInside(corners[3], corners[0], corners[4], center)};
        for (const SCPlane& plane : planes)
        {
            if (!plane.IsValid(0.0))
            {
                result.status = SCGeometryRelationStatus::Incomplete;
                result.evidence = IncompleteEvidence(SCGeometryFailureReason::NoProof);
                return result;
            }
        }

        SCConvexPolyhedron3d volume(corners, planes);
        if (!volume.IsValid(tolerance))
        {
            result.status = SCGeometryRelationStatus::Incomplete;
            result.evidence = IncompleteEvidence(SCGeometryFailureReason::NoProof);
            return result;
        }
        result.status = SCGeometryRelationStatus::Complete;
        result.payloadValid = true;
        result.payload = volume;
        result.evidence.region = SCGeometryEvidenceState::Verified;
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }

    SCGeometryRelationResult3d RelateTriangleMeshToConvexVolumeWithStatus(
        const TriangleMesh& mesh, const SCConvexPolyhedron3d& volume, const SCGeometryTolerance3d& tolerance)
    {
        SCGeometryRelationResult3d result{};
        result.evidence = InvalidEvidence(SCGeometryFailureReason::InvalidInput);
        if (!IsQueryToleranceValid(tolerance) || mesh.TriangleCount() == 0 || !mesh.IsValid(tolerance.distanceEpsilon) ||
            !volume.IsValid(tolerance)) return result;

        bool anyInside = false;
        bool anyBoundary = false;
        bool anyOutside = false;
        bool anyIntersect = false;
        for (std::size_t triangleIndex = 0; triangleIndex < mesh.TriangleCount(); ++triangleIndex)
        {
            const SCTriangle3d triangle = mesh.TriangleAt(triangleIndex);
            std::array<Vector, 43> axes{};
            std::size_t axisCount = 0;
            for (const SCPlane& plane : volume.Planes())
            {
                if (!AddAxis(axes, axisCount, plane.normal, tolerance.angleEpsilon))
                {
                    result.status = SCGeometryRelationStatus::Incomplete;
                    result.evidence = IncompleteEvidence(SCGeometryFailureReason::NoProof);
                    return result;
                }
            }
            const Vector triangleNormal = Cross(triangle.b - triangle.a, triangle.c - triangle.a);
            if (!AddAxis(axes, axisCount, triangleNormal, tolerance.angleEpsilon))
            {
                result.status = SCGeometryRelationStatus::Incomplete;
                result.evidence = IncompleteEvidence(SCGeometryFailureReason::NoProof);
                return result;
            }
            for (const auto& edge : volume.Edges())
            {
                const Vector volumeEdge = volume.Vertices()[edge[1]] - volume.Vertices()[edge[0]];
                for (const Vector& triangleEdge : {triangle.b - triangle.a, triangle.c - triangle.b, triangle.a - triangle.c})
                {
                    if (!AddAxis(axes, axisCount, Cross(volumeEdge, triangleEdge), tolerance.angleEpsilon))
                    {
                        result.status = SCGeometryRelationStatus::Incomplete;
                        result.evidence = IncompleteEvidence(SCGeometryFailureReason::NoProof);
                        return result;
                    }
                }
            }

            bool separated = false;
            for (std::size_t axisIndex = 0; axisIndex < axisCount; ++axisIndex)
            {
                double triangleMin = 0.0;
                double triangleMax = 0.0;
                double volumeMin = 0.0;
                double volumeMax = 0.0;
                if (!ProjectTriangle(triangle, axes[axisIndex], triangleMin, triangleMax) ||
                    !ProjectVolume(volume, axes[axisIndex], volumeMin, volumeMax))
                {
                    result.status = SCGeometryRelationStatus::Incomplete;
                    result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
                    return result;
                }
                if (IsSeparated(triangleMin, triangleMax, volumeMin, volumeMax, tolerance.distanceEpsilon))
                {
                    separated = true;
                    break;
                }
            }

            if (separated)
            {
                anyOutside = true;
                continue;
            }
            bool strictInside = true;
            bool crossesInterior = false;
            bool boundary = false;
            for (const SCPlane& plane : volume.Planes())
            {
                double minimumDistance = std::numeric_limits<double>::infinity();
                double maximumDistance = -std::numeric_limits<double>::infinity();
                for (const SCPoint3d& point : {triangle.a, triangle.b, triangle.c})
                {
                    const double distance = plane.SignedDistanceTo(point, 0.0);
                    if (!std::isfinite(distance))
                    {
                        result.status = SCGeometryRelationStatus::Incomplete;
                        result.evidence = IncompleteEvidence(SCGeometryFailureReason::Unrepresentable);
                        return result;
                    }
                    minimumDistance = std::min(minimumDistance, distance);
                    maximumDistance = std::max(maximumDistance, distance);
                }
                if (maximumDistance >= -tolerance.distanceEpsilon) strictInside = false;
                if (minimumDistance < -tolerance.distanceEpsilon && maximumDistance > tolerance.distanceEpsilon)
                {
                    crossesInterior = true;
                }
                if (minimumDistance >= -tolerance.distanceEpsilon || maximumDistance >= -tolerance.distanceEpsilon)
                {
                    boundary = true;
                }
            }
            if (strictInside) anyInside = true;
            else if (crossesInterior) anyIntersect = true;
            else if (boundary) anyBoundary = true;
            else anyIntersect = true;
        }

        result.status = SCGeometryRelationStatus::Complete;
        result.payloadValid = true;
        result.payload.allTrianglesInsideOrBoundaryTouch = !anyOutside && !anyIntersect;
        if (anyIntersect || (anyInside && anyOutside)) result.payload.relation = SCGeometryRelation3d::Intersects;
        else if (anyBoundary) result.payload.relation = SCGeometryRelation3d::BoundaryTouch;
        else if (anyInside) result.payload.relation = SCGeometryRelation3d::Inside;
        else result.payload.relation = SCGeometryRelation3d::Outside;
        result.evidence.region = SCGeometryEvidenceState::Verified;
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }
}
