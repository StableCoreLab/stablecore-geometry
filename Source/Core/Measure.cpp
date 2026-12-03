#include "Core/Measure.h"
#include "Support/StableNumerics.h"
#include "../Detail/NurbsBezier.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

#include "Core/MeshConversion.h"
#include "Brep/MeshOps.h"
#include "Brep/PolyhedronBody.h"
#include "Brep/PolyhedronFace3d.h"
#include "Brep/SCBrepBody.h"
#include "Brep/SCBrepEdge.h"
#include "Brep/SCBrepFace.h"
#include "Brep/SCBrepVertex.h"
#include "Core/Projection.h"
#include "Detail/SurfaceProjectionSolver.h"
#include "Detail/ProjectionCandidates.h"
#include "Detail/BrepFaceRegion.h"
#include "Detail/CurveOnSurfaceNumerics.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCTransformedCurve3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Geometry3d/SCNurbsSurface.h"
#include "Geometry3d/SCPlaneSurface.h"
#include "Core/ShapeOps.h"
#include "Geometry3d/ISCCurve3d.h"
#include "Geometry3d/ISCSurface.h"
#include "Geometry3d/Detail/SurfaceNumerics.h"
#include "Geometry3d/TriangleMesh.h"

namespace Geometry
{
    namespace
    {
        struct PointDistanceCandidate
        {
            double distance{0.0};
            double distanceSquared{0.0};
            bool validInput{false};
            bool distanceValid{false};
            bool distanceSquaredValid{false};
        };

        [[nodiscard]] PointDistanceCandidate EvaluatePointDistance(const SCPoint3d& lhs, const SCPoint3d& rhs)
        {
            PointDistanceCandidate candidate{};
            if (!lhs.IsValid() || !rhs.IsValid())
            {
                return candidate;
            }
            candidate.validInput = true;
            candidate.distance = std::hypot(rhs.x - lhs.x, rhs.y - lhs.y, rhs.z - lhs.z);
            candidate.distanceValid = std::isfinite(candidate.distance);
            if (candidate.distanceValid)
            {
                candidate.distanceSquared = candidate.distance * candidate.distance;
                candidate.distanceSquaredValid = std::isfinite(candidate.distanceSquared);
            }
            return candidate;
        }

        [[nodiscard]] PointDistanceCandidate EvaluateLineDistance(
            const SCPoint3d& point, const SCLine3d& line, const SCGeometryTolerance3d& tolerance)
        {
            if (!tolerance.IsValid() || !point.IsValid() || !line.IsValid(tolerance.distanceEpsilon))
            {
                return {};
            }
            PointDistanceCandidate candidate{};
            candidate.validInput = true;
            SCVector3d unitDirection;
            if (!Detail::TryUnitVector(line.direction, unitDirection))
            {
                return candidate;
            }
            const SCVector3d delta = point - line.origin;
            if (!delta.IsValid())
            {
                return candidate;
            }
            const double along = Dot(delta, unitDirection);
            if (!std::isfinite(along))
            {
                return candidate;
            }
            const SCVector3d residual = delta - unitDirection * along;
            if (!residual.IsValid())
            {
                return candidate;
            }
            candidate.distance = std::hypot(residual.x, residual.y, residual.z);
            candidate.distanceValid = std::isfinite(candidate.distance);
            if (candidate.distanceValid)
            {
                candidate.distanceSquared = candidate.distance * candidate.distance;
                candidate.distanceSquaredValid = std::isfinite(candidate.distanceSquared);
            }
            return candidate;
        }

        [[nodiscard]] PointDistanceCandidate EvaluatePlaneDistance(
            const SCPoint3d& point, const SCPlane& plane, const SCGeometryTolerance3d& tolerance)
        {
            if (!tolerance.IsValid() || !point.IsValid() || !plane.IsValid(tolerance.distanceEpsilon))
            {
                return {};
            }
            PointDistanceCandidate candidate{};
            candidate.validInput = true;
            SCVector3d unitNormal;
            if (!Detail::TryUnitVector(plane.normal, unitNormal))
            {
                return candidate;
            }
            candidate.distance = std::abs(plane.SignedDistanceTo(point,tolerance.distanceEpsilon));
            candidate.distanceValid = std::isfinite(candidate.distance);
            if (candidate.distanceValid)
            {
                candidate.distanceSquared = candidate.distance * candidate.distance;
                candidate.distanceSquaredValid = std::isfinite(candidate.distanceSquared);
            }
            return candidate;
        }

        [[nodiscard]] SCDistanceResult3dWithStatus PointDistanceWithStatus(
            const PointDistanceCandidate& candidate, bool requireSquared)
        {
            SCDistanceResult3dWithStatus result{};
            if (!candidate.validInput)
            {
                result.evidence.reasons = SCGeometryFailureReason::InvalidInput |
                                          SCGeometryFailureReason::NonFinite;
                return result;
            }
            if (!candidate.distanceValid || (requireSquared && !candidate.distanceSquaredValid))
            {
                result.state = SCGeometryOperationState::Unknown;
                result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                return result;
            }
            result.state = SCGeometryOperationState::HasResult;
            result.payloadValid = true;
            result.payload.distance = candidate.distance;
            result.payload.distanceValid = true;
            if (candidate.distanceSquaredValid)
            {
                result.payload.distanceSquared = candidate.distanceSquared;
                result.payload.distanceSquaredValid = true;
            }
            result.evidence.optimality = SCGeometryEvidenceState::Verified;
            result.evidence.reasons = SCGeometryFailureReason::None;
            return result;
        }

        template <typename Projection>
        [[nodiscard]] PointDistanceCandidate EvaluateProjectionDistance(
            const SCPoint3d& point, const Projection& projection)
        {
            if (!projection.success || !projection.point.IsValid())
            {
                return {};
            }
            return EvaluatePointDistance(point, projection.point);
        }

        template <typename BodyProjection>
        [[nodiscard]] PointDistanceCandidate EvaluateBodyProjectionDistance(
            const SCPoint3d& point, const BodyProjection& projection)
        {
            if (!projection.success || !projection.projection.success || !projection.IsValid())
            {
                return {};
            }
            return EvaluatePointDistance(point, projection.projection.point);
        }

        [[nodiscard]] double PublicDistance(const PointDistanceCandidate& candidate, bool requireSquared)
        {
            if (requireSquared)
            {
                return candidate.distanceSquaredValid ? candidate.distanceSquared :
                    std::numeric_limits<double>::infinity();
            }
            return candidate.distanceValid ? candidate.distance : std::numeric_limits<double>::infinity();
        }

        template <typename Projection>
        SCDistanceResult3dWithStatus ProjectionDistanceStatus(const SCPoint3d& point,
            const Projection& candidate, bool squared, bool analytic, bool region = false,
            const SCGeometryEvidenceStatus* searchEvidence = nullptr)
        {
            auto result=PointDistanceWithStatus(EvaluateProjectionDistance(point,candidate),squared);
            if (!candidate.success) {
                result.state=SCGeometryOperationState::Unknown;
                result.evidence.reasons=SCGeometryFailureReason::EvaluationUnavailable;
            }
            result.evidence.region=region?SCGeometryEvidenceState::Verified:SCGeometryEvidenceState::NotApplicable;
            if (candidate.success) result.evidence.hit=SCGeometryEvidenceState::Verified;
            if (!analytic || !candidate.success) {
                result.evidence.optimality=SCGeometryEvidenceState::Unknown;
                result.evidence.reasons|=SCGeometryFailureReason::NoProof;
            }
            if (searchEvidence!=nullptr) {
                result.evidence.reasons|=searchEvidence->reasons;
                if (searchEvidence->optimality==SCGeometryEvidenceState::Unknown)
                    result.evidence.optimality=SCGeometryEvidenceState::Unknown;
            }
            return result;
        }
    }

    double DistanceSquared(const SCPoint3d& lhs, const SCPoint3d& rhs)
    {
        const PointDistanceCandidate candidate = EvaluatePointDistance(lhs, rhs);
        return candidate.distanceSquaredValid ? candidate.distanceSquared : std::numeric_limits<double>::infinity();
    }

    double Distance(const SCPoint3d& lhs, const SCPoint3d& rhs)
    {
        const PointDistanceCandidate candidate = EvaluatePointDistance(lhs, rhs);
        return candidate.distanceValid ? candidate.distance : std::numeric_limits<double>::infinity();
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& lhs, const SCPoint3d& rhs)
    {
        return PointDistanceWithStatus(EvaluatePointDistance(lhs, rhs), true);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& lhs, const SCPoint3d& rhs)
    {
        return PointDistanceWithStatus(EvaluatePointDistance(lhs, rhs), false);
    }

    double DistanceSquared(const SCPoint3d& point, const SCLine3d& line, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateLineDistance(point, line, tolerance), true);
    }

    double Distance(const SCPoint3d& point, const SCLine3d& line, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateLineDistance(point, line, tolerance), false);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(
        const SCPoint3d& point, const SCLine3d& line, const SCGeometryTolerance3d& tolerance)
    {
        return PointDistanceWithStatus(EvaluateLineDistance(point, line, tolerance), true);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(
        const SCPoint3d& point, const SCLine3d& line, const SCGeometryTolerance3d& tolerance)
    {
        return PointDistanceWithStatus(EvaluateLineDistance(point, line, tolerance), false);
    }

    double DistanceSquared(const SCPoint3d& point, const SCPlane& plane)
    {
        return PublicDistance(EvaluatePlaneDistance(point, plane, {}), true);
    }

    double Distance(const SCPoint3d& point, const SCPlane& plane)
    {
        return PublicDistance(EvaluatePlaneDistance(point, plane, {}), false);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(
        const SCPoint3d& point, const SCPlane& plane, const SCGeometryTolerance3d& tolerance)
    {
        return PointDistanceWithStatus(EvaluatePlaneDistance(point, plane, tolerance), true);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(
        const SCPoint3d& point, const SCPlane& plane, const SCGeometryTolerance3d& tolerance)
    {
        return PointDistanceWithStatus(EvaluatePlaneDistance(point, plane, tolerance), false);
    }

    double DistanceSquared(const SCPoint3d& point, const ISCCurve3d& curve, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveCurveProjection(point, curve, tolerance)), true);
    }

    double Distance(const SCPoint3d& point, const ISCCurve3d& curve, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveCurveProjection(point, curve, tolerance)), false);
    }

    double DistanceSquared(const SCPoint3d& point,
                           const SCCurveOnSurface& curveOnSurface,
                           const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(
            point, Detail::SolveCurveOnSurfaceProjection(point, curveOnSurface, tolerance)), true);
    }

    double Distance(const SCPoint3d& point, const SCCurveOnSurface& curveOnSurface, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(
            point, Detail::SolveCurveOnSurfaceProjection(point, curveOnSurface, tolerance)), false);
    }

    double DistanceSquared(const SCPoint3d& point, const ISCSurface& surface, const SCGeometryTolerance3d& tolerance)
    {
        Detail::SurfaceSearchBudget budget{};
        const auto candidate = Detail::SolveSurfaceProjection(point, surface, tolerance, budget);
        return candidate.success ? PublicDistance(EvaluatePointDistance(point, candidate.point), true) :
            std::numeric_limits<double>::infinity();
    }

    double Distance(const SCPoint3d& point, const ISCSurface& surface, const SCGeometryTolerance3d& tolerance)
    {
        Detail::SurfaceSearchBudget budget{};
        const auto candidate = Detail::SolveSurfaceProjection(point, surface, tolerance, budget);
        return candidate.success ? PublicDistance(EvaluatePointDistance(point, candidate.point), false) :
            std::numeric_limits<double>::infinity();
    }

    double DistanceSquared(const SCPoint3d& point, const SCBrepFace& face, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveFaceProjection(point, face, tolerance)), true);
    }

    double Distance(const SCPoint3d& point, const SCBrepFace& face, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveFaceProjection(point, face, tolerance)), false);
    }

    double DistanceSquared(const SCPoint3d& point, const SCBrepEdge& edge, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveEdgeProjection(point, edge, tolerance)), true);
    }

    double Distance(const SCPoint3d& point, const SCBrepEdge& edge, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveEdgeProjection(point, edge, tolerance)), false);
    }

    double DistanceSquared(const SCPoint3d& point, const SCBrepVertex& vertex, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(tolerance.IsValid() && vertex.IsValid()
            ? EvaluatePointDistance(point, vertex.Point()) : PointDistanceCandidate{}, true);
    }

    double Distance(const SCPoint3d& point, const SCBrepVertex& vertex, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(tolerance.IsValid() && vertex.IsValid()
            ? EvaluatePointDistance(point, vertex.Point()) : PointDistanceCandidate{}, false);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(
        const SCPoint3d& point, const SCBrepVertex& vertex, const SCGeometryTolerance3d& tolerance)
    {
        return PointDistanceWithStatus(tolerance.IsValid() && vertex.IsValid()
            ? EvaluatePointDistance(point, vertex.Point()) : PointDistanceCandidate{}, true);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(
        const SCPoint3d& point, const SCBrepVertex& vertex, const SCGeometryTolerance3d& tolerance)
    {
        return PointDistanceWithStatus(tolerance.IsValid() && vertex.IsValid()
            ? EvaluatePointDistance(point, vertex.Point()) : PointDistanceCandidate{}, false);
    }

    double DistanceSquared(const SCPoint3d& point, const SCBrepBody& body, const SCGeometryTolerance3d& tolerance)
    {
        const auto result=Detail::SolveBodyProjection(point,body,tolerance,false);
        return result.validInput && result.allFacesAvailable && result.candidate.success
            ? PublicDistance(EvaluatePointDistance(point,result.candidate.projection.point),true)
            : std::numeric_limits<double>::infinity();
    }

    double Distance(const SCPoint3d& point, const SCBrepBody& body, const SCGeometryTolerance3d& tolerance)
    {
        const auto result=Detail::SolveBodyProjection(point,body,tolerance,false);
        return result.validInput && result.allFacesAvailable && result.candidate.success
            ? PublicDistance(EvaluatePointDistance(point,result.candidate.projection.point),false)
            : std::numeric_limits<double>::infinity();
    }

    double DistanceSquared(const SCPoint3d& point, const PolyhedronFace3d& face, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolvePolyFaceProjection(point, face, tolerance)), true);
    }

    double Distance(const SCPoint3d& point, const PolyhedronFace3d& face, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolvePolyFaceProjection(point, face, tolerance)), false);
    }

    double DistanceSquared(const SCPoint3d& point, const PolyhedronBody& body, const SCGeometryTolerance3d& tolerance)
    {
        const auto result=Detail::SolveBodyProjection(point,body,tolerance,false);
        return result.validInput && result.allFacesAvailable && result.candidate.success
            ? PublicDistance(EvaluatePointDistance(point,result.candidate.projection.point),true)
            : std::numeric_limits<double>::infinity();
    }

    double Distance(const SCPoint3d& point, const PolyhedronBody& body, const SCGeometryTolerance3d& tolerance)
    {
        const auto result=Detail::SolveBodyProjection(point,body,tolerance,false);
        return result.validInput && result.allFacesAvailable && result.candidate.success
            ? PublicDistance(EvaluatePointDistance(point,result.candidate.projection.point),false)
            : std::numeric_limits<double>::infinity();
    }

    double DistanceSquared(const SCPoint3d& point, const TriangleMesh& mesh, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveMeshProjection(point, mesh, tolerance)), true);
    }

    double Distance(const SCPoint3d& point, const TriangleMesh& mesh, const SCGeometryTolerance3d& tolerance)
    {
        return PublicDistance(EvaluateProjectionDistance(point, Detail::SolveMeshProjection(point, mesh, tolerance)), false);
    }

    namespace
    {
        SCDistanceResult3dWithStatus SurfaceDistanceStatus(const SCPoint3d& point, const ISCSurface& surface,
            const SCGeometryTolerance3d& tolerance, bool squared)
        {
            if (!tolerance.IsValid() || !point.IsValid() || !surface.IsValid(tolerance)) return {};
            Detail::SurfaceSearchBudget budget{};
            budget.bounded = dynamic_cast<const SCNurbsSurface*>(&surface) != nullptr;
            const auto candidate = Detail::SolveSurfaceProjection(point, surface, tolerance, budget);
            auto result = candidate.success ? PointDistanceWithStatus(EvaluatePointDistance(point, candidate.point), squared)
                                           : SCDistanceResult3dWithStatus{};
            if (!candidate.success) {
                result.state = SCGeometryOperationState::Unknown;
                result.evidence.reasons = SCGeometryFailureReason::EvaluationUnavailable;
            }
            if (candidate.success) result.evidence.hit = SCGeometryEvidenceState::Verified;
            if (dynamic_cast<const SCPlaneSurface*>(&surface) == nullptr) {
                result.evidence.optimality = SCGeometryEvidenceState::Unknown;
                result.evidence.reasons |= SCGeometryFailureReason::NoProof;
            }
            if (budget.statistics.searchIncomplete) {
                result.evidence.optimality = SCGeometryEvidenceState::Unknown;
                result.evidence.reasons |= SCGeometryFailureReason::SearchIncomplete;
            }
            return result;
        }
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const ISCSurface& target,
        const SCGeometryTolerance3d& tolerance) { return SurfaceDistanceStatus(point, target, tolerance, false); }
    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const ISCSurface& target,
        const SCGeometryTolerance3d& tolerance) { return SurfaceDistanceStatus(point, target, tolerance, true); }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const ISCCurve3d& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        const auto candidate=Detail::SolveCurveProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,false,dynamic_cast<const SCLineCurve3d*>(&target)!=nullptr,false);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const ISCCurve3d& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        const auto candidate=Detail::SolveCurveProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,true,dynamic_cast<const SCLineCurve3d*>(&target)!=nullptr,false);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const SCCurveOnSurface& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        bool analyticComplete=false;
        const auto candidate=Detail::SolveCurveOnSurfaceProjection(point,target,tolerance,&analyticComplete);
        return ProjectionDistanceStatus(point,candidate,false,analyticComplete,false);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const SCCurveOnSurface& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        bool analyticComplete=false;
        const auto candidate=Detail::SolveCurveOnSurfaceProjection(point,target,tolerance,&analyticComplete);
        return ProjectionDistanceStatus(point,candidate,true,analyticComplete,false);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const SCBrepFace& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        SCPolygon2d polygon;
        if (!Detail::TryBuildPolygonFromBrepFaceTrims(target,tolerance,polygon)) {
            SCDistanceResult3dWithStatus result{};
            result.state=SCGeometryOperationState::Unknown;
            result.evidence.region=SCGeometryEvidenceState::Unknown;
            result.evidence.optimality=SCGeometryEvidenceState::Unknown;
            result.evidence.reasons=SCGeometryFailureReason::RegionUnavailable;
            return result;
        }
        SCGeometryEvidenceStatus searchEvidence{};
        searchEvidence.reasons=SCGeometryFailureReason::None;
        const auto candidate=Detail::SolveFaceProjection(point,target,tolerance,true,&searchEvidence);
        return ProjectionDistanceStatus(point,candidate,false,dynamic_cast<const SCPlaneSurface*>(target.SupportSurface())!=nullptr,true,&searchEvidence);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const SCBrepFace& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        SCPolygon2d polygon;
        if (!Detail::TryBuildPolygonFromBrepFaceTrims(target,tolerance,polygon)) {
            SCDistanceResult3dWithStatus result{};
            result.state=SCGeometryOperationState::Unknown;
            result.evidence.region=SCGeometryEvidenceState::Unknown;
            result.evidence.optimality=SCGeometryEvidenceState::Unknown;
            result.evidence.reasons=SCGeometryFailureReason::RegionUnavailable;
            return result;
        }
        SCGeometryEvidenceStatus searchEvidence{};
        searchEvidence.reasons=SCGeometryFailureReason::None;
        const auto candidate=Detail::SolveFaceProjection(point,target,tolerance,true,&searchEvidence);
        return ProjectionDistanceStatus(point,candidate,true,dynamic_cast<const SCPlaneSurface*>(target.SupportSurface())!=nullptr,true,&searchEvidence);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const SCBrepEdge& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        const auto candidate=Detail::SolveEdgeProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,false,dynamic_cast<const SCLineCurve3d*>(target.Curve())!=nullptr,false);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const SCBrepEdge& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        const auto candidate=Detail::SolveEdgeProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,true,dynamic_cast<const SCLineCurve3d*>(target.Curve())!=nullptr,false);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const PolyhedronFace3d& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        const auto candidate=Detail::SolvePolyFaceProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,false,true,true);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const PolyhedronFace3d& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance)) return {};
        const auto candidate=Detail::SolvePolyFaceProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,true,true,true);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const TriangleMesh& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance.distanceEpsilon)) return {};
        const auto candidate=Detail::SolveMeshProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,false,true,true);
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const TriangleMesh& target,
        const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid() || !point.IsValid() || !target.IsValid(tolerance.distanceEpsilon)) return {};
        const auto candidate=Detail::SolveMeshProjection(point,target,tolerance);
        return ProjectionDistanceStatus(point,candidate,true,true,true);
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const SCBrepBody& target,
        const SCGeometryTolerance3d& tolerance)
    {
        const auto internal=Detail::SolveBodyProjection(point,target,tolerance,true);
        if (!internal.validInput) return {};
        SCDistanceResult3dWithStatus result{};
        if (internal.candidate.success)
            result=PointDistanceWithStatus(EvaluatePointDistance(point,internal.candidate.projection.point),false);
        else { result.state=SCGeometryOperationState::Unknown; }
        const auto distanceReasons=result.evidence.reasons;
        result.evidence=internal.evidence;
        if (!result.payloadValid) result.evidence.reasons|=internal.candidate.success?distanceReasons:SCGeometryFailureReason::EvaluationUnavailable;
        return result;
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const SCBrepBody& target,
        const SCGeometryTolerance3d& tolerance)
    {
        const auto internal=Detail::SolveBodyProjection(point,target,tolerance,true);
        if (!internal.validInput) return {};
        SCDistanceResult3dWithStatus result{};
        if (internal.candidate.success)
            result=PointDistanceWithStatus(EvaluatePointDistance(point,internal.candidate.projection.point),true);
        else { result.state=SCGeometryOperationState::Unknown; }
        const auto distanceReasons=result.evidence.reasons;
        result.evidence=internal.evidence;
        if (!result.payloadValid) result.evidence.reasons|=internal.candidate.success?distanceReasons:SCGeometryFailureReason::EvaluationUnavailable;
        return result;
    }

    SCDistanceResult3dWithStatus DistanceWithStatus(const SCPoint3d& point, const PolyhedronBody& target,
        const SCGeometryTolerance3d& tolerance)
    {
        const auto internal=Detail::SolveBodyProjection(point,target,tolerance,true);
        if (!internal.validInput) return {};
        SCDistanceResult3dWithStatus result{};
        if (internal.candidate.success)
            result=PointDistanceWithStatus(EvaluatePointDistance(point,internal.candidate.projection.point),false);
        else { result.state=SCGeometryOperationState::Unknown; }
        const auto distanceReasons=result.evidence.reasons;
        result.evidence=internal.evidence;
        if (!result.payloadValid) result.evidence.reasons|=internal.candidate.success?distanceReasons:SCGeometryFailureReason::EvaluationUnavailable;
        return result;
    }

    SCDistanceResult3dWithStatus DistanceSquaredWithStatus(const SCPoint3d& point, const PolyhedronBody& target,
        const SCGeometryTolerance3d& tolerance)
    {
        const auto internal=Detail::SolveBodyProjection(point,target,tolerance,true);
        if (!internal.validInput) return {};
        SCDistanceResult3dWithStatus result{};
        if (internal.candidate.success)
            result=PointDistanceWithStatus(EvaluatePointDistance(point,internal.candidate.projection.point),true);
        else { result.state=SCGeometryOperationState::Unknown; }
        const auto distanceReasons=result.evidence.reasons;
        result.evidence=internal.evidence;
        if (!result.payloadValid) result.evidence.reasons|=internal.candidate.success?distanceReasons:SCGeometryFailureReason::EvaluationUnavailable;
        return result;
    }

    double Length(const SCLineSegment3d& segment)
    {
        return Distance(segment.startPoint,segment.endPoint);
    }

    double Length(const ISCCurve3d& curve, std::size_t sampleCount)
    {
        const SCIntervald range = curve.ParameterRange();
        if (!range.IsValid() || sampleCount == 0)
        {
            return 0.0;
        }

        const std::size_t steps = std::max<std::size_t>(sampleCount, 1);
        double total = 0.0;
        SCPoint3d previous = curve.PointAt(range.min);
        if (!previous.IsValid()) return std::numeric_limits<double>::infinity();
        for (std::size_t i = 1; i <= steps; ++i)
        {
            const auto parameter=Detail::StableLerp(range.min,range.max,static_cast<double>(i)/static_cast<double>(steps));
            if (!parameter) return std::numeric_limits<double>::infinity();
            const SCPoint3d current = curve.PointAt(*parameter);
            total += Distance(previous, current);
            previous = current;
        }
        return total;
    }

    double Length(const SCCurveOnSurface& curveOnSurface)
    {
        SCGeometryTolerance3d evaluationTolerance{};
        evaluationTolerance.parameterEpsilon = std::numeric_limits<double>::denorm_min();
        return Length(curveOnSurface, evaluationTolerance);
    }

    double Length(const SCCurveOnSurface& curveOnSurface, const SCGeometryTolerance3d& tolerance)
    {
        if (!curveOnSurface.IsValid(tolerance) || curveOnSurface.UvPieceCount() == 0)
        {
            return 0.0;
        }

        double total = 0.0;
        const std::size_t segmentCount=curveOnSurface.UvPieceCount();
        for (std::size_t segment=0;segment<segmentCount;++segment) {
            if (!curveOnSurface.UvGeometry().IsLinearPiece(segment))
            {
                const auto range = curveOnSurface.UvGeometry().PieceRange(segment);
                const double width = range.max - range.min;
                const auto speed = [&](double local) {
                    double parameter = curveOnSurface.UvParameterAt(segment, local);
                    // 公开接缝取后继片；前一片的积分端值必须取入射侧导数。
                    if (local == 1.0 && segment + 1 < segmentCount)
                        parameter = std::nextafter(range.max, range.min);
                    const auto sample = curveOnSurface.Evaluate(parameter, 1, tolerance);
                    if (sample.derivativeOrder < 1 || !sample.firstDerivative.IsValid())
                        return std::numeric_limits<double>::infinity();
                    const double nativeSpeed = std::hypot(sample.firstDerivative.x, sample.firstDerivative.y,
                                                          sample.firstDerivative.z);
                    // 总宽度不可表示时先乘半宽；极端范数先缩放分量，避免丢失可表示速度。
                    const bool finiteWidth = std::isfinite(width);
                    const double factor = finiteWidth ? width : range.max/2 - range.min/2;
                    const double multiplier = finiteWidth ? 1.0 : 2.0;
                    if (!std::isfinite(nativeSpeed) ||
                        (nativeSpeed < std::numeric_limits<double>::min() && factor > 1.0))
                    {
                        return std::hypot(sample.firstDerivative.x * factor,
                                          sample.firstDerivative.y * factor,
                                          sample.firstDerivative.z * factor) * multiplier;
                    }
                    return (nativeSpeed * factor) * multiplier;
                };
                const auto integrate = [&](auto&& self, double a, double b, double fa, double fm,
                                           double fb, double estimate, double budget, int depth) -> double {
                    const double m = std::lerp(a, b, 0.5);
                    const double fl = speed(std::lerp(a, m, 0.5)), fr = speed(std::lerp(m, b, 0.5));
                    const double left = (m-a)*(fa/6+(2.0/3)*fl+fm/6);
                    const double right = (b-m)*(fm/6+(2.0/3)*fr+fb/6);
                    const double refined = left + right;
                    if (!std::isfinite(refined)) return std::numeric_limits<double>::infinity();
                    const double error = refined - estimate;
                    const double allowance = std::max(budget, 64*std::numeric_limits<double>::epsilon()*refined);
                    if (depth == 16 || std::abs(error) <= 15*allowance || m == a || m == b)
                        return refined + error/15;
                    return self(self,a,m,fa,fl,fm,left,budget/2,depth+1) +
                           self(self,m,b,fm,fr,fb,right,budget/2,depth+1);
                };
                const double first = speed(0), middle = speed(0.5), last = speed(1);
                const double estimate = first/6 + (2.0/3)*middle + last/6;
                if (!std::isfinite(estimate)) return std::numeric_limits<double>::infinity();
                total += integrate(integrate,0,1,first,middle,last,estimate,
                    tolerance.distanceEpsilon/static_cast<double>(segmentCount),0);
                if (!std::isfinite(total)) return std::numeric_limits<double>::infinity();
                continue;
            }
            std::vector<double> breaks{0.0, 1.0};
            if (const auto* surface = dynamic_cast<const SCNurbsSurface*>(curveOnSurface.SupportSurface());
                surface && curveOnSurface.UvGeometry().IsLinearPiece(segment)) {
                const SCPoint2d start = curveOnSurface.UvAt(curveOnSurface.UvParameterAt(segment, 0.0));
                const SCPoint2d end = curveOnSurface.UvAt(curveOnSurface.UvParameterAt(segment, 1.0));
                breaks = Detail::NurbsSurfaceUvSegmentBreaks(
                    surface->KnotsU(), surface->KnotsV(), start, end);
            }
            const auto length=[&](auto&& self,double first,double last,const SCPoint3d& a,const SCPoint3d& b,int depth)->double {
                const double middle=std::lerp(first,last,0.5);
                const auto sample=Detail::EvaluateCurveOnSurfaceSegment(curveOnSurface,segment,middle);
                if (!sample.valid) return std::numeric_limits<double>::infinity();
                const double chord=Distance(a,b);
                const double split=Distance(a,sample.point)+Distance(sample.point,b);
                if (!std::isfinite(chord) || !std::isfinite(split)) return std::numeric_limits<double>::infinity();
                const double allowance=std::max(tolerance.distanceEpsilon*(last-first),
                    64*std::numeric_limits<double>::epsilon()*split);
                if (depth==8 || split-chord<=allowance || middle==first || middle==last) {
                    // Chord-length error is quadratic in interval width for a smooth curve.
                    return split + std::max(0.0, split-chord)/3.0;
                }
                return self(self,first,middle,a,sample.point,depth+1)+self(self,middle,last,sample.point,b,depth+1);
            };
            constexpr std::size_t samples=32;
            for (std::size_t piece=1;piece<breaks.size();++piece) {
                const double pieceFirst=breaks[piece-1], pieceLast=breaks[piece];
                auto previous=Detail::EvaluateCurveOnSurfaceSegment(curveOnSurface,segment,pieceFirst);
                if (!previous.valid) return std::numeric_limits<double>::infinity();
                for (std::size_t i=1;i<=samples;++i) {
                    const double first=std::lerp(pieceFirst,pieceLast,static_cast<double>(i-1)/samples);
                    const double last=i==samples?pieceLast:
                        std::lerp(pieceFirst,pieceLast,static_cast<double>(i)/samples);
                    const auto current=Detail::EvaluateCurveOnSurfaceSegment(curveOnSurface,segment,last);
                    if (!current.valid) return std::numeric_limits<double>::infinity();
                    total+=length(length,first,last,previous.point,current.point,0);
                    if (!std::isfinite(total)) return std::numeric_limits<double>::infinity();
                    previous=current;
                }
            }
        }
        return total;
    }

    double Area(const SCTriangle3d& triangle)
    {
        return triangle.Area();
    }

    double Area(const PolyhedronFace3d& face, const SCGeometryTolerance3d& tolerance)
    {
        const SCFaceProjection3d projection = ProjectFaceToPolygon2d(face, tolerance);
        if (!projection.success)
        {
            return 0.0;
        }

        return std::abs(projection.polygon.Area(tolerance.distanceEpsilon));
    }

    double Area(const SCBrepFace& face, const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid())
        {
            return 0.0;
        }
        const PolyhedronMeshConversion3d conversion = ConvertToTriangleMesh(face, tolerance);
        if (!conversion.success)
        {
            return 0.0;
        }

        return conversion.mesh.SurfaceArea();
    }

    double Area(const SCBrepFace& face, double eps)
    {
        return Area(face, SCGeometryTolerance3d{eps, eps, eps, eps});
    }

    double Area(const TriangleMesh& mesh)
    {
        return mesh.SurfaceArea();
    }

    double Volume(const TriangleMesh& mesh)
    {
        return Volume(mesh, Geometry::kDefaultEpsilon);
    }

    double Volume(const TriangleMesh& mesh, double eps)
    {
        if (mesh.TriangleCount() == 0 || !mesh.IsValid(eps) || !IsClosedTriangleMesh(mesh, eps))
        {
            return 0.0;
        }

        double signedVolume = 0.0;
        for (const auto& component : ComputeTriangleConnectedComponents(mesh, eps))
        {
            const SCPoint3d origin = mesh.TriangleAt(component.front()).a;
            for (const std::size_t triangleIndex : component)
            {
                const SCTriangle3d triangle = mesh.TriangleAt(triangleIndex);
                signedVolume += Dot(triangle.a - origin, Cross(triangle.b - origin, triangle.c - origin)) / 6.0;
            }
        }
        return std::abs(signedVolume);
    }

    double Volume(const PolyhedronBody& body, const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid())
        {
            return 0.0;
        }
        const PolyhedronMeshConversion3d conversion = ConvertToTriangleMesh(body, tolerance.distanceEpsilon);
        if (!conversion.success)
        {
            return 0.0;
        }

        return Volume(conversion.mesh, tolerance.distanceEpsilon);
    }

    double Volume(const SCBrepBody& body, const SCGeometryTolerance3d& tolerance)
    {
        if (!tolerance.IsValid())
        {
            return 0.0;
        }
        const PolyhedronMeshConversion3d conversion = ConvertToTriangleMesh(body, tolerance);
        if (!conversion.success)
        {
            return 0.0;
        }

        return Volume(conversion.mesh, tolerance.distanceEpsilon);
    }

    double Volume(const PolyhedronBody& body, double eps)
    {
        return Volume(body, SCGeometryTolerance3d{eps, eps, eps, eps});
    }

    double Volume(const SCBrepBody& body, double eps)
    {
        return Volume(body, SCGeometryTolerance3d{eps, eps, eps, eps});
    }

    namespace
    {
        SCGeometryCurveBoundsResult3d TransformedCurveBoundsWithStatus(
            const SCTransformedCurve3d& curve, const SCIntervald& range,
            const SCCadGeometryTolerance& tolerance)
        {
            SCGeometryCurveBoundsResult3d result{};
            if (!tolerance.IsValid() || !curve.SourceCurve())
            {
                result.evidence.reasons = SCGeometryFailureReason::InvalidInput;
                return result;
            }
            if (!range.IsValid() || range.min < curve.ParameterRange().min ||
                range.max > curve.ParameterRange().max)
            {
                result.evidence.reasons = SCGeometryFailureReason::InvalidParameterRange;
                return result;
            }
            result = Geometry::BoundsWithStatus(*curve.SourceCurve(), range, tolerance);
            if (result.state != SCGeometryOperationState::HasResult || !result.payloadValid ||
                !result.payload.coverageProven)
                return result;

            const SCBox3d sourceBox = result.payload.box;
            if (!sourceBox.IsValid())
            {
                result.state = SCGeometryOperationState::Unknown;
                result.payloadValid = false;
                result.evidence.reasons = SCGeometryFailureReason::NoProof;
                return result;
            }
            const SCPoint3d minimum = sourceBox.MinPoint();
            const SCPoint3d maximum = sourceBox.MaxPoint();
            SCBox3d transformedBox{};
            double arithmeticScale = 1.0;
            const auto& matrix = curve.Transform().linear;
            const auto& translation = curve.Transform().translation;
            for (int corner = 0; corner < 8; ++corner)
            {
                const SCPoint3d point{(corner & 1) ? maximum.x : minimum.x,
                                      (corner & 2) ? maximum.y : minimum.y,
                                      (corner & 4) ? maximum.z : minimum.z};
                const double rowScales[]{
                    std::abs(matrix.m00 * point.x) + std::abs(matrix.m01 * point.y) +
                        std::abs(matrix.m02 * point.z) + std::abs(translation.x),
                    std::abs(matrix.m10 * point.x) + std::abs(matrix.m11 * point.y) +
                        std::abs(matrix.m12 * point.z) + std::abs(translation.y),
                    std::abs(matrix.m20 * point.x) + std::abs(matrix.m21 * point.y) +
                        std::abs(matrix.m22 * point.z) + std::abs(translation.z)};
                for (double rowScale : rowScales)
                {
                    if (!std::isfinite(rowScale))
                    {
                        result.state = SCGeometryOperationState::Unknown;
                        result.payloadValid = false;
                        result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                        return result;
                    }
                    arithmeticScale = std::max(arithmeticScale, rowScale);
                }
                const SCPoint3d transformedPoint = curve.Transform().Apply(point);
                if (!transformedPoint.IsValid())
                {
                    result.state = SCGeometryOperationState::Unknown;
                    result.payloadValid = false;
                    result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                    return result;
                }
                transformedBox.ExpandToInclude(transformedPoint);
            }
            if (!transformedBox.IsValid())
            {
                result.state = SCGeometryOperationState::Unknown;
                result.payloadValid = false;
                result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                return result;
            }

            const SCPoint3d lower = transformedBox.MinPoint();
            const SCPoint3d upper = transformedBox.MaxPoint();
            const double padding = tolerance.geometry.boxPadding +
                128.0 * std::numeric_limits<double>::epsilon() * arithmeticScale;
            if (!std::isfinite(padding))
            {
                result.state = SCGeometryOperationState::Unknown;
                result.payloadValid = false;
                result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                return result;
            }
            const SCPoint3d paddedMinimum{
                std::nextafter(lower.x - padding, -std::numeric_limits<double>::infinity()),
                std::nextafter(lower.y - padding, -std::numeric_limits<double>::infinity()),
                std::nextafter(lower.z - padding, -std::numeric_limits<double>::infinity())};
            const SCPoint3d paddedMaximum{
                std::nextafter(upper.x + padding, std::numeric_limits<double>::infinity()),
                std::nextafter(upper.y + padding, std::numeric_limits<double>::infinity()),
                std::nextafter(upper.z + padding, std::numeric_limits<double>::infinity())};
            if (!paddedMinimum.IsValid() || !paddedMaximum.IsValid())
            {
                result.state = SCGeometryOperationState::Unknown;
                result.payloadValid = false;
                result.evidence.reasons = SCGeometryFailureReason::Unrepresentable;
                return result;
            }
            result.payload.box = SCBox3d::FromMinMax(paddedMinimum, paddedMaximum);
            result.payload.parameterRange = range;
            result.payload.quality = SCGeometryResultQuality::Conservative;
            result.payload.coverageProven = true;
            result.payload.maxError = 0.0;
            result.payload.maxErrorValid = true;
            result.payload.errorProven = true;
            result.evidence.region = SCGeometryEvidenceState::Verified;
            result.evidence.reasons = SCGeometryFailureReason::None;
            return result;
        }
    }

    SCGeometryCurveBoundsResult3d BoundsWithStatus(const ISCCurve3d& curve,
        const SCIntervald& range, const SCCadGeometryTolerance& tolerance)
    {
        SCGeometryCurveBoundsResult3d result{};
        result.evidence.reasons = SCGeometryFailureReason::UnsupportedCurve;
        if(!tolerance.IsValid())
        { result.evidence.reasons=SCGeometryFailureReason::InvalidInput;return result; }
        if(!range.IsValid())
        { result.evidence.reasons=SCGeometryFailureReason::InvalidParameterRange;return result; }
        if(range.min<curve.StartParameter()||range.max>curve.EndParameter())
        { result.evidence.reasons=SCGeometryFailureReason::InvalidParameterRange;return result; }
        if(!curve.IsValid(tolerance.geometry))
        {
            const ISCCurve3d* source=&curve;
            while(source)
            {
                if(const auto* transformed=dynamic_cast<const SCTransformedCurve3d*>(source))source=transformed->SourceCurve();
                else if(const auto* cad=dynamic_cast<const SCCadCurve3d*>(source))source=cad->SourceCurve();
                else break;
            }
            if(const auto* periodic=dynamic_cast<const SCNurbsCurve3d*>(source);periodic&&periodic->IsPeriodic())
            {
                const auto contract=periodic->ValidatePeriodicContract(tolerance);
                if(contract.state!=SCGeometryOperationState::HasResult||!contract.payloadValid)
                { result.state=contract.state;result.evidence.reasons=contract.evidence.reasons;return result; }
                if(!contract.payload.valid)
                { result.evidence.reasons=SCGeometryFailureReason::PeriodicContractInvalid;return result; }
            }
            result.evidence.reasons=SCGeometryFailureReason::InvalidInput;
            return result;
        }
        SCBox3d box{};
        if (range.min == range.max)
        {
            const auto point = curve.PointAt(range.min);
            if (!point.IsValid()) { result.state=SCGeometryOperationState::Unknown; result.evidence.reasons=SCGeometryFailureReason::Unrepresentable; return result; }
            box.ExpandToInclude(point);
        }
        else if (const auto* line = dynamic_cast<const SCLineCurve3d*>(&curve))
        {
            box.ExpandToInclude(line->PointAt(range.min)); box.ExpandToInclude(line->PointAt(range.max));
            result.payload.quality=SCGeometryResultQuality::Exact;
        }
        else if (const auto* conic = dynamic_cast<const SCAffineConic3d*>(&curve))
        {
            const auto c=conic->Center();const auto u=conic->AxisU();const auto v=conic->AxisV();
            const SCVector3d extent{std::hypot(u.x,v.x),std::hypot(u.y,v.y),std::hypot(u.z,v.z)};
            const SCPoint3d lo{c.x-extent.x,c.y-extent.y,c.z-extent.z};
            const SCPoint3d hi{c.x+extent.x,c.y+extent.y,c.z+extent.z};
            if(!lo.IsValid()||!hi.IsValid()){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result;}
            box=SCBox3d::FromMinMax(lo,hi);result.payload.quality=SCGeometryResultQuality::Conservative;
        }
        else if (const auto* nurbs = dynamic_cast<const SCNurbsCurve3d*>(&curve))
        {
            if(nurbs->IsPeriodic())
            {
                const auto contract=nurbs->ValidatePeriodicContract(tolerance);
                if(contract.state!=SCGeometryOperationState::HasResult||!contract.payloadValid)
                {result.state=contract.state;result.evidence.reasons=contract.evidence.reasons;return result;}
                if(!contract.payload.valid){result.evidence.reasons=SCGeometryFailureReason::PeriodicContractInvalid;return result;}
            }
            std::vector<double> breaks{range.min};
            const auto& knots=nurbs->Knots();
            for(std::size_t i=static_cast<std::size_t>(nurbs->Degree());i<nurbs->ControlPoints().size();++i)
                if(knots[i]>range.min&&knots[i]<range.max)breaks.push_back(knots[i]);
            breaks.push_back(range.max);
            std::sort(breaks.begin(),breaks.end());
            breaks.erase(std::unique(breaks.begin(),breaks.end()),breaks.end());
            for(std::size_t interval=1;interval<breaks.size();++interval)
            {
                const double first=breaks[interval-1],last=breaks[interval];
                const double middle=std::midpoint(first,last);
                std::size_t span=static_cast<std::size_t>(nurbs->Degree());
                for(;span<nurbs->ControlPoints().size();++span)
                    if(knots[span]<knots[span+1]&&middle>=knots[span]&&middle<=knots[span+1])break;
                if(span>=nurbs->ControlPoints().size())
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
                std::vector<Detail::HomogeneousNurbsControl> fullControls,restricted;
                double coordinateScale=1.0;
                if(!Detail::BezierControlsForNurbsSpan(*nurbs,span,fullControls,coordinateScale))
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
                const double knotSpan=knots[span+1]-knots[span];
                if(!Detail::RestrictNurbsBezierControls(fullControls,(first-knots[span])/knotSpan,
                                                         (last-knots[span])/knotSpan,restricted))
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::NoProof;return result; }
                double minimumWeight=1.0;
                for(const auto& control:restricted)minimumWeight=std::min(minimumWeight,control.weight);
                double roundoff=0.0;
                if(!Detail::NurbsBezierRoundoffBound(nurbs->Degree(),0,coordinateScale,minimumWeight,roundoff))
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result; }
                for(const auto& control:restricted)
                {
                    SCPoint3d point{};
                    if(!Detail::NurbsBezierControlPoint(control,coordinateScale,point))
                    { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result; }
                    const SCPoint3d lo{std::nextafter(point.x-roundoff,-std::numeric_limits<double>::infinity()),
                                       std::nextafter(point.y-roundoff,-std::numeric_limits<double>::infinity()),
                                       std::nextafter(point.z-roundoff,-std::numeric_limits<double>::infinity())};
                    const SCPoint3d hi{std::nextafter(point.x+roundoff,std::numeric_limits<double>::infinity()),
                                       std::nextafter(point.y+roundoff,std::numeric_limits<double>::infinity()),
                                       std::nextafter(point.z+roundoff,std::numeric_limits<double>::infinity())};
                    if(!lo.IsValid()||!hi.IsValid())
                    { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result; }
                    box.ExpandToInclude(lo);box.ExpandToInclude(hi);
                }
            }
            for(double parameter:breaks)
            {
                const auto point=curve.PointAt(parameter);
                if(!point.IsValid())
                { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result; }
                box.ExpandToInclude(point);
            }
            result.payload.quality=SCGeometryResultQuality::Conservative;
        }
        else if (const auto* cad=dynamic_cast<const SCCadCurve3d*>(&curve))
        {
            SCArcSegment3d arc{};
            if(cad->TryGetArcSegment(arc))
            {
                const double sourceSpan=cad->ParameterRange().max-cad->ParameterRange().min;
                const double u0=sourceSpan==0.0?0.0:(range.min-cad->StartParameter())/sourceSpan;
                const double u1=sourceSpan==0.0?0.0:(range.max-cad->StartParameter())/sourceSpan;
                const double sweep=arc.signedSweepRad*(u1-u0);
                const SCVector3d v=Cross(arc.unitNormal,arc.startRadialUnit);
                const auto pointAt=[&](double u){const double a=arc.signedSweepRad*u;return arc.center+(arc.startRadialUnit*std::cos(a)+v*std::sin(a))*arc.radius;};
                box.ExpandToInclude(pointAt(u0));box.ExpandToInclude(pointAt(u1));
                if(std::abs(sweep)>=2.0*std::numbers::pi)
                {
                    const SCVector3d extent{arc.radius*std::hypot(arc.startRadialUnit.x,v.x),arc.radius*std::hypot(arc.startRadialUnit.y,v.y),arc.radius*std::hypot(arc.startRadialUnit.z,v.z)};
                    box=SCBox3d::FromMinMax({arc.center.x-extent.x,arc.center.y-extent.y,arc.center.z-extent.z},{arc.center.x+extent.x,arc.center.y+extent.y,arc.center.z+extent.z});
                }
                else
                {
                    for(int axis=0;axis<3;++axis){const double r=axis==0?arc.startRadialUnit.x:(axis==1?arc.startRadialUnit.y:arc.startRadialUnit.z);const double q=axis==0?v.x:(axis==1?v.y:v.z);const double critical=std::atan2(q,r);for(double angle:{critical,critical+std::numbers::pi}){double directed=std::remainder(angle,2.0*std::numbers::pi);const double start=arc.signedSweepRad*u0;double delta=std::remainder(directed-start,2.0*std::numbers::pi);if(sweep>=0.0){if(delta<0.0)delta+=2.0*std::numbers::pi;if(delta<=sweep)box.ExpandToInclude(pointAt(u0+delta/arc.signedSweepRad));}else{if(delta>0.0)delta-=2.0*std::numbers::pi;if(delta>=sweep)box.ExpandToInclude(pointAt(u0+delta/arc.signedSweepRad));}}}
                }
                result.payload.quality=SCGeometryResultQuality::Conservative;
            }
            else if (cad->SourceCurve()) return BoundsWithStatus(*cad->SourceCurve(),range,tolerance);
        }
        else if (const auto* transformed = dynamic_cast<const SCTransformedCurve3d*>(&curve))
        {
            return TransformedCurveBoundsWithStatus(*transformed, range, tolerance);
        }
        if (!box.IsValid())
        { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::UnsupportedCurve;return result; }
        if(result.payload.quality!=SCGeometryResultQuality::Exact)
        {
            const auto lo=box.MinPoint();const auto hi=box.MaxPoint();
            const double scale=std::max({1.0,std::abs(lo.x),std::abs(lo.y),std::abs(lo.z),
                std::abs(hi.x),std::abs(hi.y),std::abs(hi.z)});
            const double rounding=128.0*std::numeric_limits<double>::epsilon()*scale;
            const SCPoint3d outwardMin{std::nextafter(lo.x-rounding,-std::numeric_limits<double>::infinity()),
                std::nextafter(lo.y-rounding,-std::numeric_limits<double>::infinity()),
                std::nextafter(lo.z-rounding,-std::numeric_limits<double>::infinity())};
            const SCPoint3d outwardMax{std::nextafter(hi.x+rounding,std::numeric_limits<double>::infinity()),
                std::nextafter(hi.y+rounding,std::numeric_limits<double>::infinity()),
                std::nextafter(hi.z+rounding,std::numeric_limits<double>::infinity())};
            if(!outwardMin.IsValid()||!outwardMax.IsValid())
            { result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result; }
            box=SCBox3d::FromMinMax(outwardMin,outwardMax);
        }
        if(tolerance.geometry.boxPadding>0.0 && result.payload.quality!=SCGeometryResultQuality::Exact)
        {
            const auto lo=box.MinPoint();const auto hi=box.MaxPoint();
            const SCPoint3d paddedMin{std::nextafter(lo.x-tolerance.geometry.boxPadding,-std::numeric_limits<double>::infinity()),std::nextafter(lo.y-tolerance.geometry.boxPadding,-std::numeric_limits<double>::infinity()),std::nextafter(lo.z-tolerance.geometry.boxPadding,-std::numeric_limits<double>::infinity())};
            const SCPoint3d paddedMax{std::nextafter(hi.x+tolerance.geometry.boxPadding,std::numeric_limits<double>::infinity()),std::nextafter(hi.y+tolerance.geometry.boxPadding,std::numeric_limits<double>::infinity()),std::nextafter(hi.z+tolerance.geometry.boxPadding,std::numeric_limits<double>::infinity())};
            if(!paddedMin.IsValid()||!paddedMax.IsValid()){result.state=SCGeometryOperationState::Unknown;result.evidence.reasons=SCGeometryFailureReason::Unrepresentable;return result;}
            box=SCBox3d::FromMinMax(paddedMin,paddedMax);
        }
        result.state=SCGeometryOperationState::HasResult;result.payloadValid=true;result.payload.box=box;
        result.payload.parameterRange=range;result.payload.maxError=0.0;result.payload.maxErrorValid=true;
        result.payload.errorProven=true;result.payload.coverageProven=true;
        result.evidence.region=SCGeometryEvidenceState::Verified;result.evidence.reasons=SCGeometryFailureReason::None;
        return result;
    }

    SCGeometryCurveBoundsResult3d SCTransformedCurve3d::BoundsWithStatus(
        const SCCadGeometryTolerance& tolerance) const
    {
        return TransformedCurveBoundsWithStatus(*this, ParameterRange(), tolerance);
    }

    SCBox3d Bounds(const ISCCurve3d& curve)
    {
        const auto result=BoundsWithStatus(curve,curve.ParameterRange());
        return result.state==SCGeometryOperationState::HasResult&&result.payloadValid?result.payload.box:SCBox3d{};
    }

    SCBox3d Bounds(const ISCSurface& surface)
    {
        return surface.Bounds();
    }

    SCBox3d Bounds(const SCCurveOnSurface& curveOnSurface)
    {
        return curveOnSurface.Bounds();
    }

    SCBox3d Bounds(const TriangleMesh& mesh)
    {
        return mesh.Bounds();
    }

    SCBox3d Bounds(const PolyhedronFace3d& face)
    {
        return face.Bounds();
    }

    SCBox3d Bounds(const PolyhedronBody& body)
    {
        return body.Bounds();
    }

    SCBox3d Bounds(const SCBrepVertex& vertex)
    {
        if (!vertex.IsValid())
        {
            return {};
        }

        return SCBox3d::FromMinMax(vertex.Point(), vertex.Point());
    }

    SCBox3d Bounds(const SCBrepEdge& edge)
    {
        return edge.Bounds();
    }

    SCBox3d Bounds(const SCBrepFace& face)
    {
        return face.Bounds();
    }

    SCBox3d Bounds(const SCBrepBody& body)
    {
        return body.Bounds();
    }
}  // namespace Geometry
