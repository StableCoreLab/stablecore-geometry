#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "Types/SCGeometryEvidence.h"
#include "Types/Geometry2d/SCPoint2.h"
#include "Types/Geometry2d/SCVector2.h"
#include "Types/Geometry3d/SCArcSegment3d.h"
#include "Types/Geometry3d/SCBox3.h"
#include "Types/Geometry3d/SCGeometryTypes3d.h"
#include "Types/Geometry3d/SCIntervald.h"
#include "Types/Geometry3d/SCPoint3.h"
#include "Types/Geometry3d/SCTransform3d.h"
#include "Types/Geometry3d/SCVector3.h"

namespace Geometry
{
    class ISCCurve3d;
    class SCAffineConic3d;
    class SCArcSegment2d;
    class SCNurbsCurve3d;

    struct GEOMETRY_API SCCadGeometryTolerance
    {
        SCGeometryTolerance3d geometry{};
        double unitLengthEpsilon{Geometry::kDefaultEpsilon};
        double relativeSingularValueEpsilon{1e-12};
        std::size_t maxSubdivisionDepth{32};
        std::size_t maxRootIsolationIterations{4096};
        std::size_t maxRootIsolationNodes{4096};

        [[nodiscard]] bool IsValid() const;
    };

    enum class SCGeometryResultQuality : std::uint8_t
    {
        Exact,
        Conservative,
        VerifiedApproximation,
        UnverifiedApproximation
    };

    struct GEOMETRY_API SCBulgeArcPayload3d
    {
        SCArcSegment3d arc{};
        SCVector3d axisU{};
        SCVector3d axisV{};
        double startAngle{0.0};
        SCIntervald parameterRange{0.0, 1.0};
    };

    struct GEOMETRY_API SCBulgeArcResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCBulgeArcPayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    struct GEOMETRY_API SCAffineConicEvaluationResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCCurveEval3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    struct GEOMETRY_API SCGeometryCurveBoundsPayload3d
    {
        SCBox3d box{};
        SCIntervald parameterRange{};
        SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
        double maxError{0.0};
        bool maxErrorValid{false};
        bool errorProven{false};
        bool coverageProven{false};
    };

    struct GEOMETRY_API SCGeometryCurveBoundsResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCGeometryCurveBoundsPayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    struct GEOMETRY_API SCCurveSample3d
    {
        double parameter{0.0};
        bool canonicalEndpoint{false};
        SCPoint3d point{};
    };

    struct GEOMETRY_API SCCurveSamplingOptions
    {
        bool repeatPeriodicStart{false};
    };

    struct GEOMETRY_API SCCurveSamplingPayload3d
    {
        std::vector<SCCurveSample3d> samples{};
        SCIntervald parameterRange{};
        SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
        double achievedError{0.0};
        bool achievedErrorValid{false};
        bool errorProven{false};
    };

    struct GEOMETRY_API SCCurveSamplingResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCCurveSamplingPayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    enum class SCCurveDepthBoundarySource : std::uint32_t
    {
        None = 0,
        SourceStart = 1u << 0,
        SourceEnd = 1u << 1,
        NearDepth = 1u << 2,
        FarDepth = 1u << 3,
        CoPlanarStart = 1u << 4,
        CoPlanarEnd = 1u << 5
    };

    [[nodiscard]] constexpr SCCurveDepthBoundarySource operator|(SCCurveDepthBoundarySource lhs,
                                                                  SCCurveDepthBoundarySource rhs) noexcept
    {
        return static_cast<SCCurveDepthBoundarySource>(static_cast<std::uint32_t>(lhs) |
                                                         static_cast<std::uint32_t>(rhs));
    }

    constexpr SCCurveDepthBoundarySource& operator|=(SCCurveDepthBoundarySource& lhs,
                                                      SCCurveDepthBoundarySource rhs) noexcept
    {
        lhs = lhs | rhs;
        return lhs;
    }

    [[nodiscard]] constexpr bool HasCurveDepthBoundarySource(
        SCCurveDepthBoundarySource value, SCCurveDepthBoundarySource flag) noexcept
    {
        return (static_cast<std::uint32_t>(value) & static_cast<std::uint32_t>(flag)) != 0;
    }

    struct GEOMETRY_API SCCurveDepthClipBoundary3d
    {
        double parameter{0.0};
        SCCurveDepthBoundarySource source{SCCurveDepthBoundarySource::None};
        double errorBound{0.0};
        bool errorBoundValid{false};
        bool verified{false};
    };

    struct GEOMETRY_API SCCurveDepthVisibleInterval3d
    {
        SCIntervald parameterRange{};
        std::optional<std::size_t> startBoundaryIndex{};
        std::optional<std::size_t> endBoundaryIndex{};
    };

    struct GEOMETRY_API SCCurveDepthClipPayload3d
    {
        std::vector<SCCurveDepthVisibleInterval3d> visibleIntervals{};
        std::vector<SCCurveDepthClipBoundary3d> boundaries{};
        SCGeometryResultQuality quality{SCGeometryResultQuality::Exact};
        std::vector<SCIntervald> uncertainParameterRanges{};
    };

    struct GEOMETRY_API SCTransformedCurvePayload3d
    {
        std::shared_ptr<const ISCCurve3d> curve{};
        SCIntervald parameterRange{};
    };

    struct GEOMETRY_API SCTransformedCurveEvaluationResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCCurveEval3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    struct GEOMETRY_API SCTransformCurveParameterRangeResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCTransformedCurvePayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    struct GEOMETRY_API SCCurveDepthClipResult3d
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCCurveDepthClipPayload3d payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    enum class SCCadGeometryValidationIssue : std::uint16_t
    {
        None,
        NonFinite,
        InvalidNormal,
        InvalidBasis,
        SingularTransform,
        IllConditionedTransform,
        Degenerate,
        InvalidParameterRange,
        InvalidKnot,
        InvalidWeight,
        PeriodicContractInvalid,
        InvalidTolerance
    };

    struct GEOMETRY_API SCCadGeometryValidationLocation
    {
        std::optional<std::size_t> objectIndex{};
        std::optional<std::size_t> subobjectIndex{};
        std::optional<std::size_t> coordinateIndex{};
        std::optional<std::size_t> controlPointIndex{};
        std::optional<std::size_t> knotIndex{};
        std::optional<std::size_t> weightIndex{};
        std::optional<double> parameter{};
    };

    struct GEOMETRY_API SCCadGeometryValidationPayload
    {
        bool valid{false};
        SCCadGeometryValidationIssue issue{SCCadGeometryValidationIssue::None};
        SCCadGeometryValidationLocation location{};
    };

    struct GEOMETRY_API SCCadGeometryValidationResult
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCCadGeometryValidationPayload payload{};
        SCGeometryEvidenceStatus evidence{};
    };

    struct GEOMETRY_API SCCadGeometryCapabilities
    {
        std::uint32_t algorithmVersion{1};
        bool bulgeToArc{false};
        bool boundsLineArcNurbs{false};
        bool boundsAffineConic{false};
        bool cadValidation{false};
        bool affineConicTransform{false};
        bool transformedCurveView{false};
        bool controlledSampling{false};
        bool periodicNurbsParameter{false};
        bool curveDepthClipping{false};
        bool curveCurveIntersection{false};
    };

    struct GEOMETRY_API SCNurbsParameterPayload
    {
        double inputParameter{0.0};
        double parameter{0.0};
        bool wrapped{false};
        bool canonicalEndpoint{false};
    };

    struct GEOMETRY_API SCNurbsParameterResult
    {
        SCGeometryOperationState state{SCGeometryOperationState::InvalidInput};
        bool payloadValid{false};
        SCNurbsParameterPayload payload{};
        SCGeometryEvidenceStatus evidence{};
    };
}




