#include "Core/CadGeometry.h"
#include "Core/Measure.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"

#include <gtest/gtest.h>
#include <numbers>
#include <cstdint>
#include <numeric>
#include <utility>
#include <vector>

namespace Geometry
{
    TEST(CurveDepthClipping3dTest, ClipsLineToClosedDepthSlab)
    {
        const SCLineCurve3d line({{0, 0, -1}, {0, 0, 2}}, {0, 1});
        const auto curve = SCCadCurve3d::FromLineCurve(line);
        const auto result = ClipCurveToDepthRangeWithStatus(
            curve, {0, 0, 0}, {0, 0, 1}, -0.5, 0.5);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.25);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 0.75);
        ASSERT_EQ(result.payload.boundaries.size(), 2u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, RetainsCoplanarSourceEndpoints)
    {
        const SCLineCurve3d line({{0, 0, 0}, {1, 0, 0}}, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromLineCurve(line), {0, 0, 0}, {0, 0, 1}, 0, 1);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        ASSERT_EQ(result.payload.boundaries.size(), 2u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::CoPlanarStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::CoPlanarEnd));
    }

    TEST(CurveDepthClipping3dTest, PreservesIsolatedPointWhenNearAndFarPlanesCoincide)
    {
        const SCLineCurve3d line({{0, 0, 0}, {0, 0, 1}}, {-1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromLineCurve(line), {0, 0, 0}, {0, 0, 1}, 0, 0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        const auto& interval = result.payload.visibleIntervals.front();
        EXPECT_DOUBLE_EQ(interval.parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(interval.parameterRange.max, 0.0);
        ASSERT_TRUE(interval.startBoundaryIndex.has_value());
        ASSERT_TRUE(interval.endBoundaryIndex.has_value());
        EXPECT_EQ(*interval.startBoundaryIndex, *interval.endBoundaryIndex);
        const auto source = result.payload.boundaries[*interval.startBoundaryIndex].source;
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::FarDepth));
    }

    TEST(CurveDepthClipping3dTest, UsesValidatedDepthDirectionWithoutRenormalizingIt)
    {
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.unitLengthEpsilon = 1e-8;
        const double directionZ = 1.0 + 5e-9;
        const SCLineCurve3d line({{0, 0, 0}, {0, 0, 1}}, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromLineCurve(line), {0, 0, 0}, {0, 0, directionZ}, 0, 1, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_LT(result.payload.visibleIntervals[0].parameterRange.max, 1.0);
        EXPECT_NEAR(result.payload.visibleIntervals[0].parameterRange.max, 1.0 / directionZ, 1e-15);
    }
    TEST(CurveDepthClipping3dTest, ClipsCircularArcAtBothDepthEvents)
    {
        const SCArcSegment3d arc{{0, 0, 0}, {0, 0, 1}, {1, 0, 0}, 1.0, std::numbers::pi};
        const auto curve = SCCadCurve3d::FromArcSegment(arc);
        const auto result = ClipCurveToDepthRangeWithStatus(
            curve, {0, 0, 0}, {0, 1, 0}, 0.5, 1.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_NEAR(result.payload.visibleIntervals[0].parameterRange.min, 1.0 / 6.0, 1e-14);
        EXPECT_NEAR(result.payload.visibleIntervals[0].parameterRange.max, 5.0 / 6.0, 1e-14);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[2].source,
                                                SCCurveDepthBoundarySource::NearDepth));
    }

    TEST(CurveDepthClipping3dTest, RetainsPeriodicConicSourceSeamEndpoints)
    {
        const SCAffineConic3d conic({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.0,
                                    2.0 * std::numbers::pi, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromAffineConic(conic), {0, 0, 0}, {0, 1, 0}, 0.0, 1.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.0);
        EXPECT_NEAR(result.payload.visibleIntervals[0].parameterRange.max, 0.5, 1e-14);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].parameterRange.min, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].parameterRange.max, 1.0);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries.front().source,
                                                SCCurveDepthBoundarySource::SourceStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries.back().source,
                                                SCCurveDepthBoundarySource::SourceEnd));
    }

    TEST(CurveDepthClipping3dTest, AppliesConicStartPhaseOnce)
    {
        const SCAffineConic3d conic({0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                    std::numbers::pi / 2.0, 2.0 * std::numbers::pi, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromAffineConic(conic), {0, 0, 0}, {0, 1, 0}, 0.0, 1.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.0);
        EXPECT_NEAR(result.payload.visibleIntervals[0].parameterRange.max, 0.25, 1e-14);
        EXPECT_NEAR(result.payload.visibleIntervals[1].parameterRange.min, 0.75, 1e-14);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].parameterRange.max, 1.0);
    }

    TEST(CurveDepthClipping3dTest, ZeroLengthSourceRangeRetainsAllCoincidentSources)
    {
        const SCLineCurve3d line({{0, 0, 0}, {0, 0, 1}}, {0, 0});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromLineCurve(line), {0, 0, 0}, {0, 0, 1}, 0, 0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        ASSERT_EQ(result.payload.boundaries.size(), 1u);
        const auto source = result.payload.boundaries.front().source;
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::SourceStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::SourceEnd));
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::FarDepth));
    }

    TEST(CurveDepthClipping3dTest, RejectsDiscontinuousDegreeOneNurbsWithoutChangingItsValidity)
    {
        const SCNurbsCurve3d nurbs(1, {{0, 0, 0}, {1, 0, 0}, {1, 0, 2}, {2, 0, 2}},
                                    {0, 0, 0.5, 0.5, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::UnsupportedCurve));
        EXPECT_FALSE(HasGeometryFailureReason(result.evidence.reasons,
                                              SCGeometryFailureReason::NoProof));
    }

    TEST(CurveDepthClipping3dTest, RejectsDiscontinuousHigherDegreeNurbsAtFullMultiplicityKnot)
    {
        const SCNurbsCurve3d nurbs(2,
            {{0, 0, 0}, {0.5, 0, 0}, {1, 0, 0}, {1, 0, 2}, {1.5, 0, 2}, {2, 0, 2}},
            {0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::UnsupportedCurve));
    }

    TEST(CurveDepthClipping3dTest, AcceptsContinuousHigherDegreeNurbsAtFullMultiplicityKnot)
    {
        const SCNurbsCurve3d nurbs(2,
            {{0, 0, 0}, {0.5, 0, 0}, {1, 0, 0}, {1, 0, 0}, {1.5, 0, 1}, {2, 0, 2}},
            {0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 0.75);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, PreservesExactQuadraticNurbsRootAtFullMultiplicityKnot)
    {
        const SCNurbsCurve3d nurbs(2,
            {{0, 0, -1}, {0.5, 0, -0.5}, {1, 0, 0}, {1, 0, 0}, {1.5, 0, 0.5}, {2, 0, 1}},
            {0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 0.5);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        ASSERT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex, 1u);
        EXPECT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex,
                  result.payload.visibleIntervals[0].endBoundaryIndex);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, PreservesExactQuadraticNurbsRootAtC0InternalKnot)
    {
        const SCNurbsCurve3d nurbs(2,
            {{0, 0, -1}, {0.5, 0, -0.5}, {1, 0, 0}, {1.5, 0, 0.5}, {2, 0, 1}},
            {0, 0, 0, 0.5, 0.5, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 0.5);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        ASSERT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex, 1u);
        EXPECT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex,
                  result.payload.visibleIntervals[0].endBoundaryIndex);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));
    }

    TEST(CurveDepthClipping3dTest, HandlesMixedCoplanarAndNonCoplanarHigherDegreeSpans)
    {
        const SCNurbsCurve3d nurbs(2,
            {{0, 0, 0}, {0.5, 0, 0}, {1, 0, 0}, {1.5, 0, 0.5}, {2, 0, 2}},
            {0, 0, 0, 0.5, 0.5, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 3.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.max, 1.0);
        const auto coplanarEnd = std::find_if(result.payload.boundaries.begin(), result.payload.boundaries.end(),
            [](const auto& boundary) { return boundary.parameter == 0.5; });
        ASSERT_NE(coplanarEnd, result.payload.boundaries.end());
        EXPECT_TRUE(HasCurveDepthBoundarySource(coplanarEnd->source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(coplanarEnd->source,
                                                SCCurveDepthBoundarySource::CoPlanarEnd));
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }
    TEST(CurveDepthClipping3dTest, RejectsNurbsKnotMultiplicityBeyondDegreePlusOne)
    {
        const SCNurbsCurve3d nurbs(1, {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}},
                                    {0, 0.5, 0.5, 0.5, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, -1, 1);

        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::InvalidKnot));
    }

    TEST(CurveDepthClipping3dTest, PreservesExactDegreeOneNurbsRootAtInternalKnot)
    {
        const SCNurbsCurve3d nurbs(1, {{0, 0, -1}, {1, 0, 0}, {2, 0, 1}},
                                    {0, 0, 0.5, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 0.5);
        ASSERT_EQ(result.payload.boundaries.size(), 1u);
        EXPECT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex, 0u);
        EXPECT_EQ(result.payload.visibleIntervals[0].endBoundaryIndex, 0u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, ClipsContinuousDegreeOneNurbsAcrossRepeatedKnot)
    {
        const SCNurbsCurve3d nurbs(1, {{0, 0, 0}, {1, 0, 0}, {1, 0, 0}, {2, 0, 2}},
                                    {0, 0, 0.5, 0.5, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, 0.0);
        EXPECT_NEAR(result.payload.visibleIntervals.front().parameterRange.max, 0.75, 1e-14);
    }

    TEST(CurveDepthClipping3dTest, PreservesEntireHighDegreeNurbsSpanCoplanarWithCoincidentPlanes)
    {
        const SCNurbsCurve3d nurbs(3, {{0, 0, 0}, {1, 2, 0}, {2, -1, 0}, {3, 0, 0}},
                                    {0, 0, 0, 0, 1, 1, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 1.0);
        ASSERT_EQ(result.payload.boundaries.size(), 2u);
        EXPECT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex, 0u);
        EXPECT_EQ(result.payload.visibleIntervals[0].endBoundaryIndex, 1u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::CoPlanarStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::CoPlanarEnd));
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, CertifiesEntirelyVisibleHigherDegreeNurbsFromConservativeBounds)
    {
        const SCNurbsCurve3d nurbs(2, {{0, 0, 0.5}, {1, 2, 0.5}, {2, 0, 0.5}},
                                    {0, 0, 0, 1, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.max, 1.0);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, ProvesEntirelyInvisibleHigherDegreeNurbsFromConservativeBounds)
    {
        const SCNurbsCurve3d nurbs(2, {{0, 0, 2}, {1, 2, 2}, {2, 0, 2}},
                                    {0, 0, 0, 1, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

        TEST(CurveDepthClipping3dTest, PreservesCloseHigherDegreeRootsAsDistinctEvents)
    {
        const double a = 0.5;
        const double b = a + std::ldexp(1.0, -20);
        const double first = a * b;
        const double middle = first - (a + b) * 0.5;
        const double last = 1.0 - a - b + first;
        const SCNurbsCurve3d nurbs(2, {{0, 0, first}, {0.5, 0, middle}, {1, 0, last}},
                                    {0, 0, 0, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = std::ldexp(1.0, -19);
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, -1, 0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, a);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.max, b);
        ASSERT_EQ(result.payload.boundaries.size(), 4u);
        EXPECT_DOUBLE_EQ(result.payload.boundaries[1].parameter, a);
        EXPECT_DOUBLE_EQ(result.payload.boundaries[2].parameter, b);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }
TEST(CurveDepthClipping3dTest, ProducesVerifiedApproximationForHigherDegreeNurbsSimpleCrossings)
    {
        const SCNurbsCurve3d nurbs(2, {{0, 0, 0}, {1, 2, 1}, {2, 0, 0}},
                                    {0, 0, 0, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.distanceEpsilon = 1e-8;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.4, 0.6, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 2u);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_LT(result.payload.uncertainParameterRanges[0].max,
                  result.payload.uncertainParameterRanges[1].min);
        EXPECT_LE(result.payload.uncertainParameterRanges[0].Length(),
                  2.0 * tolerance.geometry.parameterEpsilon);
        EXPECT_LE(result.payload.uncertainParameterRanges[1].Length(),
                  2.0 * tolerance.geometry.parameterEpsilon);
        const auto& visible = result.payload.visibleIntervals.front();
        ASSERT_TRUE(visible.startBoundaryIndex.has_value());
        ASSERT_TRUE(visible.endBoundaryIndex.has_value());
        EXPECT_LT(*visible.startBoundaryIndex, result.payload.boundaries.size());
        EXPECT_LT(*visible.endBoundaryIndex, result.payload.boundaries.size());
        EXPECT_GT(visible.parameterRange.min, 0.0);
        EXPECT_LT(visible.parameterRange.max, 1.0);
        EXPECT_TRUE(result.payload.boundaries[*visible.startBoundaryIndex].verified);
        EXPECT_TRUE(result.payload.boundaries[*visible.endBoundaryIndex].verified);
        EXPECT_TRUE(HasCurveDepthBoundarySource(
            result.payload.boundaries[*visible.startBoundaryIndex].source,
            SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(
            result.payload.boundaries[*visible.endBoundaryIndex].source,
            SCCurveDepthBoundarySource::NearDepth));
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, IsolatesRationalHigherDegreeDepthEventsAcrossBothPlanes)
    {
        const SCNurbsCurve3d nurbs(2, {{0,0,0},{0,0,1},{0,0,0}},
                                   {0,0,0,1,1,1}, {1,2,1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.distanceEpsilon = 1e-8;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0,0,0}, {0,0,1}, 0.25, 0.4, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 4u);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
        for (std::size_t index = 1; index < result.payload.uncertainParameterRanges.size(); ++index)
            EXPECT_LT(result.payload.uncertainParameterRanges[index - 1].max,
                      result.payload.uncertainParameterRanges[index].min);
        EXPECT_LT(result.payload.visibleIntervals[0].parameterRange.max,
                  result.payload.visibleIntervals[1].parameterRange.min);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, DoesNotMergeDistinctDepthRootsInsideOneParameterTolerance)
    {
        const SCNurbsCurve3d nurbs(2, {{0,0,0},{0,0,0.5},{0,0,1}},
                                   {0,0,0,1,1,1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-3;
        tolerance.geometry.distanceEpsilon = 1e-2;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0,0,0}, {0,0,1}, 0.5001, 0.5002, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

        TEST(CurveDepthClipping3dTest, PreservesVisibleIntervalBetweenCloseRepeatedPlaneEvents)
    {
        const double firstRoot = 0.5;
        const double secondRoot = firstRoot + std::ldexp(1.0, -20);
        const double controlStart = firstRoot * secondRoot;
        const double controlMiddle = controlStart - (firstRoot + secondRoot) * 0.5;
        const double controlEnd = (1.0 - firstRoot) * (1.0 - secondRoot);
        const SCNurbsCurve3d nurbs(2,
            {{0, 0, controlStart}, {0, 0, controlMiddle}, {0, 0, controlEnd}},
            {0, 0, 0, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = std::ldexp(1.0, -19);
        tolerance.geometry.distanceEpsilon = 1e-3;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, -1.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, firstRoot);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.max, secondRoot);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }
TEST(CurveDepthClipping3dTest, IsolatedNonExactRootRemainsAnUncertainResultNotNoResult)
    {
        const SCNurbsCurve3d nurbs(2, {{0, 0, 1}, {0, 0, 2}, {0, 0, 4}},
                                    {1, 1, 1, 2, 2, 2});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-6;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 2.0, 2.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << "failure reasons=" << static_cast<std::uint32_t>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        EXPECT_LE(result.payload.uncertainParameterRanges[0].min, std::sqrt(2.0));
        EXPECT_GE(result.payload.uncertainParameterRanges[0].max, std::sqrt(2.0));
        const auto& rootBoundary = result.payload.boundaries[1];
        EXPECT_TRUE(rootBoundary.errorBoundValid);
        EXPECT_TRUE(rootBoundary.verified);
        EXPECT_LE(rootBoundary.errorBound, tolerance.geometry.parameterEpsilon);
        const auto bounds = BoundsWithStatus(nurbs, result.payload.uncertainParameterRanges[0], tolerance);
        ASSERT_EQ(bounds.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(bounds.payloadValid);
        ASSERT_TRUE(bounds.payload.coverageProven);
        const auto& minimum = bounds.payload.box.MinPoint();
        const auto& maximum = bounds.payload.box.MaxPoint();
        EXPECT_LE(std::hypot(maximum.x - minimum.x, maximum.y - minimum.y,
                             maximum.z - minimum.z), tolerance.geometry.distanceEpsilon);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, IsolatesNonDyadicRepeatedRationalQuarticBezierRoot)
    {
        const SCNurbsCurve3d nurbs(4,
            {{0, 0, 9.0 / 64.0}, {0, 0, 9.0 / 128.0},
             {0, 0, 1.0 / 256.0}, {0, 0, -15.0 / 128.0}, {0, 0, 25.0 / 64.0}},
            {0, 0, 0, 0, 0, 1, 1, 1, 1, 1}, {1, 2, 4, 2, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-6;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << "failure reasons=" << static_cast<std::uint32_t>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
        const auto& band = result.payload.uncertainParameterRanges.front();
        EXPECT_LE(band.min, std::sqrt(3.0 / 8.0));
        EXPECT_GE(band.max, std::sqrt(3.0 / 8.0));
        EXPECT_LE(band.Length(), 2.0 * tolerance.geometry.parameterEpsilon);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        EXPECT_TRUE(result.payload.boundaries[1].verified);
        EXPECT_LE(result.payload.boundaries[1].errorBound,
                  tolerance.geometry.parameterEpsilon);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, IsolatesGeneralQuarticRepeatedRationalBezierRoot)
    {
        const SCNurbsCurve3d nurbs(4,
            {{0, 0, 1.0 / 4.0}, {0, 0, 0.0}, {0, 0, -1.0 / 4.0},
             {0, 0, 0.0}, {0, 0, 9.0 / 4.0}},
            {0, 0, 0, 0, 0, 1, 1, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-6;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << "failure reasons=" << static_cast<std::uint32_t>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
        const auto& band = result.payload.uncertainParameterRanges.front();
        const double root = (std::sqrt(3.0) - 1.0) * 0.5;
        EXPECT_LE(band.min, root);
        EXPECT_GE(band.max, root);
        EXPECT_LE(band.Length(), 2.0 * tolerance.geometry.parameterEpsilon);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, IsolatesGeneralCubicRepeatedTangenciesThroughDegreeFortyFour)
    {
        const SCNurbsCurve3d nurbs(17,
            {{0, 0, 680680}, {0, 0, 560560}, {0, 0, 440440}, {0, 0, 324324},
             {0, 0, 216216}, {0, 0, 120120}, {0, 0, 40040}, {0, 0, -20020},
             {0, 0, -56056}, {0, 0, -64064}, {0, 0, -40040}, {0, 0, 20020},
             {0, 0, 120120}, {0, 0, 264264}, {0, 0, 456456}, {0, 0, 700700},
             {0, 0, 1001000}, {0, 0, 1361360}},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
             1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-6;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << "failure reasons=" << static_cast<std::uint32_t>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.max, 0.5);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);

        const auto binomial = [](std::uint64_t n, std::uint64_t k)
        {
            k = std::min(k, n - k);
            std::uint64_t value = 1;
            for (std::uint64_t index = 1; index <= k; ++index)
                value = value * (n - k + index) / index;
            return value;
        };
        const std::int64_t powerCoefficients[]{1, -3, 0, 4};
        for (int degree = 18; degree <= 44; ++degree)
        {
            SCOPED_TRACE(degree);
            std::uint64_t commonDenominator = 1;
            for (int power = 0; power <= degree; ++power)
                commonDenominator = std::lcm(commonDenominator,
                    binomial(static_cast<std::uint64_t>(degree), static_cast<std::uint64_t>(power)));
            std::vector<std::int64_t> integerDepths;
            integerDepths.reserve(static_cast<std::size_t>(degree + 1));
            std::int64_t commonFactor = 0;
            for (int index = 0; index <= degree; ++index)
            {
                std::int64_t depth = 0;
                for (int power = 0; power <= std::min(index, 3); ++power)
                {
                    const auto factor = binomial(static_cast<std::uint64_t>(index),
                                                 static_cast<std::uint64_t>(power)) *
                        (commonDenominator / binomial(static_cast<std::uint64_t>(degree),
                                                      static_cast<std::uint64_t>(power)));
                    depth += powerCoefficients[power] * static_cast<std::int64_t>(factor);
                }
                integerDepths.push_back(depth);
                commonFactor = std::gcd(commonFactor, std::abs(depth));
            }
            ASSERT_NE(commonFactor, 0);
            std::vector<SCPoint3d> controls;
            controls.reserve(integerDepths.size());
            for (const auto depth : integerDepths)
                controls.emplace_back(0.0, 0.0, static_cast<double>(depth / commonFactor));
            std::vector<double> knots(static_cast<std::size_t>(degree + 1), 0.0);
            knots.insert(knots.end(), static_cast<std::size_t>(degree + 1), 1.0);
            const SCNurbsCurve3d elevated(degree, std::move(controls), std::move(knots));
            ASSERT_TRUE(elevated.IsValid());
            const auto elevatedResult = ClipCurveToDepthRangeWithStatus(
                SCCadCurve3d::FromNurbs(elevated), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);
            ASSERT_EQ(elevatedResult.state, SCGeometryOperationState::HasResult)
                << "failure reasons=" << static_cast<std::uint32_t>(elevatedResult.evidence.reasons);
            ASSERT_TRUE(elevatedResult.payloadValid);
            EXPECT_EQ(elevatedResult.payload.quality, SCGeometryResultQuality::Exact);
            ASSERT_EQ(elevatedResult.payload.visibleIntervals.size(), 1u);
            EXPECT_DOUBLE_EQ(elevatedResult.payload.visibleIntervals.front().parameterRange.min, 0.5);
            EXPECT_DOUBLE_EQ(elevatedResult.payload.visibleIntervals.front().parameterRange.max, 0.5);
            EXPECT_TRUE(elevatedResult.payload.uncertainParameterRanges.empty());
        }
    }

    TEST(CurveDepthClipping3dTest, IsolatesHighDegreeElevatedNonDyadicCubicRepeatedRoot)
    {
        const SCNurbsCurve3d nurbs(17,
            {{0, 0, 680}, {0, 0, 480}, {0, 0, 295}, {0, 0, 134},
             {0, 0, 6}, {0, 0, -80}, {0, 0, -115}, {0, 0, -90},
             {0, 0, 4}, {0, 0, 176}, {0, 0, 435}, {0, 0, 790},
             {0, 0, 1250}, {0, 0, 1824}, {0, 0, 2521}, {0, 0, 3350},
             {0, 0, 4320}, {0, 0, 5440}},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
             1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-3;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << "failure reasons=" << static_cast<std::uint32_t>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
        const auto& band = result.payload.uncertainParameterRanges.front();
        EXPECT_LE(band.min, 1.0 / 3.0);
        EXPECT_GE(band.max, 1.0 / 3.0);
        EXPECT_LE(band.Length(), 2.0 * tolerance.geometry.parameterEpsilon);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);

        auto strictSpatialTolerance = tolerance;
        strictSpatialTolerance.geometry.distanceEpsilon = 1e-4;
        const auto strictSpatialResult = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1},
            0.0, 0.0, strictSpatialTolerance);
        EXPECT_EQ(strictSpatialResult.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(strictSpatialResult.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(strictSpatialResult.evidence.reasons,
                                             SCGeometryFailureReason::NoProof));
    }

    TEST(CurveDepthClipping3dTest, IsolatesElevatedNonDyadicCubicRootsThroughDegreeFortyFourAndFailsClosedAbove)
    {
        const auto binomial = [](std::uint64_t n, std::uint64_t k)
        {
            k = std::min(k, n - k);
            std::uint64_t value = 1;
            for (std::uint64_t index = 1; index <= k; ++index)
                value = value * (n - k + index) / index;
            return value;
        };
        // (3t - 1)^2 (t + 1) has one non-dyadic double root in [0,1].
        const std::int64_t powerCoefficients[]{1, -5, 3, 9};
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-3;

        for (int degree = 24; degree <= 45; ++degree)
        {
            SCOPED_TRACE(degree);
            std::uint64_t commonDenominator = 1;
            for (int power = 0; power <= degree; ++power)
                commonDenominator = std::lcm(commonDenominator,
                    binomial(static_cast<std::uint64_t>(degree), static_cast<std::uint64_t>(power)));
            std::vector<std::int64_t> integerDepths;
            integerDepths.reserve(static_cast<std::size_t>(degree + 1));
            std::int64_t commonFactor = 0;
            for (int index = 0; index <= degree; ++index)
            {
                std::int64_t depth = 0;
                for (int power = 0; power <= std::min(index, 3); ++power)
                {
                    const auto factor = binomial(static_cast<std::uint64_t>(index),
                                                 static_cast<std::uint64_t>(power)) *
                        (commonDenominator / binomial(static_cast<std::uint64_t>(degree),
                                                      static_cast<std::uint64_t>(power)));
                    depth += powerCoefficients[power] * static_cast<std::int64_t>(factor);
                }
                integerDepths.push_back(depth);
                commonFactor = std::gcd(commonFactor, std::abs(depth));
            }
            ASSERT_NE(commonFactor, 0);
            std::vector<SCPoint3d> controls;
            controls.reserve(integerDepths.size());
            for (const auto depth : integerDepths)
            {
                // Binary scaling preserves the exact double root while keeping endpoint
                // evaluation error within the requested spatial enclosure.
                controls.emplace_back(0.0, 0.0,
                    static_cast<double>(depth / commonFactor) / 1099511627776.0);
            }
            std::vector<double> knots(static_cast<std::size_t>(degree + 1), 0.0);
            knots.insert(knots.end(), static_cast<std::size_t>(degree + 1), 1.0);
            const SCNurbsCurve3d elevated(degree, std::move(controls), std::move(knots));
            ASSERT_TRUE(elevated.IsValid());

            const auto result = ClipCurveToDepthRangeWithStatus(
                SCCadCurve3d::FromNurbs(elevated), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);
            if (degree > 44)
            {
                EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
                EXPECT_FALSE(result.payloadValid);
                EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                                     SCGeometryFailureReason::NoProof));
                continue;
            }
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
                << "degree=" << degree << " failure reasons="
                << static_cast<std::uint32_t>(result.evidence.reasons);
            ASSERT_TRUE(result.payloadValid);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
            EXPECT_TRUE(result.payload.visibleIntervals.empty());
            ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
            const auto& band = result.payload.uncertainParameterRanges.front();
            EXPECT_LE(band.min, 1.0 / 3.0);
            EXPECT_GE(band.max, 1.0 / 3.0);
            EXPECT_LE(band.Length(), 2.0 * tolerance.geometry.parameterEpsilon);
            EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
        }
    }

    TEST(CurveDepthClipping3dTest, IsolatesRepeatedRootOnMultiSpanDegreeFourNurbs)
    {
        const SCNurbsCurve3d nurbs(4,
            {{0, 0, 1.0 / 4.0}, {0, 0, 0.0}, {0, 0, -1.0 / 4.0},
             {0, 0, 0.0}, {0, 0, 9.0 / 4.0}, {0, 0, 9.0 / 4.0},
             {0, 0, 9.0 / 4.0}, {0, 0, 9.0 / 4.0}, {0, 0, 9.0 / 4.0}},
            {0, 0, 0, 0, 0, 0.5, 0.5, 0.5, 0.5, 1, 1, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-6;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << "failure reasons=" << static_cast<std::uint32_t>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
        const auto& band = result.payload.uncertainParameterRanges.front();
        const double root = 0.5 * (std::sqrt(3.0) - 1.0) * 0.5;
        EXPECT_LE(band.min, root);
        EXPECT_GE(band.max, root);
        EXPECT_LE(band.Length(), 2.0 * tolerance.geometry.parameterEpsilon);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, IsolatesGeneralQuarticRootWithMultiplicityFour)
    {
        const SCNurbsCurve3d nurbs(4,
            {{0, 0, 1.0 / 16.0}, {0, 0, -1.0 / 16.0}, {0, 0, 1.0 / 16.0},
             {0, 0, -1.0 / 16.0}, {0, 0, 1.0 / 16.0}},
            {0, 0, 0, 0, 0, 1, 1, 1, 1, 1});

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 0.5);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, GeneralRepeatedRootIsolationHonorsTotalBudget)
    {
        const SCNurbsCurve3d nurbs(4,
            {{0, 0, 1.0 / 4.0}, {0, 0, 0.0}, {0, 0, -1.0 / 4.0},
             {0, 0, 0.0}, {0, 0, 9.0 / 4.0}},
            {0, 0, 0, 0, 0, 1, 1, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-6;
        tolerance.maxRootIsolationIterations = 8;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::SearchIncomplete));
    }

    TEST(CurveDepthClipping3dTest, RejectsQuarticRepeatedRootOutsideSourceDomain)
    {
        const SCNurbsCurve3d nurbs(4,
            {{0, 0, 9.0 / 4.0}, {0, 0, 9.0 / 4.0}, {0, 0, 7.0 / 4.0},
             {0, 0, 3.0 / 4.0}, {0, 0, 1.0 / 4.0}},
            {0, 0, 0, 0, 0, 1, 1, 1, 1, 1});

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, NonDyadicRepeatedQuarticRootHonorsIsolationBudget)
    {
        const SCNurbsCurve3d nurbs(4,
            {{0, 0, 9.0 / 64.0}, {0, 0, 9.0 / 128.0},
             {0, 0, 1.0 / 256.0}, {0, 0, -15.0 / 128.0}, {0, 0, 25.0 / 64.0}},
            {0, 0, 0, 0, 0, 1, 1, 1, 1, 1}, {1, 2, 4, 2, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-6;
        tolerance.maxRootIsolationIterations = 8;

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::SearchIncomplete));
    }

    TEST(CurveDepthClipping3dTest, PreservesExactHigherDegreeNurbsSourceEndpointEvents)
    {
        const SCNurbsCurve3d startsOnPlane(2, {{0, 0, 0}, {0, 0, 0.5}, {0, 0, 1}},
                                              {0, 0, 0, 1, 1, 1});
        const auto startResult = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(startsOnPlane), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);
        ASSERT_EQ(startResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(startResult.payloadValid);
        EXPECT_EQ(startResult.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(startResult.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(startResult.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(startResult.payload.visibleIntervals[0].parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(startResult.payload.visibleIntervals[0].parameterRange.max, 0.0);
        ASSERT_EQ(startResult.payload.visibleIntervals[0].startBoundaryIndex, 0u);
        EXPECT_EQ(startResult.payload.visibleIntervals[0].startBoundaryIndex,
                  startResult.payload.visibleIntervals[0].endBoundaryIndex);
        ASSERT_EQ(startResult.payload.boundaries.size(), 2u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(startResult.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::SourceStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(startResult.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(startResult.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::FarDepth));

        const SCNurbsCurve3d endsOnPlane(2, {{0, 0, 1}, {0, 0, 0.5}, {0, 0, 0}},
                                            {0, 0, 0, 1, 1, 1});
        const auto endResult = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(endsOnPlane), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);
        ASSERT_EQ(endResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(endResult.payloadValid);
        EXPECT_EQ(endResult.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(endResult.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(endResult.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(endResult.payload.visibleIntervals[0].parameterRange.min, 1.0);
        EXPECT_DOUBLE_EQ(endResult.payload.visibleIntervals[0].parameterRange.max, 1.0);
        ASSERT_EQ(endResult.payload.visibleIntervals[0].startBoundaryIndex, 1u);
        EXPECT_EQ(endResult.payload.visibleIntervals[0].startBoundaryIndex,
                  endResult.payload.visibleIntervals[0].endBoundaryIndex);
        ASSERT_EQ(endResult.payload.boundaries.size(), 2u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(endResult.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::SourceEnd));
        EXPECT_TRUE(HasCurveDepthBoundarySource(endResult.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(endResult.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));

        const SCNurbsCurve3d nonClamped(2,
            {{0, 0, -0.5}, {0, 0, 0.5}, {0, 0, 1.5}, {0, 0, 2.5}, {0, 0, 3.5}},
            {0, 1, 2, 3, 4, 5, 6, 7});
        ASSERT_TRUE(nonClamped.IsValid());
        EXPECT_DOUBLE_EQ(nonClamped.StartParameter(), 2.0);
        EXPECT_DOUBLE_EQ(nonClamped.EndParameter(), 5.0);
        const auto nonClampedResult = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nonClamped), {0, 0, 0}, {0, 0, 1}, 0.0, 1.0);
        ASSERT_EQ(nonClampedResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nonClampedResult.payloadValid);
        EXPECT_EQ(nonClampedResult.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(nonClampedResult.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(nonClampedResult.payload.visibleIntervals[0].parameterRange.min, 2.0);
        EXPECT_DOUBLE_EQ(nonClampedResult.payload.visibleIntervals[0].parameterRange.max, 3.0);
        EXPECT_TRUE(HasCurveDepthBoundarySource(nonClampedResult.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::SourceStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(nonClampedResult.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::NearDepth));
    }

    TEST(CurveDepthClipping3dTest, IsolatesExactQuadraticNurbsTangencyAsAnExactPoint)
    {
        const SCNurbsCurve3d tangent(2, {{0, 0, 0.25}, {0, 0, -0.25}, {0, 0, 0.25}},
                                      {2, 2, 2, 4, 4, 4});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 0.0;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(tangent), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 3.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 3.0);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        ASSERT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex, 1u);
        EXPECT_EQ(result.payload.visibleIntervals[0].startBoundaryIndex,
                  result.payload.visibleIntervals[0].endBoundaryIndex);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, IsolatesRationalQuadraticNurbsTangencyAsAnExactPoint)
    {
        const SCNurbsCurve3d tangent(2, {{0, 0, 0.25}, {0, 0, -0.125}, {0, 0, 0.25}},
                                      {0, 0, 0, 1, 1, 1}, {1.0, 2.0, 1.0});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(tangent), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 0.5);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, KeepsNonRepresentableQuadraticTangencyInsideVerifiedBand)
    {
        const SCNurbsCurve3d tangent(2, {{0, 0, 1}, {0, 0, -2}, {0, 0, 4}},
                                      {0, 0, 0, 1, 1, 1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.parameterEpsilon = 1e-6;
        tolerance.geometry.distanceEpsilon = 1e-5;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(tangent), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        EXPECT_LE(result.payload.uncertainParameterRanges[0].min, 1.0 / 3.0);
        EXPECT_GE(result.payload.uncertainParameterRanges[0].max, 1.0 / 3.0);
        EXPECT_TRUE(result.payload.boundaries[1].errorBoundValid);
        EXPECT_TRUE(result.payload.boundaries[1].verified);
        EXPECT_LE(result.payload.boundaries[1].errorBound, tolerance.geometry.parameterEpsilon);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);

        auto exactOnlyTolerance = tolerance;
        exactOnlyTolerance.geometry.parameterEpsilon = 0.0;
        const auto exactOnly = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(tangent), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, exactOnlyTolerance);
        EXPECT_EQ(exactOnly.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(exactOnly.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(exactOnly.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(CurveDepthClipping3dTest, IsolatesExactCubicNurbsTangencyAtDyadicSplit)
    {
        const SCNurbsCurve3d nurbs(3,
            {{0, 0, 0.25}, {1, 0, 0.0}, {2, 0, -0.25}, {3, 0, 0.5}},
            {0, 0, 0, 0, 1, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.max, 0.5);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        EXPECT_DOUBLE_EQ(result.payload.boundaries[1].parameter, 0.5);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }
    TEST(CurveDepthClipping3dTest, IsolatesExactDegreeElevatedTangenciesThroughDegreeFortyFour)
    {
        const SCNurbsCurve3d nurbs(3,
            {{0, 0, 3}, {1, 0, -1}, {2, 0, -1}, {3, 0, 3}},
            {0, 0, 0, 0, 1, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.max, 0.5);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        EXPECT_DOUBLE_EQ(result.payload.boundaries[1].parameter, 0.5);
        EXPECT_TRUE(result.payload.boundaries[1].errorBoundValid);
        EXPECT_DOUBLE_EQ(result.payload.boundaries[1].errorBound, 0.0);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);

        const SCNurbsCurve3d degreeThirteen(13,
            {{0, 0, 39}, {0, 0, 27}, {0, 0, 17}, {0, 0, 9}, {0, 0, 3}, {0, 0, -1},
             {0, 0, -3}, {0, 0, -3}, {0, 0, -1}, {0, 0, 3}, {0, 0, 9}, {0, 0, 17},
             {0, 0, 27}, {0, 0, 39}},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
             1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1});
        ASSERT_TRUE(degreeThirteen.IsValid());
        const auto degreeThirteenResult = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(degreeThirteen), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);
        ASSERT_EQ(degreeThirteenResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(degreeThirteenResult.payloadValid);
        EXPECT_EQ(degreeThirteenResult.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(degreeThirteenResult.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(degreeThirteenResult.payload.visibleIntervals.front().parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(degreeThirteenResult.payload.visibleIntervals.front().parameterRange.max, 0.5);
        EXPECT_TRUE(degreeThirteenResult.payload.uncertainParameterRanges.empty());

        const SCNurbsCurve3d degreeSixteen(16,
            {{0, 0, 60}, {0, 0, 45}, {0, 0, 32}, {0, 0, 21}, {0, 0, 12}, {0, 0, 5},
             {0, 0, 0}, {0, 0, -3}, {0, 0, -4}, {0, 0, -3}, {0, 0, 0}, {0, 0, 5},
             {0, 0, 12}, {0, 0, 21}, {0, 0, 32}, {0, 0, 45}, {0, 0, 60}},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
             1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1});
        ASSERT_TRUE(degreeSixteen.IsValid());
        const auto degreeSixteenResult = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(degreeSixteen), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);
        ASSERT_EQ(degreeSixteenResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(degreeSixteenResult.payloadValid);
        EXPECT_EQ(degreeSixteenResult.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(degreeSixteenResult.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(degreeSixteenResult.payload.visibleIntervals.front().parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(degreeSixteenResult.payload.visibleIntervals.front().parameterRange.max, 0.5);
        EXPECT_TRUE(degreeSixteenResult.payload.uncertainParameterRanges.empty());


        const SCNurbsCurve3d degreeSeventeen(17,
            {{0, 0, 68}, {0, 0, 52}, {0, 0, 38}, {0, 0, 26}, {0, 0, 16}, {0, 0, 8},
             {0, 0, 2}, {0, 0, -2}, {0, 0, -4}, {0, 0, -4}, {0, 0, -2}, {0, 0, 2},
             {0, 0, 8}, {0, 0, 16}, {0, 0, 26}, {0, 0, 38}, {0, 0, 52}, {0, 0, 68}},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
             1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1});
        ASSERT_TRUE(degreeSeventeen.IsValid());
        const auto degreeSeventeenResult = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(degreeSeventeen), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);
        ASSERT_EQ(degreeSeventeenResult.state, SCGeometryOperationState::HasResult)
            << "failure reasons: " << static_cast<std::uint32_t>(degreeSeventeenResult.evidence.reasons);
        ASSERT_TRUE(degreeSeventeenResult.payloadValid);
        EXPECT_EQ(degreeSeventeenResult.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(degreeSeventeenResult.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(degreeSeventeenResult.payload.visibleIntervals.front().parameterRange.min, 0.5);
        EXPECT_DOUBLE_EQ(degreeSeventeenResult.payload.visibleIntervals.front().parameterRange.max, 0.5);
        EXPECT_TRUE(degreeSeventeenResult.payload.uncertainParameterRanges.empty());

        for (int degree = 18; degree <= 44; ++degree)
        {
            SCOPED_TRACE(degree);
            std::vector<SCPoint3d> controls;
            controls.reserve(static_cast<std::size_t>(degree + 1));
            for (int index = 0; index <= degree; ++index)
            {
                const int depth = 4 * index * (index - 1) - 4 * index * (degree - 1) +
                                  degree * (degree - 1);
                controls.emplace_back(0.0, 0.0, static_cast<double>(depth));
            }
            std::vector<double> knots(static_cast<std::size_t>(degree + 1), 0.0);
            knots.insert(knots.end(), static_cast<std::size_t>(degree + 1), 1.0);
            const SCNurbsCurve3d elevated(degree, std::move(controls), std::move(knots));
            ASSERT_TRUE(elevated.IsValid());
            const auto elevatedResult = ClipCurveToDepthRangeWithStatus(
                SCCadCurve3d::FromNurbs(elevated), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);
            ASSERT_EQ(elevatedResult.state, SCGeometryOperationState::HasResult)
                << "failure reasons: " << static_cast<std::uint32_t>(elevatedResult.evidence.reasons);
            ASSERT_TRUE(elevatedResult.payloadValid);
            EXPECT_EQ(elevatedResult.payload.quality, SCGeometryResultQuality::Exact);
            ASSERT_EQ(elevatedResult.payload.visibleIntervals.size(), 1u);
            EXPECT_DOUBLE_EQ(elevatedResult.payload.visibleIntervals.front().parameterRange.min, 0.5);
            EXPECT_DOUBLE_EQ(elevatedResult.payload.visibleIntervals.front().parameterRange.max, 0.5);
            EXPECT_TRUE(elevatedResult.payload.uncertainParameterRanges.empty());
        }
    }

    TEST(CurveDepthClipping3dTest, IsolatesNonDyadicHighDegreeQuadraticTangency)
    {
        const SCNurbsCurve3d nurbs(3,
            {{0, 0, 1}, {1, 0, -1}, {2, 0, 0}, {3, 0, 4}},
            {0, 0, 0, 0, 1, 1, 1, 1});
        ASSERT_TRUE(nurbs.IsValid());
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.distanceEpsilon = 1e-8;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        ASSERT_EQ(result.payload.uncertainParameterRanges.size(), 1u);
        ASSERT_EQ(result.payload.boundaries.size(), 3u);
        EXPECT_LE(result.payload.uncertainParameterRanges.front().min, 1.0 / 3.0);
        EXPECT_GE(result.payload.uncertainParameterRanges.front().max, 1.0 / 3.0);
        EXPECT_NE(result.payload.uncertainParameterRanges.front().min,
                  result.payload.uncertainParameterRanges.front().max);
        EXPECT_TRUE(result.payload.boundaries[1].verified);
        EXPECT_TRUE(result.payload.boundaries[1].errorBoundValid);
        EXPECT_LE(result.payload.boundaries[1].errorBound, tolerance.geometry.parameterEpsilon);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);

        auto limitedTolerance = tolerance;
        limitedTolerance.maxRootIsolationIterations = 4;
        const auto limited = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0, limitedTolerance);
        EXPECT_EQ(limited.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(limited.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(limited.evidence.reasons,
                                             SCGeometryFailureReason::SearchIncomplete));
    }

    TEST(CurveDepthClipping3dTest, PreservesNonClampedDegreeOneSourceEndpointRoots)
    {
        const SCNurbsCurve3d nurbs(1, {{0, 0, 0}, {1, 0, 1}, {2, 0, 0}},
                                    {0, 1, 2, 3, 4});
        ASSERT_TRUE(nurbs.IsValid());
        EXPECT_DOUBLE_EQ(nurbs.StartParameter(), 1.0);
        EXPECT_DOUBLE_EQ(nurbs.EndParameter(), 3.0);
        EXPECT_DOUBLE_EQ(nurbs.PointAt(1.0).z, 0.0);
        EXPECT_DOUBLE_EQ(nurbs.PointAt(3.0).z, 0.0);
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_EQ(result.payload.uncertainParameterRanges.size(), 0u);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].parameterRange.min, 3.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].parameterRange.max, 3.0);
        ASSERT_EQ(result.payload.boundaries.size(), 2u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::SourceStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[0].source,
                                                SCCurveDepthBoundarySource::FarDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::SourceEnd));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries[1].source,
                                                SCCurveDepthBoundarySource::FarDepth));
    }

    TEST(CurveDepthClipping3dTest, PreservesExactHigherDegreeNonClampedSourceEndpointRoot)
    {
        const SCNurbsCurve3d nurbs(2,
            {{0, 0, -1}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}},
            {0, 1, 2, 3, 4, 5, 6});
        ASSERT_TRUE(nurbs.IsValid());
        ASSERT_DOUBLE_EQ(nurbs.StartParameter(), 2.0);
        ASSERT_DOUBLE_EQ(nurbs.PointAt(nurbs.StartParameter()).z, 0.0);
        EXPECT_GT(nurbs.PointAt(2.25).z, 0.0);

        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << "failure reasons=" << static_cast<std::uint32_t>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.min, 2.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].parameterRange.max, 2.0);
        ASSERT_GE(result.payload.boundaries.size(), 1u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries.front().source,
                                                SCCurveDepthBoundarySource::SourceStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries.front().source,
                                                SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(result.payload.boundaries.front().source,
                                                SCCurveDepthBoundarySource::FarDepth));
    }

    TEST(CurveDepthClipping3dTest, DoesNotTreatFirstControlPointAsUnclampedDomainEndpoint)
    {
        const SCNurbsCurve3d nonClamped(2, {{0, 0, 0}, {0, 0, 1}, {0, 0, 1}, {0, 0, 1}},
                                           {0, 1, 2, 3, 4, 5, 6});
        ASSERT_TRUE(nonClamped.IsValid());
        const double startParameter = nonClamped.StartParameter();
        ASSERT_GT(nonClamped.PointAt(startParameter).z, 0.0);
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nonClamped), {0, 0, 0}, {0, 0, 1}, 0.0, 0.0);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
    }

    TEST(CurveDepthClipping3dTest, HigherDegreeNurbsRejectsBoundaryBandsThatMissSpatialError)
    {
        const SCNurbsCurve3d nurbs(2, {{0, 0, 0}, {1, 2, 1}, {2, 0, 0}},
                                    {0, 0, 0, 1, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0.4, 0.6);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown) << "reason=" << static_cast<std::uint32_t>(result.evidence.reasons);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(CurveDepthClipping3dTest, HigherDegreeNurbsDepthBoxOverflowReturnsUnrepresentable)
    {
        const SCNurbsCurve3d nurbs(2, {{0, 0, 0}, {0, 0, 1.0e308}, {0, 0, 0}},
                                    {0, 0, 0, 1, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, -1.0e308}, {0, 0, -1},
            -1.7e308, -1.0e308);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::Unrepresentable));
    }

    TEST(CurveDepthClipping3dTest, SolvesRationalDegreeOneDepthEventsInParameterSpace)
    {
        const SCNurbsCurve3d nurbs(1, {{0, 0, 0}, {0, 0, 2}}, {0, 0, 1, 1}, {1, 3});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().parameterRange.min, 0.0);
        EXPECT_NEAR(result.payload.visibleIntervals.front().parameterRange.max, 0.25, 1e-14);
    }

    TEST(CurveDepthClipping3dTest, PreservesTangentAsAnIsolatedVisiblePoint)
    {
        const SCAffineConic3d conic({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.0,
                                    2.0 * std::numbers::pi, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromAffineConic(conic), {0, 0, 0}, {0, 1, 0}, 1.0, 1.0);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_NEAR(result.payload.visibleIntervals.front().parameterRange.min, 0.25, 1e-14);
        EXPECT_NEAR(result.payload.visibleIntervals.front().parameterRange.max, 0.25, 1e-14);
        ASSERT_TRUE(result.payload.visibleIntervals.front().startBoundaryIndex.has_value());
        ASSERT_EQ(result.payload.visibleIntervals.front().startBoundaryIndex,
                  result.payload.visibleIntervals.front().endBoundaryIndex);
        const auto source = result.payload.boundaries[*result.payload.visibleIntervals.front().startBoundaryIndex].source;
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::NearDepth));
        EXPECT_TRUE(HasCurveDepthBoundarySource(source, SCCurveDepthBoundarySource::FarDepth));
    }

    TEST(CurveDepthClipping3dTest, NoVisiblePointsReturnsCompleteNoResult)
    {
        const SCLineCurve3d line({{0, 0, 10}, {1, 0, 0}}, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromLineCurve(line), {0, 0, 0}, {0, 0, 1}, -1, 1);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveDepthClipping3dTest, IterationBudgetIsCumulativeAndDoesNotExposePartialPayload)
    {
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.maxRootIsolationIterations = 1;
        const SCLineCurve3d line({{0, 0, -1}, {0, 0, 2}}, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromLineCurve(line), {0, 0, 0}, {0, 0, 1}, -0.5, 0.5, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::SearchIncomplete));
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(CurveDepthClipping3dTest, NodeBudgetIsCumulativeAcrossNurbsSpans)
    {
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.maxRootIsolationNodes = 1;
        const SCNurbsCurve3d nurbs(1, {{0, 0, 0.5}, {1, 0, 0.5}, {1, 0, 0.5}, {2, 0, 0.5}},
                                    {0, 0, 0.5, 0.5, 1, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0, 0, 0}, {0, 0, 1}, 0, 1, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::SearchIncomplete));
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(CurveDepthClipping3dTest, HigherDegreeNurbsRootBudgetIsCumulativeAndFailClosed)
    {
        const SCNurbsCurve3d nurbs(2, {{0,0,0},{1,2,1},{2,0,0}},
                                   {0,0,0,1,1,1});
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.geometry.distanceEpsilon = 1e-8;
        tolerance.maxRootIsolationNodes = 2;
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromNurbs(nurbs), {0,0,0}, {0,0,1}, 0.4, 0.6, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.boundaries.empty());
        EXPECT_TRUE(result.payload.uncertainParameterRanges.empty());
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::SearchIncomplete));
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(CurveDepthClipping3dTest, RootBudgetExhaustionDoesNotExposePartialPayload)
    {
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.maxRootIsolationNodes = 16;
        const SCAffineConic3d conic({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.0,
                                    2000.0 * std::numbers::pi, {0, 1});
        const auto result = ClipCurveToDepthRangeWithStatus(
            SCCadCurve3d::FromAffineConic(conic), {0, 0, 0}, {0, 1, 0}, -0.5, 0.5, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::SearchIncomplete));
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

}