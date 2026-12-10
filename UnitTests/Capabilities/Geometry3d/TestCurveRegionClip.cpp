#include "Core/CurveRegionClip.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include <gtest/gtest.h>
#include <cmath>
#include <cfenv>
#include <limits>
#include <vector>
#if defined(_M_IX86) || defined(_M_X64) || defined(__SSE__)
#include <xmmintrin.h>
#endif

namespace Geometry
{
    TEST(CurveRegionClipTest, ClipsLineUsingExactNativeParameters)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {-1.0, 3.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {-1.0, 3.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].min, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, 3.0);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        const auto capabilities = GetCurveRegionClipCapabilities();
        EXPECT_TRUE(capabilities.line);
        EXPECT_TRUE(capabilities.arc);
        EXPECT_TRUE(capabilities.affineConic);
        EXPECT_TRUE(capabilities.nonPeriodicContinuousDegreeOneRationalNurbs);
    }

    TEST(CurveRegionClipTest, EmptyRegionStackReturnsTheRequestedNativeInterval)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {-1.0, 3.0}));

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 2.0}, {});

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().min, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().max, 2.0);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
    }

    TEST(CurveRegionClipTest, InvertedRegionExcludesBoundaryEvents)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{-15.0, 5.0, 0.0}, {5.0, 0.0, 0.0}}, {2.0, 6.0}));
        SCCurveClipRegion3d region{};
        region.inverted = true;
        region.rings = {{{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {2.0, 6.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].min, 2.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, 3.0);
        EXPECT_TRUE(result.payload.visibleIntervals[0].includeMin);
        EXPECT_FALSE(result.payload.visibleIntervals[0].includeMax);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].min, 5.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].max, 6.0);
        EXPECT_FALSE(result.payload.visibleIntervals[1].includeMin);
        EXPECT_TRUE(result.payload.visibleIntervals[1].includeMax);
    }

    TEST(CurveRegionClipTest, NonRepresentableOneThirdBoundaryReturnsVerifiedBand)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -1.0}, {4.0, -1.0}, {4.0, 1.0}, {1.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-10;
        tolerance.geometry.distanceEpsilon = 1e-10;

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
        const double hi = result.payload.visibleIntervals.front().min;
        const double lo = result.payload.uncertainIntervals.front().min;
        EXPECT_DOUBLE_EQ(lo, 1.0 / 3.0);
        EXPECT_DOUBLE_EQ(hi, std::nextafter(lo, std::numeric_limits<double>::infinity()));
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().max, 1.0);
        EXPECT_LT(result.payload.parameterErrorBound, tolerance.geometry.parameterEpsilon);
        EXPECT_LT(result.payload.sourceDistanceErrorBound, tolerance.geometry.distanceEpsilon);
    }

    TEST(CurveRegionClipTest, RejectsZeroParameterToleranceForUnrepresentableBoundary)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -1.0}, {4.0, -1.0}, {4.0, 1.0}, {1.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 0.0;
        tolerance.geometry.distanceEpsilon = 1.0;

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(CurveRegionClipTest, IntersectsMultipleRegions)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d first{};
        first.rings = {{{0.25, -1.0}, {0.75, -1.0}, {0.75, 1.0}, {0.25, 1.0}}};
        SCCurveClipRegion3d second{};
        second.rings = {{{0.5, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {0.5, 1.0}}};
        const SCCurveClipRegion3d regions[] = {first, second};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, 0.75);
    }

    TEST(CurveRegionClipTest, EmptyIntersectionHasVerifiedNoResult)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{2.0, -1.0}, {3.0, -1.0}, {3.0, 1.0}, {2.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        EXPECT_TRUE(result.payload.uncertainIntervals.empty());
        EXPECT_EQ(result.evidence.region, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveRegionClipTest, RepeatedRingsCancelInteriorAndRetainOrdinaryBoundary)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {-1.0, 3.0}));
        SCCurveClipRegion3d region{};
        const std::vector<SCPoint2d> ring{{0.0, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {0.0, 1.0}};
        region.rings = {ring, ring};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {-1.0, 3.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].min, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].min, 3.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].max, 3.0);
    }

    TEST(CurveRegionClipTest, ProjectionToConstantPointIsClassified)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.curveToLocal.linear = SCMatrix3d{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        region.rings = {{{-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}}};
        SCCurveClipRegion3d regions[] = {region};
        SCCadGeometryTolerance tolerance{};
        tolerance.maxRootIsolationNodes = 1;

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].min, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, 1.0);

        regions[0].inverted = true;
        const auto inverted = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, tolerance);
        EXPECT_EQ(inverted.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(inverted.payloadValid);
    }

    TEST(CurveRegionClipTest, RejectsSelfIntersectingRing)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}, {2.0, 0.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::TopologyInvalid));
    }

    TEST(CurveRegionClipTest, StopsBeforeExceedingWorkBudget)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, {}, 1);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::SearchIncomplete));
    }

    TEST(CurveRegionClipTest, PreservesSmallOffsetAfterLargeTranslationCancellation)
    {
        constexpr double base = 9007199254740992.0;
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{base, 0.0, 0.0}, {2.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.curveToLocal.translation = {-base, 0.0, 0.0};
        region.rings = {{{1.0, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {1.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].min, 0.5);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, 1.0);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
    }

    TEST(CurveRegionClipTest, AppliesOddEvenRuleAcrossHoleAndIgnoresRingOrientation)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{-3.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 6.0}));
        SCCurveClipRegion3d region{};
        region.rings = {
            {{-2.0, -2.0}, {2.0, -2.0}, {2.0, 2.0}, {-2.0, 2.0}},
            {{1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}, {-1.0, -1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 6.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].min, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, 2.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].min, 4.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[1].max, 5.0);
    }

    TEST(CurveRegionClipTest, KeepsFiniteEdgeOverlapAndAppliesInvertedBoundaryRule)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, -2.0, 0.0}, {0.0, 1.0, 0.0}}, {0.0, 4.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d ordinary[] = {region};
        const auto included = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 4.0}, ordinary);
        ASSERT_EQ(included.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(included.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(included.payload.visibleIntervals[0].min, 1.0);
        EXPECT_DOUBLE_EQ(included.payload.visibleIntervals[0].max, 3.0);

        region.inverted = true;
        const SCCurveClipRegion3d inverted[] = {region};
        const auto excluded = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 4.0}, inverted);
        ASSERT_EQ(excluded.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(excluded.payload.visibleIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(excluded.payload.visibleIntervals[0].max, 1.0);
        EXPECT_FALSE(excluded.payload.visibleIntervals[0].includeMax);
        EXPECT_DOUBLE_EQ(excluded.payload.visibleIntervals[1].min, 3.0);
        EXPECT_FALSE(excluded.payload.visibleIntervals[1].includeMin);
    }

    TEST(CurveRegionClipTest, DistinguishesSubnormalOffsetFromExactBoundary)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.5, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.curveToLocal.linear.m11 = std::numeric_limits<double>::min();
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 0.0}, {0.0, 0.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
    }

    TEST(CurveRegionClipTest, ReportsNonFiniteRegionInput)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0},
                         {std::numeric_limits<double>::infinity(), 0.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NonFinite));
    }

    TEST(CurveRegionClipTest, ValidatesEveryRegionBeforeReturningAnEmptyIntersection)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d outside{};
        outside.rings = {{{2.0, -1.0}, {3.0, -1.0}, {3.0, 1.0}, {2.0, 1.0}}};
        SCCurveClipRegion3d invalid{};
        invalid.rings = {{{0.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}, {1.0, 0.0}}};
        const SCCurveClipRegion3d regions[] = {outside, invalid};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::TopologyInvalid));
    }

    TEST(CurveRegionClipTest, VerifiesExactSourceToClipMapping)
    {
        const SCTransform3d sourceChain[] = {SCTransform3d::Identity()};
        const SCTransform3d clipChain[] = {
            SCTransform3d{SCMatrix3d{2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}, {2.0, 1.0, 0.0}}};
        SCTransform3d candidate{};
        candidate.linear = SCMatrix3d{0.5, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        candidate.translation = {-1.0, -1.0, 0.0};

        const auto result = VerifyCurveToClipMappingWithStatus(sourceChain, clipChain, candidate);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.value);
        EXPECT_EQ(result.evidence.region, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveRegionClipTest, RejectsRoundedInverseAsAnExactMapping)
    {
        const SCTransform3d sourceChain[] = {SCTransform3d::Identity()};
        const SCTransform3d clipChain[] = {
            SCTransform3d{SCMatrix3d{3.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}, {}}};
        SCTransform3d candidate{};
        candidate.linear.m00 = 1.0 / 3.0;

        const auto result = VerifyCurveToClipMappingWithStatus(sourceChain, clipChain, candidate);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_FALSE(result.value);
    }

    TEST(CurveRegionClipTest, CancelsOnlyInvertibleSharedOuterTransforms)
    {
        SCTransform3d factor{};
        factor.linear.m00 = 0x1p900;
        factor.linear.m11 = 0x1p-900;
        const std::vector<SCTransform3d> chain(180, factor);
        const auto verified = VerifyCurveToClipMappingWithStatus(chain, chain, SCTransform3d::Identity());
        ASSERT_TRUE(verified.payloadValid);
        EXPECT_TRUE(verified.value);

        factor.linear.m00 = 0;
        const SCTransform3d singular[]{factor};
        const auto rejected = VerifyCurveToClipMappingWithStatus(singular, singular, SCTransform3d::Identity());
        ASSERT_TRUE(rejected.payloadValid);
        EXPECT_FALSE(rejected.value);
    }

    TEST(CurveRegionClipTest, BoundsPreviewDistanceThroughExactAffineChain)
    {
        const SCTransform3d stretch{{100, 0, 0, 0, 1, 0, 0, 0, 1}, {0x1p53, 0, 0}};
        const auto bound = BoundCurveClipDistanceWithStatus(std::span{&stretch, 1}, 0.125);
        ASSERT_TRUE(bound.payloadValid);
        EXPECT_EQ(bound.distanceUpperBound, 12.5);
        const SCTransform3d shear{{1, 1, 0, 0, 1, 0, 0, 0, 1}, {}};
        const auto shearBound = BoundCurveClipDistanceWithStatus(std::span{&shear, 1}, 1);
        ASSERT_TRUE(shearBound.payloadValid);
        EXPECT_EQ(shearBound.distanceUpperBound, 2);

        const SCTransform3d chain[]{SCTransform3d::Scale({}, 0x1p900),
                                    SCTransform3d::Scale({}, 0x1p900),
                                    SCTransform3d::Scale({}, 0x1p-900)};
        const auto cancelled = BoundCurveClipDistanceWithStatus(chain, 0x1p-900);
        ASSERT_TRUE(cancelled.payloadValid);
        EXPECT_EQ(cancelled.distanceUpperBound, 1);
        const auto overflow = BoundCurveClipDistanceWithStatus(chain, 0x1p900);
        EXPECT_EQ(overflow.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(overflow.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(overflow.evidence.reasons, SCGeometryFailureReason::Unrepresentable));
        const auto tiny = SCTransform3d::Scale({}, 0.5);
        const auto underflow = BoundCurveClipDistanceWithStatus(std::span{&tiny, 1}, std::numeric_limits<double>::denorm_min());
        ASSERT_TRUE(underflow.payloadValid);
        EXPECT_EQ(underflow.distanceUpperBound, std::numeric_limits<double>::denorm_min());
    }

    TEST(CurveRegionClipTest, CertifiesExportedPolygonWithCompensatedBasisScale)
    {
        const SCTransform3d parent = SCTransform3d::Translation({0x1p53, 0, 0});
        const SCTransform3d host[]{SCTransform3d{{2, 0, 0, 0, 1, 0, 0, 0, -3}, {1, 0, 0}}, parent};
        const SCTransform3d owner[]{parent};
        const std::vector<SCPoint2d> original[]{{{1, 0}, {2, 0}, {2, 1}, {1, 1}}};
        const std::vector<SCPoint2d> compensated[]{{{2, 0}, {4, 0}, {4, 1}, {2, 1}}};
        const auto check = [&](std::span<const SCTransform3d> chain,
                               std::span<const std::vector<SCPoint2d>> rings,
                               bool finiteDepth, bool inverted)
        {
            return VerifyExportedClipPolygonWithStatus(chain, owner, {1, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                                       original, rings, finiteDepth, false, inverted);
        };
        const auto exact = check(host, compensated, false, false);
        ASSERT_EQ(exact.state, SCGeometryOperationState::HasResult);
        EXPECT_TRUE(exact.payloadValid);
        EXPECT_TRUE(exact.value);
        for (const auto rejected : {check(host, original, false, false), check(host, compensated, true, false),
                                    check(host, compensated, false, true)})
        {
            EXPECT_TRUE(rejected.payloadValid);
            EXPECT_FALSE(rejected.value);
        }
        SCTransform3d oblique[]{host[0], parent};
        oblique[0].linear.m02 = 1;
        const auto wrongDepth = check(oblique, compensated, false, false);
        EXPECT_TRUE(wrongDepth.payloadValid);
        EXPECT_FALSE(wrongDepth.value);
    }

    TEST(CurveRegionClipTest, BuildsExactMappingFromOriginalPlaneAndSharedParent)
    {
        const SCTransform3d parent = SCTransform3d::Translation({0x1p53, 0, 0});
        const SCTransform3d chain[]{parent};
        const auto exact = BuildCurveToClipMappingWithStatus(chain, chain,
            {1, 0, 0}, {2, 0, 0}, {0, 1, 0});
        ASSERT_EQ(exact.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(exact.payloadValid);
        EXPECT_EQ(exact.payload.linear.m00, 0.5);
        EXPECT_EQ(exact.payload.translation.x, -0.5);
        EXPECT_EQ(exact.payload.linear.m22, 0.0);
        const auto verified = VerifyCurveToClipMappingWithStatus(chain, chain,
            {1, 0, 0}, {2, 0, 0}, {0, 1, 0}, exact.payload);
        ASSERT_TRUE(verified.payloadValid);
        EXPECT_TRUE(verified.value);

        const auto rounded = BuildCurveToClipMappingWithStatus(chain, chain,
            {1, 0, 0}, {3, 0, 0}, {0, 1, 0});
        EXPECT_EQ(rounded.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(rounded.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(rounded.evidence.reasons, SCGeometryFailureReason::Unrepresentable));
    }

    TEST(CurveRegionClipTest, VerifiesRawPlaneBasisWithoutRoundingItsCrossProduct)
    {
        const double scale = 0x1.0000000000001p+0;
        SCTransform3d source{};
        source.linear.m00 = scale;
        source.linear.m11 = scale;
        source.translation = {1.0, 0.0, 0.0};
        SCTransform3d parent{};
        parent.translation = {0x1p53, 0.0, 0.0};
        const SCTransform3d sourceChain[]{source, parent};
        const SCTransform3d ownerChain[]{parent};
        const SCPoint3d origin{1.0, 0.0, 0.0};
        const SCVector3d u{scale, 0.0, 0.0};
        const SCVector3d v{0.0, scale, 0.0};
        const auto result = VerifyCurveToClipMappingWithStatus(
            sourceChain, ownerChain, origin, u, v, SCTransform3d::Identity());
        ASSERT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.value);

        const auto singular = VerifyCurveToClipMappingWithStatus(
            sourceChain, ownerChain, origin, u, u, SCTransform3d::Identity());
        ASSERT_TRUE(singular.payloadValid);
        EXPECT_FALSE(singular.value);
    }

    TEST(CurveRegionClipTest, ComposesMappingChainsWithoutLosingSmallOffsets)
    {
        constexpr double base = 9007199254740992.0;
        const SCTransform3d sourceChain[] = {SCTransform3d::Translation({base, 0.0, 0.0})};
        const SCTransform3d clipChain[] = {
            SCTransform3d::Translation({1.0, 0.0, 0.0}),
            SCTransform3d::Translation({base, 0.0, 0.0})};
        SCTransform3d candidate{};
        candidate.translation.x = -1.0;

        const auto result = VerifyCurveToClipMappingWithStatus(sourceChain, clipChain, candidate);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.value);
    }

    TEST(CurveRegionClipTest, VerifiesAdaptedLineAgainstExactOriginalEndpoints)
    {
        const auto exactLine = SCLineCurve3d::FromLine(
            SCLine3d{{-1.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}, {0.0, 1.0});
        const auto exact = VerifyCadLineEndpointsWithStatus({-1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, exactLine);
        ASSERT_EQ(exact.state, SCGeometryOperationState::HasResult);
        EXPECT_TRUE(exact.value);

        constexpr double endpoint = 18014398509481984.0;
        const auto roundedLine = SCLineCurve3d::FromLine(
            SCLine3d{{-1.0, 0.0, 0.0}, {endpoint, 0.0, 0.0}}, {0.0, 1.0});
        const auto rounded = VerifyCadLineEndpointsWithStatus(
            {-1.0, 0.0, 0.0}, {endpoint, 0.0, 0.0}, roundedLine);
        ASSERT_EQ(rounded.state, SCGeometryOperationState::HasResult);
        EXPECT_FALSE(rounded.value);
    }

    TEST(CurveRegionClipTest, ClassifiesActualPointAgainstWholeClipStack)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}}};
        const SCCurveClipRegion3d regions[] = {region};
        const auto inside = ClassifyPointInClipStackWithStatus({1.0, 1.0, 0.0}, regions);
        const auto outside = ClassifyPointInClipStackWithStatus({3.0, 1.0, 0.0}, regions);
        ASSERT_EQ(inside.state, SCGeometryOperationState::HasResult);
        EXPECT_TRUE(inside.value);
        ASSERT_EQ(outside.state, SCGeometryOperationState::HasResult);
        EXPECT_FALSE(outside.value);

        region.inverted = true;
        const SCCurveClipRegion3d inverted[] = {region};
        const auto onBoundary = ClassifyPointInClipStackWithStatus({0.0, 1.0, 0.0}, inverted);
        ASSERT_EQ(onBoundary.state, SCGeometryOperationState::HasResult);
        EXPECT_FALSE(onBoundary.value);
    }

    TEST(CurveRegionClipTest, VerifiesShearedAndReflectedClipMapping)
    {
        const SCTransform3d sourceChain[] = {SCTransform3d::Identity()};
        const SCTransform3d clipChain[] = {
            SCTransform3d{SCMatrix3d{2.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -3.0},
                          {2.0, 1.0, 0.0}}};
        SCTransform3d candidate{};
        candidate.linear = SCMatrix3d{0.5, -0.5, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0};
        candidate.translation = {-0.5, -1.0, 0.0};

        const auto result = VerifyCurveToClipMappingWithStatus(sourceChain, clipChain, candidate);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.value);
    }

    TEST(CurveRegionClipTest, RejectsSingularClipMappingAsInconsistent)
    {
        const SCTransform3d sourceChain[] = {SCTransform3d::Identity()};
        const SCTransform3d clipChain[] = {
            SCTransform3d{SCMatrix3d{1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0}, {}}};

        const auto result = VerifyCurveToClipMappingWithStatus(sourceChain, clipChain, SCTransform3d::Identity());

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_FALSE(result.value);
    }

    TEST(CurveRegionClipTest, HonorsRootNodeAndIterationBudgets)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};
        SCCadGeometryTolerance tolerance{};
        tolerance.maxRootIsolationNodes = 1;
        const auto nodeLimited = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, tolerance);
        EXPECT_EQ(nodeLimited.state, SCGeometryOperationState::Unknown);
        EXPECT_TRUE(HasGeometryFailureReason(nodeLimited.evidence.reasons, SCGeometryFailureReason::SearchIncomplete));

        tolerance.maxRootIsolationNodes = 4096;
        tolerance.maxRootIsolationIterations = 1;
        const auto iterationLimited = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, tolerance);
        EXPECT_EQ(iterationLimited.state, SCGeometryOperationState::Unknown);
        EXPECT_TRUE(HasGeometryFailureReason(iterationLimited.evidence.reasons, SCGeometryFailureReason::SearchIncomplete));
    }

    TEST(CurveRegionClipTest, NearestReportsUnattainedOpenEndpointInfimum)
    {
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {-2.0, 3.0});
        const SCCurveRegionClipInterval intervals[] = {
            {-2.0, -1.0, true, false}, {2.0, 3.0, true, true}};

        const auto result = ProjectPointToCurveClipIntervalsWithStatus(
            line, SCTransform3d::Identity(), {0.0, 0.0, 0.0}, intervals);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_EQ(result.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveRegionClipTest, NearestAcceptsEqualInfimumWhenAnotherIntervalAttainsIt)
    {
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {-2.0, 3.0});
        const SCCurveRegionClipInterval intervals[] = {
            {-2.0, -1.0, true, false}, {1.0, 2.0, true, true}};

        const auto result = ProjectPointToCurveClipIntervalsWithStatus(
            line, SCTransform3d::Identity(), {0.0, 0.0, 0.0}, intervals);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.payload.attained);
        EXPECT_DOUBLE_EQ(result.payload.parameter, 1.0);
        EXPECT_EQ(result.payload.minimumDistanceSquaredLowerBound, 1.0);
        EXPECT_EQ(result.payload.minimumDistanceSquaredUpperBound, 1.0);
    }

    TEST(CurveRegionClipTest, NearestComparesSquaredDistancesExactlyAcrossIntervals)
    {
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {-1.0, 1.0});
        const SCCurveRegionClipInterval intervals[] = {
            {-1.0, 0.0, true, false}, {0x1p-30, 1.0, true, true}};

        const auto result = ProjectPointToCurveClipIntervalsWithStatus(
            line, SCTransform3d::Identity(), {0.0, 1.0, 0.0}, intervals);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(result.payloadValid);
        EXPECT_EQ(result.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(CurveRegionClipTest, NearestHandlesConstantQueryProjection)
    {
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0});
        SCTransform3d transform{};
        transform.linear = SCMatrix3d{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        transform.translation = {1.0, 0.0, 0.0};
        const SCCurveRegionClipInterval intervals[] = {{0.0, 1.0, false, false}};

        const auto result = ProjectPointToCurveClipIntervalsWithStatus(line, transform, {0.0, 0.0, 0.0}, intervals);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        EXPECT_TRUE(result.payload.attained);
        EXPECT_DOUBLE_EQ(result.payload.queryPoint.x, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.minimumDistanceSquaredLowerBound, 1.0);
        EXPECT_DOUBLE_EQ(result.payload.minimumDistanceSquaredUpperBound, 1.0);
    }

    TEST(CurveRegionClipTest, EmptyClipStackValidatesNurbsWithinTheSuppliedBudget)
    {
        const SCNurbsCurve3d nurbs(1, {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 0.0, 1.0, 1.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);

        const auto enoughWork = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, {});
        ASSERT_EQ(enoughWork.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(enoughWork.payloadValid);
        ASSERT_EQ(enoughWork.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(enoughWork.payload.visibleIntervals[0].min, 0.0);
        EXPECT_DOUBLE_EQ(enoughWork.payload.visibleIntervals[0].max, 1.0);

        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};
        const auto limitedWork = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, {}, 1);
        EXPECT_EQ(limitedWork.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(limitedWork.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(limitedWork.evidence.reasons, SCGeometryFailureReason::SearchIncomplete));
    }

    TEST(CurveRegionClipTest, ProvesNonconstantLowDegreePeriodicSeam)
    {
        const SCNurbsCurve3d linear(1, {{0,0,0}, {1,0,0}, {-1,0,0}, {0,0,0}},
            {-1,0,1,2,3,4}, {2,1,1,2}, true);
        const SCNurbsCurve3d quadratic(2, {{0,0,0}, {1,0,0}, {2,0,0}, {-1,0,0}, {0,0,0}, {1,0,0}},
            {-2,-1,0,1,2,3,4,5,6}, true);
        for (const auto* nurbs : {&linear, &quadratic})
        {
            const auto curve = SCCadCurve3d::FromNurbs(*nurbs);
            ASSERT_TRUE(curve.IsValid());
            const SCIntervald range = nurbs->ParameterRange();
            const auto result = ClipCurveToPolygonRegionsWithStatus(curve, range, {});
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(result.payloadValid);
            ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
            EXPECT_EQ(result.payload.visibleIntervals.front().min, range.min);
            EXPECT_EQ(result.payload.visibleIntervals.front().max, range.max);
        }

        const SCNurbsCurve3d mismatch(2, {{0,0,0}, {1,0,0}, {2,0,0}, {-2,0,0}, {0,0,0}, {1,0,0}},
            {-2,-1,0,1,2,3,4,5,6}, true);
        const auto rejected = ClipCurveToPolygonRegionsWithStatus(SCCadCurve3d::FromNurbs(mismatch), {0,4}, {});
        EXPECT_EQ(rejected.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(rejected.payloadValid);
    }

    TEST(CurveRegionClipTest, CadEndpointVerificationRejectsZeroDirection)
    {
        const SCPoint3d point{1.0, 2.0, 3.0};
        const auto line = SCLineCurve3d::FromLine(SCLine3d{point, {-0.0, 0.0, 0.0}}, {0.0, 1.0});
        const auto result = VerifyCadLineEndpointsWithStatus(point, point, line);
        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
    }

    TEST(CurveRegionClipTest, CadEndpointVerificationRejectsUnrepresentableDirectionLength)
    {
        const double limit = std::numeric_limits<double>::max();
        const SCPoint3d end{limit, limit, 0.0};
        const auto line = SCLineCurve3d::FromLine(SCLine3d{{}, {limit, limit, 0.0}}, {0.0, 1.0});
        const auto result = VerifyCadLineEndpointsWithStatus({}, end, line);
        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);

        const auto axisLine = SCLineCurve3d::FromLine(SCLine3d{{}, {limit, 0.0, 0.0}}, {0.0, 1.0});
        const auto finiteLength = VerifyCadLineEndpointsWithStatus({}, {limit, 0.0, 0.0}, axisLine);
        EXPECT_EQ(finiteLength.state, SCGeometryOperationState::HasResult);
        EXPECT_TRUE(finiteLength.payloadValid);
        EXPECT_TRUE(finiteLength.value);
    }

    TEST(CurveRegionClipTest, PassesConstantLinearAndQuadraticPeriodicNurbsThroughEmptyStack)
    {
        for (int degree : {1, 2})
        {
            const auto count = static_cast<std::size_t>(degree + 1);
            std::vector<double> knots;
            for (int i = -degree; i <= degree + 1; ++i) knots.push_back(i);
            const SCNurbsCurve3d nurbs(degree, std::vector<SCPoint3d>(count, {1, 2, 3}), knots, true);
            const auto curve = SCCadCurve3d::FromNurbs(nurbs);
            ASSERT_TRUE(curve.IsValid());
            const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0, 1}, {});
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(result.payloadValid);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
            ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
            const auto& interval = result.payload.visibleIntervals.front();
            EXPECT_EQ(interval.min, 0.0);
            EXPECT_EQ(interval.max, 1.0);
            EXPECT_TRUE(interval.includeMin);
            EXPECT_TRUE(interval.includeMax);
        }
    }

    TEST(CurveRegionClipTest, RejectsPeriodicSeamsWithUnrepresentableDerivatives)
    {
        const SCNurbsCurve3d linear(1, {{0,0,0}, {0x1p1023,0,0}, {-0x1p1023,0,0}, {0,0,0}},
            {-0.25,0,0.25,0.5,0.75,1}, true);
        const SCNurbsCurve3d cubic(3,
            {{1,0,0}, {0,1,0}, {-1,0,0}, {0,-1,0}, {1,0,0}, {0,1,0}, {-1,0,0}},
            {-0x1.8p-600,-0x1p-600,-0x1p-601,0,0x1p-601,0x1p-600,0x1.8p-600,
             0x1p-599,0x1.4p-599,0x1.8p-599,0x1.cp-599}, true);
        for (const auto* nurbs : {&linear, &cubic})
        {
            const auto curve = SCCadCurve3d::FromNurbs(*nurbs);
            ASSERT_NE(curve.SourceCurve(), nullptr);
            const auto result = ClipCurveToPolygonRegionsWithStatus(curve, nurbs->ParameterRange(), {});
            EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
            EXPECT_FALSE(result.payloadValid);
            EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
        }
    }

    TEST(CurveRegionClipTest, RejectsPeriodicSeamWhenFloatingBasisDerivativeOverflows)
    {
        constexpr double h = 0x1p-1025;
        constexpr double s = std::numeric_limits<double>::denorm_min();
        const SCNurbsCurve3d nurbs(1, {{0,0,0}, {s,0,0}, {-s,0,0}, {0,0,0}},
            {-h,0,h,2*h,3*h,4*h}, true);
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        ASSERT_NE(curve.SourceCurve(), nullptr);
        const auto range = nurbs.ParameterRange();
        const int exceptionsBefore = std::fetestexcept(FE_ALL_EXCEPT);
        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, range, {});
        EXPECT_EQ(std::fetestexcept(FE_ALL_EXCEPT), exceptionsBefore);
        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(CurveRegionClipTest, PassesPeriodicNurbsThroughEmptyStackAfterProvingItsSeam)
    {
        const SCNurbsCurve3d nurbs(3,
            {{1,0,0}, {0,1,0}, {-1,0,0}, {0,-1,0}, {1,0,0}, {0,1,0}, {-1,0,0}},
            {-3,-2,-1,0,1,2,3,4,5,6,7}, true);
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 4.0}, {});
        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        const auto& interval = result.payload.visibleIntervals.front();
        EXPECT_EQ(interval.min, 0.0);
        EXPECT_EQ(interval.max, 4.0);
        EXPECT_TRUE(interval.includeMin);
        EXPECT_TRUE(interval.includeMax);
        EXPECT_EQ(ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 5.0}, {}).state,
                  SCGeometryOperationState::InvalidInput);

        const SCNurbsCurve3d unproved(3, nurbs.ControlPoints(),
            {-3,-2,-1,0,1,2,3,4,5,6,8}, true);
        const auto uncertain = ClipCurveToPolygonRegionsWithStatus(SCCadCurve3d::FromNurbs(unproved),
            {0.0, 4.0}, {});
        EXPECT_EQ(uncertain.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(uncertain.payloadValid);
    }

    TEST(CurveRegionClipTest, BuildsSeparateUncertainBandsForBothNonDyadicEndpoints)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {1.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-10;
        tolerance.geometry.distanceEpsilon = 1e-10;

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        ASSERT_EQ(result.payload.uncertainIntervals.size(), 2u);
        EXPECT_DOUBLE_EQ(result.payload.uncertainIntervals[0].max, result.payload.visibleIntervals[0].min);
        EXPECT_FALSE(result.payload.uncertainIntervals[0].includeMax);
        EXPECT_TRUE(result.payload.visibleIntervals[0].includeMin);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals[0].max, result.payload.uncertainIntervals[1].min);
        EXPECT_TRUE(result.payload.visibleIntervals[0].includeMax);
        EXPECT_FALSE(result.payload.uncertainIntervals[1].includeMin);
    }

    TEST(CurveRegionClipTest, EmptyClipStackPassesThroughArcAndAffineConic)
    {
        const SCArcSegment3d arc{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 1.0, 1.0};
        const auto arcCurve = SCCadCurve3d::FromArcSegment(arc, {0.0, 1.0});
        const auto arcResult = ClipCurveToPolygonRegionsWithStatus(arcCurve, {0.25, 0.75}, {});
        ASSERT_EQ(arcResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(arcResult.payloadValid);
        EXPECT_DOUBLE_EQ(arcResult.payload.visibleIntervals[0].min, 0.25);
        EXPECT_DOUBLE_EQ(arcResult.payload.visibleIntervals[0].max, 0.75);

        const SCAffineConic3d conic({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                   0.0, 1.0, {0.0, 1.0});
        const auto conicCurve = SCCadCurve3d::FromAffineConic(conic);
        const auto conicResult = ClipCurveToPolygonRegionsWithStatus(conicCurve, {0.25, 0.75}, {});
        ASSERT_EQ(conicResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(conicResult.payloadValid);
        EXPECT_DOUBLE_EQ(conicResult.payload.visibleIntervals[0].min, 0.25);
        EXPECT_DOUBLE_EQ(conicResult.payload.visibleIntervals[0].max, 0.75);
    }

    TEST(CurveRegionClipTest, ClassifiesArcStartPointForZeroLengthParameterDomain)
    {
        const SCArcSegment3d arc{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
                                 {1.0, 0.0, 0.0}, 1.0, 1.0};
        const auto curve = SCCadCurve3d::FromArcSegment(arc, {0.0, 1.0});
        SCCurveClipRegion3d region{};
        region.curveToLocal.translation = {-1.0, 0.0, 0.0};
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 0.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().min, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().max, 0.0);
        EXPECT_TRUE(result.payload.uncertainIntervals.empty());

        region.inverted = true;
        const SCCurveClipRegion3d invertedRegions[] = {region};
        const auto excluded = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 0.0}, invertedRegions);
        EXPECT_EQ(excluded.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(excluded.payloadValid);
        EXPECT_TRUE(excluded.payload.visibleIntervals.empty());
    }

    TEST(CurveRegionClipTest, ClassifiesZeroSweepAffineConicAcrossItsWholeRequestedRange)
    {
        const SCAffineConic3d conic({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
                                    {0.0, 1.0, 0.0}, 0.0, 0.0, {0.0, 1.0});
        const auto curve = SCCadCurve3d::FromAffineConic(conic);
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {1.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto visible = ClipCurveToPolygonRegionsWithStatus(curve, {0.25, 0.75}, regions);
        ASSERT_EQ(visible.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(visible.payloadValid);
        ASSERT_EQ(visible.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(visible.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(visible.payload.visibleIntervals.front().min, 0.25);
        EXPECT_DOUBLE_EQ(visible.payload.visibleIntervals.front().max, 0.75);

        region.inverted = true;
        const SCCurveClipRegion3d invertedRegions[] = {region};
        const auto excluded = ClipCurveToPolygonRegionsWithStatus(curve, {0.25, 0.75}, invertedRegions);
        EXPECT_EQ(excluded.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(excluded.payloadValid);
        EXPECT_TRUE(excluded.payload.visibleIntervals.empty());
    }

    TEST(CurveRegionClipTest, ClassifiesSweptConicsProjectedToAPointWithoutRootSearch)
    {
        const SCArcSegment3d arc{{}, {0, 0, 1}, {1, 0, 0}, 1, 2};
        const SCAffineConic3d conic({}, {2, 0, 0}, {0, 1, 0}, 0, 2, {0, 1});
        const SCCadCurve3d curves[] = {SCCadCurve3d::FromArcSegment(arc, {0, 1}),
                                       SCCadCurve3d::FromAffineConic(conic)};
        SCCurveClipRegion3d region{};
        region.curveToLocal.linear = SCMatrix3d{0, 0, 0, 0, 0, 0, 0, 0, 1};
        region.rings = {{{0, -1}, {2, -1}, {2, 1}, {0, 1}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.maxRootIsolationNodes = 1;
        for (const auto& curve : curves)
        {
            region.inverted = false;
            const auto visible = ClipCurveToPolygonRegionsWithStatus(curve, {0, 1}, std::span{&region, 1}, tolerance);
            ASSERT_EQ(visible.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(visible.payloadValid);
            EXPECT_EQ(visible.payload.quality, SCGeometryResultQuality::Exact);
            ASSERT_EQ(visible.payload.visibleIntervals.size(), 1u);
            EXPECT_EQ(visible.payload.visibleIntervals.front().min, 0.0);
            EXPECT_EQ(visible.payload.visibleIntervals.front().max, 1.0);

            region.inverted = true;
            const auto hidden = ClipCurveToPolygonRegionsWithStatus(curve, {0, 1}, std::span{&region, 1}, tolerance);
            EXPECT_EQ(hidden.state, SCGeometryOperationState::NoResult);
            EXPECT_TRUE(hidden.payloadValid);
        }
    }

    TEST(CurveRegionClipTest, UsesTheRemainingLayerInversionAfterSkippingAConstantProjection)
    {
        const SCArcSegment3d arc{{}, {0, 0, 1}, {1, 0, 0}, 1, 2};
        const auto curve = SCCadCurve3d::FromArcSegment(arc, {0, 1});
        SCCurveClipRegion3d regions[2]{};
        regions[0].curveToLocal.linear = SCMatrix3d{0, 0, 0, 0, 0, 0, 0, 0, 1};
        regions[0].rings = {{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}}};
        regions[1].rings = {{{1, -2}, {2, -2}, {2, 2}, {1, 2}}};
        regions[1].inverted = true;
        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0, 1}, regions);
        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        const auto& interval = result.payload.visibleIntervals.front();
        EXPECT_EQ(interval.min, 0.0);
        EXPECT_EQ(interval.max, 1.0);
        EXPECT_FALSE(interval.includeMin);
        EXPECT_TRUE(interval.includeMax);
    }

    TEST(CurveRegionClipTest, EnclosesArcCrossingsInBothSweepDirections)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{0.5, -2.0}, {2.0, -2.0}, {2.0, 2.0}, {0.5, 2.0}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-8;
        tolerance.geometry.distanceEpsilon = 1e-8;
        for (double sweep : {2.0, -2.0})
        {
            const SCArcSegment3d arc{{}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 1.0, sweep};
            const auto curve = SCCadCurve3d::FromArcSegment(arc, {0.0, 1.0});
            const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0},
                std::span{&region, 1}, tolerance);
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
                << static_cast<unsigned>(result.evidence.reasons);
            ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
            ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
            ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
            EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().min, 0.0);
            EXPECT_LT(result.payload.uncertainIntervals.front().min, 0.5235987755982989);
            EXPECT_GT(result.payload.uncertainIntervals.front().max, 0.5235987755982989);
            EXPECT_LE(result.payload.parameterErrorBound, 1e-8);
            EXPECT_LE(result.payload.sourceDistanceErrorBound, 1e-8);
        }
    }

    TEST(CurveRegionClipTest, BoundsFiniteOverlapOnCoincidentConicSupportingLine)
    {
        const SCArcSegment3d arc{{}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 1.0, 2.0};
        const auto curve = SCCadCurve3d::FromArcSegment(arc, {0.0, 1.0});
        SCCurveClipRegion3d region{};
        region.curveToLocal.linear.m11 = 0.0;
        const std::vector<SCPoint2d> ring{{0.5, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.5, 2.0}};
        region.rings = {ring, ring};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-8;
        tolerance.geometry.distanceEpsilon = 1e-8;
        for (bool inverted : {false, true})
        {
            region.inverted = inverted;
            const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0},
                std::span{&region, 1}, tolerance);
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
                << static_cast<unsigned>(result.evidence.reasons);
            ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
            ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
            ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
            const auto& band = result.payload.uncertainIntervals.front();
            EXPECT_LT(band.min, 0.5235987755982989);
            EXPECT_GT(band.max, 0.5235987755982989);
            const auto& visible = result.payload.visibleIntervals.front();
            if (inverted) EXPECT_EQ(visible.max, 1.0);
            else EXPECT_EQ(visible.min, 0.0);
        }
    }

    TEST(CurveRegionClipTest, ProvesArcStartTangencyExactly)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -2.0}, {2.0, -2.0}, {2.0, 2.0}, {1.0, 2.0}}};
        for (double sweep : {2.0, -2.0})
        {
            const SCArcSegment3d arc{{}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 1.0, sweep};
            const auto curve = SCCadCurve3d::FromArcSegment(arc, {0.0, 1.0});
            for (bool inverted : {false, true})
            {
                region.inverted = inverted;
                const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, std::span{&region, 1});
                ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
                ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
                ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
                const auto& interval = result.payload.visibleIntervals.front();
                EXPECT_EQ(interval.min, 0.0);
                EXPECT_EQ(interval.max, inverted ? 1.0 : 0.0);
                EXPECT_EQ(interval.includeMin, !inverted);
                EXPECT_TRUE(interval.includeMax);
            }
        }
    }

    TEST(CurveRegionClipTest, ProvesSingletonArcOnFiniteEdgeWithLowRootBudget)
    {
        const SCArcSegment3d arc{{}, {0, 0, 1}, {1, 0, 0}, 1, 2};
        const auto curve = SCCadCurve3d::FromArcSegment(arc, {0, 1});
        SCCurveClipRegion3d region{};
        region.curveToLocal.linear.m11 = 0.0;
        region.rings = {{{0, 0}, {2, 0}, {2, 1}, {0, 1}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.maxRootIsolationNodes = 1;
        const auto clip = [&] {
            return ClipCurveToPolygonRegionsWithStatus(curve, {0.5, 0.5}, std::span{&region, 1}, tolerance);
        };
        const auto visible = clip();
        ASSERT_EQ(visible.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(visible.payloadValid);
        EXPECT_EQ(visible.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(visible.payload.visibleIntervals.size(), 1u);
        const auto& point = visible.payload.visibleIntervals.front();
        EXPECT_EQ(point.min, 0.5);
        EXPECT_EQ(point.max, 0.5);
        EXPECT_TRUE(point.includeMin);
        EXPECT_TRUE(point.includeMax);

        region.inverted = true;
        const auto hidden = clip();
        EXPECT_EQ(hidden.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(hidden.payloadValid);

        region.inverted = false;
        region.rings = {{{1, 0}, {2, 0}, {2, 1}, {1, 1}}};
        const auto beyondEdge = clip();
        EXPECT_EQ(beyondEdge.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(beyondEdge.payloadValid);
    }

    TEST(CurveRegionClipTest, ProvesSingletonArcOnObliqueFiniteEdgeWithLowRootBudget)
    {
        const SCArcSegment3d arc{{}, {0, 0, 1}, {1, 0, 0}, 1, 2};
        const auto curve = SCCadCurve3d::FromArcSegment(arc, {0, 1});
        SCCurveClipRegion3d region{};
        region.curveToLocal.linear = SCMatrix3d{1, 0, 0, 1, 0, 0, 0, 0, 1};
        region.rings = {{{0, 0}, {2, 2}, {2, 3}, {0, 1}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.maxRootIsolationNodes = 1;
        const auto clip = [&] {
            return ClipCurveToPolygonRegionsWithStatus(curve, {0.5, 0.5}, std::span{&region, 1}, tolerance);
        };
        const auto visible = clip();
        ASSERT_EQ(visible.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(visible.payloadValid);
        EXPECT_EQ(visible.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(visible.payload.visibleIntervals.size(), 1u);
        const auto& point = visible.payload.visibleIntervals.front();
        EXPECT_EQ(point.min, 0.5);
        EXPECT_EQ(point.max, 0.5);
        EXPECT_TRUE(point.includeMin);
        EXPECT_TRUE(point.includeMax);

        region.inverted = true;
        const auto hidden = clip();
        EXPECT_EQ(hidden.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(hidden.payloadValid);

        region.inverted = false;
        region.rings = {{{1, 1}, {2, 2}, {2, 3}, {1, 2}}};
        const auto beyondEdge = clip();
        EXPECT_EQ(beyondEdge.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(beyondEdge.payloadValid);
    }

    TEST(CurveRegionClipTest, RequiresMembershipProofForSingletonConicClip)
    {
        const SCAffineConic3d conic({}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 2.0, {0.0, 1.0});
        const auto curve = SCCadCurve3d::FromAffineConic(conic);
        const double nearBoundary = 0x1.14a280fb5068cp-1;
        SCCurveClipRegion3d region{};
        region.rings = {{{nearBoundary, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {nearBoundary, 1.0}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.maxRootIsolationNodes = 1;
        const auto uncertain = ClipCurveToPolygonRegionsWithStatus(curve, {0.5, 0.5}, std::span{&region, 1}, tolerance);
        EXPECT_EQ(uncertain.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(uncertain.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(uncertain.evidence.reasons, SCGeometryFailureReason::NoProof));

        region.rings.front().front().x = region.rings.front().back().x = 0.5;
        const auto inside = ClipCurveToPolygonRegionsWithStatus(curve, {0.5, 0.5}, std::span{&region, 1}, tolerance);
        EXPECT_EQ(inside.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(inside.payloadValid);
        EXPECT_EQ(inside.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_TRUE(inside.payload.uncertainIntervals.empty());
    }

    TEST(CurveRegionClipTest, EnclosesAffineConicCrossingAtThePeriodSeam)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-8;
        tolerance.geometry.distanceEpsilon = 1e-8;
        for (double axis : {1.0, 2.0})
        {
            const SCAffineConic3d conic({}, {axis, 0.0, 0.0}, {0.0, 1.0, 0.0}, 6.0, 1.0, {0.0, 1.0});
            const auto result = ClipCurveToPolygonRegionsWithStatus(SCCadCurve3d::FromAffineConic(conic),
                {0.0, 1.0}, std::span{&region, 1}, tolerance);
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
                << static_cast<unsigned>(result.evidence.reasons);
            ASSERT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
            ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
            ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
            EXPECT_LT(result.payload.uncertainIntervals.front().min, 0.2831853071795865);
            EXPECT_GT(result.payload.uncertainIntervals.front().max, 0.2831853071795865);
            EXPECT_EQ(result.payload.visibleIntervals.front().max, 1.0);
            EXPECT_LE(result.payload.parameterErrorBound, 1e-8);
            EXPECT_LE(result.payload.sourceDistanceErrorBound, 1e-8);
        }
    }

    TEST(CurveRegionClipTest, EnumeratesSeparatePeriodicTangenciesInNativeParameterOrder)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{1, -2}, {2, -2}, {2, 2}, {1, 2}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-10;
        tolerance.geometry.distanceEpsilon = 1e-10;
        for (double direction : {1.0, -1.0})
        {
            const SCAffineConic3d conic({}, {1, 0, 0}, {0, 1, 0}, 5 * direction, 8 * direction, {2, 6});
            const auto curve = SCCadCurve3d::FromAffineConic(conic);
            for (bool inverted : {false, true})
            {
                region.inverted = inverted;
                const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {2, 6}, std::span{&region, 1}, tolerance);
                ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
                ASSERT_TRUE(result.payloadValid);
                EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
                ASSERT_EQ(result.payload.uncertainIntervals.size(), 2u);
                const auto& first = result.payload.uncertainIntervals[0];
                const auto& second = result.payload.uncertainIntervals[1];
                EXPECT_LE(first.min, 2.641592653589793);
                EXPECT_GE(first.max, 2.641592653589793);
                EXPECT_LE(second.min, 5.783185307179586);
                EXPECT_GE(second.max, 5.783185307179586);
                EXPECT_LT(first.max, second.min);
                EXPECT_EQ(result.payload.visibleIntervals.size(), inverted ? 3u : 0u);
            }
        }
    }

    TEST(CurveRegionClipTest, EnclosesTangencyAtOppositeRadialPoint)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{-2, -2}, {-1, -2}, {-1, 2}, {-2, 2}}};
        const SCAffineConic3d conic({}, {1, 0, 0}, {0, 1, 0}, 2, 2, {0, 1});
        const auto result = ClipCurveToPolygonRegionsWithStatus(SCCadCurve3d::FromAffineConic(conic),
            {0, 1}, std::span{&region, 1});
        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_TRUE(result.payload.visibleIntervals.empty());
        ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
        EXPECT_LE(result.payload.uncertainIntervals.front().min, 0.5707963267948966);
        EXPECT_GT(result.payload.uncertainIntervals.front().max, 0.5707963267948966);
    }

    TEST(CurveRegionClipTest, SeparatesBothCrossingsOfAnObliqueEdge)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{-2, 3}, {3, -2}, {6, 1}, {1, 6}}};
        const SCAffineConic3d conic({}, {1, 0, 0}, {0, 1, 0}, -0.5, 3, {0, 1});
        const auto result = ClipCurveToPolygonRegionsWithStatus(SCCadCurve3d::FromAffineConic(conic),
            {0, 1}, std::span{&region, 1});
        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult)
            << static_cast<unsigned>(result.evidence.reasons);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.uncertainIntervals.size(), 2u);
        const auto& last = result.payload.uncertainIntervals.back();
        // 零相位的根为 1/6，不能精确表示为 double，仍需一个舍入带。
        const auto& first = result.payload.uncertainIntervals.front();
        EXPECT_LE(first.min, 1.0 / 6.0);
        EXPECT_GT(first.max, 1.0 / 6.0);
        EXPECT_LE(last.min, 0.6902654422649655);
        EXPECT_GT(last.max, 0.6902654422649655);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_LE(result.payload.visibleIntervals.front().min, 0.5);
        EXPECT_GE(result.payload.visibleIntervals.front().max, 0.5);
    }

    TEST(CurveRegionClipTest, KeepsRepresentableZeroPhaseCrossingExact)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{-2, 0}, {2, 0}, {2, 2}, {-2, 2}}};
        const SCAffineConic3d conic({}, {1, 0, 0}, {0, 1, 0}, -1, 2, {0, 1});
        const auto curve = SCCadCurve3d::FromAffineConic(conic);
        for (bool inverted : {false, true})
        {
            region.inverted = inverted;
            const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0, 1}, std::span{&region, 1});
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(result.payloadValid);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
            EXPECT_TRUE(result.payload.uncertainIntervals.empty());
            ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
            const auto& interval = result.payload.visibleIntervals.front();
            EXPECT_EQ(interval.min, inverted ? 0 : 0.5);
            EXPECT_EQ(interval.max, inverted ? 0.5 : 1);
            EXPECT_TRUE(interval.includeMin);
            EXPECT_EQ(interval.includeMax, !inverted);
        }
    }

    TEST(CurveRegionClipTest, EnclosesObliqueSupportingEdgeTangency)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{3, -1}, {-1, 2}, {2, 6}, {6, 3}}};
        const SCAffineConic3d conic({}, {1, 0, 0}, {0, 1, 0}, 0, 2, {0, 1});
        const auto curve = SCCadCurve3d::FromAffineConic(conic);
        for (bool inverted : {false, true})
        {
            region.inverted = inverted;
            const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0, 1}, std::span{&region, 1});
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(result.payloadValid);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
            ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
            EXPECT_LT(result.payload.uncertainIntervals.front().min, 0.4636476090008061);
            EXPECT_GT(result.payload.uncertainIntervals.front().max, 0.4636476090008061);
            EXPECT_EQ(result.payload.visibleIntervals.size(), inverted ? 2u : 0u);
        }
    }

    TEST(CurveRegionClipTest, EnclosesTangencyAtSineExtrema)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{-3, 1}, {3, 1}, {3, 2}, {-3, 2}}};
        for (double direction : {1.0, -1.0})
        {
            const SCAffineConic3d conic({}, {2, 0, 0}, {0, direction, 0}, 0, 2 * direction, {0, 1});
            const auto result = ClipCurveToPolygonRegionsWithStatus(SCCadCurve3d::FromAffineConic(conic),
                {0, 1}, std::span{&region, 1});
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(result.payloadValid);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
            EXPECT_TRUE(result.payload.visibleIntervals.empty());
            ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
            EXPECT_LE(result.payload.uncertainIntervals.front().min, 0.7853981633974483);
            EXPECT_GT(result.payload.uncertainIntervals.front().max, 0.7853981633974483);
        }
    }

    TEST(CurveRegionClipTest, CoversDistinctTransverseEventsAcrossTwoPeriodSeams)
    {
        SCCurveClipRegion3d region{};
        region.rings = {{{-2, 0}, {2, 0}, {2, 2}, {-2, 2}}};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-7;
        tolerance.geometry.distanceEpsilon = 1e-7;
        for (double direction : {1.0, -1.0})
        {
            const SCAffineConic3d conic({}, {1, 0, 0}, {0, direction, 0}, 5 * direction, 8 * direction, {2, 6});
            const auto result = ClipCurveToPolygonRegionsWithStatus(SCCadCurve3d::FromAffineConic(conic),
                {2, 6}, std::span{&region, 1}, tolerance);
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(result.payloadValid);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
            ASSERT_EQ(result.payload.uncertainIntervals.size(), 3u);
            const std::array expected{2.641592653589793, 4.21238898038469, 5.783185307179586};
            for (std::size_t i = 0; i < expected.size(); ++i)
            {
                const auto& band = result.payload.uncertainIntervals[i];
                EXPECT_LE(band.min, expected[i]);
                EXPECT_GT(band.max, expected[i]);
                if (i > 0) EXPECT_LT(result.payload.uncertainIntervals[i - 1].max, band.min);
            }
            ASSERT_EQ(result.payload.visibleIntervals.size(), 2u);
            EXPECT_LT(result.payload.visibleIntervals[0].min, 3.0);
            EXPECT_GT(result.payload.visibleIntervals[0].max, 3.0);
            EXPECT_EQ(result.payload.visibleIntervals[1].max, 6.0);
            EXPECT_LE(result.payload.parameterErrorBound, tolerance.geometry.parameterEpsilon);
            EXPECT_LE(result.payload.sourceDistanceErrorBound, tolerance.geometry.distanceEpsilon);
        }
    }

    TEST(CurveRegionClipTest, RejectsSweepsOutsidePublishedAngleRange)
    {
        const SCArcSegment3d arc{{}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 1.0, 9.0};
        const auto curve = SCCadCurve3d::FromArcSegment(arc, {0.0, 1.0});
        SCCurveClipRegion3d region{};
        region.rings = {{{-2.0, -2.0}, {2.0, -2.0}, {2.0, 2.0}, {-2.0, 2.0}}};
        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, std::span{&region, 1});
        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::UnsupportedCurve));
    }

    TEST(CurveRegionClipTest, ClipsContinuousDegreeOneNurbsAcrossSimpleKnotSpans)
    {
        const SCNurbsCurve3d nurbs(1,
            {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {4.0, 0.0, 0.0}},
            {0.0, 0.0, 0.5, 0.5, 1.0, 1.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -1.0}, {3.0, -1.0}, {3.0, 1.0}, {1.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().min, 0.25);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().max, 0.75);
    }

    TEST(CurveRegionClipTest, ClipsWeightedDegreeOneNurbsUsingItsRationalParameterMap)
    {
        const SCNurbsCurve3d nurbs(1, {{0.0, 0.0, 0.0}, {4.0, 0.0, 0.0}},
                                    {0.0, 0.0, 1.0, 1.0}, {1.0, 3.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        SCCurveClipRegion3d region{};
        region.rings = {{{2.0, -1.0}, {4.0, -1.0}, {4.0, 1.0}, {2.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(result.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().min, 0.25);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().max, 1.0);
    }

    TEST(CurveRegionClipTest, ReturnsVerifiedBandForNonRepresentableRationalNurbsParameter)
    {
        const SCNurbsCurve3d nurbs(1, {{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}},
                                    {0.0, 0.0, 1.0, 1.0}, {1.0, 2.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -1.0}, {3.0, -1.0}, {3.0, 1.0}, {1.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-6;
        tolerance.geometry.distanceEpsilon = 1e-6;

        const auto result = ClipCurveToPolygonRegionsWithStatus(
            curve, {0.0, 1.0}, regions, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        ASSERT_EQ(result.payload.uncertainIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(result.payload.uncertainIntervals.front().min,
                         std::nextafter(0.2, -std::numeric_limits<double>::infinity()));
        EXPECT_DOUBLE_EQ(result.payload.uncertainIntervals.front().max, 0.2);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().min, 0.2);
        EXPECT_DOUBLE_EQ(result.payload.visibleIntervals.front().max, 1.0);
        EXPECT_LE(result.payload.parameterErrorBound, tolerance.geometry.parameterEpsilon);
        EXPECT_LE(result.payload.sourceDistanceErrorBound, tolerance.geometry.distanceEpsilon);
    }

    TEST(CurveRegionClipTest, PreservesIsolatedContactAtContinuousFullMultiplicityKnot)
    {
        const SCNurbsCurve3d nurbs(1,
            {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}},
            {0.0, 0.0, 0.5, 0.5, 1.0, 1.0}, {1.0, 2.0, 3.0, 1.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        SCCurveClipRegion3d region{};
        region.rings = {{{1.0, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {1.0, 1.0}}};
        const auto ordinary = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, std::span{&region, 1});
        ASSERT_EQ(ordinary.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(ordinary.payloadValid);
        EXPECT_EQ(ordinary.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(ordinary.payload.visibleIntervals.size(), 1u);
        const auto& point = ordinary.payload.visibleIntervals.front();
        EXPECT_EQ(point.min, 0.5);
        EXPECT_EQ(point.max, 0.5);
        EXPECT_TRUE(point.includeMin);
        EXPECT_TRUE(point.includeMax);

        region.inverted = true;
        const auto inverted = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, std::span{&region, 1});
        ASSERT_EQ(inverted.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(inverted.payloadValid);
        EXPECT_EQ(inverted.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(inverted.payload.visibleIntervals.size(), 2u);
        const auto& left = inverted.payload.visibleIntervals[0];
        const auto& right = inverted.payload.visibleIntervals[1];
        EXPECT_EQ(left.min, 0.0);
        EXPECT_EQ(left.max, 0.5);
        EXPECT_EQ(right.min, 0.5);
        EXPECT_EQ(right.max, 1.0);
        EXPECT_TRUE(left.includeMin);
        EXPECT_FALSE(left.includeMax);
        EXPECT_FALSE(right.includeMin);
        EXPECT_TRUE(right.includeMax);
    }

    TEST(CurveRegionClipTest, RejectsDiscontinuousDegreeOneNurbsClipAsUnsupported)
    {
        const SCNurbsCurve3d nurbs(1,
            {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {3.0, 0.0, 0.0}},
            {0.0, 0.0, 0.5, 0.5, 1.0, 1.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {3.0, -1.0}, {3.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::UnsupportedCurve));
    }

    TEST(CurveRegionClipTest, LeavesHigherDegreeNurbsClippingUnsupported)
    {
        const SCNurbsCurve3d nurbs(2,
            {{0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, {1.0, 0.0, 0.0}},
            {0.0, 0.0, 0.0, 1.0, 1.0, 1.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::UnsupportedCurve));
    }

    TEST(CurveRegionClipTest, ValidatesRegionsBeforeRejectingUnsupportedNurbsClipping)
    {
        const SCNurbsCurve3d nurbs(1, {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 0.0, 1.0, 1.0});
        const auto curve = SCCadCurve3d::FromNurbs(nurbs);
        SCCurveClipRegion3d invalidRegion{};
        invalidRegion.rings = {{{0.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}, {1.0, 0.0}}};
        const SCCurveClipRegion3d regions[] = {invalidRegion};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::TopologyInvalid));
    }

    TEST(CurveRegionClipTest, ZeroLengthParameterRangeClassifiesItsSinglePoint)
    {
        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.rings = {{{0.0, -1.0}, {0.75, -1.0}, {0.75, 1.0}, {0.0, 1.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        SCCadGeometryTolerance tolerance{};
        tolerance.maxRootIsolationNodes = 1;
        const auto visible = ClipCurveToPolygonRegionsWithStatus(curve, {0.5, 0.5}, regions, tolerance);
        ASSERT_EQ(visible.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(visible.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(visible.payload.visibleIntervals[0].min, 0.5);
        EXPECT_DOUBLE_EQ(visible.payload.visibleIntervals[0].max, 0.5);
        EXPECT_TRUE(visible.payload.visibleIntervals[0].includeMin);
        EXPECT_TRUE(visible.payload.visibleIntervals[0].includeMax);

        const auto hidden = ClipCurveToPolygonRegionsWithStatus(curve, {1.0, 1.0}, regions, tolerance);
        EXPECT_EQ(hidden.state, SCGeometryOperationState::NoResult);
        EXPECT_TRUE(hidden.payloadValid);
    }

    TEST(CurveRegionClipTest, NearestReturnsVerifiedCandidateForNonRepresentableOptimum)
    {
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}, {0.0, 1.0});
        const SCCurveRegionClipInterval intervals[] = {{0.0, 1.0, true, true}};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.parameterEpsilon = 1e-10;
        tolerance.geometry.distanceEpsilon = 1e-10;

        const auto result = ProjectPointToCurveClipIntervalsWithStatus(
            line, SCTransform3d::Identity(), {1.0, 0.0, 0.0}, intervals, tolerance);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_TRUE(result.payload.attained);
        EXPECT_NEAR(result.payload.parameter, 1.0 / 3.0, tolerance.geometry.parameterEpsilon);
        EXPECT_LE(result.payload.pointErrorBound, tolerance.geometry.distanceEpsilon);
        EXPECT_DOUBLE_EQ(result.payload.minimumDistanceSquaredLowerBound, 0.0);
        EXPECT_DOUBLE_EQ(result.payload.minimumDistanceSquaredUpperBound, 0.0);
    }

    TEST(CurveRegionClipTest, NearestChecksPositionErrorFromRoundingTheOptimalParameter)
    {
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{-0x1p54, 0.0, 0.0}, {0x1.8p55, 0.0, 0.0}}, {0.0, 1.0});
        const SCCurveRegionClipInterval intervals[] = {{0.0, 1.0, true, true}};
        SCCadGeometryTolerance tolerance{};
        tolerance.geometry.distanceEpsilon = 0.1;
        const auto rejected = ProjectPointToCurveClipIntervalsWithStatus(
            line, SCTransform3d::Identity(), {}, intervals, tolerance);
        EXPECT_EQ(rejected.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(rejected.payloadValid);

        tolerance.geometry.distanceEpsilon = 1.0;
        const auto accepted = ProjectPointToCurveClipIntervalsWithStatus(
            line, SCTransform3d::Identity(), {}, intervals, tolerance);
        ASSERT_EQ(accepted.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(accepted.payloadValid);
        EXPECT_EQ(accepted.payload.quality, SCGeometryResultQuality::VerifiedApproximation);
        EXPECT_EQ(accepted.payload.queryPoint.x, -1.0);
        EXPECT_EQ(accepted.payload.pointErrorBound, 1.0);
    }

    TEST(CurveRegionClipTest, NearestKeepsExactResultWithUnrepresentableBackupEndpoint)
    {
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0});
        const double limit = std::numeric_limits<double>::max();
        auto mapping = SCTransform3d::Identity();
        mapping.linear.m00 = limit;
        const SCCurveRegionClipInterval intervals[] = {{0.0, 1.0, true, true}};
        SCCadGeometryTolerance tolerance{};
        // 备用端点满足参数容差，但坐标无法表示。
        tolerance.geometry.parameterEpsilon = 1.0;
        const auto result = ProjectPointToCurveClipIntervalsWithStatus(
            line, mapping, {limit, 0.0, 0.0}, intervals, tolerance);
        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
        EXPECT_EQ(result.payload.parameter, 0.0);
        EXPECT_EQ(result.payload.queryPoint.x, limit);
        EXPECT_EQ(result.payload.minimumDistanceSquaredUpperBound, 0.0);
    }

    TEST(CurveRegionClipTest, NearestAtFiniteParameterLimitsDoesNotRaiseOverflow)
    {
        const double limit = std::numeric_limits<double>::max();
        const auto line = SCLineCurve3d::FromLine(
            SCLine3d{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {-limit, limit});
        struct RestoreEnvironment
        {
            std::fenv_t saved{};
            bool valid{std::feholdexcept(&saved) == 0};
            ~RestoreEnvironment() { if (valid) std::fesetenv(&saved); }
        } restore;
        if (!restore.valid) GTEST_SKIP() << "floating point environment is unavailable";
        for (const double endpoint : {-limit, limit})
        {
            const SCCurveRegionClipInterval intervals[] = {{endpoint, endpoint, true, true}};
            const auto result = ProjectPointToCurveClipIntervalsWithStatus(
                line, SCTransform3d::Identity(), {endpoint, 0.0, 0.0}, intervals);
            const int overflow = std::fetestexcept(FE_OVERFLOW);
            ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(result.payloadValid);
            EXPECT_EQ(result.payload.quality, SCGeometryResultQuality::Exact);
            EXPECT_EQ(result.payload.parameter, endpoint);
            EXPECT_EQ(overflow, 0);
        }
    }

    TEST(CurveRegionClipTest, KeepsCallerFloatingPointControlSettings)
    {
        struct RestoreEnvironment
        {
            int rounding{std::fegetround()};
#if defined(_M_IX86) || defined(_M_X64) || defined(__SSE__)
            unsigned int control{_mm_getcsr()};
#endif
            ~RestoreEnvironment()
            {
#if defined(_M_IX86) || defined(_M_X64) || defined(__SSE__)
                _mm_setcsr(control);
#endif
                if (rounding != -1) std::fesetround(rounding);
            }
        } restore;

        const bool changedRounding = std::fesetround(FE_DOWNWARD) == 0;
        if (!changedRounding) GTEST_SKIP() << "rounding mode change is unavailable";
#if defined(_M_IX86) || defined(_M_X64) || defined(__SSE__)
        constexpr unsigned int kFlushToZero = 1u << 15;
        constexpr unsigned int kDenormalsAreZero = 1u << 6;
        const unsigned int requested = _mm_getcsr() | kFlushToZero | kDenormalsAreZero;
        _mm_setcsr(requested);
        const unsigned int activeControl = _mm_getcsr();
#endif

        const auto curve = SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0.0, 0.5, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 1.0}));
        SCCurveClipRegion3d region{};
        region.curveToLocal.linear.m11 = std::numeric_limits<double>::min();
        region.rings = {{{0.0, -1.0}, {1.0, -1.0}, {1.0, 0.0}, {0.0, 0.0}}};
        const SCCurveClipRegion3d regions[] = {region};

        const auto result = ClipCurveToPolygonRegionsWithStatus(curve, {0.0, 1.0}, regions);

        EXPECT_EQ(result.state, SCGeometryOperationState::NoResult);
        EXPECT_EQ(std::fegetround(), FE_DOWNWARD);
#if defined(_M_IX86) || defined(_M_X64) || defined(__SSE__)
        EXPECT_EQ(_mm_getcsr(), activeControl);
#endif
    }

}
