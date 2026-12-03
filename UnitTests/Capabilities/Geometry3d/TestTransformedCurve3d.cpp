#include "Core/Projection.h"
#include "Core/CadGeometry.h"
#include "Core/Validation.h"
#include "Core/Measure.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Geometry3d/SCTransformedCurve3d.h"

#include <gtest/gtest.h>

#include <numbers>
#include <limits>

namespace Geometry
{
    TEST(TransformedCurve3dTest, AffineConicValidationBoundsClipAndTransformedProjectionCompose)
    {
        const SCAffineConic3d source({0,0,0}, {2,0,0}, {0,1,0},
                                     0.0, 2.0 * std::numbers::pi, {0.0,1.0});
        const auto validation = ValidateCadGeometry(source, SCCadGeometryTolerance{});
        ASSERT_EQ(validation.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(validation.payloadValid);
        EXPECT_TRUE(validation.payload.valid);

        const auto cadCurve = SCCadCurve3d::FromAffineConic(source);
        const auto bounds = BoundsWithStatus(cadCurve, {0.1,0.9});
        ASSERT_EQ(bounds.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(bounds.payloadValid);
        EXPECT_EQ(bounds.payload.quality, SCGeometryResultQuality::Conservative);
        EXPECT_TRUE(bounds.payload.coverageProven);

        const auto clipped = ClipCurveToDepthRangeWithStatus(
            cadCurve, {0,0,0}, {0,0,1}, -0.1, 0.1);
        ASSERT_EQ(clipped.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(clipped.payloadValid);
        EXPECT_EQ(clipped.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(clipped.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(clipped.payload.visibleIntervals.front().parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(clipped.payload.visibleIntervals.front().parameterRange.max, 1.0);

        const SCTransform3d transform{SCMatrix3d::FromRows({2,1,0},{0,1,0},{0,0,1}),
                                      {1,-2,3}};
        const auto view = TransformCurveParameterRangeWithStatus(
            cadCurve, clipped.payload.visibleIntervals.front().parameterRange, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);
        const SCPoint3d query = view.payload.curve->PointAt(0.37);
        ASSERT_TRUE(query.IsValid());
        const auto projected = ProjectPointToCurveWithStatus(query, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        ASSERT_TRUE(projected.payload.success);
        EXPECT_GE(projected.payload.parameter, 0.0);
        EXPECT_LE(projected.payload.parameter, 1.0);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        if (projected.evidence.optimality != SCGeometryEvidenceState::Verified)
            EXPECT_TRUE(HasGeometryFailureReason(projected.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(TransformedCurve3dTest, PeriodicNurbsBoundsClipAndTransformProjectionStayInSourceDomain)
    {
        const SCNurbsCurve3d source(
            3, {{1,0,0},{0,1,0},{-1,0,0},{0,-1,0},{1,0,0},{0,1,0},{-1,0,0}},
            {-3,-2,-1,0,1,2,3,4,5,6,7}, true);
        const auto contract = source.ValidatePeriodicContract();
        ASSERT_EQ(contract.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(contract.payloadValid);
        ASSERT_TRUE(contract.payload.valid);
        const auto cadCurve = SCCadCurve3d::FromNurbs(source);

        const auto bounds = BoundsWithStatus(cadCurve, {0.0, 4.0});
        ASSERT_EQ(bounds.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(bounds.payloadValid);
        EXPECT_TRUE(bounds.payload.coverageProven);
        EXPECT_EQ(bounds.payload.quality, SCGeometryResultQuality::Conservative);

        const auto clipped = ClipCurveToDepthRangeWithStatus(
            cadCurve, {0,0,0}, {0,0,1}, -1.0, 1.0);
        ASSERT_EQ(clipped.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(clipped.payloadValid);
        EXPECT_EQ(clipped.payload.quality, SCGeometryResultQuality::Exact);
        ASSERT_EQ(clipped.payload.visibleIntervals.size(), 1u);
        EXPECT_DOUBLE_EQ(clipped.payload.visibleIntervals.front().parameterRange.min, 0.0);
        EXPECT_DOUBLE_EQ(clipped.payload.visibleIntervals.front().parameterRange.max, 4.0);

        const auto normalized = source.NormalizeParameter(4.25);
        ASSERT_EQ(normalized.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(normalized.payloadValid);
        EXPECT_DOUBLE_EQ(normalized.payload.parameter, 0.25);
        const auto sourcePoint = source.PointAt(normalized.payload.parameter);
        ASSERT_TRUE(sourcePoint.IsValid());

        const SCTransform3d transform{SCMatrix3d::FromRows({2,0,0},{0,1,0},{0,0,1}),
                                      {1,-2,3}};
        const auto view = TransformCurveParameterRangeWithStatus(
            *cadCurve.SourceCurve(), clipped.payload.visibleIntervals.front().parameterRange, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);
        ASSERT_TRUE(view.payload.curve->IsPeriodic());
        const auto startPoint = view.payload.curve->PointAt(0.0);
        const auto endPoint = view.payload.curve->PointAt(4.0);
        ASSERT_TRUE(startPoint.IsValid());
        ASSERT_TRUE(endPoint.IsValid());
        EXPECT_TRUE(startPoint.AlmostEquals(endPoint, 1e-10));

        const SCPoint3d query = view.payload.curve->PointAt(0.5);
        ASSERT_TRUE(query.IsValid());
        const auto projected = ProjectPointToCurveWithStatus(query, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        ASSERT_TRUE(projected.payload.success);
        EXPECT_GE(projected.payload.parameter, 0.0);
        EXPECT_LE(projected.payload.parameter, 4.0);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        if (projected.evidence.optimality != SCGeometryEvidenceState::Verified)
            EXPECT_TRUE(HasGeometryFailureReason(projected.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(TransformedCurve3dTest, ProjectsWrappedLineInTransformedMetricAnalytically)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{0,0,0},{1,0,0}}, {-2.0,3.0});
        const SCTransform3d transform{SCMatrix3d::FromRows({2,0,0},{1,1,0},{0,0,1}), {}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {-2.0,3.0}, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({1,2,0}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_NEAR(projected.payload.parameter, 0.8, 1e-12);
        EXPECT_NEAR(projected.payload.point.x, 1.6, 1e-12);
        EXPECT_NEAR(projected.payload.point.y, 0.8, 1e-12);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, ProjectsDegreeOneNurbsGloballyInTransformedMetric)
    {
        const SCNurbsCurve3d source(1, {{0, 0, 0}, {1, 1, 0}, {2, 0, 0}},
                                    {0, 0, 0.5, 1, 1});
        const SCTransform3d transform{SCMatrix3d::FromRows({2, 0, 0}, {1, 1, 0}, {0, 0, 1}), {}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({2, 1, 0}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_NEAR(projected.payload.parameter, 0.375, 1e-12);
        EXPECT_NEAR(projected.payload.point.x, 1.5, 1e-12);
        EXPECT_NEAR(projected.payload.point.y, 1.5, 1e-12);
        EXPECT_NEAR(projected.payload.distanceSquared, 0.5, 1e-12);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, MapsRationalDegreeOneProjectionBackToSourceParameter)
    {
        const SCNurbsCurve3d source(1, {{0, 0, 0}, {2, 0, 0}},
                                    {0, 0, 1, 1}, {1, 3});
        const SCTransform3d transform{SCMatrix3d::FromRows({2, 0, 0}, {0, 1, 0}, {0, 0, 1}), {}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {0.1, 0.8}, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({2, 1, 0}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_NEAR(projected.payload.parameter, 0.25, 1e-12);
        EXPECT_NEAR(projected.payload.point.x, 2.0, 1e-12);
        EXPECT_NEAR(projected.payload.point.y, 0.0, 1e-12);
        EXPECT_NEAR(projected.payload.distanceSquared, 1.0, 1e-12);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, NestedDegreeOneNurbsProjectionIsGloballyOptimal)
    {
        const SCNurbsCurve3d source(1, {{0, 0, 0}, {1, 1, 0}, {2, 0, 0}},
                                    {0, 0, 0.5, 1, 1});
        const SCTransform3d first{SCMatrix3d::FromRows({2, 0, 0}, {1, 1, 0}, {0, 0, 1}),
                                  {0.125, -0.25, 0.5}};
        const SCTransform3d second{SCMatrix3d::FromRows({1, 0.5, 0}, {0, 2, 0}, {0, 0, 1}),
                                   {-0.375, 0.25, -0.5}};
        const auto firstView = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, first);
        ASSERT_EQ(firstView.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(firstView.payloadValid);
        const auto nestedView = TransformCurveParameterRangeWithStatus(
            *firstView.payload.curve, {0.0, 1.0}, second);
        ASSERT_EQ(nestedView.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nestedView.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({1.875, 2.75, 0.0}, *nestedView.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_NEAR(projected.payload.parameter, 0.375, 1e-12);
        EXPECT_NEAR(projected.payload.distanceSquared, 0.0, 1e-24);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, NestedProjectionDistanceUnderflowDoesNotProveOptimality)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{0, 0, 0}, {1, 0, 0}}, {0.0, 1.0});
        const auto inner = TransformCurveParameterRangeWithStatus(
            source, {0.0, 1.0}, SCTransform3d::Identity());
        ASSERT_EQ(inner.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(inner.payloadValid);
        const auto nested = TransformCurveParameterRangeWithStatus(
            *inner.payload.curve, {0.0, 1.0}, SCTransform3d::Identity());
        ASSERT_EQ(nested.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nested.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({0.0, 1e-200, 0.0}, *nested.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_EQ(projected.payload.distanceSquared, 0.0);
        EXPECT_NE(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, NestedConicRoundingDoesNotClaimGlobalOptimality)
    {
        const SCAffineConic3d source({0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                     0.0, 2.0 * std::numbers::pi, {0.0, 1.0});
        const SCTransform3d inner{SCMatrix3d::Identity(), {1e16, 1e16, 0.0}};
        const SCTransform3d outer{SCMatrix3d::Identity(), {-1e16, -1e16, 0.0}};
        const auto innerView = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, inner);
        ASSERT_EQ(innerView.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(innerView.payloadValid);
        const auto nestedView = TransformCurveParameterRangeWithStatus(
            *innerView.payload.curve, {0.0, 1.0}, outer);
        ASSERT_EQ(nestedView.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nestedView.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({3.0, 1.25, 0.0}, *nestedView.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_NE(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, BoundsRespectRequestedSubrangeThroughNestedViews)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{0, 0, 0}, {1, 0, 0}}, {-10.0, 10.0});
        const auto inner = TransformCurveParameterRangeWithStatus(
            source, {-10.0, 10.0}, SCTransform3d::Translation({10, 0, 0}));
        ASSERT_EQ(inner.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(inner.payloadValid);
        const SCTransform3d outerTransform{
            SCMatrix3d::FromRows({2, 0, 0}, {0, 1, 0}, {0, 0, 1}), {}};
        const auto nested = TransformCurveParameterRangeWithStatus(
            *inner.payload.curve, {-10.0, 10.0}, outerTransform);
        ASSERT_EQ(nested.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nested.payloadValid);

        const auto bounds = BoundsWithStatus(*nested.payload.curve, {-1.0, 1.0});
        ASSERT_EQ(bounds.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(bounds.payloadValid);
        ASSERT_TRUE(bounds.payload.coverageProven);
        EXPECT_EQ(bounds.payload.parameterRange.min, -1.0);
        EXPECT_EQ(bounds.payload.parameterRange.max, 1.0);
        EXPECT_LE(bounds.payload.box.MinPoint().x, 18.0);
        EXPECT_GE(bounds.payload.box.MaxPoint().x, 22.0);
        EXPECT_GT(bounds.payload.box.MinPoint().x, 17.0);
        EXPECT_LT(bounds.payload.box.MaxPoint().x, 23.0);

        const auto fullBounds = BoundsWithStatus(
            *nested.payload.curve, nested.payload.curve->ParameterRange());
        ASSERT_EQ(fullBounds.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(fullBounds.payloadValid);
        EXPECT_GT(bounds.payload.box.MinPoint().x, fullBounds.payload.box.MinPoint().x);
        EXPECT_LT(bounds.payload.box.MaxPoint().x, fullBounds.payload.box.MaxPoint().x);
    }

    TEST(TransformedCurve3dTest, BoundsFailClosedWhenAnyTransformedCornerOverflows)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{0, 0, 0}, {1, 0, 0}}, {-2.0, 2.0});
        const SCTransform3d transform{
            SCMatrix3d::FromRows({1e308, 0, 0}, {0, 1, 0}, {0, 0, 1}), {}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {-2.0, 2.0}, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto bounds = BoundsWithStatus(
            *view.payload.curve, view.payload.curve->ParameterRange());
        EXPECT_EQ(bounds.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(bounds.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(bounds.evidence.reasons, SCGeometryFailureReason::Unrepresentable));
    }

    TEST(TransformedCurve3dTest, FactoryReportsSpecificInvalidInputReasons)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{0, 0, 0}, {1, 0, 0}}, {0.0, 1.0});
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const SCTransform3d nonFiniteTransform{SCMatrix3d::Identity(), {nan, 0, 0}};
        const auto badTransform = TransformCurveParameterRangeWithStatus(
            source, {0.0, 1.0}, nonFiniteTransform);
        EXPECT_EQ(badTransform.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(badTransform.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(badTransform.evidence.reasons, SCGeometryFailureReason::NonFinite));

        const auto invalidRange = TransformCurveParameterRangeWithStatus(
            source, {-1.0, 2.0}, SCTransform3d::Identity());
        EXPECT_EQ(invalidRange.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(invalidRange.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(invalidRange.evidence.reasons,
                                             SCGeometryFailureReason::InvalidParameterRange));

        const auto nonFiniteSource = SCLineCurve3d::FromLine(
            SCLine3d{{nan, 0, 0}, {1, 0, 0}}, {0.0, 1.0});
        const auto badSource = TransformCurveParameterRangeWithStatus(
            nonFiniteSource, {0.0, 1.0}, SCTransform3d::Identity());
        EXPECT_EQ(badSource.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(badSource.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(badSource.evidence.reasons, SCGeometryFailureReason::NonFinite));
    }

    TEST(TransformedCurve3dTest, EvaluationReportsSpecificInputFailures)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{0, 0, 0}, {1, 0, 0}}, {0.0, 1.0});
        const auto view = TransformCurveParameterRangeWithStatus(
            source, {0.0, 1.0}, SCTransform3d::Identity());
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);
        const auto* transformed = dynamic_cast<const SCTransformedCurve3d*>(view.payload.curve.get());
        ASSERT_NE(transformed, nullptr);

        auto invalidTolerance = SCCadGeometryTolerance{};
        invalidTolerance.geometry.distanceEpsilon = -1.0;
        const auto badTolerance = transformed->EvaluateWithStatus(0.5, 0, invalidTolerance);
        EXPECT_EQ(badTolerance.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(badTolerance.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(badTolerance.evidence.reasons, SCGeometryFailureReason::InvalidInput));

        const auto nonFiniteParameter = transformed->EvaluateWithStatus(
            std::numeric_limits<double>::quiet_NaN(), 0);
        EXPECT_EQ(nonFiniteParameter.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(nonFiniteParameter.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(nonFiniteParameter.evidence.reasons, SCGeometryFailureReason::NonFinite));

        const auto outsideRange = transformed->EvaluateWithStatus(1.5, 0);
        EXPECT_EQ(outsideRange.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(outsideRange.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(outsideRange.evidence.reasons,
                                             SCGeometryFailureReason::InvalidParameterRange));

        const auto invalidOrder = transformed->EvaluateWithStatus(0.5, 3);
        EXPECT_EQ(invalidOrder.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(invalidOrder.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(invalidOrder.evidence.reasons, SCGeometryFailureReason::InvalidInput));
    }

    TEST(TransformedCurve3dTest, NestedEvaluationPropagatesUnrepresentableSourceFailure)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{2, 0, 0}, {0, 1, 0}}, {0.0, 1.0});
        const SCTransform3d overflowing{SCMatrix3d::FromRows({1e308, 0, 0}, {0, 1, 0}, {0, 0, 1}), {}};
        const auto inner = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, overflowing);
        ASSERT_EQ(inner.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(inner.payloadValid);
        const auto outer = TransformCurveParameterRangeWithStatus(
            *inner.payload.curve, {0.0, 1.0}, SCTransform3d::Identity());
        ASSERT_EQ(outer.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(outer.payloadValid);

        const auto* transformed = dynamic_cast<const SCTransformedCurve3d*>(outer.payload.curve.get());
        ASSERT_NE(transformed, nullptr);
        const auto evaluation = transformed->EvaluateWithStatus(0.5, 1);
        EXPECT_EQ(evaluation.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(evaluation.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(evaluation.evidence.reasons,
                                             SCGeometryFailureReason::Unrepresentable));
    }

    TEST(TransformedCurve3dTest, DoesNotClaimGlobalOptimalityAcrossDiscontinuousNurbsKnot)
    {
        const SCNurbsCurve3d source(1, {{0, 0, 0}, {1, 0, 0}, {10, 0, 0}, {11, 0, 0}},
                                    {0, 0, 0.5, 0.5, 1, 1});
        const auto view = TransformCurveParameterRangeWithStatus(
            source, {0.0, 1.0}, SCTransform3d::Identity());
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({1, 1, 0}, *view.payload.curve);
        EXPECT_NE(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, ProjectsCollapsedNurbsAsVerifiedSinglePoint)
    {
        const SCNurbsCurve3d source(1, {{0, 0, 0}, {2, 1, 3}}, {0, 0, 1, 1});
        const SCTransform3d collapse{SCMatrix3d::FromRows({0, 0, 0}, {0, 0, 0}, {0, 0, 0}),
                                     {4, -2, 7}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, collapse);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({5, -2, 7}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_DOUBLE_EQ(projected.payload.parameter, 0.0);
        EXPECT_DOUBLE_EQ(projected.payload.point.x, 4.0);
        EXPECT_DOUBLE_EQ(projected.payload.point.y, -2.0);
        EXPECT_DOUBLE_EQ(projected.payload.point.z, 7.0);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, ProjectsExactlyCollapsedConicAxesAsVerifiedSinglePoint)
    {
        const SCAffineConic3d source({1, 2, 3}, {2, 0, 0}, {0, 4, 0},
                                     0.0, 2.0 * std::numbers::pi, {0.0, 1.0});
        const SCTransform3d collapsePlane{SCMatrix3d::FromRows({0, 0, 0}, {0, 0, 0}, {0, 0, 1}),
                                          {4, -2, 7}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {0.2, 0.8}, collapsePlane);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({5, -2, 9}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_DOUBLE_EQ(projected.payload.parameter, 0.2);
        EXPECT_DOUBLE_EQ(projected.payload.point.x, 4.0);
        EXPECT_DOUBLE_EQ(projected.payload.point.y, -2.0);
        EXPECT_DOUBLE_EQ(projected.payload.point.z, 10.0);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, ProjectsUniformlyTransformedConicAsVerifiedCircle)
    {
        const SCAffineConic3d source({0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                     0.0, 2.0 * std::numbers::pi, {0.0, 1.0});
        const SCTransform3d transform{SCMatrix3d::FromRows({0, -2, 0}, {2, 0, 0}, {0, 0, 2}),
                                      {1, -1, 0}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({4, -1, 0}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_NEAR(projected.payload.parameter, 0.75, 1e-12);
        EXPECT_NEAR(projected.payload.point.x, 3.0, 1e-12);
        EXPECT_NEAR(projected.payload.point.y, -1.0, 1e-12);
        EXPECT_NEAR(projected.payload.point.z, 0.0, 1e-12);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);

        const SCArcSegment3d arc{{0, 0, 0}, {0, 0, 1}, {1, 0, 0}, 1.0,
                                 std::numbers::pi / 2.0};
        const auto arcCurve = SCCadCurve3d::FromArcSegment(arc, {2.0, 4.0});
        const auto arcView = TransformCurveParameterRangeWithStatus(
            arcCurve, {2.0, 4.0}, SCTransform3d::Identity());
        ASSERT_EQ(arcView.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(arcView.payloadValid);
        const double diagonal = std::sqrt(0.5);
        const auto arcProjection = ProjectPointToCurveWithStatus(
            {diagonal, diagonal, 0.0}, *arcView.payload.curve);
        ASSERT_EQ(arcProjection.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(arcProjection.payloadValid);
        EXPECT_NEAR(arcProjection.payload.parameter, 3.0, 1e-12);
        EXPECT_NEAR(arcProjection.payload.distanceSquared, 0.0, 1e-24);
        EXPECT_EQ(arcProjection.evidence.optimality, SCGeometryEvidenceState::Verified);

        const SCTransform3d innerTransform{SCMatrix3d::FromRows({2, 0, 0}, {0, 2, 0}, {0, 0, 2}),
                                           {3, 0, 0}};
        const auto inner = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, innerTransform);
        ASSERT_EQ(inner.state, SCGeometryOperationState::HasResult);
        const SCTransform3d outerTransform{SCMatrix3d::FromRows({0, -1, 0}, {1, 0, 0}, {0, 0, 1}),
                                           {0, 4, 0}};
        const auto nested = TransformCurveParameterRangeWithStatus(
            *inner.payload.curve, {0.0, 1.0}, outerTransform);
        ASSERT_EQ(nested.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nested.payloadValid);
        const auto nestedProjection = ProjectPointToCurveWithStatus(
            {-2, 7, 0}, *nested.payload.curve);
        ASSERT_EQ(nestedProjection.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nestedProjection.payloadValid);
        EXPECT_TRUE(nestedProjection.payload.success);
        EXPECT_NEAR(nestedProjection.payload.parameter, 0.25, 1e-12);
        EXPECT_NEAR(nestedProjection.payload.distanceSquared, 0.0, 1e-24);
        EXPECT_EQ(nestedProjection.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(nestedProjection.evidence.optimality, SCGeometryEvidenceState::Verified);

        const auto nestedArcInner = TransformCurveParameterRangeWithStatus(
            arcCurve, {2.0, 4.0}, innerTransform);
        ASSERT_EQ(nestedArcInner.state, SCGeometryOperationState::HasResult);
        const auto nestedArc = TransformCurveParameterRangeWithStatus(
            *nestedArcInner.payload.curve, {2.0, 4.0}, outerTransform);
        ASSERT_EQ(nestedArc.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nestedArc.payloadValid);
        const auto nestedArcProjection = ProjectPointToCurveWithStatus(
            nestedArc.payload.curve->PointAt(3.0), *nestedArc.payload.curve);
        ASSERT_EQ(nestedArcProjection.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nestedArcProjection.payloadValid);
        EXPECT_NEAR(nestedArcProjection.payload.parameter, 3.0, 1e-12);
        EXPECT_NEAR(nestedArcProjection.payload.distanceSquared, 0.0, 1e-24);
        EXPECT_EQ(nestedArcProjection.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_NE(nestedArcProjection.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

    TEST(TransformedCurve3dTest, ReturnsVerifiedHitForTransformedEllipseWithoutClaimingOptimality)
    {
        const SCAffineConic3d source({0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                     0.0, 2.0 * std::numbers::pi, {0.0, 1.0});
        const SCTransform3d transform{SCMatrix3d::FromRows({2, 0, 0}, {0, 1, 0}, {0, 0, 1}),
                                      {1, -2, 3}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {0.0, 1.0}, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({4, 1, 3}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        ASSERT_TRUE(projected.payload.success);
        EXPECT_GE(projected.payload.parameter, 0.0);
        EXPECT_LE(projected.payload.parameter, 1.0);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Unknown);
        EXPECT_TRUE(HasGeometryFailureReason(projected.evidence.reasons, SCGeometryFailureReason::NoProof));
    }

    TEST(TransformedCurve3dTest, ProjectsTransformedCircleToRetainedRangeEndpoint)
    {
        const SCAffineConic3d source({0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                     0.0, 2.0 * std::numbers::pi, {0.0, 1.0});
        const SCTransform3d transform{SCMatrix3d::FromRows({0, -2, 0}, {2, 0, 0}, {0, 0, 2}),
                                      {1, -1, 0}};
        const auto view = TransformCurveParameterRangeWithStatus(source, {0.0, 0.25}, transform);
        ASSERT_EQ(view.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(view.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus({1, -3, 0}, *view.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(projected.payloadValid);
        EXPECT_TRUE(projected.payload.success);
        EXPECT_NEAR(projected.payload.parameter, 0.25, 1e-12);
        EXPECT_NEAR(projected.payload.point.x, -1.0, 1e-12);
        EXPECT_NEAR(projected.payload.point.y, -1.0, 1e-12);
        EXPECT_EQ(projected.evidence.hit, SCGeometryEvidenceState::Verified);
        EXPECT_EQ(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }
    TEST(TransformedCurve3dTest, NestedViewsComposeBeforeAnalyticLineProjection)
    {
        const auto source = SCLineCurve3d::FromLine(SCLine3d{{0,0,0},{1,0,0}}, {-2.0,3.0});
        const SCTransform3d innerTransform{SCMatrix3d::FromRows({2,0,0},{0,1,0},{0,0,1}), {}};
        const auto inner = TransformCurveParameterRangeWithStatus(source, {-2.0,3.0}, innerTransform);
        ASSERT_TRUE(inner.payloadValid);
        const SCTransform3d outerTransform{SCMatrix3d::FromRows({1,0,0},{1,1,0},{0,0,1}), {}};
        const auto outer = TransformCurveParameterRangeWithStatus(*inner.payload.curve, {-2.0,3.0}, outerTransform);
        ASSERT_TRUE(outer.payloadValid);

        const auto projected = ProjectPointToCurveWithStatus(
            outer.payload.curve->PointAt(1.0), *outer.payload.curve);
        ASSERT_EQ(projected.state, SCGeometryOperationState::HasResult);
        EXPECT_NEAR(projected.payload.parameter, 1.0, 1e-12);
        EXPECT_NE(projected.evidence.optimality, SCGeometryEvidenceState::Verified);
    }

}
