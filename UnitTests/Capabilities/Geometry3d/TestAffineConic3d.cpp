#include "Geometry3d/SCAffineConic3d.h"
#include "Core/Measure.h"
#include "Core/GeometryEvidence.h"
#include "Core/Sampling.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Types/Geometry3d/SCTransform3d.h"

#include <gtest/gtest.h>
#include <numbers>

namespace Geometry
{
    TEST(AffineConic3dTest, PreservesParameterDomainAndEvaluatesDerivatives)
    {
        const SCAffineConic3d curve({0,0,0},{2,0,0},{0,1,0},0.0,std::numbers::pi,{-2,4});
        ASSERT_TRUE(curve.IsValid());
        const auto start=curve.EvaluateWithStatus(-2.0,2);
        ASSERT_TRUE(start.payloadValid);
        EXPECT_EQ(start.state,SCGeometryOperationState::HasResult);
        EXPECT_NEAR(start.payload.point.x,2.0,1e-12);
        EXPECT_NEAR(start.payload.firstDerivative.y,std::numbers::pi/6.0,1e-12);
        EXPECT_DOUBLE_EQ(curve.ParameterRange().min,-2.0);
        EXPECT_DOUBLE_EQ(curve.ParameterRange().max,4.0);
    }

    TEST(AffineConic3dTest, LargeStartAnglePreservesSmallSweepPhaseAndDerivatives)
    {
        constexpr double startAngle = 0x1p60;
        const SCAffineConic3d curve({0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                    startAngle, 1.0, {0.0, 1.0});
        ASSERT_TRUE(curve.IsValid());

        const auto start = curve.EvaluateWithStatus(0.0, 2);
        const auto middle = curve.EvaluateWithStatus(0.5, 2);
        const auto end = curve.EvaluateWithStatus(1.0, 2);
        ASSERT_EQ(start.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(middle.state, SCGeometryOperationState::HasResult);
        ASSERT_EQ(end.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(start.payloadValid);
        ASSERT_TRUE(middle.payloadValid);
        ASSERT_TRUE(end.payloadValid);

        // 100-digit reference values for sin/cos(2^60 + {0, 1/2, 1}).
        EXPECT_NEAR(start.payload.point.x, -0.55679608227664170368, 1e-14);
        EXPECT_NEAR(start.payload.point.y, -0.83064921763725465058, 1e-14);
        EXPECT_NEAR(middle.payload.point.x, -0.09040008377795732773, 1e-14);
        EXPECT_NEAR(middle.payload.point.y, -0.99590553008452478238, 1e-14);
        EXPECT_NEAR(end.payload.point.x, 0.39812900804271347338, 1e-14);
        EXPECT_NEAR(end.payload.point.y, -0.91732943534747918304, 1e-14);
        EXPECT_NEAR(std::hypot(end.payload.point.x - start.payload.point.x,
                               end.payload.point.y - start.payload.point.y),
                    2.0 * std::sin(0.5), 1e-14);
        EXPECT_NEAR(middle.payload.firstDerivative.x, 0.99590553008452478238, 1e-14);
        EXPECT_NEAR(middle.payload.firstDerivative.y, -0.09040008377795732773, 1e-14);
        EXPECT_NEAR(middle.payload.secondDerivative.x, 0.09040008377795732773, 1e-14);
        EXPECT_NEAR(middle.payload.secondDerivative.y, 0.99590553008452478238, 1e-14);
    }

    TEST(AffineConic3dTest, NegativeMultiTurnSweepPreservesLargePhaseReference)
    {
        constexpr double startAngle = 0x1p60;
        const double sweep = -(2.0 * std::numbers::pi + 0.75);
        const SCAffineConic3d curve({0, 0, 0}, {1, 0, 0}, {0, 1, 0},
                                    startAngle, sweep, {0.0, 1.0});
        const auto end = curve.EvaluateWithStatus(1.0, 2);
        ASSERT_EQ(end.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(end.payloadValid);
        // 100-digit reference for sin/cos(2^60 - (2*pi + 3/4)).
        EXPECT_NEAR(end.payload.point.x, -0.97360419835898177428, 2e-14);
        EXPECT_NEAR(end.payload.point.y, -0.22824299537502672499, 2e-14);
        EXPECT_NEAR(end.payload.firstDerivative.x,
                    0.22824299537502672499 * sweep, 2e-13);
        EXPECT_NEAR(end.payload.firstDerivative.y,
                    -0.97360419835898177428 * sweep, 2e-13);
    }

    TEST(AffineConic3dTest, BoundsStatusCoversNurbsParameterSubrangesAndConics)
    {
        const SCNurbsCurve3d nurbs(1,{{0,0,0},{1,3,0},{2,0,1}},{0,0,0.5,1,1});
        const auto curveBounds=BoundsWithStatus(nurbs,{0.25,0.75});
        ASSERT_EQ(curveBounds.state,SCGeometryOperationState::HasResult);
        EXPECT_EQ(curveBounds.payload.quality,SCGeometryResultQuality::Conservative);
        EXPECT_TRUE(curveBounds.payload.coverageProven);
        for(int i=0;i<=32;++i){const double t=0.25+0.5*static_cast<double>(i)/32.0;const auto point=nurbs.PointAt(t);EXPECT_GE(point.x,curveBounds.payload.box.MinPoint().x);EXPECT_LE(point.x,curveBounds.payload.box.MaxPoint().x);EXPECT_GE(point.y,curveBounds.payload.box.MinPoint().y);EXPECT_LE(point.y,curveBounds.payload.box.MaxPoint().y);}
        const SCAffineConic3d conic({0,0,0},{2,0,0},{0,1,0},0.0,std::numbers::pi,{-1,1});
        const auto conicBounds=BoundsWithStatus(conic,{-0.25,0.25});
        ASSERT_EQ(conicBounds.state,SCGeometryOperationState::HasResult);
        EXPECT_EQ(conicBounds.payload.quality,SCGeometryResultQuality::Conservative);
        EXPECT_TRUE(conicBounds.payload.coverageProven);
    }

    TEST(AffineConic3dTest, TransformsAxesWithoutChangingTheDomain)
    {
        const SCAffineConic3d curve({1,2,3},{2,0,0},{0,1,0},0.0,1.0,{2,5});
        const SCTransform3d transform{SCMatrix3d::FromRows({2,0,0},{0,1,0},{0,0,1}),{}};
        const auto result=TransformAffineConicWithStatus(curve,transform);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.state,SCGeometryOperationState::HasResult);
        EXPECT_DOUBLE_EQ(result.payload.ParameterRange().min,2.0);
        EXPECT_DOUBLE_EQ(result.payload.Center().x,2.0);
    }

    TEST(AffineConic3dTest, SamplingHonorsPhysicalErrorAndParameterDomain)
    {
        const SCAffineConic3d source({0,0,0},{2,0,0},{0,1,0},0.0,std::numbers::pi,{-2,4});
        const auto curve=SCCadCurve3d::FromAffineConic(source);
        const auto sampled=SampleCurve(curve,{-1,3},0.01,128);

        ASSERT_EQ(sampled.state,SCGeometryOperationState::HasResult);
        ASSERT_TRUE(sampled.payloadValid);
        EXPECT_TRUE(sampled.payload.errorProven);
        EXPECT_LE(sampled.payload.achievedError,0.01);
        ASSERT_GE(sampled.payload.samples.size(),2u);
        EXPECT_DOUBLE_EQ(sampled.payload.samples.front().parameter,-1.0);
        EXPECT_DOUBLE_EQ(sampled.payload.samples.back().parameter,3.0);
        for(std::size_t i=1;i<sampled.payload.samples.size();++i)
            EXPECT_GT(sampled.payload.samples[i].parameter,sampled.payload.samples[i-1].parameter);
    }


    TEST(AffineConic3dTest, PeriodicSamplingOptionControlsOnlyTheCanonicalEndSample)
    {
        const SCAffineConic3d source({0,0,0},{1,0,0},{0,1,0},0.0,2.0*std::numbers::pi,{0,1});
        const auto curve=SCCadCurve3d::FromAffineConic(source);
        ASSERT_TRUE(curve.IsPeriodic());

        const auto openPayload=SampleCurve(curve,{0,1},0.1,32);
        const auto repeatedPayload=SampleCurve(curve,{0,1},0.1,32,{},SCCurveSamplingOptions{true});
        ASSERT_EQ(openPayload.state,SCGeometryOperationState::HasResult);
        ASSERT_EQ(repeatedPayload.state,SCGeometryOperationState::HasResult);
        EXPECT_FALSE(openPayload.payload.samples.back().canonicalEndpoint);
        EXPECT_DOUBLE_EQ(openPayload.payload.samples.back().parameter,1.0-1.0/static_cast<double>(openPayload.payload.samples.size()));
        EXPECT_EQ(repeatedPayload.payload.samples.size(),openPayload.payload.samples.size()+1);
        EXPECT_DOUBLE_EQ(repeatedPayload.payload.samples.back().parameter,1.0);
        EXPECT_TRUE(repeatedPayload.payload.samples.back().canonicalEndpoint);
        EXPECT_TRUE(repeatedPayload.payload.samples.front().point.AlmostEquals(
            repeatedPayload.payload.samples.back().point,1e-9));
    }


    TEST(AffineConic3dTest, NurbsSubrangeBoundsRetainActualJumpKnotEndpoint)
    {
        const SCNurbsCurve3d curve(1,{{0,0,0},{1,0,0},{1,0,2},{2,0,2}},
            {0,0,0.5,0.5,1,1});
        ASSERT_TRUE(curve.IsValid());

        const auto leftBounds=BoundsWithStatus(curve,{0,0.5});
        ASSERT_EQ(leftBounds.state,SCGeometryOperationState::HasResult);
        EXPECT_LE(leftBounds.payload.box.MinPoint().z,0.0);
        EXPECT_GE(leftBounds.payload.box.MaxPoint().z,2.0);
        const auto actualKnotPoint=curve.PointAt(0.5);
        EXPECT_GE(actualKnotPoint.z,leftBounds.payload.box.MinPoint().z);
        EXPECT_LE(actualKnotPoint.z,leftBounds.payload.box.MaxPoint().z);

        const auto subrange=BoundsWithStatus(curve,{0.1,0.4});
        ASSERT_EQ(subrange.state,SCGeometryOperationState::HasResult);
        EXPECT_GT(subrange.payload.box.MinPoint().x,0.0);
        EXPECT_LT(subrange.payload.box.MaxPoint().x,1.0);
    }

    TEST(AffineConic3dTest, AcceptsFiniteIllConditionedInvertibleTransform)
    {
        const SCAffineConic3d curve({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.0,
                                    std::numbers::pi, {0, 1});
        const SCTransform3d transform{SCMatrix3d::FromRows({1e-300, 0, 0}, {0, 1, 0}, {0, 0, 1}), {}};
        const auto result = TransformAffineConicWithStatus(curve, transform);

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.AxisU().x, 1e-300);
    }

    TEST(AffineConic3dTest, RejectsConfirmedSingularTransform)
    {
        const SCAffineConic3d curve({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.0,
                                    std::numbers::pi, {0, 1});
        const SCTransform3d transform{SCMatrix3d::FromRows({1, 0, 0}, {0, 1, 0}, {0, 0, 0}), {}};
        const auto result = TransformAffineConicWithStatus(curve, transform);

        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,
                                             SCGeometryFailureReason::SingularTransform));
    }

}
