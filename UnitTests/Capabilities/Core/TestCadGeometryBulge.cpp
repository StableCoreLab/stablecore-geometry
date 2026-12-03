#include "Core/CadGeometry.h"
#include "Core/Measure.h"
#include "Core/Sampling.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Types/Geometry3d/SCLine3d.h"

#include <gtest/gtest.h>
#include <cmath>
#include <numbers>

namespace Geometry
{
    TEST(CadGeometryBulgeTest, ConvertsPositiveAndNegativeHalfCircles)
    {
        const auto positive=BulgeToArc(SCPoint2d{0,0},SCPoint2d{10,0},1.0);
        const auto negative=BulgeToArc(SCPoint2d{0,0},SCPoint2d{10,0},-1.0);
        ASSERT_EQ(positive.state,SCGeometryOperationState::HasResult);
        ASSERT_EQ(negative.state,SCGeometryOperationState::HasResult);
        EXPECT_NEAR(positive.payload.arc.center.x,5.0,1e-12);
        EXPECT_NEAR(positive.payload.arc.center.y,0.0,1e-12);
        EXPECT_NEAR(positive.payload.arc.radius,5.0,1e-12);
        EXPECT_GT(positive.payload.arc.sweepAngle,0.0);
        EXPECT_LT(negative.payload.arc.sweepAngle,0.0);
    }

    TEST(CadGeometryBulgeTest, ArcSamplingHonorsPhysicalErrorAndSampleBudget)
    {
        const SCArcSegment3d arc{{0,0,0},{0,0,1},{1,0,0},1.0,std::numbers::pi};
        const auto curve=SCCadCurve3d::FromArcSegment(arc);
        const auto sampled=SampleCurve(curve,{0.0,1.0},0.01,40);
        ASSERT_EQ(sampled.state,SCGeometryOperationState::HasResult);
        EXPECT_TRUE(sampled.payload.errorProven);
        EXPECT_LE(sampled.payload.achievedError,0.01);
        EXPECT_LE(sampled.payload.samples.size(),40u);
        const auto exhausted=SampleCurve(curve,{0.0,1.0},1e-12,2);
        EXPECT_EQ(exhausted.state,SCGeometryOperationState::Unknown);
        EXPECT_FALSE(exhausted.payloadValid);
    }

    TEST(CadGeometryBulgeTest, RejectsInvalidNormalAndZeroBulge)
    {
        const auto normal=BulgeToArc(SCPoint3d{0,0,0},SCPoint3d{10,0,0},SCVector3d{},1.0);
        const auto line=BulgeToArc(SCPoint3d{0,0,0},SCPoint3d{10,0,0},SCVector3d{0,0,1},0.0);
        EXPECT_EQ(normal.state,SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(normal.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(normal.evidence.reasons,SCGeometryFailureReason::InvalidNormal));
        EXPECT_FALSE(line.payloadValid);
    }

    TEST(CadGeometryBulgeTest, DepthClippingKeepsExactVisibleLineInterval)
    {
        const auto curve=SCCadCurve3d::FromLineCurve(SCLineCurve3d::FromLine(
            SCLine3d{{0,0,0},{0,0,1}},{-1.0,1.0}));
        const auto clipped=ClipCurveToDepthRangeWithStatus(curve,{0,0,0},{0,0,1},-0.5,0.5);
        ASSERT_EQ(clipped.state,SCGeometryOperationState::HasResult);
        ASSERT_TRUE(clipped.payloadValid);
        ASSERT_EQ(clipped.payload.quality,SCGeometryResultQuality::Exact);
        ASSERT_EQ(clipped.payload.visibleIntervals.size(),1u);
        EXPECT_DOUBLE_EQ(clipped.payload.visibleIntervals[0].parameterRange.min,-0.5);
        EXPECT_DOUBLE_EQ(clipped.payload.visibleIntervals[0].parameterRange.max,0.5);
        EXPECT_TRUE(clipped.payload.visibleIntervals[0].startBoundaryIndex.has_value());
        EXPECT_TRUE(clipped.payload.visibleIntervals[0].endBoundaryIndex.has_value());
        const auto outside=ClipCurveToDepthRangeWithStatus(curve,{0,0,0},{0,0,1},2.0,3.0);
        EXPECT_EQ(outside.state,SCGeometryOperationState::NoResult);
        EXPECT_TRUE(outside.payloadValid);
        EXPECT_TRUE(outside.payload.visibleIntervals.empty());
    }

    TEST(CadGeometryBulgeTest, LineSamplingAndBoundsKeepTheSourceDomain)
    {
        const auto cad=SCCadCurve3d::FromLineCurve(SCLineCurve3d::FromLine(SCLine3d{{0,0,0},{1,0,0}},{-2,3}));
        ASSERT_TRUE(cad.IsValid());
        const auto samples=SampleCurve(cad,{-1,2},0.0,2);
        ASSERT_EQ(samples.state,SCGeometryOperationState::HasResult);
        ASSERT_EQ(samples.payload.samples.size(),2u);
        EXPECT_DOUBLE_EQ(samples.payload.samples.front().parameter,-1.0);
        const auto bounds=BoundsWithStatus(cad,{-1,2});
        ASSERT_EQ(bounds.state,SCGeometryOperationState::HasResult);
        EXPECT_TRUE(bounds.payload.coverageProven);
    }

    TEST(CadGeometryBulgeTest, ArcWrapperRejectsNonOrthonormalBasis)
    {
        const SCArcSegment3d nonUnitRadial{{0,0,0},{0,0,1},{2,0,0},1.0,1.0};
        const SCArcSegment3d nonPerpendicular{{0,0,0},{0,0,1},{0,0.5,0.8660254037844386},1.0,1.0};

        EXPECT_FALSE(SCCadCurve3d::FromArcSegment(nonUnitRadial).IsValid());
        EXPECT_FALSE(SCCadCurve3d::FromArcSegment(nonPerpendicular).IsValid());
    }


    TEST(CadGeometryBulgeTest, DepthClippingMarksCoplanarRangeEndpoints)
    {
        const auto curve=SCCadCurve3d::FromLineCurve(
            SCLineCurve3d::FromLine(SCLine3d{{0,0,0},{1,0,0}},{-2.0,3.0}));
        const auto clipped=ClipCurveToDepthRangeWithStatus(curve,{0,0,0},{0,0,1},0.0,1.0);

        ASSERT_EQ(clipped.state,SCGeometryOperationState::HasResult);
        ASSERT_EQ(clipped.payload.visibleIntervals.size(),1u);
        ASSERT_EQ(clipped.payload.boundaries.size(),2u);
        EXPECT_TRUE(HasCurveDepthBoundarySource(clipped.payload.boundaries.front().source,
                                                SCCurveDepthBoundarySource::CoPlanarStart));
        EXPECT_TRUE(HasCurveDepthBoundarySource(clipped.payload.boundaries.back().source,
                                                SCCurveDepthBoundarySource::CoPlanarEnd));
        EXPECT_TRUE(HasCurveDepthBoundarySource(clipped.payload.boundaries.front().source,
                                                SCCurveDepthBoundarySource::NearDepth));
    }


    TEST(CadGeometryBulgeTest, ConvertsPositiveAndNegativeMajorArcs)
    {
        for(const double bulge:{2.0,-2.0})
        {
            const auto arc2d=BulgeToArc(SCPoint2d{0,0},SCPoint2d{10,0},bulge);
            ASSERT_EQ(arc2d.state,SCGeometryOperationState::HasResult);
            EXPECT_NEAR(arc2d.payload.arc.StartPoint().x,0.0,1e-9);
            EXPECT_NEAR(arc2d.payload.arc.StartPoint().y,0.0,1e-9);
            EXPECT_NEAR(arc2d.payload.arc.EndPoint().x,10.0,1e-9);
            EXPECT_NEAR(arc2d.payload.arc.EndPoint().y,0.0,1e-9);
            EXPECT_GT(std::abs(arc2d.payload.arc.sweepAngle),std::numbers::pi);
            EXPECT_EQ(std::signbit(arc2d.payload.arc.center.y),std::signbit(-bulge));

            const auto arc3d=BulgeToArc(SCPoint3d{0,0,0},SCPoint3d{10,0,0},SCVector3d{0,0,1},bulge);
            ASSERT_EQ(arc3d.state,SCGeometryOperationState::HasResult);
            const auto& arc=arc3d.payload.arc;
            const auto start=arc.center+arc.startRadialUnit*arc.radius;
            const auto endRadial=arc.startRadialUnit*std::cos(arc.signedSweepRad)+
                Cross(arc.unitNormal,arc.startRadialUnit)*std::sin(arc.signedSweepRad);
            const auto end=arc.center+endRadial*arc.radius;
            EXPECT_NEAR(start.x,0.0,1e-9);
            EXPECT_NEAR(start.y,0.0,1e-9);
            EXPECT_NEAR(end.x,10.0,1e-9);
            EXPECT_NEAR(end.y,0.0,1e-9);
            EXPECT_GT(std::abs(arc3d.payload.arc.signedSweepRad),std::numbers::pi);
        }
    }

}
