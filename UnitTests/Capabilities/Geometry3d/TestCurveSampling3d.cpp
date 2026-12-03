#include "Core/Sampling.h"
#include "Core/CadGeometry.h"
#include "Core/Measure.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Geometry3d/SCTransformedCurve3d.h"

#include <gtest/gtest.h>
#include <cmath>

namespace Geometry
{
    namespace
    {
        double DistanceToSampleChord(const SCPoint3d& point, const SCPoint3d& first, const SCPoint3d& last)
        {
            const SCVector3d chord=last-first;
            const double lengthSquared=Dot(chord,chord);
            const double parameter=lengthSquared==0.0?0.0:std::clamp(Dot(point-first,chord)/lengthSquared,0.0,1.0);
            const auto nearest=first+chord*parameter;
            return std::hypot(point.x-nearest.x,point.y-nearest.y,point.z-nearest.z);
        }
    }

    TEST(CurveSampling3dTest, RationalNurbsSamplesCarryAProvenChordErrorBound)
    {
        const SCNurbsCurve3d source(2,{{0,0,0},{1,2,0},{2,0,1}},
            {0,0,0,1,1,1},{1,2,1});
        const auto curve=SCCadCurve3d::FromNurbs(source);
        const auto result=SampleCurve(curve,{0,1},0.02,128);

        ASSERT_EQ(result.state,SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        ASSERT_TRUE(result.payload.errorProven);
        EXPECT_LE(result.payload.achievedError,0.02);
        for(int i=0;i<=2000;++i)
        {
            const double parameter=static_cast<double>(i)/2000.0;
            const auto point=source.PointAt(parameter);
            auto upper=std::upper_bound(result.payload.samples.begin(),result.payload.samples.end(),parameter,
                [](double value,const SCCurveSample3d& sample){return value<sample.parameter;});
            if(upper==result.payload.samples.begin())++upper;
            if(upper==result.payload.samples.end())upper=std::prev(result.payload.samples.end());
            const auto lower=std::prev(upper);
            EXPECT_LE(DistanceToSampleChord(point,lower->point,upper->point),result.payload.achievedError+1e-10);
        }
    }

    TEST(CurveSampling3dTest, PeriodicNurbsOptionControlsCanonicalEndPoint)
    {
        const SCNurbsCurve3d source(3,
            {{1,0,0},{0,1,0},{-1,0,0},{0,-1,0},{1,0,0},{0,1,0},{-1,0,0}},
            {-3,-2,-1,0,1,2,3,4,5,6,7},true);
        const auto curve=SCCadCurve3d::FromNurbs(source);
        ASSERT_TRUE(curve.IsPeriodic());

        const auto implicitClosure=SampleCurve(curve,{0,4},0.1,64);
        const auto explicitClosure=SampleCurve(curve,{0,4},0.1,64,{},SCCurveSamplingOptions{true});
        ASSERT_EQ(implicitClosure.state,SCGeometryOperationState::HasResult);
        ASSERT_EQ(explicitClosure.state,SCGeometryOperationState::HasResult);
        EXPECT_EQ(explicitClosure.payload.samples.size(),implicitClosure.payload.samples.size()+1);
        EXPECT_DOUBLE_EQ(explicitClosure.payload.samples.back().parameter,4.0);
        EXPECT_TRUE(explicitClosure.payload.samples.back().canonicalEndpoint);
        EXPECT_DOUBLE_EQ(implicitClosure.payload.samples.back().parameter,
                         4.0-4.0/static_cast<double>(implicitClosure.payload.samples.size()));
    }

    TEST(CurveSampling3dTest, SampleBudgetExhaustionDoesNotClaimAProvenResult)
    {
        const SCNurbsCurve3d source(2,{{0,0,0},{1,2,0},{2,0,1}},
            {0,0,0,1,1,1},{1,2,1});
        const auto curve=SCCadCurve3d::FromNurbs(source);
        const auto result=SampleCurve(curve,{0,1},1e-6,2);

        EXPECT_EQ(result.state,SCGeometryOperationState::Unknown);
        EXPECT_FALSE(result.payload.errorProven);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons,SCGeometryFailureReason::SampleBudgetExceeded));
    }

    TEST(CurveSampling3dTest, InvalidPeriodicContractIsPreservedAsItsOwnFailure)
    {
        const SCNurbsCurve3d invalidPeriodic(1,{{0,0,0},{1,0,0}},{0,0,1,1},true);
        const auto curve=SCCadCurve3d::FromNurbs(invalidPeriodic);
        const auto sampled=SampleCurve(curve,{0,1},0.1,16);
        const auto clipped=ClipCurveToDepthRangeWithStatus(curve,{0,0,0},{0,0,1},-1.0,1.0);
        const auto bounds=BoundsWithStatus(curve,{0,1});
        const auto view=TransformCurveParameterRangeWithStatus(invalidPeriodic,{0,1},SCTransform3d::Identity());

        EXPECT_EQ(sampled.state,SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(sampled.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(sampled.evidence.reasons,SCGeometryFailureReason::PeriodicContractInvalid));
        EXPECT_EQ(clipped.state,SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(clipped.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(clipped.evidence.reasons,SCGeometryFailureReason::PeriodicContractInvalid));
        EXPECT_EQ(bounds.state,SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(bounds.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(bounds.evidence.reasons,SCGeometryFailureReason::PeriodicContractInvalid));
        EXPECT_EQ(view.state,SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(view.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(view.evidence.reasons,SCGeometryFailureReason::PeriodicContractInvalid));
    }

}
