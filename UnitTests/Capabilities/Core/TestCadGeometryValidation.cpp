#include "Core/CadGeometry.h"
#include "Core/Validation.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include <vector>

#include <gtest/gtest.h>
#include <limits>
#include <cmath>

namespace Geometry
{
    TEST(CadGeometryValidationTest, InvalidGeometryReturnsCompletedValidationPayload)
    {
        const auto result = ValidateCadGeometry(
            SCPoint2d{std::numeric_limits<double>::quiet_NaN(), 0.0}, SCCadGeometryTolerance{});

        EXPECT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_FALSE(result.payload.valid);
        EXPECT_EQ(result.payload.issue, SCCadGeometryValidationIssue::NonFinite);
        ASSERT_TRUE(result.payload.location.coordinateIndex.has_value());
        EXPECT_EQ(*result.payload.location.coordinateIndex, 0u);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::NonFinite));
    }

    TEST(CadGeometryValidationTest, ReportsFirstNonFiniteVectorAndTransformCoordinate)
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const auto vectorResult = ValidateCadGeometry(SCVector3d{0.0, 1.0, nan}, SCCadGeometryTolerance{});
        ASSERT_EQ(vectorResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(vectorResult.payloadValid);
        EXPECT_EQ(vectorResult.payload.issue, SCCadGeometryValidationIssue::NonFinite);
        ASSERT_TRUE(vectorResult.payload.location.coordinateIndex.has_value());
        EXPECT_EQ(*vectorResult.payload.location.coordinateIndex, 2u);

        SCTransform3d matrixTransform{};
        matrixTransform.linear.m11 = nan;
        const auto matrixResult = ValidateCadGeometry(matrixTransform, SCCadGeometryTolerance{});
        ASSERT_EQ(matrixResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(matrixResult.payloadValid);
        EXPECT_EQ(matrixResult.payload.issue, SCCadGeometryValidationIssue::NonFinite);
        ASSERT_TRUE(matrixResult.payload.location.coordinateIndex.has_value());
        EXPECT_EQ(*matrixResult.payload.location.coordinateIndex, 4u);

        SCTransform3d translationTransform{};
        translationTransform.translation.z = nan;
        const auto translationResult = ValidateCadGeometry(translationTransform, SCCadGeometryTolerance{});
        ASSERT_EQ(translationResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(translationResult.payloadValid);
        EXPECT_EQ(translationResult.payload.issue, SCCadGeometryValidationIssue::NonFinite);
        ASSERT_TRUE(translationResult.payload.location.coordinateIndex.has_value());
        EXPECT_EQ(*translationResult.payload.location.coordinateIndex, 11u);
    }

    TEST(CadGeometryValidationTest, InvalidToleranceRemainsInvalidInput)
    {
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.unitLengthEpsilon = -1.0;
        const auto result = ValidateCadGeometry(SCPoint2d{0.0, 0.0}, tolerance);

        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::InvalidInput));
    }

    TEST(CadGeometryValidationTest, CapabilityFlagsMatchImplementedSupport)
    {
        const auto capabilities=GetCadGeometryCapabilities();
        EXPECT_EQ(capabilities.algorithmVersion, 4u);
        EXPECT_TRUE(capabilities.bulgeToArc);
        EXPECT_TRUE(capabilities.boundsLineArcNurbs);
        EXPECT_TRUE(capabilities.boundsAffineConic);
        EXPECT_TRUE(capabilities.cadValidation);
        EXPECT_TRUE(capabilities.affineConicTransform);
        EXPECT_TRUE(capabilities.controlledSampling);
        EXPECT_TRUE(capabilities.periodicNurbsParameter);
        EXPECT_TRUE(capabilities.curveDepthClipping);
        EXPECT_TRUE(capabilities.transformedCurveView);
        EXPECT_TRUE(capabilities.curveCurveIntersection);
    }

    TEST(CadGeometryValidationTest, NurbsValidationReportsFirstInvalidFieldAndIndex)
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const std::vector<SCPoint3d> points{{0, 0, 0}, {1, 0, 0}, {2, 0, 0}};
        const std::vector<double> knots{0, 0, 0.5, 1, 1};

        SCNurbsCurve3d invalidControl(1, {{0, 0, 0}, {nan, 0, 0}, {2, 0, 0}}, knots);
        auto result = ValidateCadGeometry(invalidControl, SCCadGeometryTolerance{});
        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_FALSE(result.payload.valid);
        EXPECT_EQ(result.payload.issue, SCCadGeometryValidationIssue::NonFinite);
        ASSERT_TRUE(result.payload.location.controlPointIndex.has_value());
        EXPECT_EQ(*result.payload.location.controlPointIndex, 1u);

        SCNurbsCurve3d invalidWeight(1, points, knots, {1.0, 0.0, 1.0});
        result = ValidateCadGeometry(invalidWeight, SCCadGeometryTolerance{});
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.issue, SCCadGeometryValidationIssue::InvalidWeight);
        ASSERT_TRUE(result.payload.location.weightIndex.has_value());
        EXPECT_EQ(*result.payload.location.weightIndex, 1u);

        SCNurbsCurve3d invalidKnot(1, points, {0, 0, 0.5, -1, 1});
        result = ValidateCadGeometry(invalidKnot, SCCadGeometryTolerance{});
        ASSERT_TRUE(result.payloadValid);
        EXPECT_EQ(result.payload.issue, SCCadGeometryValidationIssue::InvalidKnot);
        ASSERT_TRUE(result.payload.location.knotIndex.has_value());
        EXPECT_EQ(*result.payload.location.knotIndex, 3u);

        SCNurbsCurve3d excessiveMultiplicity(1,
            {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}},
            {0, 0.5, 0.5, 0.5, 1, 1});
        result = ValidateCadGeometry(excessiveMultiplicity, SCCadGeometryTolerance{});
        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_FALSE(result.payload.valid);
        EXPECT_EQ(result.payload.issue, SCCadGeometryValidationIssue::InvalidKnot);
        ASSERT_TRUE(result.payload.location.knotIndex.has_value());
        EXPECT_EQ(*result.payload.location.knotIndex, 3u);
    }
    TEST(CadGeometryValidationTest, MatrixClassificationSurvivesExtremeScalesAndDetectsDependentRows)
    {
        const SCCadGeometryTolerance tolerance{};
        const double thresholdBelow = std::nextafter(tolerance.relativeSingularValueEpsilon, 0.0);
        const double thresholdAbove = std::nextafter(tolerance.relativeSingularValueEpsilon,
            std::numeric_limits<double>::infinity());
        auto boundaryTolerance = tolerance;
        boundaryTolerance.relativeSingularValueEpsilon = tolerance.relativeSingularValueEpsilon;
        const auto exactlyAtThreshold = ValidateCadGeometry(
            SCTransform3d{SCMatrix3d::FromRows({1, 0, 0}, {0, tolerance.relativeSingularValueEpsilon, 0}, {0, 0, 1}), {}},
            boundaryTolerance);
        ASSERT_EQ(exactlyAtThreshold.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(exactlyAtThreshold.payloadValid);
        EXPECT_EQ(exactlyAtThreshold.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);
        boundaryTolerance.relativeSingularValueEpsilon = thresholdBelow;
        const auto justAboveThreshold = ValidateCadGeometry(
            SCTransform3d{SCMatrix3d::FromRows({1, 0, 0}, {0, tolerance.relativeSingularValueEpsilon, 0}, {0, 0, 1}), {}},
            boundaryTolerance);
        EXPECT_EQ(justAboveThreshold.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(justAboveThreshold.payloadValid);
        EXPECT_TRUE(justAboveThreshold.payload.valid);
        boundaryTolerance.relativeSingularValueEpsilon = thresholdAbove;
        const auto justBelowThreshold = ValidateCadGeometry(
            SCTransform3d{SCMatrix3d::FromRows({1, 0, 0}, {0, tolerance.relativeSingularValueEpsilon, 0}, {0, 0, 1}), {}},
            boundaryTolerance);
        EXPECT_EQ(justBelowThreshold.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(justBelowThreshold.payloadValid);
        EXPECT_EQ(justBelowThreshold.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);

        const SCTransform3d extreme{SCMatrix3d::FromRows({1e-300, 0, 0}, {0, 1, 0}, {0, 0, 1}), {}};
        const auto illConditioned = ValidateCadGeometry(extreme, tolerance);
        ASSERT_EQ(illConditioned.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(illConditioned.payloadValid);
        EXPECT_TRUE(illConditioned.payload.valid);
        EXPECT_EQ(illConditioned.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);

        const double adjacentToOne = std::nextafter(1.0, 2.0);
        const SCTransform3d nearSingularButInvertible{
            SCMatrix3d::FromRows({1, 1, 0}, {1, adjacentToOne, 0}, {0, 0, 1}), {}};
        const auto nearSingular = ValidateCadGeometry(nearSingularButInvertible, tolerance);
        ASSERT_EQ(nearSingular.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(nearSingular.payloadValid);
        EXPECT_TRUE(nearSingular.payload.valid);
        EXPECT_EQ(nearSingular.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);

        auto moderateShearTolerance = tolerance;
        moderateShearTolerance.relativeSingularValueEpsilon = 0.2;
        const SCTransform3d moderateShear{
            SCMatrix3d::FromRows({1, 1, 0}, {0, 1, 0}, {0, 0, 1}), {}};
        const auto moderateShearResult = ValidateCadGeometry(moderateShear, moderateShearTolerance);
        ASSERT_EQ(moderateShearResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(moderateShearResult.payloadValid);
        EXPECT_TRUE(moderateShearResult.payload.valid);
        EXPECT_EQ(moderateShearResult.payload.issue, SCCadGeometryValidationIssue::None);

        const SCTransform3d generalWellConditioned{
            SCMatrix3d::FromRows({1.0, 0.25, 0.5}, {-0.5, 1.0, 0.25}, {0.125, -0.25, 1.0}), {}};
        const auto wellConditioned = ValidateCadGeometry(generalWellConditioned, tolerance);
        ASSERT_EQ(wellConditioned.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(wellConditioned.payloadValid);
        EXPECT_TRUE(wellConditioned.payload.valid);
        EXPECT_EQ(wellConditioned.payload.issue, SCCadGeometryValidationIssue::None);

        for (const double scale : {1e-300, 1e300})
        {
            const SCTransform3d scaledWellConditioned{
                SCMatrix3d::FromRows({scale, 0.25 * scale, 0.5 * scale},
                                     {-0.5 * scale, scale, 0.25 * scale},
                                     {0.125 * scale, -0.25 * scale, scale}), {}};
            const auto scaledWell = ValidateCadGeometry(scaledWellConditioned, tolerance);
            ASSERT_EQ(scaledWell.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(scaledWell.payloadValid);
            EXPECT_TRUE(scaledWell.payload.valid);
            EXPECT_EQ(scaledWell.payload.issue, SCCadGeometryValidationIssue::None);

            const SCTransform3d scaledIllConditioned{
                SCMatrix3d::FromRows({scale, 0, 0}, {0, 1e-14 * scale, 0}, {0, 0, 2 * scale}), {}};
            const auto scaledIll = ValidateCadGeometry(scaledIllConditioned, tolerance);
            ASSERT_EQ(scaledIll.state, SCGeometryOperationState::HasResult);
            ASSERT_TRUE(scaledIll.payloadValid);
            EXPECT_TRUE(scaledIll.payload.valid);
            EXPECT_EQ(scaledIll.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);
        }

        const SCTransform3d conditionUncertain{
            SCMatrix3d::FromRows({1, 1, 0}, {1, 1.0 + 2.4e-12, 0}, {0, 0, 1}), {}};
        const auto uncertainCondition = ValidateCadGeometry(conditionUncertain, tolerance);
        EXPECT_EQ(uncertainCondition.state, SCGeometryOperationState::Unknown);
        EXPECT_FALSE(uncertainCondition.payloadValid);
        EXPECT_TRUE(HasGeometryFailureReason(uncertainCondition.evidence.reasons,
                                             SCGeometryFailureReason::NoProof));

        const SCTransform3d dependent{SCMatrix3d::FromRows({1, 2, 3}, {1, 2, 3}, {0, 0, 1}), {}};
        const auto singular = ValidateCadGeometry(dependent, tolerance);
        ASSERT_EQ(singular.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(singular.payloadValid);
        EXPECT_FALSE(singular.payload.valid);
        EXPECT_EQ(singular.payload.issue, SCCadGeometryValidationIssue::SingularTransform);

        const SCTransform3d dependentCombination{
            SCMatrix3d::FromRows({1, 1, 0}, {1, 0, 1}, {2, 1, 1}), {}};
        const auto dependentResult = ValidateCadGeometry(dependentCombination, tolerance);
        EXPECT_EQ(dependentResult.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(dependentResult.payloadValid);
        EXPECT_FALSE(dependentResult.payload.valid);
        EXPECT_EQ(dependentResult.payload.issue, SCCadGeometryValidationIssue::SingularTransform);

        const SCTransform3d rotatedIllConditioned{
            SCMatrix3d::FromRows({0.0, -1.0, 0.0}, {1e-14, 0.0, 0.0}, {0.0, 0.0, 2.0}), {}};
        const auto rotated = ValidateCadGeometry(rotatedIllConditioned, tolerance);
        ASSERT_EQ(rotated.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(rotated.payloadValid);
        EXPECT_TRUE(rotated.payload.valid);
        EXPECT_EQ(rotated.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);

        const SCTransform3d mixedScale{
            SCMatrix3d::FromRows({1e308, 0, 0}, {0, 1e-308, 0}, {0, 0, 1}), {}};
        const auto mixed = ValidateCadGeometry(mixedScale, tolerance);
        ASSERT_EQ(mixed.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(mixed.payloadValid);
        EXPECT_TRUE(mixed.payload.valid);
        EXPECT_EQ(mixed.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);
    }

    TEST(CadGeometryValidationTest, ClassifiesGeneralOrthogonalColumnTransforms)
    {
        const SCCadGeometryTolerance tolerance{};
        const SCTransform3d wellConditioned{
            SCMatrix3d::FromRows({1, 1, 0}, {1, -1, 0}, {0, 0, 2}), {}};
        const auto well = ValidateCadGeometry(wellConditioned, tolerance);
        ASSERT_EQ(well.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(well.payloadValid);
        EXPECT_TRUE(well.payload.valid);
        EXPECT_EQ(well.payload.issue, SCCadGeometryValidationIssue::None);

        const SCTransform3d illConditioned{
            SCMatrix3d::FromRows({1, 1, 0}, {1, -1, 0}, {0, 0, 1e-14}), {}};
        const auto ill = ValidateCadGeometry(illConditioned, tolerance);
        ASSERT_EQ(ill.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(ill.payloadValid);
        EXPECT_TRUE(ill.payload.valid);
        EXPECT_EQ(ill.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);
        EXPECT_TRUE(HasGeometryFailureReason(ill.evidence.reasons,
                                             SCGeometryFailureReason::IllConditionedTransform));
    }

    TEST(CadGeometryValidationTest, ClassifiesGeneralOrthogonalRowTransforms)
    {
        const SCCadGeometryTolerance tolerance{};
        const SCTransform3d wellConditioned{
            SCMatrix3d::FromRows({1, 1, 0}, {2, -2, 0}, {0, 0, 1}), {}};
        const auto well = ValidateCadGeometry(wellConditioned, tolerance);
        ASSERT_EQ(well.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(well.payloadValid);
        EXPECT_TRUE(well.payload.valid);
        EXPECT_EQ(well.payload.issue, SCCadGeometryValidationIssue::None);

        const SCTransform3d illConditioned{
            SCMatrix3d::FromRows({1, 1, 0}, {2, -2, 0}, {0, 0, 1e-14}), {}};
        const auto ill = ValidateCadGeometry(illConditioned, tolerance);
        ASSERT_EQ(ill.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(ill.payloadValid);
        EXPECT_TRUE(ill.payload.valid);
        EXPECT_EQ(ill.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);

        const SCTransform3d disparateAxisScales{
            SCMatrix3d::FromRows({1e308, 1e308, 0.0}, {1e308, -1e308, 0.0}, {0.0, 0.0, 1e-100}), {}};
        const auto disparate = ValidateCadGeometry(disparateAxisScales, tolerance);
        ASSERT_EQ(disparate.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(disparate.payloadValid);
        EXPECT_TRUE(disparate.payload.valid);
        EXPECT_EQ(disparate.payload.issue, SCCadGeometryValidationIssue::IllConditionedTransform);
    }

    TEST(CadGeometryValidationTest, AffineConicValidationRejectsDegenerateSweep)
    {
        const SCAffineConic3d zeroSweep({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.0, 0.0, {0, 1});
        const auto result = ValidateCadGeometry(zeroSweep, SCCadGeometryTolerance{});

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_FALSE(result.payload.valid);
        EXPECT_EQ(result.payload.issue, SCCadGeometryValidationIssue::Degenerate);
        EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::Degenerate));
    }

    TEST(CadGeometryValidationTest, AffineConicValidationAcceptsZeroLengthParameterDomain)
    {
        const SCAffineConic3d pointDomain({0, 0, 0}, {1, 0, 0}, {0, 1, 0}, 0.0, 1.0, {2, 2});
        const auto result = ValidateCadGeometry(pointDomain, SCCadGeometryTolerance{});

        ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
        ASSERT_TRUE(result.payloadValid);
        EXPECT_TRUE(result.payload.valid);
    }

    TEST(CadGeometryValidationTest, UnitLengthToleranceMustBeStrictlyBelowOne)
    {
        auto tolerance = SCCadGeometryTolerance{};
        tolerance.unitLengthEpsilon = 1.0;
        auto result = ValidateCadGeometry(SCPoint3d{0, 0, 0}, tolerance);
        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);

        tolerance.unitLengthEpsilon = std::nextafter(1.0, std::numeric_limits<double>::infinity());
        result = ValidateCadGeometry(SCPoint3d{0, 0, 0}, tolerance);
        EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
        EXPECT_FALSE(result.payloadValid);
    }

}
