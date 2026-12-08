#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <numbers>

#include "Core/Transform3d.h"

using namespace Geometry;

TEST(Transform3dCapabilityTest, RotatesWithRightHandRule)
{
    const auto result = RotateVectorAroundAxisWithStatus({1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, kPi * 0.5);
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    EXPECT_NEAR(result.payload.x, 0.0, 1e-12);
    EXPECT_NEAR(result.payload.y, 1.0, 1e-12);
    EXPECT_NEAR(result.payload.z, 0.0, 1e-12);
    EXPECT_EQ(result.evidence.region, SCGeometryEvidenceState::Verified);
    EXPECT_EQ(result.evidence.hit, SCGeometryEvidenceState::NotApplicable);
    EXPECT_EQ(result.evidence.optimality, SCGeometryEvidenceState::NotApplicable);
    EXPECT_EQ(result.evidence.negativeCompleteness, SCGeometryEvidenceState::Verified);
    EXPECT_EQ(result.evidence.reasons, SCGeometryFailureReason::None);
}

TEST(Transform3dCapabilityTest, RejectsInvalidAxisAndPayload)
{
    const auto zeroAxis = RotateVectorAroundAxisWithStatus({1.0, 0.0, 0.0}, {}, 0.0);
    EXPECT_EQ(zeroAxis.state, SCGeometryOperationState::InvalidInput);
    EXPECT_FALSE(zeroAxis.payloadValid);

    const auto nonFinite = RotateVectorAroundAxisWithStatus(
        {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0);
    EXPECT_EQ(nonFinite.state, SCGeometryOperationState::InvalidInput);
    EXPECT_FALSE(nonFinite.payloadValid);
}

TEST(Transform3dCapabilityTest, PreservesLengthForToleratedAxis)
{
    SCVectorRotationTolerance3d tolerance{};
    tolerance.unitAxisEpsilon = 1e-6;
    const auto result = RotateVectorAroundAxisWithStatus(
        {3.0, -2.0, 1.0}, {0.0, 0.0, 1.0 + 5e-7}, 0.25, tolerance);
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    const SCVector3d expected{3.0, -2.0, 1.0};
    EXPECT_NEAR(result.payload.Length(), expected.Length(), 1e-12);
}

TEST(Transform3dCapabilityTest, SupportsSignedSmallAndLargeAngles)
{
    const auto smallPositive = RotateVectorAroundAxisWithStatus(
        {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 1e-12);
    const auto smallNegative = RotateVectorAroundAxisWithStatus(
        {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, -1e-12);
    const auto negative = RotateVectorAroundAxisWithStatus(
        {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, -std::numbers::pi_v<double> * 0.5);
    const auto nearHalfTurn = RotateVectorAroundAxisWithStatus(
        {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, std::numbers::pi_v<double> - 1e-12);
    const double largeAngleRadians = 1000000.0 * std::numbers::pi_v<double> + 0.25;
    const auto largeAngle = RotateVectorAroundAxisWithStatus(
        {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, largeAngleRadians);
    ASSERT_EQ(smallPositive.state, SCGeometryOperationState::HasResult);
    ASSERT_EQ(smallNegative.state, SCGeometryOperationState::HasResult);
    ASSERT_EQ(negative.state, SCGeometryOperationState::HasResult);
    ASSERT_EQ(nearHalfTurn.state, SCGeometryOperationState::HasResult);
    ASSERT_EQ(largeAngle.state, SCGeometryOperationState::HasResult);
    EXPECT_NEAR(smallPositive.payload.y, 1e-12, 1e-15);
    EXPECT_NEAR(smallNegative.payload.y, -1e-12, 1e-15);
    EXPECT_NEAR(negative.payload.y, -1.0, 1e-12);
    EXPECT_NEAR(nearHalfTurn.payload.x, -1.0, 1e-12);
    EXPECT_NEAR(largeAngle.payload.x, std::cos(largeAngleRadians), 1e-12);
    EXPECT_NEAR(largeAngle.payload.y, std::sin(largeAngleRadians), 1e-12);
}

TEST(Transform3dCapabilityTest, ReturnsZeroForZeroVector)
{
    const auto result = RotateVectorAroundAxisWithStatus({}, {0.0, 0.0, 1.0}, 123.0);
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    EXPECT_EQ(result.payload, SCVector3d{});
}

TEST(Transform3dCapabilityTest, RejectsInvalidTolerance)
{
    SCVectorRotationTolerance3d tolerance{};
    tolerance.unitAxisEpsilon = 1.0;
    const auto result = RotateVectorAroundAxisWithStatus(
        {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0, tolerance);
    EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
    EXPECT_FALSE(result.payloadValid);
}
