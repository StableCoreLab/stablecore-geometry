#include "Support/BodyBooleanFixtures3d.h"

TEST(BodyBoolean3dCapabilityTest, RotatedBoxIntersectionReturnsValidatedResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildRotatedOverlapBoxBody();

    const auto result = IntersectBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 1U);
    EXPECT_GT(Geometry::Volume(result.body), 0.0);
}

TEST(BodyBoolean3dCapabilityTest, RotatedBoxUnionAndDifferenceReturnValidatedResults)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildRotatedOverlapBoxBody();

    const auto united = UnionBodies(first, second);
    const auto difference = DifferenceBodies(first, second);

    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(united.body.IsValid());
    EXPECT_TRUE(difference.body.IsEmpty());
    ASSERT_EQ(difference.bodies.size(), 3U);
    EXPECT_FALSE(difference.producedEmptyResult);
    EXPECT_GT(Geometry::Volume(united.body), 1.0);
    double differenceVolume = 0.0;
    for (const auto& component : difference.bodies)
    {
        ASSERT_TRUE(component.IsValid());
        differenceVolume += Geometry::Volume(component);
    }
    EXPECT_GT(differenceVolume, 0.0);
}

TEST(BodyBoolean3dCapabilityTest, PartiallyOverlappingCoplanarRotatedPrismsReturnExactCsgResults)
{
    const double angle = Geometry::kPi / 6.0;
    const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0, angle);
    const PolyhedronBody second = BuildRotatedPrismaticBox(-0.1, -0.5, 0.0, 0.9, 0.5, 1.0, angle);

    const auto intersection = IntersectBodies(first, second);
    const auto united = UnionBodies(first, second);
    const auto difference = DifferenceBodies(first, second);
    const double overlap = (1.0 - 0.4 * std::cos(angle)) * (1.0 - 0.4 * std::sin(angle));

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    for (const auto* result : {&intersection, &united, &difference})
    {
        ASSERT_TRUE(result->body.IsValid());
        ASSERT_EQ(result->body.ShellCount(), 1U);
        EXPECT_TRUE(result->body.ShellAt(0).IsClosed());
    }
    EXPECT_NEAR(Geometry::Volume(intersection.body), overlap, 1e-8);
    EXPECT_NEAR(Geometry::Volume(united.body), 2.0 - overlap, 1e-8);
    EXPECT_NEAR(Geometry::Volume(difference.body), 1.0 - overlap, 1e-8);

    const auto firstBrep = ConvertToBrepBody(first);
    const auto secondBrep = ConvertToBrepBody(second);
    ASSERT_TRUE(firstBrep.success);
    ASSERT_TRUE(secondBrep.success);
    const auto brepIntersection = IntersectBodies(firstBrep.body, secondBrep.body);
    const auto brepUnion = UnionBodies(firstBrep.body, secondBrep.body);
    const auto brepDifference = DifferenceBodies(firstBrep.body, secondBrep.body);
    ASSERT_EQ(brepIntersection.issue, BodyBooleanIssue3d::None) << brepIntersection.message;
    ASSERT_EQ(brepUnion.issue, BodyBooleanIssue3d::None) << brepUnion.message;
    ASSERT_EQ(brepDifference.issue, BodyBooleanIssue3d::None) << brepDifference.message;
    EXPECT_NEAR(Geometry::Volume(brepIntersection.body), overlap, 1e-8);
    EXPECT_NEAR(Geometry::Volume(brepUnion.body), 2.0 - overlap, 1e-8);
    EXPECT_NEAR(Geometry::Volume(brepDifference.body), 1.0 - overlap, 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, RotatedPolyhedralOperationsScaleWithCallerTolerance)
{
    const double angle = Geometry::kPi / 6.0;
    const double baseOverlap = (1.0 - 0.4 * std::cos(angle)) * (1.0 - 0.4 * std::sin(angle));
    for (const double scale : {1e-3, 1.0, 1e3})
    {
        SCOPED_TRACE(scale);
        const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5 * scale,
                                                               -0.5 * scale,
                                                               0.0,
                                                               0.5 * scale,
                                                               0.5 * scale,
                                                               scale,
                                                               angle);
        const PolyhedronBody second = BuildRotatedPrismaticBox(-0.1 * scale,
                                                                -0.5 * scale,
                                                                0.0,
                                                                0.9 * scale,
                                                                0.5 * scale,
                                                                scale,
                                                                angle);
        BodyBooleanOptions3d options;
        options.tolerance.distanceEpsilon = 1e-6 * scale;

        const auto intersection = IntersectBodies(first, second, options);
        const auto united = UnionBodies(first, second, options);
        const auto difference = DifferenceBodies(first, second, options);
        const double overlap = baseOverlap * scale * scale * scale;
        const double volumeTolerance = std::max(1e-14 * scale * scale * scale, overlap * 1e-7);

        ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
        ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
        ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
        EXPECT_NEAR(Geometry::Volume(intersection.body), overlap, volumeTolerance);
        EXPECT_NEAR(Geometry::Volume(united.body), (2.0 - baseOverlap) * scale * scale * scale, volumeTolerance);
        EXPECT_NEAR(Geometry::Volume(difference.body), (1.0 - baseOverlap) * scale * scale * scale, volumeTolerance);
    }
}

TEST(BodyBoolean3dCapabilityTest, PolyhedralBooleanPreservesResultsAcrossScaleAndTranslation)
{
    for (const double scale : {1e-3, 1.0, 1e3})
    {
        SCOPED_TRACE(scale);
        const Geometry::SCTransform3d transform =
            Geometry::SCTransform3d::Translation({10.0 * scale, -20.0 * scale, 30.0 * scale}) *
            Geometry::SCTransform3d::Scale({0.0, 0.0, 0.0}, scale);
        const PolyhedronBody first =
            BuildTransformedAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0, 2.0, 2.0, transform);
        const PolyhedronBody second =
            BuildTransformedAxisAlignedBoxBody(1.0, 0.0, 0.0, 3.0, 2.0, 2.0, transform);
        BodyBooleanOptions3d options;
        options.tolerance.distanceEpsilon = 1e-7 * scale;

        const auto united = UnionBodies(first, second, options);
        const auto intersection = IntersectBodies(first, second, options);
        const auto difference = DifferenceBodies(first, second, options);
        const double expectedVolumeScale = scale * scale * scale;
        const double volumeTolerance = std::max(1e-15, 1e-7 * expectedVolumeScale);

        ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
        ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
        ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
        EXPECT_NEAR(Geometry::Volume(united.body), 12.0 * expectedVolumeScale, volumeTolerance);
        EXPECT_NEAR(Geometry::Volume(intersection.body), 4.0 * expectedVolumeScale, volumeTolerance);
        EXPECT_NEAR(Geometry::Volume(difference.body), 4.0 * expectedVolumeScale, volumeTolerance);
    }
}

TEST(BodyBoolean3dCapabilityTest, CoplanarRotatedPrismsWithDifferentFaceTriangulationsArrangeExactly)
{
    const double angle = Geometry::kPi / 6.0;
    const double centerX = 0.1 * std::cos(angle) - 0.05 * std::sin(angle);
    const double centerY = 0.1 * std::sin(angle) + 0.05 * std::cos(angle);
    const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0, angle);
    const PolyhedronBody second = BuildRotatedPrismaticBox(centerX - 0.4,
                                                            centerY - 0.6,
                                                            0.0,
                                                            centerX + 0.4,
                                                            centerY + 0.6,
                                                            1.0,
                                                            angle);

    const auto intersection = IntersectBodies(first, second);
    const auto reversedIntersection = IntersectBodies(second, first);
    const auto united = UnionBodies(first, second);
    const auto reversedUnion = UnionBodies(second, first);
    const auto difference = DifferenceBodies(first, second);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_EQ(reversedIntersection.issue, BodyBooleanIssue3d::None) << reversedIntersection.message;
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_EQ(reversedUnion.issue, BodyBooleanIssue3d::None) << reversedUnion.message;
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    EXPECT_NEAR(Geometry::Volume(intersection.body), 0.8, 1e-8);
    EXPECT_NEAR(Geometry::Volume(reversedIntersection.body), 0.8, 1e-8);
    EXPECT_NEAR(Geometry::Volume(united.body), 1.16, 1e-8);
    EXPECT_NEAR(Geometry::Volume(reversedUnion.body), 1.16, 1e-8);
    EXPECT_EQ(united.body.FaceCount(), reversedUnion.body.FaceCount());
    std::vector<PolyhedronFace3d> reversedFaces;
    reversedFaces.reserve(first.FaceCount());
    for (std::size_t faceIndex = first.FaceCount(); faceIndex > 0; --faceIndex)
    {
        reversedFaces.push_back(first.FaceAt(faceIndex - 1U));
    }
    const PolyhedronBody permutedFirst(std::move(reversedFaces));
    const auto permutedUnion = UnionBodies(permutedFirst, second);
    ASSERT_EQ(permutedUnion.issue, BodyBooleanIssue3d::None) << permutedUnion.message;
    EXPECT_EQ(united.body.FaceCount(), permutedUnion.body.FaceCount());
    EXPECT_NEAR(Geometry::Volume(permutedUnion.body), 1.16, 1e-8);
    EXPECT_NEAR(Geometry::Volume(difference.body), 0.2, 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, RotatedNearGapIsNotWeldedAcrossCallerTolerance)
{
    constexpr double gap = 5e-9;
    const double angle = Geometry::kPi / 6.0;
    const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0, angle);
    const double centerX = (1.0 + gap) * std::cos(angle);
    const double centerY = (1.0 + gap) * std::sin(angle);
    const PolyhedronBody second = BuildRotatedPrismaticBox(centerX - 0.5,
                                                            centerY - 0.5,
                                                            0.0,
                                                            centerX + 0.5,
                                                            centerY + 0.5,
                                                            1.0,
                                                            angle);
    BodyBooleanOptions3d options;
    options.tolerance.distanceEpsilon = 1e-8;

    const auto intersection = IntersectBodies(first, second, options);
    const auto united = UnionBodies(first, second, options);
    const auto difference = DifferenceBodies(first, second, options);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    EXPECT_TRUE(intersection.producedEmptyResult);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(difference.body), 1.0, 1e-8);
    if (united.issue == BodyBooleanIssue3d::NumericalUncertainty)
    {
        EXPECT_TRUE(united.body.IsEmpty());
        EXPECT_TRUE(united.bodies.empty());
        EXPECT_FALSE(united.producedEmptyResult);
        return;
    }
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsEmpty());
    ASSERT_EQ(united.bodies.size(), 2U);
    EXPECT_NEAR(Geometry::Volume(united.bodies[0]), 1.0, 1e-8);
    EXPECT_NEAR(Geometry::Volume(united.bodies[1]), 1.0, 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, FaceTouchingCoplanarRotatedPrismsFollowRegularizedContactSemantics)
{
    const double angle = Geometry::kPi / 6.0;
    const double shiftX = std::cos(angle);
    const double shiftY = std::sin(angle);
    const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0, angle);
    const PolyhedronBody second = BuildRotatedPrismaticBox(-0.5 + shiftX,
                                                            -0.5 + shiftY,
                                                            0.0,
                                                            0.5 + shiftX,
                                                            0.5 + shiftY,
                                                            1.0,
                                                            angle);

    const auto intersection = IntersectBodies(first, second);
    const auto united = UnionBodies(first, second);
    const auto difference = DifferenceBodies(first, second);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    EXPECT_TRUE(intersection.producedEmptyResult);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(united.body.IsValid());
    ASSERT_TRUE(difference.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(united.body), 2.0, 1e-8);
    EXPECT_NEAR(Geometry::Volume(difference.body), 1.0, 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, EdgeTouchingCoplanarRotatedPrismsRemainSeparateRegularizedBodies)
{
    const double angle = Geometry::kPi / 6.0;
    const double shiftX = std::cos(angle) - std::sin(angle);
    const double shiftY = std::sin(angle) + std::cos(angle);
    const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0, angle);
    const PolyhedronBody second = BuildRotatedPrismaticBox(-0.5 + shiftX,
                                                            -0.5 + shiftY,
                                                            0.0,
                                                            0.5 + shiftX,
                                                            0.5 + shiftY,
                                                            1.0,
                                                            angle);

    const auto intersection = IntersectBodies(first, second);
    const auto united = UnionBodies(first, second);
    const auto difference = DifferenceBodies(first, second);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    EXPECT_TRUE(intersection.producedEmptyResult);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsEmpty());
    ASSERT_EQ(united.bodies.size(), 2U);
    EXPECT_NEAR(Geometry::Volume(united.bodies[0]), 1.0, 1e-8);
    EXPECT_NEAR(Geometry::Volume(united.bodies[1]), 1.0, 1e-8);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.bodies.empty());
    EXPECT_NEAR(Geometry::Volume(difference.body), 1.0, 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, VertexTouchingCoplanarRotatedPrismsRemainSeparateRegularizedBodies)
{
    const double angle = Geometry::kPi / 6.0;
    const double shiftX = std::cos(angle) - std::sin(angle);
    const double shiftY = std::sin(angle) + std::cos(angle);
    const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0, angle);
    const PolyhedronBody second = BuildRotatedPrismaticBox(-0.5 + shiftX,
                                                            -0.5 + shiftY,
                                                            1.0,
                                                            0.5 + shiftX,
                                                            0.5 + shiftY,
                                                            2.0,
                                                            angle);

    const auto intersection = IntersectBodies(first, second);
    const auto united = UnionBodies(first, second);
    const auto difference = DifferenceBodies(first, second);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    EXPECT_TRUE(intersection.producedEmptyResult);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsEmpty());
    ASSERT_EQ(united.bodies.size(), 2U);
    EXPECT_NEAR(Geometry::Volume(united.bodies[0]), 1.0, 1e-8);
    EXPECT_NEAR(Geometry::Volume(united.bodies[1]), 1.0, 1e-8);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.bodies.empty());
    EXPECT_NEAR(Geometry::Volume(difference.body), 1.0, 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, ConvexSatDoesNotCollapsePositiveThinOverlapToEmpty)
{
    const double angle = Geometry::kPi / 6.0;
    const double overlapWidth = 1e-7;
    const double shiftX = (1.0 - overlapWidth) * std::cos(angle);
    const double shiftY = (1.0 - overlapWidth) * std::sin(angle);
    const PolyhedronBody first = BuildRotatedPrismaticBox(-0.5, -0.5, 0.0, 0.5, 0.5, 1.0, angle);
    const PolyhedronBody second = BuildRotatedPrismaticBox(-0.5 + shiftX,
                                                            -0.5 + shiftY,
                                                            0.0,
                                                            0.5 + shiftX,
                                                            0.5 + shiftY,
                                                            1.0,
                                                            angle);

    const auto result = IntersectBodies(first, second);

    EXPECT_FALSE(result.producedEmptyResult);
    if (result.issue == BodyBooleanIssue3d::None)
    {
        ASSERT_TRUE(result.body.IsValid());
        EXPECT_GT(Geometry::Volume(result.body), 0.0);
    }
    else
    {
        ExpectNumericalUncertainty(result);
    }
}

TEST(BodyBoolean3dCapabilityTest, EqualBoundsButDifferentRotatedBoxesDoNotUseIdenticalBodyFastPath)
{
    const PolyhedronBody first = BuildRotatedPrismaticBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 0.23);
    const PolyhedronBody second = BuildRotatedPrismaticBox(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, -0.23);

    ASSERT_TRUE(first.Bounds().MinPoint().AlmostEquals(second.Bounds().MinPoint(), 1e-12));
    ASSERT_TRUE(first.Bounds().MaxPoint().AlmostEquals(second.Bounds().MaxPoint(), 1e-12));
    const auto intersection = IntersectBodies(first, second);
    const auto united = UnionBodies(first, second);
    const auto difference = DifferenceBodies(first, second);
    for (const auto* result : {&intersection, &united, &difference})
    {
        ASSERT_EQ(result->issue, BodyBooleanIssue3d::None) << result->message;
        ASSERT_TRUE(result->IsSuccess());
        if (!result->producedEmptyResult && result->body.FaceCount() > 0U)
        {
            EXPECT_TRUE(result->body.IsValid());
        }
        for (const auto& component : result->bodies)
        {
            EXPECT_TRUE(component.IsValid());
        }
    }
}

TEST(BodyBoolean3dCapabilityTest, NonCoplanarRotatedConvexBoxesIntersectAsClosedSingleShell)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildNonCoplanarRotatedOverlapBoxBody();

    const auto result = IntersectBodies(first, second);
    const auto reversed = IntersectBodies(second, first);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    EXPECT_GT(Geometry::Volume(result.body), 0.0);
    ASSERT_EQ(reversed.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(reversed.IsSuccess());
    EXPECT_NEAR(Geometry::Volume(reversed.body), Geometry::Volume(result.body), 1e-9);
    EXPECT_TRUE(reversed.body.Bounds().MinPoint().AlmostEquals(result.body.Bounds().MinPoint(), 1e-9));
    EXPECT_TRUE(reversed.body.Bounds().MaxPoint().AlmostEquals(result.body.Bounds().MaxPoint(), 1e-9));
}

TEST(BodyBoolean3dCapabilityTest, NonCoplanarRotatedConvexBrepBoxesIntersectAsClosedSingleShell)
{
    const auto first = ConvertToBrepBody(Geometry::Test::BuildUnitCubeBody());
    const auto second = ConvertToBrepBody(BuildNonCoplanarRotatedOverlapBoxBody());
    ASSERT_TRUE(first.success);
    ASSERT_TRUE(second.success);

    const auto result = IntersectBodies(first.body, second.body);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    EXPECT_GT(Geometry::Volume(result.body), 0.0);
}

TEST(BodyBoolean3dCapabilityTest, RotatedPrismaticBoxIntersectionMatchesIndependentHalfSpaceClippingOracle)
{
    std::mt19937 generator(20260902U);
    std::uniform_real_distribution<double> centerOffset(-0.25, 0.25);
    std::uniform_real_distribution<double> angleDistribution(0.12, 0.68);
    std::uniform_real_distribution<double> zDistribution(0.08, 0.32);

    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    for (int sample = 0; sample < 24; ++sample)
    {
        const double centerX = 0.5 + centerOffset(generator);
        const double centerY = 0.5 + centerOffset(generator);
        const double minZ = zDistribution(generator);
        const double angleRadians = angleDistribution(generator);
        const double minX = centerX - 0.5;
        const double minY = centerY - 0.5;
        const double maxX = centerX + 0.5;
        const double maxY = centerY + 0.5;
        const double maxZ = minZ + 1.0;
        const PolyhedronBody second =
            BuildRotatedPrismaticBox(minX, minY, minZ, maxX, maxY, maxZ, angleRadians);
        const double expectedVolume =
            RotatedPrismaticBoxIntersectionVolumeOracle(minX, minY, minZ, maxX, maxY, maxZ, angleRadians);

        ASSERT_GT(expectedVolume, 1e-5);
        const auto result = IntersectBodies(first, second);
        const auto reversed = IntersectBodies(second, first);
        const auto united = UnionBodies(first, second);
        const auto difference = DifferenceBodies(first, second);
        ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << "sample=" << sample << " " << result.message;
        ASSERT_EQ(reversed.issue, BodyBooleanIssue3d::None) << "sample=" << sample << " " << reversed.message;
        ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << "sample=" << sample << " " << united.message;
        ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << "sample=" << sample << " " << difference.message;
        ASSERT_TRUE(result.IsSuccess());
        ASSERT_TRUE(reversed.IsSuccess());
        ASSERT_TRUE(united.IsSuccess());
        ASSERT_TRUE(difference.IsSuccess());
        ASSERT_TRUE(result.body.IsValid());
        ASSERT_EQ(result.body.ShellCount(), 1U);
        for (const auto* booleanResult : {&united, &difference})
        {
            if (!booleanResult->body.IsEmpty())
            {
                EXPECT_TRUE(booleanResult->body.IsValid()) << "sample=" << sample;
            }
            for (const auto& component : booleanResult->bodies)
            {
                EXPECT_TRUE(component.IsValid()) << "sample=" << sample;
            }
        }
        EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
        EXPECT_NEAR(Geometry::Volume(result.body), expectedVolume, 1e-8) << "sample=" << sample;
        EXPECT_NEAR(Geometry::Volume(reversed.body), expectedVolume, 1e-8) << "sample=" << sample;
        const auto totalVolume = [](const Geometry::BodyBooleanResult3d& booleanResult) {
            double volume = booleanResult.body.IsEmpty() ? 0.0 : Geometry::Volume(booleanResult.body);
            for (const auto& component : booleanResult.bodies)
            {
                volume += Geometry::Volume(component);
            }
            return volume;
        };
        EXPECT_NEAR(totalVolume(united), 2.0 - expectedVolume, 1e-8) << "sample=" << sample;
        EXPECT_NEAR(totalVolume(difference), 1.0 - expectedVolume, 1e-8) << "sample=" << sample;
    }
}

TEST(BodyBoolean3dCapabilityTest, BrepRotatedBoxOperationsReturnValidatedResults)
{
    const auto first = ConvertToBrepBody(Geometry::Test::BuildUnitCubeBody());
    const auto second = ConvertToBrepBody(BuildRotatedOverlapBoxBody());
    ASSERT_TRUE(first.success);
    ASSERT_TRUE(second.success);

    const auto intersection = IntersectBodies(first.body, second.body);
    const auto united = UnionBodies(first.body, second.body);
    const auto difference = DifferenceBodies(first.body, second.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(intersection.body.IsValid());
    ASSERT_TRUE(united.body.IsValid());
    EXPECT_TRUE(difference.body.IsEmpty());
    ASSERT_EQ(difference.bodies.size(), 3U);
    EXPECT_FALSE(difference.producedEmptyResult);
    for (const auto& component : difference.bodies)
    {
        EXPECT_TRUE(component.IsValid());
    }
}
