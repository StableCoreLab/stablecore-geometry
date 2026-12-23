#include <algorithm>
#include <array>
#include <numeric>

#include "Support/BodyBooleanFixtures3d.h"

TEST(BodyBoolean3dCapabilityTest, IdenticalPolyhedronIntersectionReturnsClosedBody)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = Geometry::Test::BuildUnitCubeBody();

    const auto result = IntersectBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_EQ(result.body.VertexCount(), 8U);
    EXPECT_EQ(result.body.EdgeCount(), 12U);
    EXPECT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
}

TEST(BodyBoolean3dCapabilityTest, IdenticalPolyhedronUnionReturnsSingleClosedBody)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = Geometry::Test::BuildUnitCubeBody();

    const auto result = UnionBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    EXPECT_TRUE(result.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, IdenticalPolyhedronDifferenceReturnsDeterministicEmptyResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = Geometry::Test::BuildUnitCubeBody();

    const auto result = DifferenceBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_TRUE(result.producedEmptyResult);
    EXPECT_EQ(result.body.FaceCount(), 0U);
    EXPECT_TRUE(result.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, DisjointPolyhedronUnionReturnsTwoBodies)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildTranslatedUnitCubeBody(3.0, 0.0, 0.0);

    const auto result = UnionBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_EQ(result.bodies.size(), 2U);
    EXPECT_EQ(result.body.FaceCount(), 0U);
    EXPECT_EQ(result.bodies[0].FaceCount(), 6U);
    EXPECT_EQ(result.bodies[1].FaceCount(), 6U);
}

TEST(BodyBoolean3dCapabilityTest, DisjointPolyhedronUnionNormalizesBodyOrder)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildTranslatedUnitCubeBody(3.0, 0.0, 0.0);

    const auto result = UnionBodies(second, first);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_EQ(result.bodies.size(), 2U);
    EXPECT_EQ(result.bodies[0].FaceCount(), 6U);
    EXPECT_EQ(result.bodies[1].FaceCount(), 6U);
    const auto firstBounds = result.bodies[0].Bounds();
    const auto secondBounds = result.bodies[1].Bounds();
    EXPECT_NEAR(firstBounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(firstBounds.MaxPoint().x, 1.0, 1e-12);
    EXPECT_NEAR(secondBounds.MinPoint().x, 3.0, 1e-12);
    EXPECT_NEAR(secondBounds.MaxPoint().x, 4.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, DisjointPolyhedronUnionOrdersDistinctNearXBounds)
{
    const PolyhedronBody first = BuildTranslatedUnitCubeBody(5e-10, 0.0, 0.0);
    const PolyhedronBody second = BuildTranslatedUnitCubeBody(0.0, 3.0, 0.0);
    BodyBooleanOptions3d options{};
    options.tolerance.distanceEpsilon = 1e-12;

    const auto result = UnionBodies(first, second, options);
    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_EQ(result.bodies.size(), 2U);
    EXPECT_DOUBLE_EQ(result.bodies[0].Bounds().MinPoint().x, 0.0);
    EXPECT_DOUBLE_EQ(result.bodies[1].Bounds().MinPoint().x, 5e-10);
}

TEST(BodyBoolean3dCapabilityTest, DisjointPolyhedronDifferenceReturnsOriginalBody)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildTranslatedUnitCubeBody(3.0, 0.0, 0.0);

    const auto result = DifferenceBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_EQ(result.body.VertexCount(), 8U);
    EXPECT_EQ(result.body.EdgeCount(), 12U);
}

TEST(BodyBoolean3dCapabilityTest, OverlappingPolyhedronIntersectionReturnsSingleOverlapBox)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(0.5, 0.0, 0.0, 1.5, 1.0, 1.0);

    const auto result = IntersectBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, 0.5, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, OverlappingPolyhedronUnionReturnsSingleAxisAlignedBox)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(0.5, 0.0, 0.0, 1.5, 1.0, 1.0);

    const auto result = UnionBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 1.5, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, TouchingPolyhedronUnionReturnsSingleAxisAlignedBox)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0, 0.0, 0.0, 2.0, 1.0, 1.0);

    const auto result = UnionBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 2.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, TouchingPolyhedronIntersectionReturnsDeterministicEmptyResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0, 0.0, 0.0, 2.0, 1.0, 1.0);

    const auto intersection = IntersectBodies(first, second);

    EXPECT_EQ(intersection.issue, BodyBooleanIssue3d::None);
    EXPECT_TRUE(intersection.IsSuccess());
    EXPECT_TRUE(intersection.producedEmptyResult);
    EXPECT_EQ(intersection.body.FaceCount(), 0U);
    EXPECT_TRUE(intersection.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, ContainedPolyhedronIntersectionReturnsInnerBody)
{
    const PolyhedronBody first = BuildAxisAlignedBoxBody(-0.5, -0.5, -0.5, 1.5, 1.5, 1.5);
    const PolyhedronBody second = Geometry::Test::BuildUnitCubeBody();

    const auto result = IntersectBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_FALSE(result.producedEmptyResult);
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, ContainedPolyhedronUnionReturnsOuterBody)
{
    const PolyhedronBody first = BuildAxisAlignedBoxBody(-0.5, -0.5, -0.5, 1.5, 1.5, 1.5);
    const PolyhedronBody second = Geometry::Test::BuildUnitCubeBody();

    const auto result = UnionBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_FALSE(result.producedEmptyResult);
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, -0.5, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, -0.5, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, -0.5, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 1.5, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.5, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.5, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, DisjointPolyhedronIntersectionReturnsDeterministicEmptyResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(3.0, 0.0, 0.0, 4.0, 1.0, 1.0);

    const auto result = IntersectBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_TRUE(result.producedEmptyResult);
    EXPECT_EQ(result.body.FaceCount(), 0U);
    EXPECT_TRUE(result.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, EdgeTouchingPolyhedronIntersectionReturnsDeterministicEmptyResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0, 1.0, 0.0, 2.0, 2.0, 1.0);

    const auto intersection = IntersectBodies(first, second);

    EXPECT_EQ(intersection.issue, BodyBooleanIssue3d::None);
    EXPECT_TRUE(intersection.IsSuccess());
    EXPECT_TRUE(intersection.producedEmptyResult);
    EXPECT_EQ(intersection.body.FaceCount(), 0U);
    EXPECT_TRUE(intersection.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, VertexTouchingPolyhedronIntersectionReturnsDeterministicEmptyResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0, 1.0, 1.0, 2.0, 2.0, 2.0);

    const auto intersection = IntersectBodies(first, second);

    EXPECT_EQ(intersection.issue, BodyBooleanIssue3d::None);
    EXPECT_TRUE(intersection.IsSuccess());
    EXPECT_TRUE(intersection.producedEmptyResult);
    EXPECT_EQ(intersection.body.FaceCount(), 0U);
    EXPECT_TRUE(intersection.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, EdgeTouchingPolyhedronUnionReturnsDeterministicOrderedMultiBodyResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0, 1.0, 0.0, 2.0, 2.0, 1.0);

    const auto result = UnionBodies(second, first);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_EQ(result.bodies.size(), 2U);
    EXPECT_EQ(result.body.FaceCount(), 0U);
    EXPECT_FALSE(result.producedEmptyResult);
    const auto firstBounds = result.bodies[0].Bounds();
    const auto secondBounds = result.bodies[1].Bounds();
    EXPECT_NEAR(firstBounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(firstBounds.MaxPoint().x, 1.0, 1e-12);
    EXPECT_NEAR(secondBounds.MinPoint().x, 1.0, 1e-12);
    EXPECT_NEAR(secondBounds.MaxPoint().x, 2.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, VertexTouchingPolyhedronDifferenceReturnsOriginalBody)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0, 1.0, 1.0, 2.0, 2.0, 2.0);

    const auto result = DifferenceBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_FALSE(result.producedEmptyResult);
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, TouchingPolyhedronDifferenceReturnsOriginalBody)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0, 0.0, 0.0, 2.0, 1.0, 1.0);

    const auto result = DifferenceBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, OverlappingPolyhedronDifferenceReturnsRemainingSingleBox)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(0.5, 0.0, 0.0, 1.0, 1.0, 1.0);

    const auto result = DifferenceBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    ASSERT_TRUE(result.bodies.empty());
    EXPECT_EQ(result.body.FaceCount(), 6U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    const auto bounds = result.body.Bounds();
    EXPECT_NEAR(bounds.MinPoint().x, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().y, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MinPoint().z, 0.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().x, 0.5, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().y, 1.0, 1e-12);
    EXPECT_NEAR(bounds.MaxPoint().z, 1.0, 1e-12);
}

TEST(BodyBoolean3dCapabilityTest, ContainedPolyhedronDifferenceReturnsDeterministicEmptyResult)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(-0.5, -0.5, -0.5, 1.5, 1.5, 1.5);

    const auto result = DifferenceBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_TRUE(result.producedEmptyResult);
    EXPECT_EQ(result.body.FaceCount(), 0U);
    EXPECT_TRUE(result.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, OverlappingAxisAlignedBoxUnionReturnsClosedOrthogonalSolid)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody contained = BuildAxisAlignedBoxBody(0.5, 0.5, 0.5, 1.5, 1.5, 1.5);
    const auto united = UnionBodies(first, contained);

    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(united.IsSuccess());
    EXPECT_TRUE(united.bodies.empty());
    ASSERT_TRUE(united.body.IsValid());
    ASSERT_EQ(united.body.ShellCount(), 1U);
    EXPECT_TRUE(united.body.ShellAt(0).IsClosed());
    EXPECT_NEAR(Geometry::Volume(united.body), 1.875, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, PartialAxisAlignedBoxDifferenceReturnsClosedSolid)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(0.5, 0.5, 0.0, 1.5, 1.5, 1.0);

    const auto difference = DifferenceBodies(first, second);

    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(difference.IsSuccess());
    ASSERT_TRUE(difference.body.IsValid());
    ASSERT_EQ(difference.body.ShellCount(), 1U);
    EXPECT_TRUE(difference.body.ShellAt(0).IsClosed());
    EXPECT_NEAR(Geometry::Volume(difference.body), 0.75, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, GeneralUnionPreservesOverlappingConcaveBoundaryAndVolume)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody second = BuildAxisAlignedBoxBody(0.5, 0.5, 0.0, 1.5, 1.5, 1.0);

    const auto result = UnionBodies(first, second);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.bodies.empty());
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    EXPECT_NEAR(Geometry::Volume(result.body), 1.75, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, GeneralDifferenceGroupsCavityShellWithOuterShell)
{
    const PolyhedronBody outer = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody cavity = BuildAxisAlignedBoxBody(0.2, 0.2, 0.2, 0.8, 0.8, 0.8);

    const auto result = DifferenceBodies(outer, cavity);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.bodies.empty());
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 2U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    EXPECT_TRUE(result.body.ShellAt(1).IsClosed());
    EXPECT_NEAR(Geometry::Volume(result.body), 0.784, 1e-9);

    const auto outerBrep = ConvertToBrepBody(outer);
    const auto cavityBrep = ConvertToBrepBody(cavity);
    ASSERT_TRUE(outerBrep.success);
    ASSERT_TRUE(cavityBrep.success);
    const auto brepResult = DifferenceBodies(outerBrep.body, cavityBrep.body);
    ASSERT_EQ(brepResult.issue, BodyBooleanIssue3d::None) << brepResult.message;
    ASSERT_TRUE(brepResult.bodies.empty());
    ASSERT_EQ(brepResult.body.ShellCount(), 2U);
    EXPECT_NEAR(Geometry::Volume(brepResult.body), Geometry::Volume(result.body), 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, GeneralContainmentProofHandlesNonConvexCoveringBody)
{
    const auto firstArm = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0, 1.0, 1.0));
    const auto secondArm = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 2.0, 1.0));
    const auto inner = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.2, 0.2, 0.2, 0.8, 0.8, 0.8));
    ASSERT_TRUE(firstArm.success);
    ASSERT_TRUE(secondArm.success);
    ASSERT_TRUE(inner.success);
    const auto covering = UnionBodies(firstArm.body, secondArm.body);
    ASSERT_EQ(covering.issue, BodyBooleanIssue3d::None) << covering.message;
    ASSERT_TRUE(covering.body.IsValid());
    ASSERT_EQ(covering.body.ShellCount(), 1U);
    ASSERT_NEAR(Geometry::Volume(covering.body), 3.0, 1e-9);
    const auto centerLocation = Geometry::LocatePointWithStatus({0.5, 0.5, 0.5}, covering.body);
    ASSERT_EQ(centerLocation.state, Geometry::SCGeometryOperationState::HasResult);
    ASSERT_TRUE(centerLocation.payloadValid);
    ASSERT_EQ(centerLocation.payload, Geometry::SCPointContainment3d::Inside);

    const auto intersection = IntersectBodies(covering.body, inner.body);
    const auto united = UnionBodies(inner.body, covering.body);
    const auto emptyDifference = DifferenceBodies(inner.body, covering.body);
    const auto cavityDifference = DifferenceBodies(covering.body, inner.body);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_TRUE(intersection.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(intersection.body), 0.216, 1e-9);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(united.body), 3.0, 1e-9);
    ASSERT_EQ(emptyDifference.issue, BodyBooleanIssue3d::None) << emptyDifference.message;
    EXPECT_TRUE(emptyDifference.producedEmptyResult);
    EXPECT_TRUE(emptyDifference.body.IsEmpty());
    EXPECT_TRUE(emptyDifference.bodies.empty());
    ASSERT_EQ(cavityDifference.issue, BodyBooleanIssue3d::None) << cavityDifference.message;
    ASSERT_TRUE(cavityDifference.body.IsValid());
    ASSERT_EQ(cavityDifference.body.ShellCount(), 2U);
    EXPECT_NEAR(Geometry::Volume(cavityDifference.body), 2.784, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, GeneralDifferenceRejectsMultiShellInputByContract)
{
    const PolyhedronBody outer = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody firstCavity = BuildAxisAlignedBoxBody(0.1, 0.2, 0.2, 0.3, 0.4, 0.4);
    const auto firstCavityBrep = ConvertToBrepBody(firstCavity);
    ASSERT_TRUE(firstCavityBrep.success);
    const auto firstCut = DifferenceBodies(outer, firstCavity);
    ASSERT_EQ(firstCut.issue, BodyBooleanIssue3d::None) << firstCut.message;
    ASSERT_TRUE(firstCut.body.IsValid());
    ASSERT_EQ(firstCut.body.ShellCount(), 2U);

    const auto secondCut = DifferenceBodies(firstCut.body, firstCavityBrep.body);

    EXPECT_EQ(secondCut.issue, BodyBooleanIssue3d::UnsupportedOperation);
    EXPECT_TRUE(secondCut.body.IsEmpty());
    EXPECT_TRUE(secondCut.bodies.empty());
    EXPECT_FALSE(secondCut.producedEmptyResult);
}

TEST(BodyBoolean3dCapabilityTest, CloseSeparatedBodiesAreNotWeldedAcrossCallerTolerance)
{
    constexpr double gap = 5e-9;
    const PolyhedronBody first = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 1.0, 1.0, 1.0);
    const PolyhedronBody second = BuildAxisAlignedBoxBody(1.0 + gap, 0.0, 0.0, 2.0 + gap, 1.0, 1.0);
    BodyBooleanOptions3d options;
    options.tolerance.distanceEpsilon = 1e-8;

    const auto intersection = IntersectBodies(first, second, options);
    const auto result = UnionBodies(first, second, options);
    const auto difference = DifferenceBodies(first, second, options);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    EXPECT_TRUE(intersection.producedEmptyResult);
    EXPECT_TRUE(intersection.body.IsEmpty());
    EXPECT_TRUE(intersection.bodies.empty());
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(difference.body), 1.0, 1e-8);
    if (result.issue == BodyBooleanIssue3d::NumericalUncertainty)
    {
        EXPECT_TRUE(result.body.IsEmpty());
        EXPECT_TRUE(result.bodies.empty());
        EXPECT_FALSE(result.producedEmptyResult);
        return;
    }
    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.body.IsEmpty());
    ASSERT_EQ(result.bodies.size(), 2U);
    EXPECT_NEAR(Geometry::Volume(result.bodies[0]), 1.0, 1e-8);
    EXPECT_NEAR(Geometry::Volume(result.bodies[1]), 1.0, 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, ConvexHalfSpaceProofHandlesContainedNonConvexBody)
{
    const PolyhedronBody firstArm = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0, 1.0, 1.0);
    const PolyhedronBody secondArm = BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 2.0, 1.0);
    const auto concave = UnionBodies(firstArm, secondArm);
    ASSERT_EQ(concave.issue, BodyBooleanIssue3d::None) << concave.message;
    ASSERT_TRUE(concave.body.IsValid());
    ASSERT_NEAR(Geometry::Volume(concave.body), 3.0, 1e-9);

    const PolyhedronBody rotatedContainer =
        BuildRotatedPrismaticBox(-10.0, -10.0, -2.0, 10.0, 10.0, 3.0, Geometry::kPi / 7.0);
    const auto container = ConvertToBrepBody(rotatedContainer);
    ASSERT_TRUE(container.success);

    const auto intersection = IntersectBodies(concave.body, container.body);
    const auto united = UnionBodies(concave.body, container.body);
    const auto difference = DifferenceBodies(concave.body, container.body);

    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_TRUE(intersection.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(intersection.body), 3.0, 1e-9);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(united.body), Geometry::Volume(container.body), 1e-8);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    EXPECT_TRUE(difference.producedEmptyResult);
    EXPECT_TRUE(difference.body.IsEmpty());
    EXPECT_TRUE(difference.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, ConvexContainmentProofDoesNotEraseSubToleranceExteriorSliver)
{
    constexpr double exteriorSliver = 5e-9;
    const PolyhedronBody firstArm = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0 + exteriorSliver, 1.0, 1.0);
    const PolyhedronBody secondArm = BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 2.0, 1.0);
    const auto concave = UnionBodies(firstArm, secondArm);
    ASSERT_EQ(concave.issue, BodyBooleanIssue3d::None) << concave.message;
    const PolyhedronBody containerPolyhedron = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0, 2.0, 1.0);
    const auto container = ConvertToBrepBody(containerPolyhedron);
    ASSERT_TRUE(container.success);
    BodyBooleanOptions3d options;
    options.tolerance.distanceEpsilon = 1e-8;

    const auto difference = DifferenceBodies(concave.body, container.body, options);

    EXPECT_FALSE(difference.producedEmptyResult);
    if (difference.issue == BodyBooleanIssue3d::NumericalUncertainty)
    {
        EXPECT_TRUE(difference.body.IsEmpty());
        EXPECT_TRUE(difference.bodies.empty());
        return;
    }
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    const double remainingVolume = difference.body.IsEmpty()
                                       ? std::accumulate(difference.bodies.begin(), difference.bodies.end(), 0.0,
                                                         [](double total, const Geometry::SCBrepBody& body) {
                                                             return total + Geometry::Volume(body);
                                                         })
                                       : Geometry::Volume(difference.body);
    EXPECT_GT(remainingVolume, 0.0);
}

TEST(BodyBoolean3dCapabilityTest, GeneralDifferenceReturnsSeparatedSolidComponents)
{
    const PolyhedronBody stock = Geometry::Test::BuildUnitCubeBody();
    const PolyhedronBody separatingSlot = BuildAxisAlignedBoxBody(0.4, 0.0, 0.0, 0.6, 1.0, 1.0);

    const auto result = DifferenceBodies(stock, separatingSlot);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.body.IsEmpty());
    ASSERT_EQ(result.bodies.size(), 2U);
    double totalVolume = 0.0;
    for (const Geometry::SCBrepBody& component : result.bodies)
    {
        ASSERT_TRUE(component.IsValid());
        ASSERT_EQ(component.ShellCount(), 1U);
        EXPECT_TRUE(component.ShellAt(0).IsClosed());
        totalVolume += Geometry::Volume(component);
    }
    EXPECT_NEAR(totalVolume, 0.8, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, GeneralDifferenceIsStableUnderInputFacePermutation)
{
    const PolyhedronBody first = Geometry::Test::BuildUnitCubeBody();
    std::vector<PolyhedronFace3d> reversedFaces;
    reversedFaces.reserve(first.FaceCount());
    for (std::size_t faceIndex = first.FaceCount(); faceIndex > 0; --faceIndex)
    {
        reversedFaces.push_back(first.FaceAt(faceIndex - 1));
    }
    const PolyhedronBody permutedFirst(std::move(reversedFaces));
    const PolyhedronBody cutter = BuildAxisAlignedBoxBody(0.5, 0.5, 0.0, 1.5, 1.5, 1.0);

    const auto result = DifferenceBodies(first, cutter);
    const auto permutedResult = DifferenceBodies(permutedFirst, cutter);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_EQ(permutedResult.issue, BodyBooleanIssue3d::None);
    ASSERT_EQ(result.body.FaceCount(), permutedResult.body.FaceCount());
    EXPECT_NEAR(Geometry::Volume(result.body), Geometry::Volume(permutedResult.body), 1e-12);
    EXPECT_TRUE(result.body.Bounds().MinPoint().AlmostEquals(permutedResult.body.Bounds().MinPoint(), 1e-12));
    EXPECT_TRUE(result.body.Bounds().MaxPoint().AlmostEquals(permutedResult.body.Bounds().MaxPoint(), 1e-12));
}

TEST(BodyBoolean3dCapabilityTest, FaceTouchingLShapePolyhedronUnionReturnsClosedOrthogonalSolid)
{
    const PolyhedronBody first = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0, 1.0, 1.0);
    const PolyhedronBody second = BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 2.0, 1.0);

    const auto result = UnionBodies(first, second);
    const auto reversed = UnionBodies(second, first);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_TRUE(result.bodies.empty());
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    EXPECT_NEAR(Geometry::Volume(result.body), 3.0, 1e-9);
    const auto bounds = result.body.Bounds();
    EXPECT_TRUE(bounds.MinPoint().AlmostEquals(SCPoint3d{0.0, 0.0, 0.0}, 1e-12));
    EXPECT_TRUE(bounds.MaxPoint().AlmostEquals(SCPoint3d{2.0, 2.0, 1.0}, 1e-12));
    ASSERT_EQ(reversed.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(reversed.IsSuccess());
    EXPECT_EQ(reversed.body.FaceCount(), result.body.FaceCount());
    EXPECT_NEAR(Geometry::Volume(reversed.body), Geometry::Volume(result.body), 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, FaceTouchingLShapeBrepUnionPreservesTopologyAndVolume)
{
    const auto first = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0, 1.0, 1.0));
    const auto second = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 2.0, 1.0));
    ASSERT_TRUE(first.success);
    ASSERT_TRUE(second.success);

    const auto result = UnionBodies(second.body, first.body);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(result.IsSuccess());
    EXPECT_TRUE(result.bodies.empty());
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 1U);
    EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
    EXPECT_NEAR(Geometry::Volume(result.body), 3.0, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, RaftSectionStepSlopeAttachmentUnionAcceptsTouchingBodies)
{
    constexpr double kBoundaryX = 6000.0;
    constexpr double kEdgeStartY = 27000.0;
    constexpr double kEdgeEndY = 18000.0;
    constexpr double kTopZ = -2200.0;
    const auto base = ConvertToBrepBody(
        BuildAxisAlignedBoxBody(kBoundaryX, kEdgeEndY, -3000.0, 13700.9419152276, kEdgeStartY, kTopZ));
    ASSERT_TRUE(base.success);

    const std::array<Point2d, 4> profile{{{0.0, -200.0}, {700.0, -200.0}, {500.0, 0.0}, {0.0, 0.0}}};
    std::vector<SCPoint3d> firstCap;
    std::vector<SCPoint3d> secondCap;
    firstCap.reserve(profile.size());
    secondCap.reserve(profile.size());
    for (const Point2d& point : profile)
    {
        firstCap.emplace_back(kBoundaryX - point.x, kEdgeStartY, kTopZ + point.y);
        secondCap.emplace_back(kBoundaryX - point.x, kEdgeEndY, kTopZ + point.y);
    }

    // 注意：C++ 函数参数求值顺序未指定，不能把 vertices.front() 与 std::move(vertices)
    // 放在同一个 PolyhedronFace3d 构造调用里 —— move 可能在 front() 求值之前发生，
    // 导致对已 moved-from 的空 vector 调用 front()（MSVC Debug 断言会触发崩溃）。
    // 因此先把首顶点与平面存好，再把顶点移动给 loop。
    const auto makeFace = [](std::vector<SCPoint3d> vertices) {
        const SCPoint3d origin = vertices.front();
        const SCVector3d normal = Geometry::Cross(vertices[1] - vertices[0], vertices[2] - vertices[0]);
        return PolyhedronFace3d(SCPlane::FromPointAndNormal(origin, normal),
                                PolyhedronLoop3d(std::move(vertices)));
    };
    std::vector<PolyhedronFace3d> attachmentFaces;
    std::vector<SCPoint3d> reversedFirstCap = firstCap;
    std::reverse(reversedFirstCap.begin(), reversedFirstCap.end());
    attachmentFaces.push_back(makeFace(std::move(reversedFirstCap)));
    attachmentFaces.push_back(makeFace(secondCap));
    for (std::size_t index = 0; index < profile.size(); ++index)
    {
        const std::size_t next = (index + 1U) % profile.size();
        attachmentFaces.push_back(makeFace(
            {firstCap[index], firstCap[next], secondCap[next], secondCap[index]}));
    }
    const PolyhedronBody attachment(std::move(attachmentFaces));
    ASSERT_TRUE(attachment.IsValid());
    const auto attachmentBrep = ConvertToBrepBody(attachment);
    ASSERT_TRUE(attachmentBrep.success);

    const auto result = UnionBodies(base.body, attachmentBrep.body);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.IsSuccess()) << result.message;
    double resultVolume = 0.0;
    if (result.bodies.empty())
    {
        ASSERT_TRUE(result.body.IsValid());
        ASSERT_EQ(result.body.ShellCount(), 1U);
        EXPECT_TRUE(result.body.ShellAt(0).IsClosed());
        resultVolume = Geometry::Volume(result.body);
    }
    else
    {
        EXPECT_TRUE(result.body.IsEmpty());
        for (const auto& body : result.bodies)
        {
            ASSERT_TRUE(body.IsValid());
            ASSERT_EQ(body.ShellCount(), 1U);
            EXPECT_TRUE(body.ShellAt(0).IsClosed());
            resultVolume += Geometry::Volume(body);
        }
    }
    EXPECT_NEAR(resultVolume, Geometry::Volume(base.body) + Geometry::Volume(attachmentBrep.body), 1e-3);
}

TEST(BodyBoolean3dCapabilityTest, NonConvexIntersectionReturnsTwoDisconnectedComponents)
{
    const PolyhedronBody leftRail = BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 3.0, 1.0);
    const PolyhedronBody baseRail = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 3.0, 1.0, 1.0);
    const auto rightRail = ConvertToBrepBody(
        BuildAxisAlignedBoxBody(2.0, 0.9, 0.0, 3.0, 3.0, 1.0));
    ASSERT_TRUE(rightRail.success);
    const auto leftAndBase = UnionBodies(leftRail, baseRail);
    ASSERT_EQ(leftAndBase.issue, BodyBooleanIssue3d::None) << leftAndBase.message;
    ASSERT_TRUE(leftAndBase.body.IsValid());
    const auto uShape = UnionBodies(leftAndBase.body, rightRail.body);
    ASSERT_EQ(uShape.issue, BodyBooleanIssue3d::None) << uShape.message;
    ASSERT_TRUE(uShape.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(uShape.body), 7.0, 1e-9);

    const auto upperCrossBar = ConvertToBrepBody(
        BuildAxisAlignedBoxBody(0.0, 2.0, 0.0, 3.0, 2.5, 1.0));
    ASSERT_TRUE(upperCrossBar.success);
    const auto result = IntersectBodies(uShape.body, upperCrossBar.body);

    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.body.IsEmpty());
    ASSERT_EQ(result.bodies.size(), 2U);
    double totalVolume = 0.0;
    for (const Geometry::SCBrepBody& component : result.bodies)
    {
        ASSERT_TRUE(component.IsValid());
        ASSERT_EQ(component.ShellCount(), 1U);
        EXPECT_TRUE(component.ShellAt(0).IsClosed());
        totalVolume += Geometry::Volume(component);
    }
    EXPECT_NEAR(totalVolume, 1.0, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, NonConvexBrepOperationsReturnExactExpectedComponents)
{
    const auto first = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 2.0, 1.0, 1.0));
    const auto second = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 2.0, 1.0));
    ASSERT_TRUE(first.success);
    ASSERT_TRUE(second.success);

    const auto lShape = UnionBodies(first.body, second.body);
    ASSERT_EQ(lShape.issue, BodyBooleanIssue3d::None);
    ASSERT_TRUE(lShape.IsSuccess());
    const auto intersection = IntersectBodies(lShape.body, first.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_TRUE(intersection.body.IsValid());
    EXPECT_TRUE(intersection.bodies.empty());
    ASSERT_EQ(intersection.body.ShellCount(), 1U);
    EXPECT_NEAR(Geometry::Volume(intersection.body), 2.0, 1e-9);
    const auto unionWithContainedBox = UnionBodies(lShape.body, first.body);
    ASSERT_EQ(unionWithContainedBox.issue, BodyBooleanIssue3d::None) << unionWithContainedBox.message;
    EXPECT_NEAR(Geometry::Volume(unionWithContainedBox.body), 3.0, 1e-9);
    const auto difference = DifferenceBodies(lShape.body, first.body);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsValid());
    ASSERT_EQ(difference.body.ShellCount(), 1U);
    EXPECT_NEAR(Geometry::Volume(difference.body), 1.0, 1e-9);
}

TEST(BodyBoolean3dCapabilityTest, NonConvexDifferenceSplitsIntoThreeClosedComponents)
{
    const PolyhedronBody leftRail = BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 3.0, 1.0);
    const PolyhedronBody baseRail = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 3.0, 1.0, 1.0);
    const auto rightRail = ConvertToBrepBody(
        BuildAxisAlignedBoxBody(2.0, 0.9, 0.0, 3.0, 3.0, 1.0));
    ASSERT_TRUE(rightRail.success);

    const auto leftAndBase = UnionBodies(leftRail, baseRail);
    ASSERT_EQ(leftAndBase.issue, BodyBooleanIssue3d::None) << leftAndBase.message;
    ASSERT_TRUE(leftAndBase.body.IsValid());
    const auto uShape = UnionBodies(leftAndBase.body, rightRail.body);
    ASSERT_EQ(uShape.issue, BodyBooleanIssue3d::None) << uShape.message;
    ASSERT_TRUE(uShape.body.IsValid());
    ASSERT_NEAR(Geometry::Volume(uShape.body), 7.0, 1e-9);

    const auto crossCut = ConvertToBrepBody(
        BuildAxisAlignedBoxBody(-0.1, 1.4, -0.1, 3.1, 1.6, 1.1));
    ASSERT_TRUE(crossCut.success);
    const auto difference = DifferenceBodies(uShape.body, crossCut.body);

    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsEmpty());
    ASSERT_EQ(difference.bodies.size(), 3U);
    std::vector<double> componentVolumes;
    componentVolumes.reserve(difference.bodies.size());
    for (const Geometry::SCBrepBody& component : difference.bodies)
    {
        ASSERT_TRUE(component.IsValid());
        ASSERT_EQ(component.ShellCount(), 1U);
        ASSERT_TRUE(component.ShellAt(0).IsClosed());
        componentVolumes.push_back(Geometry::Volume(component));
    }
    std::sort(componentVolumes.begin(), componentVolumes.end());
    EXPECT_NEAR(componentVolumes[0], 1.4, 1e-8);
    EXPECT_NEAR(componentVolumes[1], 1.4, 1e-8);
    EXPECT_NEAR(componentVolumes[2], 3.8, 1e-8);
    EXPECT_NEAR(componentVolumes[0] + componentVolumes[1] + componentVolumes[2], 6.6, 1e-8);
}


TEST(BodyBoolean3dCapabilityTest, RotatedNonConvexBodiesSupportUnionIntersectionAndSplitDifference)
{
    const SCPoint3d rotationOrigin{1.5, 1.5, 0.5};
    const double x = Geometry::kPi / 7.0;
    const double y = Geometry::kPi / 6.0;
    const double z = Geometry::kPi / 5.0;
    const Geometry::SCMatrix3d rotationX{1.0, 0.0, 0.0,
                               0.0, std::cos(x), -std::sin(x),
                               0.0, std::sin(x), std::cos(x)};
    const Geometry::SCMatrix3d rotationY{std::cos(y), 0.0, std::sin(y),
                               0.0, 1.0, 0.0,
                               -std::sin(y), 0.0, std::cos(y)};
    const Geometry::SCMatrix3d rotationZ{std::cos(z), -std::sin(z), 0.0,
                               std::sin(z), std::cos(z), 0.0,
                               0.0, 0.0, 1.0};
    const Geometry::SCMatrix3d rotation = rotationZ * rotationY * rotationX;
    const Geometry::SCTransform3d transform{rotation, rotationOrigin - rotation * rotationOrigin};
    const PolyhedronBody leftRail = BuildTransformedAxisAlignedBoxBody(
        0.0, 1.0, 0.0, 1.0, 3.0, 1.0, transform);
    const PolyhedronBody baseRail = BuildTransformedAxisAlignedBoxBody(
        0.0, 0.0, 0.0, 3.0, 1.0, 1.0, transform);
    const PolyhedronBody rightRail = BuildTransformedAxisAlignedBoxBody(
        2.0, 0.9, 0.0, 3.0, 3.0, 1.0, transform);
    const auto rightRailBrep = ConvertToBrepBody(rightRail);
    ASSERT_TRUE(rightRailBrep.success);

    const auto leftAndBase = UnionBodies(leftRail, baseRail);
    ASSERT_EQ(leftAndBase.issue, BodyBooleanIssue3d::None) << leftAndBase.message;
    const auto uShape = UnionBodies(leftAndBase.body, rightRailBrep.body);
    ASSERT_EQ(uShape.issue, BodyBooleanIssue3d::None) << uShape.message;
    ASSERT_NEAR(Geometry::Volume(uShape.body), 7.0, 1e-8);

    const PolyhedronBody crossBar = BuildTransformedAxisAlignedBoxBody(
        0.0, 2.0, 0.0, 3.0, 2.5, 1.0, transform);
    const auto crossBarBrep = ConvertToBrepBody(crossBar);
    ASSERT_TRUE(crossBarBrep.success);
    const auto intersection = IntersectBodies(uShape.body, crossBarBrep.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_TRUE(intersection.body.IsEmpty());
    ASSERT_EQ(intersection.bodies.size(), 2U);
    double intersectionVolume = 0.0;
    for (const Geometry::SCBrepBody& component : intersection.bodies)
    {
        ASSERT_TRUE(component.IsValid());
        ASSERT_EQ(component.ShellCount(), 1U);
        ASSERT_TRUE(component.ShellAt(0).IsClosed());
        intersectionVolume += Geometry::Volume(component);
    }
    EXPECT_NEAR(intersectionVolume, 1.0, 1e-8);
    const auto united = UnionBodies(uShape.body, crossBarBrep.body);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    EXPECT_NEAR(Geometry::Volume(united.body), 7.5, 1e-8);

    const PolyhedronBody crossCut = BuildTransformedAxisAlignedBoxBody(
        -0.1, 1.4, -0.1, 3.1, 1.6, 1.1, transform);
    const auto crossCutBrep = ConvertToBrepBody(crossCut);
    ASSERT_TRUE(crossCutBrep.success);
    const auto difference = DifferenceBodies(uShape.body, crossCutBrep.body);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsEmpty());
    ASSERT_EQ(difference.bodies.size(), 3U);
    std::vector<double> differenceVolumes;
    for (const Geometry::SCBrepBody& component : difference.bodies)
    {
        ASSERT_TRUE(component.IsValid());
        ASSERT_EQ(component.ShellCount(), 1U);
        ASSERT_TRUE(component.ShellAt(0).IsClosed());
        differenceVolumes.push_back(Geometry::Volume(component));
    }
    std::sort(differenceVolumes.begin(), differenceVolumes.end());
    EXPECT_NEAR(differenceVolumes[0], 1.4, 1e-8);
    EXPECT_NEAR(differenceVolumes[1], 1.4, 1e-8);
    EXPECT_NEAR(differenceVolumes[2], 3.8, 1e-8);
}


TEST(BodyBoolean3dCapabilityTest, RotatedNonConvexDisjointCavityProvesEmptyIntersection)
{
    const SCPoint3d rotationOrigin{1.5, 1.5, 0.5};
    const double angle = Geometry::kPi / 5.0;
    const PolyhedronBody leftRail = BuildRotatedAxisAlignedBoxBody(
        0.0, 1.0, 0.0, 1.0, 3.0, 1.0, rotationOrigin, angle);
    const PolyhedronBody baseRail = BuildRotatedAxisAlignedBoxBody(
        0.0, 0.0, 0.0, 3.0, 1.0, 1.0, rotationOrigin, angle);
    const PolyhedronBody rightRail = BuildRotatedAxisAlignedBoxBody(
        2.0, 0.9, 0.0, 3.0, 3.0, 1.0, rotationOrigin, angle);
    const auto rightRailBrep = ConvertToBrepBody(rightRail);
    ASSERT_TRUE(rightRailBrep.success);
    const auto leftAndBase = UnionBodies(leftRail, baseRail);
    ASSERT_EQ(leftAndBase.issue, BodyBooleanIssue3d::None) << leftAndBase.message;
    const auto uShape = UnionBodies(leftAndBase.body, rightRailBrep.body);
    ASSERT_EQ(uShape.issue, BodyBooleanIssue3d::None) << uShape.message;

    const PolyhedronBody cavityBox = BuildRotatedAxisAlignedBoxBody(
        1.2, 1.4, 0.1, 1.8, 1.8, 0.9, rotationOrigin, angle);
    const auto cavityBrep = ConvertToBrepBody(cavityBox);
    ASSERT_TRUE(cavityBrep.success);
    const Geometry::SCBox3d uBounds = Geometry::Bounds(uShape.body);
    const Geometry::SCBox3d cavityBounds = Geometry::Bounds(cavityBrep.body);
    ASSERT_TRUE(uBounds.IsValid());
    ASSERT_TRUE(cavityBounds.IsValid());
    EXPECT_LE(uBounds.MinPoint().x, cavityBounds.MaxPoint().x);
    EXPECT_GE(uBounds.MaxPoint().x, cavityBounds.MinPoint().x);
    EXPECT_LE(uBounds.MinPoint().y, cavityBounds.MaxPoint().y);
    EXPECT_GE(uBounds.MaxPoint().y, cavityBounds.MinPoint().y);

    const auto intersection = IntersectBodies(uShape.body, cavityBrep.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_TRUE(intersection.producedEmptyResult);
    EXPECT_TRUE(intersection.body.IsEmpty());
    EXPECT_TRUE(intersection.bodies.empty());
    const auto reversedIntersection = IntersectBodies(cavityBrep.body, uShape.body);
    ASSERT_EQ(reversedIntersection.issue, BodyBooleanIssue3d::None) << reversedIntersection.message;
    EXPECT_TRUE(reversedIntersection.producedEmptyResult);
    EXPECT_TRUE(reversedIntersection.body.IsEmpty());
    EXPECT_TRUE(reversedIntersection.bodies.empty());

    const auto united = UnionBodies(uShape.body, cavityBrep.body);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsEmpty());
    ASSERT_EQ(united.bodies.size(), 2U);
    EXPECT_NEAR(Geometry::Volume(united.bodies[0]) + Geometry::Volume(united.bodies[1]), 7.192, 1e-8);

    const auto difference = DifferenceBodies(uShape.body, cavityBrep.body);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(difference.body), 7.0, 1e-8);
}


TEST(BodyBoolean3dCapabilityTest, DisjointRotatedNonConvexBodiesWithOverlappingBoundsAreProvenEmpty)
{
    const SCPoint3d rotationOrigin{1.5, 1.5, 0.5};
    const double angle = Geometry::kPi / 5.0;
    const auto rotatedBox = [&](double minX, double minY, double minZ,
                                double maxX, double maxY, double maxZ) {
        return BuildRotatedAxisAlignedBoxBody(
            minX, minY, minZ, maxX, maxY, maxZ, rotationOrigin, angle);
    };

    const auto leftRail = ConvertToBrepBody(rotatedBox(0.0, 1.0, 0.0, 1.0, 3.0, 1.0));
    const auto baseRail = ConvertToBrepBody(rotatedBox(0.0, 0.0, 0.0, 3.0, 1.0, 1.0));
    const auto rightRail = ConvertToBrepBody(rotatedBox(2.0, 0.9, 0.0, 3.0, 3.0, 1.0));
    ASSERT_TRUE(leftRail.success);
    ASSERT_TRUE(baseRail.success);
    ASSERT_TRUE(rightRail.success);
    const auto leftAndBase = UnionBodies(leftRail.body, baseRail.body);
    ASSERT_EQ(leftAndBase.issue, BodyBooleanIssue3d::None) << leftAndBase.message;
    const auto uShape = UnionBodies(leftAndBase.body, rightRail.body);
    ASSERT_EQ(uShape.issue, BodyBooleanIssue3d::None) << uShape.message;

    const auto innerVertical = ConvertToBrepBody(rotatedBox(1.2, 1.4, 0.1, 1.45, 1.8, 0.9));
    const auto innerHorizontal = ConvertToBrepBody(rotatedBox(1.2, 1.4, 0.1, 1.8, 1.5, 0.9));
    ASSERT_TRUE(innerVertical.success);
    ASSERT_TRUE(innerHorizontal.success);
    const auto innerL = UnionBodies(innerVertical.body, innerHorizontal.body);
    ASSERT_EQ(innerL.issue, BodyBooleanIssue3d::None) << innerL.message;
    ASSERT_TRUE(innerL.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(innerL.body), 0.108, 1e-8);

    const auto intersection = IntersectBodies(uShape.body, innerL.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_TRUE(intersection.producedEmptyResult);
    EXPECT_TRUE(intersection.body.IsEmpty());
    EXPECT_TRUE(intersection.bodies.empty());
    const auto united = UnionBodies(uShape.body, innerL.body);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsEmpty());
    ASSERT_EQ(united.bodies.size(), 2U);
    EXPECT_NEAR(Geometry::Volume(united.bodies[0]) + Geometry::Volume(united.bodies[1]), 7.108, 1e-8);
    const auto difference = DifferenceBodies(uShape.body, innerL.body);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(difference.body), 7.0, 1e-8);
}


TEST(BodyBoolean3dCapabilityTest, GeneralPlanarCsgNormalizesReversedFacesAndRotatedLoopStarts)
{
    const auto reverseAndRotate = [](const PolyhedronBody& source) {
        std::vector<PolyhedronFace3d> faces;
        faces.reserve(source.FaceCount());
        for (std::size_t faceIndex = 0; faceIndex < source.FaceCount(); ++faceIndex)
        {
            const PolyhedronFace3d& sourceFace = source.FaceAtRef(faceIndex);
            std::vector<Geometry::SCPoint3d> points = sourceFace.OuterLoopRef().Vertices();
            std::reverse(points.begin(), points.end());
            if (!points.empty())
            {
                std::rotate(points.begin(), points.begin() + static_cast<std::ptrdiff_t>(faceIndex % points.size()),
                            points.end());
            }
            const Geometry::SCPlane reversedPlane =
                Geometry::SCPlane::FromPointAndNormal(sourceFace.SupportPlane().origin,
                                                      -sourceFace.SupportPlane().normal);
            faces.emplace_back(reversedPlane, PolyhedronLoop3d(std::move(points)));
        }
        return PolyhedronBody(std::move(faces));
    };

    const PolyhedronBody outer = reverseAndRotate(BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 3.0, 3.0, 3.0));
    const PolyhedronBody throughTool = reverseAndRotate(BuildAxisAlignedBoxBody(1.0, 1.0, -1.0, 2.0, 2.0, 4.0));
    ASSERT_TRUE(outer.IsValid());
    ASSERT_TRUE(throughTool.IsValid());

    const auto result = DifferenceBodies(outer, throughTool);
    ASSERT_EQ(result.issue, BodyBooleanIssue3d::None) << result.message;
    ASSERT_TRUE(result.body.IsValid());
    ASSERT_EQ(result.body.ShellCount(), 1U);
    EXPECT_NEAR(Geometry::Volume(result.body), 24.0, 1e-8);
    const auto faces = result.body.ShellAt(0).Faces();
    EXPECT_TRUE(std::any_of(faces.begin(), faces.end(),
                            [](const Geometry::SCBrepFace& face) { return face.HoleCount() > 0U; }));
}

TEST(BodyBoolean3dCapabilityTest, NonconvexCavityBoundaryContactHasEmptyIntersection)
{
    const PolyhedronBody leftArm = BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 3.0, 1.0);
    const PolyhedronBody base = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 3.0, 1.0, 1.0);
    const PolyhedronBody rightArm = BuildAxisAlignedBoxBody(2.0, 0.9, 0.0, 3.0, 3.0, 1.0);
    const auto rightArmBrep = ConvertToBrepBody(rightArm);
    ASSERT_TRUE(rightArmBrep.success);
    const auto withBase = UnionBodies(leftArm, base);
    ASSERT_EQ(withBase.issue, BodyBooleanIssue3d::None) << withBase.message;
    const auto uShape = UnionBodies(withBase.body, rightArmBrep.body);
    ASSERT_EQ(uShape.issue, BodyBooleanIssue3d::None) << uShape.message;
    ASSERT_TRUE(uShape.body.IsValid());
    const PolyhedronBody cavityTool = BuildAxisAlignedBoxBody(1.0, 1.0, 0.0, 2.0, 2.0, 1.0);
    const auto cavityToolBrep = ConvertToBrepBody(cavityTool);
    ASSERT_TRUE(cavityToolBrep.success);

    const auto intersection = IntersectBodies(uShape.body, cavityToolBrep.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    EXPECT_TRUE(intersection.producedEmptyResult);
    EXPECT_EQ(intersection.body.FaceCount(), 0U);
    EXPECT_TRUE(intersection.bodies.empty());

    const auto difference = DifferenceBodies(uShape.body, cavityToolBrep.body);
    ASSERT_EQ(difference.issue, BodyBooleanIssue3d::None) << difference.message;
    ASSERT_TRUE(difference.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(difference.body), Geometry::Volume(uShape.body), 1e-8);
}

TEST(BodyBoolean3dCapabilityTest, NonconvexBodiesTouchingAtBoundsHaveEmptyIntersection)
{
    const PolyhedronBody leftArm = BuildAxisAlignedBoxBody(0.0, 1.0, 0.0, 1.0, 3.0, 1.0);
    const PolyhedronBody base = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 3.0, 1.0, 1.0);
    const PolyhedronBody rightArm = BuildAxisAlignedBoxBody(2.0, 0.9, 0.0, 3.0, 3.0, 1.0);
    const auto rightArmBrep = ConvertToBrepBody(rightArm);
    ASSERT_TRUE(rightArmBrep.success);
    const auto leftAndBase = UnionBodies(leftArm, base);
    ASSERT_EQ(leftAndBase.issue, BodyBooleanIssue3d::None) << leftAndBase.message;
    const auto uShape = UnionBodies(leftAndBase.body, rightArmBrep.body);
    ASSERT_EQ(uShape.issue, BodyBooleanIssue3d::None) << uShape.message;

    const PolyhedronBody upperBase = BuildAxisAlignedBoxBody(0.0, 3.0, 0.0, 3.0, 4.0, 1.0);
    const PolyhedronBody upperArm = BuildAxisAlignedBoxBody(0.0, 4.0, 0.0, 1.0, 5.0, 1.0);
    const auto upperShape = UnionBodies(upperBase, upperArm);
    ASSERT_EQ(upperShape.issue, BodyBooleanIssue3d::None) << upperShape.message;
    ASSERT_TRUE(upperShape.body.IsValid());

    const auto intersection = IntersectBodies(uShape.body, upperShape.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    EXPECT_TRUE(intersection.producedEmptyResult);
    EXPECT_TRUE(intersection.body.IsEmpty());
    EXPECT_TRUE(intersection.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, GeneralPlanarCsgSupportsSequentialNonconvexCutsAfterThroughHole)
{
    const PolyhedronBody base = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 3.0, 3.0, 3.0);
    const PolyhedronBody attached = BuildAxisAlignedBoxBody(3.0, 0.0, 0.0, 4.0, 1.0, 1.0);

    const auto united = UnionBodies(base, attached);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(united.body), 28.0, 1e-8);

    const PolyhedronBody throughTool = BuildAxisAlignedBoxBody(1.0, 1.0, -1.0, 2.0, 2.0, 4.0);
    const auto throughToolBrep = ConvertToBrepBody(throughTool);
    ASSERT_TRUE(throughToolBrep.success);
    const auto cutHole = DifferenceBodies(united.body, throughToolBrep.body);
    ASSERT_EQ(cutHole.issue, BodyBooleanIssue3d::None) << cutHole.message;
    ASSERT_TRUE(cutHole.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(cutHole.body), 25.0, 1e-8);
    const PolyhedronBody extensionTrim = BuildAxisAlignedBoxBody(3.5, 0.0, 0.0, 4.5, 1.0, 1.0);
    const auto extensionTrimBrep = ConvertToBrepBody(extensionTrim);
    ASSERT_TRUE(extensionTrimBrep.success);
    const auto trimmed = DifferenceBodies(cutHole.body, extensionTrimBrep.body);
    ASSERT_EQ(trimmed.issue, BodyBooleanIssue3d::None) << trimmed.message;
    ASSERT_TRUE(trimmed.body.IsValid());
    ASSERT_EQ(trimmed.body.ShellCount(), 1U);
    EXPECT_NEAR(Geometry::Volume(trimmed.body), 24.5, 1e-8);
    EXPECT_FALSE(trimmed.producedEmptyResult);
    EXPECT_TRUE(trimmed.bodies.empty());
}

TEST(BodyBoolean3dCapabilityTest, GeneralPlanarCsgPreservesMultipleThroughHoleLoops)
{
    const PolyhedronBody outer = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 5.0, 5.0, 5.0);
    const PolyhedronBody firstTool = BuildAxisAlignedBoxBody(1.0, 1.0, -1.0, 2.0, 2.0, 6.0);
    const PolyhedronBody secondTool = BuildAxisAlignedBoxBody(3.0, 3.0, -1.0, 4.0, 4.0, 6.0);
    const auto firstCut = DifferenceBodies(outer, firstTool);
    ASSERT_EQ(firstCut.issue, BodyBooleanIssue3d::None) << firstCut.message;
    ASSERT_TRUE(firstCut.body.IsValid());

    const auto secondToolBrep = ConvertToBrepBody(secondTool);
    ASSERT_TRUE(secondToolBrep.success);
    const auto secondCut = DifferenceBodies(firstCut.body, secondToolBrep.body);
    ASSERT_EQ(secondCut.issue, BodyBooleanIssue3d::None) << secondCut.message;
    ASSERT_TRUE(secondCut.body.IsValid());
    ASSERT_EQ(secondCut.body.ShellCount(), 1U);
    EXPECT_NEAR(Geometry::Volume(secondCut.body), 115.0, 1e-8);

    std::size_t totalHoleLoops = 0U;
    const auto resultFaces = secondCut.body.ShellAt(0).Faces();
    for (const Geometry::SCBrepFace& face : resultFaces)
    {
        totalHoleLoops += face.HoleCount();
    }
    EXPECT_GE(totalHoleLoops, 2U);
}

TEST(BodyBoolean3dCapabilityTest, GeneralPlanarCsgTriangulatesFacesWithThroughHoles)
{
    const PolyhedronBody outer = BuildAxisAlignedBoxBody(0.0, 0.0, 0.0, 3.0, 3.0, 3.0);
    const PolyhedronBody throughTool = BuildAxisAlignedBoxBody(1.0, 1.0, -1.0, 2.0, 2.0, 4.0);
    const auto holed = DifferenceBodies(outer, throughTool);
    ASSERT_EQ(holed.issue, BodyBooleanIssue3d::None) << holed.message;
    ASSERT_TRUE(holed.body.IsValid());
    ASSERT_EQ(holed.body.ShellCount(), 1U);
    EXPECT_NEAR(Geometry::Volume(holed.body), 24.0, 1e-8);
    const auto holedFaces = holed.body.ShellAt(0).Faces();
    EXPECT_TRUE(std::any_of(holedFaces.begin(), holedFaces.end(),
                            [](const Geometry::SCBrepFace& face) { return face.HoleCount() > 0U; }));

    const auto centerSlab = ConvertToBrepBody(BuildAxisAlignedBoxBody(0.5, 0.5, 0.0, 2.5, 2.5, 3.0));
    ASSERT_TRUE(centerSlab.success);
    const auto intersection = IntersectBodies(holed.body, centerSlab.body);
    ASSERT_EQ(intersection.issue, BodyBooleanIssue3d::None) << intersection.message;
    ASSERT_TRUE(intersection.body.IsValid());
    ASSERT_EQ(intersection.body.ShellCount(), 1U);
    EXPECT_NEAR(Geometry::Volume(intersection.body), 9.0, 1e-8);

    const auto united = UnionBodies(holed.body, centerSlab.body);
    ASSERT_EQ(united.issue, BodyBooleanIssue3d::None) << united.message;
    ASSERT_TRUE(united.body.IsValid());
    EXPECT_NEAR(Geometry::Volume(united.body), 27.0, 1e-8);
}
