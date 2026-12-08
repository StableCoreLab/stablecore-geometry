#include <gtest/gtest.h>

#include <limits>

#include "Core/QueryVolume3d.h"

using namespace Geometry;

namespace
{
    std::array<SCPoint3d, 8> UnitBox()
    {
        return {{{-1, 1, -1}, {1, 1, -1}, {1, -1, -1}, {-1, -1, -1},
                 {-1, 1, 1}, {1, 1, 1}, {1, -1, 1}, {-1, -1, 1}}};
    }
}

TEST(QueryVolume3dCapabilityTest, BuildsFiniteOrthographicVolume)
{
    const auto result = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_EQ(result.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_TRUE(result.payload.IsValid());
    EXPECT_EQ(result.payload.VertexCount(), 8U);
    EXPECT_EQ(result.payload.PlaneCount(), 6U);
    EXPECT_EQ(result.evidence.reasons, SCGeometryFailureReason::None);
}

TEST(QueryVolume3dCapabilityTest, RelatesTriangleUsingConvexVolume)
{
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_TRUE(volume.payloadValid);
    const TriangleMesh mesh({{-0.25, 0.25, 0.0}, {0.25, 0.25, 0.0}, {0.0, -0.25, 0.0}}, {{0, 1, 2}});
    const auto relation = RelateTriangleMeshToConvexVolumeWithStatus(mesh, volume.payload, {});
    ASSERT_EQ(relation.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(relation.payloadValid);
    EXPECT_EQ(relation.payload.relation, SCGeometryRelation3d::Inside);
    EXPECT_TRUE(relation.payload.allTrianglesInsideOrBoundaryTouch);
}

TEST(QueryVolume3dCapabilityTest, RejectsEmptyMesh)
{
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_TRUE(volume.payloadValid);
    const auto relation = RelateTriangleMeshToConvexVolumeWithStatus({}, volume.payload, {});
    EXPECT_EQ(relation.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(relation.payloadValid);
}

TEST(QueryVolume3dCapabilityTest, RejectsInconsistentDepthTranslation)
{
    auto corners = UnitBox();
    corners[6].x += 0.1;
    const auto result = BuildFiniteOrthographicQueryVolumeWithStatus(corners, {});
    EXPECT_EQ(result.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(result.payloadValid);
}

TEST(QueryVolume3dCapabilityTest, RejectsNonOrthogonalDepthDirection)
{
    auto corners = UnitBox();
    corners[4].x += 0.25;
    corners[5].x += 0.25;
    corners[6].x += 0.25;
    corners[7].x += 0.25;
    const auto result = BuildFiniteOrthographicQueryVolumeWithStatus(corners, {});
    EXPECT_EQ(result.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(result.payloadValid);
}

TEST(QueryVolume3dCapabilityTest, ClassifiesCoplanarFaceContactAsBoundary)
{
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_TRUE(volume.payloadValid);
    const TriangleMesh faceMesh({{-0.5, 0.5, -1.0}, {0.5, 0.5, -1.0}, {0.5, -0.5, -1.0}, {-0.5, -0.5, -1.0}},
                                {{0, 1, 2}, {0, 2, 3}});
    const auto relation = RelateTriangleMeshToConvexVolumeWithStatus(faceMesh, volume.payload, {});
    ASSERT_EQ(relation.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(relation.payloadValid);
    EXPECT_EQ(relation.payload.relation, SCGeometryRelation3d::BoundaryTouch);
    EXPECT_TRUE(relation.payload.allTrianglesInsideOrBoundaryTouch);
}

TEST(QueryVolume3dCapabilityTest, ClassifiesBoundaryTouchAndCrossing)
{
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_TRUE(volume.payloadValid);
    const TriangleMesh boundaryMesh({{-1.0, 0.2, 0.0}, {-1.0, -0.2, 0.0}, {-0.5, 0.0, 0.0}}, {{0, 1, 2}});
    const auto boundary = RelateTriangleMeshToConvexVolumeWithStatus(boundaryMesh, volume.payload, {});
    ASSERT_EQ(boundary.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(boundary.payloadValid);
    EXPECT_EQ(boundary.payload.relation, SCGeometryRelation3d::BoundaryTouch);

    const TriangleMesh crossingMesh({{-1.5, 0.2, 0.0}, {-0.5, -0.2, 0.0}, {-0.5, 0.0, 0.5}}, {{0, 1, 2}});
    const auto crossing = RelateTriangleMeshToConvexVolumeWithStatus(crossingMesh, volume.payload, {});
    ASSERT_EQ(crossing.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(crossing.payloadValid);
    EXPECT_EQ(crossing.payload.relation, SCGeometryRelation3d::Intersects);
    EXPECT_FALSE(crossing.payload.allTrianglesInsideOrBoundaryTouch);
}

TEST(QueryVolume3dCapabilityTest, ClassifiesEdgeVertexAndOutsideRelations)
{
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_TRUE(volume.payloadValid);

    const TriangleMesh edgeMesh({{1.0, -0.25, -0.25}, {1.0, 0.25, -0.25}, {1.0, 0.0, 0.25}}, {{0, 1, 2}});
    const auto edge = RelateTriangleMeshToConvexVolumeWithStatus(edgeMesh, volume.payload, {});
    ASSERT_EQ(edge.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(edge.payloadValid);
    EXPECT_EQ(edge.payload.relation, SCGeometryRelation3d::BoundaryTouch);

    const TriangleMesh vertexMesh({{1.0, 1.0, 1.0}, {1.5, 1.0, 1.0}, {1.0, 1.5, 1.0}}, {{0, 1, 2}});
    const auto vertex = RelateTriangleMeshToConvexVolumeWithStatus(vertexMesh, volume.payload, {});
    ASSERT_EQ(vertex.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(vertex.payloadValid);
    EXPECT_EQ(vertex.payload.relation, SCGeometryRelation3d::BoundaryTouch);

    const TriangleMesh outsideMesh({{2.0, 0.0, 0.0}, {2.0, 0.5, 0.0}, {2.0, 0.0, 0.5}}, {{0, 1, 2}});
    const auto outside = RelateTriangleMeshToConvexVolumeWithStatus(outsideMesh, volume.payload, {});
    ASSERT_EQ(outside.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(outside.payloadValid);
    EXPECT_EQ(outside.payload.relation, SCGeometryRelation3d::Outside);
    EXPECT_FALSE(outside.payload.allTrianglesInsideOrBoundaryTouch);
}

TEST(QueryVolume3dCapabilityTest, AggregatesMixedTriangleRelations)
{
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_TRUE(volume.payloadValid);
    const TriangleMesh mesh(
        {{-0.25, 0.25, 0.0}, {0.25, 0.25, 0.0}, {0.0, -0.25, 0.0},
         {2.0, 0.0, 0.0}, {2.0, 0.5, 0.0}, {2.0, 0.0, 0.5}},
        {{0, 1, 2}, {3, 4, 5}});
    const auto relation = RelateTriangleMeshToConvexVolumeWithStatus(mesh, volume.payload, {});
    ASSERT_EQ(relation.status, SCGeometryRelationStatus::Complete);
    ASSERT_TRUE(relation.payloadValid);
    EXPECT_EQ(relation.payload.relation, SCGeometryRelation3d::Intersects);
    EXPECT_FALSE(relation.payload.allTrianglesInsideOrBoundaryTouch);
}

TEST(QueryVolume3dCapabilityTest, RejectsInvalidMeshAndVolumeInputs)
{
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), {});
    ASSERT_TRUE(volume.payloadValid);

    const TriangleMesh degenerateMesh({{0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, {1.0, 0.0, 0.0}}, {{0, 1, 2}});
    const auto degenerate = RelateTriangleMeshToConvexVolumeWithStatus(degenerateMesh, volume.payload, {});
    EXPECT_EQ(degenerate.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(degenerate.payloadValid);

    const TriangleMesh invalidIndexMesh({{0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, {0.0, 0.5, 0.0}}, {{0, 1, 3}});
    const auto invalidIndex = RelateTriangleMeshToConvexVolumeWithStatus(invalidIndexMesh, volume.payload, {});
    EXPECT_EQ(invalidIndex.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(invalidIndex.payloadValid);

    auto nonFiniteCorners = UnitBox();
    nonFiniteCorners[0].x = std::numeric_limits<double>::quiet_NaN();
    const auto nonFiniteVolume = BuildFiniteOrthographicQueryVolumeWithStatus(nonFiniteCorners, {});
    EXPECT_EQ(nonFiniteVolume.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(nonFiniteVolume.payloadValid);

    auto degenerateCorners = UnitBox();
    degenerateCorners[4] = degenerateCorners[0];
    const auto degenerateVolume = BuildFiniteOrthographicQueryVolumeWithStatus(degenerateCorners, {});
    EXPECT_EQ(degenerateVolume.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(degenerateVolume.payloadValid);
}

TEST(QueryVolume3dCapabilityTest, KeepsPlaneOrientationWithLargerDistanceTolerance)
{
    SCGeometryTolerance3d tolerance{};
    tolerance.distanceEpsilon = 1.5;
    const auto result = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), tolerance);
    EXPECT_EQ(result.status, SCGeometryRelationStatus::Complete);
    EXPECT_TRUE(result.payloadValid);
    EXPECT_TRUE(result.payload.IsValid(tolerance));
}

TEST(QueryVolume3dCapabilityTest, RejectsUnusableAngleTolerance)
{
    SCGeometryTolerance3d tolerance{};
    tolerance.angleEpsilon = 1.0;
    const auto volume = BuildFiniteOrthographicQueryVolumeWithStatus(UnitBox(), tolerance);
    EXPECT_EQ(volume.status, SCGeometryRelationStatus::InvalidInput);
    EXPECT_FALSE(volume.payloadValid);
}
