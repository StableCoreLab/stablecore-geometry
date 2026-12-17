#include <algorithm>
#include <limits>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "Geometry.h"
#include "Core/Detail/PairedPolygonMeshTestAccess.h"

using namespace Geometry;

namespace
{
    SCPairedPolygonMeshInput3d TrianglePrismInput()
    {
        SCPairedPolygonMeshInput3d input;
        input.bottomBoundary = {{0.0, 0.0}, {2.0, 0.0}, {0.0, 2.0}};
        input.topBoundary = input.bottomBoundary;
        input.bottomElevations = {0.0, 0.0, 0.0};
        input.topElevations = {1.0, 1.0, 1.0};
        return input;
    }
}

TEST(PairedPolygonMesh3dTest, BuildsDeterministicClosedTrianglePrism)
{
    const auto input = TrianglePrismInput();
    const auto first = BuildPairedPolygonTriangleMeshWithStatus(input);
    const auto second = BuildPairedPolygonTriangleMeshWithStatus(input);

    ASSERT_EQ(first.state, SCPairedPolygonMeshState::HasResult);
    ASSERT_TRUE(first.payloadValid);
    EXPECT_EQ(first.failure, SCPairedPolygonMeshFailure::None);
    EXPECT_EQ(first.mesh.VertexCount(), 6u);
    EXPECT_EQ(first.mesh.TriangleCount(), 8u);
    EXPECT_TRUE(IsClosedTriangleMesh(first.mesh));
    EXPECT_TRUE(IsManifoldTriangleMesh(first.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(first.mesh));
    EXPECT_EQ(first.mesh.Vertices(), second.mesh.Vertices());
    EXPECT_EQ(first.mesh.Triangles(), second.mesh.Triangles());
}

TEST(PairedPolygonMesh3dTest, RejectsMismatchedPairedBoundaryCounts)
{
    auto input = TrianglePrismInput();
    input.topBoundary.pop_back();
    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);

    EXPECT_EQ(result.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPairedPolygonMeshFailure::MismatchedVertexCount);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PairedPolygonMesh3dTest, ZeroAndExhaustedBudgetReturnNoPayload)
{
    const auto zeroBudget = BuildPairedPolygonTriangleMeshWithStatus(TrianglePrismInput(), {}, 0);
    EXPECT_EQ(zeroBudget.state, SCPairedPolygonMeshState::Unknown);
    EXPECT_EQ(zeroBudget.failure, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
    EXPECT_FALSE(zeroBudget.payloadValid);
    EXPECT_TRUE(zeroBudget.mesh.IsEmpty());

    const auto exhausted = BuildPairedPolygonTriangleMeshWithStatus(TrianglePrismInput(), {}, 1);
    EXPECT_EQ(exhausted.state, SCPairedPolygonMeshState::Unknown);
    EXPECT_EQ(exhausted.failure, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
    EXPECT_FALSE(exhausted.payloadValid);
    EXPECT_TRUE(exhausted.mesh.IsEmpty());
}

TEST(PairedPolygonMesh3dTest, NonFiniteInputIsRejected)
{
    auto input = TrianglePrismInput();
    input.topElevations[1] = std::numeric_limits<double>::infinity();
    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);

    EXPECT_EQ(result.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPairedPolygonMeshFailure::NonFiniteInput);
    EXPECT_TRUE(result.mesh.IsEmpty());
}
TEST(PairedPolygonMesh3dTest, CanonicalizesCommonRotationAndClockwiseInput)
{
    const auto canonicalInput = TrianglePrismInput();
    const auto canonical = BuildPairedPolygonTriangleMeshWithStatus(canonicalInput);
    ASSERT_EQ(canonical.state, SCPairedPolygonMeshState::HasResult);

    auto rotatedInput = canonicalInput;
    std::rotate(rotatedInput.topBoundary.begin(), rotatedInput.topBoundary.begin() + 1,
                rotatedInput.topBoundary.end());
    std::rotate(rotatedInput.bottomBoundary.begin(), rotatedInput.bottomBoundary.begin() + 1,
                rotatedInput.bottomBoundary.end());
    std::rotate(rotatedInput.topElevations.begin(), rotatedInput.topElevations.begin() + 1,
                rotatedInput.topElevations.end());
    std::rotate(rotatedInput.bottomElevations.begin(), rotatedInput.bottomElevations.begin() + 1,
                rotatedInput.bottomElevations.end());
    const auto rotated = BuildPairedPolygonTriangleMeshWithStatus(rotatedInput);
    ASSERT_EQ(rotated.state, SCPairedPolygonMeshState::HasResult);
    EXPECT_EQ(canonical.mesh.Vertices(), rotated.mesh.Vertices());
    EXPECT_EQ(canonical.mesh.Triangles(), rotated.mesh.Triangles());

    auto clockwiseInput = canonicalInput;
    std::reverse(clockwiseInput.topBoundary.begin(), clockwiseInput.topBoundary.end());
    std::reverse(clockwiseInput.bottomBoundary.begin(), clockwiseInput.bottomBoundary.end());
    std::reverse(clockwiseInput.topElevations.begin(), clockwiseInput.topElevations.end());
    std::reverse(clockwiseInput.bottomElevations.begin(), clockwiseInput.bottomElevations.end());
    const auto clockwise = BuildPairedPolygonTriangleMeshWithStatus(clockwiseInput);
    ASSERT_EQ(clockwise.state, SCPairedPolygonMeshState::HasResult);
    EXPECT_EQ(canonical.mesh.Vertices(), clockwise.mesh.Vertices());
    EXPECT_EQ(canonical.mesh.Triangles(), clockwise.mesh.Triangles());
}

TEST(PairedPolygonMesh3dTest, BuildsTranslatedPairedProfiles)
{
    auto input = TrianglePrismInput();
    input.topBoundary = {{0.25, 0.25}, {2.25, 0.25}, {0.25, 2.25}};
    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);

    ASSERT_EQ(result.state, SCPairedPolygonMeshState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    EXPECT_EQ(result.mesh.VertexCount(), 6u);
    EXPECT_EQ(result.mesh.TriangleCount(), 8u);
    EXPECT_TRUE(IsClosedTriangleMesh(result.mesh));
}

TEST(PairedPolygonMesh3dTest, RejectsOppositeBoundaryWinding)
{
    auto input = TrianglePrismInput();
    std::reverse(input.bottomBoundary.begin(), input.bottomBoundary.end());
    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);

    EXPECT_EQ(result.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPairedPolygonMeshFailure::OppositeWinding);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PairedPolygonMesh3dTest, RejectsIntersectingBoundary)
{
    auto input = TrianglePrismInput();
    input.topBoundary = {{0.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}, {2.0, 0.0}};
    input.bottomBoundary = input.topBoundary;
    input.topElevations.resize(4, 1.0);
    input.bottomElevations.resize(4, 0.0);
    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);

    EXPECT_EQ(result.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPairedPolygonMeshFailure::SelfIntersectingBoundary);
    EXPECT_TRUE(result.mesh.IsEmpty());
}
TEST(PairedPolygonMesh3dTest, RejectsElevationLengthMismatchAndInvalidTolerance)
{
    auto input = TrianglePrismInput();
    input.bottomElevations.pop_back();
    const auto elevationResult = BuildPairedPolygonTriangleMeshWithStatus(input);
    EXPECT_EQ(elevationResult.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(elevationResult.failure, SCPairedPolygonMeshFailure::InvalidElevationCount);
    EXPECT_TRUE(elevationResult.mesh.IsEmpty());

    auto tolerance = SCGeometryTolerance3d{};
    tolerance.distanceEpsilon = -1.0;
    const auto toleranceResult = BuildPairedPolygonTriangleMeshWithStatus(TrianglePrismInput(), tolerance);
    EXPECT_EQ(toleranceResult.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(toleranceResult.failure, SCPairedPolygonMeshFailure::InvalidTolerance);
    EXPECT_TRUE(toleranceResult.mesh.IsEmpty());
}

TEST(PairedPolygonMesh3dTest, RejectsAdjacentRepeatedBoundaryVertex)
{
    auto input = TrianglePrismInput();
    input.topBoundary[1] = input.topBoundary[0];
    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);

    EXPECT_EQ(result.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPairedPolygonMeshFailure::DegenerateBoundary);
    EXPECT_TRUE(result.mesh.IsEmpty());
}
TEST(PairedPolygonMesh3dTest, BuildsSlopedCapsWithPairedVertexElevations)
{
    SCPairedPolygonMeshInput3d input;
    input.bottomBoundary = {{0.0, 0.0}, {3.0, 0.0}, {3.0, 3.0}, {0.0, 3.0}};
    input.topBoundary = input.bottomBoundary;
    input.bottomElevations = {0.0, 0.25, 0.5, 0.75};
    input.topElevations = {2.0, 3.0, 2.5, 3.5};

    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);
    ASSERT_EQ(result.state, SCPairedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(result.failure);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.mesh.VertexCount(), 8u);
    EXPECT_EQ(result.mesh.TriangleCount(), 12u);
    EXPECT_DOUBLE_EQ(result.mesh.Vertices()[0].z, input.bottomElevations[0]);
    EXPECT_DOUBLE_EQ(result.mesh.Vertices()[3].z, input.bottomElevations[3]);
    EXPECT_DOUBLE_EQ(result.mesh.Vertices()[4].z, input.topElevations[0]);
    EXPECT_DOUBLE_EQ(result.mesh.Vertices()[7].z, input.topElevations[3]);
    EXPECT_TRUE(IsClosedTriangleMesh(result.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(result.mesh));
}

TEST(PairedPolygonMesh3dTest, RejectsTwistedPairedTriangleProfilesThatSelfIntersect)
{
    auto input = TrianglePrismInput();
    input.topBoundary = {{2.0, 0.0}, {0.0, 2.0}, {0.0, 0.0}};
    const auto result = BuildPairedPolygonTriangleMeshWithStatus(input);

    EXPECT_EQ(result.state, SCPairedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPairedPolygonMeshFailure::SelfIntersectingSolid);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PairedPolygonMesh3dTest, BuildsConvexAndConcavePrisms)
{
    const auto makePrism = [](std::vector<SCPoint2d> boundary) {
        SCPairedPolygonMeshInput3d input;
        input.topBoundary = boundary;
        input.bottomBoundary = std::move(boundary);
        input.topElevations.assign(input.topBoundary.size(), 1.0);
        input.bottomElevations.assign(input.bottomBoundary.size(), 0.0);
        return input;
    };
    const auto square = BuildPairedPolygonTriangleMeshWithStatus(
        makePrism({{0.0, 0.0}, {3.0, 0.0}, {3.0, 3.0}, {0.0, 3.0}}));
    ASSERT_EQ(square.state, SCPairedPolygonMeshState::HasResult);
    EXPECT_EQ(square.mesh.TriangleCount(), 12u);

    const auto concave = BuildPairedPolygonTriangleMeshWithStatus(
        makePrism({{0.0, 0.0}, {3.0, 0.0}, {3.0, 3.0}, {2.0, 1.0}, {0.0, 3.0}}));
    ASSERT_EQ(concave.state, SCPairedPolygonMeshState::HasResult) << "failure=" << static_cast<int>(concave.failure);
    EXPECT_EQ(concave.mesh.TriangleCount(), 16u);
}

TEST(PairedPolygonMesh3dTest, ClassifiesNonCoplanarCrossingWithTiedIntersectionAxis)
{
    const std::vector<SCPoint3d> vertices{
        {-1.0, -1.0, 0.0}, {3.0, -1.0, 0.0}, {-1.0, 3.0, 0.0},
        {0.0, 0.0, -1.0}, {0.0, 0.0, 1.0}, {2.0, 2.0, 0.0}};
    const auto relation = Detail::ClassifyPairedMeshTrianglePairForTest(
        vertices, {0, 1, 2}, {3, 4, 5});

    EXPECT_EQ(relation, Detail::PairedMeshTrianglePairTestState::UnexpectedContact);
}

TEST(PairedPolygonMesh3dTest, ClassifiesOverlappingBoundsOnParallelPlanesAsSeparated)
{
    const std::vector<SCPoint3d> vertices{
        {0.0, 0.0, 0.0}, {10.0, 0.0, 10.0}, {0.0, 10.0, 10.0},
        {-0.1, -0.1, 0.1}, {9.9, -0.1, 10.1}, {-0.1, 9.9, 10.1}};
    const auto relation = Detail::ClassifyPairedMeshTrianglePairForTest(
        vertices, {0, 1, 2}, {3, 4, 5});

    EXPECT_EQ(relation, Detail::PairedMeshTrianglePairTestState::SeparatedOrExpectedContact);
}

TEST(PairedPolygonMesh3dTest, ClassifiesCoplanarSeparationContactAndOverlap)
{
    const auto classify = [](std::vector<SCPoint3d> vertices,
                             TriangleMesh::TriangleIndices first,
                             TriangleMesh::TriangleIndices second) {
        return Detail::ClassifyPairedMeshTrianglePairForTest(vertices, first, second);
    };
    using State = Detail::PairedMeshTrianglePairTestState;

    const std::vector<SCPoint3d> separated{
        {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 2.0, 0.0},
        {2.0, 2.0, 0.0}, {1.0, 2.0, 0.0}, {2.0, 1.0, 0.0}};
    EXPECT_EQ(classify(separated, {0, 1, 2}, {3, 4, 5}),
              State::SeparatedOrExpectedContact);

    const std::vector<SCPoint3d> sharedEdge{
        {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 2.0, 0.0}, {2.0, -2.0, 0.0}};
    EXPECT_EQ(classify(sharedEdge, {0, 1, 2}, {1, 0, 3}),
              State::SeparatedOrExpectedContact);

    const std::vector<SCPoint3d> sharedVertex{
        {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 2.0, 0.0},
        {-1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}};
    EXPECT_EQ(classify(sharedVertex, {0, 1, 2}, {0, 3, 4}),
              State::SeparatedOrExpectedContact);

    const std::vector<SCPoint3d> overlap{
        {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 2.0, 0.0},
        {0.5, 0.5, 0.0}, {2.0, 0.5, 0.0}, {0.5, 2.0, 0.0}};
    EXPECT_EQ(classify(overlap, {0, 1, 2}, {3, 4, 5}), State::UnexpectedContact);
}

TEST(PairedPolygonMesh3dTest, RejectsCoincidentCoordinatesWithDistinctVertexIndices)
{
    const std::vector<SCPoint3d> vertices{
        {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 2.0, 0.0},
        {0.0, 0.0, 0.0}, {-2.0, 0.0, 0.0}, {0.0, -2.0, 0.0}};
    const auto relation = Detail::ClassifyPairedMeshTrianglePairForTest(
        vertices, {0, 1, 2}, {3, 4, 5});

    EXPECT_EQ(relation, Detail::PairedMeshTrianglePairTestState::UnexpectedContact);
}
