#include <algorithm>
#include <limits>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "Geometry.h"
#include "Core/Detail/PartitionedPolygonMeshTestAccess.h"

using namespace Geometry;

namespace
{
    SCPartitionedPolygonMeshInput3d SquareInput()
    {
        SCPartitionedPolygonMeshInput3d input;
        input.planarVertices = {{0, 0}, {2, 0}, {2, 2}, {0, 2}};
        input.faces = {{{0, 1, 2, 3}, {10, 10, 10, 10}, {0, 0, 0, 0}}};
        return input;
    }

    SCPartitionedPolygonMeshInput3d SplitSquareInput(double leftBottom, double leftTop,
                                                     double rightBottom, double rightTop)
    {
        SCPartitionedPolygonMeshInput3d input;
        input.planarVertices = {{0, 0}, {1, 0}, {2, 0}, {0, 1}, {1, 1}, {2, 1}};
        input.faces = {
            {{0, 1, 4, 3}, {leftTop, leftTop, leftTop, leftTop},
             {leftBottom, leftBottom, leftBottom, leftBottom}},
            {{1, 2, 5, 4}, {rightTop, rightTop, rightTop, rightTop},
             {rightBottom, rightBottom, rightBottom, rightBottom}}
        };
        return input;
    }

    bool HasTriangleEdgeAt(const TriangleMesh& mesh, const SCPoint3d& a, const SCPoint3d& b)
    {
        std::vector<std::size_t> aIndices, bIndices;
        for (std::size_t i = 0; i < mesh.VertexCount(); ++i)
        {
            const auto& p = mesh.Vertices()[i];
            if (p.x == a.x && p.y == a.y && p.z == a.z) aIndices.push_back(i);
            if (p.x == b.x && p.y == b.y && p.z == b.z) bIndices.push_back(i);
        }
        for (const auto& triangle : mesh.Triangles())
            for (std::size_t i = 0; i < 3; ++i)
            {
                const auto u = triangle[i], v = triangle[(i + 1) % 3];
                if ((std::find(aIndices.begin(), aIndices.end(), u) != aIndices.end() &&
                     std::find(bIndices.begin(), bIndices.end(), v) != bIndices.end()) ||
                    (std::find(aIndices.begin(), aIndices.end(), v) != aIndices.end() &&
                     std::find(bIndices.begin(), bIndices.end(), u) != bIndices.end()))
                    return true;
            }
        return false;
    }

    SCPartitionedPolygonMeshInput3d ThreeColumnInput()
    {
        SCPartitionedPolygonMeshInput3d input;
        input.planarVertices = {{0, 0}, {1, 0}, {2, 0}, {3, 0},
                                {0, 2}, {1, 2}, {2, 2}, {3, 2}};
        for (std::size_t column = 0; column < 3; ++column)
        {
            const std::size_t a = column, b = column + 1;
            const std::size_t d = column + 4, c = column + 5;
            input.faces.push_back({{a, b, c, d},
                {10.0 + static_cast<double>(column), 11.0 + static_cast<double>(column),
                 15.0 + static_cast<double>(column), 14.0 + static_cast<double>(column)},
                {0, 1, 5, 4}});
        }
        return input;
    }
}

TEST(PartitionedPolygonMesh3dTest, BuildsSingleFaceAsClosedDeterministicMesh)
{
    const auto input = SquareInput();
    const auto first = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    const auto second = BuildPartitionedPolygonTriangleMeshWithStatus(input);

    ASSERT_EQ(first.state, SCPartitionedPolygonMeshState::HasResult);
    ASSERT_TRUE(first.payloadValid);
    EXPECT_EQ(first.failure, SCPartitionedPolygonMeshFailure::None);
    EXPECT_EQ(first.mesh.VertexCount(), 8u);
    EXPECT_EQ(first.mesh.TriangleCount(), 12u);
    EXPECT_TRUE(IsClosedTriangleMesh(first.mesh));
    EXPECT_TRUE(IsManifoldTriangleMesh(first.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(first.mesh));
    EXPECT_EQ(first.mesh.Vertices(), second.mesh.Vertices());
    EXPECT_EQ(first.mesh.Triangles(), second.mesh.Triangles());
}

TEST(PartitionedPolygonMesh3dTest, JoinsContinuousPartitionWithoutInternalWall)
{
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(SplitSquareInput(0, 10, 0, 10));
    ASSERT_EQ(result.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(result.failure);
    EXPECT_TRUE(IsClosedTriangleMesh(result.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(result.mesh));
    EXPECT_EQ(result.mesh.VertexCount(), 12u);
}

TEST(PartitionedPolygonMesh3dTest, BuildsSteppedSharedInterfaceBySymmetricDifference)
{
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(SplitSquareInput(0, 10, 5, 15));
    ASSERT_EQ(result.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(result.failure);
    EXPECT_TRUE(IsClosedTriangleMesh(result.mesh));
    EXPECT_TRUE(IsManifoldTriangleMesh(result.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(result.mesh));
    // 两个四边形盖面、外周和上下两段外露界面均应进入网格。
    EXPECT_EQ(result.mesh.TriangleCount(), 28u);
    for (const auto& triangle : result.mesh.Triangles())
    {
        const auto& a = result.mesh.Vertices()[triangle[0]];
        const auto& b = result.mesh.Vertices()[triangle[1]];
        const auto& c = result.mesh.Vertices()[triangle[2]];
        if (a.x == 1 && b.x == 1 && c.x == 1)
        {
            const double low = std::min({a.z, b.z, c.z});
            const double high = std::max({a.z, b.z, c.z});
            EXPECT_TRUE(high <= 5 || low >= 10) << "内部重叠高程区间不应生成界面三角形";
        }
    }
}

TEST(PartitionedPolygonMesh3dTest, SplitsCrossingHeightLinesBeforeTriangulation)
{
    SCPartitionedPolygonMeshInput3d input;
    input.planarVertices = {{0, 0}, {1, 0}, {2, 0}, {0, 1}, {1, 1}, {2, 1}};
    input.faces = {
        {{0, 1, 4, 3}, {10, 10, 14, 10}, {0, 0, 2, 0}},
        {{1, 2, 5, 4}, {12, 12, 12, 12}, {0, 0, 0, 0}}
    };
    // 交叉高程线会增加精确相交验证的工作量，显式提供完整验证预算。
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(input, {}, 5'000'000);
    ASSERT_EQ(result.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(result.failure);
    EXPECT_TRUE(IsClosedTriangleMesh(result.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(result.mesh));
}
TEST(PartitionedPolygonMesh3dTest, ReportsDisconnectedVerticalIntervals)
{
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(SplitSquareInput(0, 4, 6, 10));
    EXPECT_EQ(result.state, SCPartitionedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::DisconnectedSolid);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, CanonicalizesNodeFaceAndRingOrdering)
{
    const auto input = SplitSquareInput(0, 10, 5, 15);
    const auto expected = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    ASSERT_EQ(expected.state, SCPartitionedPolygonMeshState::HasResult);

    auto reordered = input;
    const std::vector<std::size_t> oldToNew{3, 0, 5, 2, 1, 4};
    std::vector<SCPoint2d> reorderedPoints(input.planarVertices.size());
    for (std::size_t old = 0; old < oldToNew.size(); ++old)
        reorderedPoints[oldToNew[old]] = input.planarVertices[old];
    reordered.planarVertices = std::move(reorderedPoints);
    for (auto& face : reordered.faces)
        for (auto& index : face.boundary) index = oldToNew[index];
    std::reverse(reordered.faces.begin(), reordered.faces.end());
    for (auto& face : reordered.faces)
    {
        std::rotate(face.boundary.begin(), face.boundary.begin() + 1, face.boundary.end());
        std::rotate(face.topElevations.begin(), face.topElevations.begin() + 1, face.topElevations.end());
        std::rotate(face.bottomElevations.begin(), face.bottomElevations.begin() + 1, face.bottomElevations.end());
        std::reverse(face.boundary.begin(), face.boundary.end());
        std::reverse(face.topElevations.begin(), face.topElevations.end());
        std::reverse(face.bottomElevations.begin(), face.bottomElevations.end());
    }
    const auto actual = BuildPartitionedPolygonTriangleMeshWithStatus(reordered);
    ASSERT_EQ(actual.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(actual.failure);
    EXPECT_EQ(expected.mesh.Vertices(), actual.mesh.Vertices());
    EXPECT_EQ(expected.mesh.Triangles(), actual.mesh.Triangles());
}

TEST(PartitionedPolygonMesh3dTest, RejectsInvalidInputsWithoutPartialMesh)
{
    auto duplicate = SquareInput();
    duplicate.planarVertices[1] = duplicate.planarVertices[0];
    const auto duplicateResult = BuildPartitionedPolygonTriangleMeshWithStatus(duplicate);
    EXPECT_EQ(duplicateResult.failure, SCPartitionedPolygonMeshFailure::DuplicatePlanarVertex);
    EXPECT_TRUE(duplicateResult.mesh.IsEmpty());

    auto invalidElevation = SquareInput();
    invalidElevation.faces[0].topElevations[0] = std::numeric_limits<double>::infinity();
    const auto elevationResult = BuildPartitionedPolygonTriangleMeshWithStatus(invalidElevation);
    EXPECT_EQ(elevationResult.failure, SCPartitionedPolygonMeshFailure::NonFiniteInput);
    EXPECT_FALSE(elevationResult.payloadValid);
    EXPECT_TRUE(elevationResult.mesh.IsEmpty());

    auto zeroThickness = SquareInput();
    zeroThickness.faces[0].topElevations[2] = zeroThickness.faces[0].bottomElevations[2];
    const auto thicknessResult = BuildPartitionedPolygonTriangleMeshWithStatus(zeroThickness);
    EXPECT_EQ(thicknessResult.failure, SCPartitionedPolygonMeshFailure::TopBottomIntersection);
    EXPECT_TRUE(thicknessResult.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, ZeroBudgetReturnsUnknownWithoutPayload)
{
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(SquareInput(), {}, 0);
    EXPECT_EQ(result.state, SCPartitionedPolygonMeshState::Unknown);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, TriangulatesConcaveFace)
{
    SCPartitionedPolygonMeshInput3d input;
    input.planarVertices = {{0, 0}, {3, 0}, {3, 1}, {1, 1}, {1, 3}, {0, 3}};
    input.faces = {{{0, 1, 2, 3, 4, 5}, {8, 8, 8, 8, 8, 8}, {0, 0, 0, 0, 0, 0}}};

    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    ASSERT_EQ(result.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(result.failure);
    EXPECT_TRUE(IsClosedTriangleMesh(result.mesh));
    EXPECT_TRUE(IsManifoldTriangleMesh(result.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(result.mesh));
}

TEST(PartitionedPolygonMesh3dTest, BuildsSeveralConnectedConstraintRegions)
{
    // 多个内部约束区需要更大的精确自相交验证预算。
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(ThreeColumnInput(), {}, 5'000'000);
    ASSERT_EQ(result.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(result.failure);
    EXPECT_TRUE(IsClosedTriangleMesh(result.mesh));
    EXPECT_TRUE(IsManifoldTriangleMesh(result.mesh));
    EXPECT_TRUE(IsConsistentlyOrientedTriangleMesh(result.mesh));
}

TEST(PartitionedPolygonMesh3dTest, PreservesTopAndBottomConstraintEdges)
{
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(SplitSquareInput(0, 10, 0, 10));
    ASSERT_EQ(result.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(result.failure);
    EXPECT_TRUE(HasTriangleEdgeAt(result.mesh, {1, 0, 10}, {1, 1, 10}));
    EXPECT_TRUE(HasTriangleEdgeAt(result.mesh, {1, 0, 0}, {1, 1, 0}));
}

TEST(PartitionedPolygonMesh3dTest, HandlesTopOnlyAndBottomOnlyHeightSteps)
{
    const auto topStep = BuildPartitionedPolygonTriangleMeshWithStatus(SplitSquareInput(0, 10, 0, 12));
    ASSERT_EQ(topStep.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(topStep.failure);
    EXPECT_TRUE(IsClosedTriangleMesh(topStep.mesh));
    EXPECT_TRUE(IsManifoldTriangleMesh(topStep.mesh));

    const auto bottomStep = BuildPartitionedPolygonTriangleMeshWithStatus(SplitSquareInput(0, 10, 2, 10));
    ASSERT_EQ(bottomStep.state, SCPartitionedPolygonMeshState::HasResult)
        << "failure=" << static_cast<int>(bottomStep.failure);
    EXPECT_TRUE(IsClosedTriangleMesh(bottomStep.mesh));
    EXPECT_TRUE(IsManifoldTriangleMesh(bottomStep.mesh));
}

TEST(PartitionedPolygonMesh3dTest, ReturnsSpecificBoundaryAndElevationFailures)
{
    auto wrongCount = SquareInput();
    wrongCount.faces[0].topElevations.pop_back();
    const auto countResult = BuildPartitionedPolygonTriangleMeshWithStatus(wrongCount);
    EXPECT_EQ(countResult.failure, SCPartitionedPolygonMeshFailure::InvalidElevationCount);
    EXPECT_FALSE(countResult.payloadValid);
    EXPECT_TRUE(countResult.mesh.IsEmpty());

    auto invalidIndex = SquareInput();
    invalidIndex.faces[0].boundary[0] = invalidIndex.planarVertices.size();
    const auto indexResult = BuildPartitionedPolygonTriangleMeshWithStatus(invalidIndex);
    EXPECT_EQ(indexResult.failure, SCPartitionedPolygonMeshFailure::InvalidIndex);
    EXPECT_TRUE(indexResult.mesh.IsEmpty());

    auto unused = SquareInput();
    unused.planarVertices.push_back({5, 5});
    const auto unusedResult = BuildPartitionedPolygonTriangleMeshWithStatus(unused);
    EXPECT_EQ(unusedResult.failure, SCPartitionedPolygonMeshFailure::UnusedPlanarVertex);
    EXPECT_TRUE(unusedResult.mesh.IsEmpty());

    auto repeatedBoundaryIndex = SquareInput();
    repeatedBoundaryIndex.faces[0].boundary[3] = repeatedBoundaryIndex.faces[0].boundary[0];
    repeatedBoundaryIndex.faces.push_back({{3, 0, 1}, {5, 5, 5}, {0, 0, 0}});
    const auto boundaryResult = BuildPartitionedPolygonTriangleMeshWithStatus(repeatedBoundaryIndex);
    EXPECT_EQ(boundaryResult.failure, SCPartitionedPolygonMeshFailure::InvalidBoundary);
    EXPECT_TRUE(boundaryResult.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, DistinguishesDegenerateAndSelfIntersectingBoundaries)
{
    SCPartitionedPolygonMeshInput3d degenerate;
    degenerate.planarVertices = {{0, 0}, {1, 0}, {2, 0}, {3, 0}};
    degenerate.faces = {{{0, 1, 2, 3}, {5, 5, 5, 5}, {0, 0, 0, 0}}};
    const auto degenerateResult = BuildPartitionedPolygonTriangleMeshWithStatus(degenerate);
    EXPECT_EQ(degenerateResult.failure, SCPartitionedPolygonMeshFailure::DegenerateBoundary);
    EXPECT_TRUE(degenerateResult.mesh.IsEmpty());

    SCPartitionedPolygonMeshInput3d selfIntersecting;
    selfIntersecting.planarVertices = {{0, 0}, {3, 3}, {0, 3}, {2, 0}, {3, 0}};
    selfIntersecting.faces = {{{0, 1, 2, 3, 4}, {5, 5, 5, 5, 5}, {0, 0, 0, 0, 0}}};
    const auto selfResult = BuildPartitionedPolygonTriangleMeshWithStatus(selfIntersecting);
    EXPECT_EQ(selfResult.failure, SCPartitionedPolygonMeshFailure::SelfIntersectingBoundary);
    EXPECT_TRUE(selfResult.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, RejectsNonManifoldAndMisOrientedSharedEdges)
{
    SCPartitionedPolygonMeshInput3d nonManifold;
    nonManifold.planarVertices = {{0, 0}, {2, 0}, {1, 1}, {1, -1}, {1, 2}};
    nonManifold.faces = {
        {{0, 1, 2}, {5, 5, 5}, {0, 0, 0}},
        {{1, 0, 3}, {5, 5, 5}, {0, 0, 0}},
        {{0, 1, 4}, {5, 5, 5}, {0, 0, 0}}
    };
    const auto nonManifoldResult = BuildPartitionedPolygonTriangleMeshWithStatus(nonManifold);
    EXPECT_EQ(nonManifoldResult.failure, SCPartitionedPolygonMeshFailure::NonManifoldPartition);
    EXPECT_TRUE(nonManifoldResult.mesh.IsEmpty());

    SCPartitionedPolygonMeshInput3d sameDirection;
    sameDirection.planarVertices = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    sameDirection.faces = {
        {{0, 1, 2}, {5, 5, 5}, {0, 0, 0}},
        {{0, 1, 3}, {5, 5, 5}, {0, 0, 0}}
    };
    const auto orientationResult = BuildPartitionedPolygonTriangleMeshWithStatus(sameDirection);
    EXPECT_EQ(orientationResult.failure, SCPartitionedPolygonMeshFailure::InvalidSharedEdgeOrientation);
    EXPECT_TRUE(orientationResult.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, RejectsTJunctionsInPartitionBoundaryGraph)
{
    SCPartitionedPolygonMeshInput3d input;
    input.planarVertices = {{0, 0}, {2, 0}, {1, 0}, {1, 2}, {0.5, -2}, {1.5, -2}};
    input.faces = {
        {{0, 1, 3}, {5, 5, 5}, {0, 0, 0}},
        {{2, 4, 5}, {5, 5, 5}, {0, 0, 0}}
    };
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::InvalidPartitionTopology);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, EnforcesFailurePriorityAndInvalidTolerance)
{
    auto invalidTolerance = SCGeometryTolerance3d{};
    invalidTolerance.distanceEpsilon = -1;
    const auto toleranceAndBudget = BuildPartitionedPolygonTriangleMeshWithStatus(SquareInput(), invalidTolerance, 0);
    EXPECT_EQ(toleranceAndBudget.failure, SCPartitionedPolygonMeshFailure::InvalidTolerance);

    auto invalidIndex = SquareInput();
    invalidIndex.faces[0].boundary[0] = invalidIndex.planarVertices.size();
    const auto budgetBeforeIndex = BuildPartitionedPolygonTriangleMeshWithStatus(invalidIndex, {}, 0);
    EXPECT_EQ(budgetBeforeIndex.failure, SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);

    auto duplicateAndUnused = SquareInput();
    duplicateAndUnused.planarVertices[1] = duplicateAndUnused.planarVertices[0];
    duplicateAndUnused.planarVertices.push_back({5, 5});
    const auto duplicatePriority = BuildPartitionedPolygonTriangleMeshWithStatus(duplicateAndUnused);
    EXPECT_EQ(duplicatePriority.failure, SCPartitionedPolygonMeshFailure::DuplicatePlanarVertex);
    EXPECT_TRUE(duplicatePriority.mesh.IsEmpty());
}


TEST(PartitionedPolygonMesh3dTest, RejectsPartitionWithAnUncoveredHole)
{
    SCPartitionedPolygonMeshInput3d input;
    input.planarVertices = {{0, 0}, {4, 0}, {4, 4}, {0, 4},
                            {1, 1}, {3, 1}, {3, 3}, {1, 3}};
    input.faces = {
        {{0, 1, 5, 4}, {5, 5, 5, 5}, {0, 0, 0, 0}},
        {{1, 2, 6, 5}, {5, 5, 5, 5}, {0, 0, 0, 0}},
        {{7, 6, 2, 3}, {5, 5, 5, 5}, {0, 0, 0, 0}},
        {{0, 4, 7, 3}, {5, 5, 5, 5}, {0, 0, 0, 0}}
    };
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::IncompleteOuterCoverage);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, AppliesDistanceToleranceAtBoundaryDegeneracy)
{
    auto tolerance = SCGeometryTolerance3d{};
    tolerance.distanceEpsilon = 2.0;
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(SquareInput(), tolerance);
    EXPECT_EQ(result.state, SCPartitionedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::DegenerateBoundary);
    EXPECT_TRUE(result.mesh.IsEmpty());
}


TEST(PartitionedPolygonMesh3dTest, ClassifiesCrossingPartitionEdgesBeforeDisconnectedFaces)
{
    SCPartitionedPolygonMeshInput3d input;
    input.planarVertices = {{0, 0}, {2, 0}, {1, 2}, {0, 1}, {1, -1}, {2, 1}};
    input.faces = {
        {{0, 1, 2}, {5, 5, 5}, {0, 0, 0}},
        {{3, 4, 5}, {5, 5, 5}, {0, 0, 0}}
    };
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::InvalidPartitionTopology);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, ClassifiesContainedOverlappingFacesBeforeDisconnectedFaces)
{
    SCPartitionedPolygonMeshInput3d input;
    input.planarVertices = {{0, 0}, {4, 0}, {4, 4}, {0, 4},
                            {1, 1}, {2, 1}, {1, 2}};
    input.faces = {
        {{0, 1, 2, 3}, {8, 8, 8, 8}, {0, 0, 0, 0}},
        {{4, 5, 6}, {6, 6, 6}, {1, 1, 1}}
    };
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::OverlappingPartitionFaces);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, ReportsCrossRoleInterfaceContactAsDegenerate)
{
    SCPartitionedPolygonMeshInput3d input;
    input.planarVertices = {{0, 0}, {1, 0}, {2, 0}, {0, 1}, {1, 1}, {2, 1}};
    input.faces = {
        {{0, 1, 4, 3}, {10, 10, 6, 10}, {0, 0, 0, 0}},
        {{1, 2, 5, 4}, {15, 15, 15, 15}, {4, 4, 4, 8}}
    };
    const auto result = BuildPartitionedPolygonTriangleMeshWithStatus(input);
    EXPECT_EQ(result.state, SCPartitionedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::DegenerateInterface);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}


TEST(PartitionedPolygonMesh3dTest, MapsZeroAndNegativeSignedVolumeFailures)
{
    const TriangleMesh zeroVolume(
        {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}},
        {{{0, 2, 1}}, {{0, 1, 3}}, {{0, 3, 2}}, {{1, 2, 3}}});
    const auto zeroResult = Detail::ValidatePartitionedMeshVolumeForTest(zeroVolume);
    EXPECT_EQ(zeroResult.state, SCPartitionedPolygonMeshState::InvalidInput);
    EXPECT_EQ(zeroResult.failure, SCPartitionedPolygonMeshFailure::DegenerateSolid);
    EXPECT_FALSE(zeroResult.payloadValid);
    EXPECT_TRUE(zeroResult.mesh.IsEmpty());

    const TriangleMesh outwardTetrahedron(
        {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
        {{{0, 2, 1}}, {{0, 1, 3}}, {{0, 3, 2}}, {{1, 2, 3}}});
    const auto validResult = Detail::ValidatePartitionedMeshForTest(outwardTetrahedron, 0.0);
    EXPECT_EQ(validResult.state, SCPartitionedPolygonMeshState::HasResult);
    EXPECT_EQ(validResult.failure, SCPartitionedPolygonMeshFailure::None);
    EXPECT_TRUE(validResult.payloadValid);
    EXPECT_EQ(validResult.mesh.Vertices(), outwardTetrahedron.Vertices());
    EXPECT_EQ(validResult.mesh.Triangles(), outwardTetrahedron.Triangles());

    const TriangleMesh inwardTetrahedron(
        {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
        {{{0, 1, 2}}, {{0, 3, 1}}, {{0, 2, 3}}, {{1, 3, 2}}});
    const auto negativeResult = Detail::ValidatePartitionedMeshForTest(inwardTetrahedron, 0.0);
    EXPECT_EQ(negativeResult.state, SCPartitionedPolygonMeshState::InvalidInput);
    EXPECT_EQ(negativeResult.failure, SCPartitionedPolygonMeshFailure::InvalidMeshTopology);
    EXPECT_FALSE(negativeResult.payloadValid);
    EXPECT_TRUE(negativeResult.mesh.IsEmpty());
}

TEST(PartitionedPolygonMesh3dTest, MapsSelfIntersectingClosedOutputToSolidFailure)
{
    const TriangleMesh overlappingBipyramid(
        {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}, {0, 0, 2}, {0, 0, 2}},
        {{{4, 0, 1}}, {{4, 1, 2}}, {{4, 2, 3}}, {{4, 3, 0}},
         {{5, 1, 0}}, {{5, 2, 1}}, {{5, 3, 2}}, {{5, 0, 3}}});
    const auto result = Detail::ValidatePartitionedMeshForTest(overlappingBipyramid, 0.0);
    EXPECT_EQ(result.state, SCPartitionedPolygonMeshState::InvalidInput);
    EXPECT_EQ(result.failure, SCPartitionedPolygonMeshFailure::SelfIntersectingSolid);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(result.mesh.IsEmpty());
}
