#include <cmath>
#include <memory>
#include <numbers>
#include <vector>

#include <gtest/gtest.h>

#include "Core/PolylineTopology2d.h"
#include "Geometry2d/SCArcSegment2d.h"

namespace Geometry
{
namespace
{
SCPolyline2d Rectangle(double x0, double y0, double x1, double y1)
{
    return SCPolyline2d({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, SCPolylineClosure::Closed);
}
}

TEST(FindSharedEdgesTest, FindsReversedSharedEdge)
{
    const auto a = Rectangle(0, 0, 10, 10);
    const auto b = SCPolyline2d({{0, 0}, {0, 10}, {-10, 10}, {-10, 0}}, SCPolylineClosure::Closed);
    const auto result = FindSharedEdges(a, b);
    ASSERT_TRUE(result.valid);
    ASSERT_EQ(result.spans.size(), 1U);
    EXPECT_EQ(result.spans[0].aEdgeIndex, 3U);
    EXPECT_EQ(result.spans[0].bEdgeIndex, 0U);
    EXPECT_FALSE(result.spans[0].aDirectionAligned);
    EXPECT_TRUE(result.spans[0].bDirectionAligned);
}

TEST(FindSharedEdgesTest, RejectsTwoVertexClosedPolyline)
{
    const auto degenerate = SCPolyline2d({{0, 0}, {10, 0}}, SCPolylineClosure::Closed);
    const auto result = FindSharedEdges(degenerate, Rectangle(0, 0, 10, 10));
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(result.spans.empty());
    EXPECT_EQ(result.epsUsed, 0.0);
}

TEST(FindSharedEdgesTest, RejectsOpenPolyline)
{
    const auto result = FindSharedEdges(SCPolyline2d({{0, 0}, {1, 0}, {1, 1}}), Rectangle(0, 0, 1, 1));
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(result.spans.empty());
    EXPECT_EQ(result.epsUsed, 0.0);
}

TEST(FindSharedEdgesTest, RejectsNonFiniteIntersectionIntermediates)
{
    constexpr double extent = 1.5e154;
    const auto result = FindSharedEdges(Rectangle(0.0, 0.0, extent, extent),
                                        Rectangle(0.0, 0.0, extent, extent));
    EXPECT_FALSE(result.valid);
    EXPECT_TRUE(result.spans.empty());
    EXPECT_EQ(result.epsUsed, 0.0);
}

TEST(FindSharedEdgesTest, SortsSpansByParameterAlongReversedEdge)
{
    const SCPolyline2d a({{10.0, 10.0}, {0.0, 0.0}, {10.0, 0.0}}, SCPolylineClosure::Closed);
    const SCPolyline2d b({{7.0, 7.0}, {4.0, 4.0}, {1.0, 1.0}, {1.0, 5.0}, {7.0, 5.0}},
                         SCPolylineClosure::Closed);
    const auto result = FindSharedEdges(a, b);
    ASSERT_TRUE(result.valid);
    ASSERT_EQ(result.spans.size(), 2U);
    EXPECT_EQ(result.spans[0].bEdgeIndex, 0U);
    EXPECT_EQ(result.spans[1].bEdgeIndex, 1U);
}

TEST(HitTestNearestSegmentTest, ClampsArcProjectionToEndpoint)
{
    std::vector<std::shared_ptr<ISCSegment2d>> segments;
    segments.push_back(std::make_shared<SCArcSegment2d>(SCArcSegment2d::FromCenterRadiusStartSweep(
        {0.0, 0.0}, 10.0, 0.0, std::numbers::pi_v<double> / 2.0)));
    const SCPolyline2d polyline(std::move(segments), SCPolylineClosure::Open);
    const auto result = HitTestNearestSegment({20.0, 0.0}, polyline);
    ASSERT_TRUE(result.hit);
    EXPECT_EQ(result.segmentIndex, 0U);
    EXPECT_NEAR(result.nearestPoint.x, 10.0, 1e-12);
    EXPECT_NEAR(result.nearestPoint.y, 0.0, 1e-12);
}

TEST(HitTestNearestSegmentTest, ChoosesSmallerIndexAtVertex)
{
    const auto result = HitTestNearestSegment({0, 0}, Rectangle(0, 0, 10, 10));
    ASSERT_TRUE(result.hit);
    EXPECT_EQ(result.segmentIndex, 0U);
    EXPECT_DOUBLE_EQ(result.distance, 0.0);
}

TEST(HitTestNearestSegmentTest, HandlesLargeFiniteProjectionParameter)
{
    const SCPolyline2d polyline({{-1.0e308, 0.0}, {0.0, 0.0}});
    const auto result = HitTestNearestSegment({1.0e308, 0.0}, polyline);
    ASSERT_TRUE(result.hit);
    EXPECT_EQ(result.segmentIndex, 0U);
    EXPECT_DOUBLE_EQ(result.nearestPoint.x, 0.0);
    EXPECT_DOUBLE_EQ(result.distance, 1.0e308);
}

TEST(InsertVertexOnEdgeTest, InsertsIntoClosedPolyline)
{
    const auto result = InsertVertexOnEdge(Rectangle(0, 0, 10, 10), 0, {5, 0});
    ASSERT_TRUE(result.IsValid());
    EXPECT_EQ(result.VertexCount(), 5U);
    EXPECT_EQ(result.SegmentCount(), 5U);
}
}
