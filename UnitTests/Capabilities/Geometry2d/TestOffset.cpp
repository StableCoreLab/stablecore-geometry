#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <utility>
#include <vector>

#include "Core/Offset.h"
#include "Core/Relation.h"
#include "Core/ShapeOps.h"
#include "Support/Epsilon.h"

using Geometry::SCArcSegment2d;
using Geometry::SCLineSegment2d;
using Geometry::SCMultiPolygon2d;
using Geometry::SCPoint2d;
using Geometry::SCPointContainment2d;
using Geometry::SCPolygon2d;
using Geometry::SCPolyline2d;
using Geometry::SCPolylineClosure;

TEST(OffsetTest, SmallPerpendicularSegmentsKeepMiterJoin)
{
    constexpr double length = 1e-5;
    constexpr double distance = 1e-6;
    const SCPolyline2d path({{0.0, 0.0}, {length, 0.0}, {length, length}}, SCPolylineClosure::Open);
    ASSERT_TRUE(path.IsValid());

    const SCPolyline2d shifted = Offset(path, distance);
    ASSERT_TRUE(shifted.IsValid());
    ASSERT_EQ(shifted.PointCount(), 3U);
    EXPECT_NEAR(shifted.VertexAt(1).x, length - distance, 1e-12);
    EXPECT_NEAR(shifted.VertexAt(1).y, distance, 1e-12);
}

TEST(OffsetTest, OffsetsLineSegment)
{
    const SCLineSegment2d line(SCPoint2d{0.0, 0.0}, SCPoint2d{4.0, 0.0});
    const SCLineSegment2d shiftedLine = Offset(line, 2.0);
    EXPECT_NEAR(shiftedLine.startPoint.x, 0.0, 1e-12);
    EXPECT_NEAR(shiftedLine.startPoint.y, 2.0, 1e-12);
    EXPECT_NEAR(shiftedLine.endPoint.x, 4.0, 1e-12);
    EXPECT_NEAR(shiftedLine.endPoint.y, 2.0, 1e-12);

}

TEST(OffsetTest, OffsetsLineAndArcSegments)
{
    const SCArcSegment2d ccwArc(SCPoint2d{0.0, 0.0}, 5.0, 0.0, Geometry::kPi * 0.5);
    const SCArcSegment2d insetArc = Offset(ccwArc, 1.0);
    EXPECT_NEAR(insetArc.radius, 4.0, 1e-12);
    const SCPoint2d insetStart = insetArc.StartPoint();
    EXPECT_NEAR(insetStart.x, 4.0, 1e-12);
    EXPECT_NEAR(insetStart.y, 0.0, 1e-12);
    const SCPoint2d insetEnd = insetArc.EndPoint();
    EXPECT_NEAR(insetEnd.x, 0.0, 1e-12);
    EXPECT_NEAR(insetEnd.y, 4.0, 1e-12);

    const SCPolyline2d openPath({SCPoint2d{0.0, 0.0}, SCPoint2d{4.0, 0.0}, SCPoint2d{4.0, 3.0}}, SCPolylineClosure::Open);
    const SCPolyline2d openOffset = Offset(openPath, 1.0);
    ASSERT_TRUE(openOffset.IsValid());
    ASSERT_EQ(openOffset.PointCount(), 3);
    const SCPoint2d firstOpenOffsetPoint = openOffset.VertexAt(0);
    EXPECT_NEAR(firstOpenOffsetPoint.x, 0.0, 1e-12);
    EXPECT_NEAR(firstOpenOffsetPoint.y, 1.0, 1e-12);
    const SCPoint2d secondOpenOffsetPoint = openOffset.VertexAt(1);
    EXPECT_NEAR(secondOpenOffsetPoint.x, 3.0, 1e-12);
    EXPECT_NEAR(secondOpenOffsetPoint.y, 1.0, 1e-12);
    const SCPoint2d thirdOpenOffsetPoint = openOffset.VertexAt(2);
    EXPECT_NEAR(thirdOpenOffsetPoint.x, 3.0, 1e-12);
    EXPECT_NEAR(thirdOpenOffsetPoint.y, 3.0, 1e-12);

}

TEST(OffsetTest, OffsetsPolygonAndMultiPolygonShapes)
{
    const SCPolyline2d ccwRing({SCPoint2d{0.0, 0.0}, SCPoint2d{4.0, 0.0}, SCPoint2d{4.0, 4.0}, SCPoint2d{0.0, 4.0}},
                             SCPolylineClosure::Closed);
    const SCPolygon2d polygon(ccwRing);
    const SCPolygon2d grownPolygon = Offset(polygon, 1.0);
    ASSERT_TRUE(grownPolygon.IsValid());
    const SCPoint2d firstGrownPoint = grownPolygon.OuterRing().VertexAt(0);
    EXPECT_NEAR(firstGrownPoint.x, -1.0, 1e-12);
    EXPECT_NEAR(firstGrownPoint.y, -1.0, 1e-12);
    const SCPoint2d thirdGrownPoint = grownPolygon.OuterRing().VertexAt(2);
    EXPECT_NEAR(thirdGrownPoint.x, 5.0, 1e-12);
    EXPECT_NEAR(thirdGrownPoint.y, 5.0, 1e-12);

    const SCPolyline2d holeRing({SCPoint2d{1.0, 1.0}, SCPoint2d{1.0, 3.0}, SCPoint2d{3.0, 3.0}, SCPoint2d{3.0, 1.0}},
                              SCPolylineClosure::Closed);
    const SCPolygon2d polygonWithHole(ccwRing, {holeRing});
    const SCPolygon2d offsetWithHole = Offset(polygonWithHole, 0.25);
    ASSERT_TRUE(offsetWithHole.IsValid());
    ASSERT_GT(offsetWithHole.Area(), polygonWithHole.Area());
    const SCPoint2d firstOffsetPoint = offsetWithHole.OuterRing().VertexAt(0);
    EXPECT_NEAR(firstOffsetPoint.x, -0.25, 1e-12);
    EXPECT_NEAR(firstOffsetPoint.y, -0.25, 1e-12);
    const SCPoint2d thirdOffsetPoint = offsetWithHole.OuterRing().VertexAt(2);
    EXPECT_NEAR(thirdOffsetPoint.x, 4.25, 1e-12);
    EXPECT_NEAR(thirdOffsetPoint.y, 4.25, 1e-12);

    const SCPolygon2d concave(SCPolyline2d({SCPoint2d{0.0, 0.0},
                                        SCPoint2d{5.0, 0.0},
                                        SCPoint2d{5.0, 1.0},
                                        SCPoint2d{2.0, 1.0},
                                        SCPoint2d{2.0, 4.0},
                                        SCPoint2d{0.0, 4.0}},
                                       SCPolylineClosure::Closed));
    const SCPolygon2d concaveOffset = Offset(concave, 0.5);
    ASSERT_TRUE(concaveOffset.IsValid());
    ASSERT_GT(concaveOffset.Area(), concave.Area());

    const SCMultiPolygon2d disjoint{
        SCPolygon2d(SCPolyline2d({SCPoint2d{0.0, 0.0}, SCPoint2d{2.0, 0.0}, SCPoint2d{2.0, 2.0}, SCPoint2d{0.0, 2.0}},
                             SCPolylineClosure::Closed)),
        SCPolygon2d(SCPolyline2d({SCPoint2d{4.0, 0.0}, SCPoint2d{6.0, 0.0}, SCPoint2d{6.0, 2.0}, SCPoint2d{4.0, 2.0}},
                             SCPolylineClosure::Closed))};
    const SCMultiPolygon2d expandedDisjoint = Offset(disjoint, 0.5);
    ASSERT_EQ(expandedDisjoint.Size(), 2);

    const SCPolygon2d clockwiseOuter(SCPolyline2d(
        {SCPoint2d{0.0, 0.0}, SCPoint2d{0.0, 4.0}, SCPoint2d{4.0, 4.0}, SCPoint2d{4.0, 0.0}}, SCPolylineClosure::Closed));
    const SCPolygon2d clockwiseExpanded = Offset(clockwiseOuter, 0.5);
    ASSERT_TRUE(clockwiseExpanded.IsValid());
    ASSERT_GT(clockwiseExpanded.Area(), clockwiseOuter.Area());

    const SCPolygon2d narrowDonut(
        SCPolyline2d({SCPoint2d{0.0, 0.0}, SCPoint2d{10.0, 0.0}, SCPoint2d{10.0, 6.0}, SCPoint2d{0.0, 6.0}},
                   SCPolylineClosure::Closed),
        {SCPolyline2d({SCPoint2d{3.5, 2.0}, SCPoint2d{3.5, 4.0}, SCPoint2d{6.5, 4.0}, SCPoint2d{6.5, 2.0}},
                    SCPolylineClosure::Closed)});
    const SCPolygon2d inwardRecovered = Offset(narrowDonut, -0.75);
    ASSERT_TRUE(inwardRecovered.IsValid());
    ASSERT_LT(inwardRecovered.Area(), narrowDonut.Area());
    for (std::size_t i = 0; i < inwardRecovered.OuterRing().PointCount(); ++i)
    {
        const SCPointContainment2d containment = LocatePoint(inwardRecovered.OuterRing().VertexAt(i), narrowDonut);
        ASSERT_NE(containment, SCPointContainment2d::Outside);
    }

    const SCMultiPolygon2d multiWithHole{
        narrowDonut,
        SCPolygon2d(SCPolyline2d({SCPoint2d{14.0, 0.0}, SCPoint2d{20.0, 0.0}, SCPoint2d{20.0, 5.0}, SCPoint2d{14.0, 5.0}},
                             SCPolylineClosure::Closed))};
    const SCMultiPolygon2d inwardMultiRecovered = Offset(multiWithHole, -0.8);
    ASSERT_FALSE(inwardMultiRecovered.IsEmpty());
    for (std::size_t polygonIndex = 0; polygonIndex < inwardMultiRecovered.Size(); ++polygonIndex)
    {
        const SCPolygon2d& recovered = inwardMultiRecovered[polygonIndex];
        for (std::size_t pointIndex = 0; pointIndex < recovered.OuterRing().PointCount(); ++pointIndex)
        {
            const SCPoint2d point = recovered.OuterRing().VertexAt(pointIndex);
            const bool inFirst = LocatePoint(point, narrowDonut) != SCPointContainment2d::Outside;
            const bool inSecond = LocatePoint(point, multiWithHole[1]) != SCPointContainment2d::Outside;
            ASSERT_TRUE(inFirst || inSecond);
        }
    }
}

TEST(OffsetTest, PreservesSinglePolygonHoleSemanticsAfterRebuild)
{
    const SCPolygon2d source(SCPolyline2d({SCPoint2d{0.0, 0.0}, SCPoint2d{4.0, 0.0}, SCPoint2d{4.0, 4.0}, SCPoint2d{0.0, 4.0}},
                                      SCPolylineClosure::Closed),
                           {SCPolyline2d({SCPoint2d{1.0, 1.0}, SCPoint2d{1.0, 3.0}, SCPoint2d{3.0, 3.0}, SCPoint2d{3.0, 1.0}},
                                       SCPolylineClosure::Closed)});

    const SCPolygon2d outward = Offset(source, 0.5);
    ASSERT_TRUE(outward.IsValid());
    ASSERT_EQ(outward.HoleCount(), 1);
    ASSERT_GT(outward.Area(), source.Area());
    const SCPoint2d firstOutwardPoint = outward.OuterRing().VertexAt(0);
    EXPECT_NEAR(firstOutwardPoint.x, -0.5, 1e-9);
    EXPECT_NEAR(firstOutwardPoint.y, -0.5, 1e-9);
    const SCPoint2d thirdOutwardPoint = outward.OuterRing().VertexAt(2);
    EXPECT_NEAR(thirdOutwardPoint.x, 4.5, 1e-9);
    EXPECT_NEAR(thirdOutwardPoint.y, 4.5, 1e-9);

    const SCPolyline2d recoveredHole = outward.HoleAt(0);
    const Geometry::SCBox2d recoveredHoleBounds = recoveredHole.Bounds();
    EXPECT_NEAR(recoveredHoleBounds.MinPoint().x, 1.5, 1e-9);
    EXPECT_NEAR(recoveredHoleBounds.MinPoint().y, 1.5, 1e-9);
    EXPECT_NEAR(recoveredHoleBounds.MaxPoint().x, 2.5, 1e-9);
    EXPECT_NEAR(recoveredHoleBounds.MaxPoint().y, 2.5, 1e-9);

    const SCPolygon2d inward = Offset(source, -0.4);
    ASSERT_TRUE(inward.IsValid());
    ASSERT_EQ(inward.HoleCount(), 1);
    ASSERT_LT(inward.Area(), source.Area());
    for (std::size_t i = 0; i < inward.OuterRing().PointCount(); ++i)
    {
        ASSERT_NE(LocatePoint(inward.OuterRing().VertexAt(i), source), SCPointContainment2d::Outside);
    }
}

TEST(OffsetTest, RecoversRepresentativeReverseEdgeSelfIntersectionCase)
{
    const SCPolygon2d source(SCPolyline2d({SCPoint2d{0.0, 0.0},
                                       SCPoint2d{6.0, 0.0},
                                       SCPoint2d{6.0, 1.0},
                                       SCPoint2d{2.5, 1.0},
                                       SCPoint2d{2.5, 4.0},
                                       SCPoint2d{6.0, 4.0},
                                       SCPoint2d{6.0, 5.0},
                                       SCPoint2d{0.0, 5.0}},
                                      SCPolylineClosure::Closed));

    const SCPolygon2d outward = Offset(source, 0.5);
    ASSERT_TRUE(outward.IsValid());
    ASSERT_GT(outward.Area(), source.Area());

    const SCPolygon2d inward = Offset(source, -0.4);
    ASSERT_TRUE(inward.IsValid());
    ASSERT_LT(inward.Area(), source.Area());
    for (std::size_t i = 0; i < inward.OuterRing().PointCount(); ++i)
    {
        ASSERT_NE(LocatePoint(inward.OuterRing().VertexAt(i), source), SCPointContainment2d::Outside);
    }

    constexpr double scale = 1e-4;
    std::vector<SCPoint2d> scaledVertices;
    for (std::size_t i = 0; i < source.OuterRing().PointCount(); ++i)
    {
        const SCPoint2d point = source.OuterRing().VertexAt(i);
        scaledVertices.emplace_back(point.x * scale, point.y * scale);
    }
    const SCPolygon2d smallSource(SCPolyline2d(std::move(scaledVertices), SCPolylineClosure::Closed));
    ASSERT_TRUE(smallSource.IsValid());
    const SCPolygon2d smallOutward = Offset(smallSource, 0.005 * scale);
    const SCPolygon2d smallInward = Offset(smallSource, -0.004 * scale);
    ASSERT_TRUE(smallOutward.IsValid());
    ASSERT_TRUE(smallInward.IsValid());
    EXPECT_GT(smallOutward.Area(), smallSource.Area());
    EXPECT_LT(smallInward.Area(), smallSource.Area());
}

TEST(OffsetTest, SupportsNarrowBridgeSplitViaMultiPolygonOffsetApi)
{
    const SCPolygon2d source(SCPolyline2d({SCPoint2d{0.0, 0.0},
                                       SCPoint2d{2.0, 0.0},
                                       SCPoint2d{2.0, 0.8},
                                       SCPoint2d{4.0, 0.8},
                                       SCPoint2d{4.0, 0.0},
                                       SCPoint2d{6.0, 0.0},
                                       SCPoint2d{6.0, 2.0},
                                       SCPoint2d{4.0, 2.0},
                                       SCPoint2d{4.0, 1.2},
                                       SCPoint2d{2.0, 1.2},
                                       SCPoint2d{2.0, 2.0},
                                       SCPoint2d{0.0, 2.0}},
                                      SCPolylineClosure::Closed));

    const SCMultiPolygon2d split = OffsetToMultiPolygon(source, -0.35);
    ASSERT_FALSE(split.IsEmpty());
    ASSERT_GE(split.Size(), 2);
    for (std::size_t polygonIndex = 0; polygonIndex < split.Size(); ++polygonIndex)
    {
        const SCPolygon2d& piece = split[polygonIndex];
        ASSERT_TRUE(piece.IsValid());
        for (std::size_t pointIndex = 0; pointIndex < piece.OuterRing().PointCount(); ++pointIndex)
        {
            ASSERT_NE(LocatePoint(piece.OuterRing().VertexAt(pointIndex), source), SCPointContainment2d::Outside);
        }
    }
}

TEST(OffsetTest, MultiPolygonSourceRankingPreservesUniformScale)
{
    for (const double scale : {1.0, 1e3, 1e5})
    {
        SCOPED_TRACE(scale);
        const double eps = 1e-9 * scale;
        const auto square = [&](double origin, double side) {
            return SCPolygon2d(SCPolyline2d({{origin * scale, 0}, {(origin + side) * scale, 0},
                {(origin + side) * scale, side * scale}, {origin * scale, side * scale}},
                SCPolylineClosure::Closed));
        };
        const SCMultiPolygon2d source{square(0.0, 100.0), square(1000.0, 103.0)};
        const auto result = Offset(source, scale, Geometry::SCOffsetOptions2d{}, eps);
        ASSERT_EQ(result.Size(), 2U);
        double area = 0.0;
        bool coversFirst = false;
        bool coversSecond = false;
        for (std::size_t i = 0; i < result.Size(); ++i)
        {
            ASSERT_TRUE(result[i].IsValid(eps));
            area += result[i].Area(eps) / (scale * scale);
            coversFirst = coversFirst || LocatePoint({50 * scale, 50 * scale}, result[i], eps) == SCPointContainment2d::Inside;
            coversSecond = coversSecond || LocatePoint({1050 * scale, 50 * scale}, result[i], eps) == SCPointContainment2d::Inside;
        }
        EXPECT_TRUE(coversFirst);
        EXPECT_TRUE(coversSecond);
        EXPECT_NEAR(area, 102.0 * 102.0 + 105.0 * 105.0, 1e-4);
    }
}

TEST(OffsetTest, InwardOffsetBeyondOuterBoundsDoesNotReappear)
{
    for (const double scale : {1.0, 1e-4, 1e4})
    {
        SCOPED_TRACE(scale);
        const double eps = 1e-9 * scale;
        const auto square = [&](double origin, double side) {
            return SCPolygon2d(SCPolyline2d({{origin * scale, 0}, {(origin + side) * scale, 0},
                {(origin + side) * scale, side * scale}, {origin * scale, side * scale}},
                SCPolylineClosure::Closed));
        };
        const SCPolygon2d first = square(0.0, 10.0);
        for (const double amount : {5.0, 6.0, 12.0})
        {
            SCOPED_TRACE(amount);
            EXPECT_FALSE(Offset(first, -amount * scale, Geometry::SCOffsetOptions2d{}, eps).IsValid(eps));
            EXPECT_TRUE(Geometry::OffsetToMultiPolygon(first, -amount * scale,
                Geometry::SCOffsetOptions2d{}, eps).IsEmpty());
            EXPECT_FALSE(Offset(first, -amount * scale).IsValid(eps));
        }
        const auto surviving = Offset(first, -4.0 * scale, Geometry::SCOffsetOptions2d{}, eps);
        ASSERT_TRUE(surviving.IsValid(eps));
        EXPECT_NEAR(surviving.Area(eps) / (scale * scale), 4.0, 1e-6);
        const SCMultiPolygon2d mixed{first, square(30.0, 20.0)};
        const auto result = Offset(mixed, -6.0 * scale, Geometry::SCOffsetOptions2d{}, eps);
        ASSERT_EQ(result.Size(), 1U);
        EXPECT_NEAR(result[0].Area(eps) / (scale * scale), 64.0, 1e-6);
        EXPECT_EQ(LocatePoint({40 * scale, 10 * scale}, result[0], eps), SCPointContainment2d::Inside);
    }
}

TEST(OffsetTest, RotatedInwardOffsetBeyondWidthDoesNotReappear)
{
    for (const double scale : {1.0, 1e-4, 1e4})
    {
        for (const double angle : {Geometry::kPi / 8.0, Geometry::kPi / 4.0, 3.0 * Geometry::kPi / 8.0})
        {
            SCOPED_TRACE(scale);
            SCOPED_TRACE(angle);
            const double eps = 1e-9 * scale;
            std::vector<SCPoint2d> points{{0, 0}, {10, 0}, {10, 20}, {0, 20}};
            for (auto& point : points)
            {
                const double x = point.x * scale;
                const double y = point.y * scale;
                point = {x * std::cos(angle) - y * std::sin(angle),
                         x * std::sin(angle) + y * std::cos(angle)};
            }
            const SCPolygon2d source(SCPolyline2d(std::move(points), SCPolylineClosure::Closed));
            ASSERT_TRUE(source.IsValid(eps));
            EXPECT_FALSE(Offset(source, -6.0 * scale, Geometry::SCOffsetOptions2d{}, eps).IsValid(eps));
            EXPECT_TRUE(Geometry::OffsetToMultiPolygon(source, -6.0 * scale,
                Geometry::SCOffsetOptions2d{}, eps).IsEmpty());
            EXPECT_FALSE(Offset(source, -6.0 * scale).IsValid(eps));
            const auto survivor = Offset(source, -4.0 * scale, Geometry::SCOffsetOptions2d{}, eps);
            ASSERT_TRUE(survivor.IsValid(eps));
            EXPECT_NEAR(survivor.Area(eps) / (scale * scale), 24.0, 1e-5);
        }
    }
}


TEST(OffsetTest, PerSideOffsetAcceptsVectorAndPreservesUniformSemantics)
{
    const SCPolygon2d source(SCPolyline2d(
        {{0.0, 0.0}, {4.0, 0.0}, {4.0, 3.0}, {0.0, 3.0}}, SCPolylineClosure::Closed));
    const std::vector<double> distances{1.0, 1.0, 1.0, 1.0};
    const SCPolygon2d perSide = Offset(source, distances);
    const SCPolygon2d uniform = Offset(source, 1.0);
    ASSERT_TRUE(perSide.IsValid());
    ASSERT_TRUE(uniform.IsValid());
    EXPECT_NEAR(perSide.Area(), uniform.Area(), 1e-9);
    EXPECT_NEAR(perSide.OuterRing().VertexAt(0).x, -1.0, 1e-9);
    EXPECT_NEAR(perSide.OuterRing().VertexAt(0).y, -1.0, 1e-9);
    EXPECT_NEAR(perSide.OuterRing().VertexAt(2).x, 5.0, 1e-9);
    EXPECT_NEAR(perSide.OuterRing().VertexAt(2).y, 4.0, 1e-9);

    const std::array<double, 4> arrayDistances{0.0, 0.5, 0.0, 0.0};
    const SCPolygon2d arrayResult = Offset(source, std::span<const double>(arrayDistances));
    ASSERT_TRUE(arrayResult.IsValid());
    EXPECT_NEAR(arrayResult.OuterRing().VertexAt(1).x, 4.5, 1e-9);
    EXPECT_NEAR(arrayResult.OuterRing().VertexAt(1).y, 0.0, 1e-9);
}

TEST(OffsetTest, PerSideOffsetRejectsInvalidInputsAndKeepsSourceHole)
{
    constexpr double epsilon = 1e-9;
    const SCPolyline2d outer({{0.0, 0.0}, {8.0, 0.0}, {8.0, 8.0}, {0.0, 8.0}},
                             SCPolylineClosure::Closed);
    const SCPoint2d holeCenter{3.0, 3.0};
    const double halfTurn = std::numbers::pi_v<double>;
    std::vector<std::shared_ptr<Geometry::ISCSegment2d>> holeSegments;
    holeSegments.push_back(std::make_shared<SCArcSegment2d>(holeCenter, 1.0, 0.0, -halfTurn));
    holeSegments.push_back(std::make_shared<SCArcSegment2d>(holeCenter, 1.0, halfTurn, -halfTurn));
    const SCPolyline2d hole(std::move(holeSegments), SCPolylineClosure::Closed);
    const SCPolygon2d source(outer, {hole});
    ASSERT_TRUE(source.IsValid(epsilon));
    const std::vector<double> zeroDistances(4, 0.0);
    const SCPolygon2d unchanged = Offset(source, zeroDistances, {}, epsilon);
    ASSERT_TRUE(unchanged.IsValid(epsilon));
    ASSERT_EQ(unchanged.HoleCount(), 1U);
    EXPECT_NEAR(unchanged.HoleAt(0).Length(epsilon), hole.Length(epsilon), 1e-12);
    ASSERT_EQ(unchanged.HoleAt(0).SegmentCount(), 2U);
    for (std::size_t i = 0; i < unchanged.HoleAt(0).SegmentCount(); ++i)
    {
        const auto segment = unchanged.HoleAt(0).SegmentAt(i);
        ASSERT_EQ(segment->Kind(), Geometry::SCSegmentKind2d::Arc);
        const auto& arc = static_cast<const SCArcSegment2d&>(*segment);
        EXPECT_TRUE(arc.center.AlmostEquals(holeCenter, epsilon));
        EXPECT_DOUBLE_EQ(arc.radius, 1.0);
        EXPECT_DOUBLE_EQ(arc.startAngle, i == 0 ? 0.0 : halfTurn);
        EXPECT_DOUBLE_EQ(arc.sweepAngle, -halfTurn);
    }

    const std::vector<double> shortDistances{1.0, 1.0, 1.0};
    const std::vector<double> longDistances{1.0, 1.0, 1.0, 1.0, 1.0};
    const std::vector<double> nanDistances{
        0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
    const std::vector<double> positiveInfinityDistances{
        0.0, std::numeric_limits<double>::infinity(), 0.0, 0.0};
    const std::vector<double> negativeInfinityDistances{
        0.0, -std::numeric_limits<double>::infinity(), 0.0, 0.0};
    EXPECT_FALSE(Offset(source, shortDistances, {}, epsilon).IsValid(epsilon));
    EXPECT_FALSE(Offset(source, longDistances, {}, epsilon).IsValid(epsilon));
    EXPECT_FALSE(Offset(source, std::span<const double>{}, {}, epsilon).IsValid(epsilon));
    EXPECT_FALSE(Offset(source, nanDistances, {}, epsilon).IsValid(epsilon));
    EXPECT_FALSE(Offset(source, positiveInfinityDistances, {}, epsilon).IsValid(epsilon));
    EXPECT_FALSE(Offset(source, negativeInfinityDistances, {}, epsilon).IsValid(epsilon));
    EXPECT_FALSE(Offset(source, zeroDistances, {}, 0.0).IsValid());
    EXPECT_FALSE(Offset(source, zeroDistances, {}, -epsilon).IsValid());
    EXPECT_FALSE(Offset(source, zeroDistances, {},
                        std::numeric_limits<double>::quiet_NaN()).IsValid());
    EXPECT_FALSE(Offset(source, zeroDistances, {},
                        std::numeric_limits<double>::infinity()).IsValid());
    EXPECT_FALSE(Offset(source, zeroDistances, {},
                        -std::numeric_limits<double>::infinity()).IsValid());
    EXPECT_FALSE(Offset(source, zeroDistances,
                        {std::numeric_limits<double>::quiet_NaN()}, epsilon).IsValid(epsilon));
    EXPECT_FALSE(Offset(source, zeroDistances,
                        {std::numeric_limits<double>::infinity()}, epsilon).IsValid(epsilon));

    const std::vector<double> tooFar{0.0, -4.0, 0.0, 0.0};
    EXPECT_FALSE(Offset(source, tooFar, {}, epsilon).IsValid(epsilon));

    const std::vector<double> nonZeroDistances(4, 1.0);
    const SCPolygon2d normalizedMiter = Offset(source, nonZeroDistances, {0.0}, epsilon);
    const SCPolygon2d explicitUnitMiter = Offset(source, nonZeroDistances, {1.0}, epsilon);
    ASSERT_TRUE(normalizedMiter.IsValid(epsilon));
    ASSERT_TRUE(explicitUnitMiter.IsValid(epsilon));
    EXPECT_NEAR(normalizedMiter.Area(epsilon), explicitUnitMiter.Area(epsilon), 1e-12);

    const SCPolygon2d invalidOuter(SCPolyline2d(
        {{0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}}, SCPolylineClosure::Open));
    EXPECT_FALSE(Offset(invalidOuter, std::vector<double>{1.0, 1.0, 1.0}, {}, epsilon).IsValid(epsilon));
}

TEST(OffsetTest, PerSideOffsetUsesPublicSignIndependentOfRingOrientation)
{
    constexpr double epsilon = 1e-9;
    const SCPolygon2d ccw(SCPolyline2d(
        {{0.0, 0.0}, {4.0, 0.0}, {4.0, 4.0}, {0.0, 4.0}}, SCPolylineClosure::Closed));
    const SCPolygon2d cw(SCPolyline2d(
        {{0.0, 0.0}, {0.0, 4.0}, {4.0, 4.0}, {4.0, 0.0}}, SCPolylineClosure::Closed));

    const std::vector<double> ccwOutward(4, 0.5);
    const std::vector<double> cwOutward(4, 0.5);
    const SCPolygon2d expandedCcw = Offset(ccw, ccwOutward, {}, epsilon);
    const SCPolygon2d expandedCw = Offset(cw, cwOutward, {}, epsilon);
    ASSERT_TRUE(expandedCcw.IsValid(epsilon));
    ASSERT_TRUE(expandedCw.IsValid(epsilon));
    EXPECT_NEAR(expandedCcw.Area(epsilon), 25.0, 1e-9);
    EXPECT_NEAR(expandedCw.Area(epsilon), expandedCcw.Area(epsilon), 1e-9);

    const std::vector<double> ccwInward(4, -0.5);
    const std::vector<double> cwInward(4, -0.5);
    const SCPolygon2d insetCcw = Offset(ccw, ccwInward, {}, epsilon);
    const SCPolygon2d insetCw = Offset(cw, cwInward, {}, epsilon);
    ASSERT_TRUE(insetCcw.IsValid(epsilon));
    ASSERT_TRUE(insetCw.IsValid(epsilon));
    EXPECT_NEAR(insetCcw.Area(epsilon), 9.0, 1e-9);
    EXPECT_NEAR(insetCw.Area(epsilon), insetCcw.Area(epsilon), 1e-9);

    // CW 环的边序与 CCW 环相反，因此混合距离也按反向边序映射。
    const std::vector<double> ccwMixed{0.1, -0.05, -0.1, 0.05};
    const std::vector<double> cwMixed{0.05, -0.1, -0.05, 0.1};
    const SCPolygon2d mixedCcw = Offset(ccw, ccwMixed, {}, epsilon);
    const SCPolygon2d mixedCw = Offset(cw, cwMixed, {}, epsilon);
    ASSERT_TRUE(mixedCcw.IsValid(epsilon));
    ASSERT_TRUE(mixedCw.IsValid(epsilon));
    EXPECT_NEAR(mixedCcw.Area(epsilon), mixedCw.Area(epsilon), 1e-9);
}

TEST(OffsetTest, PerSideOffsetPreservesArcsAndLimitsMixedJoin)
{
    constexpr double epsilon = 1e-9;
    const double radius = std::sqrt(50.0);
    std::vector<std::shared_ptr<Geometry::ISCSegment2d>> segments;
    segments.push_back(std::make_shared<SCLineSegment2d>(SCPoint2d{0.0, 0.0}, SCPoint2d{10.0, 0.0}));
    segments.push_back(std::make_shared<SCArcSegment2d>(
        SCPoint2d{15.0, 5.0}, radius, -3.0 * std::numbers::pi_v<double> / 4.0,
        std::numbers::pi_v<double> / 2.0));
    segments.push_back(std::make_shared<SCLineSegment2d>(SCPoint2d{20.0, 0.0}, SCPoint2d{20.0, 20.0}));
    segments.push_back(std::make_shared<SCLineSegment2d>(SCPoint2d{20.0, 20.0}, SCPoint2d{0.0, 20.0}));
    segments.push_back(std::make_shared<SCLineSegment2d>(SCPoint2d{0.0, 20.0}, SCPoint2d{0.0, 0.0}));
    const SCPolygon2d source(SCPolyline2d(std::move(segments), SCPolylineClosure::Closed));
    ASSERT_TRUE(source.IsValid(epsilon));

    const std::vector<double> successDistances{0.0, 1.0, 0.0, 0.0, 0.0};
    const SCPolygon2d shifted = Offset(source, successDistances, {}, epsilon);
    ASSERT_TRUE(shifted.IsValid(epsilon));
    const SCPolyline2d shiftedOuter = shifted.OuterRing();
    bool foundArc = false;
    std::size_t arcCount = 0;
    for (std::size_t i = 0; i < shiftedOuter.SegmentCount(); ++i)
    {
        const auto segment = shiftedOuter.SegmentAt(i);
        if (segment->Kind() == Geometry::SCSegmentKind2d::Arc)
        {
            ++arcCount;
            const auto& arc = static_cast<const SCArcSegment2d&>(*segment);
            EXPECT_NEAR(arc.radius, radius + 1.0, 1e-9);
            foundArc = true;
        }
    }
    EXPECT_TRUE(foundArc);
    EXPECT_EQ(arcCount, 1U);

    std::vector<double> connectorLengths;
    for (std::size_t i = 0; i < shiftedOuter.SegmentCount(); ++i)
    {
        const auto segment = shiftedOuter.SegmentAt(i);
        if (segment->Kind() != Geometry::SCSegmentKind2d::Line)
        {
            continue;
        }
        const auto& line = static_cast<const SCLineSegment2d&>(*segment);
        const bool isSourceLine =
            (line.startPoint.AlmostEquals(SCPoint2d{0.0, 0.0}, epsilon) &&
             line.endPoint.AlmostEquals(SCPoint2d{10.0, 0.0}, epsilon)) ||
            (line.startPoint.AlmostEquals(SCPoint2d{20.0, 0.0}, epsilon) &&
             line.endPoint.AlmostEquals(SCPoint2d{20.0, 20.0}, epsilon)) ||
            (line.startPoint.AlmostEquals(SCPoint2d{20.0, 20.0}, epsilon) &&
             line.endPoint.AlmostEquals(SCPoint2d{0.0, 20.0}, epsilon)) ||
            (line.startPoint.AlmostEquals(SCPoint2d{0.0, 20.0}, epsilon) &&
             line.endPoint.AlmostEquals(SCPoint2d{0.0, 0.0}, epsilon));
        if (!isSourceLine)
        {
            connectorLengths.push_back(line.Length());
        }
    }
    ASSERT_EQ(connectorLengths.size(), 2U);
    for (const double length : connectorLengths)
    {
        EXPECT_NEAR(length, 1.0, 1e-9);
        EXPECT_LE(length, 4.0 + epsilon);
    }

    const std::array<SCLineSegment2d, 4> expectedSupports{
        SCLineSegment2d({0.0, 0.0}, {10.0, 0.0}),
        SCLineSegment2d({20.0, 0.0}, {20.0, 20.0}),
        SCLineSegment2d({20.0, 20.0}, {0.0, 20.0}),
        SCLineSegment2d({0.0, 20.0}, {0.0, 0.0})};
    for (const SCLineSegment2d& support : expectedSupports)
    {
        bool foundSupport = false;
        for (std::size_t i = 0; i < shiftedOuter.SegmentCount(); ++i)
        {
            const auto segment = shiftedOuter.SegmentAt(i);
            if (segment->Kind() != Geometry::SCSegmentKind2d::Line)
            {
                continue;
            }
            const auto& line = static_cast<const SCLineSegment2d&>(*segment);
            if (line.startPoint.AlmostEquals(support.startPoint, epsilon) &&
                line.endPoint.AlmostEquals(support.endPoint, epsilon))
            {
                foundSupport = true;
                break;
            }
        }
        EXPECT_TRUE(foundSupport);
    }

    const std::vector<double> failingDistances{4.0, -4.0, 0.0, 0.0, 0.0};
    const SCLineSegment2d sourceLine({0.0, 0.0}, {10.0, 0.0});
    const SCArcSegment2d sourceArc(
        SCPoint2d{15.0, 5.0}, radius, -3.0 * std::numbers::pi_v<double> / 4.0,
        std::numbers::pi_v<double> / 2.0);
    const SCLineSegment2d effectiveLine = Offset(sourceLine, -4.0, epsilon);
    const SCArcSegment2d effectiveArc = Offset(sourceArc, 4.0, epsilon);
    const SCPoint2d lineEnd = effectiveLine.endPoint;
    const SCPoint2d arcStart = effectiveArc.StartPoint();
    const double connectorLength = std::hypot(arcStart.x - lineEnd.x, arcStart.y - lineEnd.y);
    EXPECT_NEAR(connectorLength, 7.39, 0.01);
    EXPECT_GT(connectorLength, 4.0);
    EXPECT_FALSE(Offset(source, failingDistances, {1.0}, epsilon).IsValid(epsilon));

    const std::vector<double> invalidArcRadius{0.0, -radius, 0.0, 0.0, 0.0};
    EXPECT_FALSE(Offset(source, invalidArcRadius, {}, epsilon).IsValid(epsilon));
}


TEST(OffsetTest, PerSideUniformOffsetMatchesLegacyAtMiterLimitFallback)
{
    constexpr double epsilon = 1e-9;
    const SCPolygon2d source(SCPolyline2d(
        {{0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}}, SCPolylineClosure::Closed));
    const std::vector<double> distances(4, 1.0);
    const Geometry::SCOffsetOptions2d options{1.0};

    const SCPolygon2d perSide = Offset(source, distances, options, epsilon);
    const SCPolygon2d uniform = Offset(source, 1.0, options, epsilon);
    ASSERT_TRUE(perSide.IsValid(epsilon));
    ASSERT_TRUE(uniform.IsValid(epsilon));
    EXPECT_NEAR(perSide.Area(epsilon), uniform.Area(epsilon), 1e-9);
    ASSERT_EQ(perSide.OuterRing().PointCount(), uniform.OuterRing().PointCount());
    for (std::size_t i = 0; i < perSide.OuterRing().PointCount(); ++i)
    {
        EXPECT_TRUE(perSide.OuterRing().VertexAt(i).AlmostEquals(
            uniform.OuterRing().VertexAt(i), epsilon));
    }
}

TEST(OffsetTest, PerSideUniformOffsetMatchesLegacyForNearlyParallelEdges)
{
    constexpr double epsilon = 1e-9;
    const SCPolygon2d source(SCPolyline2d(
        {{0.0, 0.0}, {5.0, 1e-5}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}},
        SCPolylineClosure::Closed));
    ASSERT_TRUE(source.IsValid(epsilon));
    const std::vector<double> distances(5, 1e-6);
    const Geometry::SCOffsetOptions2d options{4.0};

    const SCPolygon2d perSide = Offset(source, distances, options, epsilon);
    const SCPolygon2d uniform = Offset(source, 1e-6, options, epsilon);
    ASSERT_TRUE(perSide.IsValid(epsilon));
    ASSERT_TRUE(uniform.IsValid(epsilon));
    EXPECT_NEAR(perSide.Area(epsilon), uniform.Area(epsilon), 1e-9);
    ASSERT_EQ(perSide.OuterRing().PointCount(), uniform.OuterRing().PointCount());
    for (std::size_t i = 0; i < perSide.OuterRing().PointCount(); ++i)
    {
        EXPECT_TRUE(perSide.OuterRing().VertexAt(i).AlmostEquals(
            uniform.OuterRing().VertexAt(i), epsilon));
    }
}

TEST(OffsetTest, PerSideOffsetRejectsSelfIntersectingConcaveResult)
{
    constexpr double epsilon = 1e-9;
    const SCPolygon2d source(SCPolyline2d(
        {{0.0, 0.0}, {6.0, 0.0}, {6.0, 2.0}, {2.0, 2.0}, {2.0, 6.0}, {0.0, 6.0}},
        SCPolylineClosure::Closed));
    ASSERT_TRUE(source.IsValid(epsilon));

    const std::vector<double> distances{-5.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    EXPECT_FALSE(Offset(source, distances, {1.0}, epsilon).IsValid(epsilon));
}
