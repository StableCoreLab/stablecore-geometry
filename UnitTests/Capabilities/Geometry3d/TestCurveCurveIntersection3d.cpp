#include "Core/Intersection.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCTransformedCurve3d.h"

#include <cmath>

#include <gtest/gtest.h>

namespace Geometry
{
namespace
{
SCGeometryTolerance3d TestTolerance()
{
    SCGeometryTolerance3d tolerance{};
    tolerance.distanceEpsilon = 1e-9;
    tolerance.angleEpsilon = 1e-9;
    tolerance.parameterEpsilon = 1e-9;
    tolerance.boxPadding = 1e-9;
    return tolerance;
}

SCCadCurve3d Circle(double centerX = 0.0, double centerY = 0.0, double radius = 1.0,
                   double sweep = 2.0 * 3.14159265358979323846)
{
    return SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{centerX, centerY, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, radius, sweep});
}
}

TEST(CurveCurveIntersection3dTest, IntersectsCrossingLinesAndSortsParameters)
{
    const SCLineCurve3d first(SCLine3d::FromOriginAndDirection({-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 2.0});
    const SCLineCurve3d second(SCLine3d::FromOriginAndDirection({0.0, -1.0, 0.0}, {0.0, 1.0, 0.0}), {0.0, 2.0});
    const auto result = IntersectCurvesWithStatus(first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.intersections.size(), 1U);
    EXPECT_NEAR(result.intersections[0].firstParameter, 1.0, 1e-12);
    EXPECT_NEAR(result.intersections[0].secondParameter, 1.0, 1e-12);
    EXPECT_TRUE(result.intersections[0].firstPoint.AlmostEquals({0.0, 0.0, 0.0}, 1e-12));
}

TEST(CurveCurveIntersection3dTest, ReportsCollinearLineOverlap)
{
    const SCLineCurve3d first(SCLine3d::FromOriginAndDirection({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 2.0});
    const SCLineCurve3d second(SCLine3d::FromOriginAndDirection({1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 2.0});
    const auto result = IntersectCurvesWithStatus(first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 1U);
    EXPECT_TRUE(result.overlaps[0].firstParameterRange.AlmostEquals({1.0, 2.0}, 1e-12));
    EXPECT_TRUE(result.overlaps[0].secondParameterRange.AlmostEquals({0.0, 1.0}, 1e-12));
    EXPECT_FALSE(result.overlaps[0].reverseParameterization);
}

TEST(CurveCurveIntersection3dTest, IntersectsLineAndArc)
{
    const SCLineCurve3d line(SCLine3d::FromOriginAndDirection({-2.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 4.0});
    const SCCadCurve3d circle = Circle();
    const auto result = IntersectCurvesWithStatus(line, line.ParameterRange(), circle, circle.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.intersections.size(), 2U);
    EXPECT_NEAR(result.intersections[0].point.x, -1.0, 1e-9);
    EXPECT_NEAR(result.intersections[1].point.x, 1.0, 1e-9);
}

TEST(CurveCurveIntersection3dTest, ClassifiesTangentLineArcAndConic)
{
    const SCLineCurve3d tangentLine(SCLine3d::FromOriginAndDirection({-2.0, 1.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 4.0});
    const SCCadCurve3d circle = Circle();
    const auto arcResult = IntersectCurvesWithStatus(
        tangentLine, tangentLine.ParameterRange(), circle, circle.ParameterRange(), TestTolerance());
    ASSERT_EQ(arcResult.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(arcResult.payloadValid);
    ASSERT_EQ(arcResult.intersections.size(), 1U);
    EXPECT_EQ(arcResult.intersections[0].kind, SCCurveIntersectionKind::Tangent);
    EXPECT_TRUE(arcResult.intersections[0].point.AlmostEquals({0.0, 1.0, 0.0}, 1e-9));

    const SCAffineConic3d ellipse({0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
                                  0.0, 2.0 * 3.14159265358979323846, {0.0, 1.0});
    const auto conicResult = IntersectCurvesWithStatus(
        tangentLine, tangentLine.ParameterRange(), ellipse, ellipse.ParameterRange(), TestTolerance());
    ASSERT_EQ(conicResult.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(conicResult.payloadValid);
    ASSERT_EQ(conicResult.intersections.size(), 1U);
    EXPECT_EQ(conicResult.intersections[0].kind, SCCurveIntersectionKind::Tangent);
    EXPECT_TRUE(conicResult.intersections[0].point.AlmostEquals({0.0, 1.0, 0.0}, 1e-9));
}

TEST(CurveCurveIntersection3dTest, IntersectsTwoArcsAndClassifiesTangent)
{
    const SCCadCurve3d first = Circle(0.0, 0.0, 1.0);
    const SCCadCurve3d second = Circle(2.0, 0.0, 1.0);
    const auto result = IntersectCurvesWithStatus(first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.intersections.size(), 1U);
    EXPECT_EQ(result.intersections[0].kind, SCCurveIntersectionKind::Tangent);
    EXPECT_TRUE(result.intersections[0].point.AlmostEquals({1.0, 0.0, 0.0}, 1e-9));
}

TEST(CurveCurveIntersection3dTest, ReportsArcOverlapAsNonUnique)
{
    const SCCadCurve3d first = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 1.0, 3.14159265358979323846});
    const SCCadCurve3d second = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 1.0, 0.0}, 1.0, 3.14159265358979323846});
    const auto result = IntersectCurvesWithStatus(first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 1U);
    EXPECT_TRUE(result.overlaps[0].firstParameterRange.IsValid());
    EXPECT_TRUE(result.overlaps[0].secondParameterRange.IsValid());
}

TEST(CurveCurveIntersection3dTest, ReportsFullCircleOverlapAsNonUnique)
{
    const SCCadCurve3d first = Circle();
    const SCCadCurve3d second = Circle();
    const auto result = IntersectCurvesWithStatus(
        first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 1U);
    EXPECT_TRUE(result.overlaps[0].firstParameterRange.AlmostEquals(first.ParameterRange(), 1e-12));
    EXPECT_TRUE(result.overlaps[0].secondParameterRange.AlmostEquals(second.ParameterRange(), 1e-12));
}

TEST(CurveCurveIntersection3dTest, SplitsFullCircleOverlapWhenStartPhasesDiffer)
{
    const double pi = 3.14159265358979323846;
    const SCCadCurve3d first = Circle();
    const SCCadCurve3d second = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
                       {0.0, 1.0, 0.0}, 1.0, 2.0 * pi});
    const auto result = IntersectCurvesWithStatus(
        first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 2U);
    EXPECT_FALSE(result.overlaps[0].reverseParameterization);
    EXPECT_FALSE(result.overlaps[1].reverseParameterization);
}

TEST(CurveCurveIntersection3dTest, ReportsFullAndPartialCircleOverlapAsNonUnique)
{
    const SCCadCurve3d full = Circle();
    const SCCadCurve3d partial = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, 1.0, 3.14159265358979323846});
    const auto result = IntersectCurvesWithStatus(
        full, full.ParameterRange(), partial, partial.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 1U);
    EXPECT_TRUE(result.overlaps[0].firstParameterRange.AlmostEquals({0.0, 0.5}, 1e-12));
    EXPECT_TRUE(result.overlaps[0].secondParameterRange.AlmostEquals(partial.ParameterRange(), 1e-12));
}

TEST(CurveCurveIntersection3dTest, MergesOverlapAcrossAngularSeam)
{
    const double pi = 3.14159265358979323846;
    const SCCadCurve3d first = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
                       {std::cos(5.0 * pi / 3.0), std::sin(5.0 * pi / 3.0), 0.0}, 1.0, 2.0 * pi / 3.0});
    const SCCadCurve3d second = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
                       {std::cos(11.0 * pi / 6.0), std::sin(11.0 * pi / 6.0), 0.0}, 1.0, pi / 3.0});
    const auto result = IntersectCurvesWithStatus(
        first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 1U);
    EXPECT_TRUE(result.overlaps[0].firstParameterRange.AlmostEquals({0.25, 0.75}, 1e-12));
    EXPECT_TRUE(result.overlaps[0].secondParameterRange.AlmostEquals(second.ParameterRange(), 1e-12));
}

TEST(CurveCurveIntersection3dTest, ReportsReverseFullAndPartialCircleOverlapAcrossSeam)
{
    const double pi = 3.14159265358979323846;
    const SCCadCurve3d full = Circle();
    const SCCadCurve3d clockwise = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
                       {std::cos(pi / 6.0), std::sin(pi / 6.0), 0.0}, 1.0, -pi / 3.0});
    const auto result = IntersectCurvesWithStatus(
        full, full.ParameterRange(), clockwise, clockwise.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 2U);
    EXPECT_TRUE(result.overlaps[0].reverseParameterization);
    EXPECT_TRUE(result.overlaps[1].reverseParameterization);
}

TEST(CurveCurveIntersection3dTest, ReportsReverseFullAndPartialCircleOverlapWhenFullCurveIsSecond)
{
    const double pi = 3.14159265358979323846;
    const SCCadCurve3d full = Circle();
    const SCCadCurve3d clockwise = SCCadCurve3d::FromArcSegment(
        SCArcSegment3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0},
                       {std::cos(pi / 6.0), std::sin(pi / 6.0), 0.0}, 1.0, -pi / 3.0});
    const auto result = IntersectCurvesWithStatus(
        clockwise, clockwise.ParameterRange(), full, full.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::NonUnique);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.overlaps.size(), 2U);
    EXPECT_TRUE(result.overlaps[0].reverseParameterization);
    EXPECT_TRUE(result.overlaps[1].reverseParameterization);
}

TEST(CurveCurveIntersection3dTest, DoesNotClaimCompletenessForMultiTurnAnalyticCurves)
{
    const double pi = 3.14159265358979323846;
    const SCLineCurve3d line(
        SCLine3d::FromOriginAndDirection({-2.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 4.0});
    const SCCadCurve3d multiTurnArc = Circle(0.0, 0.0, 1.0, 4.0 * pi);
    const auto arcResult = IntersectCurvesWithStatus(
        line, line.ParameterRange(), multiTurnArc, multiTurnArc.ParameterRange(), TestTolerance());
    EXPECT_EQ(arcResult.state, SCGeometryOperationState::Unknown);
    EXPECT_FALSE(arcResult.payloadValid);
    const auto reverseArcResult = IntersectCurvesWithStatus(
        multiTurnArc, multiTurnArc.ParameterRange(), line, line.ParameterRange(), TestTolerance());
    EXPECT_EQ(reverseArcResult.state, SCGeometryOperationState::Unknown);
    EXPECT_FALSE(reverseArcResult.payloadValid);

    const SCAffineConic3d multiTurnConic(
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 4.0 * pi, {0.0, 1.0});
    const auto conicResult = IntersectCurvesWithStatus(
        line, line.ParameterRange(), multiTurnConic, multiTurnConic.ParameterRange(), TestTolerance());
    EXPECT_EQ(conicResult.state, SCGeometryOperationState::Unknown);
    EXPECT_FALSE(conicResult.payloadValid);
    const auto reverseConicResult = IntersectCurvesWithStatus(
        multiTurnConic, multiTurnConic.ParameterRange(), line, line.ParameterRange(), TestTolerance());
    EXPECT_EQ(reverseConicResult.state, SCGeometryOperationState::Unknown);
    EXPECT_FALSE(reverseConicResult.payloadValid);
}

TEST(CurveCurveIntersection3dTest, IntersectsLineAndAffineConic)
{
    const SCLineCurve3d line(SCLine3d::FromOriginAndDirection({-3.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), {0.0, 6.0});
    const SCAffineConic3d ellipse({0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 0.0, 2.0 * 3.14159265358979323846, {0.0, 1.0});
    const auto result = IntersectCurvesWithStatus(line, line.ParameterRange(), ellipse, ellipse.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.intersections.size(), 2U);
    EXPECT_NEAR(result.intersections[0].point.x, -2.0, 1e-9);
    EXPECT_NEAR(result.intersections[1].point.x, 2.0, 1e-9);
}

TEST(CurveCurveIntersection3dTest, IntersectsNurbsCurvesAndPreservesOriginalParameters)
{
    const SCNurbsCurve3d first(1, {{-2.0, 0.0, 0.0}, {2.0, 0.0, 0.0}}, {10.0, 10.0, 14.0, 14.0});
    const SCNurbsCurve3d second(1, {{0.0, -3.0, 0.0}, {0.0, 3.0, 0.0}}, {20.0, 20.0, 26.0, 26.0});
    const auto result = IntersectCurvesWithStatus(first, first.ParameterRange(), second, second.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.intersections.size(), 1U);
    EXPECT_NEAR(result.intersections[0].firstParameter, 12.0, 1e-9);
    EXPECT_NEAR(result.intersections[0].secondParameter, 23.0, 1e-9);
    EXPECT_TRUE(result.intersections[0].point.AlmostEquals({0.0, 0.0, 0.0}, 1e-9));
}

TEST(CurveCurveIntersection3dTest, IntersectsTransformedCurveView)
{
    auto source = std::make_unique<SCLineCurve3d>(
        SCLine3d::FromOriginAndDirection({-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}), SCIntervald{0.0, 2.0});
    const SCTransformedCurve3d transformed(std::move(source), {0.0, 2.0},
                                           SCTransform3d::Translation({0.0, 1.0, 0.0}));
    const SCLineCurve3d other(SCLine3d::FromOriginAndDirection({0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}), {0.0, 2.0});
    const auto result = IntersectCurvesWithStatus(transformed, transformed.ParameterRange(),
                                                   other, other.ParameterRange(), TestTolerance());
    ASSERT_EQ(result.state, SCGeometryOperationState::HasResult);
    ASSERT_TRUE(result.payloadValid);
    ASSERT_EQ(result.intersections.size(), 1U);
    EXPECT_TRUE(result.intersections[0].point.AlmostEquals({0.0, 1.0, 0.0}, 1e-9));
}

TEST(CurveCurveIntersection3dTest, RejectsRangeOutsideSourceCurve)
{
    const SCLineCurve3d line(SCLine3d::FromOriginAndDirection({}, {1.0, 0.0, 0.0}), {0.0, 1.0});
    const auto result = IntersectCurvesWithStatus(line, {-1.0, 1.0}, line, line.ParameterRange(), TestTolerance());
    EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
    EXPECT_FALSE(result.payloadValid);
}

TEST(CurveCurveIntersection3dTest, RejectsRangeBeyondSourceCurveWithSmallTolerance)
{
    const SCLineCurve3d line(SCLine3d::FromOriginAndDirection({}, {1.0, 0.0, 0.0}), {0.0, 1.0});
    auto tolerance = TestTolerance();
    tolerance.parameterEpsilon = 1e-3;
    const auto result = IntersectCurvesWithStatus(line, {0.0, 1.0 + 1e-4}, line, line.ParameterRange(), tolerance);
    EXPECT_EQ(result.state, SCGeometryOperationState::InvalidInput);
    EXPECT_FALSE(result.payloadValid);
}

TEST(CurveCurveIntersection3dTest, ReportsBudgetExhaustionAsUnknown)
{
    const SCNurbsCurve3d first(2, {{-1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {1.0, 0.0, 0.0}}, {0.0, 0.0, 0.0, 1.0, 1.0, 1.0});
    const SCNurbsCurve3d second(2, {{0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}}, {0.0, 0.0, 0.0, 1.0, 1.0, 1.0});
    auto tolerance = TestTolerance();
    tolerance.maxIntersectionNodes = 1;
    const auto result = IntersectCurvesWithStatus(first, first.ParameterRange(), second, second.ParameterRange(), tolerance);
    EXPECT_EQ(result.state, SCGeometryOperationState::Unknown);
    EXPECT_FALSE(result.payloadValid);
    EXPECT_TRUE(HasGeometryFailureReason(result.evidence.reasons, SCGeometryFailureReason::SearchIncomplete));
}
}
