#include "Core/PairedPolygonMesh3d.h"
#if defined(SCGEOMETRY_ENABLE_TEST_ACCESS)
#include "Detail/PairedPolygonMeshTestAccess.h"
#endif

#include <algorithm>
#include <array>
#include <cfenv>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86_FP)
#include <xmmintrin.h>
#endif

#include "../Brep/MeshOpsBudget.h"
#include "../Brep/MeshGeometryBudget.h"
#include "Detail/TriangulationBudget.h"
#include "Detail/CurveRegionNumerics.h"
#include "../Detail/GeometryWorkBudget.h"

namespace Geometry
{
    namespace Exact = Detail::CurveRegionNumerics;

    namespace
    {
        using Point3 = SCPoint3d;

        SCPairedPolygonMeshResult3d Failure(SCPairedPolygonMeshState state,
                                            SCPairedPolygonMeshFailure failure)
        {
            SCPairedPolygonMeshResult3d result;
            result.state = state;
            result.failure = failure;
            result.payloadValid = false;
            return result;
        }

        bool FloatingEnvironmentSupported()
        {
            if (!std::numeric_limits<double>::is_iec559 ||
                std::numeric_limits<double>::radix != 2 ||
                std::numeric_limits<double>::digits != 53 || std::fegetround() != FE_TONEAREST)
                return false;
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86_FP)
            constexpr unsigned int kFlushToZero = 1u << 15;
            constexpr unsigned int kDenormalsAreZero = 1u << 6;
            constexpr unsigned int kRoundingMode = 3u << 13;
            if ((_mm_getcsr() & (kFlushToZero | kDenormalsAreZero | kRoundingMode)) != 0)
                return false;
#else
            // 当前实现没有跨平台读取非 x86 浮点控制寄存器的能力，不能证明渐进下溢。
            return false;
#endif
            return true;
        }

        bool Charge(Detail::GeometryWorkBudget& budget, std::size_t amount = 1)
        {
            return budget.Consume(amount);
        }

        enum class BoundaryCheckState { Clear, Intersects, Unknown };

        enum class TrianglePairState { SeparatedOrExpectedContact, UnexpectedContact, Unknown };
        using ExactPoint2 = std::array<Exact::Rat, 2>;
        using ExactPoint3 = std::array<Exact::Rat, 3>;
        using ExactVector3 = std::array<Exact::Rat, 3>;

        Exact::Rat ExactAdd(const Exact::Rat& a, const Exact::Rat& b, Exact::WorkBudget& work)
        {
            work.Spend();
            return Exact::Add(a, b, work);
        }

        Exact::Rat ExactSubtract(const Exact::Rat& a, const Exact::Rat& b, Exact::WorkBudget& work)
        {
            work.Spend();
            return Exact::Subtract(a, b, work);
        }

        Exact::Rat ExactMultiply(const Exact::Rat& a, const Exact::Rat& b, Exact::WorkBudget& work)
        {
            work.Spend();
            return Exact::Multiply(a, b, work);
        }

        int ExactCompare(const Exact::Rat& a, const Exact::Rat& b, Exact::WorkBudget& work)
        {
            work.Spend();
            return Exact::Compare(a, b, work);
        }

        Exact::Rat ExactCopy(const Exact::Rat& value, Exact::WorkBudget& work)
        {
            work.Spend(Exact::CopyCost(value));
            return value;
        }

        ExactPoint2 ExactCopy(const ExactPoint2& point, Exact::WorkBudget& work)
        {
            return {ExactCopy(point[0], work), ExactCopy(point[1], work)};
        }

        ExactPoint3 ExactCopy(const ExactPoint3& point, Exact::WorkBudget& work)
        {
            return {ExactCopy(point[0], work), ExactCopy(point[1], work), ExactCopy(point[2], work)};
        }

        Exact::Rat ExactAbsolute(const Exact::Rat& value, Exact::WorkBudget& work)
        {
            auto copy = ExactCopy(value, work);
            if (copy.numerator.sign < 0) return Exact::Negate(std::move(copy));
            return copy;
        }

        Exact::Rat ExactCoordinate(double value, Exact::WorkBudget& work)
        {
            return Exact::FromDouble(value, work);
        }

        ExactPoint3 ExactPoint(const Point3& point, Exact::WorkBudget& work)
        {
            return {ExactCoordinate(point.x, work), ExactCoordinate(point.y, work),
                    ExactCoordinate(point.z, work)};
        }

        ExactVector3 ExactDifference(const ExactPoint3& a, const ExactPoint3& b,
                                     Exact::WorkBudget& work)
        {
            return {ExactSubtract(a[0], b[0], work), ExactSubtract(a[1], b[1], work),
                    ExactSubtract(a[2], b[2], work)};
        }

        ExactVector3 ExactCross(const ExactVector3& a, const ExactVector3& b,
                                Exact::WorkBudget& work)
        {
            return {ExactSubtract(ExactMultiply(a[1], b[2], work), ExactMultiply(a[2], b[1], work), work),
                    ExactSubtract(ExactMultiply(a[2], b[0], work), ExactMultiply(a[0], b[2], work), work),
                    ExactSubtract(ExactMultiply(a[0], b[1], work), ExactMultiply(a[1], b[0], work), work)};
        }

        Exact::Rat ExactDot(const ExactVector3& a, const ExactVector3& b,
                            Exact::WorkBudget& work)
        {
            Exact::Rat sum{};
            for (std::size_t i = 0; i < 3; ++i)
                sum = ExactAdd(sum, ExactMultiply(a[i], b[i], work), work);
            return sum;
        }

        Exact::Rat ExactOrient3(const ExactPoint3& a, const ExactPoint3& b,
                                const ExactPoint3& c, const ExactPoint3& d,
                                Exact::WorkBudget& work)
        {
            work.Spend();
            const auto ab = ExactDifference(b, a, work);
            const auto ac = ExactDifference(c, a, work);
            const auto ad = ExactDifference(d, a, work);
            return ExactDot(ab, ExactCross(ac, ad, work), work);
        }

        bool ExactTriangleDegenerate(const TriangleMesh& mesh,
                                     const TriangleMesh::TriangleIndices& triangle,
                                     double distanceEpsilon, Exact::WorkBudget& work)
        {
            const auto a = ExactPoint(mesh.Vertices()[triangle[0]], work);
            const auto b = ExactPoint(mesh.Vertices()[triangle[1]], work);
            const auto c = ExactPoint(mesh.Vertices()[triangle[2]], work);
            const auto ab = ExactDifference(b, a, work);
            const auto ac = ExactDifference(c, a, work);
            const auto bc = ExactDifference(c, b, work);
            const auto normal = ExactCross(ab, ac, work);
            const auto areaSquared = ExactDot(normal, normal, work);
            const auto abSquared = ExactDot(ab, ab, work);
            const auto acSquared = ExactDot(ac, ac, work);
            const auto bcSquared = ExactDot(bc, bc, work);
            auto maxEdgeSquared = ExactCopy(abSquared, work);
            if (ExactCompare(acSquared, maxEdgeSquared, work) > 0)
                maxEdgeSquared = ExactCopy(acSquared, work);
            if (ExactCompare(bcSquared, maxEdgeSquared, work) > 0)
                maxEdgeSquared = ExactCopy(bcSquared, work);
            const auto epsilon = ExactCoordinate(distanceEpsilon, work);
            const auto epsilonSquared = ExactMultiply(epsilon, epsilon, work);
            const auto thresholdSquared = ExactMultiply(epsilonSquared, maxEdgeSquared, work);
            return ExactCompare(areaSquared, thresholdSquared, work) <= 0;
        }

        Exact::Rat ExactMeshVolume6(const TriangleMesh& mesh, const ExactPoint3& reference,
                                    Exact::WorkBudget& work)
        {
            Exact::Rat sum{};
            for (const auto& triangle : mesh.Triangles())
            {
                work.Spend();
                const auto a = ExactPoint(mesh.Vertices()[triangle[0]], work);
                const auto b = ExactPoint(mesh.Vertices()[triangle[1]], work);
                const auto c = ExactPoint(mesh.Vertices()[triangle[2]], work);
                sum = ExactAdd(sum, ExactOrient3(reference, a, b, c, work), work);
            }
            return sum;
        }

        bool ExactPointEqual(const ExactPoint2& a, const ExactPoint2& b, Exact::WorkBudget& work)
        {
            return ExactCompare(a[0], b[0], work) == 0 && ExactCompare(a[1], b[1], work) == 0;
        }

        bool ExactPointEqual(const ExactPoint3& a, const ExactPoint3& b, Exact::WorkBudget& work)
        {
            return ExactCompare(a[0], b[0], work) == 0 && ExactCompare(a[1], b[1], work) == 0 &&
                   ExactCompare(a[2], b[2], work) == 0;
        }

        Exact::Rat ExactOrient2(const ExactPoint2& a, const ExactPoint2& b,
                                const ExactPoint2& c, Exact::WorkBudget& work)
        {
            work.Spend();
            const auto abx = ExactSubtract(b[0], a[0], work);
            const auto aby = ExactSubtract(b[1], a[1], work);
            const auto acx = ExactSubtract(c[0], a[0], work);
            const auto acy = ExactSubtract(c[1], a[1], work);
            return ExactSubtract(ExactMultiply(abx, acy, work), ExactMultiply(aby, acx, work), work);
        }

        bool ExactBetween(const Exact::Rat& value, const Exact::Rat& a, const Exact::Rat& b,
                          Exact::WorkBudget& work)
        {
            const int ab = ExactCompare(a, b, work);
            return ExactCompare(value, ab <= 0 ? a : b, work) >= 0 &&
                   ExactCompare(value, ab <= 0 ? b : a, work) <= 0;
        }

        bool ExactOnSegment(const ExactPoint2& a, const ExactPoint2& b, const ExactPoint2& p,
                            Exact::WorkBudget& work)
        {
            return ExactOrient2(a, b, p, work).Zero() && ExactBetween(p[0], a[0], b[0], work) &&
                   ExactBetween(p[1], a[1], b[1], work);
        }

        struct SegmentIntersection2
        {
            bool overlap{};
            std::vector<ExactPoint2> points{};
        };

        SegmentIntersection2 ExactSegmentIntersection(const ExactPoint2& a, const ExactPoint2& b,
                                                       const ExactPoint2& c, const ExactPoint2& d,
                                                       Exact::WorkBudget& work)
        {
            const int abC = ExactOrient2(a, b, c, work).numerator.sign;
            const int abD = ExactOrient2(a, b, d, work).numerator.sign;
            const int cdA = ExactOrient2(c, d, a, work).numerator.sign;
            const int cdB = ExactOrient2(c, d, b, work).numerator.sign;
            SegmentIntersection2 result;
            if (abC == 0 && abD == 0 && cdA == 0 && cdB == 0)
            {
                const auto dx = ExactSubtract(b[0], a[0], work);
                const auto dy = ExactSubtract(b[1], a[1], work);
                const auto absDx = ExactAbsolute(dx, work);
                const auto absDy = ExactAbsolute(dy, work);
                const std::size_t axis = ExactCompare(absDx, absDy, work) >= 0 ? 0 : 1;
                const ExactPoint2* endpoints[]{&a, &b, &c, &d};
                for (const auto* point : endpoints)
                    if (ExactOnSegment(a, b, *point, work) && ExactOnSegment(c, d, *point, work))
                    {
                        bool duplicate = false;
                        for (const auto& existing : result.points)
                            if (ExactPointEqual(existing, *point, work)) { duplicate = true; break; }
                        if (!duplicate) result.points.push_back(ExactCopy(*point, work));
                    }
                if (result.points.size() > 2)
                {
                    const auto less = [&](const ExactPoint2& lhs, const ExactPoint2& rhs) {
                        return ExactCompare(lhs[axis], rhs[axis], work) < 0;
                    };
                    const auto [minimum, maximum] = std::minmax_element(result.points.begin(), result.points.end(), less);
                    const ExactPoint2 low = ExactCopy(*minimum, work);
                    const ExactPoint2 high = ExactCopy(*maximum, work);
                    result.points.clear();
                    work.Spend(2);
                    result.points.push_back(std::move(low));
                    result.points.push_back(std::move(high));
                }
                result.overlap = result.points.size() > 1 &&
                    !ExactPointEqual(result.points[0], result.points[1], work);
                return result;
            }
            const bool intersects = (abC == 0 && ExactOnSegment(a, b, c, work)) ||
                (abD == 0 && ExactOnSegment(a, b, d, work)) ||
                (cdA == 0 && ExactOnSegment(c, d, a, work)) ||
                (cdB == 0 && ExactOnSegment(c, d, b, work)) ||
                (abC * abD < 0 && cdA * cdB < 0);
            if (!intersects) return result;
            if (abC == 0 && ExactOnSegment(a, b, c, work)) result.points.push_back(ExactCopy(c, work));
            else if (abD == 0 && ExactOnSegment(a, b, d, work)) result.points.push_back(ExactCopy(d, work));
            else if (cdA == 0 && ExactOnSegment(c, d, a, work)) result.points.push_back(ExactCopy(a, work));
            else if (cdB == 0 && ExactOnSegment(c, d, b, work)) result.points.push_back(ExactCopy(b, work));
            else
            {
                const ExactPoint2 r{ExactSubtract(b[0], a[0], work), ExactSubtract(b[1], a[1], work)};
                const ExactPoint2 s{ExactSubtract(d[0], c[0], work), ExactSubtract(d[1], c[1], work)};
                const ExactPoint2 ca{ExactSubtract(c[0], a[0], work), ExactSubtract(c[1], a[1], work)};
                const auto denominator = ExactSubtract(ExactMultiply(r[0], s[1], work),
                                                       ExactMultiply(r[1], s[0], work), work);
                const auto numerator = ExactSubtract(ExactMultiply(ca[0], s[1], work),
                                                     ExactMultiply(ca[1], s[0], work), work);
                const auto parameter = Exact::Divide(numerator, denominator, work);
                result.points.push_back({ExactAdd(a[0], ExactMultiply(parameter, r[0], work), work),
                                         ExactAdd(a[1], ExactMultiply(parameter, r[1], work), work)});
            }
            return result;
        }

        int ExactBoundaryOrientation(const std::vector<SCPoint2d>& points, double distanceEpsilon,
                                     Exact::WorkBudget& work)
        {
            const auto epsilon = ExactCoordinate(distanceEpsilon, work);
            const auto epsilonSquared = ExactMultiply(epsilon, epsilon, work);
            const auto twiceEpsilon = ExactMultiply(Exact::Integer(2), epsilon, work);
            Exact::Rat twiceArea{};
            Exact::Rat perimeterLower{};
            Exact::Rat perimeterUpper{};
            std::vector<ExactPoint2> exactPoints;
            exactPoints.reserve(points.size());
            for (const auto& point : points)
                exactPoints.push_back({ExactCoordinate(point.x, work), ExactCoordinate(point.y, work)});
            for (std::size_t i = 0; i < exactPoints.size(); ++i)
            {
                work.Spend();
                const auto& a = exactPoints[i];
                const auto& b = exactPoints[(i + 1) % exactPoints.size()];
                twiceArea = ExactAdd(twiceArea, ExactSubtract(
                    ExactMultiply(a[0], b[1], work), ExactMultiply(a[1], b[0], work), work), work);
                const auto dx = ExactSubtract(b[0], a[0], work);
                const auto dy = ExactSubtract(b[1], a[1], work);
                const auto edgeLengthSquared = ExactAdd(ExactMultiply(dx, dx, work),
                                                        ExactMultiply(dy, dy, work), work);
                if (ExactCompare(edgeLengthSquared, epsilonSquared, work) <= 0) return 3;
                const auto absDx = dx.numerator.sign < 0 ? Exact::Negate(ExactCopy(dx, work)) : ExactCopy(dx, work);
                const auto absDy = dy.numerator.sign < 0 ? Exact::Negate(ExactCopy(dy, work)) : ExactCopy(dy, work);
                const Exact::Rat& lower = ExactCompare(absDx, absDy, work) >= 0 ? absDx : absDy;
                perimeterLower = ExactAdd(perimeterLower, lower, work);
                perimeterUpper = ExactAdd(perimeterUpper, ExactAdd(absDx, absDy, work), work);
            }
            if (twiceArea.Zero()) return 0;
            const auto areaMagnitude = ExactAbsolute(twiceArea, work);
            const auto lowerThreshold = ExactMultiply(twiceEpsilon, perimeterLower, work);
            const auto upperThreshold = ExactMultiply(twiceEpsilon, perimeterUpper, work);
            if (ExactCompare(areaMagnitude, lowerThreshold, work) <= 0) return 0;
            if (ExactCompare(areaMagnitude, upperThreshold, work) <= 0) return 2;
            return twiceArea.numerator.sign;
        }

        BoundaryCheckState ExactBoundarySelfIntersection(const std::vector<SCPoint2d>& points,
                                                          Exact::WorkBudget& work)
        {
            std::vector<ExactPoint2> exactPoints;
            exactPoints.reserve(points.size());
            for (const auto& point : points)
                exactPoints.push_back({ExactCoordinate(point.x, work), ExactCoordinate(point.y, work)});
            const std::size_t count = exactPoints.size();
            for (std::size_t i = 0; i < count; ++i)
            {
                const std::size_t iNext = (i + 1) % count;
                for (std::size_t j = i + 1; j < count; ++j)
                {
                    work.Spend();
                    const std::size_t jNext = (j + 1) % count;
                    const bool adjacent = iNext == j || jNext == i;
                    const auto hit = ExactSegmentIntersection(exactPoints[i], exactPoints[iNext],
                                                              exactPoints[j], exactPoints[jNext], work);
                    if (adjacent)
                    {
                        if (hit.overlap || hit.points.size() != 1)
                            return BoundaryCheckState::Intersects;
                        const ExactPoint2& expected = iNext == j ? exactPoints[j] : exactPoints[i];
                        if (!ExactPointEqual(hit.points.front(), expected, work))
                            return BoundaryCheckState::Intersects;
                    }
                    else if (!hit.points.empty()) return BoundaryCheckState::Intersects;
                }
            }
            return BoundaryCheckState::Clear;
        }

        bool ExactPointInTriangle(const ExactPoint2& p, const ExactPoint2& a,
                                  const ExactPoint2& b, const ExactPoint2& c,
                                  Exact::WorkBudget& work)
        {
            const int abc = ExactOrient2(a, b, c, work).numerator.sign;
            const int p0 = ExactOrient2(a, b, p, work).numerator.sign * abc;
            const int p1 = ExactOrient2(b, c, p, work).numerator.sign * abc;
            const int p2 = ExactOrient2(c, a, p, work).numerator.sign * abc;
            return p0 >= 0 && p1 >= 0 && p2 >= 0;
        }

        bool ExactPointOnExpectedSimplex(const ExactPoint2& point, const std::vector<std::size_t>& shared,
                                         const std::vector<std::pair<std::size_t, ExactPoint2>>& sharedPoints,
                                         Exact::WorkBudget& work)
        {
            const auto findPoint = [&](std::size_t index) -> const ExactPoint2* {
                for (const auto& entry : sharedPoints)
                {
                    work.Spend();
                    if (entry.first == index) return &entry.second;
                }
                return nullptr;
            };
            const ExactPoint2* first = shared.empty() ? nullptr : findPoint(shared[0]);
            if (!first) return false;
            if (shared.size() == 1) return ExactPointEqual(point, *first, work);
            if (shared.size() != 2) return false;
            const ExactPoint2* second = findPoint(shared[1]);
            return second && ExactOnSegment(*first, *second, point, work);
        }

        TrianglePairState CoplanarTrianglesRelation(const std::array<ExactPoint3, 3>& a3,
                                                     const std::array<ExactPoint3, 3>& b3,
                                                     const std::array<std::size_t, 3>& aIndices,
                                                     const std::array<std::size_t, 3>& bIndices,
                                                     const std::vector<std::size_t>& shared,
                                                     int dropAxis, Exact::WorkBudget& work)
        {
            const auto project = [dropAxis](const ExactPoint3& p, Exact::WorkBudget& work) {
                if (dropAxis == 0) return ExactPoint2{ExactCopy(p[1], work), ExactCopy(p[2], work)};
                if (dropAxis == 1) return ExactPoint2{ExactCopy(p[0], work), ExactCopy(p[2], work)};
                return ExactPoint2{ExactCopy(p[0], work), ExactCopy(p[1], work)};
            };
            std::array<ExactPoint2, 3> a{project(a3[0], work), project(a3[1], work), project(a3[2], work)};
            std::array<ExactPoint2, 3> b{project(b3[0], work), project(b3[1], work), project(b3[2], work)};
            std::vector<std::size_t> sharedLocal;
            for (const auto index : shared)
                for (std::size_t i = 0; i < 3; ++i)
                    if (aIndices[i] == index) sharedLocal.push_back(i);
            if (sharedLocal.size() == 2)
            {
                std::size_t ao = 0, bo = 0;
                for (std::size_t i = 0; i < 3; ++i)
                {
                    if (aIndices[i] != shared[0] && aIndices[i] != shared[1]) ao = i;
                    if (bIndices[i] != shared[0] && bIndices[i] != shared[1]) bo = i;
                }
                const int sideA = ExactOrient2(a[sharedLocal[0]], a[sharedLocal[1]], a[ao], work).numerator.sign;
                const int sideB = ExactOrient2(a[sharedLocal[0]], a[sharedLocal[1]], b[bo], work).numerator.sign;
                return sideA * sideB < 0 ? TrianglePairState::SeparatedOrExpectedContact
                                          : TrianglePairState::UnexpectedContact;
            }
            std::vector<std::pair<std::size_t, ExactPoint2>> sharedPoints;
            for (const auto index : shared)
                for (std::size_t i = 0; i < 3; ++i)
                {
                    work.Spend();
                    if (aIndices[i] == index) sharedPoints.emplace_back(index, ExactCopy(a[i], work));
                }
            const auto expected = [&](const ExactPoint2& point) {
                return ExactPointOnExpectedSimplex(point, shared, sharedPoints, work);
            };
            for (std::size_t i = 0; i < 3; ++i)
                for (std::size_t j = 0; j < 3; ++j)
                {
                    work.Spend();
                    const auto hit = ExactSegmentIntersection(a[i], a[(i + 1) % 3],
                                                              b[j], b[(j + 1) % 3], work);
                    for (const auto& point : hit.points)
                        if (!expected(point)) return TrianglePairState::UnexpectedContact;
                    if (hit.overlap && shared.size() != 2)
                        return TrianglePairState::UnexpectedContact;
                }
            for (const auto& point : a)
                if (ExactPointInTriangle(point, b[0], b[1], b[2], work) && !expected(point))
                    return TrianglePairState::UnexpectedContact;
            for (const auto& point : b)
                if (ExactPointInTriangle(point, a[0], a[1], a[2], work) && !expected(point))
                    return TrianglePairState::UnexpectedContact;
            return TrianglePairState::SeparatedOrExpectedContact;
        }

        bool TriangleBoxesSeparated(const TriangleMesh& mesh, const TriangleMesh::TriangleIndices& a,
                                    const TriangleMesh::TriangleIndices& b, Exact::WorkBudget& work)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                double aMin = std::numeric_limits<double>::infinity();
                double aMax = -aMin;
                double bMin = aMin;
                double bMax = -aMin;
                for (std::size_t index : a)
                {
                    work.Spend();
                    const Point3& p = mesh.Vertices()[index];
                    const double value = axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
                    aMin = std::min(aMin, value); aMax = std::max(aMax, value);
                }
                for (std::size_t index : b)
                {
                    work.Spend();
                    const Point3& p = mesh.Vertices()[index];
                    const double value = axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
                    bMin = std::min(bMin, value); bMax = std::max(bMax, value);
                }
                if (aMax < bMin || bMax < aMin) return true;
            }
            return false;
        }

        TrianglePairState ExactTrianglePairRelation(const TriangleMesh& mesh,
            const TriangleMesh::TriangleIndices& first, const TriangleMesh::TriangleIndices& second,
            Exact::WorkBudget& work,
            const std::array<ExactPoint3, 3>* cachedFirst = nullptr,
            const std::array<ExactPoint3, 3>* cachedSecond = nullptr)
        {
            std::size_t sharedVertexCount = 0;
            for (const auto a : first)
                for (const auto b : second)
                {
                    work.Spend();
                    if (a == b) ++sharedVertexCount;
                }
            if (TriangleBoxesSeparated(mesh, first, second, work))
                return TrianglePairState::SeparatedOrExpectedContact;
            std::vector<std::size_t> shared;
            for (const auto a : first)
                for (const auto b : second)
                {
                    work.Spend();
                    if (a == b) shared.push_back(a);
                    else
                    {
                        const auto& p = mesh.Vertices()[a];
                        const auto& q = mesh.Vertices()[b];
                        if (p.x == q.x && p.y == q.y && p.z == q.z)
                            return TrianglePairState::UnexpectedContact;
                    }
                }
            std::array<ExactPoint3, 3> generatedA{}, generatedB{};
            if (!cachedFirst || !cachedSecond)
                for (std::size_t i = 0; i < 3; ++i)
                {
                    if (!cachedFirst) generatedA[i] = ExactPoint(mesh.Vertices()[first[i]], work);
                    if (!cachedSecond) generatedB[i] = ExactPoint(mesh.Vertices()[second[i]], work);
                }
            const auto& a = cachedFirst ? *cachedFirst : generatedA;
            const auto& b = cachedSecond ? *cachedSecond : generatedB;
            if (sharedVertexCount == 2)
                for (std::size_t i = 0; i < 3; ++i)
                    for (std::size_t j = 0; j < 3; ++j)
                    {
                        work.Spend(2);
                        if (first[i] == second[(j + 1) % 3] &&
                            first[(i + 1) % 3] == second[j] &&
                            !ExactOrient3(a[0], a[1], a[2], b[(j + 2) % 3], work).Zero())
                            return TrianglePairState::SeparatedOrExpectedContact;
                    }
            std::array<Exact::Rat, 3> signsA{}, signsB{};
            bool bCoplanar = true, aCoplanar = true;
            for (std::size_t i = 0; i < 3; ++i)
            {
                signsB[i] = ExactOrient3(a[0], a[1], a[2], b[i], work);
                signsA[i] = ExactOrient3(b[0], b[1], b[2], a[i], work);
                bCoplanar = bCoplanar && signsB[i].Zero();
                aCoplanar = aCoplanar && signsA[i].Zero();
            }
            const auto strictlyOneSide = [&](const std::array<Exact::Rat, 3>& signs) {
                work.Spend();
                const int firstSign = signs[0].numerator.sign;
                if (firstSign == 0) return false;
                for (std::size_t i = 1; i < signs.size(); ++i)
                {
                    work.Spend();
                    if (signs[i].numerator.sign != firstSign) return false;
                }
                return true;
            };
            if (strictlyOneSide(signsB) || strictlyOneSide(signsA))
                return TrianglePairState::SeparatedOrExpectedContact;
            if (aCoplanar && bCoplanar)
            {
                const auto ab = ExactDifference(a[1], a[0], work);
                const auto ac = ExactDifference(a[2], a[0], work);
                const auto normal = ExactCross(ab, ac, work);
                int dropAxis = 0;
                auto absolute = [&](const Exact::Rat& value) { return ExactAbsolute(value, work); };
                for (int axis = 1; axis < 3; ++axis)
                    if (ExactCompare(absolute(normal[static_cast<std::size_t>(axis)]),
                                     absolute(normal[static_cast<std::size_t>(dropAxis)]), work) > 0)
                        dropAxis = axis;
                return CoplanarTrianglesRelation(a, b, first, second, shared, dropAxis, work);
            }
            const auto normalA = ExactCross(ExactDifference(a[1], a[0], work),
                                            ExactDifference(a[2], a[0], work), work);
            const auto normalB = ExactCross(ExactDifference(b[1], b[0], work),
                                            ExactDifference(b[2], b[0], work), work);
            const auto lineDirection = ExactCross(normalA, normalB, work);
            bool parallel = true;
            for (const auto& component : lineDirection) parallel = parallel && component.Zero();
            if (parallel) return TrianglePairState::SeparatedOrExpectedContact;

            const auto planeSection = [&](const std::array<ExactPoint3, 3>& triangle,
                                          const std::array<Exact::Rat, 3>& signs) {
                std::vector<ExactPoint3> points;
                const auto appendUnique = [&](const ExactPoint3& point) {
                    for (const auto& existing : points)
                        if (ExactPointEqual(existing, point, work)) return;
                    points.push_back(ExactCopy(point, work));
                };
                for (std::size_t i = 0; i < 3; ++i)
                {
                    if (signs[i].Zero()) appendUnique(triangle[i]);
                    const std::size_t j = (i + 1) % 3;
                    if (!signs[i].Zero() && !signs[j].Zero() &&
                        signs[i].numerator.sign != signs[j].numerator.sign)
                    {
                        const auto denominator = ExactSubtract(signs[i], signs[j], work);
                        const auto parameter = Exact::Divide(signs[i], denominator, work);
                        ExactPoint3 point{};
                        for (std::size_t axis = 0; axis < 3; ++axis)
                            point[axis] = ExactAdd(triangle[i][axis],
                                ExactMultiply(parameter, ExactSubtract(triangle[j][axis], triangle[i][axis], work), work), work);
                        appendUnique(point);
                    }
                }
                return points;
            };
            const auto sectionA = planeSection(a, signsA);
            const auto sectionB = planeSection(b, signsB);
            if (sectionA.empty() || sectionB.empty()) return TrianglePairState::SeparatedOrExpectedContact;
            int axis = 0;
            auto absolute = [&](const Exact::Rat& value) { return ExactAbsolute(value, work); };
            for (int candidate = 1; candidate < 3; ++candidate)
                if (ExactCompare(absolute(lineDirection[static_cast<std::size_t>(candidate)]),
                                 absolute(lineDirection[static_cast<std::size_t>(axis)]), work) > 0)
                    axis = candidate;
            const auto interval = [&](const std::vector<ExactPoint3>& points) {
                const Exact::Rat* low = &points.front()[static_cast<std::size_t>(axis)];
                const Exact::Rat* high = low;
                for (const auto& point : points)
                {
                    if (ExactCompare(point[static_cast<std::size_t>(axis)], *low, work) < 0)
                        low = &point[static_cast<std::size_t>(axis)];
                    if (ExactCompare(point[static_cast<std::size_t>(axis)], *high, work) > 0)
                        high = &point[static_cast<std::size_t>(axis)];
                }
                return std::pair<const Exact::Rat*, const Exact::Rat*>{low, high};
            };
            const auto intervalA = interval(sectionA);
            const auto intervalB = interval(sectionB);
            const Exact::Rat* low = ExactCompare(*intervalA.first, *intervalB.first, work) >= 0
                ? intervalA.first : intervalB.first;
            const Exact::Rat* high = ExactCompare(*intervalA.second, *intervalB.second, work) <= 0
                ? intervalA.second : intervalB.second;
            const int overlapOrder = ExactCompare(*low, *high, work);
            if (overlapOrder > 0) return TrianglePairState::SeparatedOrExpectedContact;
            if (shared.size() == 2)
            {
                std::size_t firstSharedLocal = 0;
                while (firstSharedLocal < first.size() && first[firstSharedLocal] != shared[0])
                    ++firstSharedLocal;
                if (firstSharedLocal == first.size())
                    return TrianglePairState::UnexpectedContact;
                Exact::Rat sharedLow = ExactCopy(a[firstSharedLocal][static_cast<std::size_t>(axis)], work);
                Exact::Rat sharedHigh = ExactCopy(sharedLow, work);
                for (std::size_t i = 0; i < 3; ++i)
                    if (first[i] == shared[0] || first[i] == shared[1])
                    {
                        if (ExactCompare(a[i][static_cast<std::size_t>(axis)], sharedLow, work) < 0)
                            sharedLow = ExactCopy(a[i][static_cast<std::size_t>(axis)], work);
                        if (ExactCompare(a[i][static_cast<std::size_t>(axis)], sharedHigh, work) > 0)
                            sharedHigh = ExactCopy(a[i][static_cast<std::size_t>(axis)], work);
                    }
                if (ExactCompare(*low, sharedLow, work) == 0 && ExactCompare(*high, sharedHigh, work) == 0)
                    return TrianglePairState::SeparatedOrExpectedContact;
            }
            else if (shared.size() == 1 && overlapOrder == 0)
            {
                for (std::size_t i = 0; i < 3; ++i)
                    if (first[i] == shared[0] &&
                        ExactCompare(*low, a[i][static_cast<std::size_t>(axis)], work) == 0)
                        return TrianglePairState::SeparatedOrExpectedContact;
            }
            return TrianglePairState::UnexpectedContact;
        }

        TrianglePairState CheckTrianglePairDisjoint(const TriangleMesh& mesh,
            const TriangleMesh::TriangleIndices& first, const TriangleMesh::TriangleIndices& second,
            Exact::WorkBudget& work)
        {
            return ExactTrianglePairRelation(mesh, first, second, work);
        }
    }

    namespace Detail
    {
        BudgetedMeshGeometryState ValidateMeshTriangleGeometryWithBudget(
            const TriangleMesh& mesh, double distanceEpsilon, GeometryWorkBudget& budget)
        {
            if (!FloatingEnvironmentSupported()) return BudgetedMeshGeometryState::NoProof;
            try
            {
                Exact::WorkBudget exactWork(budget);
                for (const auto& triangle : mesh.Triangles())
                {
                    if (!budget.Consume(2)) return BudgetedMeshGeometryState::BudgetExceeded;
                    if (triangle[0] >= mesh.VertexCount() || triangle[1] >= mesh.VertexCount() ||
                        triangle[2] >= mesh.VertexCount()) return BudgetedMeshGeometryState::DegenerateFace;
                    if (ExactTriangleDegenerate(mesh, triangle, distanceEpsilon, exactWork))
                        return BudgetedMeshGeometryState::DegenerateFace;
                }
                return BudgetedMeshGeometryState::Valid;
            }
            catch (const Exact::BudgetExhausted&) { return BudgetedMeshGeometryState::BudgetExceeded; }
            catch (const Exact::ProofUnavailable&) { return BudgetedMeshGeometryState::NoProof; }
        }

        BudgetedMeshGeometryState ValidateMeshSelfIntersectionsWithBudget(
            const TriangleMesh& mesh, GeometryWorkBudget& budget)
        {
            if (!FloatingEnvironmentSupported()) return BudgetedMeshGeometryState::NoProof;
            try
            {
                Exact::WorkBudget exactWork(budget);
                std::vector<std::array<ExactPoint3, 3>> exactTriangles;
                exactTriangles.reserve(mesh.TriangleCount());
                for (const auto& triangle : mesh.Triangles())
                {
                    if (!budget.Consume()) return BudgetedMeshGeometryState::BudgetExceeded;
                    std::array<ExactPoint3, 3> exactTriangle{};
                    for (std::size_t corner = 0; corner < 3; ++corner)
                        exactTriangle[corner] = ExactPoint(mesh.Vertices()[triangle[corner]], exactWork);
                    exactTriangles.push_back(std::move(exactTriangle));
                }
                for (std::size_t i = 0; i < mesh.TriangleCount(); ++i)
                    for (std::size_t j = i + 1; j < mesh.TriangleCount(); ++j)
                    {
                        if (!budget.Consume(2)) return BudgetedMeshGeometryState::BudgetExceeded;
                        const auto relation = ExactTrianglePairRelation(
                            mesh, mesh.Triangles()[i], mesh.Triangles()[j], exactWork,
                            &exactTriangles[i], &exactTriangles[j]);
                        if (relation == TrianglePairState::UnexpectedContact)
                            return BudgetedMeshGeometryState::SelfIntersection;
                        if (relation == TrianglePairState::Unknown)
                            return BudgetedMeshGeometryState::NoProof;
                    }
                return BudgetedMeshGeometryState::Valid;
            }
            catch (const Exact::BudgetExhausted&) { return BudgetedMeshGeometryState::BudgetExceeded; }
            catch (const Exact::ProofUnavailable&) { return BudgetedMeshGeometryState::NoProof; }
        }

        BudgetedMeshGeometryState ValidateMeshSignedVolumeWithBudget(
            const TriangleMesh& mesh, GeometryWorkBudget& budget)
        {
            if (!FloatingEnvironmentSupported()) return BudgetedMeshGeometryState::NoProof;
            if (mesh.VertexCount() == 0 || mesh.TriangleCount() == 0)
                return BudgetedMeshGeometryState::DegenerateSolid;
            try
            {
                Exact::WorkBudget exactWork(budget);
                const auto reference = ExactPoint(mesh.Vertices().front(), exactWork);
                const auto volume6 = ExactMeshVolume6(mesh, reference, exactWork);
                if (volume6.Zero()) return BudgetedMeshGeometryState::DegenerateSolid;
                return volume6.numerator.sign < 0 ? BudgetedMeshGeometryState::NegativeVolume
                                                  : BudgetedMeshGeometryState::Valid;
            }
            catch (const Exact::BudgetExhausted&) { return BudgetedMeshGeometryState::BudgetExceeded; }
            catch (const Exact::ProofUnavailable&) { return BudgetedMeshGeometryState::NoProof; }
        }
    }

#if defined(SCGEOMETRY_ENABLE_TEST_ACCESS)
    namespace Detail
    {
        PairedMeshTrianglePairTestState ClassifyPairedMeshTrianglePairForTest(
            const std::vector<SCPoint3d>& vertices,
            const TriangleMesh::TriangleIndices& first,
            const TriangleMesh::TriangleIndices& second,
            std::size_t maxWork)
        {
            TriangleMesh mesh(vertices, {first, second});
            GeometryWorkBudget budget(maxWork);
            Exact::WorkBudget exactWork(budget);
            try
            {
                const auto state = ExactTrianglePairRelation(mesh, first, second, exactWork);
                return state == TrianglePairState::SeparatedOrExpectedContact
                    ? PairedMeshTrianglePairTestState::SeparatedOrExpectedContact
                    : state == TrianglePairState::UnexpectedContact
                        ? PairedMeshTrianglePairTestState::UnexpectedContact
                        : PairedMeshTrianglePairTestState::Unknown;
            }
            catch (const Exact::BudgetExhausted&)
            {
                return PairedMeshTrianglePairTestState::Unknown;
            }
            catch (const Exact::ProofUnavailable&)
            {
                return PairedMeshTrianglePairTestState::Unknown;
            }
        }
    }

#endif

    SCPairedPolygonMeshResult3d BuildPairedPolygonTriangleMeshWithStatus(
        const SCPairedPolygonMeshInput3d& input, const SCGeometryTolerance3d& tolerance,
        std::size_t maxWork)
    {
        try
        {
        if (!tolerance.IsValid())
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::InvalidTolerance);
        if (maxWork == 0)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
        if (input.topBoundary.size() != input.bottomBoundary.size())
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::MismatchedVertexCount);
        if (input.topElevations.size() != input.topBoundary.size() ||
            input.bottomElevations.size() != input.bottomBoundary.size())
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::InvalidElevationCount);
        if (input.topBoundary.size() < 3)
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::DegenerateBoundary);

        Detail::GeometryWorkBudget budget(maxWork);
        Exact::WorkBudget exactWork(budget);
        const std::size_t count = input.topBoundary.size();
        for (std::size_t i = 0; i < count; ++i)
        {
            if (!Charge(budget)) return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            if (!input.topBoundary[i].IsValid() || !input.bottomBoundary[i].IsValid() ||
                !std::isfinite(input.topElevations[i]) || !std::isfinite(input.bottomElevations[i]))
                return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::NonFiniteInput);
            const auto next = (i + 1) % count;
            if (input.topBoundary[i] == input.topBoundary[next] || input.bottomBoundary[i] == input.bottomBoundary[next])
                return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::DegenerateBoundary);
        }
        if (!FloatingEnvironmentSupported())
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::NoProof);

        const BoundaryCheckState topBoundaryState = ExactBoundarySelfIntersection(input.topBoundary, exactWork);
        const BoundaryCheckState bottomBoundaryState = ExactBoundarySelfIntersection(input.bottomBoundary, exactWork);
        if (topBoundaryState == BoundaryCheckState::Intersects ||
            bottomBoundaryState == BoundaryCheckState::Intersects)
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::SelfIntersectingBoundary);
        if (topBoundaryState == BoundaryCheckState::Unknown || bottomBoundaryState == BoundaryCheckState::Unknown)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::NoProof);
        const int topOrientation = ExactBoundaryOrientation(input.topBoundary, tolerance.distanceEpsilon, exactWork);
        const int bottomOrientation = ExactBoundaryOrientation(input.bottomBoundary, tolerance.distanceEpsilon, exactWork);
        if (topOrientation == 2 || bottomOrientation == 2)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::NoProof);
        if (topOrientation == 3 || bottomOrientation == 3)
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::DegenerateBoundary);
        if (topOrientation == 0 || bottomOrientation == 0)
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::DegenerateBoundary);
        if (topOrientation != bottomOrientation)
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::OppositeWinding);

        const auto sourceIndex = [count, topOrientation](std::size_t normalizedDirectionIndex) {
            return topOrientation > 0 ? normalizedDirectionIndex : count - 1 - normalizedDirectionIndex;
        };
        std::size_t offset = 0;
        for (std::size_t i = 0; i < count; ++i)
        {
            if (!Charge(budget))
                return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            const auto& candidate = input.topBoundary[sourceIndex(i)];
            const auto& current = input.topBoundary[sourceIndex(offset)];
            if (candidate.x < current.x || (candidate.x == current.x && candidate.y < current.y)) offset = i;
        }
        std::vector<SCPoint2d> top;
        std::vector<SCPoint2d> bottom;
        std::vector<double> topZ;
        std::vector<double> bottomZ;
        top.reserve(count); bottom.reserve(count); topZ.reserve(count); bottomZ.reserve(count);
        for (std::size_t i = 0; i < count; ++i)
        {
            if (!Charge(budget, 4))
                return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            const std::size_t sourceOrdinal = i >= count - offset ? i - (count - offset) : offset + i;
            const std::size_t source = sourceIndex(sourceOrdinal);
            top.push_back(input.topBoundary[source]);
            bottom.push_back(input.bottomBoundary[source]);
            topZ.push_back(input.topElevations[source]);
            bottomZ.push_back(input.bottomElevations[source]);
        }

        SCPolygon2d topPolygon(SCPolyline2d(top, SCPolylineClosure::Closed));
        SCPolygon2d bottomPolygon(SCPolyline2d(bottom, SCPolylineClosure::Closed));
        bool triangulationBudgetExceeded = false;
        auto topTriangles = Detail::TriangulateWithBudget(topPolygon, tolerance.distanceEpsilon,
                                                          budget, triangulationBudgetExceeded);
        if (!topTriangles)
            return Failure(SCPairedPolygonMeshState::Unknown, triangulationBudgetExceeded
                ? SCPairedPolygonMeshFailure::WorkBudgetExceeded : SCPairedPolygonMeshFailure::CapTriangulationFailed);
        auto bottomTriangles = Detail::TriangulateWithBudget(bottomPolygon, tolerance.distanceEpsilon,
                                                             budget, triangulationBudgetExceeded);
        if (!bottomTriangles)
            return Failure(SCPairedPolygonMeshState::Unknown, triangulationBudgetExceeded
                ? SCPairedPolygonMeshFailure::WorkBudgetExceeded : SCPairedPolygonMeshFailure::CapTriangulationFailed);

        std::vector<Point3> vertices;
        if (count > std::numeric_limits<std::size_t>::max() / 2)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::Unrepresentable);
        vertices.reserve(count * 2);
        for (std::size_t i = 0; i < count; ++i)
        {
            if (!Charge(budget)) return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            vertices.emplace_back(bottom[i].x, bottom[i].y, bottomZ[i]);
        }
        for (std::size_t i = 0; i < count; ++i)
        {
            if (!Charge(budget)) return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            vertices.emplace_back(top[i].x, top[i].y, topZ[i]);
        }
        std::vector<TriangleMesh::TriangleIndices> triangles;
        if (count > std::numeric_limits<std::size_t>::max() / 4)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::Unrepresentable);
        const std::size_t triangleCount = topTriangles->size() + bottomTriangles->size() + count * 2;
        triangles.reserve(triangleCount);
        const auto bottomIndex = [](std::size_t i) { return i; };
        const auto topIndex = [count](std::size_t i) { return count + i; };
        for (const auto& tri : *bottomTriangles)
        {
            if (!Charge(budget)) return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            triangles.push_back({bottomIndex(tri.indices[2]), bottomIndex(tri.indices[1]), bottomIndex(tri.indices[0])});
        }
        for (const auto& tri : *topTriangles)
        {
            if (!Charge(budget)) return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            triangles.push_back({topIndex(tri.indices[0]), topIndex(tri.indices[1]), topIndex(tri.indices[2])});
        }
        for (std::size_t i = 0; i < count; ++i)
        {
            if (!Charge(budget, 2)) return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            const std::size_t j = (i + 1) % count;
            triangles.push_back({bottomIndex(i), bottomIndex(j), topIndex(j)});
            triangles.push_back({bottomIndex(i), topIndex(j), topIndex(i)});
        }

        TriangleMesh mesh(std::move(vertices), std::move(triangles));
        for (const auto& tri : mesh.Triangles())
        {
            if (!Charge(budget, 2))
                return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
            if (ExactTriangleDegenerate(mesh, tri, tolerance.distanceEpsilon, exactWork))
                return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::DegenerateFace);
        }
        const auto topology = Detail::ValidateClosedOrientedConnectedMeshWithBudget(mesh, budget);
        if (topology == Detail::BudgetedMeshTopologyState::BudgetExceeded)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
        if (topology != Detail::BudgetedMeshTopologyState::Valid)
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::InvalidMeshTopology);

        for (std::size_t i = 0; i < mesh.TriangleCount(); ++i)
            for (std::size_t j = i + 1; j < mesh.TriangleCount(); ++j)
            {
                if (!Charge(budget, 2)) return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
                const TrianglePairState pairState =
                    CheckTrianglePairDisjoint(mesh, mesh.Triangles()[i], mesh.Triangles()[j], exactWork);
                if (pairState == TrianglePairState::UnexpectedContact)
                    return Failure(SCPairedPolygonMeshState::InvalidInput,
                                   SCPairedPolygonMeshFailure::SelfIntersectingSolid);
                if (pairState == TrianglePairState::Unknown)
                    return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::NoProof);
            }

        const ExactPoint3 reference = ExactPoint(mesh.Vertices()[bottomIndex(0)], exactWork);
        Exact::Rat volume6 = ExactMeshVolume6(mesh, reference, exactWork);
        if (volume6.Zero())
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::DegenerateSolid);
        if (volume6.numerator.sign < 0)
        {
            for (auto& tri : mesh.Triangles()) std::swap(tri[1], tri[2]);
            volume6 = ExactMeshVolume6(mesh, reference, exactWork);
        }
        if (volume6.Zero() || volume6.numerator.sign < 0)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::NoProof);
        const auto finalTopology = Detail::ValidateClosedOrientedConnectedMeshWithBudget(mesh, budget);
        if (finalTopology == Detail::BudgetedMeshTopologyState::BudgetExceeded)
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
        if (finalTopology != Detail::BudgetedMeshTopologyState::Valid)
            return Failure(SCPairedPolygonMeshState::InvalidInput, SCPairedPolygonMeshFailure::InvalidMeshTopology);

        SCPairedPolygonMeshResult3d result;
        result.state = SCPairedPolygonMeshState::HasResult;
        result.failure = SCPairedPolygonMeshFailure::None;
        result.payloadValid = true;
        result.mesh = std::move(mesh);
        return result;
        }
        catch (const Exact::BudgetExhausted&)
        {
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::WorkBudgetExceeded);
        }
        catch (const Exact::ProofUnavailable&)
        {
            return Failure(SCPairedPolygonMeshState::Unknown, SCPairedPolygonMeshFailure::NoProof);
        }
    }
}
