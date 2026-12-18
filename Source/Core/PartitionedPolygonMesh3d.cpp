#include "Core/PartitionedPolygonMesh3d.h"
#if defined(SCGEOMETRY_ENABLE_TEST_ACCESS)
#include "Detail/PartitionedPolygonMeshTestAccess.h"
#endif

#include <algorithm>
#include <array>
#include <bit>
#include <cfenv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numeric>
#include <new>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

#include "../Brep/MeshGeometryBudget.h"
#include "../Brep/MeshOpsBudget.h"
#include "Detail/CurveRegionNumerics.h"
#include "Detail/TriangulationBudget.h"
#include "Geometry2d/SCPolyline2d.h"
#include "Geometry2d/SCPolygon2d.h"
#include "../Detail/GeometryWorkBudget.h"

#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86_FP)
#include <xmmintrin.h>
#endif

namespace Geometry
{
    namespace Exact = Detail::CurveRegionNumerics;
    namespace
    {
        using Rat = Exact::Rat;
        using P2 = std::array<Rat, 2>;
        using MeshTri = TriangleMesh::TriangleIndices;

        SCPartitionedPolygonMeshResult3d Failure(SCPartitionedPolygonMeshState state,
                                                   SCPartitionedPolygonMeshFailure failure)
        {
            SCPartitionedPolygonMeshResult3d result;
            result.state = state;
            result.failure = failure;
            return result;
        }

        SCPartitionedPolygonMeshResult3d Invalid(SCPartitionedPolygonMeshFailure failure)
        {
            return Failure(SCPartitionedPolygonMeshState::InvalidInput, failure);
        }

        SCPartitionedPolygonMeshResult3d Unknown(SCPartitionedPolygonMeshFailure failure)
        {
            return Failure(SCPartitionedPolygonMeshState::Unknown, failure);
        }

        SCPartitionedPolygonMeshResult3d ValidatePartitionedMeshVolume(
            const TriangleMesh& mesh, Detail::GeometryWorkBudget& budget)
        {
            const auto volume = Detail::ValidateMeshSignedVolumeWithBudget(mesh, budget);
            if (volume == Detail::BudgetedMeshGeometryState::BudgetExceeded)
                return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
            if (volume == Detail::BudgetedMeshGeometryState::NoProof)
                return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
            if (volume == Detail::BudgetedMeshGeometryState::DegenerateSolid)
                return Invalid(SCPartitionedPolygonMeshFailure::DegenerateSolid);
            if (volume == Detail::BudgetedMeshGeometryState::NegativeVolume)
                return Invalid(SCPartitionedPolygonMeshFailure::InvalidMeshTopology);
            return Failure(SCPartitionedPolygonMeshState::HasResult, SCPartitionedPolygonMeshFailure::None);
        }

        SCPartitionedPolygonMeshResult3d ValidateFinalPartitionedMesh(
            const TriangleMesh& mesh, double distanceEpsilon, Detail::GeometryWorkBudget& budget)
        {
            const auto triangleState = Detail::ValidateMeshTriangleGeometryWithBudget(
                mesh, distanceEpsilon, budget);
            if (triangleState == Detail::BudgetedMeshGeometryState::BudgetExceeded)
                return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
            if (triangleState == Detail::BudgetedMeshGeometryState::NoProof)
                return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
            if (triangleState != Detail::BudgetedMeshGeometryState::Valid)
                return Invalid(SCPartitionedPolygonMeshFailure::DegenerateFace);

            const auto topology = Detail::ValidateClosedOrientedConnectedMeshWithBudget(mesh, budget);
            if (topology == Detail::BudgetedMeshTopologyState::BudgetExceeded)
                return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
            if (topology == Detail::BudgetedMeshTopologyState::Disconnected)
                return Invalid(SCPartitionedPolygonMeshFailure::DisconnectedSolid);
            if (topology != Detail::BudgetedMeshTopologyState::Valid)
                return Invalid(SCPartitionedPolygonMeshFailure::InvalidMeshTopology);

            const auto intersections = Detail::ValidateMeshSelfIntersectionsWithBudget(mesh, budget);
            if (intersections == Detail::BudgetedMeshGeometryState::BudgetExceeded)
                return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
            if (intersections == Detail::BudgetedMeshGeometryState::NoProof)
                return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
            if (intersections != Detail::BudgetedMeshGeometryState::Valid)
                return Invalid(SCPartitionedPolygonMeshFailure::SelfIntersectingSolid);

            return ValidatePartitionedMeshVolume(mesh, budget);
        }

        bool FloatingEnvironmentSupported()
        {
            if (!std::numeric_limits<double>::is_iec559 || std::numeric_limits<double>::radix != 2 ||
                std::numeric_limits<double>::digits != 53 || std::fegetround() != FE_TONEAREST)
                return false;
#if defined(__SSE__) || defined(_M_X64) || defined(_M_IX86_FP)
            constexpr unsigned int ftz = 1u << 15;
            constexpr unsigned int daz = 1u << 6;
            constexpr unsigned int rounding = 3u << 13;
            return (_mm_getcsr() & (ftz | daz | rounding)) == 0;
#else
            return false;
#endif
        }

        Rat AddRat(const Rat& a, const Rat& b, Exact::WorkBudget& w) { w.Spend(); return Exact::Add(a, b, w); }
        Rat Sub(const Rat& a, const Rat& b, Exact::WorkBudget& w) { w.Spend(); return Exact::Subtract(a, b, w); }
        Rat Mul(const Rat& a, const Rat& b, Exact::WorkBudget& w) { w.Spend(); return Exact::Multiply(a, b, w); }
        Rat Div(const Rat& a, const Rat& b, Exact::WorkBudget& w) { w.Spend(); return Exact::Divide(a, b, w); }
        int Cmp(const Rat& a, const Rat& b, Exact::WorkBudget& w) { w.Spend(); return Exact::Compare(a, b, w); }
        Rat Copy(const Rat& a, Exact::WorkBudget& w) { w.Spend(Exact::CopyCost(a)); return a; }
        Rat Abs(const Rat& a, Exact::WorkBudget& w) { auto r = Copy(a, w); if (r.numerator.sign < 0) r = Exact::Negate(std::move(r)); return r; }
        P2 Point(const SCPoint2d& p, Exact::WorkBudget& w) { return {Exact::FromDouble(p.x, w), Exact::FromDouble(p.y, w)}; }

        Rat Orient(const P2& a, const P2& b, const P2& c, Exact::WorkBudget& w)
        {
            w.Spend();
            return Sub(Mul(Sub(b[0], a[0], w), Sub(c[1], a[1], w), w),
                       Mul(Sub(b[1], a[1], w), Sub(c[0], a[0], w), w), w);
        }

        bool Between(const Rat& v, const Rat& a, const Rat& b, Exact::WorkBudget& w)
        {
            if (Cmp(a, b, w) <= 0) return Cmp(v, a, w) >= 0 && Cmp(v, b, w) <= 0;
            return Cmp(v, b, w) >= 0 && Cmp(v, a, w) <= 0;
        }

        bool OnSegment(const P2& a, const P2& b, const P2& p, Exact::WorkBudget& w)
        {
            return Orient(a, b, p, w).Zero() && Between(p[0], a[0], b[0], w) && Between(p[1], a[1], b[1], w);
        }

        int Sign(const Rat& r) { return r.numerator.sign; }

        enum class SegRel { Disjoint, Touch, Cross, Overlap };
        SegRel SegmentRelation(const P2& a, const P2& b, const P2& c, const P2& d, Exact::WorkBudget& w)
        {
            const int abC = Sign(Orient(a, b, c, w)), abD = Sign(Orient(a, b, d, w));
            const int cdA = Sign(Orient(c, d, a, w)), cdB = Sign(Orient(c, d, b, w));
            if (abC == 0 && abD == 0 && cdA == 0 && cdB == 0)
            {
                const Rat dx = Abs(Sub(b[0], a[0], w), w), dy = Abs(Sub(b[1], a[1], w), w);
                const std::size_t axis = Cmp(dx, dy, w) >= 0 ? 0 : 1;
                const Rat* lowA = Cmp(a[axis], b[axis], w) <= 0 ? &a[axis] : &b[axis];
                const Rat* highA = Cmp(a[axis], b[axis], w) <= 0 ? &b[axis] : &a[axis];
                const Rat* lowB = Cmp(c[axis], d[axis], w) <= 0 ? &c[axis] : &d[axis];
                const Rat* highB = Cmp(c[axis], d[axis], w) <= 0 ? &d[axis] : &c[axis];
                const Rat* low = Cmp(*lowA, *lowB, w) >= 0 ? lowA : lowB;
                const Rat* high = Cmp(*highA, *highB, w) <= 0 ? highA : highB;
                const int order = Cmp(*low, *high, w);
                return order < 0 ? SegRel::Overlap : order == 0 ? SegRel::Touch : SegRel::Disjoint;
            }
            if (abC * abD < 0 && cdA * cdB < 0) return SegRel::Cross;
            if ((abC == 0 && OnSegment(a, b, c, w)) || (abD == 0 && OnSegment(a, b, d, w)) ||
                (cdA == 0 && OnSegment(c, d, a, w)) || (cdB == 0 && OnSegment(c, d, b, w)))
                return SegRel::Touch;
            return SegRel::Disjoint;
        }

        double RoundToDouble(const Rat& value, Exact::WorkBudget& w)
        {
            const auto bracket = Exact::Bracket(value, w);
            if (bracket.exact) return bracket.lower;
            const Rat midpoint = Exact::Midpoint(Exact::FromDouble(bracket.lower, w),
                                                  Exact::FromDouble(bracket.upper, w), w);
            const int side = Cmp(value, midpoint, w);
            if (side < 0) return bracket.lower;
            if (side > 0) return bracket.upper;
            const auto lowerBits = std::bit_cast<std::uint64_t>(bracket.lower);
            return (lowerBits & 1u) == 0 ? bracket.lower : bracket.upper;
        }

        struct RingCheck { int orientation{}; bool shortEdge{}; bool uncertain{}; bool selfIntersects{}; };
        RingCheck CheckRing(const std::vector<std::size_t>& ring, const std::vector<SCPoint2d>& points,
                            double epsilon, Exact::WorkBudget& w)
        {
            RingCheck result;
            std::vector<P2> p; p.reserve(ring.size());
            for (const auto i : ring) p.push_back(Point(points[i], w));
            const Rat eps = Exact::FromDouble(epsilon, w), eps2 = Mul(eps, eps, w);
            Rat twiceArea{};
            Rat perimeterLower{}, perimeterUpper{};
            for (std::size_t i = 0; i < p.size(); ++i)
            {
                w.Spend();
                const std::size_t j = (i + 1) % p.size();
                const Rat dx = Sub(p[j][0], p[i][0], w), dy = Sub(p[j][1], p[i][1], w);
                const Rat len2 = AddRat(Mul(dx, dx, w), Mul(dy, dy, w), w);
                if (Cmp(len2, eps2, w) <= 0) result.shortEdge = true;
                const Rat ax = Abs(dx, w), ay = Abs(dy, w);
                perimeterLower = AddRat(perimeterLower, Cmp(ax, ay, w) >= 0 ? ax : ay, w);
                perimeterUpper = AddRat(perimeterUpper, AddRat(ax, ay, w), w);
                twiceArea = AddRat(twiceArea, Sub(Mul(p[i][0], p[j][1], w), Mul(p[i][1], p[j][0], w), w), w);
                for (std::size_t k = i + 1; k < p.size(); ++k)
                {
                    w.Spend();
                    const std::size_t l = (k + 1) % p.size();
                    const bool adjacent = (j == k || l == i);
                    const auto relation = SegmentRelation(p[i], p[j], p[k], p[l], w);
                    if (adjacent)
                    {
                        if (relation == SegRel::Cross || relation == SegRel::Overlap)
                            result.selfIntersects = true;
                        else if (relation == SegRel::Touch)
                        {
                            // Adjacent edges may meet only at their common indexed endpoint.
                            const P2& shared = j == k ? p[j] : p[i];
                            if (!OnSegment(p[i], p[j], shared, w) || !OnSegment(p[k], p[l], shared, w))
                                result.selfIntersects = true;
                        }
                    }
                    else if (relation != SegRel::Disjoint) result.selfIntersects = true;
                }
            }
            if (twiceArea.Zero()) { result.orientation = 0; return result; }
            const Rat area = Abs(twiceArea, w);
            const Rat lower = Mul(Mul(Exact::Integer(2), eps, w), perimeterLower, w);
            const Rat upper = Mul(Mul(Exact::Integer(2), eps, w), perimeterUpper, w);
            if (Cmp(area, lower, w) <= 0) result.orientation = 0;
            else if (Cmp(area, upper, w) <= 0) result.uncertain = true;
            else result.orientation = twiceArea.numerator.sign;
            return result;
        }

        enum class PointLocation { Outside, Boundary, Inside };
        PointLocation Locate(const P2& p, const std::vector<std::size_t>& ring,
                             const std::vector<SCPoint2d>& vertices, Exact::WorkBudget& w)
        {
            bool inside = false;
            for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++)
            {
                w.Spend();
                const P2 a = Point(vertices[ring[j]], w), b = Point(vertices[ring[i]], w);
                if (OnSegment(a, b, p, w)) return PointLocation::Boundary;
                const int ay = Cmp(a[1], p[1], w), by = Cmp(b[1], p[1], w);
                if ((ay > 0) != (by > 0))
                {
                    const int orient = Sign(Orient(a, b, p, w));
                    if ((by > ay && orient > 0) || (by < ay && orient < 0)) inside = !inside;
                }
            }
            return inside ? PointLocation::Inside : PointLocation::Outside;
        }

        struct FaceWork
        {
            std::vector<std::size_t> original{};
            std::vector<double> originalTop{};
            std::vector<double> originalBottom{};
            struct Node
            {
                std::size_t planar{};
                double top{}, bottom{};
                Rat exactTop{}, exactBottom{};
                std::size_t topVertex{}, bottomVertex{};
            };
            std::vector<Node> nodes{};
            std::vector<SCTriangleIndex3> triangulation{};
        };

        struct EdgeUse { std::size_t face{}, from{}, to{}; };
        struct Line
        {
            Rat z0{}, z1{};
            std::size_t face{};
            bool top{};
        };
        struct EventSide { std::size_t face{}, topVertex{}, bottomVertex{}; Rat top{}, bottom{}; };
        struct Event { Rat t{}, x{}, y{}; std::size_t planar{}; std::vector<EventSide> sides{}; };
        struct EdgeWork
        {
            std::pair<std::size_t, std::size_t> key{};
            std::vector<EdgeUse> uses{};
            std::vector<Event> events{};
            std::vector<Line> lines{};
        };

        class DisjointSet
        {
        public:
            explicit DisjointSet(std::size_t count) : parent_(count) { std::iota(parent_.begin(), parent_.end(), 0); }
            std::size_t Find(std::size_t x) { while (parent_[x] != x) { parent_[x] = parent_[parent_[x]]; x = parent_[x]; } return x; }
            void Join(std::size_t a, std::size_t b) { a = Find(a); b = Find(b); if (a != b) parent_[std::max(a,b)] = std::min(a,b); }
        private:
            std::vector<std::size_t> parent_;
        };

        Rat LineAt(const Line& line, const Rat& t, Exact::WorkBudget& w)
        {
            return AddRat(line.z0, Mul(t, Sub(line.z1, line.z0, w), w), w);
        }

        bool SameRat(const Rat& a, const Rat& b, Exact::WorkBudget& w) { return Cmp(a, b, w) == 0; }

        bool WithinTolerance2(const Rat& x, const Rat& y, double storedX, double storedY,
                              double epsilon, Exact::WorkBudget& w)
        {
            const Rat dx = Sub(x, Exact::FromDouble(storedX, w), w);
            const Rat dy = Sub(y, Exact::FromDouble(storedY, w), w);
            const Rat distanceSquared = AddRat(Mul(dx, dx, w), Mul(dy, dy, w), w);
            const Rat eps = Exact::FromDouble(epsilon, w);
            return Cmp(distanceSquared, Mul(eps, eps, w), w) <= 0;
        }

        bool WithinTolerance3(const Rat& x, const Rat& y, const Rat& z,
                              double storedX, double storedY, double storedZ,
                              double epsilon, Exact::WorkBudget& w)
        {
            const Rat dx = Sub(x, Exact::FromDouble(storedX, w), w);
            const Rat dy = Sub(y, Exact::FromDouble(storedY, w), w);
            const Rat dz = Sub(z, Exact::FromDouble(storedZ, w), w);
            const Rat distanceSquared = AddRat(AddRat(Mul(dx, dx, w), Mul(dy, dy, w), w), Mul(dz, dz, w), w);
            const Rat eps = Exact::FromDouble(epsilon, w);
            return Cmp(distanceSquared, Mul(eps, eps, w), w) <= 0;
        }
        struct TempMesh
        {
            std::vector<SCPoint3d> vertices{};
            std::vector<MeshTri> top{}, bottom{}, outer{}, inner{};
        };
    }

#if defined(SCGEOMETRY_ENABLE_TEST_ACCESS)
    namespace Detail
    {
        SCPartitionedPolygonMeshResult3d ValidatePartitionedMeshForTest(
            const TriangleMesh& mesh, double distanceEpsilon, std::size_t maxWork)
        {
            try
            {
                GeometryWorkBudget budget(maxWork);
                auto result = ValidateFinalPartitionedMesh(mesh, distanceEpsilon, budget);
                if (result.state == SCPartitionedPolygonMeshState::HasResult)
                {
                    result.payloadValid = true;
                    result.mesh = mesh;
                }
                return result;
            }
            catch (const Exact::BudgetExhausted&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
            }
            catch (const Exact::ProofUnavailable&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
            }
            catch (const std::bad_alloc&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
            }
            catch (const std::length_error&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
            }
        }

        SCPartitionedPolygonMeshResult3d ValidatePartitionedMeshVolumeForTest(
            const TriangleMesh& mesh, std::size_t maxWork)
        {
            try
            {
                GeometryWorkBudget budget(maxWork);
                auto result = ValidatePartitionedMeshVolume(mesh, budget);
                if (result.state == SCPartitionedPolygonMeshState::HasResult)
                {
                    result.payloadValid = true;
                    result.mesh = mesh;
                }
                return result;
            }
            catch (const Exact::BudgetExhausted&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
            }
            catch (const Exact::ProofUnavailable&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
            }
            catch (const std::bad_alloc&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
            }
            catch (const std::length_error&)
            {
                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
            }
        }
    }
#endif

    SCPartitionedPolygonMeshResult3d BuildPartitionedPolygonTriangleMeshWithStatus(
        const SCPartitionedPolygonMeshInput3d& input, const SCGeometryTolerance3d& tolerance,
        std::size_t maxWork)
    {
        if (!tolerance.IsValid()) return Invalid(SCPartitionedPolygonMeshFailure::InvalidTolerance);
        if (maxWork == 0) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
        if (input.planarVertices.empty() || input.faces.empty()) return Invalid(SCPartitionedPolygonMeshFailure::EmptyInput);
        Detail::GeometryWorkBudget budget(maxWork);
        Exact::WorkBudget exactWork(budget);
        try
        {
            for (const auto& p : input.planarVertices)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                if (!p.IsValid()) return Invalid(SCPartitionedPolygonMeshFailure::NonFiniteInput);
            }
            for (const auto& f : input.faces)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                if (f.topElevations.size() != f.boundary.size() ||
                    f.bottomElevations.size() != f.boundary.size())
                    return Invalid(SCPartitionedPolygonMeshFailure::InvalidElevationCount);
                for (const double z : f.topElevations)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (!std::isfinite(z)) return Invalid(SCPartitionedPolygonMeshFailure::NonFiniteInput);
                }
                for (const double z : f.bottomElevations)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (!std::isfinite(z)) return Invalid(SCPartitionedPolygonMeshFailure::NonFiniteInput);
                }
            }

            std::vector<std::size_t> oldOrder(input.planarVertices.size());
            for (std::size_t i = 0; i < oldOrder.size(); ++i)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                oldOrder[i] = i;
            }
            std::sort(oldOrder.begin(), oldOrder.end(), [&](std::size_t a, std::size_t b) {
                if (!budget.Consume()) throw Exact::BudgetExhausted{};
                const auto& p = input.planarVertices[a]; const auto& q = input.planarVertices[b];
                if (p.x != q.x) return p.x < q.x;
                if (p.y != q.y) return p.y < q.y;
                return a < b;
            });
            std::vector<SCPoint2d> points;
            std::vector<std::size_t> remap(input.planarVertices.size());
            points.reserve(oldOrder.size());
            bool duplicatePlanarVertex = false;
            for (std::size_t i = 0; i < oldOrder.size(); ++i)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                const auto& p = input.planarVertices[oldOrder[i]];
                if (i && p.x == points.back().x && p.y == points.back().y)
                    duplicatePlanarVertex = true;
                remap[oldOrder[i]] = i;
                points.push_back(p);
            }
            std::vector<bool> referenced(points.size(), false);
            for (const auto& sourceFace : input.faces)
                for (const auto old : sourceFace.boundary)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (old >= remap.size()) return Invalid(SCPartitionedPolygonMeshFailure::InvalidIndex);
                    referenced[remap[old]] = true;
                }
            if (duplicatePlanarVertex) return Invalid(SCPartitionedPolygonMeshFailure::DuplicatePlanarVertex);
            for (std::size_t i = 0; i < referenced.size(); ++i)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                if (!referenced[i]) return Invalid(SCPartitionedPolygonMeshFailure::UnusedPlanarVertex);
            }
            for (const auto& sourceFace : input.faces)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                if (sourceFace.boundary.size() < 3) return Invalid(SCPartitionedPolygonMeshFailure::InvalidBoundary);
                std::set<std::size_t> uniqueBoundary;
                for (const auto old : sourceFace.boundary)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (!uniqueBoundary.insert(remap[old]).second)
                        return Invalid(SCPartitionedPolygonMeshFailure::InvalidBoundary);
                }
            }
            if (!FloatingEnvironmentSupported()) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
            std::vector<std::vector<std::array<double, 4>>> prekeys(input.faces.size());
            for (std::size_t fi = 0; fi < input.faces.size(); ++fi)
            {
                const auto& src = input.faces[fi];
                const std::size_t count = src.boundary.size();
                std::size_t start = 0;
                for (std::size_t i = 1; i < count; ++i)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    const auto& a = points[remap[src.boundary[i]]];
                    const auto& b = points[remap[src.boundary[start]]];
                    if (a.x < b.x || (a.x == b.x && a.y < b.y)) start = i;
                }
                std::vector<std::array<double, 4>> forward, reverse;
                forward.reserve(count); reverse.reserve(count);
                for (std::size_t k = 0; k < count; ++k)
                {
                    if (!budget.Consume(2)) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    const std::size_t fiIndex = (start + k) % count;
                    const std::size_t riIndex = (start + count - k) % count;
                    const auto makeTuple = [&](std::size_t i) {
                        const auto& xy = points[remap[src.boundary[i]]];
                        return std::array<double, 4>{xy.x, xy.y, src.topElevations[i], src.bottomElevations[i]};
                    };
                    forward.push_back(makeTuple(fiIndex)); reverse.push_back(makeTuple(riIndex));
                }
                bool useForward = false;
                for (std::size_t i = 0; i < count; ++i)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (forward[i] == reverse[i]) continue;
                    useForward = std::lexicographical_compare(forward[i].begin(), forward[i].end(),
                                                              reverse[i].begin(), reverse[i].end());
                    break;
                }
                prekeys[fi] = useForward ? std::move(forward) : std::move(reverse);
            }
            std::vector<std::size_t> faceOrder(input.faces.size());
            for (std::size_t i = 0; i < faceOrder.size(); ++i)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                faceOrder[i] = i;
            }
            std::sort(faceOrder.begin(), faceOrder.end(), [&](std::size_t a, std::size_t b) {
                if (!budget.Consume()) throw Exact::BudgetExhausted{};
                const auto& ka = prekeys[a]; const auto& kb = prekeys[b];
                for (std::size_t i = 0; i < std::min(ka.size(), kb.size()); ++i)
                {
                    if (!budget.Consume()) throw Exact::BudgetExhausted{};
                    if (ka[i] < kb[i]) return true;
                    if (kb[i] < ka[i]) return false;
                }
                return ka.size() < kb.size();
            });
            std::vector<FaceWork> faces(input.faces.size());
            for (std::size_t fi = 0; fi < input.faces.size(); ++fi)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                const auto& src = input.faces[faceOrder[fi]];
                if (src.boundary.size() < 3) return Invalid(SCPartitionedPolygonMeshFailure::InvalidBoundary);
                auto& face = faces[fi];
                face.original.reserve(src.boundary.size());
                face.originalTop = src.topElevations;
                face.originalBottom = src.bottomElevations;
                std::set<std::size_t> unique;
                for (const auto old : src.boundary)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (old >= remap.size()) return Invalid(SCPartitionedPolygonMeshFailure::InvalidIndex);
                    const auto index = remap[old];
                    if (!unique.insert(index).second) return Invalid(SCPartitionedPolygonMeshFailure::InvalidBoundary);
                    face.original.push_back(index);
                }
                const auto ring = CheckRing(face.original, points, tolerance.distanceEpsilon, exactWork);
                if (ring.shortEdge || ring.orientation == 0)
                    return Invalid(SCPartitionedPolygonMeshFailure::DegenerateBoundary);
                if (ring.selfIntersects) return Invalid(SCPartitionedPolygonMeshFailure::SelfIntersectingBoundary);
                if (ring.uncertain) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                for (std::size_t i = 0; i < face.original.size(); ++i)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (!(face.originalTop[i] > face.originalBottom[i]))
                        return Invalid(SCPartitionedPolygonMeshFailure::TopBottomIntersection);
                }
                if (ring.orientation < 0)
                {
                    std::reverse(face.original.begin(), face.original.end());
                    std::reverse(face.originalTop.begin(), face.originalTop.end());
                    std::reverse(face.originalBottom.begin(), face.originalBottom.end());
                }
                const auto minIt = std::min_element(face.original.begin(), face.original.end());
                const auto offset = static_cast<std::size_t>(minIt - face.original.begin());
                std::rotate(face.original.begin(), face.original.begin() + static_cast<std::ptrdiff_t>(offset), face.original.end());
                std::rotate(face.originalTop.begin(), face.originalTop.begin() + static_cast<std::ptrdiff_t>(offset), face.originalTop.end());
                std::rotate(face.originalBottom.begin(), face.originalBottom.begin() + static_cast<std::ptrdiff_t>(offset), face.originalBottom.end());
            }
            const auto faceLess = [&](const FaceWork& a, const FaceWork& b) {
                if (!budget.Consume()) throw Exact::BudgetExhausted{};
                for (std::size_t i = 0; i < std::min(a.original.size(), b.original.size()); ++i)
                {
                    if (!budget.Consume()) throw Exact::BudgetExhausted{};
                    const auto& pa = points[a.original[i]]; const auto& pb = points[b.original[i]];
                    if (pa.x != pb.x) return pa.x < pb.x;
                    if (pa.y != pb.y) return pa.y < pb.y;
                    if (a.originalTop[i] != b.originalTop[i]) return a.originalTop[i] < b.originalTop[i];
                    if (a.originalBottom[i] != b.originalBottom[i]) return a.originalBottom[i] < b.originalBottom[i];
                }
                return a.original.size() < b.original.size();
            };
            std::sort(faces.begin(), faces.end(), faceLess);

            std::map<std::pair<std::size_t, std::size_t>, std::vector<EdgeUse>> edges;
            for (std::size_t fi = 0; fi < faces.size(); ++fi)
                for (std::size_t i = 0; i < faces[fi].original.size(); ++i)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    const auto a = faces[fi].original[i];
                    const auto b = faces[fi].original[(i + 1) % faces[fi].original.size()];
                    edges[{std::min(a, b), std::max(a, b)}].push_back({fi, a, b});
                }
            std::vector<std::vector<std::size_t>> faceNeighbors(faces.size());
            std::vector<EdgeWork> edgeList;
            std::vector<std::pair<std::size_t, std::size_t>> boundaryDirected;
            for (const auto& [key, uses] : edges)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                if (uses.size() > 2) return Invalid(SCPartitionedPolygonMeshFailure::NonManifoldPartition);
                if (uses.size() == 1) boundaryDirected.emplace_back(uses[0].from, uses[0].to);
                else
                {
                    if (uses[0].from == uses[1].from)
                        return Invalid(SCPartitionedPolygonMeshFailure::InvalidSharedEdgeOrientation);
                    faceNeighbors[uses[0].face].push_back(uses[1].face);
                    faceNeighbors[uses[1].face].push_back(uses[0].face);
                }
                edgeList.push_back({key, uses, {}, {}});
            }
            // 相邻面边只允许拓扑声明的共边或共端点；禁止交叉、T 接触和局部重叠。
            for (std::size_t fa = 0; fa < faces.size(); ++fa)
                for (std::size_t fb = fa + 1; fb < faces.size(); ++fb)
                {
                    for (std::size_t ia = 0; ia < faces[fa].original.size(); ++ia)
                        for (std::size_t ib = 0; ib < faces[fb].original.size(); ++ib)
                        {
                            if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                            const auto a0 = faces[fa].original[ia], a1 = faces[fa].original[(ia + 1) % faces[fa].original.size()];
                            const auto b0 = faces[fb].original[ib], b1 = faces[fb].original[(ib + 1) % faces[fb].original.size()];
                            const auto relation = SegmentRelation(Point(points[a0], exactWork), Point(points[a1], exactWork),
                                                                 Point(points[b0], exactWork), Point(points[b1], exactWork), exactWork);
                            const bool sameEdge = (a0 == b0 && a1 == b1) || (a0 == b1 && a1 == b0);
                            const bool sharedNode = a0 == b0 || a0 == b1 || a1 == b0 || a1 == b1;
                            if (relation == SegRel::Cross || (relation == SegRel::Overlap && !sameEdge) ||
                                (relation == SegRel::Touch && !sharedNode))
                                return Invalid(SCPartitionedPolygonMeshFailure::InvalidPartitionTopology);
                        }
                    for (const auto v : faces[fa].original)
                    {
                        const auto where = Locate(Point(points[v], exactWork), faces[fb].original, points, exactWork);
                        if (where == PointLocation::Inside)
                            return Invalid(SCPartitionedPolygonMeshFailure::OverlappingPartitionFaces);
                    }
                    for (const auto v : faces[fb].original)
                    {
                        const auto where = Locate(Point(points[v], exactWork), faces[fa].original, points, exactWork);
                        if (where == PointLocation::Inside)
                            return Invalid(SCPartitionedPolygonMeshFailure::OverlappingPartitionFaces);
                    }
                }

            // 先分类边交叉、T 接触和面重叠，再报告剩余的孤立面邻接分量。
            std::vector<bool> faceSeen(faces.size(), false);
            std::vector<std::size_t> faceStack{0}; faceSeen[0] = true;
            while (!faceStack.empty())
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                const auto f = faceStack.back(); faceStack.pop_back();
                for (const auto n : faceNeighbors[f])
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (!faceSeen[n]) { faceSeen[n] = true; faceStack.push_back(n); }
                }
            }
            if (std::find(faceSeen.begin(), faceSeen.end(), false) != faceSeen.end())
                return Invalid(SCPartitionedPolygonMeshFailure::InvalidPartitionTopology);

            std::map<std::size_t, std::size_t> nextBoundary;
            for (const auto& e : boundaryDirected)
            {
                if (!nextBoundary.emplace(e.first, e.second).second)
                    return Invalid(SCPartitionedPolygonMeshFailure::IncompleteOuterCoverage);
            }
            if (boundaryDirected.size() < 3 || nextBoundary.size() != boundaryDirected.size())
                return Invalid(SCPartitionedPolygonMeshFailure::IncompleteOuterCoverage);
            std::size_t start = nextBoundary.begin()->first, current = start;
            std::set<std::pair<std::size_t, std::size_t>> visitedBoundary;
            do
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                const auto it = nextBoundary.find(current);
                if (it == nextBoundary.end() || !visitedBoundary.emplace(current, it->second).second)
                    return Invalid(SCPartitionedPolygonMeshFailure::IncompleteOuterCoverage);
                current = it->second;
            } while (current != start && visitedBoundary.size() <= boundaryDirected.size());
            if (current != start || visitedBoundary.size() != boundaryDirected.size())
                return Invalid(SCPartitionedPolygonMeshFailure::IncompleteOuterCoverage);

            // 为每条内部边构造截面线 arrangement；相交参数同时细分两侧盖面边界。
            const Rat zero = Exact::Integer(0), one = Exact::Integer(1);
            for (auto& edge : edgeList)
            {
                if (edge.uses.size() != 2) continue;
                const auto nodeLow = edge.key.first, nodeHigh = edge.key.second;
                for (const auto& use : edge.uses)
                {
                    const auto& face = faces[use.face];
                    auto elevation = [&](std::size_t node, bool top) {
                        for (std::size_t i = 0; i < face.original.size(); ++i)
                            if (face.original[i] == node) return top ? face.originalTop[i] : face.originalBottom[i];
                        return 0.0;
                    };
                    edge.lines.push_back({Exact::FromDouble(elevation(nodeLow, true), exactWork),
                                          Exact::FromDouble(elevation(nodeHigh, true), exactWork), use.face, true});
                    edge.lines.push_back({Exact::FromDouble(elevation(nodeLow, false), exactWork),
                                          Exact::FromDouble(elevation(nodeHigh, false), exactWork), use.face, false});
                }
                std::vector<Rat> ts{zero, one};
                for (std::size_t i = 0; i < edge.lines.size(); ++i)
                    for (std::size_t j = i + 1; j < edge.lines.size(); ++j)
                    {
                        if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                        const auto& a = edge.lines[i]; const auto& b = edge.lines[j];
                        const Rat slopeA = Sub(a.z1, a.z0, exactWork), slopeB = Sub(b.z1, b.z0, exactWork);
                        const Rat denominator = Sub(slopeA, slopeB, exactWork);
                        const Rat numerator = Sub(b.z0, a.z0, exactWork);
                        if (denominator.Zero())
                        {
                            if (numerator.Zero() && a.face != b.face && a.top != b.top)
                                return Invalid(SCPartitionedPolygonMeshFailure::DegenerateInterface);
                            continue;
                        }
                        const Rat t = Div(numerator, denominator, exactWork);
                        if (Cmp(t, zero, exactWork) < 0 || Cmp(t, one, exactWork) > 0) continue;
                        if (a.face != b.face && a.top != b.top)
                            return Invalid(SCPartitionedPolygonMeshFailure::DegenerateInterface);
                        ts.push_back(t);
                    }
                std::sort(ts.begin(), ts.end(), [&](const Rat& a, const Rat& b) { return Cmp(a, b, exactWork) < 0; });
                ts.erase(std::unique(ts.begin(), ts.end(), [&](const Rat& a, const Rat& b) { return SameRat(a, b, exactWork); }), ts.end());
                for (const auto& t : ts)
                {
                    Event event; event.t = Copy(t, exactWork);
                    if (SameRat(t, zero, exactWork))
                    {
                        event.planar = nodeLow;
                        const P2 p = Point(points[nodeLow], exactWork);
                        event.x = Copy(p[0], exactWork); event.y = Copy(p[1], exactWork);
                    }
                    else if (SameRat(t, one, exactWork))
                    {
                        event.planar = nodeHigh;
                        const P2 p = Point(points[nodeHigh], exactWork);
                        event.x = Copy(p[0], exactWork); event.y = Copy(p[1], exactWork);
                    }
                    else
                    {
                        const P2 a = Point(points[nodeLow], exactWork), b = Point(points[nodeHigh], exactWork);
                        const Rat x = AddRat(a[0], Mul(t, Sub(b[0], a[0], exactWork), exactWork), exactWork);
                        const Rat y = AddRat(a[1], Mul(t, Sub(b[1], a[1], exactWork), exactWork), exactWork);
                        event.x = Copy(x, exactWork); event.y = Copy(y, exactWork);
                        const double roundedX = RoundToDouble(x, exactWork);
                        const double roundedY = RoundToDouble(y, exactWork);
                        if (!WithinTolerance2(x, y, roundedX, roundedY, tolerance.distanceEpsilon, exactWork))
                            return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                        SCPoint2d p(roundedX, roundedY);
                        if (!p.IsValid() || (p.x == points[nodeLow].x && p.y == points[nodeLow].y) ||
                            (p.x == points[nodeHigh].x && p.y == points[nodeHigh].y))
                            return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                        for (const auto& existing : points)
                        {
                            if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                            if (existing.x == p.x && existing.y == p.y)
                                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                        }
                        event.planar = points.size(); points.push_back(p);
                    }
                    for (const auto& line : edge.lines)
                        if (std::none_of(event.sides.begin(), event.sides.end(), [&](const EventSide& side) { return side.face == line.face; }))
                        {
                            const auto topLine = std::find_if(edge.lines.begin(), edge.lines.end(), [&](const Line& q) { return q.face == line.face && q.top; });
                            const auto bottomLine = std::find_if(edge.lines.begin(), edge.lines.end(), [&](const Line& q) { return q.face == line.face && !q.top; });
                            event.sides.push_back({line.face, 0, 0, LineAt(*topLine, t, exactWork), LineAt(*bottomLine, t, exactWork)});
                        }
                    edge.events.push_back(std::move(event));
                }
            }
            std::size_t vertexCount = 0;
            for (std::size_t fi = 0; fi < faces.size(); ++fi)
            {
                auto& face = faces[fi];
                for (std::size_t i = 0; i < face.original.size(); ++i)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    FaceWork::Node node;
                    node.planar = face.original[i];
                    node.top = face.originalTop[i]; node.bottom = face.originalBottom[i];
                    node.exactTop = Exact::FromDouble(node.top, exactWork);
                    node.exactBottom = Exact::FromDouble(node.bottom, exactWork);
                    face.nodes.push_back(std::move(node));
                    const auto next = face.original[(i + 1) % face.original.size()];
                    const auto key = std::pair{std::min(face.original[i], next), std::max(face.original[i], next)};
                    auto edgeIt = std::lower_bound(edgeList.begin(), edgeList.end(), key,
                        [](const EdgeWork& edge, const auto& k) { return edge.key < k; });
                    if (edgeIt == edgeList.end() || edgeIt->key != key || edgeIt->uses.size() != 2) continue;
                    const bool forward = face.original[i] == key.first;
                    if (forward)
                    {
                        for (const auto& event : edgeIt->events)
                        {
                            if (SameRat(event.t, zero, exactWork) || SameRat(event.t, one, exactWork)) continue;
                            const auto side = std::find_if(event.sides.begin(), event.sides.end(),
                                [&](const EventSide& x) { return x.face == fi; });
                            if (side == event.sides.end()) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                            const double storedTop = RoundToDouble(side->top, exactWork);
                            const double storedBottom = RoundToDouble(side->bottom, exactWork);
                            const auto& eventPoint = points[event.planar];
                            if (!WithinTolerance3(event.x, event.y, side->top, eventPoint.x, eventPoint.y,
                                                  storedTop, tolerance.distanceEpsilon, exactWork) ||
                                !WithinTolerance3(event.x, event.y, side->bottom, eventPoint.x, eventPoint.y,
                                                  storedBottom, tolerance.distanceEpsilon, exactWork))
                                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                            face.nodes.push_back({event.planar, storedTop, storedBottom, Copy(side->top, exactWork),
                                Copy(side->bottom, exactWork), 0, 0});
                        }
                    }
                    else
                    {
                        for (auto event = edgeIt->events.rbegin(); event != edgeIt->events.rend(); ++event)
                        {
                            if (SameRat(event->t, zero, exactWork) || SameRat(event->t, one, exactWork)) continue;
                            const auto side = std::find_if(event->sides.begin(), event->sides.end(),
                                [&](const EventSide& x) { return x.face == fi; });
                            if (side == event->sides.end()) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                            const double storedTop = RoundToDouble(side->top, exactWork);
                            const double storedBottom = RoundToDouble(side->bottom, exactWork);
                            const auto& eventPoint = points[event->planar];
                            if (!WithinTolerance3(event->x, event->y, side->top, eventPoint.x, eventPoint.y,
                                                  storedTop, tolerance.distanceEpsilon, exactWork) ||
                                !WithinTolerance3(event->x, event->y, side->bottom, eventPoint.x, eventPoint.y,
                                                  storedBottom, tolerance.distanceEpsilon, exactWork))
                                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                            face.nodes.push_back({event->planar, storedTop, storedBottom, Copy(side->top, exactWork),
                                Copy(side->bottom, exactWork), 0, 0});
                        }
                    }
                }
                if (face.nodes.size() > (std::numeric_limits<std::size_t>::max() - vertexCount) / 2)
                    return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                for (auto& node : face.nodes)
                {
                    if (!(node.top > node.bottom) || !std::isfinite(node.top) || !std::isfinite(node.bottom))
                        return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                    node.bottomVertex = vertexCount++;
                    node.topVertex = vertexCount++;
                }
                std::vector<SCPoint2d> ring; ring.reserve(face.nodes.size());
                for (const auto& node : face.nodes) ring.push_back(points[node.planar]);
                bool exceeded = false;
                auto tris = Detail::TriangulateWithBudget(
                    SCPolygon2d(SCPolyline2d(std::move(ring), SCPolylineClosure::Closed)),
                    tolerance.distanceEpsilon, budget, exceeded);
                if (!tris) return Unknown(exceeded ? SCPartitionedPolygonMeshFailure::WorkBudgetExceeded
                                                   : SCPartitionedPolygonMeshFailure::NoProof);
                face.triangulation = std::move(*tris);
            }

            TempMesh temp;
            if (vertexCount > std::numeric_limits<std::size_t>::max() / sizeof(SCPoint3d))
                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
            temp.vertices.resize(vertexCount);
            for (auto& face : faces)
                for (const auto& node : face.nodes)
                {
                    if (!budget.Consume(2)) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    const auto& xy = points[node.planar];
                    temp.vertices[node.bottomVertex] = {xy.x, xy.y, node.bottom};
                    temp.vertices[node.topVertex] = {xy.x, xy.y, node.top};
                }
            for (auto& edge : edgeList)
                for (auto& event : edge.events)
                    for (auto& side : event.sides)
                    {
                        const auto& face = faces[side.face];
                        const auto node = std::find_if(face.nodes.begin(), face.nodes.end(),
                            [&](const FaceWork::Node& n) { return n.planar == event.planar; });
                        if (node == face.nodes.end()) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                        side.topVertex = node->topVertex; side.bottomVertex = node->bottomVertex;
                    }

            DisjointSet equivalence(vertexCount);
            std::map<std::size_t, std::vector<const FaceWork::Node*>> nodesAtPlanarVertex;
            for (const auto& face : faces)
                for (const auto& node : face.nodes)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    nodesAtPlanarVertex[node.planar].push_back(&node);
                }
            for (const auto& [planar, nodeSides] : nodesAtPlanarVertex)
            {
                (void)planar;
                for (std::size_t i = 0; i < nodeSides.size(); ++i)
                    for (std::size_t j = i + 1; j < nodeSides.size(); ++j)
                    {
                        if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                        const auto& a = *nodeSides[i]; const auto& b = *nodeSides[j];
                        if (SameRat(a.exactTop, b.exactTop, exactWork)) equivalence.Join(a.topVertex, b.topVertex);
                        if (SameRat(a.exactBottom, b.exactBottom, exactWork))
                            equivalence.Join(a.bottomVertex, b.bottomVertex);
                        if (SameRat(a.exactTop, b.exactBottom, exactWork) ||
                            SameRat(a.exactBottom, b.exactTop, exactWork))
                            return Invalid(SCPartitionedPolygonMeshFailure::DegenerateInterface);
                    }
            }
            for (auto& edge : edgeList)
            {
                if (edge.uses.size() != 2) continue;
                for (const auto& event : edge.events)
                {
                    if (event.sides.size() != 2) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                    const auto& a = event.sides[0]; const auto& b = event.sides[1];
                    if (SameRat(a.top, b.top, exactWork)) equivalence.Join(a.topVertex, b.topVertex);
                    if (SameRat(a.bottom, b.bottom, exactWork)) equivalence.Join(a.bottomVertex, b.bottomVertex);
                    if (SameRat(a.top, b.bottom, exactWork) || SameRat(a.bottom, b.top, exactWork))
                        return Invalid(SCPartitionedPolygonMeshFailure::DegenerateInterface);
                }
            }

            for (const auto& face : faces)
            {
                for (const auto& tri : face.triangulation)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    if (tri.indices[0] >= face.nodes.size() || tri.indices[1] >= face.nodes.size() || tri.indices[2] >= face.nodes.size())
                        return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                    const auto& a = face.nodes[tri.indices[0]];
                    const auto& b = face.nodes[tri.indices[1]];
                    const auto& c = face.nodes[tri.indices[2]];
                    temp.top.push_back({a.topVertex, b.topVertex, c.topVertex});
                    temp.bottom.push_back({a.bottomVertex, c.bottomVertex, b.bottomVertex});
                }
            }

            for (const auto& edge : edgeList)
            {
                if (edge.uses.size() == 1)
                {
                    const auto& use = edge.uses.front();
                    const auto& face = faces[use.face];
                    const auto findNode = [&](std::size_t planar) -> const FaceWork::Node* {
                        const auto it = std::find_if(face.nodes.begin(), face.nodes.end(),
                            [&](const FaceWork::Node& n) { return n.planar == planar; });
                        return it == face.nodes.end() ? nullptr : &*it;
                    };
                    const auto* a = findNode(use.from); const auto* b = findNode(use.to);
                    if (!a || !b) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);

                    struct WallPoint { Rat s{}; Rat z{}; std::size_t vertex{}; };
                    const auto endpointHeights = [&](std::size_t planar, const FaceWork::Node& local,
                                                     const Rat& s, bool ascending) {
                        std::vector<WallPoint> points;
                        const auto append = [&](const Rat& z, std::size_t vertex) {
                            if (Cmp(z, local.exactBottom, exactWork) < 0 ||
                                Cmp(z, local.exactTop, exactWork) > 0) return;
                            points.push_back({Copy(s, exactWork), Copy(z, exactWork), vertex});
                        };
                        append(local.exactBottom, local.bottomVertex);
                        append(local.exactTop, local.topVertex);
                        const auto found = nodesAtPlanarVertex.find(planar);
                        if (found != nodesAtPlanarVertex.end())
                            for (const auto* incident : found->second)
                            {
                                if (!budget.Consume()) throw Exact::BudgetExhausted{};
                                append(incident->exactBottom, incident->bottomVertex);
                                append(incident->exactTop, incident->topVertex);
                            }
                        std::sort(points.begin(), points.end(), [&](const WallPoint& lhs, const WallPoint& rhs) {
                            if (!budget.Consume()) throw Exact::BudgetExhausted{};
                            const int order = Cmp(lhs.z, rhs.z, exactWork);
                            return ascending ? order < 0 : order > 0;
                        });
                        points.erase(std::unique(points.begin(), points.end(), [&](const WallPoint& lhs, const WallPoint& rhs) {
                            if (!budget.Consume()) throw Exact::BudgetExhausted{};
                            return SameRat(lhs.z, rhs.z, exactWork);
                        }), points.end());
                        return points;
                    };

                    const Rat sA{};
                    const Rat sB = Exact::Integer(1);
                    const auto heightsA = endpointHeights(use.from, *a, sA, true);
                    const auto heightsB = endpointHeights(use.to, *b, sB, true);
                    std::vector<WallPoint> polygon;
                    polygon.push_back({Copy(sA, exactWork), Copy(a->exactBottom, exactWork), a->bottomVertex});
                    polygon.push_back({Copy(sB, exactWork), Copy(b->exactBottom, exactWork), b->bottomVertex});
                    for (const auto& point : heightsB)
                        if (Cmp(point.z, b->exactBottom, exactWork) > 0 &&
                            Cmp(point.z, b->exactTop, exactWork) < 0)
                            polygon.push_back(point);
                    polygon.push_back({Copy(sB, exactWork), Copy(b->exactTop, exactWork), b->topVertex});
                    polygon.push_back({Copy(sA, exactWork), Copy(a->exactTop, exactWork), a->topVertex});
                    for (auto it = heightsA.rbegin(); it != heightsA.rend(); ++it)
                        if (Cmp(it->z, a->exactBottom, exactWork) > 0 &&
                            Cmp(it->z, a->exactTop, exactWork) < 0)
                            polygon.push_back(*it);

                    std::vector<std::size_t> active(polygon.size());
                    for (std::size_t i = 0; i < active.size(); ++i) active[i] = i;
                    while (active.size() > 3)
                    {
                        bool clipped = false;
                        for (std::size_t i = 0; i < active.size(); ++i)
                        {
                            if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                            const std::size_t previous = active[(i + active.size() - 1) % active.size()];
                            const std::size_t current = active[i];
                            const std::size_t next = active[(i + 1) % active.size()];
                            const bool sameSide = polygon[previous].s.Zero() == polygon[current].s.Zero() &&
                                                  polygon[current].s.Zero() == polygon[next].s.Zero();
                            if (sameSide) continue;
                            temp.outer.push_back({polygon[previous].vertex, polygon[current].vertex, polygon[next].vertex});
                            active.erase(active.begin() + static_cast<std::ptrdiff_t>(i));
                            clipped = true;
                            break;
                        }
                        if (!clipped) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                    }
                    const bool finalSameSide = polygon[active[0]].s.Zero() == polygon[active[1]].s.Zero() &&
                                               polygon[active[1]].s.Zero() == polygon[active[2]].s.Zero();
                    if (finalSameSide) return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                    temp.outer.push_back({polygon[active[0]].vertex, polygon[active[1]].vertex,
                                          polygon[active[2]].vertex});
                    continue;
                }

                const auto& faceA = edge.uses[0];
                const auto& faceB = edge.uses[1];
                const auto lineIndex = [&](std::size_t face, bool top) {
                    for (std::size_t i = 0; i < edge.lines.size(); ++i)
                        if (edge.lines[i].face == face && edge.lines[i].top == top) return i;
                    return edge.lines.size();
                };
                const auto aTop = lineIndex(faceA.face, true), aBottom = lineIndex(faceA.face, false);
                const auto bTop = lineIndex(faceB.face, true), bBottom = lineIndex(faceB.face, false);
                if (aTop == edge.lines.size() || aBottom == edge.lines.size() ||
                    bTop == edge.lines.size() || bBottom == edge.lines.size())
                    return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                const auto vertexOn = [&](std::size_t face, bool top, const Rat& t) -> std::size_t {
                    const auto event = std::find_if(edge.events.begin(), edge.events.end(),
                        [&](const Event& e) { return SameRat(e.t, t, exactWork); });
                    if (event == edge.events.end()) return std::numeric_limits<std::size_t>::max();
                    const auto side = std::find_if(event->sides.begin(), event->sides.end(),
                        [&](const EventSide& x) { return x.face == face; });
                    if (side == event->sides.end()) return std::numeric_limits<std::size_t>::max();
                    return top ? side->topVertex : side->bottomVertex;
                };
                for (std::size_t slab = 0; slab + 1 < edge.events.size(); ++slab)
                {
                    const Rat& t0 = edge.events[slab].t; const Rat& t1 = edge.events[slab + 1].t;
                    const Rat tm = Exact::Midpoint(t0, t1, exactWork);
                    std::array<std::size_t, 4> order{aTop, aBottom, bTop, bBottom};
                    std::sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) {
                        const int c = Cmp(LineAt(edge.lines[x], tm, exactWork), LineAt(edge.lines[y], tm, exactWork), exactWork);
                        if (c != 0) return c < 0;
                        if (edge.lines[x].face != edge.lines[y].face) return edge.lines[x].face < edge.lines[y].face;
                        return edge.lines[x].top < edge.lines[y].top;
                    });
                    std::vector<std::size_t> uniqueLines;
                    for (const auto li : order)
                        if (uniqueLines.empty() || !SameRat(LineAt(edge.lines[uniqueLines.back()], tm, exactWork),
                                                           LineAt(edge.lines[li], tm, exactWork), exactWork))
                            uniqueLines.push_back(li);
                    for (std::size_t k = 0; k + 1 < uniqueLines.size(); ++k)
                    {
                        const auto lowLine = uniqueLines[k], highLine = uniqueLines[k + 1];
                        const Rat loMid = LineAt(edge.lines[lowLine], tm, exactWork);
                        const Rat hiMid = LineAt(edge.lines[highLine], tm, exactWork);
                        const Rat zMid = Exact::Midpoint(loMid, hiMid, exactWork);
                        const bool inA = Cmp(zMid, LineAt(edge.lines[aBottom], tm, exactWork), exactWork) > 0 &&
                                         Cmp(zMid, LineAt(edge.lines[aTop], tm, exactWork), exactWork) < 0;
                        const bool inB = Cmp(zMid, LineAt(edge.lines[bBottom], tm, exactWork), exactWork) > 0 &&
                                         Cmp(zMid, LineAt(edge.lines[bTop], tm, exactWork), exactWork) < 0;
                        if (inA == inB) continue;
                        const std::size_t owner = inA ? faceA.face : faceB.face;
                        const bool forward = (inA ? faceA : faceB).from == edge.key.first;
                        struct CellPoint { Rat t{}, z{}; std::size_t vertex{}; };
                        std::vector<CellPoint> polygon;
                        const auto appendPoint = [&](const Rat& t, std::size_t line) {
                            CellPoint point{Copy(t, exactWork), LineAt(edge.lines[line], t, exactWork),
                                            vertexOn(edge.lines[line].face, edge.lines[line].top, t)};
                            if (point.vertex == std::numeric_limits<std::size_t>::max()) return false;
                            if (polygon.empty() || !SameRat(polygon.back().t, point.t, exactWork) ||
                                !SameRat(polygon.back().z, point.z, exactWork)) polygon.push_back(std::move(point));
                            return true;
                        };
                        if (!appendPoint(t0, lowLine) || !appendPoint(t1, lowLine) ||
                            !appendPoint(t1, highLine) || !appendPoint(t0, highLine))
                            return Unknown(SCPartitionedPolygonMeshFailure::NoProof);
                        if (polygon.size() > 1 && SameRat(polygon.front().t, polygon.back().t, exactWork) &&
                            SameRat(polygon.front().z, polygon.back().z, exactWork)) polygon.pop_back();
                        if (polygon.size() < 3) continue;
                        Rat area{};
                        for (std::size_t i = 0; i < polygon.size(); ++i)
                            area = AddRat(area, Sub(Mul(polygon[i].t, polygon[(i + 1) % polygon.size()].z, exactWork),
                                                  Mul(polygon[i].z, polygon[(i + 1) % polygon.size()].t, exactWork), exactWork), exactWork);
                        if (area.Zero()) continue;
                        if (area.numerator.sign < 0) std::reverse(polygon.begin(), polygon.end());
                        std::vector<MeshTri> wallTriangles;
                        for (std::size_t i = 1; i + 1 < polygon.size(); ++i)
                            wallTriangles.push_back({polygon[0].vertex, polygon[i].vertex, polygon[i + 1].vertex});
                        for (auto tri : wallTriangles)
                        {
                            if (!forward) std::swap(tri[1], tri[2]);
                            temp.inner.push_back(tri);
                        }
                        (void)owner;
                    }
                }
            }

            std::map<std::size_t, std::vector<std::size_t>> classMembers;
            for (std::size_t i = 0; i < vertexCount; ++i)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                classMembers[equivalence.Find(i)].push_back(i);
            }
            std::vector<std::pair<std::size_t, std::vector<std::size_t>>> orderedClasses;
            orderedClasses.reserve(classMembers.size());
            for (auto& [root, members] : classMembers)
                orderedClasses.emplace_back(root, std::move(members));
            std::sort(orderedClasses.begin(), orderedClasses.end(), [&](const auto& a, const auto& b) {
                if (!budget.Consume()) throw Exact::BudgetExhausted{};
                const auto& ma = a.second; const auto& mb = b.second;
                for (std::size_t i = 0; i < std::min(ma.size(), mb.size()); ++i)
                {
                    if (!budget.Consume()) throw Exact::BudgetExhausted{};
                    if (ma[i] != mb[i]) return ma[i] < mb[i];
                }
                return ma.size() < mb.size();
            });
            std::vector<std::size_t> rootToIndex(vertexCount, std::numeric_limits<std::size_t>::max());
            std::vector<SCPoint3d> canonicalVertices;
            canonicalVertices.reserve(orderedClasses.size());
            for (const auto& [root, members] : orderedClasses)
            {
                if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                rootToIndex[root] = canonicalVertices.size();
                canonicalVertices.push_back(temp.vertices[members.front()]);
            }
            const auto remapTriangle = [&](MeshTri tri) {
                for (auto& v : tri) v = rootToIndex[equivalence.Find(v)];
                return tri;
            };
            std::vector<MeshTri> triangles;
            std::size_t totalTriangles = 0;
            for (const auto* section : {&temp.top, &temp.bottom, &temp.outer, &temp.inner})
            {
                if (section->size() > std::numeric_limits<std::size_t>::max() - totalTriangles)
                    return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
                totalTriangles += section->size();
            }
            if (totalTriangles > std::numeric_limits<std::size_t>::max() / sizeof(MeshTri))
                return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable);
            triangles.reserve(totalTriangles);
            for (const auto* section : {&temp.top, &temp.bottom, &temp.outer, &temp.inner})
                for (const auto& tri : *section)
                {
                    if (!budget.Consume()) return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded);
                    triangles.push_back(remapTriangle(tri));
                }
            TriangleMesh mesh(std::move(canonicalVertices), std::move(triangles));

            const auto validation = ValidateFinalPartitionedMesh(mesh, tolerance.distanceEpsilon, budget);
            if (validation.state != SCPartitionedPolygonMeshState::HasResult) return validation;

            SCPartitionedPolygonMeshResult3d result;
            result.state = SCPartitionedPolygonMeshState::HasResult;
            result.failure = SCPartitionedPolygonMeshFailure::None;
            result.payloadValid = true;
            result.mesh = std::move(mesh);
            return result;
        }
        catch (const Exact::BudgetExhausted&) { return Unknown(SCPartitionedPolygonMeshFailure::WorkBudgetExceeded); }
        catch (const Exact::ProofUnavailable&) { return Unknown(SCPartitionedPolygonMeshFailure::NoProof); }
        catch (const std::bad_alloc&) { return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable); }
        catch (const std::length_error&) { return Unknown(SCPartitionedPolygonMeshFailure::Unrepresentable); }
    }
}
