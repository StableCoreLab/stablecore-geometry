#include "Core/CurveRegionClip.h"

#include "Detail/CurveRegionNumerics.h"
#include "Geometry3d/SCCadCurve3d.h"
#include "Geometry3d/SCAffineConic3d.h"
#include "Geometry3d/SCNurbsCurve3d.h"
#include "Geometry3d/SCLineCurve3d.h"

#include <array>
#include <cfenv>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace Geometry
{
namespace
{
using namespace Detail::CurveRegionNumerics;
using Point = std::array<Rat, 2>;

struct Work
{
    WorkBudget numeric;
    std::size_t left;
    std::size_t rootNodesLeft;
    std::size_t rootIterationsLeft;
    explicit Work(std::size_t amount,
                  std::size_t rootNodes = std::numeric_limits<std::size_t>::max(),
                  std::size_t rootIterations = std::numeric_limits<std::size_t>::max())
        : numeric(amount), left(amount), rootNodesLeft(rootNodes), rootIterationsLeft(rootIterations) {}
    void Spend(std::size_t amount = 1)
    {
        if (amount > left) throw BudgetExhausted{};
        left -= amount;
        numeric.Spend(amount);
    }
    void SpendRootNode()
    {
        if (rootNodesLeft == 0) throw BudgetExhausted{};
        --rootNodesLeft;
        Spend();
    }
    void SpendRootIterations(std::size_t amount)
    {
        if (amount > rootIterationsLeft) throw BudgetExhausted{};
        rootIterationsLeft -= amount;
        Spend(amount);
    }
};

struct RationalInterval
{
    Rat min;
    Rat max;
    bool includeMin{false};
    bool includeMax{false};
};

[[nodiscard]] bool FiniteBinary64(double value) noexcept
{
    const std::uint64_t bits = std::bit_cast<std::uint64_t>(value);
    return ((bits >> 52) & 0x7ffu) != 0x7ffu;
}

[[nodiscard]] int CompareFiniteBinary64(double left, double right) noexcept
{
    const std::uint64_t leftBits = std::bit_cast<std::uint64_t>(left);
    const std::uint64_t rightBits = std::bit_cast<std::uint64_t>(right);
    if ((leftBits << 1) == 0 && (rightBits << 1) == 0) return 0;
    const std::uint64_t leftKey = (leftBits & kSignBit) ? ~leftBits : leftBits | kSignBit;
    const std::uint64_t rightKey = (rightBits & kSignBit) ? ~rightBits : rightBits | kSignBit;
    return leftKey < rightKey ? -1 : (leftKey > rightKey ? 1 : 0);
}

[[nodiscard]] bool ValidFiniteInterval(double minimum, double maximum) noexcept
{
    return FiniteBinary64(minimum) && FiniteBinary64(maximum) && CompareFiniteBinary64(minimum, maximum) <= 0;
}

[[nodiscard]] bool ValidClipTolerance(const SCCadGeometryTolerance& tolerance) noexcept
{
    const auto nonnegative = [](double value)
    {
        return FiniteBinary64(value) && CompareFiniteBinary64(value, 0.0) >= 0;
    };
    const auto positive = [](double value)
    {
        return FiniteBinary64(value) && CompareFiniteBinary64(value, 0.0) > 0;
    };
    return nonnegative(tolerance.geometry.distanceEpsilon) &&
           nonnegative(tolerance.geometry.angleEpsilon) &&
           nonnegative(tolerance.geometry.parameterEpsilon) &&
           nonnegative(tolerance.geometry.boxPadding) &&
           tolerance.geometry.maxIntersectionNodes > 0 &&
           tolerance.geometry.maxIntersectionIterations > 0 &&
           nonnegative(tolerance.unitLengthEpsilon) &&
           CompareFiniteBinary64(tolerance.unitLengthEpsilon, 1.0) < 0 &&
           positive(tolerance.relativeSingularValueEpsilon) &&
           tolerance.maxSubdivisionDepth > 0 && tolerance.maxRootIsolationIterations > 0 &&
           tolerance.maxRootIsolationNodes > 0;
}

struct InvalidInputDetected {};

[[nodiscard]] SCCurveRegionClipResult3d Failure(SCGeometryOperationState state,
                                                  SCGeometryFailureReason reason)
{
    SCCurveRegionClipResult3d result{};
    result.state = state;
    result.payloadValid = false;
    result.evidence.reasons = reason;
    result.evidence.region = state == SCGeometryOperationState::Unknown
                                 ? SCGeometryEvidenceState::Unknown
                                 : SCGeometryEvidenceState::NotApplicable;
    result.evidence.negativeCompleteness = state == SCGeometryOperationState::Unknown
                                               ? SCGeometryEvidenceState::Unknown
                                               : SCGeometryEvidenceState::NotApplicable;
    return result;
}

[[nodiscard]] std::size_t RationalCopyCost(const Rat& value) noexcept
{
    return value.numerator.magnitude.words.size() + value.denominator.words.size() + 1;
}

[[nodiscard]] Rat CopyRat(const Rat& value, Work& work)
{
    work.Spend(RationalCopyCost(value));
    return value;
}

[[nodiscard]] RationalInterval CopyInterval(const RationalInterval& value, Work& work)
{
    return {CopyRat(value.min, work), CopyRat(value.max, work), value.includeMin, value.includeMax};
}

[[nodiscard]] Rat D(double value, Work& work) { return FromDouble(value, work.numeric); }
[[nodiscard]] int Cmp(const Rat& a, const Rat& b, Work& work) { work.Spend(); return Compare(a, b, work.numeric); }
[[nodiscard]] Rat AddR(const Rat& a, const Rat& b, Work& work) { work.Spend(); return Add(a, b, work.numeric); }
[[nodiscard]] Rat SubR(const Rat& a, const Rat& b, Work& work) { work.Spend(); return Subtract(a, b, work.numeric); }
[[nodiscard]] Rat MulR(const Rat& a, const Rat& b, Work& work) { work.Spend(); return Multiply(a, b, work.numeric); }
[[nodiscard]] Rat DivR(const Rat& a, const Rat& b, Work& work) { work.Spend(); return Divide(a, b, work.numeric); }

[[nodiscard]] Rat Cross(const Rat& ax, const Rat& ay, const Rat& bx, const Rat& by, Work& work)
{
    return SubR(MulR(ax, by, work), MulR(ay, bx, work), work);
}

[[nodiscard]] Rat Cross(const Point& a, const Point& b, const Point& c, Work& work)
{
    return Cross(SubR(b[0], a[0], work), SubR(b[1], a[1], work),
                 SubR(c[0], a[0], work), SubR(c[1], a[1], work), work);
}

[[nodiscard]] bool Between(const Rat& value, const Rat& a, const Rat& b, Work& work)
{
    const Rat& low = Cmp(a, b, work) <= 0 ? a : b;
    const Rat& high = Cmp(a, b, work) <= 0 ? b : a;
    return Cmp(value, low, work) >= 0 && Cmp(value, high, work) <= 0;
}

[[nodiscard]] bool OnSegment(const Point& a, const Point& b, const Point& p, Work& work)
{
    return Cross(a, b, p, work).Zero() && Between(p[0], a[0], b[0], work) &&
           Between(p[1], a[1], b[1], work);
}

[[nodiscard]] bool SegmentsIntersect(const Point& a, const Point& b, const Point& c,
                                     const Point& d, Work& work)
{
    const Rat abC = Cross(a, b, c, work);
    const Rat abD = Cross(a, b, d, work);
    const Rat cdA = Cross(c, d, a, work);
    const Rat cdB = Cross(c, d, b, work);
    if ((abC.Zero() && OnSegment(a, b, c, work)) || (abD.Zero() && OnSegment(a, b, d, work)) ||
        (cdA.Zero() && OnSegment(c, d, a, work)) || (cdB.Zero() && OnSegment(c, d, b, work))) return true;
    return abC.numerator.sign * abD.numerator.sign < 0 &&
           cdA.numerator.sign * cdB.numerator.sign < 0;
}

[[nodiscard]] bool SamePoint(const Point& a, const Point& b, Work& work)
{
    return Cmp(a[0], b[0], work) == 0 && Cmp(a[1], b[1], work) == 0;
}

[[nodiscard]] bool ValidateRing(const std::vector<SCPoint2d>& input, Work& work)
{
    if (input.size() < 3) return false;
    std::vector<Point> ring;
    for (const auto& vertex : input)
    {
        work.Spend();
        if (!vertex.IsValid()) return false;
        if (ring.size() == ring.max_size()) throw ProofUnavailable{};
        ring.push_back({D(vertex.x, work), D(vertex.y, work)});
    }
    Rat area{};
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        work.Spend();
        const Point& a = ring[i];
        const Point& b = ring[(i + 1) % ring.size()];
        if (SamePoint(a, b, work)) return false;
        area = AddR(area, Cross(a, b, Point{{Rat{}, Rat{}}}, work), work);
    }
    if (area.Zero()) return false;
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        for (std::size_t j = i + 1; j < ring.size(); ++j)
        {
            work.Spend();
            const std::size_t iNext = (i + 1) % ring.size();
            const std::size_t jNext = (j + 1) % ring.size();
            const bool adjacent = iNext == j || jNext == i;
            if (!adjacent)
            {
                if (SegmentsIntersect(ring[i], ring[iNext], ring[j], ring[jNext], work)) return false;
                continue;
            }
            const Point& shared = iNext == j ? ring[j] : ring[i];
            const Point& outerA = iNext == j ? ring[i] : ring[j];
            const Point& outerB = iNext == j ? ring[jNext] : ring[iNext];
            if (OnSegment(outerA, shared, outerB, work) || OnSegment(shared, outerB, outerA, work)) return false;
        }
    }
    return true;
}

[[nodiscard]] std::optional<SCGeometryFailureReason> ValidateRegionStack(
    std::span<const SCCurveClipRegion3d> regions, Work& work)
{
    for (const auto& region : regions)
    {
        work.Spend(13);
        if (!region.curveToLocal.IsValid()) return SCGeometryFailureReason::NonFinite;
        if (region.rings.empty()) return SCGeometryFailureReason::InvalidRegion;
        for (const auto& ring : region.rings)
        {
            work.Spend();
            for (const auto& vertex : ring)
            {
                work.Spend();
                if (!vertex.IsValid()) return SCGeometryFailureReason::NonFinite;
            }
            if (!ValidateRing(ring, work)) return SCGeometryFailureReason::TopologyInvalid;
        }
    }
    return std::nullopt;
}

enum class RingRelation { Outside, Inside, Boundary };

[[nodiscard]] RingRelation ClassifyRing(const Point& point, const std::vector<SCPoint2d>& vertices,
                                        Work& work)
{
    bool inside = false;
    for (std::size_t i = 0; i < vertices.size(); ++i)
    {
        work.Spend();
        const Point a{D(vertices[i].x, work), D(vertices[i].y, work)};
        const auto& next = vertices[(i + 1) % vertices.size()];
        const Point b{D(next.x, work), D(next.y, work)};
        if (OnSegment(a, b, point, work)) return RingRelation::Boundary;
        const int ay = Cmp(a[1], point[1], work);
        const int by = Cmp(b[1], point[1], work);
        if ((ay > 0) == (by > 0)) continue;
        const Rat orientation = Cross(a, b, point, work);
        if ((orientation.numerator.sign > 0) == (by > ay)) inside = !inside;
    }
    return inside ? RingRelation::Inside : RingRelation::Outside;
}

[[nodiscard]] bool InRegion(const Point& point, const SCCurveClipRegion3d& region, Work& work)
{
    bool inside = false;
    for (const auto& ring : region.rings)
    {
        const RingRelation relation = ClassifyRing(point, ring, work);
        if (relation == RingRelation::Boundary) return !region.inverted;
        if (relation == RingRelation::Inside) inside = !inside;
    }
    return region.inverted ? !inside : inside;
}

[[nodiscard]] Point At(const Point& origin, const Point& direction, const Rat& t, Work& work)
{
    return {AddR(origin[0], MulR(direction[0], t, work), work),
            AddR(origin[1], MulR(direction[1], t, work), work)};
}

void AddEvent(std::vector<Rat>& events, Rat event, const Rat& rangeMin, const Rat& rangeMax, Work& work)
{
    if (Cmp(event, rangeMin, work) < 0 || Cmp(event, rangeMax, work) > 0) return;
    work.Spend();
    if (events.size() == events.max_size()) throw ProofUnavailable{};
    events.push_back(std::move(event));
}

void EdgeEvents(const Point& origin, const Point& direction, const SCPoint2d& firstValue,
                const SCPoint2d& secondValue, const Rat& rangeMin, const Rat& rangeMax,
                std::vector<Rat>& events, Work& work)
{
    work.SpendRootNode();
    const Point first{D(firstValue.x, work), D(firstValue.y, work)};
    const Point second{D(secondValue.x, work), D(secondValue.y, work)};
    const Rat ex = SubR(second[0], first[0], work);
    const Rat ey = SubR(second[1], first[1], work);
    const Rat ox = SubR(origin[0], first[0], work);
    const Rat oy = SubR(origin[1], first[1], work);
    const Rat n = Cross(ex, ey, ox, oy, work);
    const Rat d = Cross(ex, ey, direction[0], direction[1], work);
    if (!d.Zero())
    {
        const Rat event = DivR(Detail::CurveRegionNumerics::NegateCopy(n, work.numeric), d, work);
        if (Cmp(event, rangeMin, work) < 0 || Cmp(event, rangeMax, work) > 0) return;
        const Point point = At(origin, direction, event, work);
        if (Between(point[0], first[0], second[0], work) &&
            Between(point[1], first[1], second[1], work)) AddEvent(events, std::move(event), rangeMin, rangeMax, work);
        return;
    }
    if (!n.Zero()) return;
    const std::size_t axis = !direction[0].Zero() ? 0 : 1;
    if (direction[axis].Zero()) return;
    for (const Point* endpoint : {&first, &second})
    {
        const Rat event = DivR(SubR((*endpoint)[axis], origin[axis], work), direction[axis], work);
        AddEvent(events, std::move(event), rangeMin, rangeMax, work);
    }
}

[[nodiscard]] bool IntervalEmpty(const RationalInterval& interval, Work& work)
{
    const int order = Cmp(interval.min, interval.max, work);
    return order > 0 || (order == 0 && !(interval.includeMin && interval.includeMax));
}

[[nodiscard]] bool Contains(const RationalInterval& interval, const Rat& point, Work& work)
{
    const int low = Cmp(point, interval.min, work);
    const int high = Cmp(point, interval.max, work);
    return (low > 0 || (low == 0 && interval.includeMin)) &&
           (high < 0 || (high == 0 && interval.includeMax));
}

[[nodiscard]] std::vector<RationalInterval> Normalize(std::vector<RationalInterval> intervals, Work& work)
{
    for (std::size_t i = 1; i < intervals.size(); ++i)
    {
        RationalInterval value = std::move(intervals[i]);
        std::size_t j = i;
        while (j > 0)
        {
            work.Spend();
            const int order = Cmp(intervals[j - 1].min, value.min, work);
            const bool after = order > 0 || (order == 0 && intervals[j - 1].includeMin < value.includeMin);
            if (!after) break;
            intervals[j] = std::move(intervals[j - 1]);
            --j;
        }
        intervals[j] = std::move(value);
    }
    std::vector<RationalInterval> result;
    for (const auto& current : intervals)
    {
        if (IntervalEmpty(current, work)) continue;
        if (result.empty()) { result.push_back(CopyInterval(current, work)); continue; }
        auto& previous = result.back();
        const int joinOrder = Cmp(current.min, previous.max, work);
        if (joinOrder > 0 || (joinOrder == 0 && !current.includeMin && !previous.includeMax))
        {
            result.push_back(CopyInterval(current, work));
            continue;
        }
        const int endOrder = Cmp(current.max, previous.max, work);
        if (endOrder > 0)
        {
            previous.max = CopyRat(current.max, work);
            previous.includeMax = current.includeMax;
        }
        else if (endOrder == 0) previous.includeMax = previous.includeMax || current.includeMax;
    }
    return result;
}

[[nodiscard]] std::vector<RationalInterval> Intersect(const std::vector<RationalInterval>& a,
                                                       const std::vector<RationalInterval>& b, Work& work)
{
    std::vector<RationalInterval> result;
    for (const auto& left : a)
        for (const auto& right : b)
        {
            work.Spend();
            RationalInterval current;
            const int low = Cmp(left.min, right.min, work);
            if (low > 0) { current.min = CopyRat(left.min, work); current.includeMin = left.includeMin; }
            else if (low < 0) { current.min = CopyRat(right.min, work); current.includeMin = right.includeMin; }
            else { current.min = CopyRat(left.min, work); current.includeMin = left.includeMin && right.includeMin; }
            const int high = Cmp(left.max, right.max, work);
            if (high < 0) { current.max = CopyRat(left.max, work); current.includeMax = left.includeMax; }
            else if (high > 0) { current.max = CopyRat(right.max, work); current.includeMax = right.includeMax; }
            else { current.max = CopyRat(left.max, work); current.includeMax = left.includeMax && right.includeMax; }
            if (!IntervalEmpty(current, work)) result.push_back(std::move(current));
        }
    return Normalize(std::move(result), work);
}

[[nodiscard]] std::vector<RationalInterval> RegionIntervals(
    const Point& origin, const Point& direction, const Rat& rangeMin, const Rat& rangeMax,
    const SCCurveClipRegion3d& region, Work& work)
{
    if (direction[0].Zero() && direction[1].Zero())
    {
        if (!InRegion(origin, region, work)) return {};
        return {{CopyRat(rangeMin, work), CopyRat(rangeMax, work), true, true}};
    }

    if (Cmp(rangeMin, rangeMax, work) == 0)
    {
        if (!InRegion(At(origin, direction, rangeMin, work), region, work)) return {};
        return {{CopyRat(rangeMin, work), CopyRat(rangeMax, work), true, true}};
    }

    std::vector<Rat> events;
    events.push_back(CopyRat(rangeMin, work));
    events.push_back(CopyRat(rangeMax, work));
    for (const auto& ring : region.rings)
        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            work.Spend();
            EdgeEvents(origin, direction, ring[i], ring[(i + 1) % ring.size()],
                       rangeMin, rangeMax, events, work);
        }
    for (std::size_t i = 1; i < events.size(); ++i)
    {
        Rat value = std::move(events[i]);
        std::size_t j = i;
        while (j > 0)
        {
            work.Spend();
            if (Cmp(events[j - 1], value, work) <= 0) break;
            events[j] = std::move(events[j - 1]);
            --j;
        }
        events[j] = std::move(value);
    }
    std::vector<Rat> uniqueEvents;
    for (const auto& event : events)
    {
        work.Spend();
        if (uniqueEvents.empty() || Cmp(uniqueEvents.back(), event, work) != 0)
            uniqueEvents.push_back(CopyRat(event, work));
    }
    std::vector<RationalInterval> result;
    for (std::size_t i = 0; i + 1 < uniqueEvents.size(); ++i)
    {
        work.Spend();
        const Rat midpoint = Midpoint(uniqueEvents[i], uniqueEvents[i + 1], work.numeric);
        if (InRegion(At(origin, direction, midpoint, work), region, work))
            result.push_back({CopyRat(uniqueEvents[i], work), CopyRat(uniqueEvents[i + 1], work), false, false});
    }
    for (const auto& event : uniqueEvents)
    {
        work.Spend();
        if (InRegion(At(origin, direction, event, work), region, work))
            result.push_back({CopyRat(event, work), CopyRat(event, work), true, true});
    }
    return Normalize(std::move(result), work);
}



[[nodiscard]] std::vector<RationalInterval> Difference(const std::vector<RationalInterval>& minuend,
                                                         const std::vector<RationalInterval>& subtrahend,
                                                         Work& work)
{
    std::vector<RationalInterval> result;
    for (const auto& source : minuend)
    {
        std::vector<RationalInterval> pieces{CopyInterval(source, work)};
        for (const auto& cut : subtrahend)
        {
            std::vector<RationalInterval> next;
            for (const auto& piece : pieces)
            {
                work.Spend(RationalCopyCost(piece.min) + RationalCopyCost(piece.max) +
                           RationalCopyCost(cut.min) + RationalCopyCost(cut.max));
                const auto overlap = Intersect({piece}, {cut}, work);
                if (overlap.empty()) { next.push_back(CopyInterval(piece, work)); continue; }
                const auto& common = overlap.front();
                RationalInterval left{CopyRat(piece.min, work), CopyRat(common.min, work), piece.includeMin,
                    Contains(piece, common.min, work) && !Contains(common, common.min, work)};
                RationalInterval right{CopyRat(common.max, work), CopyRat(piece.max, work),
                    Contains(piece, common.max, work) && !Contains(common, common.max, work), piece.includeMax};
                if (!IntervalEmpty(left, work)) next.push_back(std::move(left));
                if (!IntervalEmpty(right, work)) next.push_back(std::move(right));
            }
            pieces = std::move(next);
            if (pieces.empty()) break;
        }
        for (const auto& piece : pieces) result.push_back(CopyInterval(piece, work));
    }
    return Normalize(std::move(result), work);
}

[[nodiscard]] Rat Abs(Rat value)
{
    if (value.numerator.sign < 0) value.numerator.sign = 1;
    return value;
}

[[nodiscard]] BracketResult BracketBound(const Rat& value, Work& work)
{
    // The ordered finite-binary64 search takes at most 64 comparisons.
    work.SpendRootIterations(64);
    return Bracket(value, work.numeric);
}

[[nodiscard]] std::vector<RationalInterval> ConvertInner(const std::vector<RationalInterval>& exact,
                                                          Work& work)
{
    std::vector<RationalInterval> result;
    for (const auto& interval : exact)
    {
        work.Spend();
        const BracketResult low = BracketBound(interval.min, work);
        const BracketResult high = BracketBound(interval.max, work);
        RationalInterval candidate{
            D(low.exact ? low.lower : low.upper, work),
            D(high.exact ? high.upper : high.lower, work),
            low.exact ? interval.includeMin : true,
            high.exact ? interval.includeMax : true};
        if (!IntervalEmpty(candidate, work)) result.push_back(std::move(candidate));
    }
    return Normalize(std::move(result), work);
}

[[nodiscard]] std::vector<RationalInterval> ConvertOuter(const std::vector<RationalInterval>& exact,
                                                          Work& work)
{
    std::vector<RationalInterval> result;
    for (const auto& interval : exact)
    {
        work.Spend();
        const BracketResult low = BracketBound(interval.min, work);
        const BracketResult high = BracketBound(interval.max, work);
        RationalInterval candidate{
            D(low.lower, work), D(high.upper, work),
            low.exact ? interval.includeMin : true,
            high.exact ? interval.includeMax : true};
        if (!IntervalEmpty(candidate, work)) result.push_back(std::move(candidate));
    }
    return Normalize(std::move(result), work);
}

[[nodiscard]] SCCurveRegionClipInterval ToPublic(const RationalInterval& interval, Work& work)
{
    const BracketResult low = BracketBound(interval.min, work);
    const BracketResult high = BracketBound(interval.max, work);
    if (!low.exact || !high.exact) throw ProofUnavailable{};
    return {low.lower, high.upper, interval.includeMin, interval.includeMax};
}

[[nodiscard]] bool IsWithin(const Rat& value, double limit, Work& work)
{
    return Cmp(value, D(limit, work), work) <= 0;
}

[[nodiscard]] Rat IntervalWidth(const RationalInterval& interval, Work& work)
{
    return SubR(interval.max, interval.min, work);
}

struct NurbsPreflightResult
{
    bool valid{false};
    bool periodic{false};
    int degree{0};
    SCIntervald native{};
    SCGeometryFailureReason reason{SCGeometryFailureReason::InvalidInput};
};

[[nodiscard]] NurbsPreflightResult ValidateNurbsStructure(const SCNurbsCurve3d& curve, Work& work)
{
    NurbsPreflightResult result{};
    const std::size_t knotCount = curve.Knots().size();
    const std::size_t controlCount = curve.ControlPoints().size();
    const std::size_t weightCount = curve.Weights().size();
    const int degreeValue = curve.Degree();
    if (degreeValue < 1 || static_cast<std::size_t>(degreeValue) >= controlCount)
    {
        result.reason = SCGeometryFailureReason::InvalidKnot;
        return result;
    }
    const std::size_t degree = static_cast<std::size_t>(degreeValue);
    if (controlCount > std::numeric_limits<std::size_t>::max() - degree - 1)
    {
        result.reason = SCGeometryFailureReason::InvalidKnot;
        return result;
    }
    if (knotCount != controlCount + degree + 1)
    {
        result.reason = SCGeometryFailureReason::InvalidKnot;
        return result;
    }
    if (weightCount != controlCount)
    {
        result.reason = SCGeometryFailureReason::InvalidWeight;
        return result;
    }
    // 预付有限性、顺序、三坐标与权重符号扫描的上界后，才读取可变长数组项。
    std::size_t validationCost = 32;
    const auto addProduct = [&](std::size_t count, std::size_t cost)
    {
        if (count > (std::numeric_limits<std::size_t>::max() - validationCost) / cost)
            throw BudgetExhausted{};
        validationCost += count * cost;
    };
    addProduct(knotCount, 2);
    addProduct(controlCount, 5);
    addProduct(weightCount, 2);
    work.Spend(validationCost);

    const auto& knots = curve.Knots();
    for (std::size_t i = 0; i < knotCount; ++i)
    {
        if (!FiniteBinary64(knots[i]))
        {
            result.reason = SCGeometryFailureReason::NonFinite;
            return result;
        }
        if (i != 0 && CompareFiniteBinary64(knots[i], knots[i - 1]) < 0)
        {
            result.reason = SCGeometryFailureReason::InvalidKnot;
            return result;
        }
    }
    const auto& controls = curve.ControlPoints();
    for (const auto& point : controls)
    {
        if (!FiniteBinary64(point.x) || !FiniteBinary64(point.y) || !FiniteBinary64(point.z))
        {
            result.reason = SCGeometryFailureReason::NonFinite;
            return result;
        }
    }
    const auto& weights = curve.Weights();
    for (const double weight : weights)
    {
        if (!FiniteBinary64(weight))
        {
            result.reason = SCGeometryFailureReason::NonFinite;
            return result;
        }
        if (CompareFiniteBinary64(weight, 0.0) <= 0)
        {
            result.reason = SCGeometryFailureReason::InvalidWeight;
            return result;
        }
    }
    if (CompareFiniteBinary64(knots[degree], knots[controlCount]) >= 0)
    {
        result.reason = SCGeometryFailureReason::InvalidKnot;
        return result;
    }
    result.valid = true;
    result.periodic = curve.IsPeriodic();
    result.degree = degreeValue;
    result.native = {knots[degree], knots[controlCount]};
    result.reason = SCGeometryFailureReason::None;
    return result;
}

// 在指定非空跨度上取单侧极限。数组依次保存值、一阶和二阶导数。
using SeamJet = std::array<Rat, 3>;

[[nodiscard]] std::array<SeamJet, 3> EvaluateSeam(
    const SCNurbsCurve3d& curve, std::size_t degree, std::size_t span, double parameter, Work& work)
{
    const auto& knots = curve.Knots();
    const auto& controls = curve.ControlPoints();
    const auto& weights = curve.Weights();
    const Rat t = D(parameter, work);
    // Cox–de Boor 递推。零次基函数在选定跨度内恒为 1。
    const std::size_t derivativeOrder = std::min(degree, std::size_t{2});
    work.Spend(degree + 2);
    std::vector<SeamJet> basis(degree + 2);
    basis[degree][0] = Integer(1);
    const std::size_t first = span - degree;
    for (std::size_t order = 1; order <= degree; ++order)
    {
        work.Spend(degree + 2);
        std::vector<SeamJet> next(degree + 2);
        for (std::size_t index = degree - order; index <= degree; ++index)
        {
            const std::size_t i = first + index;
            const auto addTerm = [&](const SeamJet& term, std::size_t low, std::size_t high, bool rising) {
                const Rat lower = D(knots[low], work);
                const Rat upper = D(knots[high], work);
                const Rat width = SubR(upper, lower, work);
                if (width.Zero()) return;
                const Rat factor = DivR(rising ? SubR(t, lower, work) : SubR(upper, t, work), width, work);
                const Rat slope = DivR(Integer(rising ? 1 : -1), width, work);
                for (std::size_t k = 0; k <= std::min(order, derivativeOrder); ++k)
                {
                    Rat value = MulR(factor, term[k], work);
                    if (k > 0)
                        value = AddR(value, MulR(MulR(Integer(static_cast<int>(k)), slope, work), term[k - 1], work), work);
                    next[index][k] = AddR(next[index][k], value, work);
                }
            };
            addTerm(basis[index], i, i + order, true);
            addTerm(basis[index + 1], i + 1, i + order + 1, false);
        }
        basis = std::move(next);
    }

    SeamJet denominator{};
    std::array<SeamJet, 3> result{};
    for (std::size_t i = 0; i <= degree; ++i)
    {
        const auto& point = controls[first + i];
        const std::array coordinates{D(point.x, work), D(point.y, work), D(point.z, work)};
        const Rat weight = D(weights[first + i], work);
        for (std::size_t k = 0; k <= derivativeOrder; ++k)
        {
            const Rat weightedBasis = MulR(weight, basis[i][k], work);
            denominator[k] = AddR(denominator[k], weightedBasis, work);
            for (std::size_t axis = 0; axis < 3; ++axis)
                result[axis][k] = AddR(result[axis][k], MulR(coordinates[axis], weightedBasis, work), work);
        }
    }
    // 对齐次关系 numerator = point * denominator 求导并逐阶解出点的导数。
    for (auto& jet : result)
    {
        jet[0] = DivR(jet[0], denominator[0], work);
        jet[1] = DivR(SubR(jet[1], MulR(jet[0], denominator[1], work), work), denominator[0], work);
        if (derivativeOrder == 2)
        {
            const Rat mixed = MulR(Integer(2), MulR(jet[1], denominator[1], work), work);
            jet[2] = DivR(SubR(SubR(jet[2], mixed, work), MulR(jet[0], denominator[2], work), work),
                          denominator[0], work);
        }
    }
    return result;
}

[[nodiscard]] bool ValidatePeriodicEndpointEvaluation(const SCNurbsCurve3d& curve,
                                                      std::size_t degree, Work& work)
{
    // 预付周期校验的重复结构扫描、两次端点求值及局部基函数递推。
    const auto prepay = [&](std::size_t count, std::size_t cost) {
        if (count > work.numeric.Remaining() / cost) throw BudgetExhausted{};
        work.Spend(count * cost);
    };
    prepay(curve.Knots().size(), 64);
    prepay(curve.ControlPoints().size(), 64);
    prepay(curve.Weights().size(), 64);
    prepay(degree + 2, 256);
    if (degree + 2 > work.numeric.Remaining() / 256 / (degree + 2)) throw BudgetExhausted{};
    work.Spend(256 * (degree + 2) * (degree + 2));

    // 隔离现有求值器的浮点异常，退出时恢复调用线程的控制设置与异常标志。
    struct ScopedFloatingEnvironment
    {
        std::fenv_t saved{};
        bool held{std::feholdexcept(&saved) == 0};
        ~ScopedFloatingEnvironment() { if (held) std::fesetenv(&saved); }
    } environment;
    if (!environment.held) return false;
    // 包装器的 PointAt/NormalizeParameter 使用默认周期契约。
    const auto contract = curve.ValidatePeriodicContract();
    return contract.state == SCGeometryOperationState::HasResult && contract.payloadValid &&
           contract.payload.valid && std::fetestexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW) == 0;
}

// 先核对周期 knot 和齐次控制数据，再证明接缝两侧的位置及所需阶数的导数相同。
[[nodiscard]] bool ProvePeriodicNurbsSeam(const SCNurbsCurve3d& curve,
                                           const NurbsPreflightResult& structure, Work& work)
{
    const auto degree = static_cast<std::size_t>(structure.degree);
    const auto& knots = curve.Knots();
    const auto& controls = curve.ControlPoints();
    const auto& weights = curve.Weights();
    const auto end = controls.size();
    const auto shift = end - degree;
    if (CompareFiniteBinary64(knots[degree - 1], knots[degree]) >= 0 ||
        CompareFiniteBinary64(knots[degree], knots[degree + 1]) >= 0 ||
        CompareFiniteBinary64(knots[end - 1], knots[end]) >= 0 ||
        CompareFiniteBinary64(knots[end], knots[end + 1]) >= 0) return false;

    const Rat period = SubR(D(structure.native.max, work), D(structure.native.min, work), work);
    if (Cmp(period, D(std::numeric_limits<double>::max(), work), work) > 0) return false;
    // 样条基函数在接缝处的支撑只涉及这 2*degree+1 个 knot 和 degree 个控制点。
    for (std::size_t i = 0; i <= 2 * degree; ++i)
    {
        work.Spend();
        if (Cmp(SubR(D(knots[shift + i], work), D(knots[i], work), work), period, work) != 0)
            return false;
    }
    for (std::size_t i = 0; i < degree; ++i)
    {
        work.Spend();
        const auto& first = controls[i];
        const auto& shifted = controls[shift + i];
        if (CompareFiniteBinary64(first.x, shifted.x) != 0 ||
            CompareFiniteBinary64(first.y, shifted.y) != 0 ||
            CompareFiniteBinary64(first.z, shifted.z) != 0 ||
            CompareFiniteBinary64(weights[i], weights[shift + i]) != 0) return false;
    }
    const auto first = EvaluateSeam(curve, degree, degree, structure.native.min, work);
    const std::size_t derivativeOrder = std::min(degree, std::size_t{2});
    // 简单 knot 处，三次及以上样条的二阶连续性由上面的周期对应证明。
    if (degree < 3)
    {
        const auto last = EvaluateSeam(curve, degree, end - 1, structure.native.max, work);
        for (std::size_t axis = 0; axis < first.size(); ++axis)
            for (std::size_t k = 0; k <= derivativeOrder; ++k)
                if (Cmp(first[axis][k], last[axis][k], work) != 0) return false;
    }
    // 周期契约还要求接缝导数的欧氏长度处于有限 double 范围内。
    const Rat limit = D(std::numeric_limits<double>::max(), work);
    const Rat limitSquared = MulR(limit, limit, work);
    for (std::size_t k = 1; k <= derivativeOrder; ++k)
    {
        Rat squaredLength{};
        for (const auto& axis : first)
            squaredLength = AddR(squaredLength, MulR(axis[k], axis[k], work), work);
        if (Cmp(squaredLength, limitSquared, work) > 0) return false;
    }
    return ValidatePeriodicEndpointEvaluation(curve, degree, work);
}

using ExactVector3 = std::array<Rat, 3>;

[[nodiscard]] ExactVector3 ExactVector(const SCVector3d& value, Work& work)
{
    return {D(value.x, work), D(value.y, work), D(value.z, work)};
}

[[nodiscard]] Rat DotExact(const ExactVector3& first, const ExactVector3& second, Work& work)
{
    Rat result{};
    for (std::size_t axis = 0; axis < 3; ++axis)
        result = AddR(result, MulR(first[axis], second[axis], work), work);
    return result;
}

[[nodiscard]] ExactVector3 CrossExact(const ExactVector3& first, const ExactVector3& second, Work& work)
{
    return {SubR(MulR(first[1], second[2], work), MulR(first[2], second[1], work), work),
            SubR(MulR(first[2], second[0], work), MulR(first[0], second[2], work), work),
            SubR(MulR(first[0], second[1], work), MulR(first[1], second[0], work), work)};
}

[[nodiscard]] Rat SquaredLength(const ExactVector3& value, Work& work)
{
    return DotExact(value, value, work);
}

[[nodiscard]] bool FiniteVector(const SCVector3d& value) noexcept
{
    return FiniteBinary64(value.x) && FiniteBinary64(value.y) && FiniteBinary64(value.z);
}

[[nodiscard]] bool FinitePoint(const SCPoint3d& value) noexcept
{
    return FiniteBinary64(value.x) && FiniteBinary64(value.y) && FiniteBinary64(value.z);
}

[[nodiscard]] bool FiniteLength(const Rat& squaredLength, Work& work)
{
    const Rat maximum = D(std::numeric_limits<double>::max(), work);
    return Cmp(squaredLength, MulR(maximum, maximum, work), work) <= 0;
}

[[nodiscard]] bool ValidateArcInput(const SCArcSegment3d& arc, const SCIntervald& range,
                                   const SCGeometryTolerance3d& tolerance, Work& work)
{
    if (!FinitePoint(arc.center) || !FiniteVector(arc.unitNormal) || !FiniteVector(arc.startRadialUnit) ||
        !FiniteBinary64(arc.radius) || !FiniteBinary64(arc.signedSweepRad)) return false;
    if (!ValidFiniteInterval(range.min, range.max) ||
        CompareFiniteBinary64(arc.radius, tolerance.distanceEpsilon) <= 0 ||
        CompareFiniteBinary64(arc.signedSweepRad, 0.0) == 0) return false;
    const ExactVector3 normal = ExactVector(arc.unitNormal, work);
    const ExactVector3 radial = ExactVector(arc.startRadialUnit, work);
    const Rat normalSquared = SquaredLength(normal, work);
    const Rat radialSquared = SquaredLength(radial, work);
    const Rat angle = D(tolerance.angleEpsilon, work);
    const Rat one = Integer(1);
    const Rat low = Cmp(angle, one, work) >= 0 ? Rat{} : MulR(SubR(one, angle, work), SubR(one, angle, work), work);
    const Rat highRadius = AddR(one, angle, work);
    const Rat high = MulR(highRadius, highRadius, work);
    if (Cmp(normalSquared, low, work) < 0 || Cmp(normalSquared, high, work) > 0 ||
        Cmp(radialSquared, low, work) < 0 || Cmp(radialSquared, high, work) > 0 ||
        !FiniteLength(normalSquared, work) || !FiniteLength(radialSquared, work)) return false;
    const Rat dot = Abs(DotExact(normal, radial, work));
    return Cmp(dot, angle, work) <= 0;
}

[[nodiscard]] bool ValidateConicInput(const SCAffineConic3d& conic, Work& work)
{
    if (!FinitePoint(conic.Center()) || !FiniteVector(conic.AxisU()) || !FiniteVector(conic.AxisV()) ||
        !FiniteBinary64(conic.StartAngle()) || !FiniteBinary64(conic.SweepAngle()) ||
        !ValidFiniteInterval(conic.ParameterRange().min, conic.ParameterRange().max)) return false;
    const ExactVector3 axisU = ExactVector(conic.AxisU(), work);
    const ExactVector3 axisV = ExactVector(conic.AxisV(), work);
    const Rat uSquared = SquaredLength(axisU, work);
    const Rat vSquared = SquaredLength(axisV, work);
    const Rat crossSquared = SquaredLength(CrossExact(axisU, axisV, work), work);
    return !uSquared.Zero() && !vSquared.Zero() && !crossSquared.Zero() &&
           FiniteLength(uSquared, work) && FiniteLength(vSquared, work) && FiniteLength(crossSquared, work);
}

[[nodiscard]] bool ValidLine(const SCLine3d& line, const SCIntervald& range,
                             double distanceEpsilon, Work& work)
{
    if (!line.origin.IsValid() || !line.direction.IsValid() || !ValidFiniteInterval(range.min, range.max)) return false;
    const Rat dx = D(line.direction.x, work);
    const Rat dy = D(line.direction.y, work);
    const Rat dz = D(line.direction.z, work);
    const Rat squaredLength = AddR(AddR(MulR(dx, dx, work), MulR(dy, dy, work), work),
                                   MulR(dz, dz, work), work);
    const Rat epsilon = D(distanceEpsilon, work);
    const Rat epsilonSquared = MulR(epsilon, epsilon, work);
    const Rat maxDouble = D(std::numeric_limits<double>::max(), work);
    const Rat maxSquared = MulR(maxDouble, maxDouble, work);
    return Cmp(squaredLength, epsilonSquared, work) > 0 && Cmp(squaredLength, maxSquared, work) <= 0;
}

[[nodiscard]] Point TransformRow(const SCTransform3d& transform, const SCPoint3d& point, Work& work)
{
    const std::array<double, 3> p{point.x, point.y, point.z};
    Point result{};
    for (std::size_t row = 0; row < 2; ++row)
    {
        const std::array<double, 3> coefficients = row == 0
            ? std::array<double, 3>{transform.linear.m00, transform.linear.m01, transform.linear.m02}
            : std::array<double, 3>{transform.linear.m10, transform.linear.m11, transform.linear.m12};
        Rat value = D(row == 0 ? transform.translation.x : transform.translation.y, work);
        for (std::size_t column = 0; column < 3; ++column)
            value = AddR(value, MulR(D(coefficients[column], work), D(p[column], work), work), work);
        result[row] = std::move(value);
    }
    return result;
}

using ExactPoint3 = std::array<Rat, 3>;

[[nodiscard]] ExactPoint3 ExactPoint(const SCPoint3d& center, const SCVector3d& direction,
                                     const Rat& scale, Work& work)
{
    ExactPoint3 result{};
    const std::array<double, 3> c{center.x, center.y, center.z};
    const std::array<double, 3> v{direction.x, direction.y, direction.z};
    for (std::size_t i = 0; i < result.size(); ++i)
        result[i] = AddR(D(c[i], work), MulR(D(v[i], work), scale, work), work);
    return result;
}

[[nodiscard]] Point TransformExactPoint(const SCTransform3d& transform, const ExactPoint3& point,
                                        Work& work)
{
    Point result{};
    for (std::size_t row = 0; row < result.size(); ++row)
    {
        const std::array<double, 3> coefficients = row == 0
            ? std::array<double, 3>{transform.linear.m00, transform.linear.m01, transform.linear.m02}
            : std::array<double, 3>{transform.linear.m10, transform.linear.m11, transform.linear.m12};
        Rat value = D(row == 0 ? transform.translation.x : transform.translation.y, work);
        for (std::size_t column = 0; column < point.size(); ++column)
            value = AddR(value, MulR(D(coefficients[column], work), point[column], work), work);
        result[row] = std::move(value);
    }
    return result;
}

[[nodiscard]] Point TransformExactDirection(const SCTransform3d& transform, const ExactPoint3& direction,
                                            Work& work)
{
    Point result{};
    for (std::size_t row = 0; row < result.size(); ++row)
    {
        const std::array<double, 3> coefficients = row == 0
            ? std::array<double, 3>{transform.linear.m00, transform.linear.m01, transform.linear.m02}
            : std::array<double, 3>{transform.linear.m10, transform.linear.m11, transform.linear.m12};
        Rat value{};
        for (std::size_t column = 0; column < direction.size(); ++column)
            value = AddR(value, MulR(D(coefficients[column], work), direction[column], work), work);
        result[row] = std::move(value);
    }
    return result;
}

[[nodiscard]] SCCurveRegionClipResult3d BuildConstantCurveClipResult(
    const SCIntervald& parameterRange, bool accepted)
{
    SCCurveRegionClipResult3d result{};
    result.state = accepted ? SCGeometryOperationState::HasResult : SCGeometryOperationState::NoResult;
    result.payloadValid = true;
    if (accepted)
    {
        result.payload.visibleIntervals.push_back(
            {parameterRange.min, parameterRange.max, true, true});
        result.payload.parameterErrorBound = 0.0;
        result.payload.sourceDistanceErrorBound = 0.0;
    }
    result.payload.quality = SCGeometryResultQuality::Exact;
    result.evidence.region = SCGeometryEvidenceState::Verified;
    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
    result.evidence.hit = SCGeometryEvidenceState::NotApplicable;
    result.evidence.optimality = SCGeometryEvidenceState::NotApplicable;
    result.evidence.reasons = SCGeometryFailureReason::None;
    return result;
}

struct TrigEnclosure
{
    Rat cosine;
    Rat sine;
    Rat error;
};

constexpr std::int64_t TrigScale = std::int64_t{1} << 48;

[[nodiscard]] std::uint64_t MultiplyTrigFixed(std::uint64_t a, std::uint64_t b)
{
    // 每个输入至多为 2^48。以 24 位拆分，乘积向零截断，误差小于一格。
    constexpr std::uint64_t mask = (std::uint64_t{1} << 24) - 1;
    const auto cross = (a >> 24) * (b & mask) + (b >> 24) * (a & mask);
    return (a >> 24) * (b >> 24) + ((cross + (((a & mask) * (b & mask)) >> 24)) >> 24);
}

[[nodiscard]] std::uint64_t ReducedTaylor(std::uint64_t square, bool sine, Work& work)
{
    std::uint64_t value = TrigScale;
    for (int term = 8; term >= 1; --term)
    {
        work.Spend();
        const int degree = 2 * term + (sine ? 1 : 0);
        value = TrigScale - MultiplyTrigFixed(square, value) / (degree * (degree - 1));
    }
    return value;
}

// 相邻 binary64 值严格包住 π/2。用 Machin 恒等式及 atan(1/5)、atan(1/239)
// 交错级数的首个省略项可验证该界（分别保留 16 项和 5 项）。
constexpr double kHalfPiLower = 0x1.921fb54442d18p+0;
constexpr double kHalfPiUpper = 0x1.921fb54442d19p+0;

[[nodiscard]] TrigEnclosure EncloseTrig(const Rat& phase, Work& work)
{
    if (phase.Zero()) return {Integer(1), {}, {}};

    // Machin 公式 16 atan(1/5) - 4 atan(1/239) 的交错级数分别取 16 和 5 项，
    // 用首个省略项给出上下界，可验证 π/2 严格位于这两个相邻的二进制有理数之间。
    const Rat halfPiLow = D(kHalfPiLower, work);
    const Rat halfPiHigh = D(kHalfPiUpper, work);
    for (int i = 0; i <= 20; ++i)
    {
        const int quadrant = i % 2 == 0 ? i / 2 : -(i + 1) / 2;
        const Rat factor = Integer(quadrant);
        const Rat low = SubR(phase, MulR(factor, quadrant < 0 ? halfPiLow : halfPiHigh, work), work);
        const Rat high = SubR(phase, MulR(factor, quadrant < 0 ? halfPiHigh : halfPiLow, work), work);
        if (Cmp(low, Integer(-1), work) < 0 || Cmp(high, Integer(1), work) > 0) continue;

        // 在 [-1,1] 内把约化角向零取整到 48 位定点格，比较用精确有理数。
        const Rat magnitude = Abs(CopyRat(low, work));
        const Rat scale = Integer(TrigScale);
        const Rat scaled = MulR(magnitude, scale, work);
        std::uint64_t floor = 0;
        std::uint64_t ceiling = TrigScale;
        while (floor < ceiling)
        {
            const auto mid = floor + (ceiling - floor + 1) / 2;
            if (Cmp(Integer(static_cast<std::int64_t>(mid)), scaled, work) <= 0) floor = mid;
            else ceiling = mid - 1;
        }
        const auto square = MultiplyTrigFixed(floor, floor);
        const auto sine = static_cast<std::int64_t>(MultiplyTrigFixed(floor, ReducedTaylor(square, true, work)));
        Rat c = DivR(Integer(static_cast<std::int64_t>(ReducedTaylor(square, false, work))), scale, work);
        Rat y = DivR(Integer(low.numerator.sign < 0 ? -sine : sine), scale, work);
        // 每个嵌套阶段贡献至多 2 格且不放大前项误差。32 格同时覆盖定点输入、
        // 平方、最终乘法及小于一格的 1/18! 余项。约化区间的宽度另计。
        Rat error = AddR(SubR(high, low, work), DivR(Integer(32), scale, work), work);
        switch ((quadrant + 12) % 4)
        {
        case 1: return {Negate(std::move(y)), std::move(c), std::move(error)};
        case 2: return {Negate(std::move(c)), Negate(std::move(y)), std::move(error)};
        case 3: return {std::move(y), Negate(std::move(c)), std::move(error)};
        default: return {std::move(c), std::move(y), std::move(error)};
        }
    }
    throw ProofUnavailable{};
}

// 先证明实际点命中有限边或与所有边分离。分离时按包围中心分类。
[[nodiscard]] std::optional<bool> ClassifyConicPoint(
    Point point, const Point& localU, const Point& localV, const TrigEnclosure& trig,
    const SCCurveClipRegion3d& region, Work& work)
{
    Point error{};
    for (std::size_t axis = 0; axis < 2; ++axis)
    {
        point[axis] = AddR(point[axis], AddR(MulR(localU[axis], trig.cosine, work),
                                             MulR(localV[axis], trig.sine, work), work), work);
        error[axis] = AddR(Abs(MulR(localU[axis], trig.error, work)),
                          Abs(MulR(localV[axis], trig.error, work)), work);
    }
    bool uncertain = false;
    if (!error[0].Zero() || !error[1].Zero())
        for (const auto& ring : region.rings)
            for (std::size_t i = 0; i < ring.size(); ++i)
            {
                work.Spend();
                const auto& first = ring[i];
                const auto& second = ring[(i + 1) % ring.size()];
                const Point a{D(first.x, work), D(first.y, work)};
                const Point b{D(second.x, work), D(second.y, work)};
                bool separated = false;
                bool withinEdgeBounds = true;
                for (std::size_t axis = 0; axis < 2; ++axis)
                {
                    const Rat low = SubR(point[axis], error[axis], work);
                    const Rat high = AddR(point[axis], error[axis], work);
                    if ((Cmp(high, a[axis], work) < 0 && Cmp(high, b[axis], work) < 0) ||
                        (Cmp(low, a[axis], work) > 0 && Cmp(low, b[axis], work) > 0))
                        separated = true;
                    withinEdgeBounds = withinEdgeBounds && Between(low, a[axis], b[axis], work) &&
                                       Between(high, a[axis], b[axis], work);
                }
                if (separated) continue;
                const Rat dx = SubR(b[0], a[0], work);
                const Rat dy = SubR(b[1], a[1], work);
                // 先组合边方程的系数，再包围三角函数误差，保留投影坐标之间的约束。
                const Rat sideU = Cross(dx, dy, localU[0], localU[1], work);
                const Rat sideV = Cross(dx, dy, localV[0], localV[1], work);
                const Rat uncertainty = MulR(AddR(Abs(sideU), Abs(sideV), work), trig.error, work);
                const Rat cross = Cross(a, b, point, work);
                if (cross.Zero() && uncertainty.Zero() && withinEdgeBounds) return !region.inverted;
                if (Cmp(Abs(cross), uncertainty, work) <= 0) uncertain = true;
            }
    if (uncertain) return std::nullopt;
    return InRegion(point, region, work);
}

[[nodiscard]] SCCurveRegionClipResult3d ClassifyConstantConic(
    const SCAffineConic3d& conic, const SCIntervald& parameterRange,
    std::span<const SCCurveClipRegion3d> regions, Work& work)
{
    const auto trig = EncloseTrig(D(conic.StartAngle(), work), work);
    const ExactPoint3 u = ExactVector(conic.AxisU(), work);
    const ExactPoint3 v = ExactVector(conic.AxisV(), work);
    bool uncertain = false;
    for (const auto& region : regions)
    {
        work.Spend();
        Point point = TransformRow(region.curveToLocal, conic.Center(), work);
        const Point localU = TransformExactDirection(region.curveToLocal, u, work);
        const Point localV = TransformExactDirection(region.curveToLocal, v, work);
        const auto accepted = ClassifyConicPoint(std::move(point), localU, localV, trig, region, work);
        if (accepted && !*accepted) return BuildConstantCurveClipResult(parameterRange, false);
        uncertain = uncertain || !accepted.has_value();
    }
    if (uncertain) return Failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    return BuildConstantCurveClipResult(parameterRange, true);
}

[[nodiscard]] Point TransformDirection(const SCTransform3d& transform, const SCVector3d& direction,
                                      Work& work)
{
    const std::array<double, 3> v{direction.x, direction.y, direction.z};
    Point result{};
    for (std::size_t row = 0; row < 2; ++row)
    {
        const std::array<double, 3> coefficients = row == 0
            ? std::array<double, 3>{transform.linear.m00, transform.linear.m01, transform.linear.m02}
            : std::array<double, 3>{transform.linear.m10, transform.linear.m11, transform.linear.m12};
        Rat value{};
        for (std::size_t column = 0; column < 3; ++column)
            value = AddR(value, MulR(D(coefficients[column], work), D(v[column], work), work), work);
        result[row] = std::move(value);
    }
    return result;
}

[[nodiscard]] SCCurveRegionClipResult3d BuildBoundedResult(const std::vector<RationalInterval>& inner,
                                                     const std::vector<RationalInterval>& outer,
                                                     const Rat& sourceDistancePerParameterBound,
                                                     const SCCadGeometryTolerance& tolerance,
                                                     Work& work)
{
    const auto lower = ConvertInner(inner, work);
    const auto upper = ConvertOuter(outer, work);
    if (upper.empty())
    {
        SCCurveRegionClipResult3d result{};
        result.state = SCGeometryOperationState::NoResult;
        result.payloadValid = true;
        result.payload.quality = SCGeometryResultQuality::Exact;
        result.evidence.region = SCGeometryEvidenceState::Verified;
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        result.evidence.hit = SCGeometryEvidenceState::NotApplicable;
        result.evidence.optimality = SCGeometryEvidenceState::NotApplicable;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }
    const auto uncertain = Difference(upper, lower, work);
    Rat maxParameterWidth{};
    for (const auto& interval : uncertain)
    {
        const Rat width = IntervalWidth(interval, work);
        if (Cmp(width, maxParameterWidth, work) > 0) maxParameterWidth = width;
    }
    const Rat maxSourceWidth = MulR(maxParameterWidth, sourceDistancePerParameterBound, work);
    if (!IsWithin(maxParameterWidth, tolerance.geometry.parameterEpsilon, work) ||
        !IsWithin(maxSourceWidth, tolerance.geometry.distanceEpsilon, work))
        return Failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);

    SCCurveRegionClipResult3d result{};
    result.state = SCGeometryOperationState::HasResult;
    result.payloadValid = true;
    result.payload.quality = uncertain.empty() ? SCGeometryResultQuality::Exact
                                               : SCGeometryResultQuality::VerifiedApproximation;
    for (const auto& interval : lower) result.payload.visibleIntervals.push_back(ToPublic(interval, work));
    for (const auto& interval : uncertain) result.payload.uncertainIntervals.push_back(ToPublic(interval, work));
    if (uncertain.empty())
    {
        result.payload.parameterErrorBound = 0.0;
        result.payload.sourceDistanceErrorBound = 0.0;
    }
    else
    {
        result.payload.parameterErrorBound = BracketBound(maxParameterWidth, work).upper;
        result.payload.sourceDistanceErrorBound = BracketBound(maxSourceWidth, work).upper;
        if (Cmp(D(result.payload.parameterErrorBound, work), D(tolerance.geometry.parameterEpsilon, work), work) > 0 ||
            Cmp(D(result.payload.sourceDistanceErrorBound, work), D(tolerance.geometry.distanceEpsilon, work), work) > 0)
            return Failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
    result.evidence.region = SCGeometryEvidenceState::Verified;
    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
    result.evidence.hit = SCGeometryEvidenceState::NotApplicable;
    result.evidence.optimality = SCGeometryEvidenceState::NotApplicable;
    result.evidence.reasons = SCGeometryFailureReason::None;
    return result;
}

[[nodiscard]] SCCurveRegionClipResult3d BuildResult(const std::vector<RationalInterval>& exact,
                                                     const Rat& speedBound,
                                                     const SCCadGeometryTolerance& tolerance, Work& work)
{
    return BuildBoundedResult(exact, exact, speedBound, tolerance, work);
}

enum class HarmonicRoots { IdenticallyZero, None, Tangent, Crossing };

struct Harmonic
{
    Rat offset;
    Rat u;
    Rat v;
    Rat amplitudeBound;
    HarmonicRoots roots;
};

[[nodiscard]] Harmonic MakeHarmonic(Rat offset, Rat u, Rat v, Work& work)
{
    const Rat amplitudeSquared = AddR(MulR(u, u, work), MulR(v, v, work), work);
    const int order = Cmp(MulR(offset, offset, work), amplitudeSquared, work);
    const auto roots = order > 0 ? HarmonicRoots::None : order < 0 ? HarmonicRoots::Crossing :
        amplitudeSquared.Zero() ? HarmonicRoots::IdenticallyZero : HarmonicRoots::Tangent;
    Rat amplitudeBound = AddR(Abs(CopyRat(u, work)), Abs(CopyRat(v, work)), work);
    return {std::move(offset), std::move(u), std::move(v), std::move(amplitudeBound), roots};
}

struct ConicEdge
{
    Harmonic side;
    Harmonic fromStart;
    Harmonic fromEnd;
    int insideSign;
};

struct ProjectedConic
{
    const SCCurveClipRegion3d* region;
    Point center;
    Point u;
    Point v;
    std::vector<ConicEdge> edges;
    bool convex{false};
};

void PrepareConicEdges(ProjectedConic& model, Work& work)
{
    model.convex = model.region->rings.size() == 1;
    for (const auto& ring : model.region->rings)
        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            work.SpendRootNode();
            const auto& p = ring[i];
            const auto& q = ring[(i + 1) % ring.size()];
            const Point a{D(p.x, work), D(p.y, work)};
            const Point b{D(q.x, work), D(q.y, work)};
            int sign = 0;
            if (model.convex)
                for (const auto& vertex : ring)
                {
                    work.Spend();
                    const int side = Cross(a, b, Point{D(vertex.x, work), D(vertex.y, work)}, work).numerator.sign;
                    if (side == 0) continue;
                    if (sign != 0 && sign != side)
                    {
                        model.convex = false;
                        break;
                    }
                    sign = side;
                }
            const Rat dx = SubR(b[0], a[0], work);
            const Rat dy = SubR(b[1], a[1], work);
            const auto along = [&](const Point& point) {
                return AddR(MulR(dx, point[0], work), MulR(dy, point[1], work), work);
            };
            auto side = MakeHarmonic(Cross(a, b, model.center, work), Cross(dx, dy, model.u[0], model.u[1], work),
                                     Cross(dx, dy, model.v[0], model.v[1], work), work);
            const Rat axialU = along(model.u);
            const Rat axialV = along(model.v);
            const Rat axialCenter = along(model.center);
            model.edges.push_back({std::move(side),
                MakeHarmonic(SubR(axialCenter, along(a), work), CopyRat(axialU, work), CopyRat(axialV, work), work),
                MakeHarmonic(SubR(axialCenter, along(b), work), CopyRat(axialU, work), CopyRat(axialV, work), work), sign});
        }
}

struct HarmonicSigns { int min; int max; };

[[nodiscard]] HarmonicSigns EncloseHarmonicSigns(const Harmonic& value, const TrigEnclosure& trig,
                                                  const Rat& radius, const Rat& remainder, const Rat& derivativeError, Work& work)
{
    const int offsetSign = value.offset.numerator.sign;
    if (value.roots == HarmonicRoots::IdenticallyZero) return {0, 0};
    if (value.roots == HarmonicRoots::None) return {offsetSign, offsetSign};
    const Rat center = AddR(value.offset, AddR(MulR(value.u, trig.cosine, work), MulR(value.v, trig.sine, work), work), work);
    const Rat derivative = SubR(MulR(value.v, trig.cosine, work), MulR(value.u, trig.sine, work), work);
    const Rat derivativeMagnitude = Abs(std::move(derivative));
    if (value.roots == HarmonicRoots::Tangent &&
        Cmp(derivativeMagnitude, MulR(value.amplitudeBound, derivativeError, work), work) > 0)
        return {offsetSign, offsetSign};
    const Rat error = AddR(MulR(derivativeMagnitude, radius, work), MulR(value.amplitudeBound, remainder, work), work);
    int low = SubR(center, error, work).numerator.sign;
    int high = AddR(center, error, work).numerator.sign;
    if (value.roots == HarmonicRoots::Tangent)
    {
        if (offsetSign > 0 && low < 0) low = 0;
        if (offsetSign < 0 && high > 0) high = 0;
    }
    return {low, high};
}

[[nodiscard]] std::optional<bool> ClassifyConicCell(const ProjectedConic& model, const TrigEnclosure& trig,
    const Rat& radius, const Rat& remainder, Work& work)
{
    const Rat derivativeError = AddR(trig.error, radius, work);
    bool uncertain = false;
    for (const auto& edge : model.edges)
    {
        work.SpendRootNode();
        const auto side = EncloseHarmonicSigns(edge.side, trig, radius, remainder, derivativeError, work);
        if (model.convex)
        {
            const int low = edge.insideSign > 0 ? side.min : -side.max;
            const int high = edge.insideSign > 0 ? side.max : -side.min;
            if (high < 0) return model.region->inverted;
            if (low < 0) uncertain = true;
            continue;
        }
        if (side.min > 0 || side.max < 0) continue;
        const auto first = EncloseHarmonicSigns(edge.fromStart, trig, radius, remainder, derivativeError, work);
        const auto last = EncloseHarmonicSigns(edge.fromEnd, trig, radius, remainder, derivativeError, work);
        if (first.max < 0 || last.min > 0) continue;
        if (side.min == 0 && side.max == 0 && first.min >= 0 && last.max <= 0)
            return !model.region->inverted;
        uncertain = true;
    }
    if (uncertain) return std::nullopt;
    if (model.convex) return !model.region->inverted;
    // 各有限边都与整段分离。用中点位置的包围证明连通段的归属。
    Point center{CopyRat(model.center[0], work), CopyRat(model.center[1], work)};
    return ClassifyConicPoint(std::move(center), model.u, model.v, trig, *model.region, work);
}

// 单环位于支撑线一侧。只有对应基向量的极值可能与环相交。
[[nodiscard]] std::optional<bool> AxisExtremumOnlyContact(const ProjectedConic& model, int quarterTurn, Work& work)
{
    if (model.region->rings.size() != 1) return std::nullopt;
    const auto& ring = model.region->rings.front();
    const bool sine = quarterTurn % 2 != 0;
    const bool opposite = quarterTurn >= 2;
    const Point& radial = sine ? model.v : model.u;
    const Point& tangent = sine ? model.u : model.v;
    const Point extremum{
        opposite ? SubR(model.center[0], radial[0], work) : AddR(model.center[0], radial[0], work),
        opposite ? SubR(model.center[1], radial[1], work) : AddR(model.center[1], radial[1], work)};
    for (std::size_t edge = 0; edge < ring.size(); ++edge)
    {
        work.SpendRootNode();
        const auto& first = ring[edge];
        const auto& second = ring[(edge + 1) % ring.size()];
        const Point a{D(first.x, work), D(first.y, work)};
        const Point b{D(second.x, work), D(second.y, work)};
        if (!Cross(a, b, extremum, work).Zero()) continue;
        const Rat dx = SubR(b[0], a[0], work);
        const Rat dy = SubR(b[1], a[1], work);
        if (!Cross(dx, dy, tangent[0], tangent[1], work).Zero()) continue;
        const int side = Cross(dx, dy, radial[0], radial[1], work).numerator.sign;
        if (side == 0) continue;
        bool supporting = true;
        for (const auto& vertex : ring)
        {
            work.Spend();
            const Point point{D(vertex.x, work), D(vertex.y, work)};
            if (Cross(a, b, point, work).numerator.sign == (opposite ? side : -side))
            {
                supporting = false;
                break;
            }
        }
        if (supporting) return InRegion(extremum, *model.region, work);
    }
    return std::nullopt;
}

struct DirectionPhase
{
    int quadrant;
    Rat lower;
    Rat upper;
};

// 将单位根方向转入第一轴附近，然后用叉积的符号包围其角度。
[[nodiscard]] DirectionPhase EncloseDirectionPhase(const Rat& x, const Rat& y, Work& work)
{
    const bool xDominant = Cmp(Abs(CopyRat(x, work)), Abs(CopyRat(y, work)), work) >= 0;
    const int quadrant = xDominant ? (x.numerator.sign > 0 ? 0 : 2) : (y.numerator.sign > 0 ? 1 : 3);
    const Rat forward = Abs(CopyRat(xDominant ? x : y, work));
    Rat transverse = CopyRat(xDominant ? y : x, work);
    if (quadrant == 1 || quadrant == 2) transverse = Negate(std::move(transverse));
    if (transverse.Zero()) return {quadrant, {}, {}};

    Rat low = Integer(-1);
    Rat high = Integer(1);
    const Rat amplitude = AddR(forward, Abs(CopyRat(transverse, work)), work);
    for (int step = 0; step < 40; ++step)
    {
        work.SpendRootIterations(1);
        Rat mid = Midpoint(low, high, work.numeric);
        const auto trig = EncloseTrig(mid, work);
        const Rat error = MulR(amplitude, trig.error, work);
        const Rat sign = SubR(MulR(forward, trig.sine, work), MulR(transverse, trig.cosine, work), work);
        if (Cmp(sign, error, work) > 0) high = std::move(mid);
        else if (Cmp(Negate(CopyRat(sign, work)), error, work) > 0) low = std::move(mid);
        else
        {
            // |angle-root| < 1+π/4 < 2，且真实叉积为振幅乘 sin(angle-root)。
            // 在该范围 |sin d| ≥ |d|/3，由 sin d ≥ d-d³/6 得出。
            // 符号未定时真实叉积的绝对值至多为 2*error。
            const Rat delta = DivR(MulR(Integer(6), error, work), forward, work);
            Rat innerLow = SubR(mid, delta, work);
            Rat innerHigh = AddR(mid, delta, work);
            if (Cmp(innerLow, low, work) > 0) low = std::move(innerLow);
            if (Cmp(innerHigh, high, work) < 0) high = std::move(innerHigh);
            break;
        }
    }
    return {quadrant, std::move(low), std::move(high)};
}

// 求支撑线与单位圆的两个交点方向。缩放后的平方根不超过 2。
[[nodiscard]] std::optional<std::array<DirectionPhase, 2>> EncloseCrossingPhases(const Harmonic& h, Work& work)
{
    const Rat uAbs = Abs(CopyRat(h.u, work));
    const Rat vAbs = Abs(CopyRat(h.v, work));
    const Rat& scale = Cmp(uAbs, vAbs, work) >= 0 ? uAbs : vAbs;
    const Rat a = DivR(h.u, scale, work);
    const Rat b = DivR(h.v, scale, work);
    const Rat c = DivR(h.offset, scale, work);
    const Rat squared = AddR(MulR(a, a, work), MulR(b, b, work), work);
    const Rat discriminant = SubR(squared, MulR(c, c, work), work);
    Rat low{};
    Rat high = Integer(2);
    // 方程过坐标轴时，判别式的平方根恰为另一个系数的绝对值。
    // 单独保留这个有理数可以证明零相位穿越的原生参数。
    if (Cmp(Abs(CopyRat(c, work)), Abs(CopyRat(a, work)), work) == 0)
    {
        low = Abs(CopyRat(b, work));
        high = CopyRat(low, work);
    }
    else if (Cmp(Abs(CopyRat(c, work)), Abs(CopyRat(b, work)), work) == 0)
    {
        low = Abs(CopyRat(a, work));
        high = CopyRat(low, work);
    }
    else for (int step = 0; step < 42; ++step)
    {
        work.SpendRootIterations(1);
        Rat mid = Midpoint(low, high, work.numeric);
        const int order = Cmp(MulR(mid, mid, work), discriminant, work);
        if (order == 0)
        {
            low = CopyRat(mid, work);
            high = std::move(mid);
            break;
        }
        if (order < 0) low = std::move(mid);
        else high = std::move(mid);
    }
    const Rat radialError = SubR(high, low, work);
    // 交点公式的公共正分母是 squared。除以它后，平方根包围引起的向量误差
    // 至多为 radialError / sqrt(squared) ≤ radialError，因为归一化系数至少有一项为 ±1。
    // 归一化候选向量最多再移动 radialError。单位弦对应的短弧角不超过 π/2 倍弦长。
    const Rat angleError = MulR(Integer(4), radialError, work);
    const Rat centerX = Negate(MulR(c, a, work));
    const Rat centerY = Negate(MulR(c, b, work));
    const Rat dx = MulR(b, low, work);
    const Rat dy = MulR(a, low, work);
    std::array<DirectionPhase, 2> result{};
    for (std::size_t i = 0; i < result.size(); ++i)
    {
        const Rat x = i == 0 ? SubR(centerX, dx, work) : AddR(centerX, dx, work);
        const Rat y = i == 0 ? AddR(centerY, dy, work) : SubR(centerY, dy, work);
        if (x.Zero() && y.Zero()) return std::nullopt;
        auto phase = EncloseDirectionPhase(x, y, work);
        phase.lower = SubR(phase.lower, angleError, work);
        phase.upper = AddR(phase.upper, angleError, work);
        result[i] = std::move(phase);
    }
    return result;
}

[[nodiscard]] Rat L1(const ExactVector3& value, Work& work)
{
    Rat result{};
    for (const auto& component : value)
        result = AddR(result, Abs(CopyRat(component, work)), work);
    return result;
}

[[nodiscard]] SCCurveRegionClipResult3d ClipSweptConic(
    const SCPoint3d& center, const ExactVector3& u, const ExactVector3& v,
    double start, double sweep, const SCIntervald& native, const SCIntervald& requested,
    std::span<const SCCurveClipRegion3d> regions, const SCCadGeometryTolerance& tolerance, Work& work)
{
    const Rat nativeStart = D(native.min, work);
    const Rat initialPhase = D(start, work);
    const Rat phaseRate = CompareFiniteBinary64(native.min, native.max) == 0 ? Rat{} :
        DivR(D(sweep, work), SubR(D(native.max, work), nativeStart, work), work);
    const Rat speedBound = MulR(Abs(CopyRat(phaseRate, work)), AddR(L1(u, work), L1(v, work), work), work);
    const Rat quarter = D(0.25, work);
    Rat targetWidth = MulR(D(tolerance.geometry.parameterEpsilon, work), quarter, work);
    if (!speedBound.Zero())
    {
        Rat spatialWidth = DivR(MulR(D(tolerance.geometry.distanceEpsilon, work), quarter, work), speedBound, work);
        if (Cmp(spatialWidth, targetWidth, work) < 0) targetWidth = std::move(spatialWidth);
    }
    std::vector<ProjectedConic> local;
    for (const auto& region : regions)
    {
        work.Spend();
        ProjectedConic model{&region, TransformRow(region.curveToLocal, center, work),
                             TransformExactDirection(region.curveToLocal, u, work),
                             TransformExactDirection(region.curveToLocal, v, work), {}, false};
        if (model.u[0].Zero() && model.u[1].Zero() && model.v[0].Zero() && model.v[1].Zero())
        {
            if (!InRegion(model.center, region, work)) return BuildConstantCurveClipResult(requested, false);
            continue;
        }
        local.push_back(std::move(model));
    }
    if (local.empty()) return BuildConstantCurveClipResult(requested, true);

    const auto phaseAt = [&](const Rat& t) {
        return AddR(initialPhase, MulR(phaseRate, SubR(t, nativeStart, work), work), work);
    };
    if (CompareFiniteBinary64(requested.min, requested.max) == 0)
    {
        const auto trig = EncloseTrig(phaseAt(D(requested.min, work)), work);
        bool uncertain = false;
        for (auto& model : local)
        {
            work.Spend();
            const auto accepted = ClassifyConicPoint(
                std::move(model.center), model.u, model.v, trig, *model.region, work);
            if (accepted && !*accepted) return BuildConstantCurveClipResult(requested, false);
            uncertain = uncertain || !accepted.has_value();
        }
        if (uncertain) return Failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
        return BuildConstantCurveClipResult(requested, true);
    }
    for (auto& model : local) PrepareConicEdges(model, work);

    // 支撑线切触时先证明接触点归属，再分别包围各周期根的原生参数。
    if (local.size() == 1 && !phaseRate.Zero())
    {
        int quarterTurn = 0;
        std::optional<bool> acceptsContact;
        for (; quarterTurn < 4; ++quarterTurn)
        {
            acceptsContact = AxisExtremumOnlyContact(local.front(), quarterTurn, work);
            if (acceptsContact) break;
        }
        Rat reducedLower{}, reducedUpper{};
        if (!acceptsContact && local.front().convex)
        {
            const auto& model = local.front();
            for (const auto& edge : model.edges)
            {
                work.SpendRootNode();
                const auto& side = edge.side;
                if (side.roots != HarmonicRoots::Tangent || side.offset.numerator.sign != -edge.insideSign) continue;
                // a cos θ + b sin θ = -c 且 a²+b²=c² 时，单位根方向是 (-a/c,-b/c)。
                const Rat x = Negate(DivR(side.u, side.offset, work));
                const Rat y = Negate(DivR(side.v, side.offset, work));
                const Point contact{
                    AddR(model.center[0], AddR(MulR(model.u[0], x, work), MulR(model.v[0], y, work), work), work),
                    AddR(model.center[1], AddR(MulR(model.u[1], x, work), MulR(model.v[1], y, work), work), work)};
                acceptsContact = InRegion(contact, *model.region, work);
                if (*acceptsContact != model.region->inverted)
                {
                    auto phase = EncloseDirectionPhase(x, y, work);
                    quarterTurn = phase.quadrant;
                    reducedLower = std::move(phase.lower);
                    reducedUpper = std::move(phase.upper);
                }
                break;
            }
        }
        if (acceptsContact)
        {
            const bool inverted = local.front().region->inverted;
            if (*acceptsContact == inverted) return BuildConstantCurveClipResult(requested, inverted);

            const std::vector<RationalInterval> domain{{D(requested.min, work), D(requested.max, work), true, true}};
            const Rat halfPiLow = D(kHalfPiLower, work);
            const Rat halfPiHigh = D(kHalfPiUpper, work);
            const auto parameterAt = [&](const Rat& phase) {
                return AddR(nativeStart, DivR(SubR(phase, initialPhase, work), phaseRate, work), work);
            };
            std::vector<RationalInterval> exactRoots, possibleRoots;
            // |θ| ≤ 16 且约化角在 [-1,1]，只需检查 [-10,10] 内的 π/2 倍数。
            for (int k = -3; k <= 2; ++k)
            {
                work.SpendRootNode();
                const int multiple = 4 * k + quarterTurn;
                if (multiple < -10 || multiple > 10) continue;
                const Rat factor = Integer(multiple);
                Rat low = parameterAt(AddR(reducedLower, MulR(factor, multiple < 0 ? halfPiHigh : halfPiLow, work), work));
                Rat high = parameterAt(AddR(reducedUpper, MulR(factor, multiple < 0 ? halfPiLow : halfPiHigh, work), work));
                if (phaseRate.numerator.sign < 0) std::swap(low, high);
                if (Cmp(low, high, work) == 0)
                    exactRoots.push_back({CopyRat(low, work), CopyRat(high, work), true, true});
                possibleRoots.push_back({std::move(low), std::move(high), true, true});
            }
            if (inverted)
                return BuildBoundedResult(Difference(domain, possibleRoots, work), Difference(domain, exactRoots, work),
                                          speedBound, tolerance, work);
            return BuildBoundedResult(Intersect(domain, exactRoots, work), Intersect(domain, possibleRoots, work),
                                      speedBound, tolerance, work);
        }
    }
    // 先枚举支撑线事件。整条曲线与支撑线重合时，有限边的两个端点方程取代支撑线方程。
    const Rat domainLow = D(requested.min, work);
    const Rat domainHigh = D(requested.max, work);
    std::vector<RationalInterval> rootBands;
    bool completeRootCover = !phaseRate.Zero();
    if (completeRootCover)
    {
        const Rat halfPiLow = D(kHalfPiLower, work);
        const Rat halfPiHigh = D(kHalfPiUpper, work);
        const auto parameterAt = [&](const Rat& phase) {
            return AddR(nativeStart, DivR(SubR(phase, initialPhase, work), phaseRate, work), work);
        };
        const auto append = [&](const DirectionPhase& phase) {
            for (int k = -3; k <= 2; ++k)
            {
                const int multiple = 4 * k + phase.quadrant;
                if (multiple < -10 || multiple > 10) continue;
                work.SpendRootNode();
                const Rat factor = Integer(multiple);
                Rat lo = parameterAt(AddR(phase.lower, MulR(factor, multiple < 0 ? halfPiHigh : halfPiLow, work), work));
                Rat hi = parameterAt(AddR(phase.upper, MulR(factor, multiple < 0 ? halfPiLow : halfPiHigh, work), work));
                if (phaseRate.numerator.sign < 0) std::swap(lo, hi);
                if (Cmp(hi, domainLow, work) < 0 || Cmp(lo, domainHigh, work) > 0) continue;
                if (Cmp(lo, domainLow, work) < 0) lo = CopyRat(domainLow, work);
                if (Cmp(hi, domainHigh, work) > 0) hi = CopyRat(domainHigh, work);
                rootBands.push_back({std::move(lo), std::move(hi), true, true});
            }
        };
        const auto cover = [&](const Harmonic& equation) {
            if (equation.roots == HarmonicRoots::Tangent)
            {
                const Rat x = Negate(DivR(equation.u, equation.offset, work));
                const Rat y = Negate(DivR(equation.v, equation.offset, work));
                append(EncloseDirectionPhase(x, y, work));
            }
            else if (equation.roots == HarmonicRoots::Crossing)
            {
                const auto roots = EncloseCrossingPhases(equation, work);
                if (!roots) completeRootCover = false;
                else for (const auto& root : *roots) append(root);
            }
        };
        for (const auto& model : local)
            for (const auto& edge : model.edges)
            {
                work.Spend();
                if (edge.side.roots == HarmonicRoots::IdenticallyZero)
                {
                    cover(edge.fromStart);
                    cover(edge.fromEnd);
                }
                else cover(edge.side);
            }
        rootBands = Normalize(std::move(rootBands), work);
    }
    std::vector<RationalInterval> inner, outer;
    if (completeRootCover)
    {
        const auto addCell = [&](const Rat& a, const Rat& b, bool rootBand, bool includeMin, bool includeMax) {
            work.SpendRootNode();
            const Rat middle = Midpoint(a, b, work.numeric);
            const auto trig = EncloseTrig(phaseAt(middle), work);
            // 根带外，路径连续且与全部有限边事件分离，内部代表点的归属适用于整段。
            const Rat radius = rootBand ? MulR(Abs(CopyRat(phaseRate, work)), DivR(SubR(b, a, work), Integer(2), work), work) : Rat{};
            const Rat remainder = AddR(MulR(MulR(radius, radius, work), D(0.5, work), work),
                                         MulR(AddR(Integer(1), radius, work), trig.error, work), work);
            bool uncertain = false;
            for (const auto& model : local)
            {
                const auto accepted = ClassifyConicCell(model, trig, radius, remainder, work);
                if (accepted && !*accepted) return;
                uncertain = uncertain || !accepted.has_value();
            }
            outer.push_back({CopyRat(a, work), CopyRat(b, work), includeMin, includeMax});
            if (!uncertain) inner.push_back(CopyInterval(outer.back(), work));
        };
        const Rat* cursor = &domainLow;
        bool first = true;
        for (const auto& band : rootBands)
        {
            if (Cmp(*cursor, band.min, work) < 0) addCell(*cursor, band.min, false, first, false);
            addCell(band.min, band.max, true, true, true);
            cursor = &band.max;
            first = false;
        }
        if (first || Cmp(*cursor, domainHigh, work) < 0) addCell(*cursor, domainHigh, false, first, true);
        return BuildBoundedResult(Normalize(std::move(inner), work), Normalize(std::move(outer), work),
                                  speedBound, tolerance, work);
    }
    const auto visit = [&](const Rat& a, const Rat& b, std::size_t depth) -> std::optional<Rat>
    {
        work.SpendRootNode();
        Rat middle = Midpoint(a, b, work.numeric);
        const Rat phase = phaseAt(middle);
        const Rat width = SubR(b, a, work);
        const Rat radius = MulR(Abs(CopyRat(phaseRate, work)), MulR(width, D(0.5, work), work), work);
        const auto trig = EncloseTrig(phase, work);
        const Rat remainder = AddR(MulR(MulR(radius, radius, work), D(0.5, work), work),
                                      MulR(AddR(Integer(1), radius, work), trig.error, work), work);
        bool unclear = false;
        for (const auto& model : local)
        {
            work.Spend();
            const auto accepted = ClassifyConicCell(model, trig, radius, remainder, work);
            if (accepted && !*accepted) return std::nullopt;
            unclear = unclear || !accepted.has_value();
        }
        if (!unclear)
        {
            inner.push_back({CopyRat(a, work), CopyRat(b, work), true, true});
            outer.push_back(CopyInterval(inner.back(), work));
            return std::nullopt;
        }
        if (width.Zero()) throw ProofUnavailable{};
        if (Cmp(width, targetWidth, work) <= 0)
        {
            outer.push_back({CopyRat(a, work), CopyRat(b, work), true, true});
            return std::nullopt;
        }
        if (depth >= tolerance.maxSubdivisionDepth) throw BudgetExhausted{};
        work.SpendRootIterations(1);
        return middle;
    };
    struct Cell { Rat min; Rat max; std::size_t depth; };
    std::vector<Cell> pending;
    pending.push_back({D(requested.min, work), D(requested.max, work), 0});
    while (!pending.empty())
    {
        work.Spend();
        Cell cell = std::move(pending.back());
        pending.pop_back();
        if (auto middle = visit(cell.min, cell.max, cell.depth))
        {
            pending.push_back({CopyRat(*middle, work), std::move(cell.max), cell.depth + 1});
            pending.push_back({std::move(cell.min), std::move(*middle), cell.depth + 1});
        }
    }
    return BuildBoundedResult(Normalize(std::move(inner), work), Normalize(std::move(outer), work),
                              speedBound, tolerance, work);
}

[[nodiscard]] Rat DegreeOneParameterToChordFraction(
    const Rat& parameter, const Rat& spanStart, const Rat& spanEnd,
    const Rat& startWeight, const Rat& endWeight, Work& work)
{
    const Rat unit = DivR(SubR(parameter, spanStart, work), SubR(spanEnd, spanStart, work), work);
    const Rat weightedUnit = MulR(unit, endWeight, work);
    const Rat denominator = AddR(MulR(SubR(Integer(1), unit, work), startWeight, work),
                                weightedUnit, work);
    return DivR(weightedUnit, denominator, work);
}

[[nodiscard]] Rat DegreeOneChordFractionToParameter(
    const Rat& fraction, const Rat& spanStart, const Rat& spanEnd,
    const Rat& startWeight, const Rat& endWeight, Work& work)
{
    const Rat weightedFraction = MulR(fraction, startWeight, work);
    const Rat denominator = AddR(MulR(SubR(Integer(1), fraction, work), endWeight, work),
                                weightedFraction, work);
    const Rat unit = DivR(weightedFraction, denominator, work);
    return AddR(spanStart, MulR(unit, SubR(spanEnd, spanStart, work), work), work);
}

[[nodiscard]] SCCurveRegionClipResult3d ClipDegreeOneNurbs(
    const SCNurbsCurve3d& curve, const SCIntervald& parameterRange,
    std::span<const SCCurveClipRegion3d> regions, const SCCadGeometryTolerance& tolerance,
    Work& work)
{
    const auto& knots = curve.Knots();
    const auto& controls = curve.ControlPoints();
    const auto& weights = curve.Weights();
    std::vector<RationalInterval> visible;
    Rat maximumDistancePerParameter{};
    bool havePreviousSpan = false;
    std::size_t previousEndControl = 0;
    for (std::size_t spanIndex = 1; spanIndex < controls.size(); ++spanIndex)
    {
        work.Spend();
        if (CompareFiniteBinary64(knots[spanIndex], knots[spanIndex + 1]) >= 0) continue;
        const std::size_t startControl = spanIndex - 1;
        const std::size_t endControl = spanIndex;
        if (havePreviousSpan)
        {
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                const double previous = axis == 0 ? controls[previousEndControl].x
                                       : axis == 1 ? controls[previousEndControl].y
                                                   : controls[previousEndControl].z;
                const double current = axis == 0 ? controls[startControl].x
                                      : axis == 1 ? controls[startControl].y
                                                  : controls[startControl].z;
                work.Spend();
                if (Cmp(D(previous, work), D(current, work), work) != 0)
                    return Failure(SCGeometryOperationState::Unknown,
                                   SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof);
            }
        }
        havePreviousSpan = true;
        previousEndControl = endControl;

        const int lowOrder = CompareFiniteBinary64(parameterRange.min, knots[spanIndex]);
        const int highOrder = CompareFiniteBinary64(parameterRange.max, knots[spanIndex + 1]);
        if (lowOrder >= 0 && CompareFiniteBinary64(parameterRange.min, knots[spanIndex + 1]) > 0) continue;
        if (highOrder <= 0 && CompareFiniteBinary64(parameterRange.max, knots[spanIndex]) < 0) continue;
        const double clippedLow = lowOrder > 0 ? parameterRange.min : knots[spanIndex];
        const double clippedHigh = highOrder < 0 ? parameterRange.max : knots[spanIndex + 1];
        if (CompareFiniteBinary64(clippedLow, clippedHigh) > 0) continue;

        const Rat spanStart = D(knots[spanIndex], work);
        const Rat spanEnd = D(knots[spanIndex + 1], work);
        const Rat startWeight = D(weights[startControl], work);
        const Rat endWeight = D(weights[endControl], work);
        const Rat chordLow = DegreeOneParameterToChordFraction(
            D(clippedLow, work), spanStart, spanEnd, startWeight, endWeight, work);
        const Rat chordHigh = DegreeOneParameterToChordFraction(
            D(clippedHigh, work), spanStart, spanEnd, startWeight, endWeight, work);

        const auto exactControl = [&](std::size_t index)
        {
            return ExactPoint3{D(controls[index].x, work), D(controls[index].y, work),
                               D(controls[index].z, work)};
        };
        const ExactPoint3 startPoint = exactControl(startControl);
        const ExactPoint3 endPoint = exactControl(endControl);
        ExactPoint3 chord{};
        Rat chordLengthL1{};
        for (std::size_t axis = 0; axis < chord.size(); ++axis)
        {
            chord[axis] = SubR(endPoint[axis], startPoint[axis], work);
            chordLengthL1 = AddR(chordLengthL1, Abs(CopyRat(chord[axis], work)), work);
        }
        const Rat startWeightOverEnd = DivR(startWeight, endWeight, work);
        const Rat weightRatio = Cmp(startWeight, endWeight, work) >= 0
                                    ? startWeightOverEnd : DivR(endWeight, startWeight, work);
        const Rat speedBound = DivR(MulR(weightRatio, chordLengthL1, work),
                                    SubR(spanEnd, spanStart, work), work);
        if (Cmp(speedBound, maximumDistancePerParameter, work) > 0)
            maximumDistancePerParameter = CopyRat(speedBound, work);

        std::vector<RationalInterval> spanVisible{{CopyRat(chordLow, work), CopyRat(chordHigh, work), true, true}};
        for (const auto& region : regions)
        {
            work.Spend();
            const Point origin = TransformExactPoint(region.curveToLocal, startPoint, work);
            const Point direction = TransformExactDirection(region.curveToLocal, chord, work);
            spanVisible = Intersect(spanVisible,
                RegionIntervals(origin, direction, chordLow, chordHigh, region, work), work);
            if (spanVisible.empty()) break;
        }
        for (const auto& interval : spanVisible)
        {
            work.Spend();
            visible.push_back({
                DegreeOneChordFractionToParameter(interval.min, spanStart, spanEnd,
                                                  startWeight, endWeight, work),
                DegreeOneChordFractionToParameter(interval.max, spanStart, spanEnd,
                                                  startWeight, endWeight, work),
                interval.includeMin, interval.includeMax});
        }
    }
    return BuildResult(Normalize(std::move(visible), work), maximumDistancePerParameter,
                       tolerance, work);
}

using Matrix3 = std::array<std::array<Rat, 3>, 3>;
using Vector3 = std::array<Rat, 3>;

struct ExactAffine
{
    Matrix3 linear{};
    Vector3 translation{};
};

[[nodiscard]] ExactAffine IdentityAffine()
{
    ExactAffine result{};
    for (std::size_t i = 0; i < 3; ++i)
        result.linear[i][i] = Integer(1);
    return result;
}

[[nodiscard]] ExactAffine ExactTransform(const SCTransform3d& transform, Work& work)
{
    work.Spend(12);
    if (!transform.IsValid()) throw InvalidInputDetected{};
    const double values[3][3] = {
        {transform.linear.m00, transform.linear.m01, transform.linear.m02},
        {transform.linear.m10, transform.linear.m11, transform.linear.m12},
        {transform.linear.m20, transform.linear.m21, transform.linear.m22}};
    const double offsets[3] = {transform.translation.x, transform.translation.y, transform.translation.z};
    ExactAffine result{};
    for (std::size_t row = 0; row < 3; ++row)
    {
        work.Spend();
        result.translation[row] = D(offsets[row], work);
        for (std::size_t column = 0; column < 3; ++column)
        {
            work.Spend();
            result.linear[row][column] = D(values[row][column], work);
        }
    }
    return result;
}

[[nodiscard]] ExactAffine Compose(const ExactAffine& outer, const ExactAffine& inner, Work& work)
{
    ExactAffine result{};
    for (std::size_t row = 0; row < 3; ++row)
    {
        for (std::size_t column = 0; column < 3; ++column)
        {
            Rat value{};
            for (std::size_t k = 0; k < 3; ++k)
                value = AddR(value, MulR(outer.linear[row][k], inner.linear[k][column], work), work);
            result.linear[row][column] = std::move(value);
        }
        Rat offset = CopyRat(outer.translation[row], work);
        for (std::size_t k = 0; k < 3; ++k)
            offset = AddR(offset, MulR(outer.linear[row][k], inner.translation[k], work), work);
        result.translation[row] = std::move(offset);
    }
    return result;
}

[[nodiscard]] ExactAffine ComposeChain(std::span<const SCTransform3d> chain, Work& work)
{
    ExactAffine result = IdentityAffine();
    for (const auto& transform : chain)
    {
        work.Spend();
        result = Compose(ExactTransform(transform, work), result, work);
    }
    return result;
}

[[nodiscard]] Rat Minor(const Matrix3& matrix, std::size_t row0, std::size_t row1,
                        std::size_t col0, std::size_t col1, Work& work)
{
    return SubR(MulR(matrix[row0][col0], matrix[row1][col1], work),
                MulR(matrix[row0][col1], matrix[row1][col0], work), work);
}

[[nodiscard]] Rat Determinant(const Matrix3& matrix, Work& work)
{
    const Rat first = MulR(matrix[0][0], Minor(matrix, 1, 2, 1, 2, work), work);
    const Rat second = MulR(matrix[0][1], Minor(matrix, 1, 2, 0, 2, work), work);
    const Rat third = MulR(matrix[0][2], Minor(matrix, 1, 2, 0, 1, work), work);
    return AddR(SubR(first, second, work), third, work);
}

[[nodiscard]] Matrix3 Adjugate(const Matrix3& matrix, Work& work)
{
    Matrix3 result{};
    for (std::size_t row = 0; row < 3; ++row)
        for (std::size_t column = 0; column < 3; ++column)
        {
            work.Spend();
            std::array<std::size_t, 2> rows{};
            std::array<std::size_t, 2> columns{};
            std::size_t rowIndex = 0;
            std::size_t columnIndex = 0;
            for (std::size_t index = 0; index < 3; ++index)
            {
                if (index != row) rows[rowIndex++] = index;
                if (index != column) columns[columnIndex++] = index;
            }
            Rat cofactor = Minor(matrix, rows[0], rows[1], columns[0], columns[1], work);
            if ((row + column) % 2) cofactor = Negate(std::move(cofactor));
            result[column][row] = std::move(cofactor);
        }
    return result;
}

// 两条链按由内向外排列。逐一证明每个被消去的共同外层因子可逆。
void CancelSharedOuterTransforms(std::span<const SCTransform3d>& source,
                                  std::span<const SCTransform3d>& clip, Work& work)
{
    while (!source.empty() && !clip.empty())
    {
        const auto& a = source.back();
        const auto& b = clip.back();
        if (!a.IsValid() || !b.IsValid()) throw InvalidInputDetected{};
        work.Spend(12);
        const auto values = [](const SCTransform3d& t) {
            const auto& m = t.linear;
            return std::array{m.m00, m.m01, m.m02, m.m10, m.m11, m.m12, m.m20, m.m21, m.m22,
                              t.translation.x, t.translation.y, t.translation.z};
        };
        const auto lhs = values(a);
        const auto rhs = values(b);
        bool equal = true;
        for (std::size_t i = 0; i < lhs.size(); ++i)
            if (CompareFiniteBinary64(lhs[i], rhs[i]) != 0)
            {
                equal = false;
                break;
            }
        if (!equal || Determinant(ExactTransform(a, work).linear, work).Zero()) return;
        source = source.first(source.size() - 1);
        clip = clip.first(clip.size() - 1);
    }
}

[[nodiscard]] ExactAffine MakeExactClipPlane(const SCPoint3d& origin, const SCVector3d& axisU,
                                            const SCVector3d& axisV, Work& work)
{
    auto u = ExactVector(axisU, work);
    auto v = ExactVector(axisV, work);
    auto normal = CrossExact(u, v, work);
    ExactAffine plane{};
    plane.translation = {D(origin.x, work), D(origin.y, work), D(origin.z, work)};
    for (std::size_t row = 0; row < 3; ++row)
        plane.linear[row] = {std::move(u[row]), std::move(v[row]), std::move(normal[row])};
    return plane;
}

// 每行前三项是线性系数的分子，最后一项是平移分子。
[[nodiscard]] std::array<Rat, 4> MappingNumerators(const ExactAffine& source, const ExactAffine& clip,
                                                  const Vector3& adjugateRow, Work& work)
{
    std::array<Rat, 4> numerators{};
    for (std::size_t k = 0; k < 3; ++k)
    {
        for (std::size_t column = 0; column < 3; ++column)
            numerators[column] = AddR(numerators[column], MulR(adjugateRow[k], source.linear[k][column], work), work);
        numerators[3] = AddR(numerators[3],
            MulR(adjugateRow[k], SubR(source.translation[k], clip.translation[k], work), work), work);
    }
    return numerators;
}

[[nodiscard]] bool MappingMatches(const ExactAffine& source, const ExactAffine& clip,
                                  const ExactAffine& candidate, Work& work)
{
    const Rat determinant = Determinant(clip.linear, work);
    if (determinant.Zero()) return false;
    const Matrix3 adjugate = Adjugate(clip.linear, work);
    for (std::size_t row = 0; row < 2; ++row)
    {
        const auto numerators = MappingNumerators(source, clip, adjugate[row], work);
        for (std::size_t column = 0; column < 3; ++column)
            if (Cmp(MulR(determinant, candidate.linear[row][column], work), numerators[column], work) != 0)
                return false;
        if (Cmp(MulR(determinant, candidate.translation[row], work), numerators[3], work) != 0)
            return false;
    }
    return true;
}

[[nodiscard]] SCGeometryPredicateResult3d Predicate(bool value)
{
    SCGeometryPredicateResult3d result{};
    result.state = SCGeometryOperationState::HasResult;
    result.payloadValid = true;
    result.value = value;
    result.evidence.region = SCGeometryEvidenceState::Verified;
    result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
    result.evidence.reasons = SCGeometryFailureReason::None;
    return result;
}

[[nodiscard]] SCGeometryPredicateResult3d PredicateFailure(SCGeometryOperationState state,
                                                             SCGeometryFailureReason reason)
{
    SCGeometryPredicateResult3d result{};
    result.state = state;
    result.payloadValid = false;
    result.evidence.region = state == SCGeometryOperationState::Unknown
                                 ? SCGeometryEvidenceState::Unknown : SCGeometryEvidenceState::NotApplicable;
    result.evidence.negativeCompleteness = result.evidence.region;
    result.evidence.reasons = reason;
    return result;
}

} // namespace

SCCurveRegionClipResult3d ClipCurveToPolygonRegionsWithStatus(
    const SCCadCurve3d& curve, const SCIntervald& parameterRange,
    std::span<const SCCurveClipRegion3d> regions, const SCCadGeometryTolerance& tolerance,
    std::size_t maxWork)
{
    if (!ValidClipTolerance(tolerance) || maxWork == 0 || !curve.SourceCurve())
        return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
    if (!ValidFiniteInterval(parameterRange.min, parameterRange.max))
        return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);

    Work work(maxWork, tolerance.maxRootIsolationNodes, tolerance.maxRootIsolationIterations);
    try
    {
        const ISCCurve3d* source = curve.SourceCurve();
        const auto makePassThrough = [&](const SCIntervald& native)
        {
            if (!ValidFiniteInterval(native.min, native.max) || CompareFiniteBinary64(parameterRange.min, native.min) < 0 || CompareFiniteBinary64(parameterRange.max, native.max) > 0)
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            SCCurveRegionClipResult3d result{};
            result.state = SCGeometryOperationState::HasResult;
            result.payloadValid = true;
            result.payload.visibleIntervals.push_back({parameterRange.min, parameterRange.max, true, true});
            result.payload.quality = SCGeometryResultQuality::Exact;
            result.payload.parameterErrorBound = 0.0;
            result.payload.sourceDistanceErrorBound = 0.0;
            result.evidence.region = SCGeometryEvidenceState::Verified;
            result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
            result.evidence.hit = SCGeometryEvidenceState::NotApplicable;
            result.evidence.optimality = SCGeometryEvidenceState::NotApplicable;
            result.evidence.reasons = SCGeometryFailureReason::None;
            return result;
        };

        if (const auto* nurbs = dynamic_cast<const SCNurbsCurve3d*>(source))
        {
            const NurbsPreflightResult validation = ValidateNurbsStructure(*nurbs, work);
            if (!validation.valid)
                return Failure(SCGeometryOperationState::InvalidInput, validation.reason);
            if (!ValidFiniteInterval(validation.native.min, validation.native.max) ||
                CompareFiniteBinary64(parameterRange.min, validation.native.min) < 0 ||
                CompareFiniteBinary64(parameterRange.max, validation.native.max) > 0)
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            if (!regions.empty())
                if (const auto reason = ValidateRegionStack(regions, work))
                    return Failure(SCGeometryOperationState::InvalidInput, *reason);
            if (validation.periodic)
            {
                if (!regions.empty())
                    return Failure(SCGeometryOperationState::Unknown,
                                   SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof);
                if (!ProvePeriodicNurbsSeam(*nurbs, validation, work))
                    return Failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
            }
            if (regions.empty()) return makePassThrough(validation.native);
            if (validation.degree == 1)
                return ClipDegreeOneNurbs(*nurbs, parameterRange, regions, tolerance, work);
            return Failure(SCGeometryOperationState::Unknown,
                           SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof);
        }

        SCArcSegment3d arc{};
        if (curve.TryGetArcSegment(arc))
        {
            work.Spend(64);
            const SCIntervald native = source->ParameterRange();
            if (!ValidFiniteInterval(native.min, native.max) ||
                CompareFiniteBinary64(parameterRange.min, native.min) < 0 ||
                CompareFiniteBinary64(parameterRange.max, native.max) > 0)
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            if (!ValidateArcInput(arc, native, tolerance.geometry, work))
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
            if (regions.empty()) return makePassThrough(native);
            if (const auto reason = ValidateRegionStack(regions, work))
                return Failure(SCGeometryOperationState::InvalidInput, *reason);
            if (CompareFiniteBinary64(arc.signedSweepRad, -8.0) < 0 ||
                CompareFiniteBinary64(arc.signedSweepRad, 8.0) > 0)
                return Failure(SCGeometryOperationState::Unknown,
                               SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof);
            if (CompareFiniteBinary64(parameterRange.min, parameterRange.max) == 0 &&
                CompareFiniteBinary64(parameterRange.min, native.min) == 0)
            {
                const Rat radius = D(arc.radius, work);
                const ExactPoint3 point = ExactPoint(arc.center, arc.startRadialUnit, radius, work);
                bool accepted = true;
                for (const auto& region : regions)
                {
                    work.Spend();
                    if (!InRegion(TransformExactPoint(region.curveToLocal, point, work), region, work))
                    {
                        accepted = false;
                        break;
                    }
                }
                return BuildConstantCurveClipResult(parameterRange, accepted);
            }
            auto u = ExactVector(arc.startRadialUnit, work);
            auto v = CrossExact(ExactVector(arc.unitNormal, work), u, work);
            const Rat radius = D(arc.radius, work);
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                u[axis] = MulR(u[axis], radius, work);
                v[axis] = MulR(v[axis], radius, work);
            }
            return ClipSweptConic(arc.center, u, v, 0.0, arc.signedSweepRad, native,
                                  parameterRange, regions, tolerance, work);
        }

        if (const auto* conic = dynamic_cast<const SCAffineConic3d*>(source))
        {
            work.Spend(64);
            const SCIntervald native = conic->ParameterRange();
            if (!ValidFiniteInterval(native.min, native.max) ||
                CompareFiniteBinary64(parameterRange.min, native.min) < 0 ||
                CompareFiniteBinary64(parameterRange.max, native.max) > 0)
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            if (!ValidateConicInput(*conic, work))
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
            if (regions.empty()) return makePassThrough(native);
            if (const auto reason = ValidateRegionStack(regions, work))
                return Failure(SCGeometryOperationState::InvalidInput, *reason);
            if (CompareFiniteBinary64(conic->StartAngle(), -8.0) >= 0 &&
                CompareFiniteBinary64(conic->StartAngle(), 8.0) <= 0 &&
                CompareFiniteBinary64(conic->SweepAngle(), -8.0) >= 0 &&
                CompareFiniteBinary64(conic->SweepAngle(), 8.0) <= 0 &&
                (CompareFiniteBinary64(conic->SweepAngle(), 0.0) == 0 ||
                 (CompareFiniteBinary64(parameterRange.min, parameterRange.max) == 0 &&
                  CompareFiniteBinary64(parameterRange.min, native.min) == 0)))
                return ClassifyConstantConic(*conic, parameterRange, regions, work);
            if (CompareFiniteBinary64(conic->StartAngle(), -8.0) >= 0 &&
                CompareFiniteBinary64(conic->StartAngle(), 8.0) <= 0 &&
                CompareFiniteBinary64(conic->SweepAngle(), -8.0) >= 0 &&
                CompareFiniteBinary64(conic->SweepAngle(), 8.0) <= 0)
                return ClipSweptConic(conic->Center(), ExactVector(conic->AxisU(), work),
                                      ExactVector(conic->AxisV(), work), conic->StartAngle(), conic->SweepAngle(),
                                      native, parameterRange, regions, tolerance, work);
            return Failure(SCGeometryOperationState::Unknown,
                           SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof);
        }

        if (const auto* lineCurve = dynamic_cast<const SCLineCurve3d*>(source))
        {
            work.Spend(6);
            const SCLine3d line = lineCurve->Line();
            const SCIntervald native = lineCurve->ParameterRange();
            if (!ValidFiniteInterval(native.min, native.max))
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            if (CompareFiniteBinary64(parameterRange.min, native.min) < 0 || CompareFiniteBinary64(parameterRange.max, native.max) > 0)
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            if (!line.origin.IsValid() || !line.direction.IsValid())
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
            if (!ValidLine(line, native, tolerance.geometry.distanceEpsilon, work))
                return Failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
            if (regions.empty()) return makePassThrough(native);

            if (const auto reason = ValidateRegionStack(regions, work))
                return Failure(SCGeometryOperationState::InvalidInput, *reason);

            std::vector<RationalInterval> visible{{D(parameterRange.min, work), D(parameterRange.max, work), true, true}};
            for (const auto& region : regions)
            {
                work.Spend();
                const Point origin = TransformRow(region.curveToLocal, line.origin, work);
                const Point direction = TransformDirection(region.curveToLocal, line.direction, work);
                visible = Intersect(visible,
                    RegionIntervals(origin, direction, D(parameterRange.min, work), D(parameterRange.max, work), region, work),
                    work);
                if (visible.empty()) break;
            }
            const Rat sourceDistancePerParameter = AddR(
                AddR(Abs(D(line.direction.x, work)), Abs(D(line.direction.y, work)), work),
                Abs(D(line.direction.z, work)), work);
            return BuildResult(visible, sourceDistancePerParameter, tolerance, work);
        }

        if (!regions.empty())
            if (const auto reason = ValidateRegionStack(regions, work))
                return Failure(SCGeometryOperationState::InvalidInput, *reason);
        return Failure(SCGeometryOperationState::Unknown,
                       SCGeometryFailureReason::UnsupportedCurve | SCGeometryFailureReason::NoProof);
    }
    catch (const BudgetExhausted&)
    {
        return Failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const ProofUnavailable&)
    {
        return Failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCCurveRegionClipCapabilities GetCurveRegionClipCapabilities()
{
    SCCurveRegionClipCapabilities result{};
    result.line = true;
    result.arc = true;
    result.affineConic = true;
    result.nonPeriodicContinuousDegreeOneRationalNurbs = true;
    return result;
}

SCGeometryPredicateResult3d VerifyCurveToClipMappingWithStatus(
    std::span<const SCTransform3d> sourceToProjectChain,
    std::span<const SCTransform3d> clipToProjectChain,
    const SCTransform3d& curveToLocal, std::size_t maxWork)
{
    if (maxWork == 0)
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
    if (!curveToLocal.IsValid())
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    Work work(maxWork);
    try
    {
        CancelSharedOuterTransforms(sourceToProjectChain, clipToProjectChain, work);
        const ExactAffine source = ComposeChain(sourceToProjectChain, work);
        const ExactAffine clip = ComposeChain(clipToProjectChain, work);
        const ExactAffine candidate = ExactTransform(curveToLocal, work);
        return Predicate(MappingMatches(source, clip, candidate, work));
    }
    catch (const BudgetExhausted&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const InvalidInputDetected&)
    {
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    }
    catch (const ProofUnavailable&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCGeometryPredicateResult3d VerifyCurveToClipMappingWithStatus(
    std::span<const SCTransform3d> sourceToProjectChain,
    std::span<const SCTransform3d> clipOwnerToProjectChain,
    const SCPoint3d& clipOrigin, const SCVector3d& clipU, const SCVector3d& clipV,
    const SCTransform3d& curveToLocal, std::size_t maxWork)
{
    if (maxWork == 0)
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
    if (!FinitePoint(clipOrigin) || !FiniteVector(clipU) || !FiniteVector(clipV) || !curveToLocal.IsValid())
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    Work work(maxWork);
    try
    {
        CancelSharedOuterTransforms(sourceToProjectChain, clipOwnerToProjectChain, work);
        const ExactAffine source = ComposeChain(sourceToProjectChain, work);
        const ExactAffine owner = ComposeChain(clipOwnerToProjectChain, work);
        const ExactAffine candidate = ExactTransform(curveToLocal, work);
        const ExactAffine plane = MakeExactClipPlane(clipOrigin, clipU, clipV, work);
        return Predicate(MappingMatches(source, Compose(owner, plane, work), candidate, work));
    }
    catch (const BudgetExhausted&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const InvalidInputDetected&)
    {
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    }
    catch (const ProofUnavailable&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCCurveToClipMappingResult3d BuildCurveToClipMappingWithStatus(
    std::span<const SCTransform3d> sourceToProjectChain,
    std::span<const SCTransform3d> clipOwnerToProjectChain,
    const SCPoint3d& clipOrigin, const SCVector3d& clipU, const SCVector3d& clipV,
    std::size_t maxWork)
{
    const auto failure = [](SCGeometryOperationState state, SCGeometryFailureReason reason)
    {
        const auto diagnostic = PredicateFailure(state, reason);
        return SCCurveToClipMappingResult3d{state, false, {}, diagnostic.evidence};
    };
    if (maxWork == 0)
        return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
    if (!FinitePoint(clipOrigin) || !FiniteVector(clipU) || !FiniteVector(clipV))
        return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    Work work(maxWork);
    try
    {
        CancelSharedOuterTransforms(sourceToProjectChain, clipOwnerToProjectChain, work);
        const ExactAffine source = ComposeChain(sourceToProjectChain, work);
        const ExactAffine clip = Compose(ComposeChain(clipOwnerToProjectChain, work),
                                        MakeExactClipPlane(clipOrigin, clipU, clipV, work), work);
        const Rat determinant = Determinant(clip.linear, work);
        if (determinant.Zero())
            return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);

        const Matrix3 adjugate = Adjugate(clip.linear, work);
        std::array<std::array<double, 4>, 2> values{};
        for (std::size_t row = 0; row < values.size(); ++row)
        {
            const auto numerators = MappingNumerators(source, clip, adjugate[row], work);
            for (std::size_t column = 0; column < numerators.size(); ++column)
            {
                const auto bracket = BracketBound(DivR(numerators[column], determinant, work), work);
                if (!bracket.exact)
                    return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::Unrepresentable);
                values[row][column] = bracket.lower;
            }
        }
        const SCTransform3d mapping{
            {values[0][0], values[0][1], values[0][2], values[1][0], values[1][1], values[1][2], 0, 0, 0},
            {values[0][3], values[1][3], 0}};
        return {SCGeometryOperationState::HasResult, true, mapping, Predicate(true).evidence};
    }
    catch (const BudgetExhausted&)
    {
        return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const InvalidInputDetected&)
    {
        return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    }
    catch (const ProofUnavailable&)
    {
        return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCClipDistanceBoundResult3d BoundCurveClipDistanceWithStatus(
    std::span<const SCTransform3d> sourceToTargetChain, double sourceDistanceErrorBound,
    std::size_t maxWork)
{
    const auto failure = [](SCGeometryOperationState state, SCGeometryFailureReason reason)
    {
        return SCClipDistanceBoundResult3d{state, false, 0.0, PredicateFailure(state, reason).evidence};
    };
    if (maxWork == 0 || !FiniteBinary64(sourceDistanceErrorBound) ||
        CompareFiniteBinary64(sourceDistanceErrorBound, 0.0) < 0)
        return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);

    Work work(maxWork);
    try
    {
        // 平移不影响距离。只组合原始线性因子，保留中间结果的精确值。
        auto linear = IdentityAffine();
        for (const auto& transform : sourceToTargetChain)
        {
            work.Spend();
            if (!transform.IsValid()) throw InvalidInputDetected{};
            linear = Compose(ExactTransform({transform.linear, {}}, work), linear, work);
        }

        Rat frobeniusSquared{};
        std::array<Rat, 3> columns{};
        Rat maxRow{};
        for (const auto& row : linear.linear)
        {
            Rat rowSum{};
            for (std::size_t column = 0; column < row.size(); ++column)
            {
                const Rat magnitude = Abs(CopyRat(row[column], work));
                frobeniusSquared = AddR(frobeniusSquared, MulR(magnitude, magnitude, work), work);
                rowSum = AddR(rowSum, magnitude, work);
                columns[column] = AddR(columns[column], magnitude, work);
            }
            if (Cmp(rowSum, maxRow, work) > 0) maxRow = std::move(rowSum);
        }
        Rat maxColumn{};
        for (auto& column : columns)
            if (Cmp(column, maxColumn, work) > 0) maxColumn = std::move(column);
        const Rat inducedSquared = MulR(maxRow, maxColumn, work);
        const Rat& normSquared = Cmp(inducedSquared, frobeniusSquared, work) < 0 ? inducedSquared : frobeniusSquared;
        const Rat distance = D(sourceDistanceErrorBound, work);
        const Rat boundSquared = MulR(normSquared, MulR(distance, distance, work), work);
        const auto covers = [&](double candidate)
        {
            const Rat exact = D(candidate, work);
            return Cmp(MulR(exact, exact, work), boundSquared, work) >= 0;
        };
        const double largest = std::numeric_limits<double>::max();
        if (!covers(largest))
            return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::Unrepresentable);

        // 比较平方值，避免先舍入范数，也避免平方的浮点溢出或下溢。
        std::uint64_t low = OrderedKey(0.0);
        std::uint64_t high = OrderedKey(largest);
        while (low < high)
        {
            work.Spend();
            const std::uint64_t mid = low + (high - low) / 2;
            if (covers(FromOrderedKey(mid))) high = mid;
            else low = mid + 1;
        }
        return {SCGeometryOperationState::HasResult, true, FromOrderedKey(low), Predicate(true).evidence};
    }
    catch (const InvalidInputDetected&)
    {
        return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    }
    catch (const BudgetExhausted&)
    {
        return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const ProofUnavailable&)
    {
        return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCGeometryPredicateResult3d VerifyExportedClipPolygonWithStatus(
    std::span<const SCTransform3d> hostClipChain,
    std::span<const SCTransform3d> exportedOwnerChain,
    const SCPoint3d& exportedOrigin, const SCVector3d& exportedU, const SCVector3d& exportedV,
    std::span<const std::vector<SCPoint2d>> hostRings,
    std::span<const std::vector<SCPoint2d>> exportedRings,
    bool hostHasFiniteDepth, bool hostInverted, bool exportedInverted, std::size_t maxWork)
{
    if (maxWork == 0 || hostRings.empty() || exportedRings.empty())
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
    if (!FinitePoint(exportedOrigin) || !FiniteVector(exportedU) || !FiniteVector(exportedV))
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);

    Work work(maxWork);
    try
    {
        CancelSharedOuterTransforms(hostClipChain, exportedOwnerChain, work);
        const auto host = ComposeChain(hostClipChain, work);
        const auto exported = Compose(ComposeChain(exportedOwnerChain, work),
            MakeExactClipPlane(exportedOrigin, exportedU, exportedV, work), work);
        if (Determinant(host.linear, work).Zero() || Determinant(exported.linear, work).Zero())
            return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);

        for (const auto rings : {hostRings, exportedRings})
            for (const auto& ring : rings)
            {
                work.Spend();
                for (const auto& point : ring)
                {
                    work.Spend();
                    if (!FiniteBinary64(point.x) || !FiniteBinary64(point.y))
                        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
                }
                if (!ValidateRing(ring, work))
                    return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::TopologyInvalid);
            }

        if (hostHasFiniteDepth || hostInverted != exportedInverted || hostRings.size() != exportedRings.size())
            return Predicate(false);
        // 依次检查三维叉积在 xy、yz、zx 平面上的分量。
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            const std::size_t next = (axis + 1) % 3;
            if (!Cross(host.linear[axis][2], host.linear[next][2], exported.linear[axis][2],
                       exported.linear[next][2], work).Zero()) return Predicate(false);
        }

        // 对应边的两个端点完全相同，且两侧的深度直线共线，因此奇偶归属和边界一致。
        const auto coordinate = [&](const ExactAffine& frame, std::size_t axis, const Rat& x, const Rat& y)
        {
            return AddR(frame.translation[axis],
                AddR(MulR(frame.linear[axis][0], x, work), MulR(frame.linear[axis][1], y, work), work), work);
        };
        for (std::size_t index = 0; index < hostRings.size(); ++index)
        {
            work.Spend();
            const auto& source = hostRings[index];
            const auto& target = exportedRings[index];
            if (source.size() != target.size()) return Predicate(false);
            for (std::size_t vertex = 0; vertex < source.size(); ++vertex)
            {
                work.Spend();
                const Rat sx = D(source[vertex].x, work);
                const Rat sy = D(source[vertex].y, work);
                const Rat tx = D(target[vertex].x, work);
                const Rat ty = D(target[vertex].y, work);
                for (std::size_t axis = 0; axis < 3; ++axis)
                    if (Cmp(coordinate(host, axis, sx, sy), coordinate(exported, axis, tx, ty), work) != 0)
                        return Predicate(false);
            }
        }
        return Predicate(true);
    }
    catch (const InvalidInputDetected&)
    {
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
    }
    catch (const BudgetExhausted&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const ProofUnavailable&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCGeometryPredicateResult3d VerifyCadLineEndpointsWithStatus(
    const SCPoint3d& originalStart, const SCPoint3d& originalEnd,
    const SCLineCurve3d& adaptedLine, std::size_t maxWork)
{
    if (maxWork == 0 || !originalStart.IsValid() || !originalEnd.IsValid())
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
    Work work(maxWork);
    try
    {
        const SCLine3d line = adaptedLine.Line();
        if (!line.origin.IsValid() || !line.direction.IsValid())
            return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
        const SCIntervald range = adaptedLine.ParameterRange();
        if (!ValidFiniteInterval(range.min, range.max))
            return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
        if (!ValidLine(line, range, 0.0, work))
            return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
        const std::array<double, 3> p0{originalStart.x, originalStart.y, originalStart.z};
        const std::array<double, 3> p1{originalEnd.x, originalEnd.y, originalEnd.z};
        const std::array<double, 3> origin{line.origin.x, line.origin.y, line.origin.z};
        const std::array<double, 3> direction{line.direction.x, line.direction.y, line.direction.z};
        bool matches = CompareFiniteBinary64(range.min, 0.0) == 0 && CompareFiniteBinary64(range.max, 1.0) == 0;
        for (std::size_t axis = 0; axis < 3 && matches; ++axis)
        {
            work.Spend();
            const Rat start = D(p0[axis], work);
            const Rat end = D(p1[axis], work);
            matches = Cmp(D(origin[axis], work), start, work) == 0 &&
                      Cmp(AddR(D(origin[axis], work), D(direction[axis], work), work), end, work) == 0;
        }
        return Predicate(matches);
    }
    catch (const BudgetExhausted&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const ProofUnavailable&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCGeometryPredicateResult3d ClassifyPointInClipStackWithStatus(
    const SCPoint3d& point, std::span<const SCCurveClipRegion3d> regions, std::size_t maxWork)
{
    if (maxWork == 0 || !point.IsValid())
        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);
    Work work(maxWork);
    try
    {
        bool accepted = true;
        for (const auto& region : regions)
        {
            work.Spend(13);
            if (!region.curveToLocal.IsValid())
                return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
            if (region.rings.empty())
                return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidRegion);
            for (const auto& ring : region.rings)
            {
                work.Spend();
                for (const auto& vertex : ring)
                {
                    work.Spend();
                    if (!vertex.IsValid())
                        return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
                }
                if (!ValidateRing(ring, work))
                    return PredicateFailure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::TopologyInvalid);
            }
        }
        for (const auto& region : regions)
        {
            work.Spend();
            if (!InRegion(TransformRow(region.curveToLocal, point, work), region, work))
            {
                accepted = false;
                break;
            }
        }
        return Predicate(accepted);
    }
    catch (const BudgetExhausted&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const ProofUnavailable&)
    {
        return PredicateFailure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

SCurveClipProjectionResult3d ProjectPointToCurveClipIntervalsWithStatus(
    const SCLineCurve3d& curve, const SCTransform3d& curveToQuery, const SCPoint3d& queryPoint,
    std::span<const SCCurveRegionClipInterval> visibleIntervals,
    const SCCadGeometryTolerance& tolerance, std::size_t maxWork)
{
    const auto failure = [](SCGeometryOperationState state, SCGeometryFailureReason reason)
    {
        SCurveClipProjectionResult3d result{};
        result.state = state;
        result.payloadValid = false;
        result.evidence.region = state == SCGeometryOperationState::Unknown
                                     ? SCGeometryEvidenceState::Unknown : SCGeometryEvidenceState::NotApplicable;
        result.evidence.negativeCompleteness = result.evidence.region;
        result.evidence.optimality = result.evidence.region;
        result.evidence.reasons = reason;
        return result;
    };
    const auto noResult = []
    {
        SCurveClipProjectionResult3d result{};
        result.state = SCGeometryOperationState::NoResult;
        result.payloadValid = true;
        result.payload.quality = SCGeometryResultQuality::Exact;
        result.evidence.region = SCGeometryEvidenceState::Verified;
        result.evidence.optimality = SCGeometryEvidenceState::Verified;
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    };
    if (!ValidClipTolerance(tolerance) || maxWork == 0 || !curveToQuery.IsValid() || !queryPoint.IsValid())
        return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);

    Work work(maxWork, tolerance.maxRootIsolationNodes, tolerance.maxRootIsolationIterations);
    try
    {
        const SCLine3d line = curve.Line();
        const SCIntervald native = curve.ParameterRange();
        if (!line.origin.IsValid() || !line.direction.IsValid())
            return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::NonFinite);
        if (!ValidLine(line, native, tolerance.geometry.distanceEpsilon, work))
            return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidInput);

        std::vector<RationalInterval> intervals;
        for (std::size_t index = 0; index < visibleIntervals.size(); ++index)
        {
            work.Spend();
            const auto& interval = visibleIntervals[index];
            if (!ValidFiniteInterval(interval.min, interval.max) ||
                CompareFiniteBinary64(interval.min, native.min) < 0 || CompareFiniteBinary64(interval.max, native.max) > 0 ||
                (CompareFiniteBinary64(interval.min, interval.max) == 0 && !(interval.includeMin && interval.includeMax)))
                return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            if (index != 0)
            {
                const auto& previous = visibleIntervals[index - 1];
                if (CompareFiniteBinary64(interval.min, previous.max) < 0 ||
                    (CompareFiniteBinary64(interval.min, previous.max) == 0 && (interval.includeMin || previous.includeMax)))
                    return failure(SCGeometryOperationState::InvalidInput, SCGeometryFailureReason::InvalidParameterRange);
            }
            intervals.push_back({D(interval.min, work), D(interval.max, work), interval.includeMin, interval.includeMax});
        }
        if (intervals.empty()) return noResult();

        work.Spend(12);
        const ExactAffine mapping = ExactTransform(curveToQuery, work);
        const std::array<double, 3> sourceOrigin{line.origin.x, line.origin.y, line.origin.z};
        const std::array<double, 3> sourceDirection{line.direction.x, line.direction.y, line.direction.z};
        const std::array<double, 3> query{queryPoint.x, queryPoint.y, queryPoint.z};
        Vector3 origin{};
        Vector3 direction{};
        Vector3 target{};
        for (std::size_t row = 0; row < 3; ++row)
        {
            origin[row] = CopyRat(mapping.translation[row], work);
            direction[row] = Rat{};
            target[row] = D(query[row], work);
            for (std::size_t column = 0; column < 3; ++column)
            {
                origin[row] = AddR(origin[row], MulR(mapping.linear[row][column], D(sourceOrigin[column], work), work), work);
                direction[row] = AddR(direction[row], MulR(mapping.linear[row][column], D(sourceDirection[column], work), work), work);
            }
        }
        Rat directionSquared{};
        Rat projectionNumerator{};
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            directionSquared = AddR(directionSquared, MulR(direction[axis], direction[axis], work), work);
            projectionNumerator = AddR(projectionNumerator,
                MulR(direction[axis], SubR(target[axis], origin[axis], work), work), work);
        }
        const bool constantProjection = directionSquared.Zero();
        Rat unconstrained{};
        if (!constantProjection) unconstrained = DivR(projectionNumerator, directionSquared, work);

        struct Candidate
        {
            Rat parameter;
            Rat distanceSquared;
            RationalInterval interval;
            bool attained{false};
        };
        std::vector<Candidate> candidates;
        bool haveMinimum = false;
        Rat minimumDistanceSquared{};
        for (const auto& interval : intervals)
        {
            work.Spend();
            Rat parameter{};
            if (constantProjection)
            {
                parameter = Cmp(interval.min, interval.max, work) == 0
                                ? CopyRat(interval.min, work) : Midpoint(interval.min, interval.max, work.numeric);
            }
            else if (Cmp(unconstrained, interval.min, work) < 0) parameter = CopyRat(interval.min, work);
            else if (Cmp(unconstrained, interval.max, work) > 0) parameter = CopyRat(interval.max, work);
            else parameter = CopyRat(unconstrained, work);

            Rat distanceSquared{};
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                const Rat delta = SubR(AddR(origin[axis], MulR(direction[axis], parameter, work), work), target[axis], work);
                distanceSquared = AddR(distanceSquared, MulR(delta, delta, work), work);
            }
            const int order = haveMinimum ? Cmp(distanceSquared, minimumDistanceSquared, work) : -1;
            if (!haveMinimum || order < 0)
            {
                haveMinimum = true;
                minimumDistanceSquared = CopyRat(distanceSquared, work);
                candidates.clear();
            }
            if (order <= 0)
            {
                if (candidates.size() == candidates.max_size()) throw ProofUnavailable{};
                const bool attained = constantProjection || Contains(interval, parameter, work);
                work.Spend(RationalCopyCost(interval.min) + RationalCopyCost(interval.max));
                candidates.push_back({std::move(parameter), std::move(distanceSquared), interval, attained});
            }
        }
        if (!haveMinimum) return noResult();
        bool minimumAttained = false;
        for (const auto& candidate : candidates) minimumAttained = minimumAttained || candidate.attained;
        if (!minimumAttained) return noResult();

        const BracketResult minimumDistanceBracket = BracketBound(minimumDistanceSquared, work);
        bool foundOutput = false;
        SCurveClipProjectionPayload3d payload{};
        Rat bestParameterError{};
        const Rat maxCoordinate = D(std::numeric_limits<double>::max(), work);
        bool foundExactPoint = false;
        for (const auto& minimizer : candidates)
        {
            if (foundExactPoint) break;
            if (!minimizer.attained || Cmp(minimizer.distanceSquared, minimumDistanceSquared, work) != 0) continue;
            Vector3 optimalPoint{};
            for (std::size_t axis = 0; axis < 3; ++axis)
                optimalPoint[axis] = AddR(origin[axis], MulR(direction[axis], minimizer.parameter, work), work);
            const BracketResult bracket = BracketBound(minimizer.parameter, work);
            const BracketResult intervalMin = BracketBound(minimizer.interval.min, work);
            const BracketResult intervalMax = BracketBound(minimizer.interval.max, work);
            const double largest = std::numeric_limits<double>::max();
            const auto minKey = OrderedKey(intervalMin.lower);
            const auto maxKey = OrderedKey(intervalMax.upper);
            // BracketBound 将零归一化为 +0。向下越过零时跳过 -0 的位序。
            const auto zeroKey = OrderedKey(0.0);
            const double candidatesToTry[] = {
                bracket.lower, bracket.upper, intervalMin.lower, intervalMax.upper,
                minKey < OrderedKey(largest) ? FromOrderedKey(minKey + 1) : intervalMin.lower,
                maxKey > OrderedKey(-largest) ? FromOrderedKey(maxKey - (maxKey == zeroKey ? 2 : 1))
                                              : intervalMax.upper};
            for (double parameter : candidatesToTry)
            {
                work.Spend();
                if (!FiniteBinary64(parameter)) continue;
                const Rat exactParameter = D(parameter, work);
                if (!Contains(minimizer.interval, exactParameter, work)) continue;
                const Rat parameterError = constantProjection ? Rat{} : Abs(SubR(exactParameter, minimizer.parameter, work));
                if (!IsWithin(parameterError, tolerance.geometry.parameterEpsilon, work)) continue;

                SCPoint3d outputPoint{};
                Rat coordinateError{};
                Rat optimalPointError{};
                bool representable = true;
                double* outputCoordinates[] = {&outputPoint.x, &outputPoint.y, &outputPoint.z};
                for (std::size_t axis = 0; axis < 3; ++axis)
                {
                    const Rat exactCoordinate = AddR(origin[axis], MulR(direction[axis], exactParameter, work), work);
                    if (Cmp(Abs(CopyRat(exactCoordinate, work)), maxCoordinate, work) > 0)
                    {
                        representable = false;
                        break;
                    }
                    const BracketResult coordinateBracket = BracketBound(exactCoordinate, work);
                    const Rat lowerError = SubR(exactCoordinate, D(coordinateBracket.lower, work), work);
                    const Rat upperError = SubR(D(coordinateBracket.upper, work), exactCoordinate, work);
                    const bool chooseLower = Cmp(lowerError, upperError, work) <= 0;
                    const double coordinate = chooseLower ? coordinateBracket.lower : coordinateBracket.upper;
                    *outputCoordinates[axis] = coordinate;
                    coordinateError = AddR(coordinateError, chooseLower ? lowerError : upperError, work);
                    optimalPointError = AddR(optimalPointError,
                        Abs(SubR(D(coordinate, work), optimalPoint[axis], work)), work);
                }
                if (!representable) continue;
                // 同时核对坐标与候选参数的一致性，以及输出点到精确最优点的偏差。
                const Rat& pointError = Cmp(coordinateError, optimalPointError, work) >= 0
                    ? coordinateError : optimalPointError;
                if (!IsWithin(pointError, tolerance.geometry.distanceEpsilon, work)) continue;

                const double parameterErrorBound = BracketBound(parameterError, work).upper;
                const double pointErrorBound = BracketBound(pointError, work).upper;
                if (Cmp(D(parameterErrorBound, work), D(tolerance.geometry.parameterEpsilon, work), work) > 0 ||
                    Cmp(D(pointErrorBound, work), D(tolerance.geometry.distanceEpsilon, work), work) > 0) continue;

                foundExactPoint = parameterError.Zero() && pointError.Zero();
                const bool exactResult = foundExactPoint && minimumDistanceBracket.exact;
                if (foundExactPoint || !foundOutput || Cmp(parameterError, bestParameterError, work) < 0)
                {
                    foundOutput = true;
                    bestParameterError = CopyRat(parameterError, work);
                    payload.parameter = parameter;
                    payload.queryPoint = outputPoint;
                    payload.parameterErrorBound = parameterErrorBound;
                    payload.pointErrorBound = pointErrorBound;
                    payload.minimumDistanceSquaredLowerBound = minimumDistanceBracket.lower;
                    payload.minimumDistanceSquaredUpperBound = minimumDistanceBracket.upper;
                    payload.attained = true;
                    payload.quality = exactResult ? SCGeometryResultQuality::Exact
                                                  : SCGeometryResultQuality::VerifiedApproximation;
                }
                if (foundExactPoint) break;
            }
        }
        if (!foundOutput)
            return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::Unrepresentable);

        SCurveClipProjectionResult3d result{};
        result.state = SCGeometryOperationState::HasResult;
        result.payloadValid = true;
        result.payload = payload;
        result.evidence.region = SCGeometryEvidenceState::Verified;
        result.evidence.optimality = SCGeometryEvidenceState::Verified;
        result.evidence.negativeCompleteness = SCGeometryEvidenceState::Verified;
        result.evidence.hit = SCGeometryEvidenceState::NotApplicable;
        result.evidence.reasons = SCGeometryFailureReason::None;
        return result;
    }
    catch (const BudgetExhausted&)
    {
        return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::SearchIncomplete);
    }
    catch (const ProofUnavailable&)
    {
        return failure(SCGeometryOperationState::Unknown, SCGeometryFailureReason::NoProof);
    }
}

}
