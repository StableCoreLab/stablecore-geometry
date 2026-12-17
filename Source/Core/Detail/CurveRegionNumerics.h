#pragma once

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "../../Detail/GeometryWorkBudget.h"

namespace Geometry::Detail::CurveRegionNumerics
{
    static_assert(sizeof(double) == sizeof(std::uint64_t) && std::numeric_limits<double>::is_iec559 &&
                  std::numeric_limits<double>::digits == 53 && std::numeric_limits<double>::max_exponent == 1024);

    struct BudgetExhausted {};
    struct ProofUnavailable {};

    class WorkBudget
    {
    public:
        explicit WorkBudget(std::size_t remaining) : remaining_(remaining) {}
        explicit WorkBudget(GeometryWorkBudget& shared) : shared_(&shared) {}
        void Spend(std::size_t amount = 1)
        {
            if (shared_)
            {
                if (!shared_->Consume(amount)) throw BudgetExhausted{};
                return;
            }
            if (amount > remaining_) throw BudgetExhausted{};
            remaining_ -= amount;
        }
        [[nodiscard]] std::size_t Remaining() const noexcept
        {
            return shared_ ? shared_->Remaining() : remaining_;
        }
    private:
        std::size_t remaining_{};
        GeometryWorkBudget* shared_{};
    };

    inline constexpr std::size_t kMaxWords = 4096;
    inline constexpr std::uint64_t kSignBit = std::uint64_t{1} << 63;

    struct UInt
    {
        std::vector<std::uint32_t> words{};
        [[nodiscard]] bool Zero() const noexcept { return words.empty(); }
        void Normalize(WorkBudget& budget)
        {
            while (!words.empty() && words.back() == 0)
            {
                budget.Spend();
                words.pop_back();
            }
            budget.Spend();
        }
        [[nodiscard]] std::size_t TrailingZeroBits(WorkBudget& budget) const
        {
            std::size_t result = 0;
            std::size_t index = 0;
            while (index < words.size())
            {
                budget.Spend();
                if (words[index] != 0) break;
                result += 32;
                ++index;
            }
            if (index < words.size()) result += std::countr_zero(words[index]);
            return result;
        }
    };

    [[nodiscard]] inline UInt One() { return UInt{{1}}; }

    [[nodiscard]] inline int Compare(const UInt& a, const UInt& b, WorkBudget& budget)
    {
        budget.Spend();
        if (a.words.size() != b.words.size()) return a.words.size() < b.words.size() ? -1 : 1;
        for (std::size_t i = a.words.size(); i > 0; --i)
        {
            budget.Spend();
            if (a.words[i - 1] != b.words[i - 1]) return a.words[i - 1] < b.words[i - 1] ? -1 : 1;
        }
        return 0;
    }

    [[nodiscard]] inline UInt Add(const UInt& a, const UInt& b, WorkBudget& budget)
    {
        const std::size_t count = a.words.size() > b.words.size() ? a.words.size() : b.words.size();
        if (count >= kMaxWords) throw ProofUnavailable{};
        budget.Spend(count + 1);
        UInt result;
        result.words.resize(count);
        std::uint64_t carry = 0;
        for (std::size_t i = 0; i < count; ++i)
        {
            const std::uint64_t av = i < a.words.size() ? a.words[i] : 0;
            const std::uint64_t bv = i < b.words.size() ? b.words[i] : 0;
            const std::uint64_t sum = av + bv + carry;
            result.words[i] = static_cast<std::uint32_t>(sum);
            carry = sum >> 32;
        }
        if (carry) result.words.push_back(static_cast<std::uint32_t>(carry));
        return result;
    }

    [[nodiscard]] inline UInt Subtract(const UInt& a, const UInt& b, WorkBudget& budget)
    {
        if (Compare(a, b, budget) < 0) throw ProofUnavailable{};
        budget.Spend(a.words.size() + 1);
        UInt result;
        result.words.resize(a.words.size());
        std::uint64_t borrow = 0;
        for (std::size_t i = 0; i < a.words.size(); ++i)
        {
            const std::uint64_t av = a.words[i];
            const std::uint64_t bv = (i < b.words.size() ? b.words[i] : 0) + borrow;
            result.words[i] = static_cast<std::uint32_t>(av - bv);
            borrow = av < bv ? 1 : 0;
        }
        result.Normalize(budget);
        return result;
    }

    [[nodiscard]] inline UInt Multiply(const UInt& a, const UInt& b, WorkBudget& budget)
    {
        if (a.Zero() || b.Zero()) { budget.Spend(); return {}; }
        if (a.words.size() >= kMaxWords || b.words.size() >= kMaxWords ||
            a.words.size() > kMaxWords - b.words.size()) throw ProofUnavailable{};
        const std::size_t count = a.words.size() + b.words.size();
        budget.Spend(count + a.words.size() * b.words.size());
        UInt result;
        result.words.assign(count, 0);
        for (std::size_t i = 0; i < a.words.size(); ++i)
        {
            std::uint64_t carry = 0;
            for (std::size_t j = 0; j < b.words.size(); ++j)
            {
                const std::uint64_t product = std::uint64_t{a.words[i]} * b.words[j] +
                                              result.words[i + j] + carry;
                result.words[i + j] = static_cast<std::uint32_t>(product);
                carry = product >> 32;
            }
            result.words[i + b.words.size()] = static_cast<std::uint32_t>(carry);
        }
        result.Normalize(budget);
        return result;
    }

    [[nodiscard]] inline UInt ShiftLeft(const UInt& value, std::size_t bits, WorkBudget& budget)
    {
        if (value.Zero()) { budget.Spend(); return {}; }
        const std::size_t wordShift = bits / 32;
        const unsigned bitShift = static_cast<unsigned>(bits % 32);
        if (wordShift >= kMaxWords || value.words.size() > kMaxWords - wordShift ||
            (bitShift && value.words.size() + wordShift == kMaxWords)) throw ProofUnavailable{};
        const std::size_t count = value.words.size() + wordShift + (bitShift ? 1 : 0);
        budget.Spend(count + 1);
        UInt result;
        result.words.assign(wordShift, 0);
        result.words.resize(count, 0);
        std::uint64_t carry = 0;
        for (std::size_t i = 0; i < value.words.size(); ++i)
        {
            const std::uint64_t shifted = (std::uint64_t{value.words[i]} << bitShift) | carry;
            result.words[wordShift + i] = static_cast<std::uint32_t>(shifted);
            carry = shifted >> 32;
        }
        if (bitShift) result.words[wordShift + value.words.size()] = static_cast<std::uint32_t>(carry);
        result.Normalize(budget);
        return result;
    }

    [[nodiscard]] inline UInt ShiftRight(const UInt& value, std::size_t bits, WorkBudget& budget)
    {
        if (value.Zero()) { budget.Spend(); return {}; }
        const std::size_t wordsToSkip = bits / 32;
        const unsigned bitShift = static_cast<unsigned>(bits % 32);
        if (wordsToSkip >= value.words.size()) { budget.Spend(); return {}; }
        budget.Spend(value.words.size() + 1);
        UInt result;
        result.words.assign(value.words.begin() + static_cast<std::ptrdiff_t>(wordsToSkip), value.words.end());
        if (bitShift)
        {
            std::uint32_t carry = 0;
            for (std::size_t i = result.words.size(); i > 0; --i)
            {
                const std::uint32_t current = result.words[i - 1];
                result.words[i - 1] = (current >> bitShift) | (carry << (32 - bitShift));
                carry = current;
            }
        }
        result.Normalize(budget);
        return result;
    }

    struct Int
    {
        int sign{0};
        UInt magnitude{};
        [[nodiscard]] bool Zero() const noexcept { return sign == 0; }
        void Normalize(WorkBudget& budget)
        {
            magnitude.Normalize(budget);
            if (magnitude.Zero()) sign = 0;
            else if (!sign) sign = 1;
            budget.Spend();
        }
    };

    [[nodiscard]] inline Int Negate(Int value) { value.sign = -value.sign; return value; }

    [[nodiscard]] inline Int Add(const Int& a, const Int& b, WorkBudget& budget)
    {
        if (!a.sign) { budget.Spend(b.magnitude.words.size() + 1); return b; }
        if (!b.sign) { budget.Spend(a.magnitude.words.size() + 1); return a; }
        if (a.sign == b.sign)
        {
            Int result{a.sign, Add(a.magnitude, b.magnitude, budget)};
            result.Normalize(budget);
            return result;
        }
        const int order = Compare(a.magnitude, b.magnitude, budget);
        if (!order) { budget.Spend(); return {}; }
        Int result = order > 0
            ? Int{a.sign, Subtract(a.magnitude, b.magnitude, budget)}
            : Int{b.sign, Subtract(b.magnitude, a.magnitude, budget)};
        result.Normalize(budget);
        return result;
    }

    struct Rat
    {
        Int numerator{};
        UInt denominator{One()};
        [[nodiscard]] bool Zero() const noexcept { return numerator.Zero(); }
        void Normalize(WorkBudget& budget)
        {
            numerator.Normalize(budget);
            denominator.Normalize(budget);
            if (denominator.Zero()) throw ProofUnavailable{};
            if (numerator.Zero()) { denominator = One(); return; }
            const auto numeratorZeros = numerator.magnitude.TrailingZeroBits(budget);
            const auto denominatorZeros = denominator.TrailingZeroBits(budget);
            const std::size_t common = numeratorZeros < denominatorZeros ? numeratorZeros : denominatorZeros;
            if (common)
            {
                numerator.magnitude = ShiftRight(numerator.magnitude, common, budget);
                denominator = ShiftRight(denominator, common, budget);
            }
        }
    };

    [[nodiscard]] inline Rat Integer(std::int64_t value)
    {
        if (!value) return {};
        const std::uint64_t magnitude = value < 0 ? std::uint64_t(-(value + 1)) + 1 : std::uint64_t(value);
        Rat result;
        result.numerator.sign = value < 0 ? -1 : 1;
        result.numerator.magnitude.words.push_back(static_cast<std::uint32_t>(magnitude));
        if (magnitude >> 32) result.numerator.magnitude.words.push_back(static_cast<std::uint32_t>(magnitude >> 32));
        return result;
    }

    [[nodiscard]] inline Rat FromDouble(double value, WorkBudget& budget)
    {
        budget.Spend();
        const std::uint64_t bits = std::bit_cast<std::uint64_t>(value);
        const int biased = static_cast<int>((bits >> 52) & 0x7ffu);
        if (biased == 0x7ff) throw ProofUnavailable{};
        std::uint64_t significand = bits & ((std::uint64_t{1} << 52) - 1);
        int exponent = -1074;
        if (biased)
        {
            significand |= std::uint64_t{1} << 52;
            exponent = biased - 1023 - 52;
        }
        if (!significand) return {};
        const int trailing = std::countr_zero(significand);
        significand >>= trailing;
        exponent += trailing;
        Rat result;
        result.numerator.sign = (bits & kSignBit) ? -1 : 1;
        result.numerator.magnitude.words.push_back(static_cast<std::uint32_t>(significand));
        if (significand >> 32) result.numerator.magnitude.words.push_back(static_cast<std::uint32_t>(significand >> 32));
        if (exponent >= 0)
            result.numerator.magnitude = ShiftLeft(result.numerator.magnitude, static_cast<std::size_t>(exponent), budget);
        else
            result.denominator = ShiftLeft(One(), static_cast<std::size_t>(-exponent), budget);
        return result;
    }

    [[nodiscard]] inline std::size_t CopyCost(const Rat& value) noexcept
    {
        return value.numerator.magnitude.words.size() + value.denominator.words.size() + 1;
    }

    [[nodiscard]] inline Rat Negate(Rat value)
    {
        value.numerator = Negate(std::move(value.numerator));
        return value;
    }

    [[nodiscard]] inline Rat NegateCopy(const Rat& value, WorkBudget& budget)
    {
        budget.Spend(CopyCost(value));
        Rat result = value;
        result.numerator.sign = -result.numerator.sign;
        return result;
    }

    [[nodiscard]] inline Rat Add(const Rat& a, const Rat& b, WorkBudget& budget)
    {
        UInt left = Multiply(a.numerator.magnitude, b.denominator, budget);
        UInt right = Multiply(b.numerator.magnitude, a.denominator, budget);
        Rat result;
        result.numerator = Add(Int{a.numerator.sign, std::move(left)},
                               Int{b.numerator.sign, std::move(right)}, budget);
        result.denominator = Multiply(a.denominator, b.denominator, budget);
        result.Normalize(budget);
        return result;
    }

    [[nodiscard]] inline Rat Subtract(const Rat& a, const Rat& b, WorkBudget& budget)
    {
        return Add(a, NegateCopy(b, budget), budget);
    }

    [[nodiscard]] inline Rat Multiply(const Rat& a, const Rat& b, WorkBudget& budget)
    {
        Rat result;
        result.numerator = {a.numerator.sign * b.numerator.sign,
                            Multiply(a.numerator.magnitude, b.numerator.magnitude, budget)};
        result.denominator = Multiply(a.denominator, b.denominator, budget);
        result.Normalize(budget);
        return result;
    }

    [[nodiscard]] inline Rat Divide(const Rat& a, const Rat& b, WorkBudget& budget)
    {
        if (b.Zero()) throw ProofUnavailable{};
        Rat result;
        result.numerator = {a.numerator.sign * (b.numerator.sign < 0 ? -1 : 1),
                            Multiply(a.numerator.magnitude, b.denominator, budget)};
        result.denominator = Multiply(a.denominator, b.numerator.magnitude, budget);
        result.Normalize(budget);
        return result;
    }

    [[nodiscard]] inline int Compare(const Rat& a, const Rat& b, WorkBudget& budget)
    {
        if (a.numerator.sign != b.numerator.sign)
        {
            budget.Spend();
            return a.numerator.sign < b.numerator.sign ? -1 : 1;
        }
        if (!a.numerator.sign) { budget.Spend(); return 0; }
        const UInt left = Multiply(a.numerator.magnitude, b.denominator, budget);
        const UInt right = Multiply(b.numerator.magnitude, a.denominator, budget);
        const int order = Compare(left, right, budget);
        return a.numerator.sign < 0 ? -order : order;
    }

    [[nodiscard]] inline Rat Midpoint(const Rat& a, const Rat& b, WorkBudget& budget)
    {
        Rat result = Add(a, b, budget);
        result.denominator = ShiftLeft(result.denominator, 1, budget);
        result.Normalize(budget);
        return result;
    }

    [[nodiscard]] inline std::uint64_t OrderedKey(double value)
    {
        const std::uint64_t bits = std::bit_cast<std::uint64_t>(value);
        return (bits & kSignBit) ? ~bits : bits | kSignBit;
    }

    [[nodiscard]] inline double FromOrderedKey(std::uint64_t key)
    {
        const std::uint64_t bits = (key & kSignBit) ? key ^ kSignBit : ~key;
        return (bits << 1) == 0 ? 0.0 : std::bit_cast<double>(bits);
    }

    struct BracketResult { double lower; double upper; bool exact; };

    [[nodiscard]] inline BracketResult Bracket(const Rat& value, WorkBudget& budget)
    {
        const double lowest = -std::numeric_limits<double>::max();
        const double highest = std::numeric_limits<double>::max();
        if (Compare(value, FromDouble(lowest, budget), budget) < 0 ||
            Compare(value, FromDouble(highest, budget), budget) > 0) throw ProofUnavailable{};
        std::uint64_t low = OrderedKey(lowest);
        std::uint64_t high = OrderedKey(highest);
        while (low < high)
        {
            budget.Spend();
            const std::uint64_t mid = low + (high - low) / 2;
            const int order = Compare(value, FromDouble(FromOrderedKey(mid), budget), budget);
            if (order <= 0) high = mid;
            else low = mid + 1;
        }
        const double upper = FromOrderedKey(low);
        if (Compare(value, FromDouble(upper, budget), budget) == 0) return {upper, upper, true};
        if (low == OrderedKey(lowest)) throw ProofUnavailable{};
        return {FromOrderedKey(low - 1), upper, false};
    }
}
