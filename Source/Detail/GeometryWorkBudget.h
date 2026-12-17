#pragma once

#include <cstddef>

namespace Geometry::Detail
{
    class GeometryWorkBudget
    {
    public:
        explicit GeometryWorkBudget(std::size_t limit) : remaining_(limit) {}

        [[nodiscard]] bool Consume(std::size_t units = 1) noexcept
        {
            if (units > remaining_)
            {
                exceeded_ = true;
                return false;
            }
            remaining_ -= units;
            return true;
        }

        [[nodiscard]] std::size_t Remaining() const noexcept { return remaining_; }
        [[nodiscard]] bool Exceeded() const noexcept { return exceeded_; }

    private:
        std::size_t remaining_;
        bool exceeded_{false};
    };
}
