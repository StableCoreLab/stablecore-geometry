#pragma once

#include "NurbsBezier.h"
#include "TransformNumerics.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <limits>
#include <numeric>
#include <vector>

namespace Geometry::Detail
{
    struct SCOutwardInterval
    {
        double lower{0.0};
        double upper{0.0};

        [[nodiscard]] bool IsValid() const noexcept
        {
            return std::isfinite(lower) && std::isfinite(upper) && lower <= upper;
        }

        [[nodiscard]] bool ContainsZero() const noexcept { return lower <= 0.0 && upper >= 0.0; }
        [[nodiscard]] bool IsExactZero() const noexcept { return lower == 0.0 && upper == 0.0; }
    };

    [[nodiscard]] inline SCOutwardInterval ExactInterval(double value) noexcept
    {
        return {value, value};
    }

    [[nodiscard]] inline bool OutwardAdd(SCOutwardInterval first, SCOutwardInterval second,
                                         SCOutwardInterval& result) noexcept
    {
        if (!first.IsValid() || !second.IsValid()) return false;
        const double lower = first.lower + second.lower;
        const double upper = first.upper + second.upper;
        if (!std::isfinite(lower) || !std::isfinite(upper)) return false;
        result = {std::nextafter(lower, -std::numeric_limits<double>::infinity()),
                  std::nextafter(upper, std::numeric_limits<double>::infinity())};
        return result.IsValid();
    }

    [[nodiscard]] inline bool OutwardSubtract(SCOutwardInterval first, SCOutwardInterval second,
                                              SCOutwardInterval& result) noexcept
    {
        if (!first.IsValid() || !second.IsValid()) return false;
        const double lower = first.lower - second.upper;
        const double upper = first.upper - second.lower;
        if (!std::isfinite(lower) || !std::isfinite(upper)) return false;
        result = {std::nextafter(lower, -std::numeric_limits<double>::infinity()),
                  std::nextafter(upper, std::numeric_limits<double>::infinity())};
        return result.IsValid();
    }

    [[nodiscard]] inline bool OutwardMultiply(SCOutwardInterval first, SCOutwardInterval second,
                                              SCOutwardInterval& result) noexcept
    {
        if (!first.IsValid() || !second.IsValid()) return false;
        const double products[]{first.lower * second.lower, first.lower * second.upper,
                                first.upper * second.lower, first.upper * second.upper};
        for (double product : products)
            if (!std::isfinite(product)) return false;
        const auto [minimum, maximum] = std::minmax_element(std::begin(products), std::end(products));
        result = {std::nextafter(*minimum, -std::numeric_limits<double>::infinity()),
                  std::nextafter(*maximum, std::numeric_limits<double>::infinity())};
        return result.IsValid();
    }

    [[nodiscard]] inline bool OutwardDivide(SCOutwardInterval numerator, SCOutwardInterval denominator,
                                            SCOutwardInterval& result) noexcept
    {
        if (!numerator.IsValid() || !denominator.IsValid() || denominator.ContainsZero()) return false;
        const double quotients[]{numerator.lower / denominator.lower, numerator.lower / denominator.upper,
                                 numerator.upper / denominator.lower, numerator.upper / denominator.upper};
        for (double quotient : quotients)
            if (!std::isfinite(quotient)) return false;
        const auto [minimum, maximum] = std::minmax_element(std::begin(quotients), std::end(quotients));
        result = {std::nextafter(*minimum, -std::numeric_limits<double>::infinity()),
                  std::nextafter(*maximum, std::numeric_limits<double>::infinity())};
        return result.IsValid();
    }

    [[nodiscard]] inline bool BisectBernsteinIntervals(const std::vector<SCOutwardInterval>& controls,
                                                        std::vector<SCOutwardInterval>& left,
                                                        std::vector<SCOutwardInterval>& right)
    {
        if (controls.empty()) return false;
        const std::size_t degree = controls.size() - 1;
        auto work = controls;
        left.resize(controls.size());
        right.resize(controls.size());
        const auto half = ExactInterval(0.5);
        for (std::size_t level = 0; level <= degree; ++level)
        {
            left[level] = work.front();
            right[degree - level] = work[degree - level];
            for (std::size_t index = 0; index < degree - level; ++index)
            {
                SCOutwardInterval sum{};
                if (!OutwardAdd(work[index], work[index + 1], sum) ||
                    !OutwardMultiply(sum, half, work[index]))
                    return false;
            }
        }
        return true;
    }

    struct SCIntervalHomogeneousNurbsControl
    {
        SCOutwardInterval x{};
        SCOutwardInterval y{};
        SCOutwardInterval z{};
        SCOutwardInterval weight{};
    };

    [[nodiscard]] inline bool InterpolateHomogeneousIntervals(
        const SCIntervalHomogeneousNurbsControl& first,
        const SCIntervalHomogeneousNurbsControl& second,
        SCOutwardInterval parameter,
        SCIntervalHomogeneousNurbsControl& result) noexcept
    {
        const auto interpolate = [parameter](SCOutwardInterval a, SCOutwardInterval b,
                                              SCOutwardInterval& value)
        {
            SCOutwardInterval difference{};
            SCOutwardInterval product{};
            return OutwardSubtract(b, a, difference) && OutwardMultiply(parameter, difference, product) &&
                   OutwardAdd(a, product, value);
        };
        return interpolate(first.x, second.x, result.x) &&
               interpolate(first.y, second.y, result.y) &&
               interpolate(first.z, second.z, result.z) &&
               interpolate(first.weight, second.weight, result.weight);
    }

    // Builds outward enclosures for the homogeneous depth-minus-boundary
    // Bernstein coefficients on one complete non-empty knot span.
    [[nodiscard]] inline bool NurbsDepthBernsteinCoefficients(
        const SCNurbsCurve3d& curve, std::size_t span,
        const SCPoint3d& origin, const SCVector3d& direction, double boundary,
        std::vector<SCOutwardInterval>& coefficients)
    {
        coefficients.clear();
        if (curve.Degree() < 1) return false;
        const std::size_t degree = static_cast<std::size_t>(curve.Degree());
        const auto& knots = curve.Knots();
        const auto& points = curve.ControlPoints();
        const auto& weights = curve.Weights();
        if (points.size() <= degree || weights.size() != points.size() ||
            knots.size() != points.size() + degree + 1 ||
            span < degree || span >= points.size() || span + 1 >= knots.size() ||
            !(knots[span] < knots[span + 1]) || !origin.IsValid() || !direction.IsValid() ||
            !std::isfinite(boundary))
            return false;

        double weightScale = 0.0;
        double coordinateScale = 1.0;
        for (std::size_t j = 0; j <= degree; ++j)
        {
            const std::size_t index = span - degree + j;
            if (!points[index].IsValid() || !std::isfinite(weights[index]) || weights[index] <= 0.0)
                return false;
            weightScale = std::max(weightScale, weights[index]);
            coordinateScale = std::max({coordinateScale, std::abs(points[index].x),
                std::abs(points[index].y), std::abs(points[index].z)});
        }
        if (!(weightScale > 0.0) || !std::isfinite(weightScale) || !std::isfinite(coordinateScale))
            return false;

        std::vector<SCIntervalHomogeneousNurbsControl> active(degree + 1);
        for (std::size_t j = 0; j <= degree; ++j)
        {
            const std::size_t index = span - degree + j;
            SCOutwardInterval normalizedWeight{};
            if (!OutwardDivide(ExactInterval(weights[index]), ExactInterval(weightScale), normalizedWeight))
                return false;
            const double coordinates[]{points[index].x, points[index].y, points[index].z};
            SCOutwardInterval* outputs[]{&active[j].x, &active[j].y, &active[j].z};
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                SCOutwardInterval normalizedCoordinate{};
                if (!OutwardDivide(ExactInterval(coordinates[axis]), ExactInterval(coordinateScale),
                                   normalizedCoordinate) ||
                    !OutwardMultiply(normalizedCoordinate, normalizedWeight, *outputs[axis]))
                    return false;
            }
            active[j].weight = normalizedWeight;
        }

        std::vector<SCIntervalHomogeneousNurbsControl> bezier(degree + 1);
        for (std::size_t control = 0; control <= degree; ++control)
        {
            auto work = active;
            for (std::size_t level = 1; level <= degree; ++level)
            {
                const double argument = level <= degree - control ? knots[span] : knots[span + 1];
                for (std::size_t j = degree; j >= level; --j)
                {
                    const std::size_t knotIndex = span - degree + j;
                    const double denominator = knots[knotIndex + degree - level + 1] - knots[knotIndex];
                    if (!(denominator > 0.0) || !std::isfinite(denominator)) return false;
                    SCOutwardInterval numeratorInterval{};
                    SCOutwardInterval denominatorInterval{};
                    SCOutwardInterval fraction{};
                    if (!OutwardSubtract(ExactInterval(argument), ExactInterval(knots[knotIndex]), numeratorInterval) ||
                        !OutwardSubtract(ExactInterval(knots[knotIndex + degree - level + 1]),
                                         ExactInterval(knots[knotIndex]), denominatorInterval) ||
                        !OutwardDivide(numeratorInterval, denominatorInterval, fraction) ||
                        !InterpolateHomogeneousIntervals(work[j - 1], work[j], fraction, work[j]))
                        return false;
                }
            }
            bezier[control] = work[degree];
        }

        SCOutwardInterval normalizedOrigin[3]{};
        const double originCoordinates[]{origin.x, origin.y, origin.z};
        const double directionCoordinates[]{direction.x, direction.y, direction.z};
        for (std::size_t axis = 0; axis < 3; ++axis)
            if (!OutwardDivide(ExactInterval(originCoordinates[axis]), ExactInterval(coordinateScale),
                               normalizedOrigin[axis]))
                return false;
        SCOutwardInterval normalizedBoundary{};
        if (!OutwardDivide(ExactInterval(boundary), ExactInterval(coordinateScale), normalizedBoundary))
            return false;

        coefficients.resize(degree + 1);
        for (std::size_t index = 0; index <= degree; ++index)
        {
            SCOutwardInterval depthNumerator = ExactInterval(0.0);
            const SCOutwardInterval coordinates[]{bezier[index].x, bezier[index].y, bezier[index].z};
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                SCOutwardInterval originProduct{};
                SCOutwardInterval translated{};
                SCOutwardInterval projected{};
                SCOutwardInterval accumulated{};
                if (!OutwardMultiply(normalizedOrigin[axis], bezier[index].weight, originProduct) ||
                    !OutwardSubtract(coordinates[axis], originProduct, translated) ||
                    !OutwardMultiply(translated, ExactInterval(directionCoordinates[axis]), projected) ||
                    !OutwardAdd(depthNumerator, projected, accumulated))
                    return false;
                depthNumerator = accumulated;
            }
            SCOutwardInterval boundaryProduct{};
            if (!OutwardMultiply(normalizedBoundary, bezier[index].weight, boundaryProduct) ||
                !OutwardSubtract(depthNumerator, boundaryProduct, coefficients[index]))
                return false;
        }
        return true;
    }

    [[nodiscard]] inline bool EvaluateBernsteinIntervals(
        const std::vector<SCOutwardInterval>& coefficients, SCOutwardInterval parameter,
        SCOutwardInterval& value)
    {
        if (coefficients.empty() || !parameter.IsValid()) return false;
        auto work = coefficients;
        for (std::size_t remaining = work.size() - 1; remaining > 0; --remaining)
        {
            for (std::size_t index = 0; index < remaining; ++index)
            {
                SCOutwardInterval difference{};
                SCOutwardInterval product{};
                if (!OutwardSubtract(work[index + 1], work[index], difference) ||
                    !OutwardMultiply(parameter, difference, product) ||
                    !OutwardAdd(work[index], product, work[index]))
                    return false;
            }
        }
        value = work.front();
        return value.IsValid();
    }

    [[nodiscard]] inline std::optional<TransformExpansion3d> ExactDepthDifferenceExpansion3d(
        const SCPoint3d& point, const SCPoint3d& origin,
        const SCVector3d& direction, double boundary)
    {
        if (!point.IsValid() || !origin.IsValid() || !direction.IsValid() || !std::isfinite(boundary))
            return std::nullopt;
        const double pointCoordinates[]{point.x, point.y, point.z};
        const double originCoordinates[]{origin.x, origin.y, origin.z};
        const double directionCoordinates[]{direction.x, direction.y, direction.z};
        TransformExpansion3d sum{{0.0}, true};
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            const auto difference = TransformExpansionAdd(
                {{pointCoordinates[axis]}, true}, {{-originCoordinates[axis]}, true});
            const auto projected = TransformExpansionMultiply(
                difference, {{directionCoordinates[axis]}, true});
            sum = TransformExpansionAdd(std::move(sum), projected);
            if (!sum.valid) return std::nullopt;
        }
        sum = TransformExpansionAdd(std::move(sum), {{-boundary}, true});
        if (!sum.valid) return std::nullopt;
        return sum;
    }

    [[nodiscard]] inline std::optional<int> ExactDepthDifferenceSign3d(
        const SCPoint3d& point, const SCPoint3d& origin,
        const SCVector3d& direction, double boundary)
    {
        const auto difference = ExactDepthDifferenceExpansion3d(point, origin, direction, boundary);
        if (!difference.has_value()) return std::nullopt;
        for (auto term = difference->terms.rbegin(); term != difference->terms.rend(); ++term)
            if (*term != 0.0) return *term > 0.0 ? 1 : -1;
        return 0;
    }

    [[nodiscard]] inline std::optional<SCOutwardInterval> ExactQuadraticTangencyRootInterval(
        const std::vector<TransformExpansion3d>& bernsteinCoefficients,
        std::size_t maxIterations, std::size_t* iterationsUsed = nullptr,
        bool* budgetExhausted = nullptr, bool* proofFailed = nullptr)
    {
        if (iterationsUsed) *iterationsUsed = 0;
        if (budgetExhausted) *budgetExhausted = false;
        if (proofFailed) *proofFailed = false;
        if (bernsteinCoefficients.size() < 3 ||
            std::any_of(bernsteinCoefficients.begin(), bernsteinCoefficients.end(),
                [](const auto& coefficient) { return !coefficient.valid; }))
            return std::nullopt;
        const auto expansionIsZero = [](const TransformExpansion3d& value)
        {
            return value.valid && std::all_of(value.terms.begin(), value.terms.end(),
                [](double term) { return term == 0.0; });
        };
        auto differences = bernsteinCoefficients;
        for (int order = 0; order < 3; ++order)
        {
            std::vector<TransformExpansion3d> next;
            next.reserve(differences.size() - 1);
            for (std::size_t index = 0; index + 1 < differences.size(); ++index)
            {
                next.push_back(TransformExpansionAdd(
                    differences[index + 1], TransformExpansionNegate(differences[index])));
                if (!next.back().valid) return std::nullopt;
            }
            differences = std::move(next);
        }
        if (!std::all_of(differences.begin(), differences.end(), expansionIsZero))
            return std::nullopt;

        const double degree = static_cast<double>(bernsteinCoefficients.size() - 1);
        const double secondDifferenceScale = degree * (degree - 1.0) * 0.5;
        if (!std::isfinite(degree) || !std::isfinite(secondDifferenceScale)) return std::nullopt;
        const auto firstDifference = TransformExpansionAdd(
            bernsteinCoefficients[1], TransformExpansionNegate(bernsteinCoefficients[0]));
        const auto secondDifference = TransformExpansionAdd(
            TransformExpansionAdd(bernsteinCoefficients[2],
                TransformExpansionNegate(TransformExpansionMultiply(
                    bernsteinCoefficients[1], {{2.0}, true}))),
            bernsteinCoefficients[0]);
        const auto linear = TransformExpansionMultiply(firstDifference, {{degree}, true});
        const auto quadratic = TransformExpansionMultiply(secondDifference,
                                                            {{secondDifferenceScale}, true});
        if (!firstDifference.valid || !secondDifference.valid || !linear.valid || !quadratic.valid ||
            expansionIsZero(quadratic))
            return std::nullopt;
        const auto linearSquared = TransformExpansionMultiply(linear, linear);
        const auto fourQuadratic = TransformExpansionMultiply(quadratic, {{4.0}, true});
        const auto fourQuadraticConstant = TransformExpansionMultiply(
            fourQuadratic, bernsteinCoefficients[0]);
        const auto discriminant = TransformExpansionAdd(
            linearSquared, TransformExpansionNegate(fourQuadraticConstant));
        if (!discriminant.valid || !expansionIsZero(discriminant)) return std::nullopt;

        const auto approximateExpansion = [](const TransformExpansion3d& value)
        {
            double sum = 0.0;
            for (double term : value.terms) sum += term;
            return sum;
        };
        const double quadraticValue = approximateExpansion(quadratic);
        const double linearValue = approximateExpansion(linear);
        if (!std::isfinite(quadraticValue) || !std::isfinite(linearValue) || quadraticValue == 0.0)
            return std::nullopt;
        const double parameter = -linearValue / (2.0 * quadraticValue);
        if (!std::isfinite(parameter)) return std::nullopt;

        const TransformExpansion3d parameterExpansion{{parameter}, true};
        const auto parameterSquared = TransformExpansionMultiply(parameterExpansion, parameterExpansion);
        const auto quadraticTerm = TransformExpansionMultiply(quadratic, parameterSquared);
        const auto linearTerm = TransformExpansionMultiply(linear, parameterExpansion);
        const auto value = TransformExpansionAdd(
            TransformExpansionAdd(quadraticTerm, linearTerm), bernsteinCoefficients[0]);
        if (!value.valid) return std::nullopt;
        if (expansionIsZero(value))
        {
            if (parameter < 0.0 || parameter > 1.0) return std::nullopt;
            if (iterationsUsed) *iterationsUsed = 1;
            return ExactInterval(parameter);
        }

        const auto encloseExpansion = [](const TransformExpansion3d& expansion,
                                        SCOutwardInterval& enclosure)
        {
            enclosure = ExactInterval(0.0);
            for (double term : expansion.terms)
            {
                SCOutwardInterval sum{};
                if (!OutwardAdd(enclosure, ExactInterval(term), sum)) return false;
                enclosure = sum;
            }
            return enclosure.IsValid();
        };
        SCOutwardInterval quadraticInterval{};
        SCOutwardInterval linearInterval{};
        SCOutwardInterval denominator{};
        SCOutwardInterval numerator{};
        SCOutwardInterval rootInterval{};
        if (!encloseExpansion(quadratic, quadraticInterval) || quadraticInterval.ContainsZero() ||
            !encloseExpansion(linear, linearInterval) ||
            !OutwardMultiply(quadraticInterval, ExactInterval(2.0), denominator))
            return std::nullopt;
        numerator = {-linearInterval.upper, -linearInterval.lower};
        if (!OutwardDivide(numerator, denominator, rootInterval) ||
            rootInterval.lower < 0.0 || rootInterval.upper > 1.0)
            return std::nullopt;
        const auto quadraticSign = TransformExpansionSign(quadratic);
        if (!quadraticSign || *quadraticSign == 0)
        {
            if (proofFailed) *proofFailed = true;
            return std::nullopt;
        }
        if (maxIterations == 0)
        {
            if (budgetExhausted) *budgetExhausted = true;
            return std::nullopt;
        }
        std::size_t iterations = 1;
        double lower = rootInterval.lower;
        double upper = rootInterval.upper;
        for (std::size_t refinement = 0; refinement < 2048; ++refinement)
        {
            const double middle = std::midpoint(lower, upper);
            if (!(middle > lower && middle < upper)) break;
            if (iterations == maxIterations)
            {
                if (iterationsUsed) *iterationsUsed = iterations;
                if (budgetExhausted) *budgetExhausted = true;
                return std::nullopt;
            }
            ++iterations;
            const auto doubledQuadratic = TransformExpansionMultiply(quadratic, {{2.0}, true});
            const auto linearAtMiddle = TransformExpansionAdd(
                TransformExpansionMultiply(doubledQuadratic, {{middle}, true}), linear);
            const auto side = TransformExpansionSign(linearAtMiddle);
            if (!side)
            {
                if (iterationsUsed) *iterationsUsed = iterations;
                if (proofFailed) *proofFailed = true;
                return std::nullopt;
            }
            if (*side == 0)
            {
                if (iterationsUsed) *iterationsUsed = iterations;
                return ExactInterval(middle);
            }
            if (*side == *quadraticSign) upper = middle;
            else lower = middle;
        }
        if (iterationsUsed) *iterationsUsed = iterations;
        return SCOutwardInterval{lower, upper};
    }


    // Certifies the positive repeated root of an exact quartic of the form
    // (a*t^2 - c)^2. The Bernstein coefficients are converted to power form
    // using integer factors only, so all structural checks remain exact.
    [[nodiscard]] inline std::optional<SCOutwardInterval> ExactQuarticEvenSquareRootInterval(
        const std::vector<TransformExpansion3d>& bernsteinCoefficients,
        std::size_t maxIterations, std::size_t* iterationsUsed = nullptr,
        bool* budgetExhausted = nullptr, bool* proofFailed = nullptr)
    {
        if (iterationsUsed) *iterationsUsed = 0;
        if (budgetExhausted) *budgetExhausted = false;
        if (proofFailed) *proofFailed = false;
        if (bernsteinCoefficients.size() != 5 ||
            std::any_of(bernsteinCoefficients.begin(), bernsteinCoefficients.end(),
                [](const auto& coefficient) { return !coefficient.valid; }))
            return std::nullopt;

        const auto scaled = [](const TransformExpansion3d& value, double factor)
        {
            return TransformExpansionMultiply(value, {{factor}, true});
        };
        const auto add = [](TransformExpansion3d first, const TransformExpansion3d& second)
        {
            return TransformExpansionAdd(std::move(first), second);
        };
        const auto sub = [](TransformExpansion3d first, const TransformExpansion3d& second)
        {
            return TransformExpansionAdd(std::move(first), TransformExpansionNegate(second));
        };
        const auto& b0 = bernsteinCoefficients[0];
        const auto& b1 = bernsteinCoefficients[1];
        const auto& b2 = bernsteinCoefficients[2];
        const auto& b3 = bernsteinCoefficients[3];
        const auto& b4 = bernsteinCoefficients[4];
        const auto p1 = scaled(sub(b1, b0), 4.0);
        const auto p2 = scaled(add(sub(b0, scaled(b1, 2.0)), b2), 6.0);
        const auto p3Inner = add(sub(b3, scaled(b2, 3.0)), scaled(b1, 3.0));
        const auto p3 = scaled(sub(p3Inner, b0), 4.0);
        const auto p4 = add(sub(add(sub(b4, scaled(b3, 4.0)), scaled(b2, 6.0)),
                                   scaled(b1, 4.0)), b0);
        const auto isZero = [](const TransformExpansion3d& value)
        {
            return value.valid && std::all_of(value.terms.begin(), value.terms.end(),
                [](double term) { return term == 0.0; });
        };
        if (!p1.valid || !p2.valid || !p3.valid || !p4.valid)
        {
            if (proofFailed) *proofFailed = true;
            return std::nullopt;
        }
        if (!isZero(p1) || !isZero(p3)) return std::nullopt;
        const auto p0Sign = TransformExpansionSign(b0);
        const auto p2Sign = TransformExpansionSign(p2);
        const auto p4Sign = TransformExpansionSign(p4);
        if (!p0Sign || !p2Sign || !p4Sign)
        {
            if (proofFailed) *proofFailed = true;
            return std::nullopt;
        }
        if (*p0Sign <= 0 || *p2Sign >= 0 || *p4Sign <= 0) return std::nullopt;

        const auto left = TransformExpansionMultiply(p2, p2);
        const auto right = scaled(TransformExpansionMultiply(p4, b0), 4.0);
        const auto squareIdentity = sub(left, right);
        if (!squareIdentity.valid)
        {
            if (proofFailed) *proofFailed = true;
            return std::nullopt;
        }
        if (!isZero(squareIdentity)) return std::nullopt;

        const auto upperAtOne = sub(p4, b0);
        const auto upperSign = TransformExpansionSign(upperAtOne);
        if (!upperSign)
        {
            if (proofFailed) *proofFailed = true;
            return std::nullopt;
        }
        if (*upperSign < 0) return std::nullopt;
        if (*upperSign == 0)
        {
            if (iterationsUsed) *iterationsUsed = 1;
            return ExactInterval(1.0);
        }
        if (maxIterations == 0)
        {
            if (budgetExhausted) *budgetExhausted = true;
            return std::nullopt;
        }

        double lower = 0.0;
        double upper = 1.0;
        std::size_t iterations = 0;
        while (true)
        {
            const double middle = std::midpoint(lower, upper);
            if (!(middle > lower && middle < upper)) break;
            if (iterations == maxIterations)
            {
                if (iterationsUsed) *iterationsUsed = iterations;
                if (budgetExhausted) *budgetExhausted = true;
                return std::nullopt;
            }
            ++iterations;
            const auto square = TransformExpansionMultiply({{middle}, true}, {{middle}, true});
            const auto fourthPower = TransformExpansionMultiply(square, square);
            const auto value = sub(TransformExpansionMultiply(p4, fourthPower), b0);
            const auto sign = TransformExpansionSign(value);
            if (!sign)
            {
                if (iterationsUsed) *iterationsUsed = iterations;
                if (proofFailed) *proofFailed = true;
                return std::nullopt;
            }
            if (*sign == 0)
            {
                if (iterationsUsed) *iterationsUsed = iterations;
                return ExactInterval(middle);
            }
            if (*sign < 0) lower = middle;
            else upper = middle;
        }
        if (iterationsUsed) *iterationsUsed = iterations;
        return SCOutwardInterval{lower, upper};
    }



    // Binomial factors and their products fit in uint64 through degree 44. They are
    // carried as exact base-2 chunks so conversion does not round large integers.
    inline constexpr std::size_t kMaximumExactBernsteinDegree = 44;
    inline constexpr std::size_t kMaximumExactBernsteinExtractionDegree = 44;

    [[nodiscard]] inline bool ExactNurbsDepthBernsteinCoefficients(
        const SCNurbsCurve3d& curve, std::size_t span,
        const SCPoint3d& origin, const SCVector3d& direction, double boundary,
        std::vector<TransformExpansion3d>& coefficients)
    {
        coefficients.clear();
        if (curve.Degree() < 1 ||
            curve.Degree() > static_cast<int>(kMaximumExactBernsteinExtractionDegree) || !origin.IsValid() ||
            !direction.IsValid() || !std::isfinite(boundary))
            return false;
        const std::size_t degree = static_cast<std::size_t>(curve.Degree());
        const auto& knots = curve.Knots();
        const auto& points = curve.ControlPoints();
        const auto& weights = curve.Weights();
        if (weights.size() != points.size() || knots.size() != points.size() + degree + 1 ||
            span < degree || span >= points.size() || !(knots[span] < knots[span + 1]))
            return false;

        using Expansion = TransformExpansion3d;
        struct HomogeneousControl
        {
            Expansion x{};
            Expansion y{};
            Expansion z{};
            Expansion weight{};
        };
        const auto add = [](Expansion first, const Expansion& second)
        {
            return TransformExpansionAdd(std::move(first), second);
        };
        const auto subtract = [](Expansion first, const Expansion& second)
        {
            return TransformExpansionAdd(std::move(first), TransformExpansionNegate(second));
        };
        const auto multiply = [](const Expansion& first, const Expansion& second)
        {
            return TransformExpansionMultiply(first, second);
        };
        const auto interpolate = [&](const Expansion& first, const Expansion& second,
                                     const Expansion& parameter)
        {
            return add(first, multiply(parameter, subtract(second, first)));
        };

        std::vector<HomogeneousControl> active(degree + 1);
        for (std::size_t j = 0; j <= degree; ++j)
        {
            const std::size_t index = span - degree + j;
            if (!points[index].IsValid() || !std::isfinite(weights[index]) || weights[index] <= 0.0)
                return false;
            active[j].x = multiply({{points[index].x}, true}, {{weights[index]}, true});
            active[j].y = multiply({{points[index].y}, true}, {{weights[index]}, true});
            active[j].z = multiply({{points[index].z}, true}, {{weights[index]}, true});
            active[j].weight = {{weights[index]}, true};
            if (!active[j].x.valid || !active[j].y.valid || !active[j].z.valid) return false;
        }

        std::vector<HomogeneousControl> bezier(degree + 1);
        for (std::size_t control = 0; control <= degree; ++control)
        {
            auto work = active;
            for (std::size_t level = 1; level <= degree; ++level)
            {
                const double argument = level <= degree - control ? knots[span] : knots[span + 1];
                for (std::size_t j = degree; j >= level; --j)
                {
                    const std::size_t knotIndex = span - degree + j;
                    const double denominator = knots[knotIndex + degree - level + 1] - knots[knotIndex];
                    const double numerator = argument - knots[knotIndex];
                    if (!(denominator > 0.0) || !std::isfinite(denominator) ||
                        !std::isfinite(numerator))
                        return false;
                    const double fraction = numerator / denominator;
                    if (!std::isfinite(fraction) || fraction < 0.0 || fraction > 1.0) return false;
                    auto exactNumerator = subtract({{argument}, true}, {{knots[knotIndex]}, true});
                    auto exactDenominator = subtract(
                        {{knots[knotIndex + degree - level + 1]}, true}, {{knots[knotIndex]}, true});
                    const auto ratioProduct = multiply({{fraction}, true}, exactDenominator);
                    if (!exactNumerator.valid || !exactDenominator.valid || !ratioProduct.valid ||
                        TransformExpansionSign(subtract(ratioProduct, exactNumerator)) !=
                            std::optional<int>{0})
                        return false;
                    work[j].x = interpolate(work[j - 1].x, work[j].x, {{fraction}, true});
                    work[j].y = interpolate(work[j - 1].y, work[j].y, {{fraction}, true});
                    work[j].z = interpolate(work[j - 1].z, work[j].z, {{fraction}, true});
                    work[j].weight = interpolate(work[j - 1].weight, work[j].weight,
                                                 {{fraction}, true});
                    if (!work[j].x.valid || !work[j].y.valid || !work[j].z.valid ||
                        !work[j].weight.valid)
                        return false;
                }
            }
            bezier[control] = std::move(work[degree]);
        }

        coefficients.resize(degree + 1);
        const double originComponents[]{origin.x, origin.y, origin.z};
        const double directionComponents[]{direction.x, direction.y, direction.z};
        for (std::size_t index = 0; index <= degree; ++index)
        {
            Expansion depth{{0.0}, true};
            const Expansion coordinates[]{bezier[index].x, bezier[index].y, bezier[index].z};
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                const auto translated = subtract(coordinates[axis],
                    multiply({{originComponents[axis]}, true}, bezier[index].weight));
                const auto projected = multiply(translated, {{directionComponents[axis]}, true});
                depth = add(std::move(depth), projected);
                if (!depth.valid) return false;
            }
            coefficients[index] = subtract(std::move(depth),
                multiply({{boundary}, true}, bezier[index].weight));
            if (!coefficients[index].valid) return false;
        }
        return true;
    }

    struct SCExactSquareFreeBernsteinPolynomial
    {
        bool valid{false};
        bool hasRepeatedRoots{false};
        bool budgetExhausted{false};
        std::size_t iterationsUsed{0};
        std::vector<SCOutwardInterval> coefficients{};
        std::vector<TransformExpansion3d> exactCoefficients{};
    };

    // Convert exact Bernstein coefficients to a square-free polynomial over the
    // exact-expansion field. Pseudo-division avoids introducing rounded division.
    [[nodiscard]] inline SCExactSquareFreeBernsteinPolynomial ExactSquareFreeBernsteinCoefficients(
        const std::vector<TransformExpansion3d>& bernsteinCoefficients,
        std::size_t maxIterations)
    {
        SCExactSquareFreeBernsteinPolynomial result{};
        if (bernsteinCoefficients.size() < 3 || bernsteinCoefficients.size() > kMaximumExactBernsteinDegree + 1 ||
            std::any_of(bernsteinCoefficients.begin(), bernsteinCoefficients.end(),
                [](const auto& value) { return !value.valid; }))
            return result;

        using Polynomial = std::vector<TransformExpansion3d>;
        const auto zero = [] { return TransformExpansion3d{{0.0}, true}; };
        const auto isZero = [](const TransformExpansion3d& value)
        {
            const auto sign = TransformExpansionSign(value);
            return sign.has_value() && *sign == 0;
        };
        const auto trim = [&](Polynomial& value)
        {
            while (!value.empty() && isZero(value.back())) value.pop_back();
            return std::all_of(value.begin(), value.end(), [](const auto& term) { return term.valid; });
        };
        const auto multiply = [](const TransformExpansion3d& first,
                                 const TransformExpansion3d& second)
        {
            return TransformExpansionMultiply(first, second);
        };
        const auto subtract = [](TransformExpansion3d first,
                                 const TransformExpansion3d& second)
        {
            return TransformExpansionAdd(std::move(first), TransformExpansionNegate(second));
        };
        const auto binomial = [](std::uint64_t n, std::uint64_t k)
        {
            k = std::min(k, n - k);
            std::uint64_t value = 1;
            for (std::uint64_t i = 1; i <= k; ++i) value = value * (n - k + i) / i;
            return value;
        };
        const auto exactIntegerExpansion = [](std::uint64_t value)
        {
            TransformExpansion3d expansion{{}, true};
            constexpr std::uint64_t chunkMask = (std::uint64_t{1} << 26) - 1;
            int exponent = 0;
            while (value != 0)
            {
                const auto chunk = value & chunkMask;
                if (chunk != 0)
                {
                    const double term = std::ldexp(static_cast<double>(chunk), exponent);
                    if (!std::isfinite(term)) return TransformExpansion3d{{}, false};
                    expansion.terms.push_back(term);
                }
                value >>= 26;
                exponent += 26;
            }
            if (expansion.terms.empty()) expansion.terms.push_back(0.0);
            return expansion;
        };
        const auto pseudoDivide = [&](const Polynomial& dividend, const Polynomial& divisor,
                                      Polynomial& quotient, Polynomial& remainder)
        {
            if (divisor.empty() || isZero(divisor.back())) return false;
            remainder = dividend;
            quotient.assign(dividend.size() >= divisor.size()
                ? dividend.size() - divisor.size() + 1 : 1, zero());
            if (!trim(remainder)) return false;
            while (!remainder.empty() && remainder.size() >= divisor.size())
            {
                if (result.iterationsUsed == maxIterations)
                {
                    result.budgetExhausted = true;
                    return false;
                }
                ++result.iterationsUsed;
                const std::size_t shift = remainder.size() - divisor.size();
                const auto leadingRemainder = remainder.back();
                const auto leadingDivisor = divisor.back();
                Polynomial nextRemainder(remainder.size(), zero());
                for (std::size_t index = 0; index < remainder.size(); ++index)
                {
                    nextRemainder[index] = multiply(remainder[index], leadingDivisor);
                    if (!nextRemainder[index].valid) return false;
                }
                for (std::size_t index = 0; index < divisor.size(); ++index)
                {
                    const auto product = multiply(leadingRemainder, divisor[index]);
                    if (!product.valid) return false;
                    nextRemainder[index + shift] = subtract(nextRemainder[index + shift], product);
                    if (!nextRemainder[index + shift].valid) return false;
                }
                for (auto& coefficient : quotient)
                {
                    coefficient = multiply(coefficient, leadingDivisor);
                    if (!coefficient.valid) return false;
                }
                quotient[shift] = TransformExpansionAdd(std::move(quotient[shift]), leadingRemainder);
                if (!quotient[shift].valid || !trim(nextRemainder)) return false;
                remainder = std::move(nextRemainder);
            }
            return true;
        };

        const std::size_t degree = bernsteinCoefficients.size() - 1;
        Polynomial powerCoefficients(degree + 1, zero());
        for (std::size_t power = 0; power <= degree; ++power)
        {
            const std::uint64_t outer = binomial(degree, power);
            for (std::size_t index = 0; index <= power; ++index)
            {
                const std::uint64_t inner = binomial(power, index);
                if (inner != 0 && outer > std::numeric_limits<std::uint64_t>::max() / inner)
                    return result;
                const std::uint64_t integerFactor = outer * inner;
                const auto factor = exactIntegerExpansion(integerFactor);
                if (!factor.valid) return result;
                const auto term = multiply(bernsteinCoefficients[index], factor);
                if (!term.valid) return result;
                const auto signedTerm = ((power - index) % 2 == 0)
                    ? term : TransformExpansionNegate(term);
                powerCoefficients[power] = TransformExpansionAdd(
                    std::move(powerCoefficients[power]), signedTerm);
                if (!powerCoefficients[power].valid) return result;
            }
        }
        if (!trim(powerCoefficients) || powerCoefficients.size() < 3) return result;

        Polynomial derivative(powerCoefficients.size() - 1, zero());
        for (std::size_t index = 1; index < powerCoefficients.size(); ++index)
        {
            derivative[index - 1] = multiply(powerCoefficients[index],
                                               {{static_cast<double>(index)}, true});
            if (!derivative[index - 1].valid) return result;
        }
        if (!trim(derivative) || derivative.empty()) return result;

        Polynomial first = powerCoefficients;
        Polynomial second = derivative;
        Polynomial gcd{};
        while (second.size() > 1)
        {
            Polynomial quotient{};
            Polynomial remainder{};
            if (!pseudoDivide(first, second, quotient, remainder)) return result;
            if (remainder.empty())
            {
                gcd = std::move(second);
                break;
            }
            first = std::move(second);
            second = std::move(remainder);
        }
        if (gcd.empty() || gcd.size() <= 1)
        {
            result.valid = true;
            return result;
        }

        Polynomial squareFreePower{};
        Polynomial divisionRemainder{};
        if (!pseudoDivide(powerCoefficients, gcd, squareFreePower, divisionRemainder) ||
            !divisionRemainder.empty() || !trim(squareFreePower) || squareFreePower.size() <= 1)
            return result;
        result.hasRepeatedRoots = true;

        const std::size_t squareFreeDegree = squareFreePower.size() - 1;
        std::uint64_t commonDenominator = 1;
        for (std::size_t index = 0; index <= squareFreeDegree; ++index)
        {
            const std::uint64_t denominator = binomial(squareFreeDegree, index);
            const std::uint64_t divisor = std::gcd(commonDenominator, denominator);
            if (commonDenominator > std::numeric_limits<std::uint64_t>::max() /
                    (denominator / divisor))
                return result;
            commonDenominator *= denominator / divisor;
        }
        if (commonDenominator > (std::uint64_t{1} << 52)) return result;

        result.exactCoefficients.assign(squareFreeDegree + 1, zero());
        for (std::size_t control = 0; control <= squareFreeDegree; ++control)
        {
            for (std::size_t power = 0; power <= control; ++power)
            {
                const std::uint64_t factor = binomial(control, power) *
                    (commonDenominator / binomial(squareFreeDegree, power));
                const auto term = multiply(squareFreePower[power],
                                             {{static_cast<double>(factor)}, true});
                if (!term.valid) return result;
                result.exactCoefficients[control] = TransformExpansionAdd(
                    std::move(result.exactCoefficients[control]), term);
                if (!result.exactCoefficients[control].valid) return result;
            }
        }
        result.coefficients.assign(result.exactCoefficients.size(), ExactInterval(0.0));
        for (std::size_t index = 0; index < result.exactCoefficients.size(); ++index)
        {
            for (double term : result.exactCoefficients[index].terms)
            {
                SCOutwardInterval enclosure{};
                if (!OutwardAdd(result.coefficients[index], ExactInterval(term), enclosure)) return result;
                result.coefficients[index] = enclosure;
            }
        }
        result.valid = true;
        return result;
    }

    struct SCBernsteinRootInterval
    {
        double lower{0.0};
        double upper{0.0};
    };

    // Isolates roots with Bernstein sign variation. Exact coefficients are carried
    // through dyadic bisection when available, which can certify repeated roots.
    [[nodiscard]] inline bool IsolateBernsteinRoots(
        const std::vector<SCOutwardInterval>& coefficients, double normalizedParameterWidth,
        std::size_t maxIterations, std::size_t maxNodes,
        std::vector<SCBernsteinRootInterval>& roots,
        std::size_t* iterationsUsed = nullptr, std::size_t* nodesUsed = nullptr,
        bool* budgetExhausted = nullptr,
        std::vector<TransformExpansion3d> exactCoefficients = {})
    {
        roots.clear();
        if (iterationsUsed) *iterationsUsed = 0;
        if (nodesUsed) *nodesUsed = 0;
        if (budgetExhausted) *budgetExhausted = false;
        if (coefficients.empty() || !std::isfinite(normalizedParameterWidth) || normalizedParameterWidth <= 0.0 ||
            maxIterations == 0 || maxNodes == 0)
            return false;
        for (const auto& coefficient : coefficients)
            if (!coefficient.IsValid()) return false;
        if (!exactCoefficients.empty() &&
            (exactCoefficients.size() != coefficients.size() ||
             std::any_of(exactCoefficients.begin(), exactCoefficients.end(),
                         [](const auto& coefficient) { return !coefficient.valid; })))
            exactCoefficients.clear();

        struct Cell
        {
            std::vector<SCOutwardInterval> coefficients;
            std::vector<TransformExpansion3d> exactCoefficients;
            double lower;
            double upper;
        };
        std::vector<Cell> pending;
        pending.push_back({coefficients, std::move(exactCoefficients), 0.0, 1.0});
        std::size_t iterations = 0;
        std::size_t nodesCreated = 1;
        if (nodesUsed) *nodesUsed = nodesCreated;
        const auto reportUsage = [&]()
        {
            if (iterationsUsed) *iterationsUsed = iterations;
            if (nodesUsed) *nodesUsed = nodesCreated;
        };
        std::vector<SCBernsteinRootInterval> isolated;
        while (!pending.empty())
        {
            if (iterations == maxIterations)
            {
                if (budgetExhausted) *budgetExhausted = true;
                return false;
            }
            ++iterations;
            reportUsage();
            Cell cell = std::move(pending.back());
            pending.pop_back();
            const bool exactSignsAvailable = cell.exactCoefficients.size() == cell.coefficients.size();

            bool signsProven = true;
            bool havePrevious = false;
            bool previousPositive = false;
            std::size_t variations = 0;
            for (std::size_t index = 0; index < cell.coefficients.size(); ++index)
            {
                std::optional<int> sign;
                if (exactSignsAvailable)
                {
                    sign = TransformExpansionSign(cell.exactCoefficients[index]);
                    if (!sign)
                    {
                        signsProven = false;
                        break;
                    }
                }
                else
                {
                    const auto& coefficient = cell.coefficients[index];
                    if (coefficient.IsExactZero()) continue;
                    if (coefficient.lower > 0.0) sign = 1;
                    else if (coefficient.upper < 0.0) sign = -1;
                    else
                    {
                        signsProven = false;
                        break;
                    }
                }
                if (*sign == 0) continue;
                const bool positive = *sign > 0;
                if (havePrevious && previousPositive != positive) ++variations;
                havePrevious = true;
                previousPositive = positive;
            }
            if (signsProven && !havePrevious) return false;
            if (signsProven && variations == 0)
            {
                const bool firstIsZero = exactSignsAvailable
                    ? TransformExpansionSign(cell.exactCoefficients.front()) == std::optional<int>{0}
                    : cell.coefficients.front().IsExactZero();
                const bool lastIsZero = exactSignsAvailable
                    ? TransformExpansionSign(cell.exactCoefficients.back()) == std::optional<int>{0}
                    : cell.coefficients.back().IsExactZero();
                if (firstIsZero) isolated.push_back({cell.lower, cell.lower});
                if (lastIsZero) isolated.push_back({cell.upper, cell.upper});
                continue;
            }

            std::optional<int> firstSign;
            std::optional<int> lastSign;
            if (exactSignsAvailable)
            {
                firstSign = TransformExpansionSign(cell.exactCoefficients.front());
                lastSign = TransformExpansionSign(cell.exactCoefficients.back());
            }
            else
            {
                const auto& first = cell.coefficients.front();
                const auto& last = cell.coefficients.back();
                if (first.lower > 0.0) firstSign = 1;
                else if (first.upper < 0.0) firstSign = -1;
                else if (first.IsExactZero()) firstSign = 0;
                if (last.lower > 0.0) lastSign = 1;
                else if (last.upper < 0.0) lastSign = -1;
                else if (last.IsExactZero()) lastSign = 0;
            }
            const bool oppositeEndpoints = firstSign.has_value() && lastSign.has_value() &&
                *firstSign != 0 && *lastSign != 0 && *firstSign != *lastSign;
            if (signsProven && variations == 1 && oppositeEndpoints &&
                cell.upper - cell.lower <= normalizedParameterWidth)
            {
                isolated.push_back({cell.lower, cell.upper});
                continue;
            }

            const double middle = std::midpoint(cell.lower, cell.upper);
            if (!(middle > cell.lower && middle < cell.upper)) return false;
            if (nodesCreated > maxNodes || maxNodes - nodesCreated < 2)
            {
                if (budgetExhausted) *budgetExhausted = true;
                return false;
            }
            std::vector<SCOutwardInterval> left;
            std::vector<SCOutwardInterval> right;
            if (!BisectBernsteinIntervals(cell.coefficients, left, right)) return false;
            std::vector<TransformExpansion3d> exactLeft;
            std::vector<TransformExpansion3d> exactRight;
            if (exactSignsAvailable)
            {
                auto exactWork = cell.exactCoefficients;
                exactLeft.resize(exactWork.size());
                exactRight.resize(exactWork.size());
                bool exactSplitValid = true;
                const TransformExpansion3d half{{0.5}, true};
                for (std::size_t level = 0; level < exactWork.size(); ++level)
                {
                    exactLeft[level] = exactWork.front();
                    exactRight[exactWork.size() - level - 1] = exactWork[exactWork.size() - level - 1];
                    for (std::size_t index = 0; index + level + 1 < exactWork.size(); ++index)
                    {
                        const auto sum = TransformExpansionAdd(exactWork[index], exactWork[index + 1]);
                        exactWork[index] = TransformExpansionMultiply(sum, half);
                        if (!exactWork[index].valid)
                        {
                            exactSplitValid = false;
                            break;
                        }
                    }
                    if (!exactSplitValid) break;
                }
                if (!exactSplitValid)
                {
                    exactLeft.clear();
                    exactRight.clear();
                }
            }
            nodesCreated += 2;
            reportUsage();
            pending.push_back({std::move(right), std::move(exactRight), middle, cell.upper});
            pending.push_back({std::move(left), std::move(exactLeft), cell.lower, middle});
        }

        std::sort(isolated.begin(), isolated.end(), [](const auto& first, const auto& second)
        {
            return first.lower < second.lower ||
                   (first.lower == second.lower && first.upper < second.upper);
        });
        isolated.erase(std::unique(isolated.begin(), isolated.end(), [](const auto& first, const auto& second)
        {
            return first.lower == second.lower && first.upper == second.upper;
        }), isolated.end());
        roots = std::move(isolated);
        return true;
    }

    // Retain the original detail-level entry point for existing internal callers.
    [[nodiscard]] inline bool IsolateSimpleBernsteinRoots(
        const std::vector<SCOutwardInterval>& coefficients, double normalizedParameterWidth,
        std::size_t maxIterations, std::size_t maxNodes,
        std::vector<SCBernsteinRootInterval>& roots,
        std::size_t* iterationsUsed = nullptr, std::size_t* nodesUsed = nullptr,
        bool* budgetExhausted = nullptr)
    {
        return IsolateBernsteinRoots(coefficients, normalizedParameterWidth, maxIterations, maxNodes,
                                     roots, iterationsUsed, nodesUsed, budgetExhausted);
    }
}
