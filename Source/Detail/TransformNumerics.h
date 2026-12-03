#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include "Types/Geometry3d/SCMatrix3d.h"

namespace Geometry::Detail
{
    enum class TransformRank3d { Full, Singular, Unknown };

    struct TransformExpansion3d
    {
        std::vector<double> terms{};
        bool valid{true};
    };

    [[nodiscard]] inline TransformExpansion3d TransformExpansionAdd(
        TransformExpansion3d first, const TransformExpansion3d& second)
    {
        if (!first.valid || !second.valid) return {{}, false};
        for (const double value : second.terms)
        {
            double remainder = value;
            std::vector<double> next;
            for (const double term : first.terms)
            {
                const double sum = remainder + term;
                const double virtualTerm = sum - remainder;
                const double error = (remainder - (sum - virtualTerm)) + (term - virtualTerm);
                if (!std::isfinite(sum) || !std::isfinite(error)) return {{}, false};
                if (error != 0.0) next.push_back(error);
                remainder = sum;
            }
            if (remainder != 0.0 || next.empty()) next.push_back(remainder);
            first.terms = std::move(next);
        }
        return first;
    }

    [[nodiscard]] inline TransformExpansion3d TransformExpansionMultiply(
        const TransformExpansion3d& first, const TransformExpansion3d& second)
    {
        if (!first.valid || !second.valid) return {{}, false};
        TransformExpansion3d result{{0.0}, true};
        for (const double a : first.terms)
            for (const double b : second.terms)
            {
                if (a == 0.0 || b == 0.0) continue;
                const double product = a * b;
                if (!std::isfinite(product) || std::abs(product) < std::ldexp(1.0, -900))
                    return {{}, false};
                const double error = std::fma(a, b, -product);
                if (!std::isfinite(error)) return {{}, false};
                result = TransformExpansionAdd(std::move(result), {{error, product}, true});
                if (!result.valid) return result;
            }
        return result;
    }

    [[nodiscard]] inline TransformExpansion3d TransformExpansionNegate(TransformExpansion3d value)
    {
        for (double& term : value.terms) term = -term;
        return value;
    }

    [[nodiscard]] inline TransformExpansion3d TransformExactDeterminantExpansion3d(const double matrix[3][3])
    {
        const TransformExpansion3d a00{{matrix[0][0]}, true}, a01{{matrix[0][1]}, true}, a02{{matrix[0][2]}, true};
        const TransformExpansion3d a10{{matrix[1][0]}, true}, a11{{matrix[1][1]}, true}, a12{{matrix[1][2]}, true};
        const TransformExpansion3d a20{{matrix[2][0]}, true}, a21{{matrix[2][1]}, true}, a22{{matrix[2][2]}, true};
        const auto minor0 = TransformExpansionAdd(TransformExpansionMultiply(a11, a22),
                                                   TransformExpansionNegate(TransformExpansionMultiply(a12, a21)));
        const auto minor1 = TransformExpansionAdd(TransformExpansionMultiply(a10, a22),
                                                   TransformExpansionNegate(TransformExpansionMultiply(a12, a20)));
        const auto minor2 = TransformExpansionAdd(TransformExpansionMultiply(a10, a21),
                                                   TransformExpansionNegate(TransformExpansionMultiply(a11, a20)));
        const auto first = TransformExpansionMultiply(a00, minor0);
        const auto second = TransformExpansionNegate(TransformExpansionMultiply(a01, minor1));
        const auto third = TransformExpansionMultiply(a02, minor2);
        return TransformExpansionAdd(TransformExpansionAdd(first, second), third);
    }

    [[nodiscard]] inline std::optional<int> ExactTransformDeterminantSign3d(const SCMatrix3d& matrix)
    {
        double values[3][3] = {{matrix.m00, matrix.m01, matrix.m02},
                               {matrix.m10, matrix.m11, matrix.m12},
                               {matrix.m20, matrix.m21, matrix.m22}};
        for (int row = 0; row < 3; ++row)
        {
            double maximum = 0.0;
            for (double value : values[row])
            {
                if (!std::isfinite(value)) return std::nullopt;
                maximum = std::max(maximum, std::abs(value));
            }
            if (maximum == 0.0) return 0;
            const int exponent = std::ilogb(maximum);
            for (double& value : values[row])
            {
                const double scaled = std::scalbn(value, -exponent);
                if (!std::isfinite(scaled) || (value != 0.0 && scaled == 0.0) ||
                    std::scalbn(scaled, exponent) != value)
                    return std::nullopt;
                value = scaled;
            }
        }
        const auto determinant = TransformExactDeterminantExpansion3d(values);
        if (!determinant.valid) return std::nullopt;
        for (auto term = determinant.terms.rbegin(); term != determinant.terms.rend(); ++term)
            if (*term != 0.0) return *term > 0.0 ? 1 : -1;
        return 0;
    }

    // Return a rank only when an exact row/column relation or the exact determinant
    // expansion proves it. If the expansion cannot represent its intermediates,
    // rank remains unresolved instead of relying on an approximate pivot.
    [[nodiscard]] inline TransformRank3d VerifyTransformRank3d(const SCMatrix3d& matrix)
    {
        const double values[3][3] = {{matrix.m00, matrix.m01, matrix.m02},
                                      {matrix.m10, matrix.m11, matrix.m12},
                                      {matrix.m20, matrix.m21, matrix.m22}};
        for (const auto& row : values)
            for (double value : row)
                if (!std::isfinite(value)) return TransformRank3d::Unknown;

        for (int row = 0; row < 3; ++row)
        {
            if (values[row][0] == 0.0 && values[row][1] == 0.0 && values[row][2] == 0.0)
                return TransformRank3d::Singular;
            for (int other = row + 1; other < 3; ++other)
                if (values[row][0] == values[other][0] && values[row][1] == values[other][1] &&
                    values[row][2] == values[other][2])
                    return TransformRank3d::Singular;
        }
        for (int column = 0; column < 3; ++column)
        {
            if (values[0][column] == 0.0 && values[1][column] == 0.0 && values[2][column] == 0.0)
                return TransformRank3d::Singular;
            for (int other = column + 1; other < 3; ++other)
                if (values[0][column] == values[0][other] && values[1][column] == values[1][other] &&
                    values[2][column] == values[2][other])
                    return TransformRank3d::Singular;
        }

        const auto exactDeterminantSign = ExactTransformDeterminantSign3d(matrix);
        if (!exactDeterminantSign.has_value()) return TransformRank3d::Unknown;
        return *exactDeterminantSign == 0 ? TransformRank3d::Singular : TransformRank3d::Full;
    }

    enum class TransformCondition3d { WellConditioned, IllConditioned, Unknown };

    [[nodiscard]] inline int ComparePositiveRatioToThreshold(double numerator, double denominator, double threshold)
    {
        if (!(numerator > 0.0) || !(denominator > 0.0) || !(threshold > 0.0) ||
            !std::isfinite(numerator) || !std::isfinite(denominator) || !std::isfinite(threshold))
            return 2;
        int numeratorExponent = 0, denominatorExponent = 0, thresholdExponent = 0, productExponent = 0;
        const double numeratorMantissa = std::frexp(numerator, &numeratorExponent);
        const double denominatorMantissa = std::frexp(denominator, &denominatorExponent);
        const double thresholdMantissa = std::frexp(threshold, &thresholdExponent);
        const double rawProduct = denominatorMantissa * thresholdMantissa;
        const double productError = std::fma(denominatorMantissa, thresholdMantissa, -rawProduct);
        if (!std::isfinite(rawProduct) || !std::isfinite(productError)) return 2;
        const double productMantissa = std::frexp(rawProduct, &productExponent);
        const double normalizedError = std::scalbn(productError, -productExponent);
        const int rightExponent = denominatorExponent + thresholdExponent + productExponent;
        if (numeratorExponent < rightExponent) return -1;
        if (numeratorExponent > rightExponent) return 1;
        const auto difference = TransformExpansionAdd({{numeratorMantissa}, true},
            TransformExpansionNegate({{normalizedError, productMantissa}, true}));
        if (!difference.valid) return 2;
        for (auto term = difference.terms.rbegin(); term != difference.terms.rend(); ++term)
            if (*term != 0.0) return *term < 0.0 ? -1 : 1;
        return 0;
    }

    [[nodiscard]] inline std::optional<int> TransformExpansionSign(const TransformExpansion3d& value)
    {
        if (!value.valid) return std::nullopt;
        for (auto term = value.terms.rbegin(); term != value.terms.rend(); ++term)
            if (*term != 0.0) return *term > 0.0 ? 1 : -1;
        return 0;
    }

    [[nodiscard]] inline std::optional<TransformCondition3d> ClassifyOrthogonalAxes3d(
        const SCMatrix3d& matrix, double relativeThreshold, bool rows)
    {
        const double values[3][3] = {{matrix.m00, matrix.m01, matrix.m02},
                                     {matrix.m10, matrix.m11, matrix.m12},
                                     {matrix.m20, matrix.m21, matrix.m22}};
        const auto component = [&](int axis, int componentIndex)
        {
            return rows ? values[axis][componentIndex] : values[componentIndex][axis];
        };
        std::array<int, 3> axisExponents{};
        std::array<std::array<double, 3>, 3> normalizedAxes{};
        for (int axis = 0; axis < 3; ++axis)
        {
            double maximum = 0.0;
            for (int componentIndex = 0; componentIndex < 3; ++componentIndex)
            {
                const double value = component(axis, componentIndex);
                if (!std::isfinite(value)) return std::nullopt;
                maximum = std::max(maximum, std::abs(value));
            }
            if (!(maximum > 0.0)) return std::nullopt;
            const int exponent = std::ilogb(maximum);
            axisExponents[static_cast<std::size_t>(axis)] = exponent;
            for (int componentIndex = 0; componentIndex < 3; ++componentIndex)
            {
                const double value = component(axis, componentIndex);
                const double scaled = std::scalbn(value, -exponent);
                if (!std::isfinite(scaled) ||
                    (value != 0.0 && (scaled == 0.0 || std::scalbn(scaled, exponent) != value)))
                    return std::nullopt;
                normalizedAxes[static_cast<std::size_t>(axis)][static_cast<std::size_t>(componentIndex)] = scaled;
            }
        }

        std::array<TransformExpansion3d, 3> squaredNorms{};
        for (int axis = 0; axis < 3; ++axis)
        {
            TransformExpansion3d norm{{0.0}, true};
            for (int componentIndex = 0; componentIndex < 3; ++componentIndex)
            {
                const double value = normalizedAxes[static_cast<std::size_t>(axis)]
                                                    [static_cast<std::size_t>(componentIndex)];
                const auto square = TransformExpansionMultiply({{value}, true}, {{value}, true});
                norm = TransformExpansionAdd(std::move(norm), square);
                if (!norm.valid) return std::nullopt;
            }
            squaredNorms[static_cast<std::size_t>(axis)] = std::move(norm);
        }

        const auto dotExpansion = [&](int firstAxis, int secondAxis)
        {
            TransformExpansion3d sum{{0.0}, true};
            for (int componentIndex = 0; componentIndex < 3; ++componentIndex)
            {
                const double first = normalizedAxes[static_cast<std::size_t>(firstAxis)]
                                                      [static_cast<std::size_t>(componentIndex)];
                const double second = normalizedAxes[static_cast<std::size_t>(secondAxis)]
                                                       [static_cast<std::size_t>(componentIndex)];
                sum = TransformExpansionAdd(std::move(sum),
                    TransformExpansionMultiply({{first}, true}, {{second}, true}));
                if (!sum.valid) return sum;
            }
            return sum;
        };
        for (const auto [first, second] : {std::pair{0, 1}, std::pair{0, 2}, std::pair{1, 2}})
        {
            const auto orthogonality = TransformExpansionSign(dotExpansion(first, second));
            if (!orthogonality || *orthogonality != 0) return std::nullopt;
        }

        const auto compareSquaredNorm = [&](std::size_t first, std::size_t second) -> std::optional<int>
        {
            const int firstExponent = axisExponents[first];
            const int secondExponent = axisExponents[second];
            if (firstExponent >= secondExponent + 2) return 1;
            if (secondExponent >= firstExponent + 2) return -1;
            const int commonExponent = std::min(firstExponent, secondExponent);
            TransformExpansion3d firstScaled = squaredNorms[first];
            TransformExpansion3d secondScaled = squaredNorms[second];
            for (double& term : firstScaled.terms)
                term = std::scalbn(term, 2 * (firstExponent - commonExponent));
            for (double& term : secondScaled.terms)
                term = std::scalbn(term, 2 * (secondExponent - commonExponent));
            const auto difference = TransformExpansionSign(TransformExpansionAdd(
                std::move(firstScaled), TransformExpansionNegate(std::move(secondScaled))));
            return difference;
        };
        std::size_t minimumIndex = 0;
        std::size_t maximumIndex = 0;
        for (std::size_t index = 1; index < squaredNorms.size(); ++index)
        {
            const auto below = compareSquaredNorm(index, minimumIndex);
            const auto above = compareSquaredNorm(index, maximumIndex);
            if (!below || !above) return std::nullopt;
            if (*below < 0) minimumIndex = index;
            if (*above > 0) maximumIndex = index;
        }

        const int exponentDifference = axisExponents[minimumIndex] - axisExponents[maximumIndex];
        const double scaledThreshold = std::scalbn(relativeThreshold, -exponentDifference);
        if (std::isinf(scaledThreshold) || scaledThreshold >= 4.0)
            return TransformCondition3d::IllConditioned;
        if (scaledThreshold == 0.0)
            return TransformCondition3d::WellConditioned;
        const auto thresholdSquared = TransformExpansionMultiply(
            {{scaledThreshold}, true}, {{scaledThreshold}, true});
        const auto thresholdProduct = TransformExpansionMultiply(
            squaredNorms[maximumIndex], thresholdSquared);
        if (!thresholdProduct.valid) return std::nullopt;
        const auto classification = TransformExpansionSign(TransformExpansionAdd(
            squaredNorms[minimumIndex], TransformExpansionNegate(thresholdProduct)));
        if (!classification) return std::nullopt;
        return *classification <= 0 ? TransformCondition3d::IllConditioned
                                    : TransformCondition3d::WellConditioned;
    }

    [[nodiscard]] inline TransformCondition3d ClassifyTransformCondition3d(
        const SCMatrix3d& matrix, double relativeThreshold)
    {
        const auto rank = VerifyTransformRank3d(matrix);
        if (rank != TransformRank3d::Full || !std::isfinite(relativeThreshold) || relativeThreshold <= 0.0)
            return TransformCondition3d::Unknown;

        double original[3][3] = {{matrix.m00, matrix.m01, matrix.m02},
                                 {matrix.m10, matrix.m11, matrix.m12},
                                 {matrix.m20, matrix.m21, matrix.m22}};
        int nonzeroColumn[3] = {-1, -1, -1};
        bool diagonalPermutation = true;
        double diagonalMinimum = std::numeric_limits<double>::infinity();
        double diagonalMaximum = 0.0;
        for (int row = 0; row < 3; ++row)
        {
            int rowNonzero = 0;
            for (int column = 0; column < 3; ++column)
            {
                if (original[row][column] == 0.0) continue;
                ++rowNonzero;
                if (nonzeroColumn[column] != -1) diagonalPermutation = false;
                nonzeroColumn[column] = row;
                diagonalMinimum = std::min(diagonalMinimum, std::abs(original[row][column]));
                diagonalMaximum = std::max(diagonalMaximum, std::abs(original[row][column]));
            }
            if (rowNonzero != 1) diagonalPermutation = false;
        }
        if (diagonalPermutation)
        {
            const int comparison = ComparePositiveRatioToThreshold(
                diagonalMinimum, diagonalMaximum, relativeThreshold);
            if (comparison == 2) return TransformCondition3d::Unknown;
            return comparison <= 0 ? TransformCondition3d::IllConditioned
                                   : TransformCondition3d::WellConditioned;
        }
        for (const bool rows : {false, true})
            if (const auto orthogonal = ClassifyOrthogonalAxes3d(matrix, relativeThreshold, rows);
                orthogonal.has_value())
                return *orthogonal;

        double maximum = 0.0;
        for (const auto& row : original)
            for (double value : row) maximum = std::max(maximum, std::abs(value));
        if (!(maximum > 0.0) || !std::isfinite(maximum)) return TransformCondition3d::Unknown;
        const int exponent = std::ilogb(maximum);
        double scaled[3][3]{};
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column)
            {
                scaled[row][column] = std::scalbn(original[row][column], -exponent);
                if (!std::isfinite(scaled[row][column]) ||
                    (original[row][column] != 0.0 &&
                     (scaled[row][column] == 0.0 || std::scalbn(scaled[row][column], exponent) != original[row][column])))
                    return TransformCondition3d::Unknown;
            }

        double maxEntry = 0.0;
        double frobeniusSquaredUpper = 0.0;
        for (const auto& row : scaled)
            for (double value : row)
            {
                maxEntry = std::max(maxEntry, std::abs(value));
                const double squareUpper = std::nextafter(value * value,
                    std::numeric_limits<double>::infinity());
                frobeniusSquaredUpper = std::nextafter(frobeniusSquaredUpper + squareUpper,
                    std::numeric_limits<double>::infinity());
            }
        if (!(maxEntry > 0.0) || !std::isfinite(frobeniusSquaredUpper))
            return TransformCondition3d::Unknown;
        const double frobeniusUpper = std::nextafter(std::sqrt(frobeniusSquaredUpper),
            std::numeric_limits<double>::infinity());
        const double denominatorSquareUpper = std::nextafter(frobeniusUpper * frobeniusUpper,
            std::numeric_limits<double>::infinity());
        const double denominatorUpper = std::nextafter(denominatorSquareUpper * frobeniusUpper,
            std::numeric_limits<double>::infinity());
        if (!std::isfinite(denominatorUpper) || denominatorUpper <= 0.0)
            return TransformCondition3d::Unknown;

        const auto determinant = TransformExactDeterminantExpansion3d(scaled);
        if (determinant.valid && !determinant.terms.empty())
        {
            const double leading = std::abs(determinant.terms.back());
            double otherTermsUpper = 0.0;
            for (std::size_t i = 0; i + 1 < determinant.terms.size(); ++i)
                otherTermsUpper = std::nextafter(otherTermsUpper + std::abs(determinant.terms[i]),
                    std::numeric_limits<double>::infinity());
            const double determinantLower = std::nextafter(leading - otherTermsUpper,
                -std::numeric_limits<double>::infinity());
            if (determinantLower > 0.0)
            {
                const double reciprocalConditionLower = std::nextafter(determinantLower / denominatorUpper,
                    -std::numeric_limits<double>::infinity());
                if (reciprocalConditionLower > relativeThreshold)
                    return TransformCondition3d::WellConditioned;
            }
        }

        // Certify a lower bound for sigmaMin/sigmaMax from an approximate left
        // inverse. The candidate inverse may be rounded; only the outward bound
        // on I - B*A is used as proof.
        const auto certifyWellConditionedFromInverse = [&]()
        {
            double cofactors[3][3]{};
            cofactors[0][0] = std::fma(scaled[1][1], scaled[2][2],
                                       -scaled[1][2] * scaled[2][1]);
            cofactors[0][1] = std::fma(scaled[1][2], scaled[2][0],
                                       -scaled[1][0] * scaled[2][2]);
            cofactors[0][2] = std::fma(scaled[1][0], scaled[2][1],
                                       -scaled[1][1] * scaled[2][0]);
            cofactors[1][0] = std::fma(scaled[0][2], scaled[2][1],
                                       -scaled[0][1] * scaled[2][2]);
            cofactors[1][1] = std::fma(scaled[0][0], scaled[2][2],
                                       -scaled[0][2] * scaled[2][0]);
            cofactors[1][2] = std::fma(scaled[0][1], scaled[2][0],
                                       -scaled[0][0] * scaled[2][1]);
            cofactors[2][0] = std::fma(scaled[0][1], scaled[1][2],
                                       -scaled[0][2] * scaled[1][1]);
            cofactors[2][1] = std::fma(scaled[0][2], scaled[1][0],
                                       -scaled[0][0] * scaled[1][2]);
            cofactors[2][2] = std::fma(scaled[0][0], scaled[1][1],
                                       -scaled[0][1] * scaled[1][0]);
            const double determinantApproximation = std::fma(
                scaled[0][0], cofactors[0][0],
                std::fma(scaled[0][1], cofactors[0][1], scaled[0][2] * cofactors[0][2]));
            if (!std::isfinite(determinantApproximation) || determinantApproximation == 0.0)
                return false;

            double inverse[3][3]{};
            double inverseNormSquaredUpper = 0.0;
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column)
                {
                    inverse[row][column] = cofactors[column][row] / determinantApproximation;
                    if (!std::isfinite(inverse[row][column])) return false;
                    const double squareUpper = std::nextafter(inverse[row][column] * inverse[row][column],
                        std::numeric_limits<double>::infinity());
                    inverseNormSquaredUpper = std::nextafter(inverseNormSquaredUpper + squareUpper,
                        std::numeric_limits<double>::infinity());
                    if (!std::isfinite(inverseNormSquaredUpper)) return false;
                }

            double residualNormSquaredUpper = 0.0;
            for (int row = 0; row < 3; ++row)
                for (int column = 0; column < 3; ++column)
                {
                    double lower = 0.0;
                    double upper = 0.0;
                    for (int inner = 0; inner < 3; ++inner)
                    {
                        const double product = inverse[row][inner] * scaled[inner][column];
                        if (!std::isfinite(product)) return false;
                        lower = std::nextafter(lower + std::nextafter(product,
                            -std::numeric_limits<double>::infinity()),
                            -std::numeric_limits<double>::infinity());
                        upper = std::nextafter(upper + std::nextafter(product,
                            std::numeric_limits<double>::infinity()),
                            std::numeric_limits<double>::infinity());
                    }
                    const double identity = row == column ? 1.0 : 0.0;
                    lower = std::nextafter(lower - identity, -std::numeric_limits<double>::infinity());
                    upper = std::nextafter(upper - identity, std::numeric_limits<double>::infinity());
                    const double componentUpper = std::nextafter(
                        std::max(std::abs(lower), std::abs(upper)),
                        std::numeric_limits<double>::infinity());
                    const double squareUpper = std::nextafter(componentUpper * componentUpper,
                        std::numeric_limits<double>::infinity());
                    residualNormSquaredUpper = std::nextafter(
                        residualNormSquaredUpper + squareUpper,
                        std::numeric_limits<double>::infinity());
                    if (!std::isfinite(residualNormSquaredUpper)) return false;
                }

            const double residualNormUpper = std::nextafter(std::sqrt(residualNormSquaredUpper),
                std::numeric_limits<double>::infinity());
            if (!(residualNormUpper < 1.0)) return false;
            const double inverseNormUpper = std::nextafter(std::sqrt(inverseNormSquaredUpper),
                std::numeric_limits<double>::infinity());
            const double denominatorUpper = std::nextafter(inverseNormUpper * frobeniusUpper,
                std::numeric_limits<double>::infinity());
            if (!(denominatorUpper > 0.0) || !std::isfinite(denominatorUpper)) return false;
            const double numeratorLower = std::nextafter(1.0 - residualNormUpper,
                -std::numeric_limits<double>::infinity());
            const double reciprocalConditionLower = std::nextafter(numeratorLower / denominatorUpper,
                -std::numeric_limits<double>::infinity());
            return reciprocalConditionLower > relativeThreshold;
        };
        if (certifyWellConditionedFromInverse())
            return TransformCondition3d::WellConditioned;

        const auto residualUpper = [&](const double candidate[3])
        {
            double componentUpper[3]{};
            for (int row = 0; row < 3; ++row)
            {
                double lower = 0.0, upper = 0.0;
                for (int column = 0; column < 3; ++column)
                {
                    const double product = scaled[row][column] * candidate[column];
                    if (!std::isfinite(product)) return std::numeric_limits<double>::infinity();
                    lower = std::nextafter(lower + std::nextafter(product,
                        -std::numeric_limits<double>::infinity()), -std::numeric_limits<double>::infinity());
                    upper = std::nextafter(upper + std::nextafter(product,
                        std::numeric_limits<double>::infinity()), std::numeric_limits<double>::infinity());
                }
                componentUpper[row] = std::max(std::abs(lower), std::abs(upper));
            }
            double normUpper = 0.0;
            for (double component : componentUpper)
                normUpper = std::nextafter(std::hypot(normUpper, component),
                    std::numeric_limits<double>::infinity());
            return normUpper;
        };
        for (const auto [first, second] : {std::pair{0, 1}, std::pair{0, 2}, std::pair{1, 2}})
        {
            const SCVector3d a{scaled[first][0], scaled[first][1], scaled[first][2]};
            const SCVector3d b{scaled[second][0], scaled[second][1], scaled[second][2]};
            const SCVector3d cross = Cross(a, b);
            const double candidate[3] = {cross.x, cross.y, cross.z};
            const double candidateScale = std::max({std::abs(candidate[0]), std::abs(candidate[1]),
                                                    std::abs(candidate[2])});
            if (!(candidateScale > 0.0) || !std::isfinite(candidateScale)) continue;
            const double residual = residualUpper(candidate);
            const double denominatorLower = std::nextafter(candidateScale * maxEntry,
                -std::numeric_limits<double>::infinity());
            if (!(denominatorLower > 0.0) || !std::isfinite(residual)) continue;
            const double reciprocalConditionUpper = std::nextafter(residual / denominatorLower,
                std::numeric_limits<double>::infinity());
            if (reciprocalConditionUpper <= relativeThreshold)
                return TransformCondition3d::IllConditioned;
        }
        return TransformCondition3d::Unknown;
    }

}
