#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <utility>

namespace hybrid_astar::detail {

struct Interval {
    long double min;
    long double max;

    bool overlaps(Interval other) const { return min <= other.max && other.min <= max; }
};

// Error-free TwoSum. The operands can have either sign or magnitude. Extended
// precision has exponent headroom for the product of a binary64 step and size_t.
struct Sum {
    long double value;
    long double error;
};

inline Sum twoSum(long double a, long double b)
{
    const auto value = a + b;
    const auto b_part = value - a;
    return {value, (a - (value - b_part)) + (b - b_part)};
}

inline Interval outward(Sum sum)
{
    constexpr auto infinity = std::numeric_limits<long double>::infinity();
    return {sum.error < 0 ? std::nextafter(sum.value, -infinity) : sum.value,
            sum.error > 0 ? std::nextafter(sum.value, infinity) : sum.value};
}

inline Interval translate(Interval interval, long double shift)
{
    if (shift == 0) {
        return interval;
    }
    const auto lower = outward(twoSum(interval.min, shift));
    if (interval.min == interval.max) {
        return lower;
    }
    return {lower.min, outward(twoSum(interval.max, shift)).max};
}

// Grow a low-to-high, nonoverlapping expansion with error-free additions.
// Four terms suffice for index*resolution (high and low), origin and -anchor.
// The fifth slot allows an exact comparison against a rounding candidate.
class EdgeExpansion {
public:
    void add(long double value)
    {
        unsigned kept = 0;
        for (unsigned i = 0; i < count_; ++i) {
            const auto sum = twoSum(value, parts_[i]);
            if (sum.error != 0) {
                parts_[kept++] = sum.error;
            }
            value = sum.value;
        }
        if (value != 0) {
            parts_[kept++] = value;
        }
        count_ = kept;
    }

    Interval bounds() const
    {
        Interval result{0, 0};
        for (auto i = count_; i > 0; --i) {
            result = translate(result, parts_[i - 1]);
        }
        if (result.min == result.max) {
            return result;
        }
        // Tight directed rounding keeps the two boundary functions monotone
        // for binary search. Each comparison uses the sign of an exact sum.
        for (;;) {
            const auto middle = result.min + (result.max - result.min) / 2;
            if (middle == result.min || middle == result.max) {
                if (compare(result.min) == 0) return {result.min, result.min};
                if (compare(result.max) == 0) return {result.max, result.max};
                return result;
            }
            const auto sign = compare(middle);
            if (sign == 0) return {middle, middle};
            if (sign < 0) {
                result.max = middle;
            } else {
                result.min = middle;
            }
        }
    }

private:
    long double compare(long double candidate) const
    {
        auto difference = *this;
        difference.add(-candidate);
        return difference.count_ ? difference.parts_[difference.count_ - 1] : 0;
    }

    std::array<long double, 5> parts_{};
    unsigned count_ = 0;
};

template <typename Predicate>
std::size_t firstMatchingCell(std::size_t size, Predicate matches)
{
    std::size_t first = 0;
    while (first < size) {
        const auto middle = first + (size - first) / 2;
        if (matches(middle)) {
            size = middle;
        } else {
            first = middle + 1;
        }
    }
    return first;
}

struct GridAxis {
    double origin;
    double resolution;
    std::size_t size;

    double published(double index) const noexcept { return std::fma(index, resolution, origin); }

    std::optional<int> containingCell(double world) const noexcept
    {
        if (!std::isfinite(world) || world < origin || world >= published(size)) {
            return std::nullopt;
        }
        // The strict comparison assigns a point on a published line to its
        // right cell, including when several neighboring lines round together.
        const auto index = firstMatchingCell(size, [&](std::size_t i) {
            return world < published(i + 1);
        });
        if (index > std::numeric_limits<int>::max()) {
            return std::nullopt;
        }
        return static_cast<int>(index);
    }
};

class AnchoredGridAxis {
public:
    AnchoredGridAxis(GridAxis grid, double anchor)
        : grid_(grid), anchor_(anchor)
    {
        int exponent;
        // With zero origin and a binary power-of-two step, every such line is
        // exactly representable. This includes the common unit and half-unit maps.
        exact_world_lines_ = grid.origin == 0 && std::frexp(grid.resolution, &exponent) == 0.5 &&
                             grid.size <= (1ULL << std::numeric_limits<double>::digits) &&
                             std::isfinite(static_cast<double>(grid.size) * grid.resolution);
    }

    std::size_t size() const { return grid_.size; }

    Interval edge(std::size_t index) const
    {
        if (exact_world_lines_) {
            const auto world = static_cast<double>(index) * grid_.resolution;
            return outward(twoSum(world, -static_cast<long double>(anchor_)));
        }
        const auto published = grid_.published(index);
        if (index == 0 || (index == size() && std::isfinite(published))) {
            // The external map domain follows its published half-open limits.
            return outward(twoSum(published, -static_cast<long double>(anchor_)));
        }

        // FMA recovers every lost bit of the rounded product. On the target
        // long double represents all size_t indices and has exponent headroom
        // for both this product and the subtraction of two finite world points.
        const auto i = static_cast<long double>(index);
        const auto step = static_cast<long double>(grid_.resolution);
        const auto product = i * step;
        EdgeExpansion line;
        line.add(std::fma(i, step, -product));
        line.add(product);
        line.add(grid_.origin);
        line.add(-static_cast<long double>(anchor_));
        auto exact = line.bounds();
        if (std::isfinite(published)) {
            const auto point = outward(twoSum(published, -static_cast<long double>(anchor_)));
            exact = {std::min(exact.min, point.min), std::max(exact.max, point.max)};
        }
        return exact;
    }

    std::pair<std::size_t, std::size_t> intersectingCells(Interval extent) const
    {
        const auto first = firstMatchingCell(size(), [&](std::size_t i) {
            return edge(i + 1).max >= extent.min;
        });
        const auto end = firstMatchingCell(size(), [&](std::size_t i) {
            return edge(i).min > extent.max;
        });
        return {first, end};
    }

private:
    GridAxis grid_;
    double anchor_;
    bool exact_world_lines_;
};

}  // namespace hybrid_astar::detail
