#include "hybrid_astar/state_discretizer.hpp"

#include "hybrid_astar/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>

namespace hybrid_astar {

StateDiscretizer::StateDiscretizer(const GridMap& map, std::size_t theta_bins)
    : map_(map), theta_bins_(theta_bins)
{
    constexpr auto max_bins = static_cast<std::size_t>(std::numeric_limits<int>::max());
    if (theta_bins_ == 0 || theta_bins_ > max_bins) {
        throw std::invalid_argument("theta_bins must be positive and fit in an int");
    }
}

std::optional<StateKey> StateDiscretizer::makeKey(const Pose2D& pose, Direction previous_direction,
                                                 int previous_steering_index) const noexcept
{
    const auto cell = map_.worldToGrid(pose.x, pose.y);
    if (!cell || !isFinite(pose.yaw)) {
        return std::nullopt;
    }

    const long double yaw = normalizeAngle(pose.yaw);
    constexpr long double full_turn = 2.0L * kPi;
    const long double scaled_yaw = yaw * theta_bins_;
    const long double half_bin_offset = theta_bins_ % 2 == 0 ? 0.0L : 0.5L;
    // Locate a neighboring edge, then classify the heading by which side it falls on.
    const long double nearest_bin_offset = std::round(scaled_yaw / full_turn + half_bin_offset);
    const long double edge_offset = nearest_bin_offset - half_bin_offset;
    const long double scaled_edge = edge_offset * full_turn;
    bool below_edge = scaled_yaw < scaled_edge;
    if (scaled_yaw == scaled_edge) {
        // A fused multiply-add recovers each product's roundoff when the rounded values tie.
        const long double yaw_roundoff = std::fma(yaw, theta_bins_, -scaled_yaw);
        const long double edge_roundoff = std::fma(edge_offset, full_turn, -scaled_edge);
        below_edge = yaw_roundoff < edge_roundoff;
    }

    // Each edge belongs to the bin on its right.
    const long double bin = nearest_bin_offset + theta_bins_ / 2 - (below_edge ? 1 : 0);
    // A yaw just below pi can round to the upper bin boundary.
    const long double last_bin = theta_bins_ - 1;
    const int theta_bin = static_cast<int>(std::min(bin, last_bin));
    return StateKey{cell->x, cell->y, theta_bin, previous_direction, previous_steering_index};
}

std::size_t StateKeyHash::operator()(const StateKey& key) const noexcept
{
    const std::hash<int> hash_int;
    std::size_t seed = hash_int(key.x_index);
    const auto combine = [&](int value) {
        seed ^= hash_int(value) + 0x9e3779b9u + (seed << 6) + (seed >> 2);
    };
    combine(key.y_index);
    combine(key.theta_bin);
    combine(static_cast<int>(key.previous_direction));
    combine(key.previous_steering_index);
    return seed;
}

}  // namespace hybrid_astar
