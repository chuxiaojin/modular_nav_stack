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

    const double yaw = normalizeAngle(pose.yaw);
    const double turn_fraction = (yaw + kPi) / (2.0 * kPi);
    const double bin = std::floor(turn_fraction * static_cast<double>(theta_bins_));
    // A yaw just below pi can round to the upper bin boundary.
    const int theta_bin = static_cast<int>(std::min(bin, static_cast<double>(theta_bins_ - 1)));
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
