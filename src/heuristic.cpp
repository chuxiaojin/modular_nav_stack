#include "hybrid_astar/heuristic.hpp"

#include "hybrid_astar/math_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace hybrid_astar {

EuclideanHeuristic::EuclideanHeuristic(Pose2D goal) : goal_(goal)
{
    if (!isFinite(goal.x) || !isFinite(goal.y) || !isFinite(goal.yaw)) {
        throw std::invalid_argument("heuristic goal must be finite");
    }
}

double EuclideanHeuristic::estimate(const Pose2D& pose) const noexcept
{
    const long double dx = static_cast<long double>(goal_.x) - pose.x;
    const long double dy = static_cast<long double>(goal_.y) - pose.y;
    constexpr long double largest = std::numeric_limits<double>::max();
    return static_cast<double>(std::min(std::hypot(dx, dy), largest));
}

}  // namespace hybrid_astar
