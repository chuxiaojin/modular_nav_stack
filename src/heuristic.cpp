#include "hybrid_astar/heuristic.hpp"

#include "hybrid_astar/math_utils.hpp"
#include "planning_work.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <stdexcept>
#include <utility>

namespace hybrid_astar {

namespace {

// [Antigravity handoff]: Updated this stale comment (final-whole-branch-review.md Minor).
// Build conservative outward world bounds for a cell relative to worldToGrid's
// published FMA edges and collision checker rounding for the goal-tolerance disk check.
double outwardCellEdge(std::size_t index, double origin, double resolution, double toward)
{
    const double grid_edge = std::nextafter(static_cast<double>(index), toward);
    const double offset = std::nextafter(grid_edge * resolution, toward);
    return std::nextafter(origin + offset, toward);
}

double cellAxisDistance(std::size_t index, double origin, double resolution, double goal)
{
    constexpr double infinity = std::numeric_limits<double>::infinity();
    const double lo = outwardCellEdge(index, origin, resolution, -infinity);
    const double hi = outwardCellEdge(index + 1, origin, resolution, infinity);
    // Match the double subtraction used for goal acceptance and round the bound down.
    return std::nextafter(std::max({0.0, lo - goal, goal - hi}), 0.0);
}

}  // namespace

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

ObstacleAwareHeuristic::ObstacleAwareHeuristic(const GridMap& map, Pose2D goal, bool unknown_is_obstacle)
    : ObstacleAwareHeuristic(map, goal, unknown_is_obstacle, {})
{
}

ObstacleAwareHeuristic::ObstacleAwareHeuristic(const GridMap& map, Pose2D goal, bool unknown_is_obstacle,
                                               const std::function<void()>& check)
    : map_(map), goal_(goal), unknown_is_obstacle_(unknown_is_obstacle), euclidean_(goal)
{
    const auto size = map.cells().size();
    distances_.reserve(size);
    while (distances_.size() < size) {
        if (check) {
            check();
        }
        const auto count = std::min<std::size_t>(4096, size - distances_.size());
        distances_.insert(distances_.end(), count, std::numeric_limits<double>::infinity());
    }
    const auto width = map.width();
    const auto can_enter = [&](std::size_t x, std::size_t y) { return traversable(y * width + x); };
    const auto target = map.worldToGrid(goal.x, goal.y);
    if (!target || !can_enter(target->x, target->y)) {
        return;
    }

    using Entry = std::pair<double, std::size_t>;  // Distance, then row-major index for ties.
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    const auto target_index = target->y * width + target->x;
    distances_[target_index] = 0.0;
    open.emplace(0.0, target_index);
    const double orthogonal = map.resolution();
    const double diagonal = orthogonal * std::sqrt(2.0);

    std::size_t popped = 0;
    while (!open.empty()) {
        if (popped++ % 256 == 0 && check) {
            check();
        }
        const auto [distance, index] = open.top();
        open.pop();
        if (distance != distances_[index]) {
            continue;
        }
        const auto x = index % width;
        const auto y = index / width;
        const auto last_x = std::min(x + 1, width - 1);
        const auto last_y = std::min(y + 1, map.height() - 1);
        for (auto ny = y == 0 ? 0 : y - 1; ny <= last_y; ++ny) {
            for (auto nx = x == 0 ? 0 : x - 1; nx <= last_x; ++nx) {
                if ((nx == x && ny == y) || !can_enter(nx, ny)) {
                    continue;
                }
                const bool is_diagonal = nx != x && ny != y;
                if (is_diagonal && (!can_enter(nx, y) || !can_enter(x, ny))) {
                    continue;
                }
                // Reserve infinity for unreachable cells even if a reachable detour overflows.
                const double candidate = std::min(distance + (is_diagonal ? diagonal : orthogonal),
                                                   std::numeric_limits<double>::max());
                const auto neighbor = ny * width + nx;
                if (candidate < distances_[neighbor]) {
                    distances_[neighbor] = candidate;
                    open.emplace(candidate, neighbor);
                }
            }
        }
    }
}

bool ObstacleAwareHeuristic::traversable(std::size_t index) const noexcept
{
    const auto state = map_.cells()[index];
    return state == CellState::Free || (state == CellState::Unknown && !unknown_is_obstacle_);
}

bool ObstacleAwareHeuristic::isDefinitelyDisconnected(const Pose2D& start,
                                                      double position_tolerance) const noexcept
{
    return disconnected(start, position_tolerance, {});
}

bool ObstacleAwareHeuristic::disconnected(const Pose2D& start, double position_tolerance,
                                          const std::function<void()>& check) const
{
    const auto root = map_.worldToGrid(start.x, start.y);
    const auto target = map_.worldToGrid(goal_.x, goal_.y);
    if (!root || !target || !std::isfinite(position_tolerance) || position_tolerance < 0.0) {
        return false;
    }
    const auto width = map_.width();
    const auto index = root->y * width + root->x;
    if (!traversable(index) || std::isfinite(distances_[index]) ||
        !std::isfinite(distances_[target->y * width + target->x])) {
        return false;
    }

    // Ignore yaw. An unreachable free cell touching the tolerance disk could still
    // contain an acceptable arrival in the start component. Include rectangle edges.
    // [Antigravity handoff]: Updated this stale comment (final-whole-branch-review.md Minor).
    // When the finite map span overflows subtraction, this double-precision helper
    // cannot bound cell edges reliably; conservatively fall back to full search.
    if (!std::isfinite(map_.worldMaxX() - map_.originX()) ||
        !std::isfinite(map_.worldMaxY() - map_.originY())) {
        return false;
    }
    for (std::size_t i = 0; i < distances_.size(); ++i) {
        if (i % 256 == 0 && check) {
            check();
        }
        if (!std::isfinite(distances_[i]) && traversable(i)) {
            const double dx = cellAxisDistance(i % width, map_.originX(), map_.resolution(), goal_.x);
            const double dy = cellAxisDistance(i / width, map_.originY(), map_.resolution(), goal_.y);
            if (std::nextafter(std::hypot(dx, dy), 0.0) <= position_tolerance) {
                return false;
            }
        }
    }
    return true;
}

double ObstacleAwareHeuristic::estimate(const Pose2D& pose) const noexcept
{
    if (const auto cell = map_.worldToGrid(pose.x, pose.y)) {
        const double distance = distances_[cell->y * map_.width() + cell->x];
        if (std::isfinite(distance)) {
            return distance;
        }
    }
    return euclidean_.estimate(pose);
}

std::unique_ptr<Heuristic> makeHeuristic(HeuristicType type, const GridMap& map,
                                         Pose2D goal, bool unknown_is_obstacle)
{
    switch (type) {
    case HeuristicType::Euclidean:
        return std::make_unique<EuclideanHeuristic>(goal);
    case HeuristicType::ObstacleAware:
        return std::make_unique<ObstacleAwareHeuristic>(map, goal, unknown_is_obstacle);
    }
    throw std::invalid_argument("unsupported heuristic type");
}

std::pair<std::unique_ptr<Heuristic>, bool> detail::HeuristicPreparation::prepare(
    const GridMap& map, const Pose2D& start, const Pose2D& goal, const PlannerConfig& config,
    const std::function<void()>& check)
{
    if (config.heuristic_type == HeuristicType::ObstacleAware) {
        std::unique_ptr<ObstacleAwareHeuristic> field(
            new ObstacleAwareHeuristic(map, goal, config.unknown_is_obstacle, check));
        const bool disconnected = field->disconnected(start, config.position_tolerance, check);
        return {std::move(field), disconnected};
    }
    return {makeHeuristic(config.heuristic_type, map, goal, config.unknown_is_obstacle), false};
}

}  // namespace hybrid_astar
