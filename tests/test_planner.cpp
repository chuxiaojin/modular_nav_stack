#include "hybrid_astar/planner.hpp"
#include "hybrid_astar/motion_model.hpp"
#include "search_context.hpp"
#include "test_support.hpp"

#include <cmath>
#include <cstdlib>
#include <queue>
#include <vector>

namespace {

using namespace hybrid_astar;
using namespace hybrid_astar::detail;

constexpr VehicleModel vehicle{1.0, 0.6, 0.2, 0.2, kPi / 6.0};

GridMap clearMap()
{
    return GridMap(30, 20, 0.5, 0.0, 0.0, std::vector<CellState>(600, CellState::Free));
}

void testOpenListOrdersByFThenHThenInsertion()
{
    std::priority_queue<OpenEntry, std::vector<OpenEntry>, OpenEntryCompare> open;
    open.push({4.0, 0.0, 0, 0});
    open.push({3.0, 2.0, 1, 1});
    open.push({3.0, 1.0, 3, 2});
    open.push({3.0, 1.0, 2, 3});
    for (std::size_t index : {3, 2, 1, 0}) {
        CHECK(open.top().node_index == index);
        open.pop();
    }
}

void testRelaxationReopensCheaperArrivalAndDiscardsStaleEntry()
{
    const StateKey key{2, 2, 0, Direction::Forward, 1};
    SearchContext context;
    SearchNode node{};
    CHECK(context.tryRelax(key, 10.0, node));
    CHECK(context.isCurrent(key, 10.0));
    CHECK(!context.tryRelax(key, 12.0, node));
    CHECK(!context.tryRelax(key, 10.0, node));
    CHECK(!context.tryRelax(key, 10.0 - 5e-13, node));
    context.markExpanded(key, 10.0);
    CHECK(context.tryRelax(key, 8.0, node));
    CHECK(!context.isCurrent(key, 10.0));
    CHECK(context.isCurrent(key, 8.0));
}

void checkSampledSegments(const std::vector<PathPoint>& path)
{
    CHECK(path.size() > 1);
    CHECK(path.front().accumulated_length == 0.0);
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const auto& point = path[i];
        const auto& next = path[i + 1];
        const double length = next.accumulated_length - point.accumulated_length;
        CHECK(length > 0.0);
        CHECK(point.direction != Direction::None);
        const auto predicted = propagate({point.x, point.y, point.yaw}, point.direction,
                                         point.steering_angle, length, vehicle);
        CHECK_NEAR(next.x, predicted.x, 1e-12);
        CHECK_NEAR(next.y, predicted.y, 1e-12);
        CHECK_NEAR(next.yaw, predicted.yaw, 1e-12);
    }
    CHECK(path.back().direction == Direction::None);
    CHECK(path.back().steering_angle == 0.0);
}

void testRepeatableOpenMapPath()
{
    const PlannerConfig config;
    const HybridAStarPlanner planner(config, vehicle);
    const auto map = clearMap();
    constexpr Pose2D start{2, 2, 0};
    constexpr Pose2D goal{8, 2, 0};
    const auto result = planner.plan(map, start, goal);
    CHECK(result.status == PlanStatus::SUCCESS);
    checkSampledSegments(result.path);
    CHECK_NEAR(result.path.front().x, start.x, 1e-12);
    CHECK_NEAR(result.path.front().y, start.y, 1e-12);
    CHECK_NEAR(result.path.front().yaw, start.yaw, 1e-12);
    const auto& end = result.path.back();
    CHECK_NEAR(result.goal_position_error, std::hypot(end.x - goal.x, end.y - goal.y), 1e-12);
    CHECK_NEAR(result.goal_yaw_error, std::abs(end.yaw), 1e-12);
    CHECK(result.goal_position_error <= config.position_tolerance);
    CHECK(result.goal_yaw_error <= config.yaw_tolerance);
    CHECK_NEAR(end.accumulated_length, 6.0, 1e-12);
    CHECK(result.expanded_nodes > 0);
    const auto repeated = planner.plan(map, start, goal);
    CHECK(repeated.path == result.path);
    CHECK(repeated.expanded_nodes == result.expanded_nodes);
}

void testImmediateGoalReturnsCanonicalStartYaw()
{
    const HybridAStarPlanner planner(PlannerConfig{}, vehicle);
    const auto result = planner.plan(clearMap(), {2, 2, kPi}, {2, 2, -kPi});
    CHECK(result.status == PlanStatus::SUCCESS);
    CHECK(result.path.size() == 1);
    CHECK(result.path.front().x == 2.0);
    CHECK(result.path.front().y == 2.0);
    CHECK_NEAR(result.path.front().yaw, -kPi, 0.0);
}

void testReversePathChangesOutgoingSteeringAtBoundary()
{
    PlannerConfig config;
    config.steering_fractions = {0, 1};
    config.position_tolerance = 1e-8;
    config.yaw_tolerance = 1e-8;
    const Pose2D start{5, 5, 0};
    const auto goal = propagate({4.5, 5, 0}, Direction::Reverse, vehicle.max_steering_angle,
                                0.5, vehicle);
    const auto result = HybridAStarPlanner(config, vehicle).plan(clearMap(), start, goal);
    CHECK(result.status == PlanStatus::SUCCESS);
    checkSampledSegments(result.path);
    CHECK_NEAR(result.path.back().accumulated_length, 1.0, 1e-12);
    CHECK_NEAR(result.path.back().x, goal.x, 1e-12);
    CHECK_NEAR(result.path.back().y, goal.y, 1e-12);
    CHECK_NEAR(result.path.back().yaw, goal.yaw, 1e-12);
    for (std::size_t i = 0; i + 1 < result.path.size(); ++i) {
        const auto& point = result.path[i];
        CHECK(point.direction == Direction::Reverse);
        CHECK(point.steering_angle == (point.accumulated_length < 0.5 ? 0.0 :
                                       vehicle.max_steering_angle));
    }
}

void testEqualCostChoicesFollowConfiguredSteeringOrder()
{
    PlannerConfig config;
    config.steering_fractions = {-1.0, 1.0};
    config.cost_weights.reverse = 0.0;
    config.position_tolerance = 0.51;
    config.yaw_tolerance = 0.05;
    const GridMap map(30, 20, 0.5, -5, -5, std::vector<CellState>(600, CellState::Free));
    const auto result = HybridAStarPlanner(config, vehicle).plan(map, {0, 0, 0}, {0, 0, 0.25});
    CHECK(result.success());
    CHECK(!result.path.empty());
    CHECK(result.path.front().direction == Direction::Reverse);
    CHECK(result.path.front().steering_angle == -vehicle.max_steering_angle);
}

void testEqualCostDirectionsPreferForward()
{
    PlannerConfig config;
    config.steering_fractions = {1.0};
    config.cost_weights.reverse = 0.0;
    const double radius = 1.0 / std::tan(vehicle.max_steering_angle);
    config.primitive_length = radius * kPi / 2.0;
    config.position_tolerance = 2.5;
    config.yaw_tolerance = kPi;
    const GridMap map(30, 20, 0.5, -5, -5, std::vector<CellState>(600, CellState::Free));
    const auto result = HybridAStarPlanner(config, vehicle).plan(map, {0, 0, 0}, {0, 2 * radius, 0});
    CHECK(result.success());
    CHECK(!result.path.empty());
    CHECK(result.path.front().direction == Direction::Forward);
}

void testRejectsPrimitiveThatCrossesOccupiedCell()
{
    PlannerConfig config;
    config.steering_fractions = {0};
    config.primitive_length = 4.0;
    std::vector<CellState> cells(600, CellState::Free);
    cells[4 * 30 + 8] = CellState::Occupied;
    const GridMap map(30, 20, 0.5, 0, 0, cells);
    const auto result = HybridAStarPlanner(config, vehicle).plan(map, {2, 2, 0}, {6, 2, 0});
    CHECK(result.status == PlanStatus::NO_PATH_FOUND);
    CHECK(result.path.empty());
}

void testRejectsUnsupportedHeuristic()
{
    PlannerConfig config;
    config.heuristic_type = HeuristicType::ObstacleAware;
    const HybridAStarPlanner planner(config, vehicle);
    const auto map = clearMap();
    const auto result = planner.plan(map, {2, 2, 0}, {8, 2, 0});
    CHECK(result.status == PlanStatus::INVALID_INPUT);
    CHECK(!result.message.empty());
    CHECK(result.message == planner.plan(map, {2, 2, 0}, {8, 2, 0}).message);
}

}  // namespace

int main()
{
    int status = EXIT_SUCCESS;
    for (const auto test : {testOpenListOrdersByFThenHThenInsertion,
                           testRelaxationReopensCheaperArrivalAndDiscardsStaleEntry,
                           testRepeatableOpenMapPath, testImmediateGoalReturnsCanonicalStartYaw,
                           testReversePathChangesOutgoingSteeringAtBoundary,
                           testEqualCostChoicesFollowConfiguredSteeringOrder, testEqualCostDirectionsPreferForward,
                           testRejectsPrimitiveThatCrossesOccupiedCell, testRejectsUnsupportedHeuristic}) {
        if (test_support::run(test) != EXIT_SUCCESS) {
            status = EXIT_FAILURE;
        }
    }
    return status;
}
