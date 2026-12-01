#include "hybrid_astar/planner.hpp"
#include "hybrid_astar/motion_model.hpp"
#include "hybrid_astar/collision_checker.hpp"
#include "search_context.hpp"
#include "planning_work.hpp"
#include "scenario_sweep.hpp"
#include "test_support.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <limits>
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

void testExtremePriorityAndDuplicateRelaxation()
{
    const StateKey key{2, 2, 0, Direction::Forward, 1};
    const double max = std::numeric_limits<double>::max();
    SearchContext context;
    SearchNode node{};
    node.h = max;
    CHECK(context.tryRelax(key, max, node));
    CHECK(std::isfinite(context.open.top().f));
    CHECK(context.open.top().f > max);
    CHECK(!context.tryRelax(key, max, node));
    CHECK(context.nodes.size() == 1);
    context.markExpanded(key, max);
    CHECK(context.tryRelax(key, std::nextafter(max, 0.0), node));
    CHECK(!context.isCurrent(key, max));
}

void testNonfiniteCandidatesNeverEnterQueue()
{
    const StateKey key{};
    for (double invalid : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        SearchContext context;
        SearchNode node{};
        CHECK(!context.tryRelax(key, invalid, node));
        node.h = invalid;
        CHECK(!context.tryRelax(key, 0.0, node));
        CHECK(context.open.empty() && context.nodes.empty());
    }
}

void testSaturatedPriorityKeepsDuplicateRelaxationStrict()
{
    const StateKey key{};
    const auto largest = std::numeric_limits<long double>::max();
    CHECK(addCosts(largest, largest) == largest);
    SearchContext context;
    SearchNode node{};
    node.h = std::numeric_limits<double>::max();
    CHECK(context.tryRelax(key, largest, node));
    CHECK(context.open.top().f == largest);
    CHECK(!context.tryRelax(key, largest, node));
    CHECK(context.nodes.size() == 1);
}

void testExtremeReverseCostStillFindsFiniteLengthPath()
{
    PlannerConfig config;
    config.steering_fractions = {0};
    config.primitive_length = 2;
    config.cost_weights.reverse = std::numeric_limits<double>::max();
    const auto result = HybridAStarPlanner(config, vehicle).plan(clearMap(), {8, 2, 0}, {4, 2, 0});
    CHECK(result.status == PlanStatus::SUCCESS);
    CHECK_NEAR(result.reverse_distance, 4.0, 1e-12);
}

void checkSampledSegments(const std::vector<PathPoint>& path, const VehicleModel& body = vehicle)
{
    CHECK(path.size() > 1);
    CHECK(path.front().accumulated_length == 0.0);
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const auto& point = path[i];
        const auto& next = path[i + 1];
        const double length = next.accumulated_length - point.accumulated_length;
        CHECK(std::isfinite(length) && length > 0.0);
        CHECK(point.x != next.x || point.y != next.y);
        CHECK(point.direction != Direction::None);
        const auto predicted = propagate({point.x, point.y, point.yaw}, point.direction,
                                         point.steering_angle, length, body);
        CHECK_NEAR(next.x, predicted.x, 1e-12);
        CHECK_NEAR(next.y, predicted.y, 1e-12);
        CHECK_NEAR(shortestAngleDifference(next.yaw, predicted.yaw), 0.0, 1e-12);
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
    CHECK(result.expanded_nodes == 0);
    CHECK(result.path_length == 0.0);
    CHECK(result.reverse_distance == 0.0);
    CHECK(result.gear_switch_count == 0);
    CHECK(result.goal_position_error == 0.0);
    CHECK(result.goal_yaw_error == 0.0);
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
    CHECK_NEAR(result.reverse_distance, 1.0, 1e-9);
    CHECK(result.gear_switch_count == 0);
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

void testRootActionHasNoGearOrSteeringChangeCost()
{
    PlannerConfig config;
    config.max_expansions = 1;
    config.position_tolerance = config.yaw_tolerance = 1e-8;
    config.steering_fractions = {0, 1};
    config.cost_weights.gear_switch = config.cost_weights.steering_change = 1e20;
    const Pose2D start{3, 3, 0};
    const auto goal = propagate(start, Direction::Forward, vehicle.max_steering_angle, 0.5, vehicle);
    // With no history penalty, an expensive curved arrival loses to the straight step.
    config.cost_weights.steering = 2;
    CHECK(HybridAStarPlanner(config, vehicle).plan(clearMap(), start, goal).status ==
          PlanStatus::MAX_EXPANSIONS_REACHED);
    // With no steering magnitude penalty either, that same curved arrival wins.
    config.cost_weights.steering = 0;
    CHECK(HybridAStarPlanner(config, vehicle).plan(clearMap(), start, goal).success());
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

void testThinWallAndCoarseSamplingBound()
{
    const VehicleModel tiny{0.001, 0.002, 0, 0, 0.3};
    PlannerConfig config;
    config.steering_fractions = {0};
    config.primitive_length = 0.5;
    config.position_tolerance = 0.001;
    const Pose2D start{0.155, 0.105, 0}, goal{0.655, 0.105, 0};
    for (double bound : {0.1, 2.0}) {
        config.max_body_point_motion = bound;
        const HybridAStarPlanner planner(config, tiny);
        std::vector<CellState> cells(90 * 20, CellState::Free);
        for (int y = 0; y < 20; ++y) {
            cells[y * 90 + 42] = CellState::Occupied;
        }
        const GridMap wall(90, 20, 0.01, 0, 0, cells);
        const auto blocked = planner.plan(wall, start, goal);
        CHECK(blocked.status == PlanStatus::NO_PATH_FOUND);
        CHECK(blocked.path.empty());

        cells[10 * 90 + 42] = CellState::Free;
        const GridMap opening(90, 20, 0.01, 0, 0, cells);
        const auto result = planner.plan(opening, start, goal);
        CHECK(result.success());
        for (std::size_t i = 1; i < result.path.size(); ++i) {
            CHECK(result.path[i].x - result.path[i - 1].x <= opening.resolution());
        }
        scenario_test::sweep::checkPath(result, opening, tiny, config);
    }
}

void checkFailure(const PlanResult& result)
{
    CHECK(!result.success());
    CHECK(!result.message.empty());
    CHECK(result.path.empty());
    CHECK(result.path_length == 0.0);
    CHECK(result.reverse_distance == 0.0);
    CHECK(result.gear_switch_count == 0);
    CHECK(result.goal_position_error == 0.0);
    CHECK(result.goal_yaw_error == 0.0);
    CHECK(result.planning_time_ms >= 0.0);
}

void testInvalidPosesPrecedeCollisionAndTimeout()
{
    PlannerConfig config;
    config.max_planning_time = std::chrono::nanoseconds{1};
    config.steering_fractions = {0};
    const HybridAStarPlanner planner(config, vehicle);
    const auto map = clearMap();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto bad_start = planner.plan(map, {nan, 2, 0}, {2, 2, 0});
    CHECK(bad_start.status == PlanStatus::INVALID_INPUT);
    checkFailure(bad_start);
    CHECK(bad_start.expanded_nodes == 0);
    const auto bad_goal = planner.plan(map, {-1, 2, 0}, {2, 2, nan});
    CHECK(bad_goal.status == PlanStatus::INVALID_INPUT);
    checkFailure(bad_goal);
    CHECK(bad_goal.expanded_nodes == 0);
    const auto only_bad_goal = planner.plan(map, {2, 2, 0}, {2, 2, nan});
    CHECK(only_bad_goal.status == PlanStatus::INVALID_INPUT);
    checkFailure(only_bad_goal);
    CHECK(only_bad_goal.expanded_nodes == 0);
}

void testInvalidVehicleFailsBeforeEndpointChecks()
{
    VehicleModel invalid = vehicle;
    invalid.width = 0.0;
    const auto result = HybridAStarPlanner(PlannerConfig{}, invalid).plan(clearMap(), {2, 2, 0}, {2, 2, 0});
    CHECK(result.status == PlanStatus::INVALID_INPUT);
    checkFailure(result);
    CHECK(result.expanded_nodes == 0);
}

void testInflatedFootprintOverflowIsInvalidInput()
{
    VehicleModel huge = vehicle;
    huge.wheelbase = std::numeric_limits<double>::max();
    huge.front_overhang = huge.wheelbase;
    const auto result = HybridAStarPlanner(PlannerConfig{}, huge).plan(clearMap(), {2, 2, 0}, {2, 2, 0});
    CHECK(result.status == PlanStatus::INVALID_INPUT);
    checkFailure(result);
    CHECK(result.expanded_nodes == 0);
}

void testInvalidConfigFailsBeforeImmediateSuccess()
{
    PlannerConfig config;
    config.max_expansions = 0;
    const auto result = HybridAStarPlanner(config, vehicle).plan(clearMap(), {2, 2, 0}, {2, 2, 0});
    CHECK(result.status == PlanStatus::INVALID_INPUT);
    checkFailure(result);
    CHECK(result.expanded_nodes == 0);
}

void testEndpointCollisionPrecedesImmediateSuccessAndTimeout()
{
    PlannerConfig config;
    config.max_planning_time = std::chrono::nanoseconds{1};
    const HybridAStarPlanner planner(config, vehicle);
    std::vector<CellState> cells(600, CellState::Free);
    cells[4 * 30 + 8] = CellState::Occupied;
    const GridMap map(30, 20, 0.5, 0, 0, cells);
    // Only the vehicle's nose overlaps the occupied cell at x = 4.
    constexpr Pose2D colliding{3, 2, 0};
    constexpr Pose2D free{2, 2, 0};
    constexpr Pose2D outside{-1, 2, 0};
    for (const auto blocked : {colliding, outside}) {
        const auto start = planner.plan(map, blocked, blocked);
        CHECK(start.status == PlanStatus::START_IN_COLLISION);
        checkFailure(start);
        CHECK(start.expanded_nodes == 0);
        const auto goal = planner.plan(map, free, blocked);
        CHECK(goal.status == PlanStatus::GOAL_IN_COLLISION);
        checkFailure(goal);
        CHECK(goal.expanded_nodes == 0);
    }

    std::vector<CellState> edge_cells(100, CellState::Free);
    edge_cells[3 * 10 + 4] = CellState::Occupied;
    const GridMap edge_map(10, 10, 1, 0, 0, edge_cells);
    const VehicleModel body{2, 1, 0, 0, 0.5};
    const CollisionChecker checker(edge_map, body, true, 0);
    const HybridAStarPlanner edge_planner(config, body);
    for (double yaw : {0., 2 * kPi}) {
        for (double y : {2.4, 2.5}) {
            const Pose2D pose{2.5, y, yaw};
            const auto result = edge_planner.plan(edge_map, pose, pose);
            CHECK(result.status == (y == 2.5 ? PlanStatus::START_IN_COLLISION : PlanStatus::SUCCESS));
            CHECK(checker.isPoseCollision(pose) == (result.status == PlanStatus::START_IN_COLLISION));
        }
    }
}

void testOccupiedStartWithRoundedFrontOverhang()
{
    std::vector<CellState> cells(16, CellState::Free);
    cells[2] = CellState::Occupied;
    const auto check_start = [&](double resolution, double origin, VehicleModel model,
                                 double contact_x, double clear_x) {
        const GridMap map(4, 4, resolution, origin, 0, cells);
        const HybridAStarPlanner planner(PlannerConfig{}, model);
        const Pose2D contact{contact_x, resolution / 2, 0}, clear{clear_x, resolution / 2, 0};
        CHECK(planner.plan(map, clear, clear).success());
        const auto blocked = planner.plan(map, contact, contact);
        CHECK(blocked.status == PlanStatus::START_IN_COLLISION);
        checkFailure(blocked);
    };
    check_start(1, -0.7, {0.8, 0.4, 0.2, 0.1, 0.5}, 0.3, 0.29);
    check_start(0x1p53, -0x1p53, {0x1p53, 1, 1, 0, 0.5}, -0.5, -8);
}

void testSealedGoalExhaustsSearch()
{
    PlannerConfig config;
    config.steering_fractions = {0};
    std::vector<CellState> cells(600, CellState::Free);
    for (std::size_t y = 0; y < 20; ++y) {
        cells[y * 30 + 10] = CellState::Occupied;
    }
    const GridMap map(30, 20, 0.5, 0, 0, cells);
    const auto result = HybridAStarPlanner(config, vehicle).plan(map, {2, 2, 0}, {8, 2, 0});
    CHECK(result.status == PlanStatus::NO_PATH_FOUND);
    checkFailure(result);
    CHECK(result.expanded_nodes > 0);
}

void testObstacleAwareRejectsSealedGoalBeforeExpansion()
{
    std::vector<CellState> cells(9 * 9, CellState::Free);
    for (int i = 3; i <= 7; ++i) {
        cells[3 * 9 + i] = cells[7 * 9 + i] = CellState::Occupied;
        cells[i * 9 + 3] = cells[i * 9 + 7] = CellState::Occupied;
    }
    const GridMap map(9, 9, 1.0, 0, 0, cells);
    PlannerConfig config;
    config.heuristic_type = HeuristicType::ObstacleAware;
    config.max_expansions = 1;
    const auto result = HybridAStarPlanner(config, vehicle).plan(map, {1.5, 2.0, 0}, {5.5, 5.5, 0});
    CHECK(result.status == PlanStatus::NO_PATH_FOUND);
    CHECK(result.path.empty());
    CHECK(result.expanded_nodes == 0);

    config.max_planning_time = std::chrono::nanoseconds{1};
    const auto expired = HybridAStarPlanner(config, vehicle).plan(map, {1.5, 2.0, 0}, {5.5, 5.5, 0});
    CHECK(expired.status == PlanStatus::TIMEOUT);
    CHECK(expired.expanded_nodes == 0);
}

void testRoundedGoalDistanceAllowsStraightArrivalAcrossWall()
{
    constexpr double resolution = 0x1p56;
    constexpr double target_x = 0x1p59;
    std::vector<CellState> cells(12, CellState::Free);
    cells[1] = CellState::Occupied;
    const GridMap map(12, 1, resolution, -resolution - 16, 0, cells);
    PlannerConfig config;
    config.position_tolerance = target_x;
    config.steering_fractions = {0};
    config.primitive_length = 64.0;
    for (auto mode : {HeuristicType::Euclidean, HeuristicType::ObstacleAware}) {
        config.heuristic_type = mode;
        const auto result = HybridAStarPlanner(config, vehicle).plan(map, {-100, 5, 0}, {target_x, 5, 0});
        CHECK(result.status == PlanStatus::SUCCESS);
        CHECK(result.expanded_nodes == 1);
        CHECK(result.path.back().x == -36.0);
        CHECK(result.goal_position_error == target_x);
    }
}

void testObstacleAwareAllowsReachableGoalToleranceAcrossWall()
{
    std::vector<CellState> cells(16 * 16, CellState::Free);
    for (int y = 0; y < 16; ++y) {
        cells[y * 16 + 8] = CellState::Occupied;
    }
    const GridMap map(16, 16, 1.0, 0, 0, cells);
    PlannerConfig config;
    config.heuristic_type = HeuristicType::ObstacleAware;
    config.position_tolerance = 4.0;
    // The target is beyond the wall. A straight arrival at (6, 8) meets the tolerance.
    const auto result = HybridAStarPlanner(config, vehicle).plan(map, {3, 8, 0}, {10, 8, 0});
    CHECK(result.status == PlanStatus::SUCCESS);
    CHECK(!result.path.empty());
    CHECK(result.path.back().x < 8.0);
    CHECK(result.expanded_nodes > 0);
}

void testExpansionCapAllowsExactlyOneExpansion()
{
    PlannerConfig config;
    config.max_expansions = 1;
    config.steering_fractions = {0};
    const HybridAStarPlanner planner(config, vehicle);
    const auto map = clearMap();
    const auto result = planner.plan(map, {2, 2, 0}, {8, 2, 0});
    CHECK(result.status == PlanStatus::MAX_EXPANSIONS_REACHED);
    checkFailure(result);
    CHECK(result.expanded_nodes == 1);

    const auto adjacent = planner.plan(map, {2, 2, 0}, {2.5, 2, 0});
    CHECK(adjacent.success());
    CHECK(adjacent.expanded_nodes == 1);
}

void testRootWithinToleranceNeedsNoExpansionBudget()
{
    PlannerConfig config;
    config.max_planning_time = std::chrono::nanoseconds{1};
    const auto result = HybridAStarPlanner(config, vehicle).plan(clearMap(), {2, 2, 0}, {2.1, 2, 0.1});
    CHECK(result.success());
    CHECK(result.path.size() == 1);
    CHECK(result.expanded_nodes == 0);
    CHECK_NEAR(result.goal_position_error, 0.1, 1e-12);
    CHECK_NEAR(result.goal_yaw_error, 0.1, 1e-12);
}

void testTimerExpiresBeforeFirstExpansion()
{
    PlannerConfig config;
    config.max_planning_time = std::chrono::nanoseconds{1};
    const auto result = HybridAStarPlanner(config, vehicle).plan(clearMap(), {2, 2, 0}, {8, 2, 0});
    CHECK(result.status == PlanStatus::TIMEOUT);
    checkFailure(result);
    CHECK(result.expanded_nodes == 0);
    CHECK(result.planning_time_ms >= 1e-6);
}

template <PlanningStage stop, int limit>
void testDeadlineCheckpoint()
{
    using Stage = PlanningStage;
    const auto map = clearMap();
    PlannerConfig config;
    config.heuristic_type = HeuristicType::ObstacleAware;
    config.max_body_point_motion = 0.0001;
    config.max_planning_time = std::chrono::milliseconds(1);
    config.steering_fractions = {0};
    const Pose2D start{2, 2, 0}, goal{2.5, 2, 0};
    int visits = 0;
    const auto clock = [&](Stage stage) {
        if (stage == stop) ++visits;
        const auto ticks = visits >= limit ? config.max_planning_time : std::chrono::nanoseconds{0};
        return std::chrono::steady_clock::time_point{ticks};
    };
    const auto result = planWithClock(config, vehicle, map, start, goal, clock);
    CHECK(result.status == PlanStatus::TIMEOUT);
    checkFailure(result);
    CHECK(visits == limit);
    CHECK(result.expanded_nodes == (stop == Stage::Field ? 0u : 1u));
}

void testRootGoalBypassesFieldWork()
{
    using Stage = PlanningStage;
    PlannerConfig config;
    config.heuristic_type = HeuristicType::ObstacleAware;
    const auto map = clearMap();
    const Pose2D start{2, 2, 0};
    int work_visits = 0;
    const auto immediate = planWithClock(config, vehicle, map, start, start, [&](Stage stage) {
        if (stage != Stage::Start && stage != Stage::Finish) ++work_visits;
        return std::chrono::steady_clock::time_point{};
    });
    CHECK(immediate.success());
    CHECK(immediate.expanded_nodes == 0);
    CHECK(work_visits == 0);
}

void testTimeLimitBeforeFinalSuccess()
{
    PlannerConfig config;
    config.max_planning_time = std::chrono::milliseconds(1);
    config.steering_fractions = {0};
    const auto map = clearMap();
    const Pose2D start{2, 2, 0}, goal{2.5, 2, 0};
    const auto result = planWithClock(config, vehicle, map, start, goal, [&](PlanningStage stage) {
        const auto ticks = stage == PlanningStage::Finish ? config.max_planning_time
                                                          : std::chrono::nanoseconds{0};
        return std::chrono::steady_clock::time_point{ticks};
    });
    CHECK(result.status == PlanStatus::TIMEOUT);
    CHECK(result.expanded_nodes == 1);
    checkFailure(result);
}

void testMixedGearPathStatisticsUseArcLengths()
{
    PlannerConfig config;
    config.steering_fractions = {0, 1};
    config.position_tolerance = 1e-7;
    config.yaw_tolerance = 1e-7;
    config.cost_weights = {0, 0, 0, 0};
    // Forward half a meter on a left arc, then reverse half a meter straight.
    const double radius = vehicle.wheelbase / std::tan(vehicle.max_steering_angle);
    const double turn = 0.5 / radius;
    const Pose2D goal{5 + radius * std::sin(turn) - 0.5 * std::cos(turn),
                      5 + radius * (1 - std::cos(turn)) - 0.5 * std::sin(turn), turn};
    const auto result = HybridAStarPlanner(config, vehicle).plan(clearMap(), {5, 5, 0}, goal);
    CHECK(result.success());
    CHECK_NEAR(result.path_length, 1.0, 1e-9);
    CHECK_NEAR(result.reverse_distance, 0.5, 1e-9);
    CHECK(result.gear_switch_count == 1);
    CHECK(result.planning_time_ms >= 0.0);
}

void testUnrepresentablePathLengthCannotSucceed()
{
    const GridMap map(7, 4, 5e307, -1.5e308, -1e308, std::vector<CellState>(28, CellState::Free));
    PlannerConfig config;
    config.steering_fractions = {0};
    config.primitive_length = 6e307;
    config.max_body_point_motion = 5e307;
    config.position_tolerance = 1e294;
    const VehicleModel body{1, 0.2, 0, 0.1, 0.5};
    const HybridAStarPlanner planner(config, body);
    const Pose2D start{-9e307, 0, 0};
    const auto finite = planner.plan(map, start, {3e307, 0, 0});
    CHECK(finite.success());
    CHECK(finite.path_length == 1.2e308);
    CHECK(finite.path.back().accumulated_length == finite.path_length);
    for (std::size_t i = 1; i < finite.path.size(); ++i) {
        CHECK(std::isfinite(finite.path[i].accumulated_length));
        CHECK(finite.path[i].accumulated_length > finite.path[i - 1].accumulated_length);
    }

    checkSampledSegments(finite.path, body);

    const auto overflow = planner.plan(map, start, {9e307, 0, 0});
    CHECK(overflow.status == PlanStatus::INTERNAL_ERROR);
    checkFailure(overflow);
}

void testUnrepresentableSuccessorPreservesQueuedStraightGoal()
{
    constexpr double x = 0x1p50;
    const GridMap map(40, 40, 0.5, x - 10, 0, std::vector<CellState>(1600, CellState::Free));
    const Pose2D start{x, 4, kPi / 2}, goal{x, 4.5, kPi / 2};
    const VehicleModel body{1, 0.6, 0.2, 0.2, 0.5};
    PlannerConfig config;
    config.position_tolerance = 0.01;
    std::vector<PathPoint> straight;
    for (const std::vector<double>& steering : {std::vector<double>{0}, {0, -1, 1}}) {
        config.steering_fractions = steering;
        const auto result = HybridAStarPlanner(config, body).plan(map, start, goal);
        CHECK(result.success());
        CHECK(result.expanded_nodes == 1);
        CHECK(result.path.back().x == goal.x && result.path.back().y == goal.y);
        CHECK(result.path_length == 0.5);
        if (straight.empty()) straight = result.path;
        CHECK(result.path == straight);
    }
}

void testSuccessfulLargeOriginPathReplaysEverySegment()
{
    PlannerConfig config;
    config.steering_fractions = {0};
    config.max_body_point_motion = 0.5;
    config.position_tolerance = 0.01;
    const VehicleModel body{1, 0.6, 0.2, 0.2, 0.5};
    for (const double x : {0x1p50 + 10, 0x1p51 + 10}) {
        const GridMap map(40, 40, 0.5, x - 10, 0, std::vector<CellState>(1600, CellState::Free));
        const auto result = HybridAStarPlanner(config, body).plan(map, {x, 4, 0}, {x + 0.5, 4, 0});
        if (result.success()) {
            checkSampledSegments(result.path, body);
            CHECK(result.path.back().x == x + 0.5);
            CHECK(result.path_length == 0.5);
        } else {
            CHECK(x == 0x1p51 + 10);
            CHECK(result.status == PlanStatus::NO_PATH_FOUND);
            checkFailure(result);
        }
    }
}

void testOnlyCurvedActionExceedsSampleCapacity()
{
    PlannerConfig config;
    config.steering_fractions = {-1, 0};
    const VehicleModel short_axle{1e-30, 0.6, 1, 0.2, 0.5};
    const auto result = HybridAStarPlanner(config, short_axle).plan(clearMap(), {2, 2, 0}, {2.5, 2, 0});
    CHECK(result.success());
    CHECK(result.path_length == 0.5);
}

void testInternalSamplingFailureDoesNotEscapePlan()
{
    PlannerConfig config;
    // Valid positive limit requiring more samples than a vector can hold.
    config.max_body_point_motion = std::numeric_limits<double>::min();
    const auto result = HybridAStarPlanner(config, vehicle).plan(clearMap(), {2, 2, 0}, {8, 2, 0});
    CHECK(result.status == PlanStatus::INTERNAL_ERROR);
    checkFailure(result);
    CHECK(result.expanded_nodes == 1);

    // Direction-independent capacity failure must still surface even when all steering
    // actions would overflow heading change on an extremely short wheelbase.
    const GridMap local_map(40, 40, 0.5, 0, 0, std::vector<CellState>(1600, CellState::Free));
    const VehicleModel tiny_wheelbase{1e-310, 0.6, 0.2, 0.2, 0.5};
    config.steering_fractions = {1};
    config.primitive_length = 0.5;
    config.position_tolerance = 0.01;
    const auto masked = HybridAStarPlanner(config, tiny_wheelbase).plan(local_map, {4, 4, 0}, {4.5, 4, 0});
    CHECK(masked.status == PlanStatus::INTERNAL_ERROR);
    checkFailure(masked);
    CHECK(masked.expanded_nodes == 1);
}

void testObstacleGuidanceReducesExpansionsOnWallMap()
{
    std::vector<CellState> cells(600, CellState::Free);
    for (std::size_t y = 0; y < 8; ++y) {
        cells[y * 30 + 14] = CellState::Occupied;
    }
    const GridMap map(30, 20, 0.5, 0, 0, cells);
    constexpr Pose2D start{3.25, 3.25, 0};
    constexpr Pose2D goal{10.25, 3.25, 0};
    PlannerConfig config;
    config.max_planning_time = std::chrono::minutes{1};
    config.steering_fractions = {-1, 0, 1};
    config.primitive_length = 1.0;
    const auto euclidean = HybridAStarPlanner(config, vehicle).plan(map, start, goal);
    CHECK(euclidean.status == PlanStatus::SUCCESS);
    config.heuristic_type = HeuristicType::ObstacleAware;
    const auto guided = HybridAStarPlanner(config, vehicle).plan(map, start, goal);
    CHECK(guided.status == PlanStatus::SUCCESS);
    CHECK(guided.expanded_nodes < euclidean.expanded_nodes);
}

void testRejectsUnsupportedHeuristic()
{
    PlannerConfig config;
    config.heuristic_type = static_cast<HeuristicType>(-1);
    const HybridAStarPlanner planner(config, vehicle);
    const auto map = clearMap();
    const auto result = planner.plan(map, {2, 2, 0}, {8, 2, 0});
    CHECK(result.status == PlanStatus::INVALID_INPUT);
    CHECK(!result.message.empty());
    CHECK(result.message == planner.plan(map, {2, 2, 0}, {8, 2, 0}).message);
}

void testDiagonalWallBetweenPrimitiveSamples()
{
    const VehicleModel tiny{0.02, 0.02, 0, 0, 0.3};
    PlannerConfig config;
    config.steering_fractions = {0};
    config.primitive_length = std::hypot(1.95, 1.95);
    config.max_body_point_motion = 1;
    config.position_tolerance = 1e-6;
    const HybridAStarPlanner planner(config, tiny);
    const Pose2D start{4.35, 5.65, -kPi / 4}, goal{6.30, 3.70, -kPi / 4};
    std::vector<CellState> cells(100, CellState::Free);
    for (int i = 0; i < 10; ++i) {
        cells[10 * i + i] = CellState::Occupied;
    }
    const GridMap wall(10, 10, 1, 0, 0, cells);
    const auto blocked = planner.plan(wall, start, goal);
    CHECK(blocked.status == PlanStatus::NO_PATH_FOUND);
    CHECK(blocked.path.empty());

    // The only wall cells touched by this motion meet at (5, 5).
    cells[44] = cells[55] = CellState::Free;
    const GridMap opening(10, 10, 1, 0, 0, cells);
    const auto result = planner.plan(opening, start, goal);
    CHECK(result.success());
    scenario_test::sweep::checkPath(result, opening, tiny, config);
}

void testTranslatedTwentyKilometerStraightMove()
{
    const VehicleModel body{1, 0.6, 0.2, 0.2, 0.5};
    PlannerConfig config;
    config.steering_fractions = {0};
    config.position_tolerance = 0.01;
    config.max_expansions = 10;

    const GridMap map_20km(40, 40, 0.5, 20000.0, 0.0, std::vector<CellState>(1600, CellState::Free));
    const Pose2D start_20km{20004.0, 4.0, 0.4};
    const Pose2D goal_20km = propagate(start_20km, Direction::Forward, 0.0, 0.5, body);
    for (const double cap : {0.1, 0.06}) {
        config.max_body_point_motion = cap;
        const auto result = HybridAStarPlanner(config, body).plan(map_20km, start_20km, goal_20km);
        CHECK(result.success());
        CHECK(result.expanded_nodes == 1);
        CHECK(result.path.size() == 11);
        checkSampledSegments(result.path, body);
        scenario_test::sweep::checkPath(result, map_20km, body, config);
    }

    const GridMap local_map(40, 40, 0.5, 0.0, 0.0, std::vector<CellState>(1600, CellState::Free));
    const Pose2D start_local{4.0, 4.0, 0.4};
    const Pose2D goal_local = propagate(start_local, Direction::Forward, 0.0, 0.5, body);
    config.max_body_point_motion = 0.1;
    const auto control = HybridAStarPlanner(config, body).plan(local_map, start_local, goal_local);
    CHECK(control.success());
    CHECK(control.expanded_nodes == 1);
    checkSampledSegments(control.path, body);
}

}  // namespace

int main()
{
    int status = EXIT_SUCCESS;
    for (const auto test : {testOpenListOrdersByFThenHThenInsertion,
                           testRelaxationReopensCheaperArrivalAndDiscardsStaleEntry,
                           testExtremePriorityAndDuplicateRelaxation, testNonfiniteCandidatesNeverEnterQueue,
                           testSaturatedPriorityKeepsDuplicateRelaxationStrict,
                           testExtremeReverseCostStillFindsFiniteLengthPath,
                           testRepeatableOpenMapPath, testImmediateGoalReturnsCanonicalStartYaw,
                           testReversePathChangesOutgoingSteeringAtBoundary,
                           testEqualCostChoicesFollowConfiguredSteeringOrder, testEqualCostDirectionsPreferForward,
                           testRootActionHasNoGearOrSteeringChangeCost,
                           testRejectsPrimitiveThatCrossesOccupiedCell, testThinWallAndCoarseSamplingBound,
                           testDiagonalWallBetweenPrimitiveSamples,
                           testTranslatedTwentyKilometerStraightMove,
                           testRejectsUnsupportedHeuristic,
                           testObstacleGuidanceReducesExpansionsOnWallMap,
                           testInvalidPosesPrecedeCollisionAndTimeout, testInvalidVehicleFailsBeforeEndpointChecks,
                           testInflatedFootprintOverflowIsInvalidInput, testInvalidConfigFailsBeforeImmediateSuccess,
                           testEndpointCollisionPrecedesImmediateSuccessAndTimeout,
                           testOccupiedStartWithRoundedFrontOverhang,
                           testSealedGoalExhaustsSearch, testObstacleAwareRejectsSealedGoalBeforeExpansion,
                           testRoundedGoalDistanceAllowsStraightArrivalAcrossWall,
                           testObstacleAwareAllowsReachableGoalToleranceAcrossWall,
                           testExpansionCapAllowsExactlyOneExpansion,
                           testRootWithinToleranceNeedsNoExpansionBudget, testTimerExpiresBeforeFirstExpansion,
                           testDeadlineCheckpoint<PlanningStage::Field, 3>, testDeadlineCheckpoint<PlanningStage::Sampling, 3>,
                           testDeadlineCheckpoint<PlanningStage::Goal, 1>, testDeadlineCheckpoint<PlanningStage::Goal, 2>,
                           testRootGoalBypassesFieldWork, testTimeLimitBeforeFinalSuccess,
                           testMixedGearPathStatisticsUseArcLengths, testUnrepresentablePathLengthCannotSucceed,
                           testUnrepresentableSuccessorPreservesQueuedStraightGoal,
                           testSuccessfulLargeOriginPathReplaysEverySegment, testOnlyCurvedActionExceedsSampleCapacity, testInternalSamplingFailureDoesNotEscapePlan}) {
        if (test_support::run(test) != EXIT_SUCCESS) {
            status = EXIT_FAILURE;
        }
    }
    return status;
}
