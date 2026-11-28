#include "scenario_test_utils.hpp"

#include <cstdlib>
#include <iostream>

namespace {

using namespace scenario_test;

PlanResult runScenario(const char* name, const GridMap& map, const Pose2D& start,
                       const Pose2D& goal, PlanStatus expected)
{
    const auto config = scenarioConfig();
    const HybridAStarPlanner planner(config, vehicle);
    const auto result = planner.plan(map, start, goal);
    std::cout << name << ": " << result.message << ", expanded=" << result.expanded_nodes
              << ", points=" << result.path.size() << ", length=" << result.path_length
              << ", reverse=" << result.reverse_distance << ", switches=" << result.gear_switch_count
              << ", position_error=" << result.goal_position_error << ", yaw_error="
              << result.goal_yaw_error << ", ms=" << result.planning_time_ms << '\n';
    CHECK(result.status == expected);
    if (expected == PlanStatus::SUCCESS) {
        checkValidPath(result, map, start, goal, config);
    } else {
        CHECK(result.path.empty());
    }
    const auto repeat = planner.plan(map, start, goal);
    CHECK(repeat.status == result.status);
    CHECK(repeat.path == result.path);
    CHECK(repeat.expanded_nodes == result.expanded_nodes);
    CHECK(repeat.path_length == result.path_length);
    CHECK(repeat.reverse_distance == result.reverse_distance);
    CHECK(repeat.gear_switch_count == result.gear_switch_count);
    CHECK(repeat.goal_position_error == result.goal_position_error);
    CHECK(repeat.goal_yaw_error == result.goal_yaw_error);
    return result;
}

void testOpenSpace()
{
    runScenario("A open space", openMap(30, 20), {2.0, 2.0, 0}, {10.0, 2.0, 0}, PlanStatus::SUCCESS);
}

void testValidatorDetectsCollisionBetweenClearSamples()
{
    constexpr Pose2D start{3, 3, 0};
    constexpr Pose2D goal{7, 3, 0};
    PlanResult result;
    result.status = PlanStatus::SUCCESS;
    result.path_length = 4.0;
    result.path = {{3, 3, 0, Direction::Forward, 0, 0}, {7, 3, 0, Direction::None, 0, 4}};
    PlannerConfig config;
    config.max_body_point_motion = 5.0;
    checkValidPath(result, openMap(20, 12), start, goal, config);
    // Cell (10,6) covers the midpoint at (5,3). Both endpoint footprints are clear.
    const auto map = borderedMap(20, 12, [](int x, int y) { return x == 10 && y == 6; });
    const CollisionChecker checker(map, vehicle, config.unknown_is_obstacle, config.safety_margin);
    const auto primitive = samplePrimitive(start, Direction::Forward, 0, 4, vehicle,
                                           config.max_body_point_motion, config.safety_margin);
    CHECK(primitive.samples.size() == 2);
    CHECK(!checker.isPrimitiveCollision(primitive));
    bool rejected = false;
    try {
        checkValidPath(result, map, start, goal, config);
    } catch (const std::runtime_error&) {
        rejected = true;
    }
    CHECK(rejected);
}

void testOffsetWallGap()
{
    const auto result = runScenario("B offset gap", wallMap(24, 16, 20),
                                    {2.0, 3.0, 0}, {12.0, 3.0, 0}, PlanStatus::SUCCESS);
    // Column 15 spans [7.5, 8.0], with the only opening between y=8.0 and y=10.5.
    CHECK(result.path.front().x < 7.5);
    CHECK(result.path.back().x > 8.0);
    for (std::size_t i = 1; i < result.path.size(); ++i) {
        const auto& a = result.path[i - 1];
        const double length = result.path[i].accumulated_length - a.accumulated_length;
        // A point on the continuous arc can move at most its arc length on either axis.
        if (a.x + length >= 7.5 && a.x - length <= 8.0) {
            CHECK(a.y - length > 8.0);
            CHECK(a.y + length < 10.5);
        }
    }
}

void testReverseCorridor()
{
    const auto result = runScenario("C reverse corridor", openMap(24, 5),
                                    {8.0, 1.25, 0}, {3.0, 1.25, 0}, PlanStatus::SUCCESS);
    CHECK(result.reverse_distance > 0.0);
}

void testPassageWidths()
{
    constexpr Pose2D start{3.0, 5.25, 0};
    constexpr Pose2D goal{12.0, 5.25, 0};
    runScenario("D wide passage", wallMap(20, 9, 11), start, goal, PlanStatus::SUCCESS);
    runScenario("D narrow passage", wallMap(20, 10, 10), start, goal, PlanStatus::NO_PATH_FOUND);
}

void testSealedGoal()
{
    runScenario("E sealed goal", sealedMap(), {2.0, 2.0, 0}, {10.75, 10.75, 0},
                PlanStatus::NO_PATH_FOUND);
}

}  // namespace

int main()
{
    int status = EXIT_SUCCESS;
    for (const auto test : {testValidatorDetectsCollisionBetweenClearSamples,
                            testOpenSpace, testOffsetWallGap, testReverseCorridor,
                            testPassageWidths, testSealedGoal}) {
        if (test_support::run(test) != EXIT_SUCCESS) {
            status = EXIT_FAILURE;
        }
    }
    return status;
}
