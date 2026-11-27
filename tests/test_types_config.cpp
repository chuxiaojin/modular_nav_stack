#include "hybrid_astar/math_utils.hpp"
#include "hybrid_astar/planner_config.hpp"
#include "hybrid_astar/types.hpp"
#include "test_support.hpp"

#include <chrono>
#include <limits>
#include <vector>

namespace {

using namespace hybrid_astar;

void testAngleWrapping()
{
    CHECK_NEAR(normalizeAngle(kPi), -kPi, 1e-12);
    CHECK_NEAR(normalizeAngle(-kPi - 0.2), kPi - 0.2, 1e-12);
    CHECK_NEAR(normalizeAngle(2.0 * kPi + 0.1), 0.1, 1e-12);
    CHECK_NEAR(shortestAngleDifference(-kPi + 0.1, kPi - 0.1), 0.2, 1e-12);
    CHECK_NEAR(shortestAngleDifference(kPi - 0.1, -kPi + 0.1), -0.2, 1e-12);
}

void testFiniteNumberCheck()
{
    CHECK(isFinite(std::numeric_limits<double>::max()));
    CHECK(!isFinite(std::numeric_limits<double>::infinity()));
    CHECK(!isFinite(std::numeric_limits<double>::quiet_NaN()));
}

void testEnumValues()
{
    CHECK(static_cast<int>(Direction::Reverse) == -1);
    CHECK(static_cast<int>(Direction::None) == 0);
    CHECK(static_cast<int>(Direction::Forward) == 1);
    CHECK(static_cast<int>(CellState::Free) == 0);
    CHECK(static_cast<int>(CellState::Occupied) == 1);
    CHECK(static_cast<int>(CellState::Unknown) == 2);
}

void testValueEquality()
{
    CHECK(Point2D{1.0, 2.0} == Point2D{1.0, 2.0});
    CHECK(!(Point2D{1.0, 2.0} == Point2D{1.0, 3.0}));
    CHECK(Pose2D{1.0, 2.0, 0.0} == Pose2D{1.0, 2.0, 0.0});
    CHECK(!(Pose2D{1.0, 2.0, 0.0} == Pose2D{1.0, 2.0, 1.0}));
    CHECK(GridIndex{1, 2} == GridIndex{1, 2});
    CHECK(!(GridIndex{1, 2} == GridIndex{2, 2}));
    CHECK(StateKey{1, 2, 3, Direction::Forward, 0} ==
          StateKey{1, 2, 3, Direction::Forward, 0});
    CHECK(!(StateKey{1, 2, 3, Direction::Forward, 0} ==
            StateKey{1, 2, 3, Direction::Reverse, 0}));
    CHECK(!(StateKey{1, 2, 3, Direction::Forward, 0} ==
            StateKey{1, 2, 3, Direction::Forward, 1}));
    CHECK(PathPoint{1.0, 2.0, 0.0, Direction::Forward, 0.1, 2.0} ==
          PathPoint{1.0, 2.0, 0.0, Direction::Forward, 0.1, 2.0});
    CHECK(!(PathPoint{1.0, 2.0, 0.0, Direction::Forward, 0.1, 2.0} ==
            PathPoint{1.0, 2.0, 0.0, Direction::Forward, 0.1, 3.0}));
}

void testPlanResultSuccess()
{
    PlanResult result;
    CHECK(!result.success());
    CHECK(result.path.empty());
    CHECK(result.expanded_nodes == 0);

    result.status = PlanStatus::SUCCESS;
    CHECK(result.success());
    result.status = PlanStatus::TIMEOUT;
    CHECK(!result.success());
}

void testExperimentalDefaults()
{
    const PlannerConfig config;
    CHECK(config.theta_bins == 72);
    CHECK(config.steering_fractions == std::vector<double>{-1.0, -0.5, 0.0, 0.5, 1.0});
    CHECK_NEAR(config.primitive_length, 0.5, 1e-12);
    CHECK_NEAR(config.max_body_point_motion, 0.1, 1e-12);
    CHECK_NEAR(config.safety_margin, 0.0, 1e-12);
    CHECK_NEAR(config.position_tolerance, 0.3, 1e-12);
    CHECK_NEAR(config.yaw_tolerance, 0.17453292519943295, 1e-12);
    CHECK_NEAR(config.cost_weights.reverse, 1.0, 1e-12);
    CHECK_NEAR(config.cost_weights.steering, 0.1, 1e-12);
    CHECK_NEAR(config.cost_weights.gear_switch, 5.0, 1e-12);
    CHECK_NEAR(config.cost_weights.steering_change, 0.2, 1e-12);
    CHECK(config.max_expansions == 200000);
    CHECK(config.max_planning_time == std::chrono::seconds{5});
    CHECK(config.unknown_is_obstacle);
    CHECK(config.heuristic_type == HeuristicType::Euclidean);
    CHECK(!validatePlannerConfig(config).has_value());
}

void testInvalidDiscretization()
{
    PlannerConfig config;
    config.theta_bins = 0;
    CHECK(validatePlannerConfig(config).has_value());

    config.theta_bins = static_cast<std::size_t>(std::numeric_limits<int>::max());
    CHECK(!validatePlannerConfig(config).has_value());
    ++config.theta_bins;
    CHECK(validatePlannerConfig(config).has_value());

    config = PlannerConfig{};
    config.steering_fractions.clear();
    CHECK(validatePlannerConfig(config).has_value());

    for (double invalid : {-1.01, 1.01, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
        config.steering_fractions = {0.0, invalid};
        CHECK(validatePlannerConfig(config).has_value());
    }
}

void testInvalidMotionParameters()
{
    for (auto field : {&PlannerConfig::primitive_length, &PlannerConfig::max_body_point_motion,
                       &PlannerConfig::position_tolerance, &PlannerConfig::yaw_tolerance}) {
        for (double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()}) {
            PlannerConfig config;
            config.*field = invalid;
            CHECK(validatePlannerConfig(config).has_value());
        }
    }

    PlannerConfig config;
    config.yaw_tolerance = kPi + 0.1;
    CHECK(validatePlannerConfig(config).has_value());

    for (double invalid : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity()}) {
        config = PlannerConfig{};
        config.safety_margin = invalid;
        CHECK(validatePlannerConfig(config).has_value());
    }
}

void testInvalidCostWeights()
{
    for (auto field : {&CostWeights::reverse, &CostWeights::steering, &CostWeights::gear_switch,
                       &CostWeights::steering_change}) {
        for (double invalid : {-1.0, std::numeric_limits<double>::quiet_NaN(),
                               std::numeric_limits<double>::infinity()}) {
            PlannerConfig config;
            config.cost_weights.*field = invalid;
            CHECK(validatePlannerConfig(config).has_value());
        }
    }
}

void testInvalidResourceLimits()
{
    PlannerConfig config;
    config.max_expansions = 0;
    CHECK(validatePlannerConfig(config).has_value());

    for (auto invalid : {std::chrono::nanoseconds{0}, std::chrono::nanoseconds{-1}}) {
        config = PlannerConfig{};
        config.max_planning_time = invalid;
        CHECK(validatePlannerConfig(config).has_value());
    }
}

void testValidBoundariesAndHeuristicTypes()
{
    PlannerConfig config;
    config.yaw_tolerance = kPi;
    config.cost_weights = {0.0, 0.0, 0.0, 0.0};
    config.max_expansions = 1;
    config.max_planning_time = std::chrono::nanoseconds{1};
    config.heuristic_type = HeuristicType::ObstacleAware;
    CHECK(!validatePlannerConfig(config).has_value());

    config.heuristic_type = static_cast<HeuristicType>(42);
    CHECK(validatePlannerConfig(config).has_value());
}

}  // namespace

int main()
{
    return test_support::run([] {
        testAngleWrapping();
        testFiniteNumberCheck();
        testEnumValues();
        testValueEquality();
        testPlanResultSuccess();
        testExperimentalDefaults();
        testInvalidDiscretization();
        testInvalidMotionParameters();
        testInvalidCostWeights();
        testInvalidResourceLimits();
        testValidBoundariesAndHeuristicTypes();
    });
}
