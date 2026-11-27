#include "hybrid_astar/cost_function.hpp"
#include "hybrid_astar/math_utils.hpp"
#include "hybrid_astar/state_discretizer.hpp"
#include "test_support.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <unordered_set>
#include <vector>

namespace {

using namespace hybrid_astar;

constexpr VehicleModel vehicle{2.0, 1.0, 0.5, 0.5, kPi / 4.0};
constexpr double max_steer = vehicle.max_steering_angle;
constexpr auto forward = Direction::Forward;
constexpr auto reverse = Direction::Reverse;

template <typename Function>
bool throwsInvalidArgument(Function function)
{
    try {
        function();
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

void testYawBinsWrapAtPi()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer discretizer(map, 8);
    CHECK(discretizer.makeKey({0.1, 0.1, -kPi}, Direction::None, -1) ==
          StateKey{0, 0, 0, Direction::None, -1});
    CHECK(discretizer.makeKey({0.1, 0.1, kPi}, Direction::None, -1) ==
          StateKey{0, 0, 0, Direction::None, -1});
    CHECK(discretizer.makeKey({0.1, 0.1, 2.0 * kPi}, forward, 0) ==
          StateKey{0, 0, 4, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(kPi, 0.0)}, forward, 0) ==
          StateKey{0, 0, 7, forward, 0});
    CHECK(!discretizer.makeKey({0.1, 0.1, std::numeric_limits<double>::infinity()}, forward, 0));
}

void testPositionBinsFollowMapCells()
{
    const GridMap map(4, 3, 0.5, -1.0, 2.0, std::vector<CellState>(12, CellState::Free));
    const StateDiscretizer discretizer(map, 8);
    CHECK(discretizer.makeKey({0.2, 2.6, 0.0}, forward, 0) == StateKey{2, 1, 4, forward, 0});
    CHECK(!discretizer.makeKey({-1.1, 2.6, 0.0}, forward, 0));
    CHECK(!discretizer.makeKey({1.0, 2.6, 0.0}, forward, 0));
    CHECK(!discretizer.makeKey({0.2, 3.5, 0.0}, forward, 0));
}

void testZeroYawIsTheMidpointBin()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer discretizer(map, 50);
    CHECK(discretizer.makeKey({0.1, 0.1, 0.0}, forward, 0) == StateKey{0, 0, 25, forward, 0});
}

void testActionHistoryDistinguishesKeys()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer discretizer(map, 8);
    constexpr Pose2D pose{0.1, 0.1, 0.0};
    const auto forward_key = discretizer.makeKey(pose, forward, 0);
    const auto reverse_key = discretizer.makeKey(pose, reverse, 0);
    const auto steered_key = discretizer.makeKey(pose, forward, 1);
    CHECK(forward_key && reverse_key && steered_key);
    CHECK(!(*forward_key == *reverse_key));
    CHECK(!(*forward_key == *steered_key));

    const std::unordered_set<StateKey, StateKeyHash> keys{*forward_key, *reverse_key, *steered_key};
    CHECK(keys.size() == 3);
    CHECK(keys.count(StateKey{0, 0, 4, forward, 1}) == 1);
}

void testYawBinCountMustFitStateKey()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    constexpr auto max_bins = static_cast<std::size_t>(std::numeric_limits<int>::max());
    CHECK(throwsInvalidArgument([&] { StateDiscretizer(map, 0); }));
    CHECK(throwsInvalidArgument([&] { StateDiscretizer(map, max_bins + 1); }));

    const StateDiscretizer discretizer(map, max_bins);
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(kPi, 0.0)}, forward, 0) ==
          StateKey{0, 0, std::numeric_limits<int>::max() - 1, forward, 0});
}

void testInitialStraightCost()
{
    const auto weights = PlannerConfig{}.cost_weights;
    CHECK_NEAR(transitionCost(1, forward, 0, std::nullopt, std::nullopt, vehicle, weights),
               1.0, 1e-12);
    CHECK_NEAR(transitionCost(1, reverse, 0, std::nullopt, std::nullopt, vehicle, weights),
               2.0, 1e-12);
}

void testFullSteeringAndGearChangeCost()
{
    const auto weights = PlannerConfig{}.cost_weights;
    // One meter costs 1.0, full steering adds 0.1, a gear change adds 5.0,
    // and steering across the entire range adds 0.2.
    CHECK_NEAR(transitionCost(1, forward, max_steer, reverse, -max_steer, vehicle, weights),
               6.3, 1e-12);
}

void testSquaredSteeringAndIndependentHistoryTerms()
{
    const auto weights = PlannerConfig{}.cost_weights;
    // Two meters at half steering cost 2.05. A half-range change adds 0.1.
    CHECK_NEAR(transitionCost(2, forward, 0.5 * max_steer, std::nullopt, -0.5 * max_steer,
                              vehicle, weights), 2.15, 1e-12);
    CHECK_NEAR(transitionCost(2, forward, -0.5 * max_steer, reverse, std::nullopt,
                              vehicle, weights), 7.05, 1e-12);
    CHECK_NEAR(transitionCost(2, forward, -0.5 * max_steer, forward, -0.5 * max_steer,
                              vehicle, weights), 2.05, 1e-12);
    CHECK_NEAR(transitionCost(1, forward, 0, Direction::None, std::nullopt, vehicle, weights),
               6.0, 1e-12);
}

void testInvalidCostWeightsAreRejected()
{
    for (auto field : {&CostWeights::reverse, &CostWeights::steering, &CostWeights::gear_switch,
                       &CostWeights::steering_change}) {
        for (double invalid : {-1.0, std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
            auto weights = PlannerConfig{}.cost_weights;
            weights.*field = invalid;
            CHECK(throwsInvalidArgument([&] {
                transitionCost(1, forward, 0, std::nullopt, std::nullopt, vehicle, weights);
            }));
        }
    }
}

void testInvalidSteeringLimitIsRejected()
{
    const auto weights = PlannerConfig{}.cost_weights;
    for (double invalid : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN()}) {
        auto invalid_vehicle = vehicle;
        invalid_vehicle.max_steering_angle = invalid;
        CHECK(throwsInvalidArgument([&] {
            transitionCost(1, forward, 0, std::nullopt, std::nullopt, invalid_vehicle, weights);
        }));
    }
}

void testCurrentDirectionMustBeAMotionDirection()
{
    const auto weights = PlannerConfig{}.cost_weights;
    for (auto invalid : {Direction::None, static_cast<Direction>(2)}) {
        CHECK(throwsInvalidArgument([&] {
            transitionCost(1, invalid, 0, std::nullopt, std::nullopt, vehicle, weights);
        }));
    }
}

}  // namespace

int main()
{
    return test_support::run([] {
        testYawBinsWrapAtPi();
        testPositionBinsFollowMapCells();
        testZeroYawIsTheMidpointBin();
        testActionHistoryDistinguishesKeys();
        testYawBinCountMustFitStateKey();
        testInitialStraightCost();
        testFullSteeringAndGearChangeCost();
        testSquaredSteeringAndIndependentHistoryTerms();
        testInvalidCostWeightsAreRejected();
        testInvalidSteeringLimitIsRejected();
        testCurrentDirectionMustBeAMotionDirection();
    });
}
