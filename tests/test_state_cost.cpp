#include "hybrid_astar/cost_function.hpp"
#include "hybrid_astar/math_utils.hpp"
#include "hybrid_astar/state_discretizer.hpp"
#include "test_support.hpp"

#include <cmath>
#include <cstddef>
#include <cstdlib>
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

template <typename Exception = std::invalid_argument, typename Function>
bool throwsAs(Function function)
{
    try {
        function();
    } catch (const Exception&) {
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

void testYawBinsNearTheMidpoint()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer even_bins(map, 50);
    CHECK(even_bins.makeKey({0.1, 0.1, 0.0}, forward, 0) == StateKey{0, 0, 25, forward, 0});
    CHECK(even_bins.makeKey({0.1, 0.1, -1e-16}, forward, 0) == StateKey{0, 0, 24, forward, 0});
    CHECK(even_bins.makeKey({0.1, 0.1, 1e-16}, forward, 0) == StateKey{0, 0, 25, forward, 0});

    const StateDiscretizer odd_bins(map, 3);
    CHECK(odd_bins.makeKey({0.1, 0.1, -1e-16}, forward, 0) == StateKey{0, 0, 1, forward, 0});
    CHECK(odd_bins.makeKey({0.1, 0.1, 1e-16}, forward, 0) == StateKey{0, 0, 1, forward, 0});
    CHECK(odd_bins.makeKey({0.1, 0.1, -kPi / 2}, forward, 0) == StateKey{0, 0, 0, forward, 0});
    CHECK(odd_bins.makeKey({0.1, 0.1, kPi / 2}, forward, 0) == StateKey{0, 0, 2, forward, 0});
}

void testInteriorYawBoundaryWithEvenBins()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer discretizer(map, 50);
    // The boundary is exactly one fifth of a turn above -pi.
    constexpr double yaw = -3.0 * (kPi / 5.0);
    CHECK(discretizer.makeKey({0.1, 0.1, yaw}, forward, 0) == StateKey{0, 0, 10, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(yaw, -kPi)}, forward, 0) ==
          StateKey{0, 0, 9, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(yaw, kPi)}, forward, 0) ==
          StateKey{0, 0, 10, forward, 0});
}

void testInteriorYawBoundaryWithOddBins()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer discretizer(map, 25);
    constexpr double yaw = -3.0 * (kPi / 5.0);
    CHECK(discretizer.makeKey({0.1, 0.1, yaw}, forward, 0) == StateKey{0, 0, 5, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(yaw, -kPi)}, forward, 0) ==
          StateKey{0, 0, 4, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(yaw, kPi)}, forward, 0) ==
          StateKey{0, 0, 5, forward, 0});
}

void testInteriorYawBoundaryWithLargeBinCount()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer discretizer(map, 1506083912);
    // Minus pi/2 is exactly one quarter of a turn above -pi.
    constexpr double yaw = -kPi / 2;
    CHECK(discretizer.makeKey({0.1, 0.1, yaw}, forward, 0) ==
          StateKey{0, 0, 376520978, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(yaw, -kPi)}, forward, 0) ==
          StateKey{0, 0, 376520977, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(yaw, kPi)}, forward, 0) ==
          StateKey{0, 0, 376520978, forward, 0});
}

void testYawJustBelowLargeBinBoundary()
{
    const GridMap map(1, 1, 1.0, 0.0, 0.0, {CellState::Free});
    const StateDiscretizer discretizer(map, 2109729265);
    // The exact scaled heading is just below edge 788890897.
    constexpr double yaw = -0x1.9590f8af7c6e5p-1;
    CHECK(discretizer.makeKey({0.1, 0.1, yaw}, forward, 0) ==
          StateKey{0, 0, 788890896, forward, 0});
    CHECK(discretizer.makeKey({0.1, 0.1, std::nextafter(yaw, kPi)}, forward, 0) ==
          StateKey{0, 0, 788890897, forward, 0});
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
    CHECK(throwsAs([&] { StateDiscretizer(map, 0); }));
    CHECK(throwsAs([&] { StateDiscretizer(map, max_bins + 1); }));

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
            CHECK(throwsAs([&] {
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
        CHECK(throwsAs([&] {
            transitionCost(1, forward, 0, std::nullopt, std::nullopt, invalid_vehicle, weights);
        }));
    }
}

void testCurrentDirectionMustBeAMotionDirection()
{
    const auto weights = PlannerConfig{}.cost_weights;
    for (auto invalid : {Direction::None, static_cast<Direction>(2)}) {
        CHECK(throwsAs([&] {
            transitionCost(1, invalid, 0, std::nullopt, std::nullopt, vehicle, weights);
        }));
    }
}

void testInvalidPreviousDirectionIsRejected()
{
    const auto weights = PlannerConfig{}.cost_weights;
    CHECK(throwsAs([&] {
        transitionCost(1, forward, 0, static_cast<Direction>(2), std::nullopt, vehicle, weights);
    }));
}

void testInvalidMotionLengthIsRejected()
{
    const auto weights = PlannerConfig{}.cost_weights;
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(), 0.0, -1.0}) {
        CHECK(throwsAs([&] {
            transitionCost(invalid, forward, 0, std::nullopt, std::nullopt, vehicle, weights);
        }));
    }
}

void testInvalidCurrentSteeringIsRejected()
{
    const auto weights = PlannerConfig{}.cost_weights;
    for (double invalid : {std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::quiet_NaN(), 2.0 * max_steer}) {
        CHECK(throwsAs([&] {
            transitionCost(1, forward, invalid, std::nullopt, std::nullopt, vehicle, weights);
        }));
    }
}

void testInvalidPreviousSteeringIsRejected()
{
    const auto weights = PlannerConfig{}.cost_weights;
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(), -2.0 * max_steer}) {
        CHECK(throwsAs([&] {
            transitionCost(1, forward, 0, std::nullopt, invalid, vehicle, weights);
        }));
    }
}

void testUnrepresentableCostIsRejected()
{
    const CostWeights weights{std::numeric_limits<double>::max(), 0.0, 0.0, 0.0};
    CHECK(throwsAs<std::overflow_error>([&] {
        transitionCost(2, reverse, 0, std::nullopt, std::nullopt, vehicle, weights);
    }));
}

void testShortMoveCanScaleDownLargeRates()
{
    constexpr double largest = std::numeric_limits<double>::max();
    const CostWeights weights{largest, largest, 0.0, 0.0};
    // Over a quarter meter, each penalty contributes one quarter of the maximum.
    CHECK(transitionCost(0.25, reverse, max_steer, std::nullopt, std::nullopt, vehicle, weights) ==
          largest / 2.0);
}

}  // namespace

int main()
{
    int status = EXIT_SUCCESS;
    for (const auto test : {testYawBinsWrapAtPi, testPositionBinsFollowMapCells,
                           testYawBinsNearTheMidpoint, testInteriorYawBoundaryWithEvenBins,
                           testInteriorYawBoundaryWithOddBins,
                           testInteriorYawBoundaryWithLargeBinCount,
                           testYawJustBelowLargeBinBoundary,
                           testActionHistoryDistinguishesKeys,
                           testYawBinCountMustFitStateKey, testInitialStraightCost,
                           testFullSteeringAndGearChangeCost,
                           testSquaredSteeringAndIndependentHistoryTerms,
                           testInvalidCostWeightsAreRejected, testInvalidSteeringLimitIsRejected,
                           testCurrentDirectionMustBeAMotionDirection,
                           testInvalidPreviousDirectionIsRejected,
                           testInvalidMotionLengthIsRejected, testInvalidCurrentSteeringIsRejected,
                           testInvalidPreviousSteeringIsRejected, testUnrepresentableCostIsRejected,
                           testShortMoveCanScaleDownLargeRates}) {
        if (test_support::run(test) != EXIT_SUCCESS) {
            status = EXIT_FAILURE;
        }
    }
    return status;
}
