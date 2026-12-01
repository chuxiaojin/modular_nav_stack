#include "hybrid_astar/heuristic.hpp"
#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/planner_config.hpp"
#include "test_support.hpp"

#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

using namespace hybrid_astar;

static_assert(std::is_abstract_v<Heuristic>);
static_assert(std::has_virtual_destructor_v<Heuristic>);
static_assert(noexcept(std::declval<const Heuristic&>().estimate(std::declval<const Pose2D&>())));
static_assert(!std::is_move_constructible_v<ObstacleAwareHeuristic>,
              "moving a concrete heuristic would detach its field from its map");
static_assert(std::is_copy_constructible_v<ObstacleAwareHeuristic>);

void testEstimatesPlanarDistanceThroughInterface()
{
    const EuclideanHeuristic euclidean({3.0, 4.0, 1.0});
    const Heuristic& heuristic = euclidean;
    CHECK_NEAR(heuristic.estimate({0.0, 0.0, -2.0}), 5.0, 1e-12);
}

void testEstimateIsZeroAtGoal()
{
    constexpr Pose2D goal{3.0, 4.0, 1.0};
    CHECK(EuclideanHeuristic(goal).estimate(goal) == 0.0);
}

void testEstimateIgnoresYaw()
{
    const EuclideanHeuristic heuristic({3.0, 4.0, 1.0});
    CHECK_NEAR(heuristic.estimate({0.0, 0.0, 3.0}), 5.0, 1e-12);
    CHECK_NEAR(EuclideanHeuristic({3.0, 4.0, -3.0}).estimate({0.0, 0.0, 3.0}), 5.0, 1e-12);
}

void testEstimatePreservesRepresentableLargeDistance()
{
    constexpr double largest = std::numeric_limits<double>::max();
    const EuclideanHeuristic heuristic({largest / 4.0, 0.0, 0.0});
    CHECK(heuristic.estimate({-largest / 4.0, 0.0, 0.0}) == largest / 2.0);
}

void testEstimateSaturatesUnrepresentableDistance()
{
    constexpr double largest = std::numeric_limits<double>::max();
    const EuclideanHeuristic heuristic({largest, largest, 0.0});
    CHECK(heuristic.estimate({-largest, largest, 0.0}) == largest);
    CHECK(heuristic.estimate({0.0, 0.0, 0.0}) == largest);
}

void testRejectsNonfiniteGoalComponents()
{
    for (auto component : {&Pose2D::x, &Pose2D::y, &Pose2D::yaw}) {
        for (double invalid : {std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
            Pose2D goal{0.0, 0.0, 0.0};
            goal.*component = invalid;
            bool threw = false;
            try {
                EuclideanHeuristic heuristic(goal);
            } catch (const std::invalid_argument&) {
                threw = true;
            }
            CHECK(threw);
        }
    }
}

void testFieldFollowsGapWithoutCuttingCorners()
{
    // The only gap is in the top row. The detour uses four axial and two diagonal steps.
    std::vector<CellState> cells(15, CellState::Free);
    cells[2] = cells[7] = CellState::Occupied;
    const GridMap map(5, 3, 0.5, -2, 3, cells);
    constexpr Pose2D goal{0.25, 3.25, 0};
    constexpr Pose2D start{-1.75, 3.25, 0};
    const auto field = makeHeuristic(HeuristicType::ObstacleAware, map, goal, true);
    const auto euclidean = makeHeuristic(HeuristicType::Euclidean, map, goal, true);
    CHECK_NEAR(field->estimate(goal), 0.0, 1e-12);
    CHECK_NEAR(field->estimate(start), 3.414213562373095, 1e-12);
    CHECK_NEAR(euclidean->estimate(start), 2.0, 1e-12);
    CHECK(field->estimate(start) > euclidean->estimate(start));
    CHECK_NEAR(field->estimate({-1.9, 3.1, 2}), 3.414213562373095, 1e-12);
}

void testUnknownPolicyControlsShortcutAndCorners()
{
    std::vector<CellState> cells(6, CellState::Free);
    cells[1] = CellState::Unknown;
    const GridMap map(3, 2, 1, 0, 0, cells);
    constexpr Pose2D goal{2.5, 0.5, 0};
    constexpr Pose2D start{0.5, 0.5, 0};
    CHECK_NEAR(ObstacleAwareHeuristic(map, goal, true).estimate(start), 4.0, 1e-12);
    CHECK_NEAR(ObstacleAwareHeuristic(map, goal, false).estimate(start), 2.0, 1e-12);
}

void testFallbackForUnreachableBlockedAndOutsideQueries()
{
    const GridMap map(3, 1, 1, 0, 0, {CellState::Free, CellState::Occupied, CellState::Free});
    constexpr Pose2D goal{2.75, 0.5, 0};
    const ObstacleAwareHeuristic field(map, goal, false);
    CHECK_NEAR(field.estimate({0.25, 0.5, 0}), 2.5, 1e-12);
    CHECK_NEAR(field.estimate({1.5, 0.5, 0}), 1.25, 1e-12);
    CHECK_NEAR(field.estimate({3, 0.5, 0}), 0.25, 1e-12);
}

void testDisconnectionRequiresTheWholeGoalDiskToBeUnreachable()
{
    const GridMap map(3, 1, 1, -3, 4, {CellState::Free, CellState::Unknown, CellState::Free});
    constexpr Pose2D goal{-0.5, 4.5, 0};
    constexpr Pose2D start{-2.5, 4.5, 0};
    const ObstacleAwareHeuristic blocked(map, goal, true);
    // The leftmost cell ends at -2. Its closed rectangle touches the disk at radius 1.5.
    CHECK(blocked.isDefinitelyDisconnected(start, 1.25));
    CHECK(!blocked.isDefinitelyDisconnected(start, 1.5));
    CHECK(!blocked.isDefinitelyDisconnected(goal, 0.0));
    CHECK(!blocked.isDefinitelyDisconnected({-1.5, 4.5, 0}, 0.0));
    CHECK(!blocked.isDefinitelyDisconnected({0, 4.5, 0}, 0.0));
    CHECK(!ObstacleAwareHeuristic(map, goal, false).isDefinitelyDisconnected(start, 0.0));
    CHECK(!EuclideanHeuristic(goal).isDefinitelyDisconnected(start, 0.0));
}

void testReachableDetourSaturatesAtLargestDistance()
{
    constexpr double largest = std::numeric_limits<double>::max();
    constexpr double step = largest / 3.0;
    std::vector<CellState> cells(6, CellState::Free);
    cells[1] = CellState::Occupied;
    const GridMap map(3, 2, step, 0, 0, cells);
    // The detour is four steps, while the Euclidean fallback would be two.
    const ObstacleAwareHeuristic field(map, {2.5 * step, 0.5 * step, 0}, true);
    CHECK(field.estimate({0.5 * step, 0.5 * step, 0}) == largest);
}

void testGoalDiskTouchesRoundedCellEdge()
{
    std::vector<CellState> cells(6, CellState::Free);
    cells[3] = CellState::Occupied;
    const GridMap map(6, 1, 0.1, 0, 0, cells);
    const ObstacleAwareHeuristic field(map, {0.55, 0.05, 0}, true);
    // The right edge of column 2 is 3 * 0.1 rounded to map precision.
    CHECK(!field.isDefinitelyDisconnected({0.25, 0.05, 0}, 0.25));
}

void testUnusableGoalLeavesFieldUnreachable()
{
    const GridMap map(2, 1, 1, 0, 0, {CellState::Free, CellState::Unknown});
    constexpr Pose2D query{0.25, 0.5, 0};
    constexpr Pose2D blocked{1.75, 0.5, 0};
    CHECK_NEAR(ObstacleAwareHeuristic(map, blocked, true).estimate(query), 1.5, 1e-12);
    CHECK_NEAR(ObstacleAwareHeuristic(map, blocked, false).estimate(query), 1.0, 1e-12);
    CHECK_NEAR(ObstacleAwareHeuristic(map, {2, 0.5, 0}, false).estimate(query), 1.75, 1e-12);
}

void testFactoryRejectsUnknownModeAndNonfiniteObstacleGoal()
{
    const GridMap map(1, 1, 1, 0, 0, {CellState::Free});
    bool invalid_mode = false;
    try {
        makeHeuristic(static_cast<HeuristicType>(-1), map, {0.5, 0.5, 0}, false);
    } catch (const std::invalid_argument&) {
        invalid_mode = true;
    }
    CHECK(invalid_mode);

    bool invalid_goal = false;
    try {
        makeHeuristic(HeuristicType::ObstacleAware, map,
                      {0.5, 0.5, std::numeric_limits<double>::quiet_NaN()}, false);
    } catch (const std::invalid_argument&) {
        invalid_goal = true;
    }
    CHECK(invalid_goal);
}

}  // namespace

int main()
{
    int status = EXIT_SUCCESS;
    for (const auto test : {testEstimatesPlanarDistanceThroughInterface, testEstimateIsZeroAtGoal,
                           testEstimateIgnoresYaw, testEstimatePreservesRepresentableLargeDistance,
                           testEstimateSaturatesUnrepresentableDistance,
                           testRejectsNonfiniteGoalComponents, testFieldFollowsGapWithoutCuttingCorners,
                           testUnknownPolicyControlsShortcutAndCorners,
                           testFallbackForUnreachableBlockedAndOutsideQueries,
                           testDisconnectionRequiresTheWholeGoalDiskToBeUnreachable,
                           testGoalDiskTouchesRoundedCellEdge,
                           testReachableDetourSaturatesAtLargestDistance, testUnusableGoalLeavesFieldUnreachable,
                           testFactoryRejectsUnknownModeAndNonfiniteObstacleGoal}) {
        if (test_support::run(test) != EXIT_SUCCESS) {
            status = EXIT_FAILURE;
        }
    }
    return status;
}
