#include "hybrid_astar/heuristic.hpp"
#include "test_support.hpp"

#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace {

using namespace hybrid_astar;

static_assert(std::is_abstract_v<Heuristic>);
static_assert(std::has_virtual_destructor_v<Heuristic>);
static_assert(noexcept(std::declval<const Heuristic&>().estimate(std::declval<const Pose2D&>())));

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

}  // namespace

int main()
{
    int status = EXIT_SUCCESS;
    for (const auto test : {testEstimatesPlanarDistanceThroughInterface, testEstimateIsZeroAtGoal,
                           testEstimateIgnoresYaw, testEstimatePreservesRepresentableLargeDistance,
                           testEstimateSaturatesUnrepresentableDistance,
                           testRejectsNonfiniteGoalComponents}) {
        if (test_support::run(test) != EXIT_SUCCESS) {
            status = EXIT_FAILURE;
        }
    }
    return status;
}
