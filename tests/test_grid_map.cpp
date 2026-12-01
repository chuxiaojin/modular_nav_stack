#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/collision_checker.hpp"
#include "hybrid_astar/heuristic.hpp"
#include "hybrid_astar/state_discretizer.hpp"
#include "test_support.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace {

using namespace hybrid_astar;

const std::vector<CellState> mapCells{
    CellState::Free, CellState::Free, CellState::Free, CellState::Free,
    CellState::Free, CellState::Unknown, CellState::Occupied, CellState::Free,
    CellState::Free, CellState::Free, CellState::Free, CellState::Free,
};

static_assert(std::is_copy_constructible_v<GridMap> && std::is_copy_assignable_v<GridMap>);

template<class Map, class = void>
struct CanMakeHeuristic : std::false_type {};
template<class Map>
struct CanMakeHeuristic<Map, std::void_t<decltype(makeHeuristic(
    HeuristicType::ObstacleAware, std::declval<Map>(), Pose2D{}, true))>> : std::true_type {};

template<class Borrower, class... Args>
constexpr bool borrowsOnlyLvalues =
    std::is_constructible_v<Borrower, const GridMap&, Args...> &&
    !std::is_constructible_v<Borrower, GridMap&&, Args...> &&
    !std::is_constructible_v<Borrower, const GridMap&&, Args...>;

static_assert(borrowsOnlyLvalues<CollisionChecker, VehicleModel, bool, double>);
static_assert(borrowsOnlyLvalues<StateDiscretizer, std::size_t>);
static_assert(borrowsOnlyLvalues<ObstacleAwareHeuristic, Pose2D, bool>);
static_assert(CanMakeHeuristic<const GridMap&>::value && !CanMakeHeuristic<GridMap&&>::value &&
              !CanMakeHeuristic<const GridMap&&>::value);

void testRvalueOperationsPreserveQueryableMaps()
{
    GridMap source(4, 3, 0.5, -1.0, -2.0, mapCells);
    GridMap destination(std::move(source));
    CHECK(source.cells().size() == source.width() * source.height());
    CHECK(source.cell(2, 1) == CellState::Occupied);
    GridMap other(1, 1, 1, 0, 0, {CellState::Free});
    other = std::move(destination);
    CHECK(destination.cells().size() == destination.width() * destination.height());
    CHECK(destination.cell(2, 1) == CellState::Occupied);
    CHECK(other.cell(2, 1) == CellState::Occupied);
}

template <typename Exception, typename Function>
bool throwsAs(Function function)
{
    try {
        function();
    } catch (const Exception&) {
        return true;
    }
    return false;
}

void testWorldCoordinatesUseFloorFromLowerLeftOrigin()
{
    const GridMap map(4, 3, 0.5, -1.0, -2.0, mapCells);
    CHECK(map.worldToGrid(-1.0, -2.0) == GridIndex{0, 0});
    CHECK(map.worldToGrid(-0.5, -1.5) == GridIndex{1, 1});
    CHECK(map.worldToGrid(-0.6, -1.1) == GridIndex{0, 1});
    CHECK(!map.worldToGrid(-1.01, -2.0).has_value());
    CHECK(!map.worldToGrid(-1.0, -2.01).has_value());
}

void testUpperWorldBoundsAreHalfOpen()
{
    const GridMap map(4, 3, 0.5, -1.0, -2.0, mapCells);
    CHECK(map.worldMaxX() == 1.0);
    CHECK(map.worldMaxY() == -0.5);
    CHECK(!map.worldToGrid(1.0, -1.0).has_value());
    CHECK(!map.worldToGrid(-0.5, -0.5).has_value());
    CHECK(map.worldToGrid(std::nextafter(1.0, -1.0), std::nextafter(-0.5, -2.0)) ==
          GridIndex{3, 2});
}

void testNonfiniteWorldCoordinatesAreOutside()
{
    const GridMap map(4, 3, 0.5, -1.0, -2.0, mapCells);
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    constexpr double infinity = std::numeric_limits<double>::infinity();
    CHECK(!map.worldToGrid(nan, 0).has_value());
    CHECK(!map.worldToGrid(nan, -1.0).has_value());
    CHECK(!map.worldToGrid(-0.5, nan).has_value());
    CHECK(!map.worldToGrid(infinity, -1.0).has_value());
    CHECK(!map.worldToGrid(-0.5, -infinity).has_value());
}

void testNeighborsOfPublishedInteriorLinesOnBothAxes()
{
    constexpr auto infinity = std::numeric_limits<double>::infinity();
    for (const bool vertical : {false, true}) {
        const int width = vertical ? 1 : 5405;
        const int height = vertical ? 5405 : 1;
        const GridMap map(width, height, 0.19, -2.57, -2.57,
                          std::vector<CellState>(width * height, CellState::Free));
        const auto index = [&](double point) {
            return vertical ? map.worldToGrid(-2.5, point) : map.worldToGrid(point, -2.5);
        };
        CHECK(index(std::nextafter(1024., -infinity)) ==
              (vertical ? GridIndex{0, 5402} : GridIndex{5402, 0}));
        CHECK(index(1024) == (vertical ? GridIndex{0, 5403} : GridIndex{5403, 0}));
        CHECK(index(std::nextafter(1024., infinity)) == index(1024));
    }

    // The interior lines are exactly zero despite their distant origins.
    constexpr double step = 0x1p60;
    const GridMap large(8, 8, step, -4 * step, -4 * step,
                        std::vector<CellState>(64, CellState::Free));
    CHECK(large.worldToGrid(-0.23, 0) == GridIndex{3, 4});
    CHECK(large.worldToGrid(std::nextafter(0., infinity), std::nextafter(0., -infinity)) ==
          GridIndex{4, 3});
}

void testFinitePositionsBelowOverflowingPublishedUpperEdge()
{
    constexpr auto max = std::numeric_limits<double>::max();
    const GridMap map(2, 2, 1e308, 0, 0, std::vector<CellState>(4, CellState::Free));
    CHECK(std::isinf(map.worldMaxX()) && std::isinf(map.worldMaxY()));
    CHECK(map.worldToGrid(max, max) == GridIndex{1, 1});
    CHECK(map.worldToGrid(std::nextafter(1e308, 0.), 1e308) == GridIndex{0, 1});
}

void testGridCoordinatesMapToCellCenters()
{
    const GridMap map(4, 3, 0.5, -1.0, -2.0, mapCells);
    CHECK(map.gridToWorld(0, 0) == Point2D{-0.75, -1.75});
    CHECK(map.gridToWorld(3, 2) == Point2D{0.75, -0.75});
    CHECK(!map.gridToWorld(-1, 0).has_value());
    CHECK(!map.gridToWorld(0, -1).has_value());
    CHECK(!map.gridToWorld(4, 0).has_value());
    CHECK(!map.gridToWorld(0, 3).has_value());
}

void testLargeResolutionPreservesRepresentableWorldCoordinates()
{
    constexpr double max = std::numeric_limits<double>::max();
    constexpr Point2D second_center{max / 2.0, max / 2.0};
    const std::vector<CellState> cells(2, CellState::Free);

    const GridMap horizontal(2, 1, max, -max, 0.0, cells);
    CHECK(!horizontal.worldToGrid(max, 0.0).has_value());
    CHECK(horizontal.worldMaxX() == max);
    CHECK(horizontal.gridToWorld(1, 0) == second_center);
    CHECK(horizontal.worldToGrid(second_center.x, second_center.y) == GridIndex{1, 0});

    const GridMap vertical(1, 2, max, 0.0, -max, cells);
    CHECK(!vertical.worldToGrid(0.0, max).has_value());
    CHECK(vertical.worldMaxY() == max);
    CHECK(vertical.gridToWorld(0, 1) == second_center);
    CHECK(vertical.worldToGrid(second_center.x, second_center.y) == GridIndex{0, 1});
}

void testGridBoundsExcludeNegativeAndPastEndIndices()
{
    const GridMap map(4, 3, 0.5, -1.0, -2.0, mapCells);
    CHECK(map.width() == 4);
    CHECK(map.height() == 3);
    CHECK(map.resolution() == 0.5);
    CHECK(map.originX() == -1.0);
    CHECK(map.originY() == -2.0);
    CHECK(map.isInside(0, 0));
    CHECK(map.isInside(3, 2));
    CHECK(!map.isInside(-1, 0));
    CHECK(!map.isInside(0, -1));
    CHECK(!map.isInside(4, 0));
    CHECK(!map.isInside(0, 3));
}

void testCellAccessUsesRowMajorLayout()
{
    const GridMap map(4, 3, 0.5, -1.0, -2.0, mapCells);
    CHECK(map.cell(2, 1) == CellState::Occupied);
    CHECK(map.cell(1, 1) == CellState::Unknown);
    CHECK(map.cell(1, 2) == CellState::Free);
    CHECK(map.cells() == mapCells);
}

void testCellAccessThrowsForOutsideIndices()
{
    const GridMap map(4, 3, 0.5, -1.0, -2.0, mapCells);
    CHECK(throwsAs<std::out_of_range>([&] { map.cell(-1, 0); }));
    CHECK(throwsAs<std::out_of_range>([&] { map.cell(4, 0); }));
    CHECK(throwsAs<std::out_of_range>([&] { map.cell(0, -1); }));
    CHECK(throwsAs<std::out_of_range>([&] { map.cell(0, 3); }));
}

void testConstructorRejectsInvalidDimensions()
{
    constexpr auto huge_width = std::numeric_limits<std::size_t>::max() / 2 + 1;
    constexpr std::size_t huge_height = 2;
    CHECK(throwsAs<std::invalid_argument>([] { GridMap(0, 3, 0.5, 0, 0, {}); }));
    CHECK(throwsAs<std::invalid_argument>([] { GridMap(4, 0, 0.5, 0, 0, {}); }));
    CHECK(throwsAs<std::invalid_argument>([] {
        GridMap(huge_width, huge_height, 1.0, 0, 0, {});
    }));
}

void testConstructorRejectsInvalidResolution()
{
    const std::vector<CellState> cells(4, CellState::Free);
    for (double resolution : {0.0, -1.0, std::numeric_limits<double>::infinity(),
                              std::numeric_limits<double>::quiet_NaN()}) {
        CHECK(throwsAs<std::invalid_argument>([&] { GridMap(2, 2, resolution, 0, 0, cells); }));
    }
}

void testConstructorRejectsNonfiniteOrigins()
{
    const std::vector<CellState> cells(4, CellState::Free);
    for (double origin : {std::numeric_limits<double>::infinity(),
                          std::numeric_limits<double>::quiet_NaN()}) {
        CHECK(throwsAs<std::invalid_argument>([&] { GridMap(2, 2, 1.0, origin, 0, cells); }));
        CHECK(throwsAs<std::invalid_argument>([&] { GridMap(2, 2, 1.0, 0, origin, cells); }));
    }
}

void testConstructorRejectsWrongCellCount()
{
    for (const std::size_t count : {3, 5}) {
        const std::vector<CellState> wrong_size(count, CellState::Free);
        CHECK(throwsAs<std::invalid_argument>([&] { GridMap(2, 2, 1.0, 0, 0, wrong_size); }));
    }
}

void testConstructorRejectsInvalidCellStates()
{
    const std::vector<CellState> cells{CellState::Free, CellState::Unknown,
                                       CellState::Occupied, static_cast<CellState>(255)};
    CHECK(throwsAs<std::invalid_argument>([&] { GridMap(2, 2, 1.0, 0, 0, cells); }));
}

}  // namespace

int main()
{
    return test_support::run([] {
        testWorldCoordinatesUseFloorFromLowerLeftOrigin();
        testRvalueOperationsPreserveQueryableMaps();
        testUpperWorldBoundsAreHalfOpen();
        testNonfiniteWorldCoordinatesAreOutside();
        testNeighborsOfPublishedInteriorLinesOnBothAxes();
        testFinitePositionsBelowOverflowingPublishedUpperEdge();
        testGridCoordinatesMapToCellCenters();
        testLargeResolutionPreservesRepresentableWorldCoordinates();
        testGridBoundsExcludeNegativeAndPastEndIndices();
        testCellAccessUsesRowMajorLayout();
        testCellAccessThrowsForOutsideIndices();
        testConstructorRejectsInvalidDimensions();
        testConstructorRejectsInvalidResolution();
        testConstructorRejectsNonfiniteOrigins();
        testConstructorRejectsWrongCellCount();
        testConstructorRejectsInvalidCellStates();
    });
}
