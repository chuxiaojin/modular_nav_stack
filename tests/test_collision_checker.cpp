#include "hybrid_astar/collision_checker.hpp"
#include "hybrid_astar/math_utils.hpp"
#include "test_support.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {

using namespace hybrid_astar;

constexpr VehicleModel vehicle{1.0, 1.0, 0.5, 0.25, 0.6};

GridMap singleCellMap(CellState state = CellState::Occupied,
                      double resolution = 1.0, double origin = 0.0)
{
    std::vector<CellState> cells(12 * 12, CellState::Free);
    cells[4 * 12 + 4] = state;
    return GridMap(12, 12, resolution, origin, origin, cells);
}

void testFrontCornerCanCollideWhileRearAxleIsFree()
{
    const auto map = singleCellMap();
    const CollisionChecker checker(map, vehicle, true, 0.0);
    CHECK(!checker.isPoseCollision({2.0, 3.6, 0.0}));
    // The front left corner reaches (4.5, 4.1) inside the obstacle.
    CHECK(map.worldToGrid(3.0, 3.6) == GridIndex{3, 3});
    CHECK(map.cell(3, 3) == CellState::Free);
    CHECK(checker.isPoseCollision({3.0, 3.6, 0.0}));
}

void testFootprintExtentRetainsPositiveOverhang()
{
    std::vector<CellState> cells(16, CellState::Free);
    cells[2] = CellState::Occupied;
    const GridMap unit(4, 4, 1, -0.7, 0, cells);
    const CollisionChecker small(unit, {0.8, 0.4, 0.2, 0.1, 0.5}, true, 0);
    CHECK(!small.isPoseCollision({0.29, 0.5, 0}));
    CHECK(small.isPoseCollision({0.3, 0.5, 0}));

    constexpr double r = 0x1p53;
    const GridMap scaled(4, 4, r, -r, 0, cells);
    const CollisionChecker nose(scaled, {r, 1, 1, 0, 0.5}, true, 0);
    CHECK(!nose.isPoseCollision({-8, r / 2, 0}));
    CHECK(!nose.isPoseCollision({-1.5, r / 2, 0}));
    CHECK(nose.isPoseCollision({-0.5, r / 2, 0}));
    CHECK(nose.isPoseCollision({-1, r / 2, 0}));

    // A one-metre margin must also survive addition to the tail and half-width.
    std::vector<CellState> tail_cells(16, CellState::Free);
    tail_cells[0] = CellState::Occupied;
    const GridMap tail_map(4, 4, r, -2 * r, 0, tail_cells);
    const CollisionChecker tail(tail_map, {1, 1, 0, r, 0.5}, true, 1);
    CHECK(tail.isPoseCollision({0.5, r / 2, 0}));
    CHECK(!tail.isPoseCollision({1.5, r / 2, 0}));
    std::vector<CellState> side_cells(16, CellState::Free);
    side_cells[3 * 4] = CellState::Occupied;
    const GridMap side_map(4, 4, r, 0, -2 * r, side_cells);
    const CollisionChecker side(side_map, {1, 2 * r, 0, 0, 0.5}, true, 1);
    CHECK(side.isPoseCollision({r / 2, -0.5, 0}));
    CHECK(!side.isPoseCollision({r / 2, -1.5, 0}));
}

void testEquivalentYawsAgreeOnOccupiedEdge()
{
    std::vector<CellState> cells(100, CellState::Free);
    cells[3 * 10 + 4] = CellState::Occupied;
    const GridMap map(10, 10, 1, 0, 0, cells);
    const CollisionChecker checker(map, {2, 1, 0, 0, 0.5}, true, 0);
    const double many_turns = std::ldexp(2 * kPi, 70);
    for (const double yaw : {0., 2 * kPi, many_turns}) {
        CHECK(checker.isPoseCollision({2.5, 2.5, yaw}));
        CHECK(!checker.isPoseCollision({2.5, 2.4, yaw}));
        for (const double end_yaw : {0., many_turns}) {
            const MotionPrimitive clear{Direction::Forward, 0, 0.25,
                                        {{2.5, 2.4, yaw}, {2.75, 2.4, end_yaw}}};
            CHECK(!checker.isPrimitiveCollision(clear));
            const MotionPrimitive grazing{Direction::Forward, 0, 0.25,
                                          {{2.5, 2.5, yaw}, {2.75, 2.5, end_yaw}}};
            CHECK(checker.isPrimitiveCollision(grazing));
        }
    }
}

void testRotatedRectangleCanOverlapOrMissAnObstacleInsideItsWorldBounds()
{
    const auto map = singleCellMap();
    const CollisionChecker checker(map, vehicle, true, 0.0);
    CHECK(checker.isPoseCollision({3.5, 3.5, kPi / 4.0}));
    // Both front corners extend past one obstacle edge, but the nose falls
    // short along the vehicle's longitudinal axis.
    CHECK(!checker.isPoseCollision({2.7, 2.7, kPi / 4.0}));
    // The rightmost corner reaches x=4.01, but only above the obstacle.
    CHECK(!checker.isPoseCollision({2.6, 4.75, kPi / 4.0}));
}

void testTouchingObstacleEdgesAndCornersOnShiftedGrid()
{
    // Occupied cell spans [0, 0.5] on each axis.
    const auto map = singleCellMap(CellState::Occupied, 0.5, -2.0);
    const CollisionChecker checker(map, vehicle, true, 0.0);
    CHECK(checker.isPoseCollision({-1.5, 0.0, 0.0}));
    CHECK(checker.isPoseCollision({0.75, 0.0, 0.0}));
    CHECK(checker.isPoseCollision({0.75, 1.0, 0.0}));
    CHECK(!checker.isPoseCollision({0.751, 1.0, 0.0}));
}

void testEntireFootprintMustFitInsideHalfOpenMap()
{
    const auto map = singleCellMap(CellState::Free);
    const CollisionChecker checker(map, vehicle, true, 0.0);
    CHECK(!checker.isPoseCollision({0.25, 6.0, 0.0}));
    CHECK(!checker.isPoseCollision({6.0, 0.5, 0.0}));
    CHECK(checker.isPoseCollision({0.125, 6.0, 0.0}));
    CHECK(checker.isPoseCollision({6.0, 0.25, 0.0}));
    CHECK(checker.isPoseCollision({10.5, 6.0, 0.0}));
    CHECK(checker.isPoseCollision({6.0, 11.75, 0.0}));
}

void testShiftedDecimalGridUsesPublishedUpperBounds()
{
    const std::vector<CellState> cells(10 * 10, CellState::Free);
    const VehicleModel small{0.25, 0.125, 0.0, 0.125, 0.5};

    const GridMap right_shifted(10, 10, 0.1, -1.0, 0.0, cells);
    const CollisionChecker right_checker(right_shifted, small, true, 0.0);
    // The front reaches x=0, inside the published right edge just above zero.
    CHECK(!right_checker.isPoseCollision({-0.25, 0.5, 0.0}));
    CHECK(right_checker.isPoseCollision({-0.25 + right_shifted.worldMaxX(), 0.5, 0.0}));

    const GridMap top_shifted(10, 10, 0.1, 0.0, -1.0, cells);
    const CollisionChecker top_checker(top_shifted, small, true, 0.0);
    CHECK(!top_checker.isPoseCollision({0.5, -0.0625, 0.0}));
    CHECK(top_checker.isPoseCollision({0.5, -0.0625 + top_shifted.worldMaxY(), 0.0}));
}

void testUpperEdgesDistinguishClearanceFromContactAtLargeScale()
{
    constexpr double r = 0x1p100;
    const VehicleModel long_body{r, 1, 0, 0, 0.3};
    const GridMap horizontal(2, 2, r, -r, -r, std::vector<CellState>(4, CellState::Free));
    const CollisionChecker x_checker(horizontal, long_body, true, 0);
    // The front is 3*2^35 inside the edge at r, exactly on it, or 2^35 past it.
    CHECK(!x_checker.isPoseCollision({-0x1.8p36, 0, 0}));
    CHECK(x_checker.isPoseCollision({0, 0, 0}));
    CHECK(x_checker.isPoseCollision({0x1p35, 0, 0}));

    const VehicleModel wide_body{1, 2 * r, 0, 0, 0.3};
    const GridMap vertical(2, 3, r, -r, -2 * r, std::vector<CellState>(6, CellState::Free));
    const CollisionChecker y_checker(vertical, wide_body, true, 0);
    // The left side reaches the same distances along y. The lower edge is -2r.
    CHECK(!y_checker.isPoseCollision({0, -0x1.8p36, 0}));
    CHECK(y_checker.isPoseCollision({0, 0, 0}));
    CHECK(y_checker.isPoseCollision({0, 0x1p35, 0}));
}

void testClearanceAtOverflowedExactUpperEdge()
{
    constexpr double r = 0x1p1023;
    const VehicleModel long_body{r, 1, 0, 0, 0.3};
    const VehicleModel wide_body{1, r, 0, 0, 0.3};
    for (const double shift : {0x1p958, 0., -0x1p958}) {
        const GridMap map(2, 2, r, shift, shift, std::vector<CellState>(4, CellState::Free));
        CHECK(std::isinf(map.worldMaxX()) && std::isinf(map.worldMaxY()));
        // The front and side reach 2r. The exact map limits are 2r + shift.
        CHECK(CollisionChecker(map, long_body, true, 0).isPoseCollision({r, r, 0}) == (shift <= 0));
        CHECK(CollisionChecker(map, wide_body, true, 0).isPoseCollision({r, 1.5 * r, 0}) == (shift <= 0));
    }
}

void testLastOccupiedCellReachesPublishedUpperBound()
{
    const std::vector<CellState> free_cells(10 * 10, CellState::Free);
    auto occupied_cells = free_cells;
    occupied_cells[5 * 10 + 9] = CellState::Occupied;
    const GridMap free_map(10, 10, 0.1, -1.0, 0.0, free_cells);
    const GridMap occupied_map(10, 10, 0.1, -1.0, 0.0, occupied_cells);

    // The whole footprint is in the part of the last column above x=0.
    constexpr double length = 0x1p-56;
    const VehicleModel small{length, 0.125, 0.0, 0.0, 0.5};
    const Pose2D pose{length, 0.55, 0.0};
    CHECK(occupied_map.worldToGrid(pose.x, pose.y) == GridIndex{9, 5});
    CHECK(!CollisionChecker(free_map, small, true, 0.0).isPoseCollision(pose));
    CHECK(CollisionChecker(occupied_map, small, true, 0.0).isPoseCollision(pose));
}

void testFootprintMustFitWhenPublishedUpperBoundOverflows()
{
    const GridMap map(2, 2, 1e308, 0.0, 0.0, std::vector<CellState>(4, CellState::Free));
    const VehicleModel long_vehicle{1e308, 1.0, 0.0, 0.0, 0.5};
    const CollisionChecker checker(map, long_vehicle, true, 0.0);
    // The map ends at 2e308 on both axes. The nose reaches 2.5e308.
    CHECK(checker.isPoseCollision({1.5e308, 5e307, 0.0}));
    CHECK(checker.isPoseCollision({5e307, 1.5e308, kPi / 2.0}));
    CHECK(!checker.isPoseCollision({5e307, 5e307, 0.0}));
}

void testContactAtRepresentableDecimalGridLines()
{
    // Both the internal line at index 10 and the upper map edge at index 20
    // round to exactly representable world coordinates with this resolution.
    std::vector<CellState> cells(20 * 20, CellState::Free);
    cells[5 * 20 + 10] = CellState::Occupied;
    const GridMap map(20, 20, 0.1, 0, 0, cells);
    const VehicleModel small{0.25, 0.125, 0, 0.125, 0.5};
    const CollisionChecker checker(map, small, true, 0.0);
    CHECK(checker.isPoseCollision({0.75, 0.5625, 0.0}));
    CHECK(checker.isPoseCollision({1.75, 1.5, 0.0}));
}

void testNoseContactsShiftedDecimalLineAt1024()
{
    std::vector<CellState> cells(5405 * 8, CellState::Free);
    cells[5 * 5405 + 5403] = CellState::Occupied;
    const GridMap map(5405, 8, 0.19, -2.57, 0, cells);
    CHECK(map.worldToGrid(1024, 1) == GridIndex{5403, 5});
    const VehicleModel small{0.25, 0.0625, 0, 0, 0.5};
    const CollisionChecker checker(map, small, true, 0);
    const Pose2D start{1023.625, 1, 0};
    const auto short_move = samplePrimitive(start, Direction::Forward, 0, 0.0625, small, 1);
    CHECK(!checker.isPoseCollision(short_move.samples.back()));
    CHECK(!checker.isPrimitiveCollision(short_move));
    const auto contact = samplePrimitive(start, Direction::Forward, 0, 0.125, small, 1);
    CHECK(contact.samples.back().x == 1023.75);
    CHECK(checker.isPoseCollision(contact.samples.back()));
    CHECK(checker.isPrimitiveCollision(contact));
}

void testTranslatedMapPreservesSmallFootprintOverhang()
{
    constexpr double origin = 1e16;
    const auto map = singleCellMap(CellState::Free, 4.0, origin);
    const CollisionChecker checker(map, vehicle, true, 0.0);
    CHECK(checker.isPoseCollision({origin, origin + 4.0, 0.0}));
    CHECK(!checker.isPoseCollision({origin + 4.0, origin + 4.0, 0.0}));
}

void testExactFarWorldEdgeExtendsPastPublishedLine()
{
    constexpr double origin = 0x1p100;
    constexpr double resolution = 0x1.0000000000001p60; // 2^60 + 256
    constexpr double published = origin + 3 * 0x1p60;
    const auto axle = std::nextafter(published, std::numeric_limits<double>::infinity());
    // The exact right edge of column 2 is published + 768. Even an extended
    // precision world coordinate rounds all three local distances to zero.
    std::vector<CellState> cells(5, CellState::Free);
    cells[2] = CellState::Occupied;
    const GridMap map(5, 1, resolution, origin, 0, cells);
    const Pose2D pose{axle, resolution / 2, 0};
    for (const double gap : {512., 768., 1024.}) {
        const VehicleModel model{1, 1, 0, (axle - published) - gap, 0.5};
        CHECK(CollisionChecker(map, model, true, 0).isPoseCollision(pose) == (gap <= 768));
    }
}

void testProductCancellationRetainsUnitClearance()
{
    constexpr double step = 0x1.0000000000001p150;
    // 8193 * step = 2^163 + 2^150 + 2^111 + 2^98. The first three
    // terms form the magnitude of the stored origin. The wall starts at 2^98.
    constexpr double origin = -(0x1p163 + 0x1p150 + 0x1p111);
    std::vector<CellState> cells(8195, CellState::Free);
    cells[8193] = CellState::Occupied;
    const GridMap map(8195, 1, step, origin, 0, cells);
    const Pose2D pose{std::nextafter(0x1p98, 0.), step / 2, 0};
    for (const double gap : {0., 1.}) {
        const VehicleModel model{0x1p45 - gap, 1, 0, 0, 0.5};
        CHECK(CollisionChecker(map, model, true, 0).isPoseCollision(pose) == (gap == 0));
    }
}

void testTranslatedMapRetainsOccupiedCellWidth()
{
    constexpr double origin = 1e16;
    std::vector<CellState> cells(12 * 12, CellState::Free);
    cells[4 * 12 + 3] = CellState::Occupied;
    const GridMap map(12, 12, 1.0, origin, origin, cells);
    const CollisionChecker checker(map, vehicle, true, 0.0);
    // Relative to the origin, the nose reaches x=3.5 inside column 3.
    CHECK(checker.isPoseCollision({origin + 2.0, origin + 4.0, 0.0}));
}

void testUnknownPolicyControlsOverlapAndContact()
{
    const auto map = singleCellMap(CellState::Unknown);
    const Pose2D overlap{3.0, 3.6, 0.0};
    CHECK(CollisionChecker(map, vehicle, true, 0.0).isPoseCollision(overlap));
    CHECK(!CollisionChecker(map, vehicle, false, 0.0).isPoseCollision(overlap));
    const Pose2D contact{2.5, 4.5, 0.0};
    CHECK(CollisionChecker(map, vehicle, true, 0.0).isPoseCollision(contact));
    CHECK(!CollisionChecker(map, vehicle, false, 0.0).isPoseCollision(contact));
}

void testSafetyMarginInflatesTheBody()
{
    const auto map = singleCellMap();
    const Pose2D near{2.25, 4.5, 0.0};
    CHECK(!CollisionChecker(map, vehicle, true, 0.0).isPoseCollision(near));
    CHECK(CollisionChecker(map, vehicle, true, 0.25).isPoseCollision(near));
}

void testPrimitiveChecksInteriorAndBothEndpoints()
{
    const auto map = singleCellMap();
    const CollisionChecker checker(map, vehicle, true, 0.0);
    const Pose2D start{1.5, 4.5, 0.0};
    const Pose2D middle{4.5, 4.5, 0.0};
    const Pose2D end{7.5, 4.5, 0.0};
    const auto primitive = samplePrimitive(start, Direction::Forward, 0, 6, vehicle, 3);
    CHECK(!checker.isPoseCollision(primitive.samples.front()));
    CHECK(!checker.isPoseCollision(primitive.samples.back()));
    CHECK(checker.isPrimitiveCollision(primitive));
    CHECK(checker.isPrimitiveCollision({Direction::Forward, 0, 3, {start, middle}}));
    CHECK(checker.isPrimitiveCollision({Direction::Forward, 0, 3, {middle, end}}));
    CHECK(!checker.isPrimitiveCollision({Direction::Forward, 0, 1, {end, {8.5, 4.5, 0.0}}}));
}

void testSweepAtAnInteriorGridLineFarFromMapOrigin()
{
    // The wall starts at world x=0. Its offset from the published origin is
    // large enough to swallow a centimetre-scale motion, even in long double.
    constexpr double resolution = 0x1p60;
    std::vector<CellState> cells(8, CellState::Free);
    cells[4] = CellState::Occupied;
    const GridMap map(8, 1, resolution, -4 * resolution, 0, cells);
    const VehicleModel small{0.21875, 0.01, 0, 0, 0.4};
    const CollisionChecker checker(map, small, true, 0);
    const Pose2D start{-0.23, resolution / 2, 0};
    CHECK(!checker.isPrimitiveCollision(samplePrimitive(start, Direction::Forward, 0, 0.005, small, 1)));
    CHECK(checker.isPrimitiveCollision(samplePrimitive(start, Direction::Forward, 0, 0.02, small, 1)));
}

void testSweepPreservesRoundedProductResidualAtAnInteriorGridCorner()
{
    // The double product rounds 3 * resolution upward by 256. The occupied
    // cell therefore starts at world coordinates (-256, -256).
    constexpr double resolution = 0x1.0000000000001p60;
    constexpr double origin = -(3 * resolution);
    std::vector<CellState> cells(7 * 7, CellState::Free);
    cells[3 * 7 + 3] = CellState::Occupied;
    const GridMap map(7, 7, resolution, origin, origin, cells);
    CHECK(map.worldToGrid(-256, -256) == GridIndex{3, 3});

    const VehicleModel small{0.02, 0.02, 0, 0, 0.3};
    const CollisionChecker checker(map, small, true, 0);
    const Pose2D start{-256.65, -255.35, -kPi / 4};
    const auto clear = samplePrimitive(start, Direction::Forward, 0, std::hypot(0.60, 0.60), small, 1);
    CHECK(!checker.isPrimitiveCollision(clear));

    const auto crossing = samplePrimitive(start, Direction::Forward, 0, std::hypot(1.95, 1.95), small, 1);
    CHECK(crossing.samples.size() == 5);
    for (const auto& pose : crossing.samples) {
        CHECK(!checker.isPoseCollision(pose));
    }
    // Between the second and third samples, the rear-left corner
    // enters the occupied cell by about 7 mm on both axes.
    CHECK(checker.isPrimitiveCollision(crossing));
}

void testCurvedSweepBetweenClearPoses()
{
    const VehicleModel turning{1, 0.2, 0, 0, kPi / 4};
    std::vector<CellState> cells(100, CellState::Free);
    cells[5 * 10 + 5] = CellState::Unknown;
    const GridMap map(10, 10, 1, 0, 0, cells);
    const GridMap bounded(5, 10, 1, 0, 0, std::vector<CellState>(50, CellState::Free));
    for (const auto direction : {Direction::Forward, Direction::Reverse}) {
        // From the turn centre (3.49, 5), the outer front corner sweeps a
        // circle of radius hypot(1, 1.1). A 5 cm margin takes it past x=5.
        const auto primitive = samplePrimitive({3.49, 4, 0}, direction, kPi / 4,
                                                2 * kPi, turning, 100);
        const CollisionChecker padded(map, turning, true, 0.05);
        for (const auto& pose : primitive.samples) {
            CHECK(!padded.isPoseCollision(pose));
        }
        CHECK(padded.isPrimitiveCollision(primitive));
        CHECK(!CollisionChecker(map, turning, false, 0.05).isPrimitiveCollision(primitive));
        CHECK(!CollisionChecker(map, turning, true, 0).isPrimitiveCollision(primitive));
        CHECK(CollisionChecker(bounded, turning, true, 0.05).isPrimitiveCollision(primitive));
        CHECK(!CollisionChecker(bounded, turning, true, 0).isPrimitiveCollision(primitive));
    }
}

bool rejectsGeometry(const GridMap& map, const VehicleModel& model, double margin)
{
    try {
        CollisionChecker checker(map, model, true, margin);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

void testRejectsInvalidGeometryAndNonfinitePoses()
{
    const auto map = singleCellMap();
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(rejectsGeometry(map, vehicle, -0.1));
    CHECK(rejectsGeometry(map, vehicle, nan));
    auto invalid = vehicle;
    invalid.width = nan;
    CHECK(rejectsGeometry(map, invalid, 0.0));
    const CollisionChecker checker(map, vehicle, true, 0.0);
    CHECK(checker.isPoseCollision({6.0, 2.0, nan}));
    CHECK(checker.isPoseCollision({nan, 2.0, 0.0}));
}

}  // namespace

int main()
{
    return test_support::run([] {
        testFootprintExtentRetainsPositiveOverhang();
        testFrontCornerCanCollideWhileRearAxleIsFree();
        testEquivalentYawsAgreeOnOccupiedEdge();
        testRotatedRectangleCanOverlapOrMissAnObstacleInsideItsWorldBounds();
        testTouchingObstacleEdgesAndCornersOnShiftedGrid();
        testEntireFootprintMustFitInsideHalfOpenMap();
        testShiftedDecimalGridUsesPublishedUpperBounds();
        testUpperEdgesDistinguishClearanceFromContactAtLargeScale();
        testClearanceAtOverflowedExactUpperEdge();
        testLastOccupiedCellReachesPublishedUpperBound();
        testFootprintMustFitWhenPublishedUpperBoundOverflows();
        testContactAtRepresentableDecimalGridLines();
        testNoseContactsShiftedDecimalLineAt1024();
        testTranslatedMapPreservesSmallFootprintOverhang();
        testExactFarWorldEdgeExtendsPastPublishedLine();
        testProductCancellationRetainsUnitClearance();
        testTranslatedMapRetainsOccupiedCellWidth();
        testUnknownPolicyControlsOverlapAndContact();
        testSafetyMarginInflatesTheBody();
        testPrimitiveChecksInteriorAndBothEndpoints();
        testCurvedSweepBetweenClearPoses();
        testSweepAtAnInteriorGridLineFarFromMapOrigin();
        testSweepPreservesRoundedProductResidualAtAnInteriorGridCorner();
        testRejectsInvalidGeometryAndNonfinitePoses();
    });
}
