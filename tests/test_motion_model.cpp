#include "hybrid_astar/math_utils.hpp"
#include "hybrid_astar/motion_model.hpp"
#include "test_support.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {

using namespace hybrid_astar;

constexpr VehicleModel vehicle{2.0, 1.0, 0.5, 0.5, kPi / 4.0};
constexpr Pose2D origin{0.0, 0.0, 0.0};
constexpr auto forward = Direction::Forward;
constexpr auto reverse = Direction::Reverse;
constexpr double nan = std::numeric_limits<double>::quiet_NaN();
constexpr double infinity = std::numeric_limits<double>::infinity();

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

void checkPose(const Pose2D& actual, const Pose2D& expected, double tolerance)
{
    CHECK_NEAR(actual.x, expected.x, tolerance);
    CHECK_NEAR(actual.y, expected.y, tolerance);
    CHECK_NEAR(actual.yaw, expected.yaw, tolerance);
}

void testVehicleValidation()
{
    CHECK(!validateVehicleModel(vehicle).has_value());
    CHECK(!validateVehicleModel({2, 1, 0, 0, 0.5}).has_value());
    for (double value : {0.0, -1.0, infinity, nan}) {
        auto invalid = vehicle;
        invalid.wheelbase = value;
        CHECK(validateVehicleModel(invalid).has_value());
        invalid = vehicle;
        invalid.width = value;
        CHECK(validateVehicleModel(invalid).has_value());
    }
    for (double value : {-1.0, infinity, nan}) {
        auto invalid = vehicle;
        invalid.front_overhang = value;
        CHECK(validateVehicleModel(invalid).has_value());
        invalid = vehicle;
        invalid.rear_overhang = value;
        CHECK(validateVehicleModel(invalid).has_value());
    }
    for (double value : {0.0, -0.5, kPi / 2.0, kPi, infinity, nan}) {
        auto invalid = vehicle;
        invalid.max_steering_angle = value;
        CHECK(validateVehicleModel(invalid).has_value());
    }
}

void testRearAxleFootprintAndRadius()
{
    CHECK_NEAR(minimumTurningRadius(vehicle), 2.0, 1e-12);
    CHECK_NEAR(footprintRadius(vehicle, 0.0), std::sqrt(6.5), 1e-12);
    const auto corners = localFootprint(vehicle, 0.5);
    for (Point2D expected : {Point2D{-1, -1}, {3, -1}, {3, 1}, {-1, 1}}) {
        CHECK(std::find(corners.begin(), corners.end(), expected) != corners.end());
    }
    double twice_area = 0.0;
    for (std::size_t i = 0; i < corners.size(); ++i) {
        const auto& a = corners[i];
        const auto& b = corners[(i + 1) % corners.size()];
        twice_area += a.x * b.y - b.x * a.y;
    }
    CHECK_NEAR(twice_area, 16.0, 1e-12);
    auto long_tail = vehicle;
    long_tail.rear_overhang = 4.5;
    CHECK_NEAR(footprintRadius(long_tail, 0.5), std::sqrt(26.0), 1e-12);

    const VehicleModel edge_vehicle{1, 2, 0, 0, 0.5};
    const double tiny_margin = std::ldexp(1.0, -55);
    const double public_radius = footprintRadius(edge_vehicle, tiny_margin);
    for (const auto& corner : localFootprint(edge_vehicle, tiny_margin)) {
        CHECK(public_radius >= std::hypot(corner.x, corner.y));
    }
}

void testStraightAndQuarterCirclePropagation()
{
    checkPose(propagate(origin, forward, 0, 2, vehicle), {2, 0, 0}, 1e-12);
    checkPose(propagate(origin, reverse, 0, 2, vehicle), {-2, 0, 0}, 1e-12);
    checkPose(propagate(origin, forward, kPi / 4, kPi, vehicle), {2, 2, kPi / 2}, 1e-9);
    checkPose(propagate(origin, reverse, kPi / 4, kPi, vehicle), {-2, 2, -kPi / 2}, 1e-9);
    checkPose(propagate({3, 4, kPi / 2}, forward, -kPi / 4, kPi, vehicle), {5, 6, 0}, 1e-9);
    checkPose(propagate({3, 4, kPi}, forward, 0, 1, vehicle), {2, 4, -kPi}, 1e-12);
    checkPose(propagate({3, 4, kPi / 2}, forward, 1e-16, 2, vehicle),
              {3, 6, kPi / 2}, 1e-12);
}

Point2D worldPoint(const Pose2D& pose, Point2D local)
{
    return {pose.x + local.x * std::cos(pose.yaw) - local.y * std::sin(pose.yaw),
            pose.y + local.x * std::sin(pose.yaw) + local.y * std::cos(pose.yaw)};
}

void testBodyDisplacementBetweenSamples()
{
    const Pose2D start{4, 3, kPi / 2};
    const auto straight = samplePrimitive(start, forward, 0, kPi, vehicle, 0.1);
    CHECK(straight.samples.size() == 33);
    for (double margin : {0.0, 0.5}) {
        const auto curve = margin == 0.0
            ? samplePrimitive(start, reverse, kPi / 4, kPi, vehicle, 0.1)
            : samplePrimitive(start, reverse, kPi / 4, kPi, vehicle, 0.1, margin);
        CHECK(curve.direction == reverse);
        CHECK(curve.steering_angle == kPi / 4);
        CHECK(curve.arc_length == kPi);
        CHECK(curve.samples.size() > straight.samples.size());
        // Radii sqrt(6.5) and sqrt(10) give 72 and 82 equal substeps.
        CHECK(curve.samples.size() == (margin == 0.0 ? 73u : 83u));
        CHECK(curve.samples.front() == start);
        CHECK(curve.samples.back() == propagate(start, reverse, kPi / 4, kPi, vehicle));
        checkPose(curve.samples.back(), {2, 1, 0}, 1e-9);
        for (std::size_t i = 1; i < curve.samples.size(); ++i) {
            for (double x : {-0.5 - margin, 2.5 + margin}) {
                for (double y : {-0.5 - margin, 0.5 + margin}) {
                    const auto a = worldPoint(curve.samples[i - 1], {x, y});
                    const auto b = worldPoint(curve.samples[i], {x, y});
                    CHECK(std::hypot(b.x - a.x, b.y - a.y) <= 0.1 + 1e-9);
                }
            }
        }
    }
}

void testRepresentableStepWithLargeCurvatureAndFootprint()
{
    const VehicleModel wide_vehicle{1e-200, 2e200, 0, 0, kPi / 4};
    // The rear axle turns one radian and the corners travel about 1e200 meters.
    const auto primitive = samplePrimitive(origin, forward, kPi / 4, 1e-200, wide_vehicle, 2e200);
    CHECK(primitive.samples.size() >= 3);
    CHECK_NEAR(primitive.samples[primitive.samples.size() / 2].yaw, 0.5, 1e-12);
    CHECK_NEAR(primitive.samples.back().yaw, 1.0, 1e-12);
}

void testSampleStartYawIsCanonical()
{
    const Pose2D start{3, 4, kPi};
    const auto primitive = samplePrimitive(start, forward, 0, 1, vehicle, 1);
    CHECK(primitive.samples.front() == Pose2D{3, 4, -kPi});
    CHECK(primitive.samples.back().yaw == -kPi);

    const Pose2D canonical{3, 4, -kPi};
    CHECK(samplePrimitive(canonical, forward, 0, 1, vehicle, 1).samples.front() == canonical);
}

void testRoundedWorldStepsRespectTheMotionLimit()
{
    const Pose2D start{3, 0, 0};
    const auto primitive = samplePrimitive(start, forward, 0, 0.5, vehicle, 0.1);
    CHECK(primitive.samples.front() == start);
    CHECK(primitive.samples.back() == Pose2D{3.5, 0, 0});
    for (std::size_t i = 1; i < primitive.samples.size(); ++i) {
        CHECK(primitive.samples[i].x - primitive.samples[i - 1].x <= 0.1);
    }
}

void testRoundedSamplesPreserveOutgoingArcContinuity()
{
    const VehicleModel body{1, 0.6, 0.2, 0.2, 0.5};
    const Pose2D coarse{0x1p51 + 10, 4, 0};
    CHECK(throwsAs<std::range_error>([&] { samplePrimitive(coarse, forward, 0, 0.5, body, 0.5); }));
    // A small y displacement also exposes an x jump without duplicate positions.
    CHECK(throwsAs<std::range_error>([&] {
        samplePrimitive({coarse.x, 4, 0.1}, forward, 0, 0.5, body, 0.5);
    }));
    // A quarter metre is representable throughout the translated control.
    const Pose2D start{0x1p50 + 10, 4, 0};
    const auto motion = samplePrimitive(start, forward, 0, 0.5, body, 0.5);
    CHECK(motion.samples.size() == 3);
    CHECK(motion.samples.back().x == start.x + 0.5);
    const double step = motion.arc_length / (motion.samples.size() - 1);
    for (std::size_t i = 1; i < motion.samples.size(); ++i) {
        checkPose(propagate(motion.samples[i - 1], motion.direction, motion.steering_angle,
                            step, body), motion.samples[i], 1e-12);
    }
}

void testTranslatedTwentyKilometerTenIntervalWitness()
{
    const VehicleModel body{1, 0.6, 0.2, 0.2, 0.5};
    const Pose2D start{20004.0, 4.0, 0.4};
    const Pose2D expected_half = propagate(start, forward, 0.0, 0.25, body);
    const Pose2D expected_end = propagate(start, forward, 0.0, 0.5, body);
    for (const double cap : {0.1, 0.06}) {
        const auto straight = samplePrimitive(start, forward, 0.0, 0.5, body, cap);
        CHECK(straight.samples.size() == 11);
        CHECK(straight.samples.front() == start);
        CHECK(straight.samples[5] == expected_half);
        CHECK(straight.samples.back() == expected_end);
        const double step = straight.arc_length / static_cast<double>(straight.samples.size() - 1);
        for (std::size_t i = 1; i < straight.samples.size(); ++i) {
            checkPose(propagate(straight.samples[i - 1], straight.direction,
                                straight.steering_angle, step, body),
                      straight.samples[i], 1e-12);
            CHECK(std::hypot(straight.samples[i].x - straight.samples[i - 1].x,
                             straight.samples[i].y - straight.samples[i - 1].y) <= cap);
        }
    }

    for (const double steering : {-0.5, -0.25, 0.25, 0.5}) {
        const auto curved = samplePrimitive(start, forward, steering, 0.5, body, 0.1);
        CHECK(curved.samples.front() == start);
        CHECK(curved.samples.back() == propagate(start, forward, steering, 0.5, body));
        checkPose(curved.samples[curved.samples.size() / 2],
                  propagate(start, forward, steering, 0.25, body), 1e-12);
        const double step = curved.arc_length / static_cast<double>(curved.samples.size() - 1);
        for (std::size_t i = 1; i < curved.samples.size(); ++i) {
            checkPose(propagate(curved.samples[i - 1], curved.direction,
                                curved.steering_angle, step, body),
                      curved.samples[i], 1e-12);
        }
    }
}

void testUnrepresentableSamplingJumpIsRejected()
{
    constexpr Pose2D start{0x1p53, 0, 0};
    CHECK(throwsAs<std::range_error>([&] { samplePrimitive(start, forward, 0, 2, vehicle, 1); }));
}

void testUnrepresentableInflatedCornerStepIsRejected()
{
    // Inflation places the front corners at 2^53 while the rear axle starts at zero.
    auto long_vehicle = vehicle;
    long_vehicle.front_overhang = 0x1p53 - 4.0;
    CHECK(throwsAs<std::range_error>([&] {
        samplePrimitive(origin, forward, 0, 2, long_vehicle, 1, 2);
    }));
}

void testPropagatedCoordinateOverflowIsRejected()
{
    constexpr double largest = std::numeric_limits<double>::max();
    CHECK(throwsAs<std::range_error>([&] { propagate({largest, 0, 0}, forward, 0, largest, vehicle); }));
}

void testSampleCoordinateOverflowIsRejected()
{
    constexpr double largest = std::numeric_limits<double>::max();
    CHECK(throwsAs<std::range_error>([&] {
        samplePrimitive({0, largest, kPi / 2}, forward, 0, largest, vehicle, largest);
    }));
}

void testMotionInputValidation()
{
    for (auto direction : {Direction::None, static_cast<Direction>(2)}) {
        CHECK(throwsAs<std::invalid_argument>([&] { propagate(origin, direction, 0, 1, vehicle); }));
    }
    for (double length : {0.0, -1.0, infinity, nan}) {
        CHECK(throwsAs<std::invalid_argument>([&] { propagate(origin, forward, 0, length, vehicle); }));
        CHECK(throwsAs<std::invalid_argument>([&] { samplePrimitive(origin, forward, 0, 1, vehicle, length); }));
    }
    for (double steering : {-kPi / 3, kPi / 3, infinity, nan}) {
        CHECK(throwsAs<std::invalid_argument>([&] { propagate(origin, forward, steering, 1, vehicle); }));
    }
    for (double margin : {-1.0, infinity, nan}) {
        CHECK(throwsAs<std::invalid_argument>([&] { localFootprint(vehicle, margin); }));
        CHECK(throwsAs<std::invalid_argument>([&] { samplePrimitive(origin, forward, 0, 1, vehicle, 0.1, margin); }));
    }
    CHECK(throwsAs<std::invalid_argument>([] { propagate({0, nan, 0}, forward, 0, 1, vehicle); }));
    CHECK(throwsAs<std::length_error>([] {
        samplePrimitive(origin, forward, 0, 1, vehicle, std::numeric_limits<double>::min());
    }));
}

}  // namespace

int main()
{
    return test_support::run([] {
        testUnrepresentableInflatedCornerStepIsRejected();
        testRoundedWorldStepsRespectTheMotionLimit();
        testSampleCoordinateOverflowIsRejected();
        testPropagatedCoordinateOverflowIsRejected();
        testRoundedSamplesPreserveOutgoingArcContinuity();
        testTranslatedTwentyKilometerTenIntervalWitness();
        testUnrepresentableSamplingJumpIsRejected();
        testSampleStartYawIsCanonical();
        testVehicleValidation();
        testRearAxleFootprintAndRadius();
        testStraightAndQuarterCirclePropagation();
        testBodyDisplacementBetweenSamples();
        testRepresentableStepWithLargeCurvatureAndFootprint();
        testMotionInputValidation();
    });
}
