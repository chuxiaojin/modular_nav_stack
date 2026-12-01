#pragma once

#include "hybrid_astar/vehicle_model.hpp"

namespace hybrid_astar::detail {

struct FootprintExtents {
    long double rear, front, side;  // Positive distances from the rear axle.

    long double radius() const;
    std::array<Point2D, 4> roundedCorners() const;
};

FootprintExtents footprintExtents(const VehicleModel& vehicle, double safety_margin);

}  // namespace hybrid_astar::detail
