#pragma once

#include "hybrid_astar/types.hpp"

#include <array>
#include <optional>
#include <string>

namespace hybrid_astar {

// Distances are in meters, measured relative to the rear axle center.
struct VehicleModel {
    double wheelbase;
    double width;
    double front_overhang;
    double rear_overhang;
    double max_steering_angle;  // Radians.
};

std::optional<std::string> validateVehicleModel(const VehicleModel& vehicle);
double minimumTurningRadius(const VehicleModel& vehicle);

// Counterclockwise corners starting at the rear right. Margin expands each side.
std::array<Point2D, 4> localFootprint(const VehicleModel& vehicle, double safety_margin);
double footprintRadius(const VehicleModel& vehicle, double safety_margin);

}  // namespace hybrid_astar
