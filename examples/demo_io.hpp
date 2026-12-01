#pragma once

#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/planner_config.hpp"
#include "hybrid_astar/vehicle_model.hpp"

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <string_view>
#include <vector>

namespace demo_io {

inline const char* statusName(hybrid_astar::PlanStatus status)
{
    using hybrid_astar::PlanStatus;
    switch (status) {
        case PlanStatus::SUCCESS: return "SUCCESS";
        case PlanStatus::INVALID_INPUT: return "INVALID_INPUT";
        case PlanStatus::START_IN_COLLISION: return "START_IN_COLLISION";
        case PlanStatus::GOAL_IN_COLLISION: return "GOAL_IN_COLLISION";
        case PlanStatus::NO_PATH_FOUND: return "NO_PATH_FOUND";
        case PlanStatus::MAX_EXPANSIONS_REACHED: return "MAX_EXPANSIONS_REACHED";
        case PlanStatus::TIMEOUT: return "TIMEOUT";
        case PlanStatus::INTERNAL_ERROR: return "INTERNAL_ERROR";
    }
    return "INTERNAL_ERROR";
}

inline const char* heuristicName(hybrid_astar::HeuristicType heuristic)
{
    switch (heuristic) {
        case hybrid_astar::HeuristicType::Euclidean: return "euclidean";
        case hybrid_astar::HeuristicType::ObstacleAware: return "obstacle";
    }
    return "unknown";
}

template <class Writer>
bool writeFile(const std::filesystem::path& path, Writer write)
{
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        std::cerr << "basic_demo: could not open " << path << '\n';
        return false;
    }
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10) << std::boolalpha;
    write(out);
    out.flush();
    out.close();
    if (!out) {
        std::cerr << "basic_demo: could not write " << path << '\n';
        return false;
    }
    return true;
}

inline void writeMap(std::ostream& out, const hybrid_astar::GridMap& map)
{
    out << "# width=" << map.width() << ",height=" << map.height()
        << ",resolution=" << map.resolution() << ",origin_x=" << map.originX()
        << ",origin_y=" << map.originY() << '\n';
    const auto& cells = map.cells();
    for (std::size_t y = 0; y < map.height(); ++y) {
        for (std::size_t x = 0; x < map.width(); ++x) {
            if (x != 0) {
                out << ',';
            }
            out << static_cast<int>(cells[y * map.width() + x]);
        }
        out << '\n';
    }
}

inline void writePath(std::ostream& out, const std::vector<hybrid_astar::PathPoint>& path)
{
    out << "x,y,yaw,direction,steering_angle,accumulated_length\n";
    for (const auto& point : path) {
        out << point.x << ',' << point.y << ',' << point.yaw << ','
            << static_cast<int>(point.direction) << ',' << point.steering_angle << ','
            << point.accumulated_length << '\n';
    }
}

inline void writeEscapedMessage(std::ostream& out, std::string_view message)
{
    for (const char ch : message) {
        switch (ch) {
            case '\\': out << "\\\\"; break;
            case '\n': out << "\\n"; break;
            case '\r': out << "\\r"; break;
            default: out << ch; break;
        }
    }
}

inline void writeSummary(std::ostream& out, const hybrid_astar::PlanResult& result,
                         const hybrid_astar::GridMap& map, const hybrid_astar::Pose2D& start,
                         const hybrid_astar::Pose2D& goal, const hybrid_astar::VehicleModel& vehicle,
                         const hybrid_astar::PlannerConfig& config)
{
    out << "status=" << statusName(result.status) << '\n' << "message=";
    writeEscapedMessage(out, result.message);
    out << '\n'
        << "path_points=" << result.path.size() << '\n'
        << "path_length=" << result.path_length << '\n'
        << "planning_time_ms=" << result.planning_time_ms << '\n'
        << "expanded_nodes=" << result.expanded_nodes << '\n'
        << "reverse_distance=" << result.reverse_distance << '\n'
        << "gear_switch_count=" << result.gear_switch_count << '\n'
        << "goal_position_error=" << result.goal_position_error << '\n'
        << "goal_yaw_error=" << result.goal_yaw_error << '\n'
        << "map_width=" << map.width() << '\n'
        << "map_height=" << map.height() << '\n'
        << "map_resolution=" << map.resolution() << '\n'
        << "map_origin_x=" << map.originX() << '\n'
        << "map_origin_y=" << map.originY() << '\n'
        << "start_x=" << start.x << '\n'
        << "start_y=" << start.y << '\n'
        << "start_yaw=" << start.yaw << '\n'
        << "goal_x=" << goal.x << '\n'
        << "goal_y=" << goal.y << '\n'
        << "goal_yaw=" << goal.yaw << '\n'
        << "vehicle_wheelbase=" << vehicle.wheelbase << '\n'
        << "vehicle_width=" << vehicle.width << '\n'
        << "vehicle_front_overhang=" << vehicle.front_overhang << '\n'
        << "vehicle_rear_overhang=" << vehicle.rear_overhang << '\n'
        << "vehicle_max_steering_angle=" << vehicle.max_steering_angle << '\n'
        << "theta_bins=" << config.theta_bins << '\n'
        << "steering_fractions=";
    for (std::size_t i = 0; i < config.steering_fractions.size(); ++i) {
        if (i != 0) {
            out << ',';
        }
        out << config.steering_fractions[i];
    }
    out << '\n'
        << "primitive_length=" << config.primitive_length << '\n'
        << "max_body_point_motion=" << config.max_body_point_motion << '\n'
        << "safety_margin=" << config.safety_margin << '\n'
        << "position_tolerance=" << config.position_tolerance << '\n'
        << "yaw_tolerance=" << config.yaw_tolerance << '\n'
        << "cost_weight_reverse=" << config.cost_weights.reverse << '\n'
        << "cost_weight_steering=" << config.cost_weights.steering << '\n'
        << "cost_weight_gear_switch=" << config.cost_weights.gear_switch << '\n'
        << "cost_weight_steering_change=" << config.cost_weights.steering_change << '\n'
        << "max_expansions=" << config.max_expansions << '\n'
        << "max_planning_time_ns=" << config.max_planning_time.count() << '\n'
        << "unknown_is_obstacle=" << config.unknown_is_obstacle << '\n'
        << "heuristic_type=" << heuristicName(config.heuristic_type) << '\n'
        << "heuristic=" << heuristicName(config.heuristic_type) << '\n';
}

}  // namespace demo_io
