#pragma once

#include "hybrid_astar/planner.hpp"
#include "hybrid_astar/heuristic.hpp"

#include <chrono>
#include <functional>
#include <utility>

namespace hybrid_astar::detail {

enum class PlanningStage { Start, Prepare, Field, Sampling, Search, Goal, Finish };
using PlanningClock = std::function<std::chrono::steady_clock::time_point(PlanningStage)>;

struct HeuristicPreparation {
    static std::pair<std::unique_ptr<Heuristic>, bool> prepare(
        const GridMap& map, const Pose2D& start, const Pose2D& goal, const PlannerConfig& config,
        const std::function<void()>& check);
};

PlanResult planWithClock(const PlannerConfig& config, const VehicleModel& vehicle, const GridMap& map,
                         const Pose2D& start, const Pose2D& goal, const PlanningClock& now);

}  // namespace hybrid_astar::detail
