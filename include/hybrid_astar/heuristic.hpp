#pragma once

#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/planner_config.hpp"

#include <memory>
#include <vector>

namespace hybrid_astar {

class Heuristic {
public:
    virtual ~Heuristic() = default;

    // Evaluate a finite query pose.
    virtual double estimate(const Pose2D& pose) const noexcept = 0;

    // True only when the grid rules out reaching any pose in the goal-position disk.
    virtual bool isDefinitelyDisconnected(const Pose2D&, double) const noexcept { return false; }
};

class EuclideanHeuristic final : public Heuristic {
public:
    // Throws std::invalid_argument if a goal component is nonfinite.
    explicit EuclideanHeuristic(Pose2D goal);

    // Ignores yaw and caps distances at the largest finite double.
    double estimate(const Pose2D& pose) const noexcept override;

private:
    Pose2D goal_;
};

class ObstacleAwareHeuristic final : public Heuristic {
public:
    // The map must remain unchanged and outlive the heuristic.
    ObstacleAwareHeuristic(const GridMap& map, Pose2D goal, bool unknown_is_obstacle);
    ObstacleAwareHeuristic(const ObstacleAwareHeuristic&) = default;
    // Keep every concrete instance paired with its field. Move the factory handle to transfer ownership.
    ObstacleAwareHeuristic(ObstacleAwareHeuristic&&) = delete;

    double estimate(const Pose2D& pose) const noexcept override;

    bool isDefinitelyDisconnected(const Pose2D& start, double position_tolerance) const noexcept override;

private:
    bool traversable(std::size_t index) const noexcept;

    const GridMap& map_;
    Pose2D goal_;
    bool unknown_is_obstacle_;
    EuclideanHeuristic euclidean_;
    std::vector<double> distances_;
};

// The obstacle-aware mode borrows the map for the lifetime of the returned heuristic.
std::unique_ptr<Heuristic> makeHeuristic(HeuristicType type, const GridMap& map,
                                         Pose2D goal, bool unknown_is_obstacle);

}  // namespace hybrid_astar
