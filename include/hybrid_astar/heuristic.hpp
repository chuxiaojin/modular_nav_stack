#pragma once

#include "hybrid_astar/types.hpp"

namespace hybrid_astar {

class Heuristic {
public:
    virtual ~Heuristic() = default;

    // Evaluate a finite query pose.
    virtual double estimate(const Pose2D& pose) const noexcept = 0;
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

}  // namespace hybrid_astar
