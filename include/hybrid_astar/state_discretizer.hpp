#pragma once

#include "hybrid_astar/grid_map.hpp"
#include "hybrid_astar/types.hpp"

#include <cstddef>
#include <optional>

namespace hybrid_astar {

class StateDiscretizer {
public:
    // The map must outlive the discretizer.
    StateDiscretizer(const GridMap& map, std::size_t theta_bins);
    StateDiscretizer(const GridMap&&, std::size_t) = delete;

    std::optional<StateKey> makeKey(const Pose2D& pose, Direction previous_direction,
                                   int previous_steering_index) const noexcept;

private:
    const GridMap& map_;
    std::size_t theta_bins_;
};

struct StateKeyHash {
    std::size_t operator()(const StateKey& key) const noexcept;
};

}  // namespace hybrid_astar
