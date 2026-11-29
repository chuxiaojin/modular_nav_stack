#include "path_reconstruction.hpp"

#include "hybrid_astar/motion_model.hpp"

namespace hybrid_astar::detail {

std::vector<PathPoint> reconstructPath(const std::vector<SearchNode>& nodes, std::size_t goal_index,
                                       const VehicleModel& vehicle, double motion_limit, double margin,
                                       const Checkpoint& check)
{
    std::vector<std::size_t> commands;
    auto index = goal_index;
    while (nodes[index].parent) {
        if (commands.size() % 256 == 0) {
            check();
        }
        commands.push_back(index);
        index = *nodes[index].parent;
    }
    const auto& start = nodes[index].pose;
    std::vector<PathPoint> path{{start.x, start.y, start.yaw, Direction::None, 0.0, 0.0}};
    for (auto it = commands.rbegin(); it != commands.rend(); ++it) {
        const auto& node = nodes[*it];
        const auto direction = node.key.previous_direction;
        check();
        const auto primitive = sampleWithCheck(nodes[*node.parent].pose, direction, node.steering_angle,
                                               node.arc_length, vehicle, motion_limit, margin, check);
        const auto segments = primitive.samples.size() - 1;
        const double start_length = path.back().accumulated_length;
        for (std::size_t i = 1; i <= segments; ++i) {
            if (i % 256 == 0) {
                check();
            }
            path.back().direction = direction;
            path.back().steering_angle = node.steering_angle;
            const auto& sample = primitive.samples[i];
            const double fraction = static_cast<double>(i) / static_cast<double>(segments);
            path.push_back({sample.x, sample.y, sample.yaw, Direction::None, 0.0,
                            start_length + node.arc_length * fraction});
        }
    }
    return path;
}

}  // namespace hybrid_astar::detail
