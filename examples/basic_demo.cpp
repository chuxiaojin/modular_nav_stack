#include "demo_io.hpp"
#include "hybrid_astar/planner.hpp"

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace {

using namespace hybrid_astar;

struct Options {
    std::filesystem::path output_dir;
    HeuristicType heuristic;
    bool help;
};

Options parseOptions(int argc, char* argv[])
{
    std::optional<std::filesystem::path> output_dir;
    std::optional<HeuristicType> heuristic;
    bool help = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view option = argv[i];
        if (option == "--help") {
            if (help) {
                throw std::invalid_argument("duplicate option --help");
            }
            help = true;
            continue;
        }
        if (option != "--output-dir" && option != "--heuristic") {
            throw std::invalid_argument("unknown option " + std::string(option));
        }
        if (i + 1 == argc || std::string_view(argv[i + 1]).substr(0, 2) == "--"
            || std::string_view(argv[i + 1]).empty()) {
            throw std::invalid_argument("missing value for " + std::string(option));
        }
        const std::string_view value = argv[++i];
        if (option == "--output-dir") {
            if (output_dir) {
                throw std::invalid_argument("duplicate option --output-dir");
            }
            output_dir.emplace(value);
        } else {
            if (heuristic) {
                throw std::invalid_argument("duplicate option --heuristic");
            }
            if (value == "euclidean") {
                heuristic = HeuristicType::Euclidean;
            } else if (value == "obstacle") {
                heuristic = HeuristicType::ObstacleAware;
            } else {
                throw std::invalid_argument("--heuristic must be euclidean or obstacle");
            }
        }
    }
    return {output_dir.value_or("demo-output"), heuristic.value_or(HeuristicType::ObstacleAware), help};
}

GridMap makeDemoMap()
{
    constexpr std::size_t width = 30;
    constexpr std::size_t height = 24;
    constexpr std::size_t wall_x = 15;
    constexpr std::size_t gap_first_y = 16;
    constexpr std::size_t gap_last_y = 20;
    std::vector<CellState> cells(width * height, CellState::Free);
    for (std::size_t y = 0; y < height; ++y) {
        for (std::size_t x = 0; x < width; ++x) {
            const bool border = x == 0 || x == width - 1 || y == 0 || y == height - 1;
            const bool wall = x == wall_x && (y < gap_first_y || y > gap_last_y);
            if (border || wall) {
                cells[y * width + x] = CellState::Occupied;
            }
        }
    }
    return GridMap(width, height, 0.5, 0.0, 0.0, std::move(cells));
}

int runDemo(const Options& options)
{
    std::error_code directory_error;
    std::filesystem::create_directories(options.output_dir, directory_error);
    if (directory_error) {
        std::cerr << "basic_demo: could not create " << options.output_dir << ": "
                  << directory_error.message() << '\n';
        return 1;
    }

    const auto map = makeDemoMap();
    constexpr Pose2D start{2.0, 3.0, 0.0};
    constexpr Pose2D goal{12.0, 3.0, 0.0};
    constexpr VehicleModel vehicle{1.0, 0.6, 0.2, 0.2, kPi / 6.0};
    PlannerConfig config;
    config.theta_bins = 36;
    config.steering_fractions = {-1.0, -0.5, 0.0, 0.5, 1.0};
    config.primitive_length = 0.5;
    config.max_expansions = 500000;
    config.max_planning_time = std::chrono::seconds{30};
    config.heuristic_type = options.heuristic;

    const PlanResult result = HybridAStarPlanner(config, vehicle).plan(map, start, goal);
    const bool map_written = demo_io::writeFile(options.output_dir / "map.csv", [&](std::ostream& out) {
        demo_io::writeMap(out, map);
    });
    const bool path_written = demo_io::writeFile(options.output_dir / "path.csv", [&](std::ostream& out) {
        demo_io::writePath(out, result.path);
    });
    const bool summary_written = demo_io::writeFile(options.output_dir / "summary.txt", [&](std::ostream& out) {
        demo_io::writeSummary(out, result, map, start, goal, vehicle, config);
    });

    std::cout << demo_io::statusName(result.status)
              << " heuristic=" << demo_io::heuristicName(options.heuristic)
              << " path_points=" << result.path.size()
              << " expanded_nodes=" << result.expanded_nodes << '\n';
    if (!result.success()) {
        std::cerr << "basic_demo: " << result.message << '\n';
    }
    return result.success() && map_written && path_written && summary_written ? 0 : 1;
}

}  // namespace

int main(int argc, char* argv[])
{
    Options options;
    try {
        options = parseOptions(argc, argv);
    } catch (const std::invalid_argument& error) {
        std::cerr << "basic_demo: " << error.what() << '\n';
        return 2;
    }
    if (options.help) {
        std::cout << "Usage: basic_demo [--output-dir DIR] [--heuristic euclidean|obstacle]\n"
                     "       basic_demo --help\n"
                     "Defaults are --output-dir demo-output and --heuristic obstacle.\n";
        return 0;
    }
    return runDemo(options);
}
