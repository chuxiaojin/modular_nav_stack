#pragma once

#include "hybrid_astar/types.hpp"

#include <cstddef>
#include <optional>
#include <vector>

namespace hybrid_astar {

class GridMap {
public:
    // Cells are stored in row-major order from the lower-left corner.
    GridMap(std::size_t width, std::size_t height, double resolution,
            double origin_x, double origin_y, std::vector<CellState> cells);
    // Copying also accepts rvalues and preserves the source for existing borrowers.
    GridMap(const GridMap&) = default;
    GridMap& operator=(const GridMap&) = default;

    std::size_t width() const noexcept { return width_; }
    std::size_t height() const noexcept { return height_; }
    double resolution() const noexcept { return resolution_; }
    double originX() const noexcept { return origin_x_; }
    double originY() const noexcept { return origin_y_; }
    double worldMaxX() const noexcept;
    double worldMaxY() const noexcept;

    bool isInside(int x, int y) const noexcept;
    std::optional<GridIndex> worldToGrid(double x, double y) const noexcept;
    std::optional<Point2D> gridToWorld(int x, int y) const noexcept;

    CellState cell(int x, int y) const;
    const std::vector<CellState>& cells() const noexcept { return cells_; }

private:
    // Copy potentially throwing storage before the nonthrowing metadata.
    std::vector<CellState> cells_;
    std::size_t width_;
    std::size_t height_;
    double resolution_;
    double origin_x_;
    double origin_y_;
};

}  // namespace hybrid_astar
