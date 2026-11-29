#include "hybrid_astar/grid_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace hybrid_astar {
namespace {

double containingIndex(double world, double origin, double resolution, std::size_t size)
{
    const double offset = world - origin;
    const double scaled_offset = std::isfinite(offset) ? offset / resolution
                                                       : world / resolution - origin / resolution;
    // A point within the world bounds can round to the upper grid boundary.
    return std::min(std::floor(scaled_offset), static_cast<double>(size - 1));
}

}  // namespace

GridMap::GridMap(std::size_t width, std::size_t height, double resolution,
                 double origin_x, double origin_y, std::vector<CellState> cells)
    : cells_(std::move(cells)), width_(width), height_(height), resolution_(resolution),
      origin_x_(origin_x), origin_y_(origin_y)
{
    if (width_ == 0 || height_ == 0) {
        throw std::invalid_argument("Grid map dimensions must be positive");
    }
    if (width_ > std::numeric_limits<std::size_t>::max() / height_) {
        throw std::invalid_argument("Grid map dimensions overflow the cell count");
    }
    if (!std::isfinite(resolution_) || resolution_ <= 0.0) {
        throw std::invalid_argument("Grid map resolution must be finite and positive");
    }
    if (!std::isfinite(origin_x_) || !std::isfinite(origin_y_)) {
        throw std::invalid_argument("Grid map origin must be finite");
    }
    if (cells_.size() != width_ * height_) {
        throw std::invalid_argument("Grid map cell count must match its dimensions");
    }
    for (const CellState state : cells_) {
        if (state != CellState::Free && state != CellState::Occupied &&
            state != CellState::Unknown) {
            throw std::invalid_argument("Grid map contains an invalid cell state");
        }
    }
}

double GridMap::worldMaxX() const noexcept
{
    return std::fma(static_cast<double>(width_), resolution_, origin_x_);
}

double GridMap::worldMaxY() const noexcept
{
    return std::fma(static_cast<double>(height_), resolution_, origin_y_);
}

bool GridMap::isInside(int x, int y) const noexcept
{
    return x >= 0 && y >= 0 && static_cast<std::size_t>(x) < width_ &&
           static_cast<std::size_t>(y) < height_;
}

std::optional<GridIndex> GridMap::worldToGrid(double x, double y) const noexcept
{
    if (!std::isfinite(x) || !std::isfinite(y) || x < origin_x_ || x >= worldMaxX() ||
        y < origin_y_ || y >= worldMaxY()) {
        return std::nullopt;
    }

    const double grid_x = containingIndex(x, origin_x_, resolution_, width_);
    const double grid_y = containingIndex(y, origin_y_, resolution_, height_);
    constexpr int max_index = std::numeric_limits<int>::max();
    if (grid_x > max_index || grid_y > max_index) {
        return std::nullopt;
    }
    return GridIndex{static_cast<int>(grid_x), static_cast<int>(grid_y)};
}

std::optional<Point2D> GridMap::gridToWorld(int x, int y) const noexcept
{
    if (!isInside(x, y)) {
        return std::nullopt;
    }
    return Point2D{std::fma(static_cast<double>(x) + 0.5, resolution_, origin_x_),
                   std::fma(static_cast<double>(y) + 0.5, resolution_, origin_y_)};
}

CellState GridMap::cell(int x, int y) const
{
    if (!isInside(x, y)) {
        throw std::out_of_range("Grid map cell index is outside the map");
    }
    return cells_.at(static_cast<std::size_t>(y) * width_ + static_cast<std::size_t>(x));
}

}  // namespace hybrid_astar
