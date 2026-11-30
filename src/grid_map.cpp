#include "hybrid_astar/grid_map.hpp"
#include "grid_coordinates.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace hybrid_astar {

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
    return detail::GridAxis{origin_x_, resolution_, width_}.published(width_);
}

double GridMap::worldMaxY() const noexcept
{
    return detail::GridAxis{origin_y_, resolution_, height_}.published(height_);
}

bool GridMap::isInside(int x, int y) const noexcept
{
    return x >= 0 && y >= 0 && static_cast<std::size_t>(x) < width_ &&
           static_cast<std::size_t>(y) < height_;
}

std::optional<GridIndex> GridMap::worldToGrid(double x, double y) const noexcept
{
    const auto grid_x = detail::GridAxis{origin_x_, resolution_, width_}.containingCell(x);
    const auto grid_y = detail::GridAxis{origin_y_, resolution_, height_}.containingCell(y);
    if (!grid_x || !grid_y) {
        return std::nullopt;
    }
    return GridIndex{*grid_x, *grid_y};
}

std::optional<Point2D> GridMap::gridToWorld(int x, int y) const noexcept
{
    if (!isInside(x, y)) {
        return std::nullopt;
    }
    return Point2D{detail::GridAxis{origin_x_, resolution_, width_}.published(x + 0.5),
                   detail::GridAxis{origin_y_, resolution_, height_}.published(y + 0.5)};
}

CellState GridMap::cell(int x, int y) const
{
    if (!isInside(x, y)) {
        throw std::out_of_range("Grid map cell index is outside the map");
    }
    return cells_.at(static_cast<std::size_t>(y) * width_ + static_cast<std::size_t>(x));
}

}  // namespace hybrid_astar
