#pragma once

#include <cmath>

namespace hybrid_astar {

inline constexpr double kPi = 3.14159265358979323846;

inline bool isFinite(double value) noexcept
{
    return std::isfinite(value);
}

// Wrap radians to [-pi, pi).
inline double normalizeAngle(double angle) noexcept
{
    const double wrapped = std::remainder(angle, 2.0 * kPi);
    return wrapped == kPi ? -kPi : wrapped;
}

// Return the signed rotation from `from` to `to`.
inline double shortestAngleDifference(double to, double from) noexcept
{
    // Reduce both operands before subtraction to avoid overflow for large finite angles.
    return normalizeAngle(normalizeAngle(to) - normalizeAngle(from));
}

}  // namespace hybrid_astar
