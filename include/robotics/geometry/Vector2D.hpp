#pragma once

#include <cmath>
#include <ostream>

namespace robotics::geometry {

struct Vector2D {
    double x{0.0};
    double y{0.0};

    constexpr Vector2D() = default;
    constexpr Vector2D(double x_value, double y_value) : x{x_value}, y{y_value} {}

    [[nodiscard]] double magnitude() const noexcept {
        return std::hypot(x, y);
    }

    [[nodiscard]] double squaredMagnitude() const noexcept {
        return x * x + y * y;
    }

    [[nodiscard]] double distanceTo(const Vector2D& other) const noexcept {
        return std::hypot(other.x - x, other.y - y);
    }

    constexpr Vector2D operator+(const Vector2D& other) const noexcept {
        return {x + other.x, y + other.y};
    }

    constexpr Vector2D operator-(const Vector2D& other) const noexcept {
        return {x - other.x, y - other.y};
    }

    constexpr Vector2D operator*(double scalar) const noexcept {
        return {x * scalar, y * scalar};
    }
};

inline std::ostream& operator<<(std::ostream& os, const Vector2D& vector) {
    os << "(" << vector.x << ", " << vector.y << ")";
    return os;
}

}  // namespace robotics::geometry
