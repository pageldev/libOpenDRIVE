#pragma once
#include "RoadGeometry.h"
#include "libodr/CubicBezier.hpp"
#include "libodr/Math.hpp"

#include <memory>

namespace odr
{

// deprecated cubic polynomial v(u) = a + b*u + c*u^2 + d*u^3
struct Poly3 : public RoadGeometry
{
    Poly3(double s, double x, double y, double hdg, double length, double a, double b, double c, double d);

    std::unique_ptr<RoadGeometry> clone() const override;

    Vec2D get_xy(double s) const override;
    Vec2D derivative(double s) const override;

    double        a = 0, b = 0, c = 0, d = 0;
    CubicBezier2D cubic_bezier; // curve (u, v(u)) up to arc length 'length'
};

} // namespace odr
