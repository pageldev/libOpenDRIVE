#include "libodr/Geometries/Poly3.h"
#include "libodr/CubicBezier.hpp"
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Geometries/RoadGeometry.h"
#include "libodr/Math.hpp"
#include "libodr/Utils.hpp"

#include <cmath>

namespace odr
{

Poly3::Poly3(double s, double x, double y, double hdg, double length, double a, double b, double c, double d) :
    RoadGeometry(s, x, y, hdg, length), a(a), b(b), c(c), d(d)
{
    require_or_throw(!std::isnan(a), "a must not be NaN");
    require_or_throw(!std::isnan(b), "b must not be NaN");
    require_or_throw(!std::isnan(c), "c must not be NaN");
    require_or_throw(!std::isnan(d), "d must not be NaN");

    // length is the arc length, so the curve (u, v(u)) ends at u_end <= length
    const double u_end = CubicPoly(a, b, c, d).get_x_at_arclen(0, length);
    this->cubic_bezier =
        CubicBezier2D(CubicBezier2D::get_control_points({{{0, a}, {u_end, b * u_end}, {0, c * u_end * u_end}, {0, d * u_end * u_end * u_end}}}));
    this->cubic_bezier.arclen_t[length] = 1.0;
    this->cubic_bezier.valid_length = length;
}

std::unique_ptr<RoadGeometry> Poly3::clone() const
{
    return std::make_unique<Poly3>(*this);
}

Vec2D Poly3::get_xy(double s) const
{
    const double t = this->cubic_bezier.get_t(s - this->s);
    const Vec2D  pt = this->cubic_bezier.evaluate(t);

    const double cos_hdg = std::cos(hdg);
    const double sin_hdg = std::sin(hdg);
    const double x_t = (cos_hdg * pt[0]) - (sin_hdg * pt[1]) + x;
    const double y_t = (sin_hdg * pt[0]) + (cos_hdg * pt[1]) + y;

    return Vec2D{x_t, y_t};
}

Vec2D Poly3::derivative(double s) const
{
    const double t = this->cubic_bezier.get_t(s - this->s);
    const Vec2D  dxy = normalize(this->cubic_bezier.derivative(t));

    const double h1 = std::cos(hdg);
    const double h2 = std::sin(hdg);
    const double dx = h1 * dxy[0] - h2 * dxy[1];
    const double dy = h2 * dxy[0] + h1 * dxy[1];

    return {{dx, dy}};
}

} // namespace odr
