#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace odr
{

CubicPoly::CubicPoly(double a, double b, double c, double d, double x_origin) : a(a), b(b), c(c), d(d), x_origin(x_origin)
{
    require_or_throw(std::isfinite(a), "a must not be NaN");
    require_or_throw(std::isfinite(b), "b must not be NaN");
    require_or_throw(std::isfinite(c), "c must not be NaN");
    require_or_throw(std::isfinite(d), "d must not be NaN");
    require_or_throw(std::isfinite(x_origin), "x origin must not be NaN");
}

double CubicPoly::evaluate(double x) const
{
    const double dx = x - x_origin;
    return a + dx * (b + dx * (c + dx * d));
}

double CubicPoly::derivative(double x) const
{
    const double dx = x - x_origin;
    return b + dx * (2 * c + 3 * dx * d);
}

CubicBounds CubicPoly::bounds(double x_start, double x_end) const
{
    CubicBounds out;

    const double dx_start = x_start - x_origin;
    const double dx_end = x_end - x_origin;
    const auto   evaluate_local = [&](double dx) { return a + dx * (b + dx * (c + dx * d)); };
    const auto   derivative_local = [&](double dx) { return b + dx * (2 * c + 3 * dx * d); };

    out.min = out.max = evaluate_local(dx_start);
    out.x_min = out.x_max = x_start;
    const auto include = [&](double dx)
    {
        if (dx <= dx_start || dx > dx_end)
            return;
        const double value = evaluate_local(dx);
        if (value < out.min)
        {
            out.min = value;
            out.x_min = x_origin + dx;
        }
        if (value > out.max)
        {
            out.max = value;
            out.x_max = x_origin + dx;
        }
    };
    include(dx_end);

    if (d != 0) // quadratic derivative
    {
        const double discriminant = c * c - 3 * b * d;
        if (discriminant >= 0) // internal extrema may exceed the endpoint bounds
        {
            // avoid cancellation in the smaller root when the cubic is nearly quadratic
            const double q = -c - std::copysign(std::sqrt(discriminant), c);
            include(q / (3 * d));
            if (q != 0)
                include(b / q);
        }
    }
    else if (c != 0) // d == 0, c != 0 -> linear derivative
        include(-b / (2 * c));

    out.d1_min = std::min(derivative_local(dx_start), derivative_local(dx_end));
    out.d1_max = std::max(derivative_local(dx_start), derivative_local(dx_end));
    if (d != 0)
    {
        const double dx = -c / (3 * d);
        if (dx > dx_start && dx < dx_end)
        {
            const double value = derivative_local(dx);
            out.d1_min = std::min(out.d1_min, value);
            out.d1_max = std::max(out.d1_max, value);
        }
    }

    out.d1 = std::max(std::abs(out.d1_min), std::abs(out.d1_max));
    out.d2 = std::max(std::abs(2 * c + 6 * d * dx_start), std::abs(2 * c + 6 * d * dx_end));
    out.d3 = std::abs(6 * d);

    return out;
}

double CubicPoly::get_arclen(double x_start, double x_end) const
{
    // composite 3-point Gauss-Legendre quadrature
    constexpr int num_segments = 64;
    const double  h = (x_end - x_start) / num_segments;
    const double  node_offset = 0.5 * h * std::sqrt(0.6);
    double        result = 0;
    for (int idx = 0; idx < num_segments; idx++)
    {
        const double mid = x_start + (idx + 0.5) * h;
        result += 5 * std::hypot(1.0, derivative(mid - node_offset)) + 8 * std::hypot(1.0, derivative(mid)) +
                  5 * std::hypot(1.0, derivative(mid + node_offset));
    }
    return result * h / 18;
}

double CubicPoly::get_x_at_arclen(double x_start, double arclen) const
{
    double x_min = x_start;
    double x_max = x_start + arclen;
    for (int iteration = 0; iteration < 64; iteration++)
    {
        const double x_mid = 0.5 * (x_min + x_max);
        (get_arclen(x_start, x_mid) < arclen ? x_min : x_max) = x_mid;
    }
    return 0.5 * (x_min + x_max);
}

void CubicPoly::rebase(double x_origin_new)
{
    a = evaluate(x_origin_new);
    b = derivative(x_origin_new);
    c += 3 * (x_origin_new - x_origin) * d;
    x_origin = x_origin_new;
}

void CubicPoly::add(const CubicPoly& other)
{
    const double new_origin = std::max(x_origin, other.x_origin);
    rebase(new_origin);
    CubicPoly other_rebased = other;
    other_rebased.rebase(new_origin);

    a += other_rebased.a;
    b += other_rebased.b;
    c += other_rebased.c;
    d += other_rebased.d;
}

void CubicPoly::subtract(const CubicPoly& other)
{
    const double new_origin = std::max(x_origin, other.x_origin);
    rebase(new_origin);
    CubicPoly other_rebased = other;
    other_rebased.rebase(new_origin);

    a -= other_rebased.a;
    b -= other_rebased.b;
    c -= other_rebased.c;
    d -= other_rebased.d;
}

void CubicPoly::negate()
{
    a = -a;
    b = -b;
    c = -c;
    d = -d;
}

bool CubicPoly::is_zero() const
{
    return (a == 0) && (b == 0) && (c == 0) && (d == 0);
}

void CubicPoly::set_zero()
{
    a = 0;
    b = 0;
    c = 0;
    d = 0;
}

std::optional<double> CubicProfile::evaluate(double s, bool extrapolate_start) const
{
    const std::optional<CubicPoly>& poly = this->get_poly(s, extrapolate_start);
    if (!poly)
        return std::nullopt;
    return poly->evaluate(s);
}

std::optional<double> CubicProfile::derivative(double s, bool extrapolate_start) const
{
    const std::optional<CubicPoly>& poly = this->get_poly(s, extrapolate_start);
    if (!poly)
        return std::nullopt;
    return poly->derivative(s);
}

CubicProfile CubicProfile::negate() const
{
    CubicProfile negated = *this;
    for (auto& s_poly : negated.s_to_poly)
        s_poly.second.negate();
    return negated;
}

CubicProfile CubicProfile::add(const CubicProfile& other) const
{
    if (other.s_to_poly.empty())
        return *this;
    if (this->s_to_poly.empty())
        return other;

    CubicProfile     out;
    const CubicPoly* lhs = nullptr;
    const CubicPoly* rhs = nullptr;

    auto left_iter = s_to_poly.begin();
    auto right_iter = other.s_to_poly.begin();
    while (left_iter != s_to_poly.end() || right_iter != other.s_to_poly.end())
    {
        const bool   take_left = right_iter == other.s_to_poly.end() || (left_iter != s_to_poly.end() && left_iter->first <= right_iter->first);
        const double s = take_left ? left_iter->first : right_iter->first;
        if (left_iter != s_to_poly.end() && left_iter->first == s)
            lhs = &(left_iter++)->second;
        if (right_iter != other.s_to_poly.end() && right_iter->first == s)
            rhs = &(right_iter++)->second;

        CubicPoly poly = lhs ? *lhs : *rhs;
        if (lhs && rhs)
            poly.add(*rhs);
        out.s_to_poly.emplace_hint(out.s_to_poly.end(), s, poly);
    }
    return out;
}

std::optional<CubicPoly> CubicProfile::get_poly(double s, bool extrapolate_start) const
{
    if (this->s_to_poly.empty())
        return std::nullopt;

    auto target_poly_iter = this->s_to_poly.upper_bound(s); // first element > s
    if (target_poly_iter != this->s_to_poly.begin())
        target_poly_iter--;
    else if (!extrapolate_start)
        return std::nullopt;
    return target_poly_iter->second;
}

} // namespace odr
