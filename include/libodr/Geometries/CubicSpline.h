#pragma once
#include <map>
#include <optional>

namespace odr
{

struct CubicPoly // a + b*dx + c*dx^2 + d*dx^3 with dx = x - x_origin
{
    CubicPoly() = default;
    CubicPoly(double a, double b, double c, double d, double x_origin = 0.0);

    double evaluate(double x) const;
    double derivative(double x) const;
    double get_arclen(double x_start, double x_end) const; // arc length of the curve (x, poly(x))
    double get_x_at_arclen(double x_start, double arclen) const;

    void rebase(double x_origin_new);
    void add(const CubicPoly& other);
    void subtract(const CubicPoly& other);
    void negate();
    bool is_zero() const;
    void set_zero();

    double a = 0;
    double b = 0;
    double c = 0;
    double d = 0;
    double x_origin = 0;
};

struct CubicProfile
{
    CubicProfile() = default;

    std::optional<double> evaluate(double s, bool extrapolate_start = true) const;
    std::optional<double> derivative(double s, bool extrapolate_start = true) const;

    std::optional<CubicPoly> get_poly(double s, bool extrapolate_start = true, double* next_s = nullptr) const;

    [[nodiscard]] CubicProfile negate() const;
    [[nodiscard]] CubicProfile add(const CubicProfile& other) const;

    std::map<double, CubicPoly> s_to_poly;
};

} // namespace odr
