#include "libodr/Sampler.h"

#include "libodr/CubicBezier.hpp"
#include "libodr/Geometries/Arc.h"
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Geometries/Line.h"
#include "libodr/Geometries/ParamPoly3.h"
#include "libodr/Geometries/Poly3.h"
#include "libodr/Geometries/RoadGeometry.h"
#include "libodr/Geometries/Spiral.h"
#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/RefLine.h"
#include "libodr/Road.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <vector>

namespace odr
{

DerivativeBounds tan_bounds(const CubicBounds& angle)
{
    constexpr double infinity = std::numeric_limits<double>::infinity();
    const double     first_pole = 0.5 * M_PI + std::ceil((angle.min - 0.5 * M_PI) / M_PI) * M_PI;
    if (first_pole <= angle.max)
        return {infinity, infinity, infinity};
    const double value = std::max(std::abs(std::tan(angle.min)), std::abs(std::tan(angle.max)));
    const double sec_squared = 1 + value * value;
    return {value, sec_squared * angle.d1, sec_squared * angle.d2 + 2 * sec_squared * value * angle.d1 * angle.d1};
}

DerivativeBounds product(const DerivativeBounds& lhs, const DerivativeBounds& rhs)
{
    return {lhs.value * rhs.value, lhs.d1 * rhs.value + lhs.value * rhs.d1, lhs.d2 * rhs.value + 2 * lhs.d1 * rhs.d1 + lhs.value * rhs.d2};
}

DerivativeBounds sum(const DerivativeBounds& lhs, const DerivativeBounds& rhs)
{
    return {lhs.value + rhs.value, lhs.d1 + rhs.d1, lhs.d2 + rhs.d2};
}

DerivativeBounds magnitudes(const CubicBounds& value)
{
    return {std::max(std::abs(value.min), std::abs(value.max)), value.d1, value.d2};
}

CubicBounds cubic_bounds(const CubicPoly& poly, double x_start, double x_end)
{
    const double a = poly.a, b = poly.b, c = poly.c, d = poly.d;
    CubicBounds  out;

    const double dx_start = x_start - poly.x_origin;
    const double dx_end = x_end - poly.x_origin;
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
            out.x_min = poly.x_origin + dx;
        }
        if (value > out.max)
        {
            out.max = value;
            out.x_max = poly.x_origin + dx;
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

GeometryBounds cubic_bezier_bounds(const CubicBezier2D& bezier, double geometry_s, double s_start, double s_end)
{
    GeometryBounds bounds;

    const double arclen_start = s_start - geometry_s;
    const double arclen_end = s_end - geometry_s;
    const double t_start = bezier.get_t(arclen_start);
    const double t_end = bezier.get_t(arclen_end);
    const double dt_ds = (t_end - t_start) / (s_end - s_start);

    // The difference between the piecewise-linear lookup and its endpoint interpolation is piecewise linear,
    // so its maximum absolute value occurs at a lookup breakpoint.
    double t_mapping_error = 0;
    for (auto breakpoint = bezier.arclen_t.upper_bound(arclen_start); breakpoint != bezier.arclen_t.end() && breakpoint->first < arclen_end;
         ++breakpoint)
    {
        const double t_linear = t_start + (breakpoint->first - arclen_start) * dt_ds;
        t_mapping_error = std::max(t_mapping_error, std::abs(breakpoint->second - t_linear));
    }

    const auto [a, b, c, d] = CubicBezier2D::get_coefficients(bezier.control_points);
    const CubicBounds u = cubic_bounds(CubicPoly(a[0], b[0], c[0], d[0]), t_start, t_end);
    const CubicBounds v = cubic_bounds(CubicPoly(a[1], b[1], c[1], d[1]), t_start, t_end);

    // distance from the origin to the bounding box of (u', v')
    bounds.speed_lower = std::hypot(std::clamp(0.0, u.d1_min, u.d1_max), std::clamp(0.0, v.d1_min, v.d1_max));
    const double position_d1_t = std::hypot(u.d1, v.d1);
    const double position_d2_t = std::hypot(u.d2, v.d2);
    const double position_d3_t = std::hypot(u.d3, v.d3);

    // convert derivative bounds from Bézier parameter t to road coordinate s
    bounds.position_d1 = position_d1_t * dt_ds;
    bounds.position_d2 = position_d2_t * dt_ds * dt_ds;
    bounds.tangent_d1 = position_d2_t * dt_ds;
    bounds.tangent_d2 = position_d3_t * dt_ds * dt_ds;
    bounds.lateral_d1 = bounds.tangent_d1 / bounds.speed_lower;
    bounds.lateral_d2 = bounds.tangent_d2 / bounds.speed_lower + 3 * bounds.lateral_d1 * bounds.lateral_d1;
    bounds.arclength_error = position_d1_t * t_mapping_error;
    if (t_mapping_error > 0)
        bounds.frame_mapping_error = 2 * position_d2_t / bounds.speed_lower * t_mapping_error;
    return bounds;
}

GeometryBounds geometry_bounds(const RoadGeometry& geometry, double s_start, double s_end)
{
    if (dynamic_cast<const Line*>(&geometry))
        return {};

    GeometryBounds bounds;
    if (const Arc* arc = dynamic_cast<const Arc*>(&geometry))
    {
        bounds.position_d2 = bounds.tangent_d1 = bounds.lateral_d1 = std::abs(arc->curvature);
        bounds.tangent_d2 = bounds.lateral_d2 = arc->curvature * arc->curvature;
    }
    else if (const Spiral* spiral = dynamic_cast<const Spiral*>(&geometry))
    {
        bounds.position_d2 = bounds.tangent_d1 = bounds.lateral_d1 = std::max(std::abs(spiral->curv_start), std::abs(spiral->curv_end));
        bounds.tangent_d2 = bounds.lateral_d2 = std::abs(spiral->c_dot) + bounds.lateral_d1 * bounds.lateral_d1;
    }
    else if (const ParamPoly3* param_poly = dynamic_cast<const ParamPoly3*>(&geometry))
        return cubic_bezier_bounds(param_poly->cubic_bezier, geometry.s, s_start, s_end);
    else if (const Poly3* poly = dynamic_cast<const Poly3*>(&geometry))
        return cubic_bezier_bounds(poly->cubic_bezier, geometry.s, s_start, s_end);
    else
        throw std::runtime_error("unsupported reference line geometry");
    return bounds;
}

ShapeBounds shape_bounds(const ShapeProfile& shape, double s, double t_min, double t_max)
{
    const ShapeProfile::Slice slice = shape.get_slice(s);
    if (!slice.first)
        return {};

    const double h0 = slice.evaluate(t_min);
    if (t_min == t_max)
        return {h0, h0};
    const double h1 = slice.evaluate(t_max);
    ShapeBounds  bounds;
    bounds.h_min = std::min(h0, h1);
    bounds.h_max = std::max(h0, h1);
    bounds.chord_slope = (h1 - h0) / (t_max - t_min);
    if (std::nextafter(t_min, t_max) == t_max)
        return bounds; // opposite sides of a step

    // between shape stations, use t breakpoints from both
    double lower = 0;
    double upper = 0;
    double lo = t_min;
    while (lo < t_max)
    {
        double     hi = t_max;
        const auto get_poly_and_limit_hi = [&](const CubicProfile& section)
        {
            double    next_t;
            CubicPoly poly = section.get_poly(lo, true, &next_t).value_or(CubicPoly{});
            hi = std::min(hi, next_t);
            poly.rebase(lo);
            return poly;
        };

        CubicPoly residual = get_poly_and_limit_hi(*slice.first);
        if (slice.second)
        {
            const CubicPoly next = get_poly_and_limit_hi(*slice.second);
            residual.a += slice.weight * (next.a - residual.a);
            residual.b += slice.weight * (next.b - residual.b);
            residual.c += slice.weight * (next.c - residual.c);
            residual.d += slice.weight * (next.d - residual.d);
        }

        // extrema of shape minus chord include peaks between t breakpoints
        residual.a -= h0 + (lo - t_min) * bounds.chord_slope;
        residual.b -= bounds.chord_slope;
        const CubicBounds extrema = cubic_bounds(residual, lo, hi);
        if (std::max(-extrema.min, extrema.max) > std::max(-lower, upper))
            bounds.t_split = -extrema.min > extrema.max ? extrema.x_min : extrema.x_max;
        lower = std::min(lower, extrema.min);
        upper = std::max(upper, extrema.max);
        lo = hi;
    }
    bounds.h_min += lower;
    bounds.h_max += upper;
    // the surface and a triangle vertex can have opposite residuals
    bounds.chord_error = upper - lower;
    bounds.t_split = std::clamp(bounds.t_split, std::nextafter(t_min, t_max), std::nextafter(t_max, t_min));
    return bounds;
}

double shape_interpolation_error(const ShapeBounds& start, const ShapeBounds& end, double dt, double t_error)
{
    // shape is linear in s at fixed t, so the two chords form a bilinear patch
    const double twist = dt * std::abs(end.chord_slope - start.chord_slope);
    return std::max(start.chord_error, end.chord_error) + 0.25 * twist + t_error * std::max(std::abs(start.chord_slope), std::abs(end.chord_slope));
}

IntervalBounds::IntervalBounds(const RefLine& ref_line, double s_start, double s_end) :
    s_start(s_start), s_end(s_end), s_mid(0.5 * (s_start + s_end)), length(s_end - s_start)
{
    const RoadGeometry* geom = ref_line.get_geometry(s_mid);
    require_or_throw(geom != nullptr, "unsupported reference line geometry");
    geometry = geometry_bounds(*geom, s_start, s_end);
    elevation = profile_bounds(ref_line.elevation_profile);
    ref_line_d1 = std::hypot(geometry.position_d1, elevation.d1);
    ref_line_d2 = std::hypot(geometry.position_d2, elevation.d2);
}

IntervalBounds::IntervalBounds(const Road& road, double s_start, double s_end) : IntervalBounds(road.ref_line, s_start, s_end)
{
    if (!road.shape.empty())
        shape = &road.shape;
    theta = profile_bounds(road.superelevation);
    // derivatives of e_s and the unbanked frame in Road::get_xyz
    const double es_d1 = std::hypot(geometry.lateral_d1, elevation.d2);
    const double es_d2 = std::hypot(geometry.lateral_d2, elevation.d3) + 3 * es_d1 * es_d1;
    const double base_d1 = es_d1 + geometry.lateral_d1;
    const double base_d2 = es_d2 + geometry.lateral_d2 + 2 * es_d1 * geometry.lateral_d1;
    frame.d1 = theta.d1 + base_d1;
    frame.d2 = base_d2 + 2 * theta.d1 * base_d1 + theta.d2 + theta.d1 * theta.d1;
}

CubicBounds IntervalBounds::profile_bounds(const CubicProfile& profile) const
{
    const std::optional<CubicPoly> poly = profile.get_poly(s_mid, true);
    return poly ? cubic_bounds(*poly, s_start, s_end) : CubicBounds{};
}

CubicPoly IntervalBounds::get_border_poly(const Lane& lane) const
{
    return lane.border.get_poly(s_mid, false).value_or(CubicPoly{});
}

DerivativeBounds IntervalBounds::lateral_bounds(const CubicPoly& border, double t_offset) const
{
    CubicBounds bounds = cubic_bounds(border, s_start, s_end);
    bounds.min += t_offset;
    bounds.max += t_offset;
    return magnitudes(bounds);
}

DerivativeBounds IntervalBounds::linear_bounds(double start, double end) const
{
    return {std::max(std::abs(start), std::abs(end)), std::abs((end - start) / length), 0};
}

double IntervalBounds::curve_error(const DerivativeBounds& offset) const
{
    const DerivativeBounds displacement = product(offset, frame);
    const double           speed = ref_line_d1 + displacement.d1;
    const double           acceleration = ref_line_d2 + displacement.d2;
    double                 mapping_error = geometry.arclength_error;
    if (geometry.frame_mapping_error > 0)
        mapping_error += offset.value * geometry.frame_mapping_error;

    // A curve is within min(length * max|p'| / 2, length^2 * max|p''| / 8) of its chord.
    return mapping_error + std::min(0.5 * length * speed, 0.125 * length * length * acceleration);
}

LaneMeshBounds::LaneMeshBounds(const LaneSampler& sampler, double s_start, double s_end) :
    shape(sampler.road.shape), interval(sampler.road, s_start, s_end)
{
    Vec3D t0, h0, t1, h1;
    sampler.road.get_xyz(s_start, 0, 0, nullptr, &t0, &h0);
    sampler.road.get_xyz(s_end, 0, 0, nullptr, &t1, &h1);
    frame_t_change = euclDistance(t0, t1);
    frame_h_change = euclDistance(h0, h1);

    // assumes height is linearly interpolated along s and across the lane
    const auto [h_inner_start, h_outer_start] = sampler.lane.get_height_offset(s_start);
    const auto [h_inner_end, h_outer_end] = sampler.lane.get_height_offset(s_end);
    h_min = std::min({h_inner_start, h_outer_start, h_inner_end, h_outer_end});
    h_max = std::max({h_inner_start, h_outer_start, h_inner_end, h_outer_end});
    const double dh_start = h_outer_start - h_inner_start;
    const double dh_end = h_outer_end - h_inner_end;
    height_error = 0.25 * std::abs(dh_end - dh_start);
    if (dh_start == 0 && dh_end == 0)
        return;

    // account for height changes when the lane shifts or changes width
    const CubicPoly inner = interval.get_border_poly(sampler.inner_lane);
    const CubicPoly outer = interval.get_border_poly(sampler.lane);
    const double    d2 = std::max(cubic_bounds(inner, s_start, s_end).d2, cubic_bounds(outer, s_start, s_end).d2);
    CubicPoly       width = outer;
    width.subtract(inner);
    const double      dw = width.evaluate(s_end) - width.evaluate(s_start);
    const double      drift = 0.125 * interval.length * interval.length * d2 + 0.25 * std::abs(dw);
    const CubicBounds width_bounds = cubic_bounds(width, s_start, s_end);
    const double      min_width = std::max(width_bounds.min, -width_bounds.max);
    if (min_width > 0)
        height_error += drift * std::max(std::abs(dh_start), std::abs(dh_end)) / min_width;
    else
        t_error = drift; // at zero width compare points at the same fraction of lane width
}

double LaneMeshBounds::triangle_error(double t_min, double t_max) const
{
    const ShapeBounds start = shape_bounds(shape, interval.s_start, t_min - t_error, t_max + t_error);
    const ShapeBounds end = shape_bounds(shape, interval.s_end, t_min - t_error, t_max + t_error);
    const double      lower = h_min + std::min(start.h_min, end.h_min);
    const double      upper = h_max + std::max(start.h_max, end.h_max);

    // interpolate at fixed (t,h), then bound the twist from the change in the road frame
    const double offset = std::max(std::abs(t_min), std::abs(t_max)) + std::max(std::abs(lower), std::abs(upper));
    const double dt = t_max - t_min;
    const double twist = dt * frame_t_change + (upper - lower) * frame_h_change;
    const double h_error = shape_interpolation_error(start, end, dt, t_error) + height_error;
    return interval.curve_error({offset, 0, 0}) + 0.25 * twist + std::hypot(t_error, h_error);
}

double IntervalBounds::lane_error(const Lane& lane, double t_offset, const Lane* inner_lane) const
{
    const auto [h_inner_start, h_outer_start] = lane.get_height_offset(s_start);
    const auto [h_inner_end, h_outer_end] = lane.get_height_offset(s_end);

    // consecutive level lanes share the same base border
    const bool             is_level = lane.level.value_or(false);
    const CubicPoly        base_border = is_level ? get_border_poly(get_inner_non_level_lane(lane)) : CubicPoly{};
    const DerivativeBounds tan_theta = is_level ? tan_bounds(theta) : DerivativeBounds{};

    const auto edge_error = [&](const Lane& border_lane, double h_start, double h_end)
    {
        CubicPoly              border = get_border_poly(border_lane);
        const DerivativeBounds lateral = lateral_bounds(border, t_offset);
        double                 shape_bound = 0;
        if (shape)
        {
            CubicPoly shape_border = is_level ? base_border : border;
            if (!is_level)
                shape_border.a += t_offset;
            h_start += shape->evaluate(s_start, shape_border.evaluate(s_start));
            h_end += shape->evaluate(s_end, shape_border.evaluate(s_end));
            const CubicBounds t = cubic_bounds(shape_border, s_start, s_end);
            const ShapeBounds start = shape_bounds(*shape, s_start, t.min, t.max);
            const ShapeBounds end = shape_bounds(*shape, s_end, t.min, t.max);
            shape_bound = shape_interpolation_error(start, end, t.max - t.min, 0.125 * length * length * t.d2);
        }
        DerivativeBounds height = linear_bounds(h_start, h_end);
        if (is_level)
        {
            // match lateral profile compensation, keep borders at same height before <height> offsets
            border.subtract(base_border);
            height = sum(height, product(tan_theta, lateral_bounds(border, t_offset)));
        }
        return curve_error(sum(lateral, height)) + shape_bound; // e_t and e_h share the same derivative bounds
    };

    const double outer_error = edge_error(lane, h_outer_start, h_outer_end); // road marks only need the outer border
    return inner_lane ? std::max(outer_error, edge_error(*inner_lane, h_inner_start, h_inner_end)) : outer_error;
}

std::set<double> get_ref_line_mandatory_s_samples(const RefLine& ref_line, double s_start, double s_end)
{
    std::set<double> samples{s_start, s_end};

    insert_map_keys_if_in_range(samples, ref_line.s_to_geometry, s_start, s_end);
    insert_map_keys_if_in_range(samples, ref_line.elevation_profile.s_to_poly, s_start, s_end);

    return samples;
}

std::set<double> get_road_mandatory_s_samples(const Road& road, double s_start, double s_end)
{
    std::set<double> samples = get_ref_line_mandatory_s_samples(road.ref_line, s_start, s_end);

    if (s_start < 0.0 && s_end > 0.0)
        samples.insert(0.0);
    if (s_start < road.length && s_end > road.length)
        samples.insert(road.length);

    insert_map_keys_if_in_range(samples, road.superelevation.s_to_poly, s_start, s_end);

    return samples;
}

std::set<double> get_lane_mandatory_s_samples(const Road& road, const Lane& lane, const Lane& inner_lane, double s_start, double s_end)
{
    std::set<double> samples = get_road_mandatory_s_samples(road, s_start, s_end);

    insert_map_keys_if_in_range(samples, lane.border.s_to_poly, s_start, s_end);
    insert_map_keys_if_in_range(samples, inner_lane.border.s_to_poly, s_start, s_end);
    insert_map_keys_if_in_range(samples, lane.s_to_height_offset, s_start, s_end);
    if (!road.shape.empty())
    {
        if (lane.level.value_or(false))
            insert_map_keys_if_in_range(samples, get_inner_non_level_lane(lane).border.s_to_poly, s_start, s_end);
        insert_map_keys_if_in_range(samples, road.shape.stations, s_start, s_end);
    }

    return samples;
}

RefLineSampler::RefLineSampler(const RefLine& ref_line) : ref_line(ref_line) {}

std::set<double> RefLineSampler::get_polyline_s_samples(double s_start, double s_end, double eps) const
{
    require_or_throw(std::isfinite(eps) && eps > 0, "eps must be finite and greater than 0 (got {})", eps);
    require_or_throw(std::isfinite(s_start) && std::isfinite(s_end) && s_start < s_end, "invalid reference line range [{}, {}]", s_start, s_end);

    std::set<double> samples = get_ref_line_mandatory_s_samples(ref_line, s_start, s_end);
    refine_samples(samples, eps, "reference line", [&](double s0, double s1) { return IntervalBounds(ref_line, s0, s1).curve_error(); });
    return samples;
}

RoadSampler::RoadSampler(const Road& road) : road(road) {}

std::set<double> RoadSampler::get_polyline_s_samples(double s_start, double t_start, double s_end, double t_end, double eps) const
{
    require_or_throw(std::isfinite(eps) && eps > 0, "eps must be finite and greater than 0 (got {})", eps);
    require_or_throw(std::isfinite(t_start) && std::isfinite(t_end), "invalid t-range [{}, {}]", t_start, t_end);
    require_or_throw(std::isfinite(s_start) && std::isfinite(s_end) && s_start < s_end, "invalid s-range [{}, {}]", s_start, s_end);

    const double s_start_clamped = std::max(s_start, 0.0);
    const double s_end_clamped = std::min(s_end, road.length);
    if (s_start_clamped >= s_end_clamped) // object can lie entirely beyond road
        return {s_start, s_end};

    const double t_slope = (t_end - t_start) / (s_end - s_start);
    const auto   get_t = [&](double s) { return s == s_end ? t_end : t_start + (s - s_start) * t_slope; };

    std::set<double> samples = get_road_mandatory_s_samples(road, s_start_clamped, s_end_clamped);
    const auto       error = [&](double interval_start, double interval_end)
    {
        const IntervalBounds interval(road, interval_start, interval_end);
        return interval.curve_error(interval.linear_bounds(get_t(interval_start), get_t(interval_end)));
    };
    refine_samples(samples, eps, "road line", error);
    if (s_start < s_start_clamped)
        samples.insert(samples.begin(), s_start);
    if (s_end > s_end_clamped)
        samples.insert(samples.end(), s_end);
    return samples;
}

LaneSampler::LaneSampler(const Lane& lane) :
    lane(lane),
    lane_section(get_parent_or_throw<LaneSection>(lane)),
    road(get_parent_or_throw<Road>(lane_section)),
    inner_lane(lane_section.id_to_lane.at(next_towards_zero(lane.id))),
    shaped(!road.shape.empty() && !lane.level.value_or(false))
{
}

std::set<double> LaneSampler::get_mandatory_s_samples(double s_start, double s_end, double eps, const char* name) const
{
    require_or_throw(std::isfinite(eps) && eps > 0, "eps must be finite and greater than 0 (got {})", eps);
    require_or_throw(std::isfinite(s_start) && std::isfinite(s_end) && s_start < s_end, "invalid {} range [{}, {}]", name, s_start, s_end);

    const double lane_section_end = lane_section.get_end();
    require_or_throw(s_start >= lane_section.s && s_end <= lane_section_end,
                     "{} range [{}, {}] must be within lane section range [{}, {}]",
                     name,
                     s_start,
                     s_end,
                     lane_section.s,
                     lane_section_end);

    std::set<double> s_samples = get_lane_mandatory_s_samples(road, lane, inner_lane, s_start, s_end);

    // sample both sides of jumps at mandatory breakpoints
    const double jump_threshold = std::min(eps, 1e-3);
    for (auto iter = std::next(s_samples.begin()); iter != s_samples.end(); ++iter)
    {
        const double before = std::nextafter(*iter, s_start);
        if (euclDistance(lane.get_border_pt(before, false), lane.get_border_pt(*iter, false)) > jump_threshold ||
            euclDistance(lane.get_border_pt(before, true), lane.get_border_pt(*iter, true)) > jump_threshold)
            s_samples.insert(iter, before);
    }

    return s_samples;
}

std::set<double> LaneSampler::get_border_s_samples(double s_start, double s_end, double t_offset, double eps) const
{
    require_or_throw(std::isfinite(t_offset), "t offset must be finite (got {})", t_offset);

    std::set<double> samples = get_mandatory_s_samples(s_start, s_end, eps, "lane border");

    const auto border_error = [&](double s0, double s1)
    {
        if (std::nextafter(s0, s1) == s1)
            return 0.0;
        return IntervalBounds(road, s0, s1).lane_error(lane, t_offset);
    };
    refine_samples(samples, eps, "lane border", border_error);
    return samples;
}

std::vector<double> LaneSampler::get_mesh_t_samples(double s, double t_outer, double t_inner, double eps) const
{
    if (!shaped || is_zero(t_outer - t_inner))
        return {};

    std::vector<double> t_samples;
    double              t0 = t_outer;
    std::size_t         idx = 0;
    while (t0 != t_inner)
    {
        const double t1 = idx < t_samples.size() ? t_samples[idx] : t_inner;
        const auto [a, b] = std::minmax(t0, t1);
        const ShapeBounds bounds = shape_bounds(road.shape, s, a, b);
        // reserve half the tolerance for the error between rows
        if (bounds.chord_error <= 0.5 * eps)
        {
            t0 = t1;
            idx++;
        }
        else
            t_samples.insert(t_samples.begin() + idx, bounds.t_split);
    }
    return t_samples;
}

std::set<double> LaneSampler::get_mesh_s_samples(double s_start, double s_end, double eps) const
{
    std::set<double> s_samples = get_mandatory_s_samples(s_start, s_end, eps, "lane mesh");

    const auto span = [&](double s) { return sub(lane.get_border_pt(s, true), lane.get_border_pt(s, false)); };
    Vec3D      start_span = shaped ? Vec3D{} : span(s_start);
    const auto mesh_error = [&](double s0, double s1)
    {
        if (std::nextafter(s0, s1) == s1)
        {
            if (!shaped)
                start_span = span(s1);
            return 0.0;
        }

        const double error = IntervalBounds(road, s0, s1).lane_error(lane, 0, &inner_lane);
        if (shaped || error >= eps) // Lane::get_mesh bounds the triangles for shaped lanes
            return error;

        const Vec3D  end_span = span(s1);
        const double a = norm(start_span);
        const double b = norm(end_span);
        double       twist_error = 0;
        if (a > 0 && b > 0)
        {
            // At fraction x along the lane, the diagonal splits the mesh cross-section into lengths p = (1-x)*a and q = x*b.
            // Its distance to the point p/(p+q) across the chord is p*q/(p+q) times the direction change, with p*q/(p+q) <= sqrt(a*b)/4.
            const Vec3D start_dir = mut(1.0 / a, start_span);
            const Vec3D end_dir = mut(1.0 / b, end_span);
            twist_error = 0.25 * std::sqrt(a * b) * euclDistance(start_dir, end_dir);
        }
        const double total = error + twist_error;
        if (total < eps)
            start_span = end_span;
        return total;
    };
    refine_samples(s_samples, eps, "lane mesh", mesh_error);
    return s_samples;
}

} // namespace odr
