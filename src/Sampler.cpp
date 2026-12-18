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
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <stdexcept>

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
    const CubicBounds u = CubicPoly(a[0], b[0], c[0], d[0]).bounds(t_start, t_end);
    const CubicBounds v = CubicPoly(a[1], b[1], c[1], d[1]).bounds(t_start, t_end);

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
    const std::optional<CubicPoly> poly = profile.get_poly(s_mid);
    return poly ? poly->bounds(s_start, s_end) : CubicBounds{};
}

CubicPoly IntervalBounds::get_border_poly(const Lane& lane) const
{
    return lane.outer_border.get_poly(s_mid).value_or(CubicPoly{});
}

DerivativeBounds IntervalBounds::lateral_bounds(const CubicPoly& border, double t_offset) const
{
    CubicBounds bounds = border.bounds(s_start, s_end);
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

double IntervalBounds::lane_error(const Lane& lane, double t_offset, const Lane* inner_lane) const
{
    const auto [h_inner_start, h_outer_start] = get_height_offset(lane, s_start);
    const auto [h_inner_end, h_outer_end] = get_height_offset(lane, s_end);

    // consecutive level lanes measure the t-offset from the outer border of the nearest non-level lane toward the center
    const bool             is_level = lane.level.value_or(false);
    const CubicPoly        base_border = is_level ? get_border_poly(get_inner_non_level_lane(lane)) : CubicPoly{};
    const DerivativeBounds tan_theta = is_level ? tan_bounds(theta) : DerivativeBounds{};

    const auto edge_error = [&](const Lane& border_lane, double h_start, double h_end)
    {
        CubicPoly              border = get_border_poly(border_lane);
        const DerivativeBounds lateral = lateral_bounds(border, t_offset);
        DerivativeBounds       height = linear_bounds(h_start, h_end);
        if (is_level)
        {
            border.subtract(base_border);
            height = sum(height, product(tan_theta, lateral_bounds(border, t_offset)));
        }
        return curve_error(sum(lateral, height)); // e_t and e_h share the same derivative bounds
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

    insert_map_keys_if_in_range(samples, lane.outer_border.s_to_poly, s_start, s_end);
    insert_map_keys_if_in_range(samples, inner_lane.outer_border.s_to_poly, s_start, s_end);
    insert_map_keys_if_in_range(samples, lane.s_to_height_offset, s_start, s_end);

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

    // Road::get_xyz extrapolates linearly beyond the road ends
    const double refinement_start = std::max(s_start, 0.0);
    const double refinement_end = std::min(s_end, road.length);
    if (refinement_start >= refinement_end)
        return {s_start, s_end};

    const double t_slope = (t_end - t_start) / (s_end - s_start);
    const auto   get_t = [&](double s) { return s == s_end ? t_end : t_start + (s - s_start) * t_slope; };

    std::set<double> samples = get_road_mandatory_s_samples(road, refinement_start, refinement_end);
    const auto       error = [&](double interval_start, double interval_end)
    {
        const IntervalBounds interval(road, interval_start, interval_end);
        return interval.curve_error(interval.linear_bounds(get_t(interval_start), get_t(interval_end)));
    };
    refine_samples(samples, eps, "road line", error);
    if (s_start < refinement_start)
        samples.insert(samples.begin(), s_start);
    if (s_end > refinement_end)
        samples.insert(samples.end(), s_end);
    return samples;
}

LaneSampler::LaneSampler(const Lane& lane) :
    lane(lane),
    lane_section(*get_parent_or_throw<LaneSection>(lane)),
    road(*get_parent_or_throw<Road>(lane_section)),
    inner_lane(lane_section.id_to_lane.at(next_towards_zero(lane.id)))
{
}

EdgePoints LaneSampler::edge_points(double s) const
{
    return {lane.get_border_pt(s, false), lane.get_border_pt(s, true)};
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
    return get_lane_mandatory_s_samples(road, lane, inner_lane, s_start, s_end);
}

std::set<double> LaneSampler::get_border_s_samples(double s_start, double s_end, double t_offset, double eps) const
{
    require_or_throw(std::isfinite(t_offset), "t offset must be finite (got {})", t_offset);

    std::set<double> samples = get_mandatory_s_samples(s_start, s_end, eps, "lane border");
    refine_samples(samples, eps, "lane border", [&](double s0, double s1) { return IntervalBounds(road, s0, s1).lane_error(lane, t_offset); });
    return samples;
}

std::set<double> LaneSampler::get_mesh_s_samples(double s_start, double s_end, double eps) const
{
    std::set<double> samples = get_mandatory_s_samples(s_start, s_end, eps, "lane mesh");
    EdgePoints       start = edge_points(s_start);
    for (auto end_iter = std::next(samples.begin()); end_iter != samples.end(); ++end_iter)
    {
        const auto       start_iter = std::prev(end_iter);
        const EdgePoints end = edge_points(*end_iter);

        // sample both sides, skip refinement across jumps
        const double     s_before = std::nextafter(*end_iter, *start_iter);
        const EdgePoints edges_before = edge_points(s_before);
        const bool       jump = std::max(norm(sub(edges_before.inner, end.inner)), norm(sub(edges_before.outer, end.outer))) > std::min(eps, 1e-3);
        const auto       last = jump ? samples.insert(end_iter, s_before) : end_iter;
        if (last != start_iter)
            refine_mesh(samples, start_iter, last, start, jump ? edges_before : end, eps);
        start = end;
    }
    return samples;
}

void LaneSampler::refine_mesh(std::set<double>&          samples,
                              std::set<double>::iterator start_iter,
                              std::set<double>::iterator end_iter,
                              const EdgePoints&          start,
                              const EdgePoints&          end,
                              double                     eps) const
{
    const IntervalBounds interval(road, *start_iter, *end_iter);

    // triangulating a bilinear patch adds at most 1/4 of the twist magnitude to the error
    const double twist = 0.25 * norm(add(sub(start.outer, end.outer), sub(end.inner, start.inner)));
    if (interval.lane_error(lane, 0, &inner_lane) + twist < eps)
        return;

    require_or_throw(interval.s_mid > *start_iter && interval.s_mid < *end_iter, "eps {} is too small to represent lane mesh", eps);
    const auto       mid_iter = samples.insert(end_iter, interval.s_mid);
    const EdgePoints mid = edge_points(*mid_iter);
    refine_mesh(samples, start_iter, mid_iter, start, mid, eps);
    refine_mesh(samples, mid_iter, end_iter, mid, end, eps);
}

} // namespace odr
