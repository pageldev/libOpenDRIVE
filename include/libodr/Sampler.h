#pragma once
#include "libodr/Geometries/CubicSpline.h"
#include "libodr/Math.hpp"

#include <cstddef>
#include <set>
#include <vector>

namespace odr
{

class Road;
struct Lane;
struct LaneSection;
struct LaneSampler;
struct RefLine;
struct RoadGeometry;
struct ShapeProfile;
template<typename T, std::size_t Dim>
struct CubicBezier;

struct DerivativeBounds
{
    double value = 0;
    double d1 = 0;
    double d2 = 0;
};

struct CubicBounds
{
    double min = 0;
    double max = 0;
    double d1_min = 0; // signed
    double d1_max = 0;
    double d1 = 0;
    double d2 = 0;
    double d3 = 0;
    double x_min = 0;
    double x_max = 0;
};

struct GeometryBounds
{
    double position_d1 = 1;
    double position_d2 = 0;
    double speed_lower = 1; // parameter-relative speed; 1 for arc-length geometries (line/arc/spiral)
    double tangent_d1 = 0;  // change in direction and parameter-speed; equals |pos''(s)| for arc-length geometries
    double tangent_d2 = 0;
    double lateral_d1 = 0; // change in lateral direction; equals |pos''(s)| for arc-length geometries
    double lateral_d2 = 0;
    double arclength_error = 0;     // error arc-length lookup p to linear p in meter; always 0 for arc-length geometries
    double frame_mapping_error = 0; // always 0 for arc-length geometries
};

struct ShapeBounds
{
    double h_min = 0;
    double h_max = 0;
    double chord_slope = 0;
    double chord_error = 0;
    double t_split = 0;
};

struct IntervalBounds
{
    // Precondition: no breakpoints inside the interval
    IntervalBounds(const RefLine& ref_line, double s_start, double s_end);
    IntervalBounds(const Road& road, double s_start, double s_end);

    CubicPoly        get_border_poly(const Lane& lane) const;
    DerivativeBounds linear_bounds(double start, double end) const;
    double           curve_error(const DerivativeBounds& offset = {}) const;
    double           lane_error(const Lane& lane, double t_offset, const Lane* inner_lane = nullptr) const;

    const double s_start;
    const double s_end;
    const double s_mid;
    const double length;

private:
    CubicBounds      profile_bounds(const CubicProfile& profile) const;
    DerivativeBounds lateral_bounds(const CubicPoly& border, double t_offset) const;

    const ShapeProfile* shape = nullptr;
    GeometryBounds      geometry;
    CubicBounds         elevation;
    CubicBounds         theta;
    double              ref_line_d1;
    double              ref_line_d2;
    DerivativeBounds    frame{1, 0, 0};
};

struct LaneMeshBounds
{
    LaneMeshBounds(const LaneSampler& sampler, double s_start, double s_end);

    double triangle_error(double t_min, double t_max) const;

    const ShapeProfile& shape;
    IntervalBounds      interval;
    double              frame_t_change;
    double              frame_h_change;
    double              h_min;
    double              h_max;
    double              height_error;
    double              t_error = 0;
};

DerivativeBounds tan_bounds(const CubicBounds& angle);
DerivativeBounds product(const DerivativeBounds& lhs, const DerivativeBounds& rhs);
DerivativeBounds sum(const DerivativeBounds& lhs, const DerivativeBounds& rhs);
DerivativeBounds magnitudes(const CubicBounds& value);

CubicBounds    cubic_bounds(const CubicPoly& poly, double x_start, double x_end);
GeometryBounds cubic_bezier_bounds(const CubicBezier<double, 2>& bezier, double geometry_s, double s_start, double s_end);
GeometryBounds geometry_bounds(const RoadGeometry& geometry, double s_start, double s_end);
ShapeBounds    shape_bounds(const ShapeProfile& shape, double s, double t_min, double t_max);
double         shape_interpolation_error(const ShapeBounds& start, const ShapeBounds& end, double dt, double t_error);

std::set<double> get_ref_line_mandatory_s_samples(const RefLine& ref_line, double s_start, double s_end);
std::set<double> get_road_mandatory_s_samples(const Road& road, double s_start, double s_end);
std::set<double> get_lane_mandatory_s_samples(const Road& road, const Lane& lane, const Lane& inner_lane, double s_start, double s_end);

struct RefLineSampler
{
    explicit RefLineSampler(const RefLine& ref_line);

    std::set<double> get_polyline_s_samples(double s_start, double s_end, double eps) const;

    const RefLine& ref_line;
};

struct RoadSampler
{
    explicit RoadSampler(const Road& road);

    std::set<double> get_polyline_s_samples(double s_start, double t_start, double s_end, double t_end, double eps) const;

    const Road& road;
};

struct LaneSampler
{
    explicit LaneSampler(const Lane& lane);

    std::set<double>    get_mesh_s_samples(double s_start, double s_end, double eps) const;
    std::vector<double> get_mesh_t_samples(double s, double t_outer, double t_inner, double eps) const; // vector bc. order based on lane side
    std::set<double>    get_border_s_samples(double s_start, double s_end, double t_offset, double eps) const;

    const Lane&        lane;
    const LaneSection& lane_section;
    const Road&        road;
    const Lane&        inner_lane;
    const bool         shaped;

private:
    std::set<double> get_mandatory_s_samples(double s_start, double s_end, double eps, const char* name) const;
};

} // namespace odr
