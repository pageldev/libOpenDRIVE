#include "libodr/Road.h"

#include "libodr/Lane.h"
#include "libodr/RefLine.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <optional>
#include <utility>

namespace odr
{

RoadLink::RoadLink(const std::string&          element_id,
                   Type                        element_type,
                   std::optional<ContactPoint> contact_point,
                   std::optional<double>       element_s,
                   std::optional<ElementDir>   element_dir) :
    element_id(element_id), element_type(element_type), contact_point(contact_point), element_s(element_s), element_dir(element_dir)
{
    if (!contact_point)
    {
        require_or_throw(!element_s || (std::isfinite(*element_s) && *element_s >= 0), "elementS must be finite and >= to 0");
        require_or_throw(!element_s || element_dir.has_value(), "elementDir is required when elementS is provided"); // v1.5 §5.3.2.1
    }
    if (element_type == Type::Road)
        require_or_throw(contact_point || element_s, "a road link requires contactPoint or elementS");
}

Speed::Speed(const std::string& max, const std::string& unit) : max(max), unit(unit) {}

ObjectReference::ObjectReference(const std::string&                     id,
                                 double                                 s,
                                 double                                 t,
                                 std::optional<RoadObject::Orientation> orientation,
                                 std::optional<double>                  z_offset,
                                 std::optional<double>                  valid_length) :
    id(id), s(s), t(t), orientation(orientation), z_offset(z_offset), valid_length(valid_length)
{
    require_or_throw(!id.empty(), "id must not be empty");
    require_or_throw(std::isfinite(s), "s must be finite (got {})", s);
    require_or_throw(std::isfinite(t), "t must be finite (got {})", t);
    require_or_throw(!z_offset || std::isfinite(*z_offset), "zOffset must be finite");
    require_or_throw(!valid_length || (std::isfinite(*valid_length) && *valid_length >= 0), "validLength must be finite and >= 0");
}

Bridge::Bridge(const std::string& id, double s, double length, std::optional<Type> type, std::optional<std::string> name) :
    id(id), s(s), length(length), type(type), name(name)
{
    require_or_throw(std::isfinite(s), "s must be finite (got {})", s);
    require_or_throw(std::isfinite(length) && length >= 0, "length must be finite and >= 0 (got {})", length);
}

Tunnel::Tunnel(const std::string&         id,
               double                     s,
               double                     length,
               std::optional<Type>        type,
               std::optional<std::string> name,
               std::optional<double>      lighting,
               std::optional<double>      daylight) :
    id(id), s(s), length(length), type(type), name(name), lighting(lighting), daylight(daylight)
{
    require_or_throw(std::isfinite(s), "s must be finite (got {})", s);
    require_or_throw(std::isfinite(length) && length >= 0, "length must be finite and >= 0 (got {})", length);
}

SignalReference::SignalReference(const std::string& id, double s, double t, RoadObject::Orientation orientation) :
    id(id), s(s), t(t), orientation(orientation)
{
    require_or_throw(!id.empty(), "id must not be empty");
    require_or_throw(std::isfinite(s), "s must be finite (got {})", s);
    require_or_throw(std::isfinite(t), "t must be finite (got {})", t);
}

double ShapeProfile::Slice::evaluate(double t) const
{
    if (!first)
        return 0;

    const double h0 = first->evaluate(t, true).value_or(0);
    if (!second)
        return h0;

    const double h1 = second->evaluate(t, true).value_or(0);
    return h0 + weight * (h1 - h0);
}

bool ShapeProfile::empty() const
{
    return stations.empty();
}

bool ShapeProfile::add(double s, const CubicPoly& poly)
{
    require_or_throw(std::isfinite(s) && s >= 0, "invalid shape s (got {})", s);
    return stations[s].s_to_poly.insert_or_assign(poly.x_origin, poly).second;
}

ShapeProfile::Slice ShapeProfile::get_slice(double s) const
{
    if (stations.empty())
        return {};

    s = std::max(s, stations.begin()->first);       // hold the first shape profile back to the road start
    const auto next_iter = stations.upper_bound(s); // first element > s
    const auto& [s0, profile] = *std::prev(next_iter);
    if (next_iter == stations.end() || s == s0)
        return {&profile};

    // linearly interpolate between shape stations along s (v1.8.1 §10.5.3)
    return {&profile, &next_iter->second, (s - s0) / (next_iter->first - s0)};
}

double ShapeProfile::evaluate(double s, double t) const
{
    return get_slice(s).evaluate(t);
}

Road::Road(const std::string&         id,
           double                     length,
           std::optional<std::string> junction,
           std::optional<TrafficRule> traffic_rule,
           std::optional<std::string> name) :
    id(id), length(length), junction(junction), rule(traffic_rule), name(name), ref_line(length)
{
    require_or_throw(length > 0, "length must be greater than 0 (got {})", length);
}

const LaneSection* Road::get_lane_section(double s, bool prefer_previous_at_boundary) const
{
    if (this->s_to_lane_section.empty())
        return nullptr;

    // at boundary use lower_bound (>= s) for the previous section or upper_bound (> s) for the next section
    auto lane_section_iter = prefer_previous_at_boundary ? this->s_to_lane_section.lower_bound(s) : this->s_to_lane_section.upper_bound(s);
    if (lane_section_iter != this->s_to_lane_section.begin())
        lane_section_iter--;
    return s >= lane_section_iter->first ? &lane_section_iter->second : nullptr;
}

LaneSection* Road::get_lane_section(double s, bool prefer_previous_at_boundary)
{
    return const_cast<LaneSection*>(static_cast<const Road&>(*this).get_lane_section(s, prefer_previous_at_boundary));
}

Vec3D Road::get_xyz(double s, double t, double h, Vec3D* _e_s, Vec3D* _e_t, Vec3D* _e_h, bool allow_extrapolate) const
{
    require_or_throw(allow_extrapolate || (s >= 0 && s <= this->length), "s must be in road range [0, {}] (got {})", this->length, s);
    const double s_clamped = std::min(std::max(s, 0.0), this->length);
    const Vec3D  s_vec = this->ref_line.derivative(s_clamped);
    const Vec3D  e_s = normalize(s_vec);

    const Vec3D e_t_base{-e_s[1], e_s[0], 0.0}; // flat in xy-plane and perpendicular to e_s
    const Vec3D e_h_base = crossProduct(e_s, e_t_base);

    // Rodrigues rotation of e_t_base around e_s by theta; simplified since dot(k,v)=0 and cross(k,v)=e_h_base
    const double theta = this->superelevation.evaluate(s_clamped, true).value_or(0.0);
    const double cos_theta = std::cos(theta);
    const double sin_theta = std::sin(theta);
    const Vec3D  e_t = normalize(Vec3D{cos_theta * e_t_base[0] + sin_theta * e_h_base[0],
                                      cos_theta * e_t_base[1] + sin_theta * e_h_base[1],
                                      cos_theta * e_t_base[2] + sin_theta * e_h_base[2]});

    const Vec3D e_h = normalize(crossProduct(e_s, e_t));
    Vec3D       p0 = this->ref_line.get_xyz(s_clamped);
    if (s != s_clamped) // out of road bounds, linear extrapolate
        p0 = add(p0, mut(s - s_clamped, s_vec));

    const Vec3D xyz{p0[0] + t * e_t[0] + h * e_h[0], p0[1] + t * e_t[1] + h * e_h[1], p0[2] + t * e_t[2] + h * e_h[2]};

    if (_e_s)
        *_e_s = e_s;
    if (_e_t)
        *_e_t = e_t;
    if (_e_h)
        *_e_h = e_h;

    return xyz;
}

Vec3D Road::get_surface_pt(double s, double t, double h_offset, bool allow_extrapolate) const
{
    const double       s_clamped = std::min(std::max(s, 0.0), this->length);
    const LaneSection* lane_section = this->get_lane_section(s_clamped);
    require_or_throw(lane_section != nullptr, "road has no lane section at s {}", s_clamped);
    const int   lane_id = lane_section->get_lane_id(s_clamped, t);
    const Lane& lane = lane_section->id_to_lane.at(lane_id);
    return lane.get_surface_pt(s, t, h_offset, allow_extrapolate);
}

} // namespace odr
