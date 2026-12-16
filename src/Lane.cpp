#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/Mesh.h"
#include "libodr/Road.h"
#include "libodr/Sampler.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fmt/format.h>
#include <initializer_list>
#include <set>
#include <utility>

namespace odr
{

HeightOffset::HeightOffset(double s_offset, double inner, double outer) : s_offset(s_offset), inner(inner), outer(outer)
{
    require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
    require_or_throw(!std::isnan(inner), "inner border must not be NaN");
    require_or_throw(!std::isnan(outer), "outer border must not be NaN");
}

LaneMaterial::LaneMaterial(double s_offset, std::optional<std::string> surface, std::optional<double> friction, std::optional<double> roughness) :
    s_offset(s_offset), surface(surface), friction(friction), roughness(roughness)
{
    require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
    require_or_throw(!friction || *friction >= 0, "friction must be greater than or equal to 0");
    require_or_throw(!roughness || *roughness >= 0, "roughness must be greater than or equal to 0");
}

LaneSpeed::LaneSpeed(double s_offset, double max, std::optional<std::string> unit) : s_offset(s_offset), max(max), unit(unit)
{
    require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
    require_or_throw(max >= 0, "max must be greater than or equal to 0 (got {})", max);
}

LaneAccess::LaneAccess(double s_offset, Restriction restriction, std::optional<Rule> rule) : s_offset(s_offset), restriction(restriction), rule(rule)
{
    require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
}

LaneRule::LaneRule(double s_offset, const std::string& value) : s_offset(s_offset), value(value)
{
    require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
}

LaneKey::LaneKey(const std::string& road_id, double lane_section_s, int lane_id) : road_id(road_id), lane_section_s(lane_section_s), lane_id(lane_id)
{
}

std::string LaneKey::to_string() const
{
    return fmt::format("{}/{:.17g}/{}", this->road_id, this->lane_section_s, this->lane_id);
}

Lane::Lane(int id, std::optional<Type> type, std::optional<bool> level) : id(id), type(type), level(level) {}

Vec3D Lane::get_surface_pt(double s, double t, double h_offset, bool allow_extrapolate) const
{
    const LaneSection& lane_section = *get_parent_or_throw<LaneSection>(*this);
    const Road&        road = *get_parent_or_throw<Road>(lane_section);

    const double lane_section_s_end = lane_section.get_end();
    require_or_throw(allow_extrapolate || (s >= lane_section.s && s <= lane_section_s_end),
                     "s must be in lane section range [{}, {}] (got {})",
                     lane_section.s,
                     lane_section_s_end,
                     s);
    const double s_road_clamped = std::min(std::max(s, 0.0), road.length);

    double h = 0;

    // OpenDRIVE v1.8.1, 11.6.4 Excluding lanes from lateral profile:
    // "The elevation of the lane stays on the same height as the outer border of the inner connecting lane."
    if (this->level.value_or(false))
    {
        // cancel superelevation from the closest non-level lane outward, so adjacent level lanes line up
        const double theta = road.superelevation.evaluate(s_road_clamped).value_or(0.0);
        const double t_base = get_inner_non_level_lane(*this).get_border_t(s_road_clamped, true);
        h = -std::tan(theta) * (t - t_base);
    }

    // OpenDRIVE® Format Specification, Rev. 1.4, 5.3.7.2.1.1.9 Lane Height Record:
    // "The surface of a lane may be offset from the plane defined by the reference line and the corresponding elevation and crossfall entries"
    if (!this->s_to_height_offset.empty())
    {
        const auto [h_inner, h_outer] = get_height_offset(*this, s_road_clamped);
        const double t_inner = this->get_border_t(s_road_clamped, false);
        const double t_outer = this->get_border_t(s_road_clamped, true);
        // default to the inner height for zero-width lanes, where t is the same for both borders
        const double t_norm = (t_outer != t_inner) ? (t - t_inner) / (t_outer - t_inner) : 0.0;
        h += std::clamp(t_norm, 0.0, 1.0) * (h_outer - h_inner) + h_inner;
    }

    return road.get_xyz(s, t, h + h_offset, nullptr, nullptr, nullptr, allow_extrapolate);
}

Vec3D Lane::get_border_pt(double s, bool outer) const
{
    const LaneSection& lane_section = *get_parent_or_throw<LaneSection>(*this);
    const Road&        road = *get_parent_or_throw<Road>(lane_section);
    const double       t = this->get_border_t(s, outer);

    const auto [h_inner, h_outer] = get_height_offset(*this, s);
    double h = outer ? h_outer : h_inner;
    if (this->level.value_or(false))
    {
        // cancel superelevation from the closest non-level lane outward, so adjacent level lanes line up
        const double theta = road.superelevation.evaluate(s).value_or(0.0);
        const double t_base = get_inner_non_level_lane(*this).get_border_t(s, true);
        h -= std::tan(theta) * (t - t_base);
    }

    return road.get_xyz(s, t, h);
}

Vec3D Lane::get_centerline_point(double s) const
{
    return mut(0.5, add(this->get_border_pt(s, false), this->get_border_pt(s, true)));
}

double Lane::get_border_t(double s, bool outer) const
{
    const Lane& border_lane = outer ? *this : get_parent_or_throw<LaneSection>(*this)->id_to_lane.at(next_towards_zero(this->id));

    // use t = 0 for lane 0 if the road has no lane offset
    const std::optional<double> t = border_lane.outer_border.evaluate(s);
    require_or_throw(t.has_value() || border_lane.id == 0, "lane {} has no outer border at s {}", border_lane.id, s);
    return t.value_or(0.0);
}

bool Lane::follows_road_direction() const
{
    const LaneSection& lane_section = *get_parent_or_throw<LaneSection>(*this);
    const Road&        road = *get_parent_or_throw<Road>(lane_section);
    const bool         is_rht = road.rule.value_or(Road::TrafficRule::RHT) == Road::TrafficRule::RHT;
    return is_rht ? this->id < 0 : this->id > 0;
}

Mesh3D Lane::get_mesh(double eps, std::vector<uint32_t>* outline_indices) const
{
    const LaneSection&     lane_section = *get_parent_or_throw<LaneSection>(*this);
    const std::set<double> samples = LaneSampler(*this).get_mesh_s_samples(lane_section.s, lane_section.get_end(), eps);

    Mesh3D mesh;
    for (const double s : samples)
    {
        for (const bool outer : {true, false})
        {
            mesh.vertices.push_back(this->get_border_pt(s, outer));
            mesh.st_coordinates.push_back({s, this->get_border_t(s, outer)});
        }
    }

    const bool ccw = this->id < 0;
    for (std::size_t idx = 3; idx < mesh.vertices.size(); idx += 2)
    {
        const std::array<std::size_t, 6> patch = ccw ? std::array<std::size_t, 6>{idx - 3, idx - 1, idx, idx - 3, idx, idx - 2}
                                                     : std::array<std::size_t, 6>{idx - 3, idx, idx - 1, idx - 3, idx - 2, idx};
        mesh.indices.insert(mesh.indices.end(), patch.begin(), patch.end());
    }
    if (outline_indices)
        *outline_indices = get_triangle_strip_outline_indices<uint32_t>(mesh.vertices.size());
    return mesh;
}

} // namespace odr
