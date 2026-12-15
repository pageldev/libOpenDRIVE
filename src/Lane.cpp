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
#include <iterator>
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

    const Lane& inner_lane = lane_section.id_to_lane.at(next_towards_zero(this->id));

    const std::optional<double> t_inner_brdr_opt = inner_lane.outer_border.evaluate(s_road_clamped);
    require_or_throw(t_inner_brdr_opt.has_value() || inner_lane.id == 0, "lane {} has no outer border at s {}", inner_lane.id, s_road_clamped);
    const double t_inner_brdr = t_inner_brdr_opt.value_or(0.0);
    double       h = 0;

    // OpenDRIVE® Format Specification, Rev. 1.4, 5.3.7.2.1.1 Lane Record:
    // "keep lane on level, .i.e. do not apply superelevation or crossfall"
    if (this->level.value_or(false))
    {
        // compensate crossfall and superelevation to level lane
        const double alpha = road.crossfall.get(s_road_clamped, (this->id > 0));
        const double theta = road.superelevation.evaluate(s_road_clamped).value_or(0.0);
        h = -std::tan(alpha) * std::abs(t_inner_brdr) - std::tan(theta) * (t - t_inner_brdr);
    }
    else
    {
        h = -std::tan(road.crossfall.get(s_road_clamped, (this->id > 0))) * std::abs(t);
    }

    // OpenDRIVE® Format Specification, Rev. 1.4, 5.3.7.2.1.1.9 Lane Height Record:
    // "The surface of a lane may be offset from the plane defined by the reference line and the corresponding elevation and crossfall entries"
    if (!this->s_to_height_offset.empty())
    {
        const auto [h_inner, h_outer] = this->get_height_offset(s_road_clamped);
        const std::optional<double> t_outer_brdr = this->outer_border.evaluate(s_road_clamped);
        require_or_throw(t_outer_brdr.has_value() || this->id == 0, "lane {} has no outer border at s {}", this->id, s_road_clamped);
        const double t_outer_brdr_value = t_outer_brdr.value_or(0.0);
        const double t_norm = (t_outer_brdr_value != t_inner_brdr) ? (t - t_inner_brdr) / (t_outer_brdr_value - t_inner_brdr) : 0.0;
        h += std::clamp(t_norm, 0.0, 1.0) * (h_outer - h_inner) + h_inner;
    }

    return road.get_xyz(s, t, h + h_offset, nullptr, nullptr, nullptr, allow_extrapolate);
}

Vec3D Lane::get_centerline_point(double s, double h_offset, bool allow_extrapolate) const
{
    const LaneSection& lane_section = *get_parent_or_throw<LaneSection>(*this);
    const Lane&        inner_lane = lane_section.id_to_lane.at(next_towards_zero(this->id));

    const std::optional<double> t_inner = inner_lane.outer_border.evaluate(s);
    const std::optional<double> t_outer = this->outer_border.evaluate(s);
    require_or_throw(t_inner.has_value() || inner_lane.id == 0, "lane {} has no outer border at s {}", inner_lane.id, s);
    require_or_throw(t_outer.has_value() || this->id == 0, "lane {} has no outer border at s {}", this->id, s);

    return this->get_surface_pt(s, 0.5 * (t_inner.value_or(0.0) + t_outer.value_or(0.0)), h_offset, allow_extrapolate);
}

Vec2D Lane::get_height_offset(double s) const
{
    const auto next_iter = this->s_to_height_offset.upper_bound(s); // first element > s
    if (next_iter == this->s_to_height_offset.begin())              // no records or s before first <height> record
        return {0.0, 0.0};

    const auto& [s_prev, prev] = *std::prev(next_iter);
    if (next_iter == this->s_to_height_offset.end())
        return {prev.inner, prev.outer};

    const auto& [s_next, next] = *next_iter;
    const double p = (s - s_prev) / (s_next - s_prev);
    return {prev.inner + p * (next.inner - prev.inner), prev.outer + p * (next.outer - prev.outer)};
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
    const LaneSampler      lane_sampler(*this);
    const std::set<double> samples = lane_sampler.get_mesh_s_samples(lane_section.s, lane_section.get_end(), eps);

    Mesh3D mesh;
    for (const double s : samples)
    {
        for (const Lane* edge_lane : {this, &lane_sampler.inner_lane})
        {
            const std::optional<double> t = edge_lane->outer_border.evaluate(s);
            require_or_throw(t.has_value() || edge_lane->id == 0, "lane {} has no outer border at s {}", edge_lane->id, s);
            mesh.vertices.push_back(this->get_surface_pt(s, t.value_or(0.0)));
            mesh.st_coordinates.push_back({s, t.value_or(0.0)});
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
