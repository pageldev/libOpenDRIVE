#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/Mesh.h"
#include "libodr/Road.h"
#include "libodr/Sampler.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fmt/format.h>
#include <initializer_list>
#include <iterator>
#include <optional>
#include <set>
#include <vector>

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
    const LaneSection& lane_section = get_parent_or_throw<LaneSection>(*this);
    const Road&        road = get_parent_or_throw<Road>(lane_section);

    if (!allow_extrapolate)
    {
        const double lane_section_s_end = lane_section.get_end();
        require_or_throw(s >= lane_section.s && s <= lane_section_s_end,
                         "s must be in lane section range [{}, {}] (got {})",
                         lane_section.s,
                         lane_section_s_end,
                         s);
    }
    const double s_road_clamped = std::min(std::max(s, 0.0), road.length);

    double h;
    if (this->level.value_or(false))
        h = get_lateral_profile_compensation(road, *this, s_road_clamped, t);
    else
        h = road.shape.evaluate(s_road_clamped, t);

    // lane height adds an offset in h to the lateral profile (v1.8.1 §11.6.3)
    if (!this->s_to_height_offset.empty())
    {
        const auto [h_inner, h_outer] = this->get_height_offset(s_road_clamped);
        const double t_inner = this->get_border_t(s_road_clamped, false);
        const double t_outer = this->get_border_t(s_road_clamped, true);
        // default to the outer height for zero-width lanes, where t is the same for both borders
        const double t_norm = (t_outer != t_inner) ? (t - t_inner) / (t_outer - t_inner) : 1.0;
        h += std::clamp(t_norm, 0.0, 1.0) * (h_outer - h_inner) + h_inner;
    }

    return road.get_xyz(s, t, h + h_offset, nullptr, nullptr, nullptr, allow_extrapolate);
}

Vec3D Lane::get_border_pt(double s, bool outer) const
{
    const LaneSection& lane_section = get_parent_or_throw<LaneSection>(*this);
    const Road&        road = get_parent_or_throw<Road>(lane_section);
    const double       t = this->get_border_t(s, outer);

    const auto [h_inner, h_outer] = this->get_height_offset(s);
    const double h = this->level.value_or(false) ? get_lateral_profile_compensation(road, *this, s, t) : road.shape.evaluate(s, t);
    return road.get_xyz(s, t, (outer ? h_outer : h_inner) + h);
}

Vec3D Lane::get_centerline_pt(double s) const
{
    return get_surface_pt(s, 0.5 * (get_border_t(s, false) + get_border_t(s, true)));
}

double Lane::get_border_t(double s, bool outer) const
{
    const Lane& border_lane = outer ? *this : get_parent_or_throw<LaneSection>(*this).id_to_lane.at(next_towards_zero(this->id));

    // widths already extrapolated, lane offset defaults to 0
    const std::optional<double> t = border_lane.outer_border.evaluate(s, false);
    require_or_throw(t.has_value() || border_lane.id == 0, "lane {} has no outer border at s {}", border_lane.id, s);
    return t.value_or(0.0);
}

Vec2D Lane::get_height_offset(double s) const
{
    const auto next_iter = this->s_to_height_offset.upper_bound(s); // first element > s
    if (next_iter == this->s_to_height_offset.begin())              // no records or s before first <height> record
    {
        if (next_iter == this->s_to_height_offset.end())
            return {0.0, 0.0};

        // s before first <height>: ramp up from zero at the lane section start
        const auto& [s_first, first] = *next_iter;
        const double p = std::max(0.0, 1 - (s_first - s) / first.s_offset);
        return {p * first.inner, p * first.outer};
    }

    const auto& [s_prev, prev] = *std::prev(next_iter);
    if (next_iter == this->s_to_height_offset.end())
        return {prev.inner, prev.outer};

    const auto& [s_next, next] = *next_iter;
    const double p = (s - s_prev) / (s_next - s_prev);
    return {prev.inner + p * (next.inner - prev.inner), prev.outer + p * (next.outer - prev.outer)};
}

bool Lane::follows_road_direction() const
{
    const LaneSection& lane_section = get_parent_or_throw<LaneSection>(*this);
    const Road&        road = get_parent_or_throw<Road>(lane_section);
    const bool         is_rht = road.rule.value_or(Road::TrafficRule::RHT) == Road::TrafficRule::RHT;
    return is_rht ? this->id < 0 : this->id > 0;
}

Mesh3D Lane::get_mesh(double eps, std::vector<uint32_t>* outline_indices) const
{
    const LaneSampler  sampler(*this);
    const LaneSection& section = sampler.lane_section;
    std::set<double>   s_samples = sampler.get_mesh_s_samples(section.s, section.get_end(), eps);

    Mesh3D     mesh;
    const auto append_mesh_row = [&](double s)
    {
        const double t_outer = get_border_t(s, true);
        const double t_inner = get_border_t(s, false);
        mesh.vertices.push_back(get_border_pt(s, true));
        mesh.st_coordinates.push_back({s, t_outer});
        for (double t : sampler.get_mesh_t_samples(s, t_outer, t_inner, eps))
        {
            mesh.vertices.push_back(get_surface_pt(s, t));
            mesh.st_coordinates.push_back({s, t});
        }
        mesh.vertices.push_back(get_border_pt(s, false));
        mesh.st_coordinates.push_back({s, t_inner});
    };

    std::vector<uint32_t> row_offs{0};
    append_mesh_row(section.s);
    for (auto s_iter = std::next(s_samples.begin()); s_iter != s_samples.end();)
    {
        const double      s0 = *std::prev(s_iter);
        const double      s1 = *s_iter;
        const uint32_t    first_vert_idx = mesh.vertices.size();
        const std::size_t prev_indices_size = mesh.indices.size();
        append_mesh_row(s1);
        const uint32_t last_vert_idx = mesh.vertices.size() - 1;
        const auto     t = [&](uint32_t idx) { return mesh.st_coordinates[idx][1]; };

        // adjacent representable s values can straddle a height step
        std::optional<LaneMeshBounds> bounds;
        if (sampler.shaped && std::nextafter(s0, s1) < s1)
            bounds.emplace(sampler, s0, s1);

        // join rows from outer to inner, preferring the shorter diagonal in t
        uint32_t   a = row_offs.back();
        uint32_t   b = first_vert_idx;
        const bool borders_fit = !bounds || bounds->interval.lane_error(*this, 0, &sampler.inner_lane) < eps;
        while (borders_fit && (a + 1 < first_vert_idx || b < last_vert_idx))
        {
            const bool advance_b =
                b < last_vert_idx && (a + 1 == first_vert_idx || !sampler.shaped || std::abs(t(a) - t(b + 1)) <= std::abs(t(a + 1) - t(b)));
            const uint32_t c = advance_b ? b + 1 : a + 1;
            if (bounds)
            {
                const auto [t_min, t_max] = std::minmax({t(a), t(b), t(c)});
                if (bounds->triangle_error(t_min, t_max) >= eps)
                    break;
            }
            if (id < 0)
                mesh.indices.insert(mesh.indices.end(), {a, b, c});
            else
                mesh.indices.insert(mesh.indices.end(), {a, c, b});
            (advance_b ? b : a) = c;
        }
        if (a + 1 < first_vert_idx || b < last_vert_idx)
        {
            mesh.indices.resize(prev_indices_size);
            mesh.vertices.resize(first_vert_idx);
            mesh.st_coordinates.resize(first_vert_idx);
            const double s_mid = 0.5 * (s0 + s1);
            require_or_throw(s_mid > s0 && s_mid < s1, "eps {} is too small to represent lane mesh", eps);
            s_iter = s_samples.insert(s_iter, s_mid);
            continue;
        }
        row_offs.push_back(first_vert_idx);
        s_iter++;
    }

    if (outline_indices)
    {
        // vertex indices of row idx are in [row_offs[idx], row_offs[idx + 1])
        row_offs.push_back(mesh.vertices.size());
        std::vector<uint32_t>& indices = *outline_indices;
        indices.clear();
        for (std::size_t idx = 1; idx + 1 < row_offs.size(); idx++)
            indices.insert(indices.end(), {row_offs[idx - 1], row_offs[idx]});
        for (std::size_t idx = 2; idx < row_offs.size(); idx++)
            indices.insert(indices.end(), {row_offs[idx - 1] - 1, row_offs[idx] - 1});
        for (std::size_t idx : {std::size_t(0), row_offs.size() - 2})
            for (uint32_t vert_idx = row_offs[idx]; vert_idx + 1 < row_offs[idx + 1]; vert_idx++)
                indices.insert(indices.end(), {vert_idx, vert_idx + 1});
    }
    return mesh;
}

} // namespace odr
