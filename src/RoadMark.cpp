#include "libodr/RoadMark.h"
#include "libodr/Lane.h"
#include "libodr/LaneSection.h"
#include "libodr/Sampler.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <set>

namespace odr
{

RoadMarkLine::RoadMarkLine(double                         s_offset,
                           double                         t_offset,
                           double                         length,
                           std::optional<double>          width,
                           std::optional<double>          space,
                           std::optional<RoadMark::Color> color,
                           std::optional<Rule>            rule) :
    s_offset(s_offset), t_offset(t_offset), length(length), width(width), space(space), color(color), rule(rule)
{
    require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
    require_or_throw(!std::isnan(t_offset), "tOffset must not be NaN");
    require_or_throw(length >= 0, "length must be greater than or equal to 0 (got {})", length);
    require_or_throw(!width || width > 0, "width must be greater than 0");
    require_or_throw(!space || space >= 0, "space must be greater than or equal to 0");
}

RoadMarkType::RoadMarkType(const std::string& name, std::optional<double> width) : name(name), width(width)
{
    require_or_throw(!width || width > 0, "width must be greater than 0");
}

RoadMark::RoadMark(double                     s_offset,
                   std::optional<Color>       color,
                   std::optional<Type>        type,
                   std::optional<double>      width,
                   std::optional<double>      height,
                   std::optional<Weight>      weight,
                   std::optional<std::string> material,
                   std::optional<LaneChange>  lane_change) :
    s_offset(s_offset), color(color), type(type), width(width), height(height), weight(weight), material(material), lane_change(lane_change)
{
    require_or_throw(s_offset >= 0, "sOffset must be greater than or equal to 0 (got {})", s_offset);
    require_or_throw(!width || width >= 0, "width must be greater than or equal to 0");
    require_or_throw(!height || height > 0, "height must be greater than 0");
}

Mesh3D RoadMarkLine::get_mesh(double eps, bool enforce_road_bounds) const
{
    const RoadMarkType& type_elem = *get_parent_or_throw<RoadMarkType>(*this);
    const RoadMark&     roadmark = *get_parent_or_throw<RoadMark>(type_elem);

    double default_width = roadmark.width.value_or(roadmark.weight == RoadMark::Weight::Bold ? RoadMark::BoldWidth : RoadMark::StandardWidth);
    if (type_elem.lines.size() == 1) // v1.8.1 §11.8.1: "sum of all width of <line> elements and spaces in between"
        default_width = type_elem.width.value_or(default_width);

    return roadmark.get_line_mesh(
        this->s_offset, this->t_offset, this->length, this->width.value_or(default_width), this->space.value_or(0), eps, enforce_road_bounds);
}

Mesh3D RoadMark::get_line_mesh(double s_offs, double t_offs, double length, double width, double space, double eps, bool enforce_road_bounds) const
{
    const Lane&        lane = *get_parent_or_throw<Lane>(*this);
    const LaneSection& lane_section = *get_parent_or_throw<LaneSection>(lane);
    const double       s_start = lane_section.s + this->s_offset;

    // OpenDRIVE Format Specification, Rev. 1.8.1, 11.8 Road markings:
    // "The <roadMark> elements of a lane shall remain valid until another <roadMark> element starts or the lane section ends."
    const auto   next_roadmark = lane.s_to_road_mark.upper_bound(s_start);
    const bool   is_last = next_roadmark == lane.s_to_road_mark.end();
    const double s_end = is_last ? lane_section.get_end() : std::min(next_roadmark->first, lane_section.get_end());
    if (s_start >= s_end || is_zero(length) || is_zero(width))
        return {};

    const double h_offset = this->height.value_or(0);

    Mesh3D out_mesh;
    for (double s_single_mark = s_start + s_offs; s_single_mark < s_end; s_single_mark += (length + space))
    {
        const double           s_end_single_mark = is_zero(space) ? s_end : std::min(s_end, s_single_mark + length);
        const std::size_t      idx_start = out_mesh.vertices.size();
        const std::set<double> s_samples = LaneSampler(lane).get_border_s_samples(s_single_mark, s_end_single_mark, t_offs, eps);
        for (const double s : s_samples)
        {
            const std::optional<double> t_lane_outer_border = lane.outer_border.evaluate(s);
            require_or_throw(t_lane_outer_border.has_value() || lane.id == 0, "lane {} has no outer border at s {}", lane.id, s);
            const double t_edge_a = t_lane_outer_border.value_or(0.0) + width * 0.5 + t_offs;
            out_mesh.vertices.push_back(lane.get_surface_pt(s, t_edge_a, h_offset, !enforce_road_bounds));
            out_mesh.st_coordinates.push_back({s, t_edge_a});
            out_mesh.uv_coordinates.push_back({s, t_edge_a});

            const double t_edge_b = t_edge_a - width;
            out_mesh.vertices.push_back(lane.get_surface_pt(s, t_edge_b, h_offset, !enforce_road_bounds));
            out_mesh.st_coordinates.push_back({s, t_edge_b});
            out_mesh.uv_coordinates.push_back({s, t_edge_b});
        }

        for (std::size_t idx = idx_start + 3; idx < out_mesh.vertices.size(); idx += 2)
        {
            const std::array<std::size_t, 6> indices_patch = {idx - 3, idx, idx - 1, idx - 3, idx - 2, idx};
            out_mesh.indices.insert(out_mesh.indices.end(), indices_patch.begin(), indices_patch.end());
        }

        if (is_zero(space))
            break;
    }

    return out_mesh;
}

Mesh3D RoadMark::get_mesh(double eps, bool enforce_road_bounds) const
{
    Mesh3D out_mesh;
    if (this->type_elem && !this->type_elem->lines.empty())
    {
        for (const RoadMarkLine& line : this->type_elem->lines)
            out_mesh.add_mesh(line.get_mesh(eps, enforce_road_bounds));
        return out_mesh;
    }

    const double width = this->width.value_or(this->weight == Weight::Bold ? BoldWidth : StandardWidth);
    if (!this->type)
        return {};

    const auto get_solid_or_broken_mesh = [&](bool broken, double t_offset)
    {
        return broken ? this->get_line_mesh(0, t_offset, 4, width, 8, eps, enforce_road_bounds) // RAL 2012: 4m dashes, 8m gap for EKL2
                      : this->get_line_mesh(0, t_offset, 1, width, 0, eps, enforce_road_bounds);
    };

    switch (*this->type)
    {
    case Type::None:
    case Type::Solid:
        return get_solid_or_broken_mesh(false, 0);
    case Type::Broken:
        return get_solid_or_broken_mesh(true, 0);
    case Type::SolidSolid:
    case Type::SolidBroken:
    case Type::BrokenSolid:
    case Type::BrokenBroken:
    {
        const Lane&  lane = *get_parent_or_throw<Lane>(*this);
        const double inner_t_offset = (lane.id > 0 ? -1 : 1) * (width + StandardWidth) * 0.5; // separate parallel lines by StandardWidth gap
        out_mesh.add_mesh(get_solid_or_broken_mesh(this->type == Type::BrokenSolid || this->type == Type::BrokenBroken, inner_t_offset));
        out_mesh.add_mesh(get_solid_or_broken_mesh(this->type == Type::SolidBroken || this->type == Type::BrokenBroken, -inner_t_offset));
        return out_mesh;
    }
    case Type::BottsDots:
        return this->get_line_mesh(0, 0, width, width, 1, eps, enforce_road_bounds); // approximate with square patches with 1m gap
    case Type::Grass:
    case Type::Curb:
    case Type::Custom:
    case Type::Edge:
        return {};
    }
    return {};
}

} // namespace odr
