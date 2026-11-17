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

Mesh3D RoadMark::get_mesh(double eps, bool enforce_road_bounds) const
{
    const Lane&        lane = *get_parent_or_throw<Lane>(*this);
    const LaneSection& lane_section = *get_parent_or_throw<LaneSection>(lane);
    const double       s_start = lane_section.s + this->s_offset;

    // OpenDRIVE Format Specification, Rev. 1.8.1, 11.8 Road markings:
    // "The <roadMark> elements of a lane shall remain valid until another <roadMark> element starts or the lane section ends."
    const auto   next_roadmark = lane.s_to_road_mark.upper_bound(s_start);
    const bool   is_last = next_roadmark == lane.s_to_road_mark.end();
    const double s_end = is_last ? lane_section.get_end() : std::min(next_roadmark->first, lane_section.get_end());
    if (s_start >= s_end)
        return {};

    Mesh3D out_mesh;

    const auto add_single_mark = [&](double s_start, double s_end, double t_offset, double width)
    {
        if (is_zero(width))
            return;

        const double           h_offset = this->height.value_or(0);
        const std::size_t      idx_start = out_mesh.vertices.size();
        const std::set<double> s_samples = LaneSampler(lane).get_border_s_samples(s_start, s_end, t_offset, eps);
        for (const double s : s_samples)
        {
            const std::optional<double> t_lane_outer_border = lane.outer_border.evaluate(s);
            require_or_throw(t_lane_outer_border.has_value() || lane.id == 0, "lane {} has no outer border at s {}", lane.id, s);
            const double t_edge_a = t_lane_outer_border.value_or(0.0) + width * 0.5 + t_offset;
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
    };

    const auto get_default_lines = [&](double width) -> std::vector<RoadMarkLine>
    {
        if (!this->type || is_zero(width))
            return {};

        const RoadMarkLine solid(0, 0, 1, width, 0);
        const RoadMarkLine broken(0, 0, 4, width, 8); // RAL 2012: 4m dashes, 8m gap for EKL2

        const double inner_t_offset = (lane.id > 0 ? -1 : 1) * (width + StandardWidth) * 0.5; // separate parallel lines by StandardWidth gap

        switch (*this->type)
        {
        case Type::None:
        case Type::Solid:
            return {solid};
        case Type::Broken:
            return {broken};
        case Type::SolidSolid:
        case Type::SolidBroken:
        case Type::BrokenSolid:
        case Type::BrokenBroken:
        {
            RoadMarkLine inner = this->type == Type::BrokenSolid || this->type == Type::BrokenBroken ? broken : solid;
            RoadMarkLine outer = this->type == Type::SolidBroken || this->type == Type::BrokenBroken ? broken : solid;
            inner.t_offset = inner_t_offset;
            outer.t_offset = -inner_t_offset;
            return {inner, outer};
        }
        case Type::BottsDots:
            return {RoadMarkLine(0, 0, width, width, 1)}; // approximate with square patches with 1m gap
        case Type::Grass:
        case Type::Curb:
        case Type::Custom:
        case Type::Edge:
            return {};
        }
        return {};
    };

    double default_width = this->width.value_or(this->weight == Weight::Bold ? BoldWidth : StandardWidth);
    if (this->type_elem && this->type_elem->lines.size() == 1) // v1.8.1 §11.8.1: "sum of all width of <line> elements and spaces in between"
        default_width = this->type_elem->width.value_or(default_width);

    const std::vector<RoadMarkLine> lines =
        this->type_elem && !this->type_elem->lines.empty() ? this->type_elem->lines : get_default_lines(default_width);
    for (const RoadMarkLine& rm_line : lines)
    {
        if (is_zero(rm_line.length))
            continue;

        const double width = rm_line.width.value_or(default_width);
        const double space = rm_line.space.value_or(0);

        const double s_road_mark_line = s_start + rm_line.s_offset;
        for (double s_single_road_mark = s_road_mark_line; s_single_road_mark < s_end; s_single_road_mark += (rm_line.length + space))
        {
            const double s_end_single_road_mark = is_zero(space) ? s_end : std::min(s_end, s_single_road_mark + rm_line.length);
            add_single_mark(s_single_road_mark, s_end_single_road_mark, rm_line.t_offset, width);
            if (is_zero(space))
                break;
        }
    }

    return out_mesh;
}

} // namespace odr
