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

RoadMarkLine::RoadMarkLine(double                     s_offset,
                           double                     t_offset,
                           double                     length,
                           std::optional<double>      width,
                           std::optional<double>      space,
                           std::optional<std::string> color,
                           std::optional<std::string> rule) :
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
                   const std::string&         type,
                   const std::string&         color,
                   std::optional<double>      width,
                   std::optional<double>      height,
                   std::optional<std::string> weight,
                   std::optional<std::string> material,
                   std::optional<std::string> lane_change) :
    s_offset(s_offset), type(type), color(color), width(width), height(height), weight(weight), material(material), lane_change(lane_change)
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

        const std::size_t      idx_start = out_mesh.vertices.size();
        const std::set<double> s_samples = LaneSampler(lane).get_border_s_samples(s_start, s_end, t_offset, eps);
        for (const double s : s_samples)
        {
            const std::optional<double> t_lane_outer_border = lane.outer_border.evaluate(s);
            require_or_throw(t_lane_outer_border.has_value() || lane.id == 0, "lane {} has no outer border at s {}", lane.id, s);
            const double t_edge_a = t_lane_outer_border.value_or(0.0) + width * 0.5 + t_offset;
            out_mesh.vertices.push_back(lane.get_surface_pt(s, t_edge_a, !enforce_road_bounds));
            out_mesh.st_coordinates.push_back({s, t_edge_a});
            out_mesh.uv_coordinates.push_back({s, t_edge_a});

            const double t_edge_b = t_edge_a - width;
            out_mesh.vertices.push_back(lane.get_surface_pt(s, t_edge_b, !enforce_road_bounds));
            out_mesh.st_coordinates.push_back({s, t_edge_b});
            out_mesh.uv_coordinates.push_back({s, t_edge_b});
        }

        for (std::size_t idx = idx_start + 3; idx < out_mesh.vertices.size(); idx += 2)
        {
            const std::array<std::size_t, 6> indices_patch = {idx - 3, idx, idx - 1, idx - 3, idx - 2, idx};
            out_mesh.indices.insert(out_mesh.indices.end(), indices_patch.begin(), indices_patch.end());
        }
    };

    double width = this->width.value_or(this->weight == "bold" ? RoadMark::BoldWidth : RoadMark::StandardWidth);
    if (this->type_elem)
    {
        for (const RoadMarkLine& rm_line : this->type_elem->lines)
        {
            if (is_zero(rm_line.length))
                continue;

            width = rm_line.width.value_or(width);
            const double space = rm_line.space.value_or(0);

            const double s_road_mark_line = s_start + rm_line.s_offset;
            for (double s_single_road_mark = s_road_mark_line; s_single_road_mark < s_end; s_single_road_mark += (rm_line.length + space))
            {
                const double s_end_single_road_mark = std::min(s_end, s_single_road_mark + rm_line.length);
                add_single_mark(s_single_road_mark, s_end_single_road_mark, rm_line.t_offset, width);
                if (is_zero(space)) // treat roadMark::type::line with space = 0 as single roadmark
                    break;
            }
        }
    }
    else
    {
        add_single_mark(s_start, s_end, 0, width);
    }

    return out_mesh;
}

} // namespace odr
