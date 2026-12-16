#include "libodr/LaneSection.h"
#include "libodr/Road.h"
#include "libodr/Utils.hpp"

#include <type_traits>
#include <utility>

namespace odr
{
LaneSection::LaneSection(double s) : s(s)
{
    require_or_throw(s >= 0, "s must be greater than or equal to 0 (got {})", s);
}

double LaneSection::get_end() const
{
    const Road& road = *get_parent_or_throw<Road>(*this);

    auto lane_section_iter = road.s_to_lane_section.find(this->s);
    require_or_throw(lane_section_iter != road.s_to_lane_section.end(), "no lane section found for s {}", this->s);
    lane_section_iter++;

    return lane_section_iter == road.s_to_lane_section.end() ? road.length : lane_section_iter->first;
}

double LaneSection::get_length() const
{
    return this->get_end() - this->s;
}

int LaneSection::get_lane_id(double s, double t, bool prefer_inner_at_boundary) const
{
    if (this->id_to_lane.at(0).get_border_t(s, true) == t)
        return 0;

    int prev_lane_id = this->id_to_lane.begin()->first;
    for (const auto& [lane_id, lane] : this->id_to_lane)
    {
        const double t_border = lane.get_border_t(s, true);

        if (lane_id <= 0)
        {
            if (t < t_border || (t == t_border && !prefer_inner_at_boundary))
                return prev_lane_id;
        }
        else
        {
            if (t < t_border || (t == t_border && prefer_inner_at_boundary))
                return lane_id;
        }

        if (lane_id != 0)
            prev_lane_id = lane_id;
    }

    return prev_lane_id;
}

} // namespace odr
