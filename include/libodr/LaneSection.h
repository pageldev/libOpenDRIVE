#pragma once
#include "libodr/Lane.h"
#include "libodr/OdrNode.h"

#include <map>

namespace odr
{

struct LaneSection : public OdrNode
{
    LaneSection(double s);

    double get_end() const; // end is next lane section's start
    double get_length() const;

    int get_lane_id(double s, double t, bool prefer_inner_at_boundary = true) const;

    double s;

    std::map<int, Lane> id_to_lane;
};

} // namespace odr
