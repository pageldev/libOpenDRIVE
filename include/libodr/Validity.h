#pragma once
#include "libodr/OdrNode.h"

namespace odr
{

struct Validity : public OdrNode
{
    Validity(int from_lane, int to_lane) : from_lane(from_lane), to_lane(to_lane) {}

    int from_lane;
    int to_lane;
};

} // namespace odr
