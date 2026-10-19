#pragma once
#include "libodr/Lane.h"

#include <cstddef>
#include <functional>
#include <unordered_map>
#include <vector>

namespace odr
{

struct RoutingPosition
{
    RoutingPosition(const LaneKey& lane_key, double s, bool forward);

    LaneKey lane_key;
    double  s;       // absolute road coordinate
    bool    forward; // travel in increasing s

    bool operator==(const RoutingPosition& other) const
    {
        return this->lane_key == other.lane_key && this->s == other.s && this->forward == other.forward;
    }
};

struct RoutingGraphEdge
{
    RoutingGraphEdge(const RoutingPosition& from, const RoutingPosition& to);

    RoutingPosition from;
    RoutingPosition to;
};

} // namespace odr

namespace std
{
template<>
struct hash<odr::RoutingPosition>
{
    size_t operator()(const odr::RoutingPosition& position) const
    {
        return hash<odr::LaneKey>()(position.lane_key) ^ (hash<double>()(position.s) << 1) ^ (hash<bool>()(position.forward) << 2);
    }
};
} // namespace std

namespace odr
{
using RoutingPath = std::vector<LaneKey>;

class RoutingGraph
{
public:
    RoutingGraph() = default;
    void add_edge(const RoutingGraphEdge& edge);

    std::vector<LaneKey> get_lane_successors(const LaneKey& lane_key) const;
    std::vector<LaneKey> get_lane_predecessors(const LaneKey& lane_key) const;

    RoutingPath shortest_path(const LaneKey& from, const LaneKey& to) const;

    std::vector<RoutingGraphEdge>                         edges;
    std::unordered_map<LaneKey, double>                   lane_key_to_end_s;
    std::unordered_map<LaneKey, std::vector<std::size_t>> lane_key_to_successors;
    std::unordered_map<LaneKey, std::vector<std::size_t>> lane_key_to_predecessors;
};

} // namespace odr
