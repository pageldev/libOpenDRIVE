#include "libodr/RoutingGraph.h"
#include "libodr/Utils.hpp"

#include <algorithm>
#include <limits>
#include <optional>
#include <queue>
#include <utility>

namespace odr
{

RoutingGraphEdge::RoutingGraphEdge(LaneKey from, LaneKey to, double weight) : from(from), to(to), weight(weight) {}

WeightedLaneKey::WeightedLaneKey(const LaneKey& lane_key, double weight) : LaneKey(lane_key), weight(weight) {}

WeightedLaneKey::WeightedLaneKey(const std::string& road_id, double lane_section_s, int lane_id, double weight) :
    LaneKey(road_id, lane_section_s, lane_id), weight(weight)
{
}

void RoutingGraph::add_edge(const RoutingGraphEdge& edge)
{
    if (!this->edges.insert(edge).second)
        return;
    this->lane_key_to_successors[edge.from].insert(WeightedLaneKey(edge.to, edge.weight));
    this->lane_key_to_predecessors[edge.to].insert(WeightedLaneKey(edge.from, edge.weight));
}

std::vector<LaneKey> RoutingGraph::get_lane_successors(const LaneKey& lane_key) const
{
    std::unordered_set<WeightedLaneKey> res = try_get_val(this->lane_key_to_successors, lane_key, std::unordered_set<WeightedLaneKey>{});
    std::vector<LaneKey>                successor_lane_keys(res.begin(), res.end());
    return successor_lane_keys;
}

std::vector<LaneKey> RoutingGraph::get_lane_predecessors(const LaneKey& lane_key) const
{
    std::unordered_set<WeightedLaneKey> res = try_get_val(this->lane_key_to_predecessors, lane_key, std::unordered_set<WeightedLaneKey>{});
    std::vector<LaneKey>                predecessor_lane_keys(res.begin(), res.end());
    return predecessor_lane_keys;
}
RoutingPath RoutingGraph::shortest_path(const LaneKey& from, const LaneKey& to) const
{
    if (from == to)
        return {from};

    struct NodeState
    {
        double                 cost = std::numeric_limits<double>::infinity();
        std::optional<LaneKey> previous;
    };

    std::unordered_map<LaneKey, NodeState>                                                                 nodes;
    std::priority_queue<WeightedLaneKey, std::vector<WeightedLaneKey>, std::greater<odr::WeightedLaneKey>> open_set;
    nodes[from].cost = 0.0;
    open_set.emplace(from, 0.0);

    while (!open_set.empty())
    {
        const WeightedLaneKey current = open_set.top();
        open_set.pop();

        if (current.weight > nodes.at(current).cost) // skip stale entries
            continue;

        if (current == to)
        {
            RoutingPath path;
            LaneKey     at = to;
            while (true)
            {
                path.push_back(at);
                const auto& previous = nodes.at(at).previous;
                if (!previous)
                    break;
                at = *previous;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        auto succ_itr = lane_key_to_successors.find(current);
        if (succ_itr == lane_key_to_successors.end())
            continue;

        for (const auto& weighted_successor : succ_itr->second)
        {
            const double alternative_path_cost = current.weight + weighted_successor.weight;
            auto&        neighbor = nodes[weighted_successor];
            if (alternative_path_cost < neighbor.cost)
            {
                neighbor.cost = alternative_path_cost;
                neighbor.previous = current;
                open_set.emplace(weighted_successor, alternative_path_cost);
            }
        }
    }

    return {}; // No path found
}

} // namespace odr
