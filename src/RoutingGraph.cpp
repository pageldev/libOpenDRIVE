#include "libodr/RoutingGraph.h"

#include <algorithm>
#include <limits>
#include <optional>
#include <queue>
#include <unordered_set>
#include <utility>

namespace odr
{

RoutingPosition::RoutingPosition(const LaneKey& lane_key, double s, bool forward) : lane_key(lane_key), s(s), forward(forward) {}

RoutingGraphEdge::RoutingGraphEdge(const RoutingPosition& from, const RoutingPosition& to) : from(from), to(to) {}

void RoutingGraph::add_edge(const RoutingGraphEdge& edge)
{
    auto& successors = this->lane_key_to_successors[edge.from.lane_key];
    for (const std::size_t edge_index : successors)
    {
        const RoutingGraphEdge& existing = this->edges[edge_index];
        if (existing.from == edge.from && existing.to == edge.to)
            return;
    }
    successors.push_back(this->edges.size());
    this->lane_key_to_predecessors[edge.to.lane_key].push_back(this->edges.size());
    this->edges.push_back(edge);
}

std::vector<LaneKey> RoutingGraph::get_lane_successors(const LaneKey& lane_key) const
{
    const auto iter = this->lane_key_to_successors.find(lane_key);
    if (iter == this->lane_key_to_successors.end())
        return {};
    std::unordered_set<LaneKey> successors;
    for (const std::size_t edge_index : iter->second)
        successors.insert(this->edges[edge_index].to.lane_key);
    return {successors.begin(), successors.end()};
}

std::vector<LaneKey> RoutingGraph::get_lane_predecessors(const LaneKey& lane_key) const
{
    const auto iter = this->lane_key_to_predecessors.find(lane_key);
    if (iter == this->lane_key_to_predecessors.end())
        return {};
    std::unordered_set<LaneKey> predecessors;
    for (const std::size_t edge_index : iter->second)
        predecessors.insert(this->edges[edge_index].from.lane_key);
    return {predecessors.begin(), predecessors.end()};
}

RoutingPath RoutingGraph::shortest_path(const LaneKey& from, const LaneKey& to) const
{
    if (from == to)
        return {from};
    const auto lane_end_iter = this->lane_key_to_end_s.find(from);
    if (lane_end_iter == this->lane_key_to_end_s.end())
        return {};

    struct NodeState
    {
        double                         cost = std::numeric_limits<double>::infinity();
        std::optional<RoutingPosition> previous;
    };

    using QueueEntry = std::pair<double, RoutingPosition>;
    const auto compare = [](const QueueEntry& lhs, const QueueEntry& rhs) { return lhs.first > rhs.first; };
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, decltype(compare)> open_set(compare);
    std::unordered_map<RoutingPosition, NodeState>                              nodes;
    for (const bool forward : {false, true})
    {
        const RoutingPosition entry(from, forward ? from.lane_section_s : lane_end_iter->second, forward);
        nodes[entry].cost = 0.0;
        open_set.emplace(0.0, entry);
    }

    while (!open_set.empty())
    {
        const auto [cost, current] = open_set.top();
        open_set.pop();

        if (cost > nodes.at(current).cost) // skip stale entries
            continue;

        if (current.lane_key == to)
        {
            RoutingPath     path;
            RoutingPosition at = current;
            while (true)
            {
                if (path.empty() || path.back() != at.lane_key)
                    path.push_back(at.lane_key);
                const auto& previous = nodes.at(at).previous;
                if (!previous)
                    break;
                at = *previous;
            }
            std::reverse(path.begin(), path.end());
            return path;
        }

        const auto successors = this->lane_key_to_successors.find(current.lane_key);
        if (successors == this->lane_key_to_successors.end())
            continue;

        for (const std::size_t edge_index : successors->second)
        {
            const RoutingGraphEdge& edge = this->edges[edge_index];
            const double            distance = current.forward ? edge.from.s - current.s : current.s - edge.from.s;
            if (edge.from.forward != current.forward || distance < 0.0)
                continue; // connection is behind us or requires reversing direction

            const double alternative_path_cost = cost + distance;
            auto&        neighbor = nodes[edge.to];
            if (alternative_path_cost < neighbor.cost)
            {
                neighbor.cost = alternative_path_cost;
                neighbor.previous = current;
                open_set.emplace(alternative_path_cost, edge.to);
            }
        }
    }

    return {}; // No path found
}

} // namespace odr
